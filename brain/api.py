"""Run as a single uvicorn process. WebSocket peers never write the bus directly."""

import asyncio
import json
import secrets
import subprocess
import threading
import time
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import (
    FastAPI,
    Header,
    HTTPException,
    Request,
    WebSocket,
    WebSocketDisconnect,
)
from fastapi.responses import FileResponse, Response
from fastapi.staticfiles import StaticFiles

from .motion import Motion
from .provision import digest, write_private
from .sensors import sensors, snapshot

BASE = Path(__file__).resolve().parents[1]
STATIC = BASE / "brain" / "static"
POWER_REQUEST = Path("/run/robot-center/poweroff")
WIFI_REQUESTS = {key: POWER_REQUEST.parent / key for key in ("home", "direct")}


class Access:
    def __init__(self, path):
        self.path = path
        self.records = json.loads(path.read_text())
        self.lock = threading.Lock()
        self.invitation = None

    def invite(self):
        with self.lock:
            code = secrets.token_hex(6)
            self.invitation = (digest(code), time.monotonic() + 180)
            return code

    def pair(self, code):
        with self.lock:
            code_hash = digest(code.strip().lower())
            primary = secrets.compare_digest(
                self.records.get("pair_digest", ""), code_hash
            )
            extra = (
                self.invitation
                and self.invitation[1] > time.monotonic()
                and secrets.compare_digest(self.invitation[0], code_hash)
            )
            if not primary and not extra:
                raise HTTPException(
                    403,
                    "Invalid or used code. Invite this device from a paired browser.",
                )
            token = secrets.token_urlsafe(32)
            updated = {"tokens": [*self.records["tokens"][-15:], digest(token)]}
            write_private(self.path, updated)
            self.records = updated
            self.invitation = None
            return token

    def require(self, header):
        if (
            header
            and header.startswith("Bearer ")
            and digest(header[7:]) in self.records["tokens"]
        ):
            return digest(header[7:])
        raise HTTPException(401, "Pair this browser first")


def create_app(state=None, bus=None):
    state = Path(state or "/var/lib/robot-center")
    config = json.loads((state / "unit.json").read_text())
    robot = config["robot"]
    if robot not in ("hm", "fb"):
        raise ValueError("Unknown robot")
    profile = json.loads((BASE / "robots" / robot / "profile.json").read_text())
    if profile["id"] != robot or profile["revision"] != config["revision"]:
        raise ValueError("Reprovision for the installed robot revision")
    wiring = config.get("wiring")
    if wiring and wiring != [d["name"] for d in profile["drives"]]:
        raise ValueError("Drive order differs from the installed harness")
    virtual = bool(getattr(bus, "virtual", False))
    motion = Motion(profile, state, bus)
    access = Access(state / "access.json")
    camera_lock = threading.Lock()

    @asynccontextmanager
    async def lifespan(app):
        done = threading.Event()
        worker = threading.Thread(target=motion.run, args=(done,), daemon=True)
        worker.start()
        try:
            yield
        finally:
            done.set()
            worker.join(timeout=2)

    app = FastAPI(lifespan=lifespan, docs_url=None, redoc_url=None, openapi_url=None)

    @app.middleware("http")
    async def local(request: Request, call_next):
        if request.method == "POST" and (
            not request.headers.get("content-length", "").isdigit()
            or int(request.headers["content-length"]) > 131072
        ):
            return Response(status_code=413)
        result = await call_next(request)
        result.headers["Cache-Control"] = "no-store"
        result.headers["Content-Security-Policy"] = (
            "default-src 'self'; connect-src 'self' ws: wss:; img-src 'self' blob: data:; frame-ancestors 'none'; base-uri 'none'"
        )
        return result

    @app.get("/")
    def handset():
        return FileResponse(STATIC / "index.html")

    @app.get("/api/status")
    def status():
        return {
            "robot": robot,
            "revision": config["revision"],
            "name": config["name"],
            "version": 1,
            "forwardSign": profile.get("forwardSign", 1),
            "virtual": virtual,
            "radio": not virtual and config.get("radio", True),
            "armed": motion.lease is not None,
            "calibrated": bool(motion.rows),
        }

    @app.post("/api/pair")
    def pair(body: dict):
        return {"token": access.pair(str(body.get("code", "")))}

    @app.post("/api/invite")
    def invite(authorization: str = Header(default="")):
        access.require(authorization)
        return {"code": access.invite(), "expires_in": 180}

    @app.get("/api/setup")
    def setup(authorization: str = Header(default="")):
        access.require(authorization)
        return {
            "drives": profile["drives"],
            "calibration": motion.rows,
            "rate_limit": motion.rate_limit,
            "home": bool(config.get("home")),
            "gaits": motion.gaits(),
            "saved": motion.saved,
        }

    def telemetry(owner):
        return {
            **status(),
            **motion.status(owner),
            "sensors": {"camera": False, "imu": {}} if virtual else sensors(),
            "type": "state",
        }

    @app.get("/api/telemetry")
    def read(authorization: str = Header(default="")):
        return telemetry(access.require(authorization))

    @app.post("/api/poweroff")
    def poweroff(body: dict, authorization: str = Header(default="")):
        access.require(authorization)
        if virtual:
            raise HTTPException(409, "Close the virtual board from its terminal")
        with motion.lock:
            if motion.lease is not None or body.get("motors_off") is not True:
                raise HTTPException(
                    409, "Stop control and switch off motor power first"
                )
            try:
                POWER_REQUEST.touch()
            except OSError as exc:
                raise HTTPException(
                    503, "Power control unavailable on this host"
                ) from exc
            return {"requested": True}

    @app.post("/api/network")
    def network(body: dict, authorization: str = Header(default="")):
        access.require(authorization)
        if virtual or not config.get("radio", True):
            raise HTTPException(409, "Networking is managed by the host")
        mode = body.get("mode")
        if mode not in ("direct", "home") or (
            mode == "home" and not config.get("home")
        ):
            raise HTTPException(
                422, "Choose direct Wi-Fi or provision a home network first"
            )
        with motion.lock:
            if (
                motion.lease is not None
                or POWER_REQUEST.exists()
                or any(p.exists() for p in WIFI_REQUESTS.values())
            ):
                raise HTTPException(
                    409, "Stop control and let pending requests finish first"
                )
            try:
                WIFI_REQUESTS[mode].touch(exist_ok=False)
            except OSError as exc:
                raise HTTPException(
                    503, "Network control unavailable on this host"
                ) from exc
            return {"requested": mode}

    @app.get("/api/camera.jpg")
    def camera(authorization: str = Header(default="")):
        access.require(authorization)
        if virtual:
            raise HTTPException(409, "A virtual board has no camera")
        if not camera_lock.acquire(blocking=False):
            raise HTTPException(409, "Camera busy")
        try:
            return Response(snapshot(), media_type="image/jpeg")
        except (OSError, subprocess.SubprocessError) as exc:
            raise HTTPException(503, "Camera unavailable. Check /dev/video0") from exc
        finally:
            camera_lock.release()

    def handle(owner, body):
        try:
            if not isinstance(body, dict):
                raise TypeError("Send a command object")
            with motion.lock:
                if not virtual and POWER_REQUEST.exists():
                    raise HTTPException(409, "Shutdown requested")
                if (
                    not virtual
                    and body.get("action") == "arm"
                    and any(p.exists() for p in WIFI_REQUESTS.values())
                ):
                    raise HTTPException(409, "Switching Wi-Fi")
                motion.command(owner, body)
        except (TypeError, KeyError, ValueError, OverflowError) as exc:
            raise HTTPException(422, str(exc)) from exc
        except OSError as exc:
            motion.end(str(exc))
            motion.bus.close()
            raise HTTPException(503, str(exc)) from exc

    @app.post("/api/command")
    def control(body: dict, authorization: str = Header(default="")):
        owner = access.require(authorization)
        handle(owner, body)
        return telemetry(owner)

    @app.websocket("/api/ws")
    async def stream(ws: WebSocket):
        await ws.accept()
        owner = secrets.token_hex(16)
        try:
            initial = await asyncio.wait_for(ws.receive_json(), 5)
            if not isinstance(initial, dict):
                raise TypeError
            access.require("Bearer " + str(initial.get("token", "")))
            while True:
                await ws.send_json(await asyncio.to_thread(telemetry, owner))
                try:
                    body = await asyncio.wait_for(ws.receive_json(), 0.1)
                except TimeoutError:
                    continue
                try:
                    await asyncio.to_thread(handle, owner, body)
                except HTTPException as exc:
                    await ws.send_json({"type": "error", "error": exc.detail})
        except (TimeoutError, HTTPException, ValueError, TypeError):
            await ws.close(code=4401)
        except WebSocketDisconnect:
            pass
        finally:
            with motion.lock:
                if owner == motion.lease:
                    motion.end("Controller disconnected")

    app.mount("/ui", StaticFiles(directory=BASE / "web" / "public" / "ui"))
    app.mount("/handset", StaticFiles(directory=STATIC))
    return app
