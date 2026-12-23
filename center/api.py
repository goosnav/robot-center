"""Loopback application. Each WebSocket owns one world or one expiring hardware lease."""

import asyncio
import io
import ipaddress
import json
import re
import socket
import time
import zipfile
from contextlib import asynccontextmanager
from urllib.parse import urlparse

import httpx
from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles
from websockets.asyncio.client import connect
from websockets.exceptions import ConnectionClosed

from .design import api as design_api
from .design.studies import Studies
from .jobs import Store, model_hash, read, write
from .learn import command_for, evaluate
from .materials import inventory, label, manifest, project_dirs
from .sim import (
    MODEL_KEYS,
    ROBOTS,
    ROOT,
    Simulation,
    bounded,
    profile,
    validate_gait,
    validate_world,
)

LOCAL = {"localhost", "127.0.0.1", "::1", "testserver"}


def local(scope):
    origin = scope.headers.get("origin")
    return scope.url.hostname in LOCAL and (
        not origin
        or (
            urlparse(origin).netloc == scope.headers.get("host")
            and urlparse(origin).scheme == "http"
        )
    )


def artifacts(robot):
    p = profile(robot)
    project_root, common = project_dirs(robot)
    if robot.endswith("-original") or project_root is None:
        return []
    folder = project_root / "revisions" / p["revision"]
    paths = []
    if folder.is_dir():
        for f in sorted(folder.rglob("*")):
            if (
                not f.is_file()
                or not f.resolve().is_relative_to(folder.resolve())
                or any(part.startswith(".") for part in f.relative_to(folder).parts)
            ):
                continue
            if (
                f.suffix.lower()
                in (".3mf", ".csv", ".md", ".pdf", ".zip", ".step", ".stp")
                and f.stat().st_size > 0
            ):
                paths.append(f)
        paths.sort(
            key=lambda f: (f.suffix.lower() not in (".zip", ".md", ".pdf"), f.name)
        )
        shared = common / "electronics"
        if shared.is_dir():
            paths.extend(
                f
                for f in sorted(shared.glob("*"))
                if f.suffix in (".md", ".csv", ".pdf") and not f.is_symlink()
            )
    return paths


async def simulate(ws, robot):
    sim = Simulation(robot)
    paused = True
    updated = True
    command = {"forward": 0.0, "turn": 0.0}
    last_drive = 0.0
    next_tick = time.monotonic()
    last_frame = 0.0
    while True:
        now = time.monotonic()
        if not paused and now >= next_tick:
            if now - last_drive > 0.35:
                command = {"forward": 0.0, "turn": 0.0}
            sim.advance(command)
            next_tick = max(next_tick + sim.period, now - 0.06)
            if sim.fallen:
                paused = True
                updated = True
        if updated or (not paused and now - last_frame >= 0.032):
            await ws.send_json({**sim.frame(), "paused": paused})
            updated = False
            last_frame = now
        if not paused and time.monotonic() >= next_tick:
            continue
        try:
            msg = await asyncio.wait_for(
                ws.receive_json(),
                None if paused else max(0.0001, next_tick - time.monotonic()),
            )
            op = msg["type"]
            if op == "world":
                sim = Simulation(robot, validate_world(msg["world"]))
                paused = True
                command = {"forward": 0.0, "turn": 0.0}
            elif op == "action":
                action = msg["action"]
                if action == "run":
                    if sim.mode == "mechanics":
                        sim.reset()
                    next_tick = time.monotonic()
                    paused = False
                elif action == "pause":
                    paused = True
                elif action == "reset":
                    sim.reset()
                    paused = True
                    command = {"forward": 0.0, "turn": 0.0}
                elif action == "step":
                    paused = True
                    sim.advance(
                        command
                        if now - last_drive < 0.35
                        else {"forward": 0.0, "turn": 0.0}
                    )
                else:
                    raise ValueError("Unknown simulation command")
            elif op == "drive":
                command = {k: bounded(msg[k], -1, 1) for k in ("forward", "turn")}
                last_drive = time.monotonic()
                continue
            elif op == "gait":
                sim.gait = validate_gait(sim.profile, msg["gait"])
            elif op == "mechanics":
                sim.inspect(msg.get("joints"), msg.get("phase"))
                paused = True
            else:
                raise ValueError("Unknown operation")
            updated = True
        except TimeoutError:
            continue
        except (ValueError, KeyError, TypeError, OverflowError) as exc:
            await ws.send_json({"type": "error", "error": str(exc)[:200]})


async def connect_board(ws, robot, store):
    data = await asyncio.wait_for(ws.receive_json(), 10)
    host = str(data["host"]).lower().removeprefix("http://").removesuffix("/")
    mock = re.fullmatch(r"127[.]0[.]0[.]1:([0-9]{4,5})", host)
    if mock:
        port = int(mock[1])
        if not 1024 <= port <= 65535:
            raise ValueError("Check the virtual board port")
        ip = ipaddress.ip_address("127.0.0.1")
    else:
        host = host.removesuffix(":8080")
        port = 8080
        if not re.fullmatch(r"[a-z0-9-]+\.local|[0-9.]+", host):
            raise ValueError("Use a .local name, LAN IPv4 or the virtual board address")
        info = await asyncio.wait_for(
            asyncio.get_running_loop().getaddrinfo(host, port, family=socket.AF_INET), 4
        )
        ip = ipaddress.ip_address(info[0][4][0])
        if not any(
            ip in ipaddress.ip_network(net)
            for net in [
                "10.0.0.0/8",
                "172.16.0.0/12",
                "192.168.0.0/16",
                "169.254.0.0/16",
            ]
        ):
            raise ValueError("Device must be on the local network")
    path = store.root / f"pair-{robot}-{host}.json"
    p = profile(robot)
    async with httpx.AsyncClient(
        base_url=f"http://{ip}:{port}", timeout=3, trust_env=False
    ) as client:
        status = (await client.get("/api/status")).raise_for_status().json()
        if mock and status.get("virtual") is not True:
            raise ValueError("Loopback requires a virtual board")
        if status.get("robot") != robot or status.get("revision") != p["revision"]:
            raise ValueError("Board does not match this robot and revision")
        if data.get("code"):
            response = await client.post("/api/pair", json={"code": data["code"]})
            if response.status_code != 200:
                raise ValueError(
                    "Pairing code expired or used. Invite a new controller on the robot."
                )
            token = response.json()["token"]
            if not mock:
                write(path, {"token": token})
        else:
            token = None if mock else read(path, {}).get("token")
    if not token:
        raise ValueError("Enter the pairing code from the setup card")
    async with connect(
        f"ws://{ip}:{port}/api/ws", proxy=None, open_timeout=4, close_timeout=1
    ) as remote:
        await remote.send(json.dumps({"token": token}))

        async def upstream():
            while True:
                obj = await ws.receive_json()
                if obj["action"] == "invite":
                    async with httpx.AsyncClient(
                        base_url=f"http://{ip}:{port}", timeout=3, trust_env=False
                    ) as client:
                        resp = await client.post(
                            "/api/invite",
                            json={},
                            headers={"Authorization": "Bearer " + token},
                        )
                        await ws.send_json(
                            {
                                "type": "invitation",
                                "code": resp.raise_for_status().json()["code"],
                            }
                        )
                    continue
                if obj["action"] not in ("arm", "drive", "disarm", "stop", "save_gait"):
                    raise ValueError("Invalid motion command")
                if obj["action"] == "drive" and status.get("forwardSign", 1) != p.get(
                    "forwardSign", 1
                ):
                    # An older board still uses the assembly's longitudinal axis.
                    obj["command"]["forward"] = -bounded(
                        obj["command"]["forward"], -1, 1
                    )
                if "gait" in obj:
                    obj["gait"] = validate_gait(p, obj["gait"])
                await remote.send(json.dumps(obj, allow_nan=False))

        async def feedback():
            while True:
                await ws.send_text(await asyncio.wait_for(remote.recv(), 2))

        tasks = [asyncio.create_task(task()) for task in (upstream, feedback)]
        try:
            done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            for task in done:
                task.result()
        finally:
            for task in tasks:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)
            # Closing the socket releases only its own control lease at the board.


def create_app(root=None):
    @asynccontextmanager
    async def lifespan(app):
        app.state.store = Store(root)
        app.state.studies = Studies(app.state.store.root / "designer" / "studies")
        try:
            yield
        finally:
            app.state.studies.close()
            app.state.store.close()

    app = FastAPI(lifespan=lifespan, docs_url=None, redoc_url=None, openapi_url=None)

    @app.middleware("http")
    async def check(request: Request, call_next):
        if not local(request):
            return JSONResponse({"detail": "Local access only"}, 403)
        if request.method == "POST":
            if (
                request.headers.get("content-type", "").split(";")[0]
                != "application/json"
            ):
                return JSONResponse({"detail": "JSON required"}, 415)
            n = request.headers.get("content-length", "")
            if not n.isdigit() or int(n) > 131072:
                return JSONResponse({"detail": "Request too large"}, 413)
        response = await call_next(request)
        response.headers["X-Frame-Options"] = "DENY"
        response.headers["Cache-Control"] = "no-store"
        return response

    async def invalid(_, exc):
        return JSONResponse({"detail": str(exc)[:200]}, 422)

    for error in (KeyError, ValueError, TypeError, OverflowError):
        app.add_exception_handler(error, invalid)

    design_api.install(app)

    @app.get("/health/ready")
    def health():
        return {"name": "Robot Center", "ok": True}

    @app.get("/api/library/{robot}")
    def library(robot: str):
        return app.state.store.library(robot)

    @app.post("/api/worlds/{robot}")
    def save_world(robot: str, body: dict):
        return app.state.store.save(robot, "worlds", body)

    @app.post("/api/gaits/{robot}")
    def save_gait(robot: str, body: dict):
        return app.state.store.save(robot, "gaits", body)

    @app.post("/api/train/{robot}")
    def start(robot: str, body: dict):
        return app.state.store.create(robot, body)

    @app.post("/api/runs/{id}/{action}")
    def action(id: str, action: str, body: dict):
        return app.state.store.action(id, action, body)

    @app.get("/api/runs/{id}/export")
    def export(id: str):
        return JSONResponse(
            app.state.store.get(id),
            headers={
                "Content-Disposition": f'attachment; filename="robot-center-{id}.json"'
            },
        )

    @app.get("/api/runs/{id}/replay")
    def replay(id: str):
        r = app.state.store.get(id)
        if not r["best"] or r["modelHash"] != model_hash(r["robot"]):
            raise ValueError("No compatible checkpoint")
        s = Simulation(r["robot"], r["world"])
        _, frames = evaluate(
            s,
            r["best"],
            command_for(r["best"]["kind"]),
            3.0,
            r["seed"] + 100000,
            record=True,
        )
        return {"world": s.world, "frames": frames}

    @app.get("/api/model/{robot}")
    def bundle(robot: str):
        p = profile(robot)
        folder = ROBOTS / robot
        data = io.BytesIO()
        with zipfile.ZipFile(
            data, "w", zipfile.ZIP_DEFLATED, compresslevel=3
        ) as archive:
            for item in [
                "profile.json",
                "scene.xml",
                "robot.urdf",
                *(
                    ["controllers.json"]
                    if (folder / "controllers.json").is_file()
                    else []
                ),
            ] + [b["mesh"] for b in p["bodies"]]:
                archive.write(folder / item, item)
        return Response(
            data.getvalue(),
            media_type="application/zip",
            headers={
                "Content-Disposition": f'attachment; filename="{p["revision"]}-model.zip"'
            },
        )

    @app.get("/api/results/{robot}")
    def results(robot: str):
        profile(robot)
        evidence = ROOT / "evidence" / (robot + ".json")
        if not evidence.exists():
            return {}
        report = read(evidence)
        support = ROOT / "evidence" / "support.json"
        if support.exists():
            report["support"] = read(support).get(robot, {})
        return report if report["model"] == model_hash(robot) else {}

    @app.get("/api/materials/{robot}")
    def materials(robot: str):
        return manifest(robot)

    @app.get("/api/materials/{robot}/csv")
    def materials_csv(robot: str):
        file = inventory(robot)
        if file is None:
            raise HTTPException(404)
        return FileResponse(file, filename=profile(robot)["revision"] + "-" + file.name)

    @app.get("/api/build/{robot}")
    def builds(robot: str):
        files = artifacts(robot)
        return {
            "available": bool(files),
            "files": [
                {"label": label(f), "url": f"/api/build/{robot}/{idx}"}
                for idx, f in enumerate(files)
            ],
        }

    @app.get("/api/build/{robot}/{idx}")
    def document(robot: str, idx: int):
        files = artifacts(robot)
        if not 0 <= idx < len(files):
            raise HTTPException(404)
        f = files[idx]
        name = "electronics-" + f.name if f.parent.name == "electronics" else f.name
        return FileResponse(f, filename=name)

    @app.websocket("/ws")
    @app.websocket("/control")
    async def live(ws: WebSocket, robot: str):
        if (
            not local(ws)
            or robot not in MODEL_KEYS
            or (ws.url.path == "/control" and robot.endswith("-original"))
        ):
            return await ws.close(code=4403)
        await ws.accept()
        try:
            if ws.url.path == "/control":
                await connect_board(ws, robot, app.state.store)
            else:
                await simulate(ws, robot)
        except WebSocketDisconnect:
            return
        except (
            KeyError,
            ValueError,
            TypeError,
            TimeoutError,
            OSError,
            httpx.HTTPError,
            ConnectionClosed,
        ) as exc:
            await ws.send_json(
                {
                    "type": "error",
                    "error": str(exc)[:200]
                    if isinstance(exc, ValueError)
                    else "Robot connection unavailable. Check address and pairing.",
                }
            )
            await ws.close()

    @app.get("/designer", include_in_schema=False)
    def designer_page():
        return FileResponse(ROOT / "web/dist/designer.html")

    @app.get("/effectors", include_in_schema=False)
    def effector_page():
        return FileResponse(ROOT / "web/dist/effectors.html")

    app.mount("/robots", StaticFiles(directory=ROBOTS))
    app.mount("/", StaticFiles(directory=ROOT / "web/dist", html=True, check_dir=False))
    return app


app = create_app()
