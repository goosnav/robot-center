"""A single-owner, loopback-only protocol fixture. Never attach physical motors."""

import json
import secrets
import threading
import time
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


class Session:
    """Models integrate on demand. Motion never advances past the lease expiry."""

    def __init__(self, model, clock=time.monotonic):
        self.model = model
        self.clock = clock
        self.last = clock()
        self.deadline = None
        self.axes = (0, 0)

    def update(self, body=None):
        now = self.clock()
        if self.deadline is not None:
            self.model.advance(min(now, self.deadline) - self.last, *self.axes)
            if now >= self.deadline:
                self.axes = (0, 0)
                self.deadline = None
        self.last = now
        if body is not None:
            action = body.get("action")
            if action == "arm":
                if body.get("gait") is not None:
                    raise ValueError("This platform uses wheel speeds")
                if self.deadline is not None:
                    raise ValueError("Already armed")
                self.deadline = now + 0.35
            elif action in ("stop", "disarm"):
                self.axes = (0, 0)
                self.deadline = None
            elif action == "drive":
                if self.deadline is None:
                    raise ValueError("Arm this controller first")
                axes = tuple(body["command"][key] for key in ("forward", "turn"))
                if not all(type(v) in (int, float) and -1 <= v <= 1 for v in axes):
                    raise ValueError("Expected normalized direction commands")
                self.axes = axes
                self.deadline = now + 0.35
            else:
                raise ValueError("Unknown command")
        return {
            "robot": self.model.robot,
            "revision": self.model.revision,
            "version": 1,
            "virtual": True,
            "forwardSign": 1,
            "armed": self.deadline is not None,
        }

    def telemetry(self, body=None):
        state = self.update(body)
        return {
            **state,
            "type": "state",
            "mine": state["armed"],
            **self.model.telemetry(*self.axes),
        }


@contextmanager
def serve(model):
    """Yield a local HTTP origin and a single-use code. Cleanup on context exit."""
    session = Session(model)
    code = secrets.token_hex(6)
    token = None
    lock = threading.Lock()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_args):
            pass

        def route(self, body):
            nonlocal token
            if self.path == "/api/status" and body is None:
                return 200, session.update()
            if self.path == "/api/pair" and body is not None:
                if token or body.get("code") != code:
                    return 403, {"detail": "Invalid or consumed invitation"}
                token = secrets.token_urlsafe(32)
                return 200, {"token": token}
            if not token or self.headers.get("Authorization") != "Bearer " + token:
                return 401, {"detail": "Pair first"}
            if self.path == "/api/setup" and body is None:
                return 200, {
                    "drives": [{"name": name} for name in model.drives],
                    "gaits": [],
                }
            if self.path == "/api/telemetry" and body is None:
                return 200, session.telemetry()
            if self.path == "/api/command" and body is not None:
                return 200, session.telemetry(body)
            return 404, {"detail": "Unknown route"}

        def respond(self):
            try:
                body = None
                if self.command == "POST":
                    size = int(self.headers.get("Content-Length", "0"))
                    if not 1 <= size <= 8192:
                        raise ValueError("Invalid request size")
                    body = json.loads(self.rfile.read(size))
                    if not isinstance(body, dict):
                        raise ValueError("Expected a JSON object")
                with lock:
                    status, result = self.route(body)
            except (KeyError, TypeError, ValueError) as exc:
                status, result = 422, {"detail": str(exc)}
            data = json.dumps(result, allow_nan=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        do_GET = respond
        do_POST = respond

    with ThreadingHTTPServer(("127.0.0.1", 0), Handler) as server:
        worker = threading.Thread(
            target=server.serve_forever, args=(0.05,), daemon=True
        )
        worker.start()
        try:
            yield f"http://127.0.0.1:{server.server_port}", code
        finally:
            server.shutdown()
            worker.join()
