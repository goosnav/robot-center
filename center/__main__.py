"""Open the running local station or start one for this data directory."""

import argparse
import json
import os
import socket
import threading
import time
import webbrowser
from pathlib import Path

import httpx
import uvicorn

from .jobs import DEFAULT_HOME, read, write


def show(port, args):
    url = f"http://127.0.0.1:{port}/"
    title = "Robot Center"
    if args.design:
        url += "designer"
        title = "Robot Designer"
    elif getattr(args, "effectors", False):
        url += "effectors"
        title = "End Effectors"
    elif args.robot:
        url += "?robot=" + args.robot
    print(f"{title} · {url}", flush=True)
    if not args.no_browser:
        webbrowser.open(url)


def acquire(file):
    if os.name == "nt":
        import msvcrt

        msvcrt.locking(file.fileno(), msvcrt.LK_NBLCK, 1)
    else:
        import fcntl

        fcntl.flock(file, fcntl.LOCK_EX | fcntl.LOCK_NB)


def main():
    parser = argparse.ArgumentParser(description="Robot Center")
    parser.add_argument("--robot", choices=("hm", "fb"))
    workspace = parser.add_mutually_exclusive_group()
    workspace.add_argument(
        "--effectors", action="store_true", help="Open the end effector workbench"
    )
    workspace.add_argument(
        "--design", action="store_true", help="Open the local robot designer"
    )
    parser.add_argument(
        "--port",
        type=int,
        default=None,
        help="Prefer port 8750 by default. Use 0 for an available port.",
    )
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    root = Path(os.environ.get("ROBOT_CENTER_DATA", DEFAULT_HOME))
    root.mkdir(parents=True, exist_ok=True)
    location = root / "station.json"
    with (root / "station.lock").open("a+b") as lock, socket.socket() as sock:
        try:
            acquire(lock)
        except OSError:
            for _ in range(50):
                info = read(location, {})
                try:
                    port = int(info["port"])
                    result = httpx.get(
                        f"http://127.0.0.1:{port}/health/ready",
                        timeout=0.4,
                        trust_env=False,
                    )
                    if result.json() == {"ok": True, "name": "Robot Center"}:
                        show(port, args)
                        return
                except (KeyError, httpx.HTTPError, json.JSONDecodeError):
                    pass
                time.sleep(0.1)
            parser.error(
                "A station is using this data folder but has not responded. Check the first launch window."
            )
        try:
            sock.bind(("127.0.0.1", 8750 if args.port is None else args.port))
        except OSError:
            if args.port is not None:
                raise
            sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
        write(location, {"port": port})
        server = uvicorn.Server(
            uvicorn.Config("center.api:app", log_level="warning", ws_max_size=131072)
        )

        def notify():
            for _ in range(200):
                if server.started:
                    show(port, args)
                    break
                time.sleep(0.05)

        threading.Thread(target=notify, daemon=True).start()
        try:
            server.run(sockets=[sock])
        except KeyboardInterrupt:
            # Uvicorn re-raises SIGINT after completing its lifespan cleanup.
            pass
        finally:
            location.unlink(missing_ok=True)


if __name__ == "__main__":
    main()
