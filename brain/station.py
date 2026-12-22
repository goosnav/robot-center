"""Entry points shared by each project's physical wiring map."""

from __future__ import annotations

import argparse
import getpass
import http.client
import json
import socket
import subprocess
import tempfile
import webbrowser
from dataclasses import dataclass
from pathlib import Path

from .controller import Controller, ControllerError
from .deploy import BASE, check_identity, deploy
from .provision import ROBOTS, write_private


@dataclass(frozen=True)
class Drive:
    address: int
    name: str
    axis: str
    function: str


@dataclass(frozen=True)
class Harness:
    robot: str
    revision: str
    forward_sign: int
    drives: tuple[Drive, ...]

    def profile(self):
        if ROBOTS.get(self.robot) != self.revision or self.forward_sign not in (-1, 1):
            raise ValueError("Only registered physical revisions can use this launcher")
        profile = json.loads(
            (BASE / "robots" / self.robot / "profile.json").read_text()
        )
        expected = [(i + 1, d["name"]) for i, d in enumerate(profile["drives"])]
        if (
            profile["id"] != self.robot
            or profile["revision"] != self.revision
            or profile.get("forwardSign", 1) != self.forward_sign
            or [(d.address, d.name) for d in self.drives] != expected
        ):
            raise ValueError(
                "Wrong profile, wiring or forward direction. Check the pinned submodule."
            )
        return profile

    def connect(self, url=None, token=None):
        return Controller(
            url or f"http://{self.robot}.local:8080",
            robot=self.robot,
            revision=self.revision,
            forward_sign=self.forward_sign,
            token=token,
        )

    def describe(self):
        profile = self.profile()
        print(
            f"{self.revision} · forward {'+' if self.forward_sign == 1 else '−'}X · LX-16A, 115200 baud"
        )
        print("ID  Axis   Joint  Function")
        for drive in self.drives:
            print(
                f"{drive.address:2d}  {drive.axis:5}  {drive.name:5}  {drive.function}"
            )
        print(
            "Walking patterns:",
            ", ".join(g["name"] for g in profile["gaits"] if g["kind"] != "jump"),
        )


def mock(profile, *, port, launch):
    import uvicorn

    from .api import create_app
    from .virtual import initialize

    with tempfile.TemporaryDirectory() as temp, socket.socket() as sock:
        state = Path(temp)
        bus, code = initialize(state, profile)
        app = create_app(state, bus=bus)
        sock.bind(("127.0.0.1", port))
        sock.listen()
        origin = f"http://127.0.0.1:{sock.getsockname()[1]}"
        print(
            "Virtual board · temporary calibration and simulated readings. Ctrl-C to quit."
        )
        print("One-use code:", code)
        print(origin + "/#pair=" + code, flush=True)
        if launch:
            webbrowser.open(origin + "/#pair=" + code)
        server = uvicorn.Server(
            uvicorn.Config(
                app, log_level="warning", access_log=False, ws_max_size=131072
            )
        )
        server.run(sockets=[sock])


def backup(board, path):
    if path.exists():
        raise ValueError("Choose a new backup filename")
    state = board.status()
    if state["armed"]:
        raise ValueError("Stop the board first")
    setup = board.setup()
    # The first firmware combined presets and user patterns in the setup response.
    legacy_presets = {
        "Trail gait",
        "Quick stride trial",
        "Policy stride",
        "Pivot",
        "Rock in place",
    }
    if board.robot == "hm":
        legacy_presets.add("Distance trial")
    saved = (
        setup["saved"]
        if "saved" in setup
        else [g for g in setup["gaits"] if g["name"] not in legacy_presets]
    )
    data = {
        "robot": board.robot,
        "revision": board.revision,
        "virtual": state.get("virtual", False),
        "calibration": setup["calibration"],
        "saved": saved,
        "wiring": [d["name"] for d in setup["drives"]],
    }
    write_private(path, data)
    print(
        f"Saved {len(data['calibration'])} centers and {len(saved)} custom patterns to {path}"
    )


def restore(board, profile, path, verified):
    state = board.status()
    data = json.loads(path.read_text())
    check_identity(profile, data)
    if state["armed"] or not verified:
        raise ValueError(
            "Stop control and verify centers, directions and limits before restoring"
        )
    if data.get("virtual") != state.get("virtual", False):
        raise ValueError("Keep physical and virtual calibration separate")
    setup = board.setup()
    expected = [d["name"] for d in profile["drives"]]
    if data["wiring"] != expected or [d["name"] for d in setup["drives"]] != expected:
        raise ValueError("Wiring order differs. Commission manually.")
    if setup["calibration"] or setup.get("saved"):
        raise ValueError(
            "Restore only onto a freshly provisioned image with empty calibration"
        )
    if data["calibration"]:
        board.command(
            "calibrate", verified=True, qualified=False, drives=data["calibration"]
        )
    for gait in data["saved"]:
        board.save_gait(gait)
    print("Restored. Recheck unloaded travel using the initial speed limit.")


def main(harness: Harness):
    parser = argparse.ArgumentParser(
        description=f"{harness.revision} · local robot computer"
    )
    commands = parser.add_subparsers(dest="action", required=True)
    commands.add_parser("info", help="Check the profile and show servo wiring")
    virtual = commands.add_parser("mock", help="Run a virtual servo bank on loopback")
    virtual.add_argument(
        "--port", type=int, default=0, help="Default is a free local port"
    )
    virtual.add_argument(
        "--open", action="store_true", help="Open the paired local browser"
    )
    commands.add_parser(
        "install", help="Install a LAN-only service on configured Debian 13"
    )
    update = commands.add_parser(
        "upgrade", help="Replace an existing runtime, retaining state"
    )
    update.add_argument(
        "--root", type=Path, default=Path("/"), help="Optional mounted Linux board root"
    )
    for action in ("status", "backup", "restore"):
        sub = commands.add_parser(action)
        sub.add_argument("--url", help="Board origin including :8080")
        if action != "status":
            sub.add_argument("file", type=Path)
        if action == "restore":
            sub.add_argument("--centers-verified", action="store_true")
    args = parser.parse_args()
    try:
        profile = harness.profile()
        if args.action == "info":
            harness.describe()
        elif args.action == "mock":
            if not 0 <= args.port <= 65535:
                parser.error("Port out of range")
            mock(profile, port=args.port, launch=args.open)
        elif args.action == "install":
            deploy(profile, install=True)
        elif args.action == "upgrade":
            old = deploy(profile, root=args.root)
            print(f"Updated {harness.revision}. Previous runtime: {old}")
        else:
            board = harness.connect(args.url)
            if args.action == "status":
                print(json.dumps(board.status(), indent=2))
            else:
                board.pair(getpass.getpass("One-use invitation from the handset: "))
                if args.action == "backup":
                    backup(board, args.file)
                else:
                    restore(board, profile, args.file, args.centers_verified)
    except KeyboardInterrupt:
        return
    except (
        ValueError,
        KeyError,
        TypeError,
        OSError,
        ControllerError,
        subprocess.CalledProcessError,
        http.client.HTTPException,
    ) as exc:
        parser.error(str(exc))
