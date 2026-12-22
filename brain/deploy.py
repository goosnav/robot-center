"""Install or replace a board runtime. All persistent configuration lives outside /opt."""

import json
import os
import platform
import shutil
import subprocess
import tempfile
from pathlib import Path

from .controller import Controller
from .provision import ROBOTS, build_seed, write_private

BASE = Path(__file__).resolve().parents[1]


def check_identity(profile, other):
    if (
        other.get("robot") != profile["id"]
        or other.get("revision") != profile["revision"]
    ):
        raise ValueError("Wrong board or revision. No files changed.")


def copy_runtime(dest):
    """A positive list keeps credentials, desktop dependencies and CAD off the board."""
    for package, names in {
        "brain": (
            "__init__",
            "api",
            "bootstrap",
            "controller",
            "motion",
            "provision",
            "sensors",
            "servo",
        ),
        "center": ("__init__", "gait"),
    }.items():
        (dest / package).mkdir(parents=True)
        for name in names:
            shutil.copyfile(
                BASE / package / (name + ".py"), dest / package / (name + ".py")
            )
    for robot, rev in ROBOTS.items():
        path = Path("robots", robot, "profile.json")
        profile = json.loads((BASE / path).read_text())
        if profile["id"] != robot or profile["revision"] != rev:
            raise ValueError(f"Incorrect profile for {robot}")
        (dest / path.parent).mkdir(parents=True)
        shutil.copyfile(BASE / path, dest / path)
    for folder in ("brain/static", "web/public/ui"):
        shutil.copytree(
            BASE / folder,
            dest / folder,
            ignore=shutil.ignore_patterns(".*", "__pycache__"),
        )


def replace_runtime(root, profile, *, install=False):
    """Stage complete code next to the previous version. Preserve it for rollback."""
    parent = root / "opt"
    state = root / "var/lib/robot-center"
    dest = parent / "robot-center"
    if not install:
        if not (dest / "brain/api.py").is_file() or not (state / "unit.json").is_file():
            raise ValueError("Expected a provisioned Robot Center installation")
        check_identity(profile, json.loads((state / "unit.json").read_text()))
        previous = json.loads(
            (dest / "robots" / profile["id"] / "profile.json").read_text()
        )
        if [d["name"] for d in previous["drives"]] != [
            d["name"] for d in profile["drives"]
        ] or previous["revision"] != profile["revision"]:
            raise ValueError(
                "Drive order or revision changed. Recommission this robot."
            )
    elif dest.exists():
        raise ValueError("Runtime exists. Use upgrade.")
    parent.mkdir(exist_ok=True)
    if not parent.resolve().is_relative_to(root.resolve()) or dest.is_symlink():
        raise ValueError("Unexpected installation path")
    with tempfile.TemporaryDirectory(prefix=".robot-update-", dir=parent) as temp:
        stage = Path(temp) / "app"
        copy_runtime(stage)
        backup = None
        if dest.exists():
            backup = (
                Path(tempfile.mkdtemp(prefix="robot-center.previous-", dir=parent))
                / "app"
            )
            dest.rename(backup)
        try:
            stage.rename(dest)
        except OSError:
            if backup:
                backup.rename(dest)
            raise
    return backup


def systemctl(*args):
    subprocess.run(["systemctl", *args], check=True)


def deploy(profile, *, install=False, root=Path("/")):
    """A LAN-only install leaves existing network and SSH settings intact."""
    root = root.resolve()
    if platform.system() != "Linux" or os.geteuid() != 0:
        raise ValueError("Run as root on Linux or use the backup and restore workflow")
    if root != Path("/"):
        if install or not root.is_mount():
            raise ValueError(
                "For offline upgrade supply the mounted Linux root partition"
            )
        return replace_runtime(root, profile)
    if not Path("/run/systemd/system").exists():
        raise ValueError("This computer must run systemd")
    if install:
        return install_lan(profile)
    state = json.loads(Path("/var/lib/robot-center/unit.json").read_text())
    check_identity(profile, state)
    running = (
        subprocess.run(
            ["systemctl", "is-active", "--quiet", "robot-center"], check=False
        ).returncode
        == 0
    )
    if running:
        board = Controller(
            "http://127.0.0.1:8080", robot=profile["id"], revision=profile["revision"]
        )
        if board.status()["armed"]:
            raise ValueError("Stop active control before upgrading")
        systemctl("stop", "robot-center")
    try:
        return replace_runtime(root, profile)
    finally:
        if running:
            systemctl("start", "robot-center")


def install_lan(profile):
    import pwd

    state = Path("/var/lib/robot-center")
    units = Path("/etc/systemd/system")
    names = ("robot-center.service", "robot-poweroff.path", "robot-poweroff.service")
    if (
        state.exists()
        or Path("/opt/robot-center").exists()
        or any((units / n).exists() for n in names)
    ):
        raise ValueError("This system already has board files. Use upgrade.")
    subprocess.run(
        ["/usr/bin/python3", "-c", "import fastapi, uvicorn, websockets, serial"],
        check=True,
    )
    try:
        user = pwd.getpwnam("robotcenter")
    except KeyError:
        subprocess.run(
            [
                "useradd",
                "--system",
                "--user-group",
                "--home-dir",
                str(state),
                "--shell",
                "/usr/sbin/nologin",
                "robotcenter",
            ],
            check=True,
        )
        user = pwd.getpwnam("robotcenter")
    if user.pw_uid == 0 or user.pw_shell != "/usr/sbin/nologin":
        raise ValueError("Use a dedicated, unprivileged robotcenter account")
    replace_runtime(Path("/"), profile, install=True)
    state.mkdir(mode=0o700)
    seed, code = build_seed(profile["id"])
    write_private(
        state / "unit.json",
        {
            "robot": profile["id"],
            "revision": profile["revision"],
            "name": profile["id"],
            "wiring": [d["name"] for d in profile["drives"]],
            "radio": False,
        },
    )
    write_private(
        state / "access.json", {"tokens": [], "pair_digest": seed["pair_digest"]}
    )
    for item in [*state.iterdir(), state]:
        os.chown(item, user.pw_uid, user.pw_gid)
    for name in names:
        body = (BASE / "brain/systemd" / name).read_text()
        # The full image's boot-seed and radio services are intentionally absent here.
        if name == "robot-center.service":
            body = body.replace(
                "Requires=robot-seed.service\nAfter=robot-seed.service",
                "After=network.target",
            )
        (units / name).write_text(body)
    print(f"Keep this one-time pairing code private: {code}", flush=True)
    systemctl("daemon-reload")
    systemctl("enable", "--now", "robot-center.service", "robot-poweroff.path")
