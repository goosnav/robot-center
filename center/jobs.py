"""Atomic experiments, private pairing state and persistent training history."""

import hashlib
import io
import json
import os
import subprocess
import sys
import tarfile
import tempfile
import threading
import uuid
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from .sim import ROBOTS, ROOT, profile, validate_gait, validate_world
from .worker import train

DEFAULT_HOME = (
    Path.home()
    / ("Library/Application Support" if sys.platform == "darwin" else ".local/share")
    / "Robot Center"
)


def write(path, value):
    path.parent.mkdir(exist_ok=True, parents=True)
    with tempfile.NamedTemporaryFile("w", dir=path.parent, delete=False) as f:
        try:
            json.dump(value, f, allow_nan=False, separators=(",", ":"))
            f.flush()
            os.fsync(f.fileno())
            os.replace(f.name, path)
        finally:
            Path(f.name).unlink(missing_ok=True)


def read(path, default=None):
    return json.loads(path.read_text()) if path.exists() else default


def epochs(value):
    if type(value) is not int or not 1 <= value <= 500:
        raise ValueError("Use 1–500 epochs")
    return value


def model_hash(robot):
    return hashlib.sha256((ROBOTS / robot / "scene.xml").read_bytes()).hexdigest()


def remote_train(run):
    """Install only the public numerical worker, identified by a content hash."""
    host = os.getenv("ROBOT_CENTER_SSH", "goosnav-server-001")
    if (
        not host
        or host.startswith("-")
        or not all(c.isalnum() or c in ".-@_" for c in host)
    ):
        raise ValueError("Invalid SSH alias")
    remote = [
        "ssh",
        "-T",
        "-o",
        "BatchMode=yes",
        "-o",
        "ConnectTimeout=8",
        "-o",
        "StrictHostKeyChecking=yes",
        "-o",
        "ServerAliveInterval=8",
        "-o",
        "ServerAliveCountMax=2",
        host,
    ]
    payload = io.BytesIO()
    with tarfile.open(fileobj=payload, mode="w") as tar:
        robot = run["robot"]
        for name in [
            "center/" + n + ".py"
            for n in ("__init__", "gait", "sim", "learn", "kinematics", "worker")
        ] + [f"robots/{robot}/" + n for n in ("scene.xml", "profile.json")]:
            tar.add(ROOT / name, arcname=name)
    h = hashlib.sha256(payload.getvalue()).hexdigest()[:20]
    base = "cd ~/.local/share/robot-center/worker && "
    prepare = subprocess.run(
        remote + [base + f"mkdir -p releases/{h} && tar -xf - -C releases/{h}"],
        input=payload.getvalue(),
        capture_output=True,
        timeout=35,
        check=False,
    )
    if prepare.returncode:
        raise RuntimeError(
            "Server unavailable. Check SSH and worker installation, then resume."
        )
    with subprocess.Popen(
        remote
        + [
            base
            + f"cd releases/{h} && OPENBLAS_NUM_THREADS=1 nice -n 8 ../../.venv/bin/python -m center.worker"
        ],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        text=True,
    ) as proc:
        try:
            print(json.dumps(run), file=proc.stdin, flush=True)
            for i in range(run["epoch"], run["epochs"]):
                result = proc.stdout.readline()
                if not result:
                    raise RuntimeError(
                        "Remote worker disconnected. Resume from the latest checkpoint."
                    )
                yield json.loads(result)
                print("next", file=proc.stdin, flush=True)
        finally:
            proc.stdin.close()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.terminate()


class Store:
    def __init__(self, path=None):
        self.root = Path(path or os.getenv("ROBOT_CENTER_DATA", DEFAULT_HOME))
        self.root.mkdir(parents=True, exist_ok=True)
        self.lock = threading.RLock()
        self.executor = ThreadPoolExecutor(max_workers=2)
        self.serial = {}
        for entry in self.root.glob("run-*.json"):
            run = read(entry)
            if run["status"] in ("running", "queued"):
                run.update(
                    status="paused",
                    error="Interrupted. Resume from the latest completed epoch.",
                )
                write(entry, run)

    def path(self, id):
        if len(id) != 32 or not all(c in "0123456789abcdef" for c in id):
            raise ValueError("Unknown run")
        return self.root / f"run-{id}.json"

    def get(self, id):
        item = read(self.path(id))
        if not item:
            raise ValueError("No such experiment")
        return item

    def update(self, run):
        write(self.path(run["id"]), run)
        return run

    def library(self, robot):
        profile(robot)
        saved = read(self.root / f"{robot}.json", {"gaits": [], "worlds": []})
        runs = []
        for path in sorted(
            self.root.glob("run-*.json"), key=lambda p: p.stat().st_mtime, reverse=True
        ):
            item = read(path)
            if item["robot"] == robot:
                item.pop("checkpoint", None)
                runs.append(item)
        for item in sorted((ROOT / "examples" / robot).glob("*.json")):
            example = read(item)
            extra = validate_gait(profile(robot), example["gait"])
            if not any(g["name"] == extra["name"] for g in saved["gaits"]):
                saved["gaits"].append(extra)
        return dict(runs=runs, **saved)

    def save(self, robot, key, payload):
        p = profile(robot)
        path = self.root / f"{robot}.json"
        with self.lock:
            saved = read(path, {"gaits": [], "worlds": []})
            obj = (
                validate_gait(p, payload["gait"])
                if key == "gaits"
                else {
                    "name": str(payload["name"]).strip()[:80],
                    "world": validate_world(payload["world"]),
                }
            )
            if not obj["name"]:
                raise ValueError("Give this item a name")
            saved[key] = [obj] + [x for x in saved[key] if x["name"] != obj["name"]]
            write(path, saved)
            return obj

    def create(self, robot, body):
        p = profile(robot)
        g = validate_gait(p, body["gait"])
        method = body["method"]
        seed = body["seed"]
        if (
            method not in ("cma", "ppo")
            or type(seed) is not int
            or not 0 <= seed <= 2147483647
        ):
            raise ValueError("Check optimizer and seed")
        run = {
            "id": uuid.uuid4().hex,
            "robot": robot,
            "name": g["name"] + " · " + method.upper(),
            "method": method,
            "remote": body.get("remote") is True,
            "seed": seed,
            "initial": g,
            "world": validate_world(body["world"]),
            "revision": p["revision"],
            "modelHash": model_hash(robot),
            "epoch": 0,
            "epochs": epochs(body["epochs"]),
            "checkpoint": {},
            "best": None,
            "history": [],
            "schema": 1,
        }
        with self.lock:
            return self.queue(run)

    def queue(self, run):
        if run["modelHash"] != model_hash(run["robot"]):
            raise ValueError("Model changed. Start a new experiment.")
        run["status"] = "queued"
        run.pop("error", None)
        id = run["id"]
        serial = self.serial[id] = self.serial.get(id, 0) + 1
        self.update(run)
        self.executor.submit(self.work, id, serial)
        return run

    def action(self, id, action, body):
        with self.lock:
            run = self.get(id)
            if action in ("pause", "cancel") and (
                run["status"] in ("running", "queued")
                or (run["status"] == "paused" and action == "cancel")
            ):
                self.serial[id] = self.serial.get(id, 0) + 1
                run["status"] = "paused" if action == "pause" else "cancelled"
                return self.update(run)
            if action == "resume" and run["status"] in ("paused", "failed"):
                return self.queue(run)
            if action == "extend" and run["status"] in (
                "complete",
                "cancelled",
                "paused",
                "failed",
            ):
                run["epochs"] = run["epoch"] + epochs(body["epochs"])
                return self.queue(run)
            raise ValueError("Experiment status changed. Refresh and retry.")

    def work(self, id, serial):
        with self.lock:
            if self.serial.get(id) != serial:
                return
            run = self.get(id)
            run["status"] = "running"
            self.update(run)
        try:
            for delta in (remote_train if run["remote"] else train)(dict(run)):
                with self.lock:
                    if self.serial.get(id) != serial:
                        return
                    run["history"].append(delta.pop("metrics"))
                    run.update(delta)
                    if run["epoch"] == run["epochs"]:
                        run["status"] = "complete"
                    self.update(run)
        except Exception as exc:  # noqa: BLE001 - report worker failures to the experiment owner
            with self.lock:
                if self.serial.get(id) == serial:
                    run.update(status="failed", error=str(exc)[:240])
                    self.update(run)

    def close(self):
        with self.lock:
            for id in list(self.serial):
                if self.get(id)["status"] in ("queued", "running"):
                    self.action(id, "pause", {})
        self.executor.shutdown(wait=True, cancel_futures=True)
