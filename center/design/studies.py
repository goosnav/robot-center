"""Bounded local workers. Checkpoints contain JSON, never executable optimizer state."""

import copy
import multiprocessing as mp
import os
import re
import shutil
import threading
import time
import uuid
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor

import mujoco

from ..jobs import read, write
from ..sim import bounded
from .spec import validate

ENGINE_VERSION = "1.3-mujoco-" + mujoco.__version__


def worker_init():
    for var in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "VECLIB_MAXIMUM_THREADS"):
        os.environ[var] = "1"


def integer(v, lo, hi):
    if type(v) != int or not lo <= v <= hi:
        raise ValueError(f"Use a whole number from {lo} to {hi}")
    return v


class Studies:
    def __init__(self, root):
        self.root = root
        root.mkdir(exist_ok=True, parents=True)
        self.lock = threading.RLock()
        self.thread = ThreadPoolExecutor(max_workers=1)
        self.active = None
        self.stop = threading.Event()
        for path in root.glob("*.json"):
            r = read(path)
            if r["status"] == "running":
                r.update(
                    status="paused", message="Recovered at last completed generation"
                )
                write(path, r)

    def _path(self, key):
        if not re.fullmatch("[0-9a-f]{16}", key):
            raise ValueError("Invalid study")
        return self.root / (key + ".json")

    def _load(self, key):
        run = read(self._path(key))
        if not run:
            raise ValueError("Unknown study")
        return run

    def list(self):
        with self.lock:
            return [
                {k: r[k] for k in ("id", "status", "name")}
                for r in (
                    read(f)
                    for f in sorted(
                        self.root.glob("*.json"),
                        key=lambda p: p.stat().st_mtime,
                        reverse=True,
                    )
                )
            ]

    def get(self, key):
        with self.lock:
            r = self._load(key)
            r.pop("state", None)
            r["compatible"] = r.get("engineVersion") == ENGINE_VERSION
            if self.active == key:
                r["elapsed"] = min(
                    r["seconds"], self.offset + time.monotonic() - self.started
                )
            return r

    def _launch(self, r):
        if self.active:
            raise ValueError("Pause the current study before starting another")
        self.stop.clear()
        self.active = r["id"]
        self.started = time.monotonic()
        self.offset = r["elapsed"]
        r.update(status="running", message="Evaluating local population")
        write(self._path(self.active), r)
        self.future = self.thread.submit(self._work, copy.deepcopy(r))
        return self.get(r["id"])

    def start(self, body):
        from .challenges import plan
        from .search import layouts

        s = validate(body["spec"])
        mode = body.get("discovery", "discover")
        if mode not in ("both", "novel", "families", "discover", "invent", "scratch"):
            raise ValueError("Unknown search mode")
        if mode == "novel" and s["base"] not in ("walker", "auto"):
            raise ValueError("Open linkage synthesis needs a walking base")
        if mode == "families" and s["linkage"] == "novel":
            raise ValueError("Select automatic or established linkage")
        # Reject impossible motor budgets before launching workers.
        layouts(s, mode)
        run = {
            "version": 1,
            "engineVersion": ENGINE_VERSION,
            "id": uuid.uuid4().hex[:16],
            "name": s["name"],
            "spec": s,
            "seconds": bounded(body.get("seconds", 300), 1, 86400),
            "seed": integer(body.get("seed", 42), 0, 2**31 - 1),
            "workers": integer(body.get("workers", 4), 1, 8),
            "discovery": mode,
            **plan(s, body),
            "learning": body.get("learning", False) is True,
            "tested": 0,
            "generation": 0,
            "history": [],
            "candidates": [],
            "elapsed": 0.0,
            "state": {},
        }
        with self.lock:
            return self._launch(run)

    def change(self, key, action, body):
        with self.lock:
            r = self._load(key)
            if (
                action in ("resume", "extend")
                and r.get("engineVersion") != ENGINE_VERSION
            ):
                raise ValueError(
                    "Model has changed. Start a new study from this concept."
                )
            if action == "resume" and r["status"] in ("paused", "failed"):
                return self._launch(r)
            if action == "extend" and r["status"] in ("complete", "paused", "failed"):
                r["seconds"] = max(r["elapsed"], r["seconds"]) + bounded(
                    body["seconds"], 1, 86400
                )
                return self._launch(r)
            if action in ("pause", "cancel") and r["status"] in ("running", "paused"):
                if self.active == key:
                    self.stop.set()
                r.update(
                    status="paused" if action == "pause" else "cancelled",
                    message="Saved at generation boundary",
                )
                write(self._path(key), r)
                future = self.future if self.active == key else None
            else:
                raise ValueError("Action unavailable for current study")
        # Return only after this worker releases its pool. Resume is then immediate.
        if future:
            future.result()
        return self.get(key)

    def _work(self, r):
        path = self._path(r["id"])
        deadline = self.started + r["seconds"] - self.offset
        error = ""
        try:
            from .search import advance, finalize

            last_save = 0.0
            with ProcessPoolExecutor(
                max_workers=r["workers"],
                mp_context=mp.get_context("spawn"),
                initializer=worker_init,
            ) as pool:
                while not self.stop.is_set() and time.monotonic() < deadline:
                    if shutil.disk_usage(self.root).free < 128 * 1024**2:
                        raise ValueError("Low free disk space")
                    advance(r, pool, self.stop)
                    with self.lock:
                        if self.stop.is_set():
                            break
                        r["elapsed"] = time.monotonic() - self.started + self.offset
                        # Bound SSD write volume on long runs, always save the first generation.
                        if time.monotonic() - last_save >= 1.0:
                            write(path, r)
                            last_save = time.monotonic()
                    # Leave part of the budget for a separate validation set.
                    if deadline - time.monotonic() < min(
                        20, max(0.1, (r["seconds"] - self.offset) * 0.20)
                    ):
                        break
                if not self.stop.is_set():
                    finalize(r, pool, self.stop, deadline)
        except (
            ImportError,
            ArithmeticError,
            RuntimeError,
            OSError,
            ValueError,
            TypeError,
            KeyError,
            IndexError,
            AssertionError,
        ) as exc:
            error = str(exc)[:240] or type(exc).__name__
        finally:
            with self.lock:
                if self.stop.is_set():
                    r = read(path)
                    if r["status"] == "running":
                        r["status"] = "paused"
                elif error:
                    r = read(path)
                    r.update(status="failed", message=error)
                else:
                    r["status"] = "complete"
                r["elapsed"] = time.monotonic() - self.started + self.offset
                try:
                    write(path, r)
                finally:
                    self.active = None

    def close(self):
        self.stop.set()
        self.thread.shutdown(wait=True)
