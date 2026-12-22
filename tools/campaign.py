"""Parallel research campaign. One bounded budget per robot including restarts."""

import argparse
import hashlib
import json
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from center.gait import presets
from center.learn import benchmark, epoch
from center.sim import ROBOTS, Simulation


def write(path, value):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(value, allow_nan=False, separators=(",", ":")) + "\n")
    tmp.replace(path)


def assess(sim, candidate, seeds, seconds=4):
    rows = [benchmark(sim, candidate, seed, seconds) for seed in seeds]
    return {
        "score": float(np.mean([row["score"] for row in rows])),
        "falls": sum(row["falls"] for row in rows),
        "speed": float(np.median([row["speed"] for row in rows])),
    }


def run(job):
    robot, idx, seed, limit, folder, deadline = job
    sim = Simulation(robot)
    sim.profile.pop("steering", None)
    initial = presets(robot, sim.profile["revision"])[idx]
    file = folder / f"{robot}-{idx}-{seed}.json"
    if file.exists():
        data = json.loads(file.read_text())
        if (
            data["model"]
            != hashlib.sha256((ROBOTS / robot / "scene.xml").read_bytes()).hexdigest()
            or data["initial"] != initial
        ):
            raise ValueError(
                "New model or initial controller. Use a new campaign folder."
            )
    else:
        data = {
            "robot": robot,
            "revision": sim.profile["revision"],
            "seed": seed,
            "initial": initial,
            "model": hashlib.sha256(
                (ROBOTS / robot / "scene.xml").read_bytes()
            ).hexdigest(),
            "trials": {},
            "status": "running",
        }
    print("Start", file, flush=True)
    for method in ("cma", "ppo"):
        if method == "ppo" and idx not in (0, 2, 3):
            continue
        start = initial if method == "cma" else data["trials"]["cma"]["best"]
        if method not in data["trials"]:
            baseline = assess(sim, start, [642, 834], 4.0)
            data["trials"][method] = {
                "best": start,
                "best_metrics": baseline,
                "history": [],
                "state": {},
                "last": 0,
            }
        stage = data["trials"][method]
        cap = limit if method == "cma" else limit * 2
        for i in range(len(stage["history"]), cap):
            if time.time() >= deadline or (folder / "stop").exists():
                data["status"] = "stopped"
                write(file, data)
                return
            if i - stage["last"] >= 32 and i >= 40:
                break
            g, stage["state"] = epoch(sim, start, method, seed, i, stage["state"])
            res = assess(sim, g, [642, 834], 4.0)
            if res["score"] > stage["best_metrics"]["score"] + 0.00025:
                stage.update(best=g, best_metrics=res, last=i)
            stage["history"].append([i, res["score"], res["speed"], res["falls"]])
            write(file, data)
        print(
            robot,
            idx,
            seed,
            method,
            len(stage["history"]),
            stage["best_metrics"],
            flush=True,
        )
    data["status"] = "complete"
    write(file, data)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("--limit", type=int, default=80)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--hours", type=float, default=3)
    args = parser.parse_args()
    args.folder.mkdir(exist_ok=True, parents=True)
    start = args.folder / "started"
    if not start.exists():
        start.write_text(str(time.time()))
    deadline = float(start.read_text()) + min(3.0, args.hours) * 3600
    jobs = [
        (r, idx, seed, args.limit, args.folder, deadline)
        for seed, idx in [(125, 4), (138, 0), (221, 3), (302, 5), (99, 2), (17, 0)]
        for r in ("hm", "fb")
    ]
    with ProcessPoolExecutor(min(6, args.workers)) as pool:
        list(pool.map(run, jobs))


if __name__ == "__main__":
    main()
