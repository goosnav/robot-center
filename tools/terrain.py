"""Separate forward-only terrain specialists. These never replace a factory gait."""

import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from center.learn import evaluate
from center.sim import DEFAULT_WORLD, Simulation
from tools.campaign import write


def score(sim, g, seed, seconds, bar):
    m = evaluate(sim, g, {"forward": 1.0, "turn": 0.0}, seconds, seed)
    if m["fallen"] or m["peakClosure"] > 0.002:
        return -3.0, False, m["distance"]
    distance = m["distance"]
    landed = min(sim.d.geom_xpos[sim.feet, 0]) - sim.m.geom_size[sim.feet[0], 0]
    passed = (landed > 0.23 if bar else distance > 0.005 * seconds) and abs(
        m["turn"]
    ) < 1.0
    merit = (
        distance * 5
        - 2.2 * abs(m["lateral"])
        - 0.35 * abs(m["turn"])
        - 0.008 * m["energy"]
    )
    if bar:
        merit += float(landed - 0.05) + 0.35 * passed
    return float(merit), bool(passed), float(distance)


def search(args):
    kind, idx, seed, deadline = args
    folder = Path("terrain")
    bar = kind == "threshold"
    world = DEFAULT_WORLD.copy()
    if bar:
        world["obstacles"] = [
            {"kind": "box", "x": 0.215, "y": 0, "w": 0.03, "d": 1, "h": 0.003, "yaw": 0}
        ]
    else:
        world["friction"] = 0.42
    s = Simulation("fb", world)
    g = s.profile["gaits"][idx]
    opt = s.profile["parameters"]
    rng = np.random.default_rng(seed)
    lo = np.array([d["min"] for d in opt.values()])
    hi = np.array([d["max"] for d in opt.values()])
    x = np.array([g["params"][k] for k in opt])

    def unpack(row):
        return {
            **g,
            "params": dict(zip(opt, map(float, row))),
            "name": "FB · " + kind + " trial",
        }

    best = x.copy()

    def valid(row):
        runs = [score(s, unpack(row), v, 8.0, bar) for v in [601, 98, 782, 44, 335]]
        return [sum(r[1] for r in runs), float(np.mean([r[0] for r in runs]))]

    history = []
    path = folder / f"{kind}-{seed}.json"
    merit = valid(best)
    dev = 0.09 * (hi - lo)
    for i in range(35):
        if time.time() > deadline:
            break
        sample = np.clip(rng.normal(x, dev, (12, len(lo))), lo, hi)
        sample[0] = best
        v = int(rng.integers(200000))
        sample = sorted(sample, key=lambda row: -score(s, unpack(row), v, 6.0, bar)[0])
        x = 0.2 * x + 0.8 * np.mean(sample[:4], 0)
        dev = np.maximum(0.018 * (hi - lo), 0.5 * dev + 0.5 * np.std(sample[:4], 0))
        value = valid(sample[0])
        if value > merit:
            merit = value
            best = sample[0]
        history.append(value)
        write(
            path,
            {
                "gait": unpack(best),
                "world": world,
                "robot": "fb",
                "version": 1,
                "revision": "fb-v13",
                "merit": merit,
                "history": history,
                "seed": seed,
            },
        )
    print(path, merit, flush=True)


if __name__ == "__main__":
    Path("terrain").mkdir(exist_ok=True)
    with ProcessPoolExecutor(4) as pool:
        end = time.time() + 1200
        list(
            pool.map(
                search,
                [
                    (kind, idx, 411 + idx + (20 if kind == "threshold" else 0), end)
                    for kind in ["threshold", "low grip"]
                    for idx in [0, 1]
                ],
            )
        )
