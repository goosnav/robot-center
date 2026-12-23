"""Search specifically for reciprocal support and penalize sliding or ballistic flight."""

import time
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from pathlib import Path

import numpy as np

from center.sim import Simulation
from tools.campaign import write


def measure(sim, g, direction, seed, seconds):
    if seed is not None:
        sim.randomize(seed)
    else:
        sim.reset()
    sim.gait = g
    n = round(seconds / sim.period)
    hist = [0] * 4
    swaps = last = 0
    gap = 0.0
    for i in range(n):
        sim.advance({"forward": direction, "turn": 0})
        k = sim.contacts[0] + sim.contacts[1] * 2
        hist[k] += 1
        if k in (1, 2):
            swaps += int(last != k and last != 0)
            last = k
        if i % 5 == 4:
            gap = max(gap, sim.closure())
        if sim.fallen:
            break
    m = sim.metrics()
    v = direction * m["distance"] / seconds
    single = 2 * min(hist[1:3]) / n
    alternating = min(1.0, swaps / (seconds * 2.5))
    score = (
        17 * v
        + 0.53 * min(single, 0.6) * alternating
        - 1.8 * sim.slip / seconds
        - 0.026 * sim.energy / seconds
        - 0.5 * hist[0] / n
        - 4.0 * abs(m["lateral"]) / seconds
        - 0.16 * abs(m["yaw"])
    )
    if v < 0.005:
        score -= 0.6
    failed = sim.fallen or gap > 0.002
    if failed:
        score = -4.0
    return {
        "speed": float(v),
        "score": float(score),
        "single": single,
        "switches": swaps,
        "slip": sim.slip,
        "flight": hist[0] / n,
        "failed": bool(failed),
        "yaw": m["yaw"],
        "passed": bool(
            not failed
            and abs(m["yaw"]) < 1
            and single > 0.30
            and swaps >= seconds * 1.5
            and v > 0.01
        ),
    }


def path(p, base, x):
    g = deepcopy(base)
    g["name"] = "Alternating support"
    g["kind"] = "walk"
    g["params"] = {
        k: float(max(v["min"], min(v["max"], z))) for (k, v), z in zip(p.items(), x)
    }
    weights = x[len(p) :].reshape(3, 5)
    g["policy"] = []
    for side in [1, -1]:
        for j, w in enumerate(weights):
            row = w * [1, side, side, 1, 1] * (side if j == 0 else 1)
            g["policy"].append(row.tolist() + [0.0] * 5)
    return g


def search(job):
    seed, deadline, *source = job
    rng = np.random.default_rng(seed)
    s = Simulation(source[0] if source else "fb")
    p = s.profile["parameters"]
    g = s.profile["gaits"][0]
    m0 = np.array([g["params"][k] for k in p] + [0.0] * 15)
    low = np.array([a["min"] for a in p.values()] + [-2.0] * 15)
    high = np.array([a["max"] for a in p.values()] + [2.0] * 15)
    sd = np.array([0.26, 0.20, 0.04, 0.13, 0.34, 0.34, 0.08, 0.50, 0.21] + [0.38] * 15)
    mu = m0.copy()
    if seed % 3 == 1:
        mu[:9] = [2.42, 0.64, 0.5, 0.0, 0.28, 0.08, 0.4, 0.70, -0.29]
    if seed % 3 == 2:
        mu[:9] = [1.98, 0.8, 0.5, -0.10, -0.21, 0.13, 0.5, -0.7, 0.12]
    file = (Path(source[1]) if source else Path("steps")) / f"fb-{seed}.json"
    trace = []
    best = -100
    winner = mu.copy()
    for i in range(68):
        if time.time() >= deadline:
            break
        sample = np.clip(rng.normal(mu, sd, (17, len(mu))), low, high)
        sample[0] = winner
        sample[1] = mu
        condition = int(rng.integers(200000))
        rated = sorted(
            sample, key=lambda x: -measure(s, path(p, g, x), 1, condition, 3.2)["score"]
        )
        elite = rated[:5]
        mu = 0.15 * mu + 0.85 * np.mean(elite, axis=0)
        sd = np.maximum(0.013 * (high - low), 0.5 * sd + 0.53 * np.std(elite, axis=0))
        candidate = path(p, g, rated[0])
        tests = [measure(s, candidate, 1, t, 5.0) for t in [147, 182, 345, 494]]
        scores = [t["score"] for t in tests]
        merit = (
            0.65 * np.mean(scores)
            + 0.35 * min(scores)
            + 0.12 * sum(t["passed"] for t in tests)
        )
        trace.append(
            [
                float(merit),
                float(np.mean([t["speed"] for t in tests])),
                float(np.mean([t["single"] for t in tests])),
            ]
        )
        if merit > best:
            best = merit
            winner = rated[0].copy()
            print(seed, i, trace[-1], flush=True)
        write(
            file,
            {
                "best": float(best),
                "history": trace,
                "gait": path(p, g, winner),
                "seed": seed,
            },
        )


if __name__ == "__main__":
    Path("steps").mkdir(exist_ok=True)
    with ProcessPoolExecutor(6) as pool:
        end = time.time() + 1200
        list(pool.map(search, [(seed, end) for seed in range(100, 106)]))
