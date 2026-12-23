"""Refine FB-V12 support and yaw with small phase-dependent residual actions."""

import json
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from pathlib import Path

import numpy as np

from center.learn import evaluate
from center.sim import Simulation
from tools.campaign import write
from tools.steps import measure

OUT = Path("evidence/originals")


def search(seed):
    s = Simulation("fb-original")
    turning = seed in (1730, 1731)
    initial = 1601 if turning else 1605
    g = json.loads((OUT / f"fb-original-{initial}.json").read_text())["trials"]["cem"][
        "best"
    ]
    rng = np.random.default_rng(seed)
    n = 15 if turning else 21
    mu = np.zeros(n + 1)
    mu[-1] = g["params"]["hz"] if seed % 2 else (1.45 if turning else 1.75)
    sd = np.full(n + 1, 0.25)
    if seed % 2:
        sd[:] = 0.16

    def candidate(x):
        q = deepcopy(g)
        q["params"]["hz"] = float(np.clip(x[-1], 0.4, 2.5))
        q["policy"] = []
        for side in (1, -1):
            for j, w in enumerate(x[:15].reshape(3, 5)):
                parity = side if j == 0 else 1
                row = w * [1, side, side, 1, 1] * parity
                q["policy"].append(row.tolist() + [0.0] * 5)
                if not turning:
                    q["policy"][-1][5] = float(x[15 + j] * parity)
                    q["policy"][-1][7] = float(x[18 + j] * parity * side)
        return q

    def merit(x, keys, seconds):
        q = candidate(x)
        scores = []
        for i, key in enumerate(keys):
            d = 1 if i % 2 == 0 else -1
            if turning:
                m = evaluate(s, q, {"forward": 0, "turn": d}, seconds, key)
                val = (
                    m["turn"] * d - 1.4 * abs(m["distance"]) - abs(m["lateral"])
                ) / seconds
                if m["fallen"] or m["peakClosure"] > 0.002:
                    val = -4
            else:
                m = measure(s, q, d, key, seconds)
                val = m["score"]
                if not m["failed"]:
                    val += (
                        0.3 * (m["speed"] > 0.007)
                        + 0.1 * m["passed"]
                        - 0.04 * abs(m["yaw"])
                    )
            scores.append(val)
        return float(0.67 * np.mean(scores) + 0.33 * min(scores))

    winner = mu.copy()
    best = -100
    history = []
    for step in range(60):
        sample = np.clip(rng.normal(mu, sd, (14, len(mu))), -2.5, 2.5)
        sample[0] = winner
        sample[1] = mu
        seeds = rng.integers(1, 200000, 2)
        order = sorted(sample, key=lambda x: -merit(x, seeds, 3.8))
        mu = 0.17 * mu + 0.83 * np.mean(order[:5], axis=0)
        sd = np.maximum(0.03, 0.54 * sd + 0.49 * np.std(order[:5], axis=0))
        score = merit(order[0], [701, 302, 115, 891, 621, 430], 6)
        history.append(score)
        if score > best:
            best = score
            winner = order[0].copy()
        write(
            OUT / f"support-{seed}.json",
            {"best": best, "gait": candidate(winner), "history": history, "seed": seed},
        )
    print(seed, best, flush=True)


if __name__ == "__main__":
    with ProcessPoolExecutor(6) as pool:
        list(pool.map(search, range(1726, 1732)))
