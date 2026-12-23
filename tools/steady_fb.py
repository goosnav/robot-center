"""Reduce FB-V12 falls by tuning the two signed residuals independently."""

import json
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from pathlib import Path

import numpy as np

from center.sim import Simulation
from tools.campaign import write
from tools.steps import measure

ROOT = Path("evidence/originals")


def change(base, delta, direction):
    gait = deepcopy(base)
    for i, row in enumerate(gait["policy"]):
        # At full command FB has signed input f = -direction. Each pair cancels
        # for the opposite command. No shift to the other side's control trace.
        for j, (bias, feature) in enumerate(((0, 5), (2, 7))):
            offset = float(delta[2 * i + j]) / 2
            row[bias] += offset
            row[feature] -= offset * direction
    return gait


def train(seed):
    direction = 1 if seed % 2 else -1
    base = json.loads((ROOT / "reverse/fb-1825.json").read_text())["gait"]
    rng = np.random.default_rng(seed)
    sim = Simulation("fb-original")

    def score(z, seeds, duration):
        g = change(base, z, direction)
        scores = []
        for key in seeds:
            m = measure(sim, g, direction, key, duration)
            value = 0.24 * m["score"] + 1.8 * m["passed"] - 0.2 * abs(m["yaw"])
            if m["failed"]:
                value = -4.0
            scores.append(value)
        return float(np.mean(scores) + 0.17 * min(scores))

    mu = np.zeros(12)
    best = mu.copy()
    sd = np.full(12, 0.13 if seed % 4 < 2 else 0.055)
    validation = np.arange(5225, 5237)
    merit = score(mu, validation, 6)
    history = [merit]
    for i in range(36):
        sample = rng.normal(mu, sd, (12, 12))
        sample[0] = best
        keys = rng.integers(1000, 500000, 3)
        order = sorted(sample, key=lambda x: -score(x, keys, 4.6))
        mu = mu * 0.25 + 0.75 * np.mean(order[:4], axis=0)
        sd = np.maximum(0.008, 0.46 * sd + 0.53 * np.std(order[:4], axis=0))
        c = score(order[0], validation, 6)
        history.append(c)
        if c > merit:
            merit = c
            best = order[0].copy()
        write(
            ROOT / f"steady-{seed}.json",
            {
                "direction": direction,
                "delta": best.tolist(),
                "score": merit,
                "history": history,
            },
        )
    print(seed, direction, merit, flush=True)


def rank(candidate):
    cfg = json.loads(candidate.read_text())
    direction = cfg["direction"]
    base = json.loads((ROOT / "reverse/fb-1825.json").read_text())["gait"]
    g = change(base, cfg["delta"], direction)
    nominal = measure(Simulation("fb-original"), g, direction, None, 8.0)
    sim = Simulation("fb-original")
    tests = [measure(sim, g, direction, key, 7.0) for key in range(51340, 51370)]
    return (
        int(nominal["passed"]),
        -sum(t["failed"] for t in tests),
        sum(t["passed"] for t in tests),
        round(float(np.mean([t["score"] for t in tests])), 4),
    )


def select(pool):
    choices = sorted(ROOT.glob("steady-*.json"))
    scores = {p.name: score for p, score in zip(choices, pool.map(rank, choices))}
    g = json.loads((ROOT / "reverse/fb-1825.json").read_text())["gait"]
    picks = []
    for d in [1, -1]:
        names = [p.name for p in choices if json.loads(p.read_text())["direction"] == d]
        winner = max(names, key=scores.get)
        picks.append(winner)
        g = change(g, json.loads((ROOT / winner).read_text())["delta"], d)
        print(winner, scores[winner], flush=True)
    write(ROOT / "steady.json", {"gait": g, "selections": picks, "validation": scores})


if __name__ == "__main__":
    with ProcessPoolExecutor(6) as pool:
        list(pool.map(train, range(5710, 5716)))
        select(pool)
