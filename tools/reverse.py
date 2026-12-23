"""Fit the reverse command component of an existing forward actor."""

import json
import time
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from pathlib import Path

import numpy as np

from center.sim import Simulation
from tools.campaign import write
from tools.steps import measure


def adapt(g, values, sign=-1):
    result = deepcopy(g)
    result["name"] = "Reciprocal stride"
    for idx, row in enumerate(result["policy"]):
        side = 1 if idx < 3 else -1
        j = idx % 3
        for source, cmd in [(0, 5), (2, 7)]:
            val = values[j * 2 + int(source == 2)] / 2
            if (j == 0) == (source == 0):
                val *= side
            # Cancel the signed feature for the body-forward command.
            row[source] += float(val)
            row[cmd] -= float(val) * sign
    return result


def search(job):
    source, seed, deadline, *paths = job
    base = json.loads(source.read_text())["gait"]
    sim = Simulation(paths[0] if paths else "fb")
    rng = np.random.default_rng(seed)
    mu = np.zeros(6)
    sd = np.full(6, 1.05)
    best = -20
    winner = mu.copy()
    trace = []
    for i in range(48):
        if time.time() > deadline:
            break
        sample = np.clip(rng.normal(mu, sd, (13, 6)), -4, 4)
        sample[0] = winner
        v = int(rng.integers(200000))
        rated = sorted(
            sample,
            key=lambda x: (
                -measure(
                    sim, adapt(base, x, sim.profile.get("forwardSign", 1)), -1, v, 3.2
                )["score"]
            ),
        )
        elite = rated[:4]
        mu = 0.17 * mu + 0.83 * np.mean(elite, axis=0)
        sd = np.maximum(0.07, 0.5 * sd + 0.52 * np.std(elite, axis=0))
        g = adapt(base, rated[0], sim.profile.get("forwardSign", 1))
        tests = [measure(sim, g, -1, t, 4.8) for t in [532, 784, 1251, 2251]]
        scores = [t["score"] for t in tests]
        merit = (
            0.65 * np.mean(scores)
            + 0.35 * min(scores)
            + 0.12 * sum(t["passed"] for t in tests)
        )
        trace.append(float(merit))
        if merit > best:
            best = merit
            winner = rated[0].copy()
            print(source.stem, i, round(float(best), 3), flush=True)
        write(
            (Path(paths[1]) if paths else Path("reverse")) / (source.stem + ".json"),
            {
                "best": float(best),
                "history": trace,
                "gait": adapt(base, winner, sim.profile.get("forwardSign", 1)),
                "seed": seed,
            },
        )


if __name__ == "__main__":
    Path("reverse").mkdir(exist_ok=True)
    with ProcessPoolExecutor(5) as pool:
        end = time.time() + 600
        list(
            pool.map(
                search,
                [
                    (Path(f"steps/fb-{seed}.json"), seed + 300, end)
                    for seed in [105, 102, 104, 103, 100]
                ],
            )
        )
