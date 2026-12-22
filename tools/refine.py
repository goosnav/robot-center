"""Search for consistent forward and yaw response across multiple conditions."""

import argparse
import math
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from center.learn import evaluate
from center.sim import Simulation
from tools.campaign import write
from tools.select import gather


def objective(sim, candidate, turn, seeds, seconds):
    samples = []
    falls = 0
    for i, seed in enumerate(seeds):
        left = 1 if i % 2 == 0 else -1
        f = 0 if turn else (1 if i % 3 != 2 else -1)
        m = evaluate(
            sim, candidate, {"forward": f, "turn": left if turn else 0}, seconds, seed
        )
        if m["fallen"] or m["peakClosure"] > 0.002:
            falls += 1
            samples.append(-3.0)
            continue
        power = m["energy"] / seconds
        err = abs(m["lateral"])
        if turn:
            score = 1.3 * m["turn"] * left - 2 * math.hypot(err, m["distance"])
        else:
            score = 18 * m["distance"] * f - 4 * err - 0.38 * abs(m["turn"])
        samples.append(score / seconds - 0.006 * power)
    return float(np.mean(samples) * 0.66 + min(samples) * 0.34), falls


def train(job):
    robot, initial, name, turn, seed, deadline, folder = job
    sim = Simulation(robot)
    params = sim.profile["parameters"]
    low = np.array([a["min"] for a in params.values()])
    span = np.array([a["max"] for a in params.values()]) - low

    def encode(g):
        return (np.array([g["params"][k] for k in params]) - low) / span

    def decode(x):
        return {
            **initial,
            "params": {
                k: float(np.clip(v, a["min"], a["max"]))
                for (k, a), v in zip(params.items(), low + x * span)
            },
        }

    rng = np.random.default_rng(seed)
    mu = encode(initial)
    sd = 0.11 * np.ones_like(mu)
    valid = [None, 723, 122, 965, 344, 511]
    score, falls = objective(sim, initial, turn, valid, 5.0)
    stage = {
        "best": initial,
        "history": [],
        "best_metrics": {"score": score, "falls": falls},
    }
    data = {
        "robot": robot,
        "initial": initial,
        "seed": seed,
        "source": name,
        "trials": {"cem": stage},
        "status": "running",
    }
    path = folder / (robot + "-" + str(seed) + ".json")
    for epoch in range(42):
        if time.time() > deadline or (folder / "stop").exists():
            break
        seeds = [int(rng.integers(1, 100000)) for _ in range(2 if turn else 3)]
        x = np.clip(rng.normal(mu, sd, (10, len(mu))), 0, 1)
        x[0] = encode(stage["best"])
        ranking = sorted(
            range(len(x)),
            key=lambda i: -objective(sim, decode(x[i]), turn, seeds, 3.6)[0],
        )
        top = x[ranking[:4]]
        mu = 0.25 * mu + 0.75 * top.mean(0)
        sd = np.maximum(0.013, 0.4 * sd + 0.6 * top.std(0))
        g = decode(x[ranking[0]])
        v, f = objective(sim, g, turn, valid, 5.0)
        if v > score:
            score = v
            stage.update(best=g, best_metrics={"score": v, "falls": f})
        stage["history"].append([epoch, v, f])
        write(path, data)
    data["status"] = "complete"
    write(path, data)
    print(path, stage["best_metrics"], flush=True)


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("source", nargs="+", type=Path)
    cli.add_argument("--out", type=Path, required=True)
    args = cli.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    jobs = []
    for i, (r, origin) in enumerate(
        [
            ("fb", "trial2-fb-4-125"),
            ("fb", "trial2-fb-3-221"),
            ("hm", "trial1-hm-4-58"),
            ("fb", "trial1-fb-3-43"),
            ("hm", "trial1-hm-0-74"),
            ("fb", "trial2-fb-0-138"),
            ("hm", "trial2-hm-4-125"),
            ("fb", "trial1-fb-4-58"),
        ]
    ):
        g = gather(args.source, r)[origin + "-cma"]
        jobs.append(
            (r, g, origin, g["kind"] == "turn", 470 + i, time.time() + 1800, args.out)
        )
    with ProcessPoolExecutor(5) as pool:
        list(pool.map(train, jobs))
