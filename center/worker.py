"""Line-delimited, one epoch per request. No filesystem authority in requests."""

import json
import sys

from .learn import benchmark, epoch
from .sim import Simulation


def train(run):
    sim = Simulation(run["robot"], run["world"])
    g = run["initial"]
    method = run["method"]
    state = run["checkpoint"]
    seed = run["seed"]
    best = run["best"] or g
    best_score = benchmark(sim, best, seed + 100000)["score"]
    for i in range(run["epoch"], run["epochs"]):
        proposal, state = epoch(sim, g, method, seed, i, state)
        metrics = benchmark(sim, proposal, seed + 100000)
        if metrics["score"] > best_score:
            best_score = metrics["score"]
            best = proposal
        yield {
            "epoch": i + 1,
            "checkpoint": state,
            "best": best,
            "bestScore": best_score,
            "metrics": dict(epoch=i + 1, **metrics),
        }


if __name__ == "__main__":
    run = json.loads(sys.stdin.readline())
    for result in train(run):
        print(json.dumps(result, allow_nan=False), flush=True)
        if sys.stdin.readline().strip() != "next":
            break
