"""Compare specialist setups against the shipped gait on new terrain seeds."""

import csv
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from center.sim import Simulation
from tools.terrain import score


def test(filename):
    setup = json.loads(filename.read_text())
    sim = Simulation("fb", setup["world"])
    rows = []
    for tag, g in [("baseline", sim.gait), ("specialist", setup["gait"])]:
        for seed in range(824500, 824530):
            _, ok, travel = score(
                sim, g, seed, 8.0, filename.name.startswith("threshold")
            )
            rows.append(
                {
                    "setup": filename.stem,
                    "controller": tag,
                    "seed": seed,
                    "passed": ok,
                    "fallen": sim.fallen,
                    "distance": travel,
                }
            )
        group = rows[-30:]
        print(
            filename.stem,
            tag,
            sum(a["passed"] for a in group),
            sum(a["fallen"] for a in group),
            np.median([a["distance"] for a in group]) / 8,
            flush=True,
        )
    return rows


if __name__ == "__main__":
    with ProcessPoolExecutor(4) as pool:
        rows = [
            a
            for group in pool.map(test, sorted(Path("evidence/terrain").glob("*.json")))
            for a in group
        ]
    with Path("evidence/specialists.csv").open("w") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
