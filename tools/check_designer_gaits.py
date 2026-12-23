"""Evaluate the editor's stock articulated concepts on fixed, separate trial seeds.

Run from the repository root with python -m tools.check_designer_gaits.
The output is one CSV row per trial, including unsuccessful trials.
"""

import csv
import sys

import numpy as np

from center.design.engine import trial
from center.design.starts import STARTS


def evaluate():
    extra = (
        np.random.default_rng(103772).choice(2**31 - 2**20, 20, replace=False) + 2**20
    )
    trials = [("flat", seed, {}) for seed in [*range(731250, 731275), *extra.tolist()]]
    for name, terrain in (("uphill", {"slope": 3}), ("threshold", {"obstacle": 0.003})):
        trials.extend((name, seed, terrain) for seed in range(731275, 731285))
    for linkage, tasks in STARTS.items():
        for task, counts in tasks.items():
            for legs, params in counts.items():
                spec = dict(
                    params, task=task, linkage=linkage, legs=int(legs), motors=0
                )
                for name, seed, terrain in trials:
                    r = trial(spec | terrain, seed=seed)
                    fail = r["report"]["violations"]
                    conditions = r["conditions"]
                    yield {
                        "linkage": linkage,
                        "legs": legs,
                        "task": task,
                        "terrain": name,
                        "seed": seed,
                        "friction": round(conditions["friction"], 5),
                        "mass_scale": round(conditions["massScale"], 5),
                        "torque_Nm": round(conditions["torque"], 5),
                        "forward_in": round(r["distance"] / 0.0254, 3),
                        "min_steps_per_leg": min(r["stepsByLeg"]),
                        "steps": r["steps"],
                        "flights": r["flights"],
                        "forward_flight_landings": r["flightLandings"],
                        "longest_flight_ms": round(r["airborne"] * 1000),
                        "energy_Wh": round(r["wh"], 6),
                        "outcome": " / ".join(fail) or r["reason"],
                    }


if __name__ == "__main__":
    rows = list(evaluate())
    writer = csv.DictWriter(sys.stdout, fieldnames=rows[0], lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)
