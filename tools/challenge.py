"""Stress the released controllers without tuning against these scenarios."""

import csv
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco
import numpy as np

from center.learn import evaluate
from center.sim import DEFAULT_WORLD, Simulation


def run(pair):
    r, condition = pair
    world = DEFAULT_WORLD.copy()
    if condition == "low grip":
        world["friction"] = 0.42
    if condition == "high grip":
        world["friction"] = 1.12
    if condition == "threshold":
        world["obstacles"] = [
            {"kind": "box", "x": 0.215, "y": 0, "w": 0.03, "d": 1, "h": 0.003, "yaw": 0}
        ]
    s = Simulation(r, world)
    g = s.gait
    rows = []
    for seed in range(92001, 92021):
        s.randomize(seed)
        if condition == "payload":
            # Keep the lump centered at the chassis COM. This is an added point mass.
            s.m.body_mass[s.ids["base"]] += 0.10
        if condition == "uphill":
            s.m.opt.gravity[0] -= 0.34
        mujoco.mj_setConst(s.m, s.d)
        c = {"forward": 1.0, "turn": 0.0}
        if condition == "arc":
            c["turn"] = 0.45
        a = evaluate(s, g, c, 8.0)
        success = (
            not a["fallen"]
            and a["distance"] > 0.04
            and abs(a["turn"]) < 1
            and a["peakClosure"] < 0.002
        )
        if condition == "arc":
            success = (
                not a["fallen"]
                and a["turn"] > 0.05
                and a["distance"] > 0.04
                and a["peakClosure"] < 0.002
            )
        if condition == "threshold":
            half = s.m.geom_size[s.feet[0], 0]
            success = success and min(s.d.geom_xpos[s.feet, 0]) - half > 0.23
        rows.append(
            dict(
                robot=r,
                condition=condition,
                seed=seed,
                success=bool(success),
                **{
                    k: a[k]
                    for k in (
                        "fallen",
                        "distance",
                        "lateral",
                        "turn",
                        "speed",
                        "energy",
                        "slip",
                        "peakClosure",
                        "peakTorque",
                        "steps",
                    )
                },
            )
        )
    print(
        r,
        condition,
        sum(row["success"] for row in rows),
        sum(row["fallen"] for row in rows),
        round(float(np.median([a["speed"] for a in rows])), 4),
        flush=True,
    )
    return rows


if __name__ == "__main__":
    with ProcessPoolExecutor(4) as pool:
        groups = pool.map(
            run,
            [
                (r, c)
                for r in ("hm", "fb", "hm-original", "fb-original")
                for c in [
                    "low grip",
                    "high grip",
                    "payload",
                    "uphill",
                    "threshold",
                    "arc",
                ]
            ],
        )
        rows = [row for group in groups for row in group]
    with Path("evidence/challenges.csv").open("w") as output:
        writer = csv.DictWriter(output, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
