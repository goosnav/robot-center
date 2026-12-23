"""Budget-constrained limb synthesis and inheritance.

Enumerate allocations before sampling. A population may mix catalog controls,
unrelated mechanisms and descendants of successful mechanisms.
"""

from copy import deepcopy

import numpy as np

from .allocation import allocations
from .effector import motors as tool_drives

MODES = ("discover", "invent", "scratch")


def space(s, mode, architectures):
    # Keep the requested mechanism as a comparator. Generate both limbs
    # independently so an arm change does not also require a new chassis.
    designs = {}
    for leg, arm in [(True, True), (True, False), (False, True), (False, False)]:
        if not (leg or arm) and mode in ("invent", "scratch"):
            continue
        if leg and s["base"] not in ("walker", "auto"):
            continue
        if arm and not (s["arms"] or s["ranges"].get("arms", [0, 0])[1]):
            continue
        spec = dict(
            s,
            linkage="morph" if leg else s["linkage"],
            armType="morph" if arm else s["armType"],
        )
        try:
            options = architectures(spec, "both")
        except ValueError:
            continue
        for (base, family), rows in options.items():
            if leg and base != "walker":
                continue
            for legs, arms, total in rows:
                if arm and not arms:
                    continue
                for kind, per, drive, _ in allocations(
                    spec, base, family, legs, arms, total
                ):
                    key = (
                        base,
                        family if base == "walker" else "",
                        kind if arms else "",
                    )
                    if mode == "scratch" and (
                        (base == "walker" and family != "morph")
                        or (
                            arms
                            and s["task"] not in ("pick", "carry")
                            and kind != "morph"
                        )
                    ):
                        continue
                    group = designs.setdefault(key, {})
                    group[
                        (legs if base == "walker" else 0, arms, per, drive, total)
                    ] = {
                        "base": base,
                        "linkage": family if base == "walker" else s["linkage"],
                        "armType": kind if arms else s["armType"],
                        "legs": legs,
                        "arms": arms,
                        "motors": total,
                        "armMotors": per,
                    }
    if not designs:
        raise ValueError(
            "No compatible motor counts for these joint layouts. Check total and per-limb counts, or include catalog mechanisms."
        )
    return designs


def genes(p, rng, mate=None):
    """Transfer independently valid modules, then mutate the resulting offspring."""
    if p["base"] == "walker" and p["linkage"] == "morph":
        from . import morph_leg

        per = max(
            1,
            (p["motors"] - (p["armMotors"] + tool_drives(p["effector"])) * p["arms"])
            // p["legs"],
        )
        parent = p["legGenome"]
        if parent and mate and mate.get("legGenome"):
            for group in (
                ("upperJoint", "upperSplit"),
                ("lowerJoint", "lowerSplit"),
                ("hipAxis", "foot", "flex", "slide"),
                ("bend", "bendAngle"),
                ("route", "drumRatio", "coupling", "cableStiffness", "damping"),
            ):
                if rng.random() < 0.5:
                    parent.update({k: mate["legGenome"][k] for k in group})
        p["legGenome"] = morph_leg.generate(rng, per, parent)
    if p["arms"] and p["armType"] == "morph":
        from . import morph_arm

        parent = p["armGenome"]
        if parent and mate and mate.get("armGenome"):
            # Transfer joint attributes without dangling follower indices.
            for a, b in zip(parent, mate["armGenome"]):
                if rng.random() < 0.5:
                    a["weight"] = b["weight"]
                    if a["axis"] == b["axis"] and a["source"] == b["source"]:
                        a.update(b)
        p["armGenome"] = morph_arm.generate(rng, p["armMotors"], parent)


def breed(r, elites, rng, space, bounds, discrete, fill, starter):
    gen = r["generation"]
    spec = r["spec"]
    fresh = [k for k in space if "morph" in k]
    baseline = [k for k in space if "morph" not in k]
    ancestors = [e for e in elites if e.get("limbs")]
    viable = [e for e in ancestors if not e["violations"]]
    parents = (viable or ancestors)[:12]
    pop = []
    for i in range(8):
        index = gen * 8 + i
        lineage = []
        prior = ""
        mate = None
        tuning = {}
        if parents and i >= 3:
            # Tournament selection among graph champions, with room for specialists.
            a, b = [parents[int(rng.integers(len(parents)))] for _ in range(2)]
            if a.get("profiles") and b.get("profiles"):
                j = int(rng.integers(len(a["profiles"])))

                def ability(c, j=j):
                    p = c["profiles"][j]
                    return (p["passed"], p["progress"], c["success"])

                if ability(b) > ability(a):
                    a, b = b, a
            p = deepcopy(a["spec"])
            tuning = deepcopy(a.get("tuning", {}))
            if p["base"] == "walker":
                # Different control laws may share a manufactured mechanism.
                # Mutate timing for a weak event independently from its siblings.
                tasks = [
                    t
                    for t in a.get("profiles", [])
                    if t["task"] in ("walk", "turn", "run")
                ]
                if tasks:
                    failures = [t for t in tasks if t["passed"] < t["trials"]]
                    focus = failures or tasks
                    task = focus[int(rng.integers(len(focus)))]["task"]
                    offsets = tuning.setdefault(task, {})
                    for key in rng.choice(
                        ["frequency", "duty", "stride", "lift"], size=2, replace=False
                    ):
                        if key not in spec["locks"]:
                            offsets[str(key)] = float(
                                np.clip(
                                    offsets.get(key, 1.0) * rng.uniform(0.78, 1.24),
                                    0.45,
                                    2.1,
                                )
                            )
            prior = a["id"]
            if b["id"] != a["id"]:
                mate = b["spec"]
            lineage = (a["lineage"] + [prior])[-64:]
            genes(p, rng, mate)
        else:
            catalog = baseline and (not fresh or i == 0)
            groups = baseline if catalog else fresh
            slot = gen if catalog and fresh else index - int(bool(baseline and fresh))
            key = groups[slot % len(groups)]
            rows = list(space[key].values())
            if key[1] == "morph" and spec["motors"] == 2:
                rows.sort(key=lambda row: row["legs"] != 4)
            row = rows[(slot // len(groups)) % len(rows)]
            base, family = row["base"], row["linkage"]
            options = {(base, family): [(row["legs"], row["arms"], row["motors"])]}
            seed = dict(spec, **row)
            p = discrete(seed, rng, 0 if i < 3 else index, "both", options)
            p.update(armGenome=[], legGenome={})
            if slot == 0 and not catalog and r["discovery"] != "scratch":
                # One feasible start per population. The other lineages
                # sample their own trees and axes without a template.
                if family == "morph":
                    p["legGenome"] = spec["legGenome"] or {}
                if (
                    row["armType"] == "morph"
                    and sum(g["source"] < 0 for g in spec["armGenome"])
                    == row["armMotors"]
                ):
                    p["armGenome"] = spec["armGenome"]
            else:
                genes(p, rng)
            if family == "morph" and base == "walker" and not spec["legGenome"]:
                start = starter(p) if spec["linkage"] not in ("rrr", "morph") else {}
                if (
                    slot == 0
                    and r["discovery"] != "scratch"
                    and p["legs"] == 4
                    and row["motors"] == 2
                    and not row["arms"]
                ):
                    start = dict(start, frequency=2.484, stride=0.02976)
                    p["legGenome"] = {
                        "bend": "front",
                        "coupling": 0.73,
                        "damping": 0.33,
                        "lowerJoint": "solid",
                    }
                for k, v in start.items():
                    if k not in spec["locks"] and k != "gait":
                        p[k] = v
        limits = bounds(spec, p)
        x = []
        for k, (lo, hi) in limits.items():
            value = p[k]
            if mate and rng.random() < 0.35:
                value = (value + mate[k]) / 2
            x.append((value - lo) / (hi - lo))
        if prior or i >= 3 or r["discovery"] == "scratch":
            x = np.array(x) + rng.normal(0, 0.075 if prior else 0.12, len(x))
        pop.append(
            {
                "id": f"{gen + 1}.{i + 1}",
                "spec": fill(p, limits, x),
                "tuning": tuning,
                "parent": prior,
                "mate": b["id"] if mate else "",
                "lineage": lineage,
            }
        )
    return pop
