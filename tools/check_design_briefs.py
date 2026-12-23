"""Exercise three motor-constrained searches with a fixed generation count.

Run from the repo root with python -m tools.check_design_briefs > briefs.json.
The first proposal and winner are compared on the same unseen conditions. BOM
checks use a separate nominal run, since varying component mass affects cost.
"""

import json
import math
import multiprocessing as mp
from concurrent.futures import ProcessPoolExecutor
from threading import Event

from center.design.engine import trial
from center.design.search import advance, assess, finalize, population
from center.design.spec import validate
from center.design.starts import ALL_STARTS
from center.design.studies import worker_init

SEED, WORKERS, GENERATIONS = 42, 2, 3
ARM = {
    "base": "fixed",
    "task": "reach",
    "arms": 1,
    "payload": 0.04,
    "targetSpread": 0.00635,
    "distance": 0.12,
    "length": 0.19,
    "width": 0.145,
    "height": 0.06,
}
BRIEFS = {
    "serial5": dict(ARM, armType="serial", armMotors=5, motors=5),
    "parallel6": dict(ARM, armType="parallel", armMotors=6, motors=6),
    "spider18": dict(
        ALL_STARTS["spider"]["walk"]["4"],
        base="walker",
        task="walk",
        legs=6,
        linkage="spider",
        legMotors=3,
        motors=18,
        payload=0,
        distance=0.12,
        maxLength=0.4064,
        maxWidth=0.4064,
    ),
}


def summarize(c):
    return {
        "id": c["id"],
        "lineage": c["lineage"],
        "outcomes": c["outcomes"],
        "successes": sum(o["success"] for o in c["outcomes"]),
        "trials": c["trials"],
        "violations": c["violations"],
        "Wh_per_success": c["wh"],
        "mass_kg": c["mass"],
        "cost": c["cost"],
    }


def evaluate(spec, pool):
    study = {
        "spec": validate(spec),
        "seed": SEED,
        "workers": WORKERS,
        "discovery": "families",
        "learning": False,
        "tested": 0,
        "generation": 0,
        "history": [],
        "candidates": [],
        "state": {},
    }
    stop = Event()
    # A proposal can leave the archive before validation. Capture it up front.
    first = population(study)[0][0]
    for _ in range(GENERATIONS):
        advance(study, pool, stop)
    train = {o["seed"] for c in study["candidates"] for o in c["outcomes"]}
    finalize(study, pool, stop, math.inf)
    finalists = study["candidates"]
    best = finalists[0]
    holdout = [o["seed"] for o in best["outcomes"]]
    if len(set(holdout)) != 5 or train.intersection(holdout):
        raise RuntimeError(
            "Expected five validation conditions separate from screening"
        )
    baseline = assess((first, holdout))
    feasible = {
        json.dumps(c["spec"], sort_keys=True): c
        for c in finalists
        if not c["violations"] and c["trials"] == len(holdout)
    }
    winner = best["spec"]
    nominal = trial(winner)
    report = nominal["report"]
    rows = report["bom"]
    kg = math.fsum(row["kg"] for row in rows)
    cost = math.fsum(row["cost"] for row in rows)
    reconciled = math.isclose(kg, report["mass"]) and math.isclose(cost, report["cost"])
    valid = (
        len(feasible) > 1
        and winner["motors"] == report["motors"] == spec["motors"]
        and best["success"] == 1
        and not best["violations"]
        and nominal["success"]
        and not report["violations"]
        and reconciled
    )
    return {
        "pass": valid,
        "brief": spec,
        "screened": study["tested"],
        "screening_seeds": sorted(train),
        "holdout_seeds": holdout,
        "finalists": len(finalists),
        "unique_feasible": len(feasible),
        "unique_all_passed": sum(c["success"] == 1 for c in feasible.values()),
        "first": summarize(baseline),
        "winner": summarize(best),
        "changes": {k: v for k, v in winner.items() if v != baseline["spec"][k]},
        "motors": report["motors"],
        "bom": {
            "rows": len(rows),
            "mass_kg": kg,
            "cost": cost,
            "reconciled": reconciled,
        },
    }


def main():
    worker_init()
    with ProcessPoolExecutor(
        max_workers=WORKERS, mp_context=mp.get_context("spawn"), initializer=worker_init
    ) as pool:
        results = {name: evaluate(spec, pool) for name, spec in BRIEFS.items()}
    print(
        json.dumps(
            {
                "seed": SEED,
                "workers": WORKERS,
                "generations": GENERATIONS,
                "results": results,
            },
            indent=2,
            sort_keys=True,
            allow_nan=False,
        )
    )
    if not all(r["pass"] for r in results.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
