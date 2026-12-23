"""Reproduce local generated-limb studies. Redirect stdout to save the evidence."""

import json
import math
import multiprocessing as mp
from concurrent.futures import ProcessPoolExecutor
from threading import Event

from center.design.challenges import plan
from center.design.engine import trial
from center.design.search import advance, finalize
from center.design.spec import validate
from center.design.starts import ALL_STARTS
from center.design.studies import ENGINE_VERSION, worker_init

SEED = 351709
GENERATIONS = 12


def run(pool, spec, mode):
    s = validate(spec)
    stop = Event()
    state = {
        "spec": s,
        "state": {},
        "generation": 0,
        "history": [],
        "tested": 0,
        "seed": SEED,
        "workers": pool._max_workers,
        "learning": False,
        "discovery": mode,
        **plan(s, {}),
    }
    count = GENERATIONS * 2 if spec["motors"] == 2 else GENERATIONS
    for _ in range(count):
        advance(state, pool, stop)
    finalize(state, pool, stop, math.inf)
    best = state["candidates"][0]
    assert best["trials"] == len(state["tasks"]) * 5
    assert best["spec"]["motors"] == spec["motors"]
    # Rebuild the finalist in the same recording path used by the browser.
    for o in best["outcomes"]:
        params = next(p["settings"] for p in best["profiles"] if p["task"] == o["task"])
        replay = trial({**best["spec"], **params}, seed=o["seed"], record=True)
        r = replay["result"]
        checks = replay["report"]["violations"]
        assert math.isclose(r["wh"], o["wh"], rel_tol=1e-8)
        assert (r["success"] and not checks) == o["success"]
    for profile in best["profiles"]:
        replay = trial({**best["spec"], **profile["settings"]}, 0, record=True)
        assert (
            replay["result"]["success"] and not replay["report"]["violations"]
        ) == profile["nominal"]
    return {
        "generations": count,
        "mode": mode,
        "input": spec,
        "tested": state["tested"],
        "retainedGraphs": state["retainedGraphs"],
        "screening": state["history"],
        "validation": state["message"],
        "winner": {
            k: best[k]
            for k in (
                "id",
                "topology",
                "lineage",
                "spec",
                "profiles",
                "wh",
                "mass",
                "cost",
                "limbs",
            )
        },
        "alternatives": [
            {k: c[k] for k in ("id", "topology", "success", "wh", "mass", "cost")}
            for c in state["candidates"][1:]
        ],
    }


def main():
    walkers = [
        dict(
            ALL_STARTS["rrr"]["walk"]["4"],
            name=f"{n} motors · generated legs",
            base="walker",
            linkage="rrr",
            legs=4,
            motors=n,
            task="walk",
        )
        for n in (2, 8, 12)
    ]
    arm = {
        "name": "5 motors · generated arm",
        "task": "reach",
        "motors": 5,
        "arms": 1,
        "base": "fixed",
        "payload": 0.04,
        "targetSpread": 0.00635,
        "length": 0.19,
        "width": 0.145,
        "height": 0.06,
    }
    with ProcessPoolExecutor(
        max_workers=4, mp_context=mp.get_context("spawn"), initializer=worker_init
    ) as pool:
        studies = [run(pool, s, "invent") for s in [*walkers, arm]]
        for s in (walkers[1], arm):
            studies.append(
                run(pool, dict(s, name=s["name"] + " · from scratch"), "scratch")
            )
    print(
        json.dumps(
            {
                "engine": ENGINE_VERSION,
                "seed": SEED,
                "workers": 4,
                "studies": studies,
            },
            indent=2,
            allow_nan=False,
        )
    )


if __name__ == "__main__":
    main()
