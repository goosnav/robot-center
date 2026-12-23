"""Leg architecture budgets, measured task evidence and held-out replays."""

import json
import math
import threading

import numpy as np
import pytest

from center.design.engine import trial
from center.design.search import (
    advance,
    architectures,
    bounds,
    discrete,
    finalize,
    population,
    progress,
)
from center.design.spec import LEG_DRIVES, resolve, validate
from center.design.starts import STARTS
from center.design.studies import Studies


class Serial:
    _max_workers = 4
    map = staticmethod(map)


def study(**fields):
    return {
        "spec": validate({"task": "run", "legs": 4} | fields),
        "seed": 42,
        "generation": 0,
        "state": {},
        "history": [],
        "tested": 0,
        "discovery": "both",
        "learning": False,
        "workers": 4,
    }


@pytest.mark.parametrize("linkage", LEG_DRIVES)
@pytest.mark.parametrize("task", ["walk", "run"])
@pytest.mark.parametrize("legs", [2, 4])
def test_starters_are_measured_with_no_automatic_motion_credit(linkage, task, legs):
    pop, _ = population(study(legs=legs, task=task, base="auto"))
    assert all(x["spec"]["base"] == "walker" for x in pop)
    params = STARTS[linkage][task][str(legs)]
    proposed = [x["spec"] for x in pop if x["spec"]["linkage"] == linkage]
    s = next(s for s in proposed if all(s[k] == v for k, v in params.items()))
    assert s["motors"] == legs * LEG_DRIVES[linkage]
    r = trial(s)
    assert r["success"] and not r["report"]["violations"]
    assert min(r["stepsByLeg"]) >= 2
    if task == "run":
        assert r["flights"] >= r["flightLandings"] >= 2


def test_auto_counts_respect_locks_arms_and_high_motor_budgets():
    s = validate(
        {
            "task": "walk",
            "base": "auto",
            "arms": 2,
            "legs": 8,
            "ranges": {"motors": [22, 30], "legs": [2, 8]},
            "locks": ["legs"],
        }
    )
    opts = architectures(s, "families")
    assert opts["walker", "rrr"] == [(8, 2, 30)]
    assert opts["walker", "fivebar"] == [(8, 2, 22)]
    rng = np.random.default_rng(3)
    for index in range(24):
        p = resolve(discrete(s, rng, index, "families"))
        assert p["legs"] == 8 and p["arms"] == 2 and 22 <= p["motors"] <= 30
    small = validate({"task": "walk", "motors": 2})
    assert ("walker", "parallel") in architectures(small, "families")
    assert ("walker", "rrr") not in architectures(small, "families")
    assert list(architectures(small, "novel")) == [("walker", "novel")]


def test_impossible_population_rejected_before_workers_start(tmp_path):
    store = Studies(tmp_path)
    try:
        with pytest.raises(ValueError, match="motor counts"):
            store.start(
                {"spec": {"task": "run", "legs": 4, "motors": 3, "linkage": "rrr"}}
            )
        assert not store.list()
    finally:
        store.close()


def test_independent_parameters_gaits_locks_and_ranges():
    r = study(
        linkage="rrr",
        gait="pace",
        duty=0.33,
        locks=["duty"],
        ranges={"lift": [0.006, 0.009], "stride": [0.028, 0.028]},
    )
    pop, _ = population(r)
    for c in pop:
        s = c["spec"]
        assert s["gait"] == "pace" and s["duty"] == 0.33
        assert 0.006 <= s["lift"] <= 0.009 and s["stride"] == 0.028
        limits = bounds(r["spec"], s)
        assert "crank" not in limits and "duty" not in limits
    s = validate({"task": "run", "linkage": "fivebar", "legs": 4})
    rng = np.random.default_rng(42)
    proposals = [discrete(s, rng, index, "both") for index in range(32)]
    assert {p["gait"] for p in proposals} == {"bound", "pace", "trot", "ripple"}
    assert {"duty", "stride", "lift", "crank"} <= bounds(s, proposals[0]).keys()


def test_failed_runs_get_partial_credit_for_steps_and_recovered_flights():
    s = study()["spec"]
    moved = {"distance": 1, "stepsByLeg": [0, 0, 0, 0]}
    stepping = moved | {"stepsByLeg": [2, 2, 2, 2], "flights": 20}
    airborne = stepping | {"flightLandings": 1}
    passed = airborne | {"flightLandings": 2, "gaitPass": True}
    assert (
        progress(s, moved)
        < progress(s, stepping)
        < progress(s, airborne)
        < progress(s, passed)
        == 1
    )
    assert progress(s, moved | {"stepsByLeg": [99, 0, 0, 0]}) < progress(s, stepping)


def test_run_study_records_replayable_summary_without_raw_contact_arrays():
    run = study(linkage="rrr", motors=12)
    stop = threading.Event()
    advance(run, Serial, stop)
    run = json.loads(json.dumps(run, allow_nan=False))
    assert run["candidates"][0]["success"] == 1
    pop, algorithm = population(run)
    assert algorithm[0] == "cma"
    for key in ["stride", "lift", "duty"]:
        assert len({c["spec"][key] for c in pop}) > 1
    finalize(run, Serial, stop, math.inf)
    best = run["candidates"][0]
    assert best["success"] == 1 and best["trials"] == 5
    seeds = {o["seed"] for o in best["outcomes"]}
    assert len(seeds) == 5 and all(2**31 <= seed <= 2**32 - 1 for seed in seeds)
    outcome = best["outcomes"][0]
    assert outcome["gaitPass"] and outcome["flightLandings"] >= 2
    assert "footfalls" not in outcome
    replay = trial(best["spec"], outcome["seed"], record=True)["result"]
    assert all(replay[k] == v for k, v in outcome.items() if k != "seed")
