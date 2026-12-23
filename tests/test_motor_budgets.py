"""Joint motor allocation, fair task comparisons and cross-family evolution."""

import math
import threading

import numpy as np
import pytest

from center.design.engine import compile_design, trial
from center.design.search import advance, architectures, finalize, layouts, population
from center.design.spec import BOUNDS, resolve, validate
from center.design.starts import ALL_STARTS

SIX = {
    "base": "fixed",
    "arms": 1,
    "task": "reach",
    "armType": "auto",
    "motors": 6,
    "length": 0.19,
    "width": 0.145,
    "height": 0.06,
    "payload": 0.04,
    "targetSpread": 0.00635,
}


def job(**edits):
    return {
        "spec": validate(SIX | edits),
        "seed": 42,
        "generation": 0,
        "state": {},
        "history": [],
        "tested": 0,
        "discovery": "both",
        "learning": False,
        "workers": 4,
    }


class Inline:
    _max_workers = 4
    map = staticmethod(map)


def test_evolve_both_six_drive_layouts_against_same_3d_targets():
    r = job()
    assert {v["armType"] for v in layouts(r["spec"], "both")} == {"serial", "parallel"}
    stop = threading.Event()
    for _ in range(3):
        advance(r, Inline(), stop)
    finalize(r, Inline(), stop, math.inf)
    finalists = r["candidates"]
    assert r["tested"] == 24
    assert {c["spec"]["armType"] for c in finalists if c["success"] == 1} == {
        "parallel",
        "serial",
    }
    assert any(c["lineage"] for c in finalists)
    shifts = [o["conditions"]["targetOffset"] for o in finalists[0]["outcomes"]]
    assert np.shape(shifts) == (5, 3) and np.max(np.abs(shifts)) <= SIX["targetSpread"]
    assert len(set(map(tuple, shifts))) == 5
    for c in finalists:
        assert c["spec"]["motors"] == c["spec"]["armMotors"] == 6
        assert shifts == [o["conditions"]["targetOffset"] for o in c["outcomes"]]
        assert all(o["error"] < 0.005 for o in c["outcomes"] if o["success"])


@pytest.mark.parametrize(
    ("base", "family", "n"),
    [("wheels", "parallel", 8), ("tracks", "serial", 7), ("walker", "parallel", 24)],
)
def test_mobile_arms_resolve_the_remaining_budget(base, family, n):
    raw = dict(SIX, base=base, armType=family, motors=n, task="travel", targetSpread=0)
    if base == "walker":
        raw.update(
            ALL_STARTS["spider"]["walk"]["4"], linkage="spider", legs=6, legMotors=3
        )
        # The small diameter set for the bare chassis cannot seat the extra
        # six struts. The motor allocation is feasible before geometric sizing.
        assert resolve(raw)["armMotors"] == 6
        with pytest.raises(ValueError, match="strut bearings"):
            compile_design(raw)
        raw["armShape"] = 0.66
    s, _, m = compile_design(raw)
    assert m.nu == n == s["driveMotors"] + s["armMotors"]
    assert all(x["motors"] == [n] for x in layouts(validate(raw), "both"))


def test_auto_ranges_and_single_variable_evolution_respect_locks():
    r = job(motors=0, ranges={"motors": [4, 6]})
    pop, _ = population(r)
    assert {(p["spec"]["armType"], p["spec"]["armMotors"]) for p in pop} == {
        ("serial", 4),
        ("serial", 5),
        ("serial", 6),
        ("parallel", 6),
    }
    r = job(
        armType="serial",
        motors=5,
        locks=sorted(set(BOUNDS) - {"armShape"}),
        ranges={"armShape": [0.45, 0.55]},
    )
    advance(r, Inline(), threading.Event())
    pop, _ = population(r)
    assert all(p["parent"] and 0.45 <= p["spec"]["armShape"] <= 0.55 for p in pop)
    assert len({p["spec"]["armShape"] for p in pop}) > 1
    assert all(p["spec"]["reach"] == r["spec"]["reach"] for p in pop)


@pytest.mark.parametrize("family", ["serial", "parallel", "scara"])
def test_grippers_cannot_claim_the_wrong_height_or_leave_a_reach_payload_on_deck(
    family,
):
    spec = dict(SIX, armType=family, motors=3, reachZ=0.35, targetSpread=0)
    _, _, m = compile_design(spec)
    assert m.geom("arm0_payload").id >= 0
    assert not trial(spec)["success"]


@pytest.mark.parametrize(
    "edits",
    [
        {"armType": "parallel", "motors": 5},
        {"armType": "scara", "motors": 3},
        {"motors": 5, "armMotors": 6},
        {"task": "pick", "motors": 6},
        {
            "base": "walker",
            "linkage": "spider",
            "legs": 6,
            "legMotors": 2,
            "motors": 18,
            "task": "walk",
            "arms": 0,
        },
    ],
)
def test_impossible_motor_requests_do_not_relax_counts(edits):
    s = validate(SIX | edits)
    with pytest.raises(ValueError):
        resolve(s)
    with pytest.raises(ValueError):
        architectures(s, "both")


@pytest.mark.parametrize("family", ["parallel", "serial"])
def test_arm_learning_uses_the_real_motor_commands(family):
    spec = dict(SIX, armType=family)
    zero = trial(spec)
    adjusted = trial(dict(spec, policy=[0.3] * 6))
    assert adjusted["wh"] != zero["wh"]
    assert math.isfinite(adjusted["error"])
    r = job(armType=family)
    r["learning"] = True
    stop = threading.Event()
    for _ in range(3):
        advance(r, Inline(), stop)
    assert r["tested"] == 25
