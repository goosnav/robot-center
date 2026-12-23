"""Joint-search invariants cover the planner, archive and actual task replays."""

import json
import math
from copy import deepcopy

import pytest

from center.design import challenges, search
from center.design.engine import compile_design, trial
from center.design.spec import validate
from center.design.starts import ALL_STARTS

WALK = dict(
    ALL_STARTS["rrr"]["walk"]["4"], task="walk", linkage="rrr", legs=4, motors=8
)
ARM = {
    "base": "fixed",
    "task": "reach",
    "arms": 1,
    "motors": 5,
    "targetSpread": 0.00635,
}


def request(spec, mode="scratch", seed=42):
    s = validate(spec)
    return {
        "spec": s,
        "seed": seed,
        "generation": 0,
        "state": {},
        "discovery": mode,
        "learning": False,
        **challenges.plan(s, {}),
    }


def test_layouts_ignore_unintended_preset_lock_and_honor_explicit_counts():
    s = validate(WALK)
    assert search.layouts(s, "discover") == [
        {"base": "walker", "linkage": "morph", "armType": "", "count": 1, "motors": [8]}
    ]
    s = validate(
        dict(WALK, motors=0, legMotors=3, ranges={"legs": [4, 8], "motors": [15, 22]})
    )
    assert search.layouts(s, "scratch")[0]["motors"] == [18]
    assert search.layouts(validate(ARM), "scratch")[0]["armType"] == "morph"
    with pytest.raises(ValueError, match="motor counts"):
        search.layouts(validate(dict(WALK, motors=7)), "scratch")


@pytest.mark.parametrize(
    "spec", [WALK, ARM, dict(WALK, motors=13, arms=1, armMotors=5, legMotors=2)]
)
def test_scratch_randomizes_every_chain_with_deterministic_reproduction(spec):
    r = request(dict(spec, locks=["width"], ranges={"length": [0.18, 0.19]}))
    a = search.population(r)[0]
    assert a == search.population(r)[0]
    b = search.population({**r, "seed": 43})[0]
    for key in ("legGenome", "armGenome"):
        if not a[0]["spec"][key]:
            continue
        assert all(p["spec"][key] != q["spec"][key] for p, q in zip(a, b))
        assert len({json.dumps(p["spec"][key], sort_keys=True) for p in a}) == 8
    for c in a:
        s = c["spec"]
        if r["spec"]["base"] == "walker":
            assert s["legGenome"]
        if spec.get("arms"):
            assert s["armGenome"]
        assert 0.18 <= s["length"] <= 0.19
        assert s["width"] == r["spec"]["width"]
        assert compile_design(s)[2].nu == spec["motors"]


def test_offspring_inherit_topology_and_alter_axes_without_mutating_archive():
    r = request(ARM)
    for p in search.population(r)[0]:
        search.archive(r["state"], search.assess((p, [0])))
    before = deepcopy(r["state"])
    r["generation"] = 2
    children = search.population(r)[0]
    offspring = [p for p in children if p["parent"]]
    assert len(offspring) == 5 and any(p["mate"] for p in offspring)
    assert r["state"] == before
    for p in offspring:
        assert p["lineage"][-1] == p["parent"]
        assert sum(g["source"] < 0 for g in p["spec"]["armGenome"]) == 5


def test_suite_replays_all_profiles_on_same_motor_and_link_budget():
    r = request(WALK, mode="invent")
    raw = search.population(r)[0][0]
    c = search.assess(({**raw, **challenges.plan(r["spec"], {})}, [0, 143]))
    assert c["tasks"] == ["walk", "turn", "run", "jump"] and c["trials"] == 8
    assert len(c["limbs"]) == 1
    assert c["profiles"][0]["passed"] > 0
    assert c["wh"] == pytest.approx(
        sum(o["wh"] for o in c["outcomes"]) / sum(o["success"] for o in c["outcomes"])
    )
    for p in c["profiles"]:
        assert set(p["settings"]) <= {
            "task",
            "distance",
            "frequency",
            "duty",
            "lift",
            "stride",
            "phase",
            "amplitude",
        }
        o = next(
            v for v in c["outcomes"] if v["task"] == p["task"] and v["seed"] == 143
        )
        m = trial(c["spec"] | p["settings"], 143, record=True)
        assert m["result"]["wh"] == o["wh"]
        assert m["result"]["conditions"] == o["conditions"]
        assert (m["result"]["success"] and not m["report"]["violations"]) == o[
            "success"
        ]
    assert json.loads(json.dumps(c, allow_nan=False)) == c


def test_scoring_preserves_weakest_task_then_energy_and_constraints():
    c = {
        "id": "a",
        "success": 0.75,
        "progress": 0.9,
        "score": 0.6,
        "worst": 0.5,
        "mass": 1,
        "cost": 1,
        "wh": 0.1,
        "violations": [],
        "tasks": ["walk", "turn"],
    }
    assert search.score(c) < search.score(dict(c, worst=0.4, success=0.8, wh=0.001))
    assert search.score(c) < search.score(dict(c, wh=0.5))
    assert search.score(c) < search.score(
        dict(c, violations=["too heavy"], worst=1.0, success=1.0)
    )
    s = validate(
        dict(
            WALK, linkage="morph", locks=["frequency"], ranges={"stride": [0.02, 0.03]}
        )
    )
    profile = challenges.settings(s, "run", 0.02)
    assert "frequency" not in profile and 0.02 <= profile["stride"] <= 0.03


def test_compatible_tasks_single_event_and_validation():
    arm = validate(ARM)
    assert challenges.plan(arm, {})["tasks"] == ["reach", "far", "high"]
    assert challenges.plan(validate(WALK), {"tasks": ["turn"]})["tasks"] == ["turn"]
    for bad in (
        {"tasks": []},
        {"tasks": ["reach", "reach"]},
        {"tasks": ["run"]},
        {"jumpHeight": math.nan},
    ):
        with pytest.raises(ValueError):
            challenges.plan(arm, bad)


def test_validation_separates_nominal_replay_from_the_five_fresh_conditions():
    r = request(WALK, mode="invent")
    p = search.population(r)[0][0]
    p.update(tasks=["walk", "jump"], jumpHeight=0.00635, holdout=True)
    c = search.assess((p, [2**31 + j for j in range(5)]))
    assert c["trials"] == 10
    assert len(c["outcomes"]) == 10 and all(o["seed"] >= 2**31 for o in c["outcomes"])
    for test in c["profiles"]:
        q = trial(c["spec"] | test["settings"])
        assert test["nominal"] == (q["success"] and not q["report"]["violations"])
    assert c["combinedSuccess"] == pytest.approx(
        (sum(o["success"] for o in c["outcomes"]) + c["nominalPasses"]) / 12
    )
    assert search.score(c) < search.score(
        dict(c, combinedSuccess=c["combinedSuccess"] - 0.01)
    )


def test_nominal_trial_after_a_perturbation_builds_a_fresh_model():
    c = search.assess(({"id": "mixed", "spec": dict(WALK, linkage="morph")}, [19, 0]))
    first, last = c["outcomes"]
    assert first["conditions"]["seed"] == 19
    assert last["conditions"]["seed"] == 0
    assert last["wh"] == trial(c["spec"], 0)["wh"]
