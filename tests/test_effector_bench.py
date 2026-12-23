"""Exercise the physical tool and its independent payload, including failed grasps."""

import itertools
import json

import mujoco as mj
import pytest

from center.design import effector_bench as bench
from center.design.effector import PRESETS, drive_force, fingers, validate


@pytest.mark.parametrize("kind", ["parallel", "radial"])
def test_pick_carry_and_release(kind):
    tool = PRESETS[kind]
    trial = bench.test_grasp(tool)
    json.dumps(trial, allow_nan=False)
    assert trial["success"], trial["reason"]
    assert trial["contacts"] == fingers(tool)
    assert trial["gripN"] == pytest.approx(drive_force(tool), rel=0.02)
    assert trial["lift"] == pytest.approx(0.04, abs=0.0005)
    assert trial["slip"] < 0.0005
    assert trial["error"] < 0.0005
    geoms, frames = trial["geoms"], trial["frames"]
    piece = next(i for i, g in enumerate(geoms) if g["name"] == "workpiece")
    assert geoms[piece]["type"] == tool["object"]
    assert all(len(f["poses"]) == len(geoms) for f in frames)
    assert all(a["time"] < b["time"] for a, b in itertools.pairwise(frames))
    phases = {p["name"]: p["time"] for p in trial["phases"]}
    assert list(phases) == ["Close", "Lift", "Transfer", "Lower", "Release", "Retract"]
    assert frames[0]["poses"][piece][:3] == pytest.approx([0, 0, tool["height"] / 2])
    carrying = [f for f in frames if phases["Transfer"] < f["time"] < phases["Lower"]]
    assert len(carrying) > 5
    assert all(f["pads"] == fingers(tool) and f["lift"] > 0.039 for f in carrying)
    assert frames[-1]["poses"][piece][:3] == pytest.approx(
        [0, 0.06, tool["height"] / 2], abs=0.0005
    )
    assert frames[-1]["pads"] == frames[0]["pads"] == 0


def test_unconstrained_payload_and_underpowered_grip():
    tool = validate({"mass": 1.0, "friction": 0.05})
    model = bench._model(tool)
    assert model.joint("payload_free").type[0] == mj.mjtJoint.mjJNT_FREE
    assert model.neq == fingers(tool) - 1
    assert all(typ == mj.mjtEq.mjEQ_JOINT for typ in model.eq_type)
    assert model.joint("payload_free").id not in model.actuator_trnid[:, 0]
    result = bench.test_grasp(tool)
    assert not result["success"]
    assert result["lift"] < 0.001 and result["contacts"] == 0
    assert result["slip"] > 0.04 and result["error"] > 0.05
    # The jaws closed and the wrist went up, even though the item stayed put.
    assert max(f["gripN"] for f in result["frames"]) > 10
    tip = next(i for i, g in enumerate(result["geoms"]) if g["name"] == "tool_flange")
    z = [f["poses"][tip][2] for f in result["frames"]]
    assert max(z) - min(z) > 0.039


def test_slip_fails_even_with_both_pads_in_contact():
    result = bench.test_grasp({"mass": 1.11, "pad": 0.005})
    assert result["lift"] > 0.036 and result["contacts"] == 2
    assert result["slip"] > 0.005 / 4
    assert not result["success"] and "slipped" in result["reason"]


def test_short_travel_and_slow_transfer():
    trial = bench.test_grasp({"stroke": 0.005, "acceleration": 0})
    assert trial["acceleration"] == 0.25
    assert trial["contacts"] == 0 and trial["gripN"] == 0
    assert not trial["success"] and "travel" in trial["reason"]


def test_excessive_contact_penetration_cannot_pass():
    result = bench.test_grasp(
        {"mass": 0.001, "torque": 1.5, "efficiency": 1.0, "pinion": 0.003}
    )
    assert not result["success"] and "penetration" in result["reason"]
    json.dumps(result, allow_nan=False)


@pytest.mark.parametrize(
    "tool,reason",
    [
        ({"kind": "vacuum"}, "Vacuum"),
        ({"kind": "radial", "object": "box"}, "round"),
        ({"width": 0.08}, "wider"),
        ({"height": 0.008}, "table"),
        ({"height": 0.12}, "top"),
    ],
)
def test_incompatible_bench_conditions(tool, reason):
    with pytest.raises(ValueError, match=reason):
        bench.test_grasp(tool)
