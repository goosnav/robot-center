"""Physical mission tests. Controllers may command motors only."""

import mujoco as mj
import numpy as np
import pytest

from center.design import manipulator, mobile
from center.design.engine import compile_design, simulate, trial

CARRY = {
    "base": "wheels",
    "arms": 2,
    "motors": 8,
    "length": 0.19,
    "width": 0.145,
    "height": 0.06,
    "payload": 0.08,
    "task": "carry",
    "distance": 0.20,
    "duration": 7.0,
}


@pytest.mark.parametrize("arm", ["serial", "parallel", "scara"])
@pytest.mark.parametrize("arms", [1, 2])
def test_stationary_transfer(arm, arms):
    spec = CARRY | {
        "base": "fixed",
        "task": "pick",
        "armType": arm,
        "arms": arms,
        "motors": 3 * arms,
    }
    res = trial(spec)
    assert res["success"] and res["placed"] and res["released"]
    assert res["shared"] > 0.90 and res["lift"] > 0.035 and res["error"] < 0.005


@pytest.mark.parametrize(
    "options",
    [
        {},
        {"arms": 1, "motors": 5},
        {"armType": "scara", "maxHeight": 0.34},
        {"armType": "parallel"},
        {"base": "tracks"},
        {"base": "tracks", "belt": True},
        {
            "base": "walker",
            "legs": 6,
            "length": 0.16,
            "width": 0.12,
            "reach": 0.21,
            "linkage": "crank",
            "distance": 0.15,
            "duration": 9,
            "crank": 0.019,
            "maxWidth": 0.36,
            "maxHeight": 0.34,
        },
    ],
)
def test_carry_through_turn(options):
    spec = CARRY | options
    res = trial(spec)
    assert res["success"] and res["placed"] and res["released"]
    assert res["shared"] > 0.90 and res["moving"] > 0.80
    assert res["lift"] > 0.035 and res["gripPeak"] > 0.5 and res["error"] < 0.010
    assert res["distance"] >= 0.9 * spec["distance"] and res["heading"] < -0.25
    assert not res["report"]["violations"]


def test_reach_uses_actual_tool():
    spec = CARRY | {"base": "fixed", "task": "reach", "arms": 1, "motors": 3}
    assert trial(spec | {"distance": 0.12})["success"]
    assert not trial(spec | {"distance": 0.28})["success"]


def test_controller_only_commands_torque_limited_motors():
    s, xml, model = compile_design(CARRY)
    assert model.nu == 8
    assert model.joint("payload_free").type[0] == mj.mjtJoint.mjJNT_FREE
    assert "payload" not in xml.split("<equality>")[-1].split("</equality>")[0]
    assert model.actuator_forcelimited.all()
    assert np.abs(model.actuator_forcerange).max() <= s["torque"] + 1e-8
    d = mj.MjData(model)
    mj.mj_forward(model, d)
    d.time = s["duration"] * 0.45
    q0 = d.qpos.copy()
    mobile.drive(s, model, d, *manipulator.drive(s, model, d))
    assert np.array_equal(q0, d.qpos)
    assert (
        not np.any(d.qvel) and not np.any(d.xfrc_applied) and not np.any(d.qfrc_applied)
    )
    assert np.abs(d.ctrl[:2]).max() <= s["rpm"] * np.pi / 30
    assert np.abs(d.ctrl[2:]).max() <= s["rpm"] * np.pi / 30 * 0.01


def test_belt_is_closed_and_jointed():
    spec = CARRY | {"base": "tracks", "belt": True}
    _, _, model = compile_design(spec)
    assert model.njnt > 40
    for side in ("left", "right"):
        assert model.equality(side + "_closing_pin").type[0] == mj.mjtEq.mjEQ_CONNECT
    res = trial(
        spec | {"task": "travel", "arms": 0, "motors": 2, "payload": 0, "duration": 2.0}
    )
    assert res["success"] and abs(res["lateral"]) < 0.01


def test_payload_no_motion_fails():
    spec = CARRY | {"duration": 0.75, "distance": 0.70}
    res = trial(spec)
    assert not res["success"] and not res["placed"]


def test_failed_second_palm_cannot_pass_by_turning_alone():
    s, _, model = compile_design(CARRY)
    model.actuator_forcerange[model.actuator("arm1_grip_servo").id] = 0
    res = simulate(s, model)
    assert res["distance"] > 0.17 and res["heading"] < -0.25
    assert not res["success"] and res["shared"] < 0.1 and not res["placed"]


@pytest.mark.parametrize("ratio", [1.0, 3.0])
def test_position_servo_stroke_at_output_shaft(ratio):
    _, _, model = compile_design(CARRY | {"ratio": ratio})
    for i in range(2, model.nu):
        assert model.actuator_ctrllimited[i]
        lo, hi = model.actuator_ctrlrange[i]
        assert lo <= 0 <= hi and (hi - lo) * ratio <= np.deg2rad(240) + 1e-8
        joint = model.actuator_trnid[i, 0]
        assert np.allclose(model.jnt_range[joint] * model.actuator_gear[i, 0], (lo, hi))
