"""Mechanical worksheets use the very same sole and joint locations as the scene."""

import json
import math

import mujoco as mj
import numpy as np
import pytest

from center.design.engine import compile_design
from center.design.leg_math import solve

FAMILIES = ("crank", "parallel", "fourbar", "klann", "jansen", "serial", "novel")


@pytest.mark.parametrize("family", FAMILIES)
def test_forward_inverse_and_mujoco_closure(family):
    s, _, m = compile_design({"linkage": family, "legs": 6, "phase": 0.314})
    d = mj.MjData(m)
    for i, q in [(0, 0.72), (3, -1.3), (4, 2.8)]:
        answer = solve(s, m, d, i, [q])
        json.dumps(answer, allow_nan=False)
        assert answer["axes"] == [0, 2]
        expected = d.geom(f"leg{i + 1}_sole").xpos - d.body("base").xpos
        np.testing.assert_allclose(answer["point"], expected, atol=1e-9)
        assert np.max(abs(d.efc_pos[: d.ne]), initial=0) < 1e-8
        np.testing.assert_allclose(answer["chain"][-1], answer["point"], atol=1e-9)
        np.testing.assert_allclose(answer["trace"][0], answer["trace"][-1], atol=1e-9)
        for j in range(6):
            assert d.joint(f"leg{j + 1}_hip").qpos[0] == pytest.approx(
                q if j % 2 == i % 2 else 0
            )
        inverse = solve(s, m, d, i, target=answer["point"])
        np.testing.assert_allclose(answer["point"], inverse["point"], atol=1e-8)
        target = np.array([0.3, 1, -0.5])
        outside = solve(s, m, d, i, target=target)
        best_sample = np.linalg.norm(np.array(answer["trace"]) - target, axis=1).min()
        assert np.linalg.norm(np.array(outside["point"]) - target) <= best_sample + 1e-9


@pytest.mark.parametrize("family", FAMILIES)
def test_jacobian_against_mujoco_finite_difference(family):
    s, _, m = compile_design(
        {"linkage": family, "motors": 4 if family == "serial" else 2}
    )
    d = mj.MjData(m)
    values = np.array([-0.6, 0.008] if family == "serial" else [-0.6])
    sol = solve(s, m, d, 1, values)
    for j, delta in enumerate(np.eye(len(values)) * 1e-5):
        solve(s, m, d, 1, values + delta)
        plus = d.geom("leg2_sole").xpos.copy()
        solve(s, m, d, 1, values - delta)
        minus = d.geom("leg2_sole").xpos.copy()
        np.testing.assert_allclose(
            (plus - minus) / (2e-5), np.array(sol["jacobian"])[:, j], atol=1e-8
        )


def test_serial_powered_extension_inverse_and_singularities():
    s, _, m = compile_design({"linkage": "serial", "motors": 3})
    d = mj.MjData(m)
    home = solve(s, m, d, 0, [0.4, 0.014])
    assert len(home["controls"]) == 2 and not home["singular"]
    np.testing.assert_allclose(
        solve(s, m, d, 0, target=home["point"])["point"], home["point"], atol=1e-10
    )
    assert solve(s, m, d, 0, [math.pi * 0.5, 0.0])["singular"]
    assert len(solve(s, m, d, 1)["controls"]) == 1
    lifted = solve(s, m, d, 0, target=[0.0, 0.0, 1.0])
    assert lifted["controls"][1]["value"] == pytest.approx(lifted["controls"][1]["max"])


def test_unloaded_gait_time_steers_all_drives_and_applies_launch_delay():
    s, _, m = compile_design({"task": "turn", "legs": 6})
    d = mj.MjData(m)
    sol = solve(s, m, d, 3, time=0.116)
    for i in range(6):
        expected = 0.116 * math.tau * s["frequency"] * (1 if i % 2 else 0.45)
        assert d.joint(f"leg{i + 1}_hip").qpos[0] == pytest.approx(expected)
    assert any("0.116 s" in row["values"] for row in sol["equations"])
    s, _, m = compile_design({"task": "jump"})
    d = mj.MjData(m)
    assert solve(s, m, d, 0, time=0.16)["controls"][0]["value"] == pytest.approx(0)
    assert solve(s, m, d, 0, time=0.26)["controls"][0]["value"] > 0


def test_display_units_and_bad_inputs():
    s, _, m = compile_design({"linkage": "novel", "genes": [3, 1, 4, 3, 7, 1, 0, 5]})
    d = mj.MjData(m)
    inch = solve(s, m, d, 1, [0.2])
    metric = solve(s, m, d, 1, [0.2], units="mm")
    assert inch["point"] == metric["point"]
    assert " in" in next(
        row["values"]
        for row in inch["equations"]
        if row["title"] == "Forward kinematics"
    )
    assert " mm" in next(
        row["values"]
        for row in metric["equations"]
        if row["title"] == "Forward kinematics"
    )
    for kwargs in [
        {"index": 0, "inputs": [1, 2]},
        {"index": 0, "target": [1, 2, float("nan")]},
        {"index": 2},
        {"index": 0, "time": -1},
    ]:
        with pytest.raises(ValueError):
            solve(s, m, d, **kwargs)


def test_shared_drive_modulation_uses_motor_hip_phase():
    s, _, m = compile_design({"legs": 6, "amplitude": 0.2})
    d = mj.MjData(m)
    # Leg 3 sits half a turn behind leg 1 and shares its shaft.
    follower = solve(s, m, d, 2, [0.0])
    expected = s["frequency"] * math.tau * (1 + 0.42 * (0.2 - 0.8))
    assert d.ctrl[0] == pytest.approx(expected)
    row = next(r for r in follower["equations"] if r["title"] == "Gait rate")
    assert "leg 1" in row["note"]
    assert f"{math.degrees(expected):.1f}°/s" in row["values"]
