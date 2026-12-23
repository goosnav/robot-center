"""Analytic drive kinematics against the actual assembled model."""

import json
from math import cos, isfinite, pi, sin

import mujoco as mj
import numpy as np
import pytest

from center.design.drive_math import solve
from center.design.engine import compile_design


def assembly(**options):
    s, _, m = compile_design({"base": "wheels"} | options)
    return s, m, mj.MjData(m)


@pytest.mark.parametrize(
    "base,belt", [("wheels", False), ("tracks", False), ("tracks", True)]
)
@pytest.mark.parametrize("rates", [(0, 0), (2, 2), (-1, -2), (1, -1), (0, 2)])
def test_round_trip_and_trace(base, belt, rates):
    s, m, d = assembly(base=base, belt=belt)
    initial = d.qpos.copy()
    out = solve(s, m, d, 0, inputs=rates)
    json.dumps(out, allow_nan=False)
    # Use compiled axle coordinates and the actual contacting cylinder.
    width = m.body("left_wheel0").pos[1] - m.body("right_wheel0").pos[1]
    r = m.geom("left_wheel0_rim").size[0]
    left, right = np.array(rates) * r
    yaw = (right - left) / width
    speed = (left + right) / 2
    assert out["point"] == pytest.approx([speed, yaw, 0])
    assert not out["singular"]
    assert np.asarray(out["jacobian"]) @ rates == pytest.approx(out["point"])
    assert out["axes"] == [0, 1]
    assert not out["chain"]
    assert np.array_equal(initial, d.qpos) and d.time == 0
    assert d.body("base").xpos[2] == pytest.approx(s["z"])
    assert out["trace"][0] == [0, 0, 0]
    for t, p in zip(np.linspace(0.0, 1.0, len(out["trace"])), out["trace"]):
        x = speed / yaw * sin(yaw * t) if yaw else speed * t
        y = speed / yaw * (1 - cos(yaw * t)) if yaw else 0
        assert p == pytest.approx([x, y, 0])
    inverse = solve(s, m, d, 0, target=out["point"])
    assert [c["value"] for c in inverse["controls"]] == pytest.approx(rates)
    assert d.ctrl == pytest.approx(rates)


def test_limits_feedback_curvature_and_no_arm_commands():
    s, m, d = assembly(arms=1, motors=5, ratio=2)
    d.ctrl[2:] = 0.04
    limit = s["rpm"] * pi / 30
    clipped = solve(s, m, d, 0, inputs=[100, -100])
    assert [c["value"] for c in clipped["controls"]] == pytest.approx([limit, -limit])
    assert any("clipped" in note for note in clipped["notes"])
    target = [-1, 2, 0]
    inverse = solve(s, m, d, 0, target=target)
    v, yaw, _ = inverse["point"]
    assert -1 < v < 0
    assert yaw / v == pytest.approx(-2)
    assert abs(d.ctrl[:2]).max() == pytest.approx(limit)
    assert d.ctrl[2:] == pytest.approx([0.04] * 3)
    assert any("scaled" in note for note in inverse["notes"])


def test_units_only_change_display_and_near_straight_is_stable():
    s, m, d = assembly(radius=0.0254)
    inch = solve(s, m, d, 0)
    mm = solve(s, m, d, 0, units="mm")
    assert inch["point"] == mm["point"] and inch["trace"] == mm["trace"]
    assert "1 in" in inch["equations"][0]["values"]
    assert "25.4 mm" in mm["equations"][0]["values"]
    forward = next(
        e["values"] for e in inch["equations"] if e["title"] == "Forward kinematics"
    )
    assert f"{inch['point'][1]:.4g} rad/s = " in forward and "°/s" in forward
    out = solve(s, m, d, 0, inputs=[1, 1 + 1e-12])
    x, y, _ = out["trace"][-1]
    assert isfinite(x) and x == pytest.approx(0.0254)
    assert y > 0
    assert y / x == pytest.approx(out["point"][1] / 2, abs=1e-20)


def test_reject_wrong_drive_or_nonfinite_command():
    with pytest.raises(ValueError, match="base"):
        solve(*assembly(base="walker"), 0)
    with pytest.raises(ValueError, match="finite"):
        solve(*assembly(), 0, target=[0, float("inf"), 0])
