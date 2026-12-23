"""Compare the closed-form position and differential map to compiled MuJoCo arms."""

import json

import mujoco as mj
import numpy as np
import pytest

from center.design.arm_math import solve
from center.design.engine import compile_design


def _model(arm="serial", **options):
    spec = {
        "base": "wheels",
        "task": "carry",
        "armType": arm,
        "arms": 2,
        "motors": 8,
        "length": 0.18,
        "width": 0.12,
        "reach": 0.203,
        "payload": 0.09,
    } | options
    s, _, m = compile_design(spec)
    return s, m, mj.MjData(m)


def _values(result):
    return np.array([v["value"] for v in result["controls"]])


def _site(d, index):
    base = d.body("base")
    return (d.site(f"arm{index}_tool").xpos - base.xpos) @ base.xmat.reshape(3, 3)


@pytest.mark.parametrize("family", ["serial", "parallel", "scara"])
@pytest.mark.parametrize("index", [0, 1])
@pytest.mark.parametrize("ratio", [1.0, 4.0])
def test_fk_ik_and_coupled_jacobian(family, index, ratio):
    s, m, d = _model(family, ratio=ratio)
    # Use nontrivial translation and rotation to check the coordinate frame.
    d.qpos[:3] = [0.4, -0.1, 0.3]
    d.qpos[3:7] = [0.8, 0.6, 0, 0]
    start = solve(s, m, d, index)
    assert start["axes"] == [1, 2]
    assert start["trace"][0] == start["trace"][-1]
    lo, hi = np.array([(c["min"], c["max"]) for c in start["controls"]]).T
    assert [c["unit"] for c in start["controls"]] == ["rad", "m"]
    for fraction in ([0.22, 0.75], [0.85, 0.16], [0.56, 0.4]):
        q = lo + fraction * (hi - lo)
        result = solve(s, m, d, index, inputs=q)
        assert result["point"] == pytest.approx(_site(d, index), abs=2e-9)
        assert result["chain"][-1] == pytest.approx(result["point"], abs=2e-9)
        assert np.max(np.abs(d.efc_pos[: d.ne])) < 1e-8
        restored = solve(s, m, d, index, inputs=q, target=result["point"])
        assert _values(restored) == pytest.approx(q, abs=1e-8)
        fd = []
        for delta in np.identity(2) * 1e-6:
            solve(s, m, d, index, inputs=q + delta)
            upper = _site(d, index)
            solve(s, m, d, index, inputs=q - delta)
            lower = _site(d, index)
            fd.append((upper - lower) / 2e-6)
        assert np.asarray(result["jacobian"]) == pytest.approx(np.array(fd).T, abs=1e-8)
        json.dumps(result, allow_nan=False)


@pytest.mark.parametrize("family", ["serial", "parallel", "scara"])
def test_closest_point_at_workspace_boundary(family):
    s, m, d = _model(family, base="fixed", arms=1, motors=3, task="pick")
    for goal in (
        [0.3, 0.65, -0.02],
        [-1, 0.01, 0.31],
        [0, -0.23, 0.09],
        [0, 0.25, 0.128],
    ):
        result = solve(s, m, d, 0, target=goal)
        y = np.array(result["point"])
        assert y[0] == 0.0
        trace = np.array(result["trace"])
        assert (
            np.linalg.norm(y - goal)
            <= np.min(np.linalg.norm(trace - goal, axis=1)) + 1e-9
        )
        for c in result["controls"]:
            assert c["min"] <= c["value"] <= c["max"]
        assert solve(s, m, d, 0, inputs=_values(result))["point"] == pytest.approx(y)
    for point in result["trace"]:
        actual = solve(s, m, d, 0, target=point)["point"]
        assert actual == pytest.approx(point, abs=1e-9)


def test_scara_mirrored_yaw_and_singularity():
    s, m, d = _model("scara")
    p = solve(s, m, d, 0, [0.35, 0.02])["point"]
    q = solve(s, m, d, 1, [-0.35, 0.02])["point"]
    assert np.allclose(p, [-q[0], *q[1:]])
    left = solve(s, m, d, 0, [-1.5, 0.0], target=[p[0], 0.192, p[2]])
    right = solve(s, m, d, 0, [0.5, 0.0], target=[p[0], 0.192, p[2]])
    assert left["point"] == pytest.approx(right["point"])
    assert left["jacobian"][1][0] * right["jacobian"][1][0] < 0
    result = solve(s, m, d, 0, target=[p[0], s["reach"], p[2]])
    assert result["singular"] and abs(result["jacobian"][1][0]) < 1e-9


def test_arm_units_and_invalid_commands():
    s, m, d = _model("parallel")
    inches = solve(s, m, d, 1, [8.0, -1.0])
    mm = solve(s, m, d, 1, [8.0, -1.0], units="mm")
    assert inches["controls"] == mm["controls"]
    assert inches["point"] == mm["point"]
    assert " in" in inches["equations"][0]["values"]
    assert " mm" in mm["equations"][0]["values"]
    assert all(
        set(row) == {"title", "formula", "values", "note"} for row in mm["equations"]
    )
    assert _values(mm) == pytest.approx(
        [mm["controls"][0]["max"], mm["controls"][1]["min"]]
    )
    for bad in [
        {"index": 2},
        {"index": -1},
        {"index": True},
        {"index": 0, "target": [0, np.nan, 1]},
        {"index": 0, "inputs": [False, 0.1]},
        {"index": 0, "inputs": [0.5]},
        {"index": 0, "target": [0, 1]},
        {"index": 0, "units": "cm"},
    ]:
        with pytest.raises(ValueError):
            solve(s, m, d, **bad)
