"""Exercise the six actuators, actual closed loops, equations and export tree."""

import math

import mujoco as mj
import numpy as np
import pytest

from center.design.analysis import solve, worksheet
from center.design.engine import compile_design, trial
from center.design.parallel_arm import PINION
from center.design.urdf import robot

ARM = {"task": "reach", "base": "fixed", "arms": 1, "motors": 6, "armType": "parallel"}
STROKES = [0.003, 0.006, 0.007, -0.002, 0.003, 0.001]


def test_six_real_drives_and_loaded_reach():
    spec = ARM | {"payload": 0.08}
    s, _, m = compile_design(spec)
    assert s["armMotors"] == 6
    assert m.nu == 6 and m.nv == 21 and m.neq == 5
    for j, idx in enumerate(m.actuator_trnid[:, 0], 1):
        assert m.joint(idx).name == f"arm0_strut{j}_stroke"
        assert m.jnt_type[idx] == mj.mjtJoint.mjJNT_SLIDE
    home, d = solve(s, m, "arm1")
    assert d.ne == 15 and d.ncon == 0
    goal = d.geom("reach_goal0").xpos - d.body("base").xpos
    np.testing.assert_allclose(goal, [0, s["distance"], s["height"] / 2 + s["reachZ"]])
    assert math.dist(home["point"], goal) > 0.015
    for seed in (0, 1, 2):
        out = trial(spec, seed)
        assert out["success"], out["reason"]
        assert out["error"] < 0.002 and out["closure"] < 0.0001
        assert out["penetration"] < 0.0001 and out["wh"] > 0


def test_spatial_fk_ik_and_differential_match_closed_model():
    s, _, m = compile_design(ARM)
    pose, d = solve(s, m, "arm1", inputs=STROKES)
    assert not pose["singular"]
    assert len(pose["controls"]) == 6
    assert all(c["unit"] == "m" for c in pose["controls"])
    assert "Inverse kinematics" in worksheet(s, pose)
    assert np.max(abs(d.efc_pos[: d.ne])) < 1e-8
    # A non-axis-aligned tool offset exercises the angular velocity term.
    R = d.body("arm0_flange").xmat.copy()
    assert not np.allclose(R, np.eye(3).ravel())
    target = np.array(pose["point"]) + [0.008, 0.003, -0.003]
    at, ik = solve(s, m, "arm1", inputs=STROKES, target=target.tolist())
    assert at["reached"] and np.max(abs(ik.efc_pos[: ik.ne])) < 1e-8
    np.testing.assert_allclose(ik.body("arm0_flange").xmat, R, atol=1e-8)
    q = [c["value"] for c in at["controls"]]
    back, _ = solve(s, m, "arm1", inputs=q)
    np.testing.assert_allclose(back["point"], target, atol=1e-8)

    def point(q):
        return np.array(solve(s, m, "arm1", inputs=q)[0]["point"])

    h = 1e-7
    finite = np.column_stack(
        [(point(STROKES + v) - point(STROKES - v)) / (2 * h) for v in np.eye(6) * h]
    )
    np.testing.assert_allclose(finite, pose["jacobian"], atol=1e-6)


def test_limits_unreachable_pose_and_geometry_changes():
    s, _, m = compile_design(ARM | {"ratio": 2, "motor": "lx16", "units": "mm"})
    max_stroke = PINION * math.pi / 3
    np.testing.assert_allclose(m.actuator_ctrlrange[:, 1], max_stroke / PINION)
    missed, d = solve(s, m, "arm1", target=[0.5, 0.1, 0.1])
    assert not missed["reached"] and missed["distance"] > 0.3
    assert " mm" in worksheet(s, missed)
    assert np.max(abs(d.efc_pos[: d.ne])) < 1e-8
    assert max(abs(c["value"]) for c in missed["controls"]) == pytest.approx(max_stroke)
    # A mutually impossible set of strokes cannot break a closure.
    safe, d = solve(s, m, "arm1", inputs=[0.1, -0.1] * 3)
    assert len(safe["notes"]) >= 3
    assert np.max(abs(d.efc_pos[: d.ne])) < 1e-8
    with pytest.raises(ValueError, match="6 finite"):
        solve(s, m, "arm1", inputs=[0.001] * 5)
    envelopes = []
    for shape in (0.25, 0.75):
        s, _, m = compile_design(ARM | {"armShape": shape})
        pose, _ = solve(s, m, "arm1")
        envelopes.append(pose["trace"])
    assert not np.allclose(*envelopes)


def test_paired_payload_and_mobile_arm():
    spec = ARM | {
        "arms": 2,
        "motors": 12,
        "length": 0.19,
        "width": 0.145,
        "payload": 0.1,
    }
    s, _, m = compile_design(spec)
    assert m.nu == 12 and m.neq == 10
    _, _, empty = compile_design(spec | {"payload": 0})
    for i in range(2):
        name = f"arm{i}_flange"
        delta = m.body(name).mass[0] - empty.body(name).mass[0]
        assert delta == pytest.approx(0.05)
    _, d = solve(s, m, "arm2", inputs=STROKES)
    assert d.joint("arm0_strut1_stroke").qpos[0] == 0
    assert d.joint("arm1_strut1_stroke").qpos[0] == pytest.approx(STROKES[0])
    assert trial(spec)["success"]
    mobile = ARM | {"base": "wheels", "task": "travel", "motors": 8, "armMotors": 6}
    assert trial(mobile)["success"]


def test_urdf_and_closure_sidecar_agree_away_from_home():
    s, xml, m = compile_design(ARM)
    _, d = solve(s, m, "arm1", inputs=STROKES)
    urdf, sidecar = robot(s, m, xml)
    tree = mj.MjModel.from_xml_string(urdf.decode())
    replay = mj.MjData(tree)
    for i in range(m.njnt):
        name = m.joint(i).name
        replay.joint(name).qpos[:] = d.joint(name).qpos
    mj.mj_forward(tree, replay)
    assert len(sidecar["closures"]) == 5

    def anchor(name, p):
        body = replay.body(name)
        return body.xpos + body.xmat.reshape(3, 3) @ p

    for edge in sidecar["closures"]:
        a = anchor(edge["body1"], edge["anchor1"])
        b = anchor(edge["body2"], edge["anchor2"])
        np.testing.assert_allclose(a, b, atol=1e-8)
    np.testing.assert_allclose(
        replay.body("arm0_flange").xmat, d.body("arm0_flange").xmat, atol=1e-8
    )
