"""Independent checks of spatial positioning, drive travel and physical trials."""

import json
from math import dist

import mujoco as mj
import numpy as np
import pytest

from center.design.analysis import solve
from center.design.engine import compile_design, simulate, trial
from center.design.serial_math import Chain
from center.design.urdf import robot


def fixed(n, **kwargs):
    return {
        "base": "fixed",
        "arms": 1,
        "motors": n,
        "armType": "serial",
        "task": "reach",
        **kwargs,
    }


@pytest.mark.parametrize("n", [4, 5, 6])
def test_reach_from_folded_home_and_export(n):
    s, xml, m = compile_design(fixed(n, payload=0.04))
    probe = mj.MjData(m)
    mj.mj_forward(m, probe)
    assert m.nu == m.njnt == n
    assert dist(probe.site("arm0_tool").xpos, probe.geom("reach_goal0").xpos) > 0.05
    log = {"commands": []}
    replay = simulate(s, m, True, log)
    assert replay["result"]["success"] and replay["result"]["error"] < 1e-4
    assert not replay["report"]["violations"]
    assert min(np.abs(log["final"])) > 0.05
    ctrl = np.array([c[0] for c in log["commands"]])
    assert np.max(np.abs(np.diff(ctrl, axis=0))) <= s["rpm"] * np.pi / 3000 + 1e-8
    urdf, sidecar = robot(s, m, xml)
    imported = mj.MjModel.from_xml_string(urdf.decode())
    assert imported.njnt == n and len(sidecar["actuator"]) == n
    np.testing.assert_allclose(imported.jnt_range, m.jnt_range)


@pytest.mark.parametrize("n", [4, 5, 6])
def test_spatial_fk_ik_and_jacobian(n):
    s, _, m = compile_design(fixed(n, armShape=0.36))
    pose, d = solve(s, m, inputs=np.linspace(-0.1, 0.2, n), target=[0.028, 0.12, 0.11])
    assert pose["reached"] and not pose["singular"]
    assert len(pose["chain"]) == n + 1 and len(pose["controls"]) == n
    assert "Inverse kinematics" in json.dumps(pose, allow_nan=False)
    arm = Chain(s, 0)
    q = d.qpos.copy()
    eps = 1e-6
    fd = np.array(
        [(arm.fk(q + e) - arm.fk(q - e)) / (2 * eps) for e in np.eye(n) * eps]
    )
    np.testing.assert_allclose(fd.T, pose["jacobian"], atol=1e-8)
    if n >= 5:
        np.testing.assert_allclose(fd[-1], 0, atol=1e-8)
        original = d.site("arm0_tool").xmat.copy()
        d.qpos[-1] += 0.4
        mj.mj_forward(m, d)
        assert not np.allclose(d.site("arm0_tool").xmat, original)
    singular, _ = solve(s, m, inputs=-arm.home)
    assert singular["singular"]
    miss, _ = solve(s, m, target=[0.7, 0.9, 1.1])
    assert not miss["reached"] and miss["distance"] > 1


def test_bilateral_mobile_and_infeasible_designs():
    arms = fixed(10, arms=2, payload=0.08)
    loaded, _, m = compile_design(arms, seed=2)
    _, _, empty = compile_design(arms | {"payload": 0}, seed=2)
    for i in range(2):
        name = f"arm{i}_roll_link"
        delta = m.body(name).mass[0] - empty.body(name).mass[0]
        assert delta == pytest.approx(loaded["payload"] / 2)
    assert simulate(loaded, m)["success"]
    assert trial(fixed(7, base="wheels", armMotors=5))["success"]
    assert not trial(fixed(5, distance=0.6))["success"]
    _, _, geared = compile_design(fixed(5, ratio=2))
    assert np.max(np.ptp(geared.jnt_range, axis=1)) <= np.radians(120) + 1e-8


def test_six_axis_target_needs_nonzero_wrist_yaw():
    s, _, m = compile_design(fixed(6))
    target = [-0.10721896, -0.04478681, 0.04856296]
    pose, _ = solve(s, m, target=target)
    assert pose["reached"]
    swivel = pose["controls"][4]["value"]
    # At the turntable stop, the probe still needs over 1 mm of lateral travel.
    assert abs(Chain(s, 0).e * np.sin(swivel)) > 0.001
