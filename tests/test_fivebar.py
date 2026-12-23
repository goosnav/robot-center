"""Exercise the same independent closed-chain hips in analysis and contact trials."""

from math import dist
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
import pytest

from center.design.analysis import solve
from center.design.engine import compile_design, trial
from center.design.fivebar import Geometry, command, mount
from center.design.urdf import robot

WALK = {
    "base": "walker",
    "linkage": "fivebar",
    "legs": 4,
    "motors": 0,
    "length": 0.19,
    "width": 0.115,
    "height": 0.055,
    "upper": 0.065,
    "lower": 0.078,
    "crank": 0.022,
    "gait": "trot",
    "duration": 4,
    "motor": "lx16",
    "task": "walk",
    "frequency": 1.3,
    "stride": 0.046,
    "duty": 0.68,
    "lift": 0.016,
    "ratio": 1,
    "amplitude": 0.8,
}

RUN = {
    **WALK,
    "task": "run",
    "frequency": 4.15,
    "duty": 0.36,
    "lift": 0.013,
    "stride": 0.027,
    "amplitude": 1.09,
    "ratio": 0.85,
}
BIPED = {
    **WALK,
    "legs": 2,
    "frequency": 4.85,
    "duty": 0.8,
    "lift": 0.012,
    "stride": 0.024,
    "ratio": 0.85,
    "width": 0.1,
    "height": 0.05,
}


def _local_sole(d, i):
    base = d.body("base")
    return base.xmat.reshape(3, 3).T @ (d.geom(f"leg{i + 1}_sole").xpos - base.xpos)


@pytest.mark.parametrize("legs", [2, 4, 6, 8])
def test_fivebar_closure_and_export(legs):
    s, xml, m = compile_design({**WALK, "legs": legs})
    assert m.nu == s["driveMotors"] == 2 * legs
    assert m.jnt_type[0] == mj.mjtJoint.mjJNT_FREE
    assert m.neq == legs and np.all(m.eq_type == mj.mjtEq.mjEQ_CONNECT)
    names = [m.joint(j).name for j in m.actuator_trnid[:, 0]]
    assert names == [
        f"leg{i + 1}_{key}_hip" for i in range(legs) for key in ("front", "rear")
    ]
    urdf, constraints = robot(s, m, xml)
    joints = {j.attrib["name"] for j in ET.fromstring(urdf).findall("joint")}
    assert set(names) <= joints
    assert len(constraints["actuator"]) == 2 * legs
    assert [entry["type"] for entry in constraints["equality"]] == ["connect"] * legs
    pose, d = solve(s, m, f"leg{legs}", time=0.493)
    assert d.ne == 3 * legs
    np.testing.assert_allclose(d.efc_pos[: d.ne], 0, atol=1e-8)
    g = Geometry.design(s)
    for i in range(legs):
        a, y = mount(s, i)
        x, z = g.endpoint(command(s, g, i, d.time, 1.0, 0.0))
        np.testing.assert_allclose(_local_sole(d, i), [a + x, y, z], atol=1e-8)
    assert pose["axes"] == [0, 2] and len(pose["controls"]) == 2
    assert pose["chain"][0] == pose["chain"][-1] == pose["point"]
    lengths = [dist(a, b) for a, b in zip(pose["chain"], pose["chain"][1:])]
    np.testing.assert_allclose(
        lengths, [g.lower, g.upper, 2 * g.half, g.upper, g.lower], atol=1e-9
    )
    np.testing.assert_allclose(pose["trace"][0], pose["trace"][-1], atol=1e-9)


@pytest.mark.parametrize("q", [[0.12, 0.22], [0.01, -0.06], [-0.13, 0.12]])
def test_fivebar_inverse_and_velocity(q):
    s, _, m = compile_design(WALK)
    pose, d = solve(s, m, "leg3", inputs=q)
    np.testing.assert_allclose(_local_sole(d, 2), pose["point"], atol=1e-8)
    fit, _ = solve(s, m, "leg3", target=pose["point"])
    assert fit["reached"] and fit["distance"] < 1e-8
    assert not fit["singular"]
    np.testing.assert_allclose([c["value"] for c in fit["controls"]], q, atol=1e-8)

    def sole(inputs):
        _, data = solve(s, m, "leg3", inputs=inputs)
        return _local_sole(data, 2)

    delta = 1e-6
    fd = [(sole(q + h) - sole(q - h)) / (2 * delta) for h in np.eye(2) * delta]
    np.testing.assert_allclose(pose["jacobian"], np.array(fd).T, atol=1e-8)


def test_fivebar_unreachable_target_stays_closed():
    s, _, m = compile_design(WALK)
    pose, d = solve(s, m, "leg2", inputs=[-6.0, 6.0], target=[0.5, 0.8, -0.6])
    assert not pose["reached"]
    assert pose["point"][1] == mount(s, 1)[1]
    assert all(c["min"] <= c["value"] <= c["max"] for c in pose["controls"])
    np.testing.assert_allclose(d.efc_pos[: d.ne], 0, atol=1e-8)
    with pytest.raises(ValueError, match="half-spacing"):
        compile_design({**WALK, "crank": 0.078})
    with pytest.raises(ValueError, match="joint"):
        solve(s, m, "leg1", inputs=[0.0])


@pytest.mark.parametrize("spec", [BIPED, WALK, RUN], ids=["biped", "trot", "run"])
@pytest.mark.parametrize("seed", [0, 3])
def test_free_chassis_steps(spec, seed):
    r = trial(spec, seed)
    assert r["success"], r["reason"]
    assert not r["report"]["violations"]
    assert r["distance"] > 0.2
    assert r["closure"] < 0.002
    assert r["gaitPass"] and min(r["stepsByLeg"]) >= 2
    if spec["task"] == "run":
        assert r["flights"] >= 2 and r["airborne"] >= 0.02


def test_fivebar_steering_and_jump():
    turn = trial({**WALK, "task": "turn"})
    assert turn["success"] and turn["heading"] > 0.25
    jump = trial({**WALK, "task": "jump", "duration": 1, "distance": 0.01})
    assert jump["success"] and jump["jump"] >= 0.01
