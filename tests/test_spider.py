"""Spatial spider dimensions, shaft limits, inverse control and foot contacts."""

import json

import mujoco as mj
import numpy as np
import pytest

from center.design import spider
from center.design.analysis import solve, worksheet
from center.design.engine import compile_design, trial

WALK = {
    "base": "walker",
    "linkage": "spider",
    "legs": 6,
    "motors": 18,
    "motor": "lx16",
    "task": "walk",
    "length": 0.21,
    "width": 0.118,
    "height": 0.06,
    "maxLength": 0.4064,
    "maxWidth": 0.4064,
    "crank": 0.03,
    "upper": 0.064,
    "lower": 0.092,
    "frequency": 1.5,
    "stride": 0.042,
    "lift": 0.016,
    "duty": 0.66,
    "gait": "trot",
    "amplitude": 1.0,
    "duration": 4,
}


@pytest.mark.parametrize("legs", [4, 6, 8])
def test_spatial_hinges_and_actuation(legs):
    s, _, m = compile_design(WALK | {"legs": legs, "motors": 3 * legs})
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    assert m.joint("root").type[0] == mj.mjtJoint.mjJNT_FREE
    assert m.nq == 7 + 3 * legs and m.nu == 3 * legs and not m.neq
    assert (m.jnt_type[1:] == mj.mjtJoint.mjJNT_HINGE).all()
    assert m.jnt_limited[1:].all() and m.actuator_forcelimited.all()
    assert np.max(abs(m.jnt_range[1:])) * s["ratio"] <= np.deg2rad(120)
    np.testing.assert_array_equal(m.actuator_trnid[:, 0], np.arange(1, 1 + m.nu))
    for i in range(legs):
        prefix = f"leg{i + 1}_"
        yaw, hip, knee = [d.joint(prefix + name) for name in ("yaw", "hip", "knee")]
        np.testing.assert_allclose(yaw.xaxis, [0, 0, 1])
        assert abs(yaw.xaxis @ hip.xaxis) < 1e-10
        np.testing.assert_allclose(hip.xaxis, knee.xaxis, atol=1e-10)
        sole = d.geom(prefix + "sole").xpos
        chain = np.asarray([yaw.xanchor, hip.xanchor, knee.xanchor, sole])
        np.testing.assert_allclose(
            np.linalg.norm(np.diff(chain, axis=0), axis=1),
            [s["crank"], s["upper"], s["lower"]],
        )
        # The front pair splays forward and the last pair splays aft.
        assert abs(sole[1]) > abs(yaw.xanchor[1]) > s["width"] / 2
        if i < 2:
            assert sole[0] > yaw.xanchor[0]
        if i >= legs - 2:
            assert sole[0] < yaw.xanchor[0]
    d.time = 0.92
    initial = d.qpos.copy()
    spider.drive(s, m, d, 1, 0.55)
    np.testing.assert_array_equal(d.qpos, initial)
    assert not d.qfrc_applied.any() and not d.xfrc_applied.any()
    assert np.max(abs(d.ctrl)) <= s["rpm"] * np.pi / 30
    assert np.all(abs(d.ctrl.reshape(legs, 3)).max(axis=0) > 0)
    mj.mj_step(m, d, nstep=5)
    assert np.max(abs(d.actuator_force)) <= s["torque"] + 1e-9


@pytest.mark.parametrize(
    "leg,q",
    [
        ("leg1", [0.32, 0.21, -0.77]),
        ("leg4", [-0.55, 0.4, 0.23]),
        ("leg6", [0.1, 1.3, 0.67]),
    ],
)
def test_inverse_and_analytic_jacobian_in_both_radial_directions(leg, q):
    s, _, m = compile_design(WALK)
    pose, d = solve(s, m, leg, q)
    json.dumps(pose, allow_nan=False)
    point = d.geom(leg + "_sole").xpos - d.body("base").xpos
    np.testing.assert_allclose(pose["point"], point, atol=1e-9)
    restored, _ = solve(s, m, leg, target=point.tolist())
    assert restored["reached"] and not restored["singular"]
    np.testing.assert_allclose([c["value"] for c in restored["controls"]], q, atol=1e-9)
    jac = np.zeros((3, m.nv))
    mj.mj_jacGeom(m, d, jac, None, m.geom(leg + "_sole").id)
    start = m.joint(leg + "_yaw").dofadr[0]
    np.testing.assert_allclose(pose["jacobian"], jac[:, start : start + 3], atol=1e-9)
    unreachable, _ = solve(s, m, leg, target=[2, -1, 3])
    assert not unreachable["reached"]
    assert all(c["min"] <= c["value"] <= c["max"] for c in unreachable["controls"])


def test_steering_and_tripod_reference_matches_worksheet():
    s, _, m = compile_design(WALK | {"task": "turn"})
    pose, d = solve(s, m, "leg3", time=0.57)
    for i, leg in enumerate(s["_spider"]):
        target = np.add(leg.mount, spider.target(s, i, d.time, turn=0.55))
        np.testing.assert_allclose(
            d.geom(f"leg{i + 1}_sole").xpos - d.body("base").xpos, target, atol=1e-9
        )
    np.testing.assert_allclose(pose["trace"][0], pose["trace"][-1], atol=1e-9)
    sheet = worksheet(s, pose)
    for label in (
        "Coxa yaw",
        "Femur pitch",
        "Knee pitch",
        "Inverse kinematics",
        "Endpoint Jacobian",
        "Gait timing",
        "0.570 s",
        "in/rad",
    ):
        assert label in sheet
    relative_z = [spider.target(s, i, 0.55)[2] + spider.drop(s) for i in range(6)]
    assert [i for i, z in enumerate(relative_z) if z > 0] == [0, 3, 4]


@pytest.mark.parametrize("legs", [4, 6, 8])
@pytest.mark.parametrize("seed", [0, 3])
def test_forward_recoveries_on_every_leg(legs, seed):
    result = trial(WALK | {"legs": legs, "motors": legs * 3}, seed)
    assert result["success"] and result["gaitPass"], result["reason"]
    assert min(result["stepsByLeg"]) >= 4 and result["distance"] > 0.3
    assert not result["report"]["violations"]


def test_turn_and_launch():
    turn = trial(WALK | {"task": "turn"})
    assert turn["success"] and turn["heading"] > 0.5
    assert not turn["report"]["violations"]
    jump = trial(WALK | {"task": "jump", "duration": 1, "distance": 0.01})
    assert jump["success"] and jump["airborne"] > 0.03
    assert not jump["report"]["violations"]


@pytest.mark.parametrize("legs", [4, 6, 8])
def test_run_requires_repeated_airborne_recoveries(legs):
    run = WALK | {
        "legs": legs,
        "motors": 3 * legs,
        "task": "run",
        "frequency": 5.5,
        "duty": 0.38,
        "lift": 0.020,
        "stride": 0.025,
    }
    result = trial(run, seed=3)
    assert result["success"] and result["gaitPass"], result["reason"]
    assert result["flightLandings"] >= 10 and result["distance"] > 1.2
    assert not result["report"]["violations"]


def test_mass_edits_apply_once_per_servo_on_supporting_links():
    def model(kg):
        return compile_design(WALK | {"overrides": {"motor": {"kg": kg}}}, seed=3)

    s, _, a = model(0.054)
    _, _, b = model(0.052)
    delta = 0.002 * s["conditions"]["massScale"]
    assert a.body_subtreemass[0] - b.body_subtreemass[0] == pytest.approx(
        s["motors"] * delta
    )
    # Each yaw case is on the chassis, each hip case on the coxa, each
    # knee case on the femur. The tibia and feet carry no drives.
    changes = a.body_mass - b.body_mass
    assert changes[a.body("base").id] == pytest.approx(s["legs"] * delta)
    for i in range(s["legs"]):
        for joint, count in (("yaw", 1), ("hip", 1), ("knee", 0)):
            link = a.body(f"leg{i + 1}_{joint}_link").id
            assert changes[link] == pytest.approx(count * delta)
