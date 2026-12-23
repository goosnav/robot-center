"""Open-chain RRR mechanics, bounded actuation and measured dynamic stepping."""

import csv
import io
import json
import subprocess
import sys
import zipfile

import mujoco as mj
import numpy as np
import pytest
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_Reader

from center.design import direct
from center.design.analysis import solve, worksheet
from center.design.engine import compile_design, trial
from center.design.export import bundle
from center.design.starts import STARTS

WALK = {
    "base": "walker",
    "task": "walk",
    "linkage": "rrr",
    "legs": 4,
    "motors": 12,
    "motor": "lx16",
    "duration": 4,
    **STARTS["rrr"]["walk"]["4"],
}
RUN = WALK | {"task": "run", **STARTS["rrr"]["run"]["4"]}
BIPED = WALK | {"legs": 2, "motors": 6, **STARTS["rrr"]["walk"]["2"]}


@pytest.mark.parametrize("legs", [2, 4, 6, 8])
def test_independent_limited_hinges_on_free_chassis(legs):
    s, _, m = compile_design(
        WALK | {"legs": legs, "motors": 3 * legs, "length": max(0.21, legs * 0.055)}
    )
    assert m.nq == 7 + 3 * legs and m.nu == 3 * legs and m.neq == 0
    assert m.joint("root").type[0] == mj.mjtJoint.mjJNT_FREE
    assert np.all(m.jnt_type[1:] == mj.mjtJoint.mjJNT_HINGE)
    np.testing.assert_array_equal(m.actuator_trnid[:, 0], np.arange(1, 1 + 3 * legs))
    assert m.jnt_limited[1:].all()
    assert np.max(abs(m.jnt_range[1:])) * s["ratio"] <= np.deg2rad(120)
    d = mj.MjData(m)
    d.time = 0.85
    d.joint("leg1_roll").qpos[0] = 0.1
    before = d.qpos.copy()
    direct.drive(s, m, d, 1, 0.55)
    np.testing.assert_array_equal(d.qpos, before)
    assert not d.qfrc_applied.any() and not d.xfrc_applied.any()
    assert np.max(abs(d.ctrl)) <= s["rpm"] * np.pi / 30
    assert np.all(abs(d.ctrl.reshape(legs, 3)).max(axis=0) > 0)
    mj.mj_step(m, d, nstep=5)
    assert abs(d.actuator_force).max() <= s["torque"] + 1e-9


@pytest.mark.parametrize(
    "leg,inputs",
    [
        ("leg1", [0.4, 0.23, -0.18]),
        ("leg4", [-0.35, -0.1, 0.6]),
        ("leg2", [0.31, 1.3, 1.2]),
    ],
)
def test_xyz_inverse_with_both_roll_branches_and_jacobian(leg, inputs):
    s, _, m = compile_design(WALK)
    pose, d = solve(s, m, leg, inputs)
    json.dumps(pose, allow_nan=False)
    assert len(pose["controls"]) == 3
    np.testing.assert_allclose(
        pose["point"], d.geom(leg + "_sole").xpos - d.body("base").xpos, atol=1e-9
    )
    restored, _ = solve(s, m, leg, target=pose["point"])
    assert restored["reached"]
    np.testing.assert_allclose(restored["point"], pose["point"], atol=1e-9)
    np.testing.assert_allclose(pose["trace"][0], pose["trace"][-1], atol=1e-9)
    J = np.zeros((3, m.nv))
    mj.mj_jacGeom(m, d, J, None, m.geom(leg + "_sole").id)
    start = m.joint(leg + "_roll").dofadr[0]
    np.testing.assert_allclose(pose["jacobian"], J[:, start : start + 3], atol=1e-9)
    assert not pose["singular"]
    outside, _ = solve(s, m, leg, target=[3, -4, 1])
    assert not outside["reached"]
    assert outside["distance"] < min(
        np.linalg.norm(np.array(pose["trace"]) - outside["target"], axis=1)
    )
    assert all(c["min"] <= c["value"] <= c["max"] for c in outside["controls"])


def test_reference_steering_phase_and_worksheet():
    s, _, m = compile_design(WALK | {"task": "turn", "phase": 0.21})
    pose, d = solve(s, m, "leg3", time=0.46)
    for i, leg in enumerate(s["_rrr"]):
        xyz = np.add(leg.mount, direct.target(s, i, d.time, turn=0.55))
        np.testing.assert_allclose(
            d.geom(f"leg{i + 1}_sole").xpos - d.body("base").xpos, xyz, atol=1e-9
        )
    sheet = worksheet(s, pose)
    for text in [
        "Hip roll",
        "Hip pitch",
        "Knee pitch",
        "Forward kinematics",
        "Inverse kinematics",
        "Endpoint Jacobian",
        "Gait timing",
        "0.460 s",
        "in/rad",
    ]:
        assert text in sheet
    for inputs in [[0, 0], [0, np.inf, 0], [0, 0, 0, 0]]:
        with pytest.raises(ValueError):
            solve(s, m, "leg1", inputs)
    s, _, m = compile_design(WALK | {"task": "jump", "units": "mm"})
    pose, _ = solve(s, m, "leg1", time=0.18)
    assert "Launch law" in worksheet(s, pose) and "mm/rad" in worksheet(s, pose)
    assert pose["point"][2] > solve(s, m, "leg1", time=0.235)[0]["point"][2]
    jump = trial(WALK | {"task": "jump", "duration": 1, "distance": 0.01})
    assert jump["success"] and jump["airborne"] >= 0.03
    assert not jump["report"]["violations"]


@pytest.mark.parametrize("spec,distance", [(WALK, 0.35), (RUN, 1.4), (BIPED, 0.18)])
@pytest.mark.parametrize("seed", [0, 3])
def test_repeated_recoveries_are_measured_from_ground_contacts(spec, distance, seed):
    result = trial(spec, seed)
    assert result["success"] and result["gaitPass"], result["reason"]
    assert result["distance"] > distance
    assert min(result["stepsByLeg"]) >= 5
    assert not result["report"]["violations"]
    if spec["task"] == "run":
        assert result["flights"] >= 3 and result["airborne"] >= 0.02
    elif spec["legs"] == 4:
        assert result["flights"] == 0


@pytest.mark.parametrize(
    "spec",
    [
        RUN,
        BIPED
        | {
            "linkage": "fivebar",
            "motors": 4,
            "units": "mm",
            **STARTS["fivebar"]["walk"]["2"],
        },
    ],
)
def test_articulated_drive_archive(spec, tmp_path):
    with zipfile.ZipFile(io.BytesIO(bundle(spec))) as archive:
        archive.extractall(tmp_path)
        tree = mj.MjModel.from_xml_string(archive.read("robot.urdf"))
        scene = mj.MjModel.from_xml_string(archive.read("scene.xml"))
        controller = json.loads(archive.read("controller.json"))
        constraints = json.loads(archive.read("constraints.json"))
        result = json.loads(archive.read("report.json"))["result"]
        assert len(controller["channels"]) == spec["motors"] == scene.nu
        assert tree.njnt == scene.njnt - 1
        for i, channel in enumerate(controller["channels"]):
            assert channel["actuator"] == scene.actuator(i).name
            assert channel["joint"] == scene.joint(scene.actuator_trnid[i, 0]).name
            assert channel["index"] == i and channel["unit"] == "rad/s"
            np.testing.assert_allclose(
                tree.joint(channel["joint"]).range, scene.joint(channel["joint"]).range
            )
        pivots = list(csv.DictReader(archive.read("pivots.csv").decode().splitlines()))
        assert len(pivots) == tree.njnt + len(constraints["closures"])
        assert scene.neq == len(constraints["closures"])
        if spec["linkage"] == "fivebar":
            assert len(constraints["closures"]) == spec["legs"]
            assert len(constraints["springs"]) == spec["legs"]
            d = mj.MjData(tree)
            mj.mj_forward(tree, d)
            for pin in constraints["closures"]:
                ends = []
                for index in ("1", "2"):
                    body = d.body(pin["body" + index])
                    ends.append(
                        body.xpos + body.xmat.reshape(3, 3) @ pin["anchor" + index]
                    )
                np.testing.assert_allclose(*ends, atol=1e-8)
        else:
            assert not constraints["closures"]
        rows = list(csv.DictReader(archive.read("footfalls.csv").decode().splitlines()))
        assert len(rows) == len(controller["commands"])
        assert float(rows[-1]["time_s"]) == pytest.approx(spec["duration"])
        for i, steps in enumerate(result["stepsByLeg"]):
            assert sum(int(row[f"leg{i + 1}_step"]) for row in rows) == steps
        if spec["task"] == "run":
            assert sum(int(row["recovered_flight"]) for row in rows) >= 4
        step = archive.read("assembly.step")
        assert (b"INCH" in step) == (spec.get("units", "in") == "in")
        assert b"leg1_sole" in step
        reader = STEPControl_Reader()
        assert reader.ReadStream("assembly.step", io.BytesIO(step)) == IFSelect_RetDone
        assert reader.TransferRoots() == 1
        sheet = archive.read("kinematics.txt").decode()
        assert "Forward kinematics" in sheet and "Inverse kinematics" in sheet
    subprocess.run([sys.executable, "replay.py", "--check"], cwd=tmp_path, check=True)
