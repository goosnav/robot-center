"""Check tool frames, travel, collisions, inertia and shared arm geometry."""

from itertools import combinations
from math import cos, sin, tau
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
import pytest

from center.design.effector import PRESETS, fingers, motors, tcp, validate
from center.design.effector_geometry import assembly
from center.design.engine import compile_design
from center.design.scene import Scene
from center.design.urdf import robot


@pytest.mark.parametrize("kind", PRESETS)
@pytest.mark.parametrize(
    "shape",
    [
        {},
        {
            "opening": 0.012,
            "stroke": 0.0056,
            "thickness": 0.002,
            "finger": 0.018,
            "pad": 0.018,
            "boltCircle": 0.009,
            "flange": 0.018,
            "cup": 0.005,
        },
        {
            "stroke": 0.08,
            "opening": 0.17,
            "thickness": 0.016,
            "flange": 0.07,
            "boltCircle": 0.062,
            "cup": 0.09,
        },
    ],
)
def test_clearances_and_contact_faces(kind, shape):
    e = validate(PRESETS[kind] | shape)
    _, m = assembly(e)
    d = mj.MjData(m)
    scene = Scene(m)
    for q in (0, e["stroke"]):
        d.qpos[:] = q
        mj.mj_forward(m, d)
        scene.sample(d)
        assert d.ncon == 0
        # Also catch interference within rigid subassemblies and decorative solids,
        # which the contact solver intentionally ignores.
        for i, j in combinations(scene.geoms, 2):
            gap = mj.mj_geomDistance(m, d, i, j, 0.1, None)
            assert gap >= -1e-7, (m.geom(i).name, m.geom(j).name, gap)
        for i in range(fingers(e)):
            pad = m.geom(f"tool_pad{i}")
            angle = tau * i / fingers(e)
            direction = np.array([cos(angle), 0, sin(angle)])
            face = d.geom_xpos[pad.id] - direction * pad.size[0]
            target = direction * (e["opening"] / 2 - q) + [0, tcp(e), 0]
            np.testing.assert_allclose(face, target, atol=1e-9)
            assert pad.friction[0] == pytest.approx(e["friction"])
    assert scene.low[1] == pytest.approx(0, abs=1e-9)
    if kind == "vacuum":
        assert scene.high[1] == pytest.approx(tcp(e))
        assert m.geom("tool_lip").size[0] * 2 == pytest.approx(e["cup"])
    else:
        assert scene.high[1] == pytest.approx(0.024 + e["finger"])


@pytest.mark.parametrize("kind", ["parallel", "radial"])
def test_one_effort_motor_synchronizes_all_slides(kind):
    e = validate({"kind": kind, "pinion": 0.006, "torque": 0.15, "efficiency": 0.6})
    _, m = assembly(e)
    d = mj.MjData(m)
    assert m.nu == 1 and m.njnt == fingers(e) and m.neq == fingers(e) - 1
    d.ctrl[0] = 1
    mj.mj_forward(m, d)
    assert d.qfrc_actuator[0] == pytest.approx(0.15 * 0.6 / 0.006)
    d.ctrl[0] = 0.006
    mj.mj_step(m, d, nstep=50)
    assert 0 < min(d.qpos) <= max(d.qpos) < e["stroke"]
    assert np.ptp(d.qpos) < 1e-5
    mj.mj_step(m, d, nstep=400)
    np.testing.assert_allclose(d.qpos, e["stroke"], atol=1e-5)
    d.ctrl[0] = -0.006
    mj.mj_step(m, d, nstep=500)
    np.testing.assert_allclose(d.qpos, 0, atol=1e-5)


@pytest.mark.parametrize("kind", PRESETS)
def test_tool_urdf_and_stock(kind):
    e = PRESETS[kind]
    xml, m = assembly(e)
    _, metal = assembly(e | {"material": "aluminum"})
    assert metal.body_subtreemass[1] > m.body_subtreemass[1] > 0
    s = {"effector": e, "base": "fixed", "z": 0}
    description, sidecar = robot(s, m, xml)
    restored = mj.MjModel.from_xml_string(description.decode())
    np.testing.assert_allclose(restored.body_mass, m.body_mass)
    np.testing.assert_allclose(restored.jnt_range, m.jnt_range)
    assert len(sidecar["actuator"]) == motors(e)
    root = ET.fromstring(description)
    if motors(e):
        limit = root.find("joint[@name='tool_slide0']/limit")
        assert float(limit.get("effort")) == pytest.approx(
            e["torque"] * e["efficiency"] / e["pinion"]
        )
        assert float(limit.get("velocity")) == pytest.approx(0.1)
    followers = root.findall("joint/mimic")
    assert len(followers) == max(0, fingers(e) - 1)
    assert all(joint.get("joint") == "tool_slide0" for joint in followers)


@pytest.mark.parametrize("arm", ["serial", "parallel"])
@pytest.mark.parametrize("kind", PRESETS)
def test_each_mounted_part_matches_inspector(arm, kind):
    e = validate({"kind": kind, "finger": 0.052, "pad": 0.011, "cup": 0.019})
    _, solo = assembly(e)
    _, _, mounted = compile_design(
        {
            "base": "fixed",
            "arms": 1,
            "motors": 6 + motors(e),
            "armType": arm,
            "task": "reach",
            "effector": e,
        }
    )
    a, b = mj.MjData(solo), mj.MjData(mounted)
    for i in range(fingers(e)):
        a.qpos[i] = b.joint(f"arm0_tool_slide{i}").qpos[0] = 0.005
    mj.mj_forward(solo, a)
    mj.mj_forward(mounted, b)
    site = b.site("arm0_tool")
    rot = site.xmat.reshape(3, 3)
    origin = site.xpos - rot[:, 1] * tcp(e)
    plate = mounted.geom("arm0_wrist_adapter")
    np.testing.assert_allclose(
        b.geom_xpos[plate.id] + rot[:, 1] * plate.size[1], origin, atol=1e-9
    )
    assert plate.size[0] == pytest.approx(e["flange"] / 2)
    for i in Scene(solo).geoms:
        j = mounted.geom("arm0_" + solo.geom(i).name).id
        np.testing.assert_allclose(mounted.geom_size[j], solo.geom_size[i])
        np.testing.assert_allclose(
            b.geom_xpos[j], origin + rot @ a.geom_xpos[i], atol=1e-9
        )
        np.testing.assert_allclose(
            b.geom_xmat[j].reshape(3, 3), rot @ a.geom_xmat[i].reshape(3, 3), atol=1e-9
        )
