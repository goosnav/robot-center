"""Motor budgets, tool-center kinematics and unloaded positioning with mounted tools."""

from xml.etree.ElementTree import fromstring

import mujoco as mj
import numpy as np
import pytest

from center.design.analysis import solve
from center.design.effector import PRESETS, drive_force, evaluate, fingers, motors, tcp
from center.design.engine import compile_design, simulate
from center.design.search import architectures, layouts, population
from center.design.spec import public, resolve, validate
from center.design.urdf import robot


def arm(family="serial", axes=5, kind="parallel", **edits):
    e = PRESETS[kind]
    # Keep the same rack target when replacing the short Stewart probe.
    shift = tcp(e) - 0.0225 * 0.19 if family == "parallel" else 0
    return {
        "arms": 1,
        "armMotors": axes,
        "base": "fixed",
        "task": "reach",
        "armType": family,
        "effector": e,
        "distance": 0.12 + shift,
        "payload": 0.04,
    } | edits


def test_mount_is_an_editable_copy_and_counts_against_total():
    raw = arm(effector={"kind": "radial", "name": "Chuck"})
    s = resolve(raw)
    raw["effector"]["name"] = "Changed"
    assert s["effector"]["name"] == "Chuck" and s["effector"]["object"] == "cylinder"
    assert resolve(public(s)) == s
    assert s["motors"] == 6 and s["toolMotors"] == 1
    assert resolve(arm(kind="vacuum"))["motors"] == 5
    assert resolve(arm(effector=None))["motors"] == 5
    maximum = resolve(
        arm(
            axes=6,
            arms=2,
            base="walker",
            task="walk",
            linkage="spider",
            legs=8,
            motors=38,
        )
    )
    assert maximum["driveMotors"] == 24 and maximum["toolMotors"] == 2
    with pytest.raises(ValueError, match="opening"):
        validate(arm(effector={"opening": 0.02}))


@pytest.mark.parametrize(
    "edits",
    [
        {"arms": 0},
        {"armMotors": 3},
        {"armType": "scara", "armMotors": 0},
        {"armType": "parallel", "armMotors": 4},
        {"motors": 5},
        {"task": "pick"},
        {"task": "carry", "base": "wheels"},
        {"base": "wheels", "motors": 7},
    ],
)
def test_impossible_mount_does_not_disappear_from_preview_or_search(edits):
    spec = validate(arm(**edits))
    with pytest.raises(ValueError):
        resolve(spec)
    with pytest.raises(ValueError):
        architectures(spec, "both")


@pytest.mark.parametrize("kind", PRESETS)
def test_search_keeps_tool_and_exact_motor_ranges(kind):
    spec = validate(arm("auto", 0, kind, ranges={"motors": [4, 7], "arms": [0, 1]}))
    extra = motors(spec["effector"])
    totals = {x["armType"]: x["motors"] for x in layouts(spec, "both")}
    assert totals == {
        "serial": [4 + extra, 5 + extra, 6 + extra],
        "parallel": [6 + extra],
    }
    pop, _ = population(
        {
            "spec": spec,
            "state": {},
            "seed": 42,
            "generation": 0,
            "history": [],
            "tested": 0,
            "discovery": "both",
            "learning": False,
            "workers": 1,
        }
    )
    for p in pop:
        s = resolve(p["spec"])
        assert s["effector"] == spec["effector"]
        assert s["arms"] == 1 and s["motors"] == s["armMotors"] + extra


@pytest.mark.parametrize(
    "family,axes", [("serial", 4), ("serial", 5), ("serial", 6), ("parallel", 6)]
)
@pytest.mark.parametrize("kind", PRESETS)
def test_forward_inverse_kinematics_and_trial_use_real_contact_center(
    family, axes, kind
):
    s, _, m = compile_design(arm(family, axes, kind))
    count = fingers(s["effector"])
    adapter = m.geom("arm0_wrist_adapter")
    assert adapter.size[0] * 2 == pytest.approx(s["effector"]["flange"])
    assert m.nu == axes + int(bool(count))
    q = (
        np.linspace(-0.14, 0.10, axes)
        if family == "serial"
        else np.linspace(-0.002, 0.002, 6)
    )
    pose, d = solve(s, m, inputs=q)
    assert len(pose["controls"]) == axes
    assert any(row["title"] == "End effector" for row in pose["equations"])
    assert any(("open" if count else "Vacuum") in note for note in pose["notes"])
    if count:
        center = np.mean(
            [d.geom(f"arm0_tool_pad{i}").xpos for i in range(count)], axis=0
        )
    else:
        lip = d.geom("arm0_tool_lip")
        center = (
            lip.xpos + lip.xmat.reshape(3, 3)[:, 2] * m.geom("arm0_tool_lip").size[1]
        )
    np.testing.assert_allclose(d.site("arm0_tool").xpos, center, atol=1e-9)
    np.testing.assert_allclose(d.geom("arm0_payload").xpos, center, atol=1e-9)
    target = (np.asarray(pose["point"]) + [0.001, -0.002, 0.001]).tolist()
    at, _ = solve(s, m, inputs=q, target=target)
    assert at["reached"]
    np.testing.assert_allclose(at["point"], target, atol=1e-7)
    log = {"commands": []}
    out = simulate(s, m, commands=log)
    assert out["success"] and out["error"] < 0.002 and out["penetration"] < 1e-4
    assert not out["report"]["violations"]
    if count:
        assert all(c[-1] == 0 for c, _ in log["commands"])
        for i in range(count):
            slide = m.joint(f"arm0_tool_slide{i}").id
            assert abs(log["final"][m.jnt_qposadr[slide]]) < 1e-5


@pytest.mark.parametrize(
    "family,kind",
    [("serial", "radial"), ("parallel", "parallel"), ("serial", "vacuum")],
)
def test_paired_arm_controls_bom_mass_and_export(family, kind):
    s, xml, m = compile_design(
        arm(
            family,
            6,
            kind,
            arms=2,
            length=0.23,
            width=0.155,
            height=0.06,
            maxLength=0.5,
        )
    )
    e = s["effector"]
    expected = evaluate(e)
    log = {"commands": []}
    replay = simulate(s, m, record=True, commands=log)
    assert replay["result"]["success"] and len(replay["frames"]) > 2
    report = replay["report"]
    assert report["motors"] == m.nu == 12 + 2 * motors(e)
    assert sum(p["kg"] for p in report["bom"]) == pytest.approx(report["mass"])
    assert report["mass"] + s["payload"] == pytest.approx(m.body("base").subtreemass[0])
    tool = [p for p in report["bom"] if p["assembly"] == "End effector"]
    assert sum(p["kg"] for p in tool) == pytest.approx(2 * expected["kg"])
    assert sum(p["cost"] for p in tool) == pytest.approx(2 * expected["cost"])
    assert {p["name"]: p["qty"] for p in tool} == {
        p["name"]: 2 * p["qty"] for p in expected["bom"]
    }
    urdf, sidecar = robot(s, m, xml)
    imported = mj.MjModel.from_xml_string(urdf.decode())
    assert imported.njnt == m.njnt and len(sidecar["actuator"]) == m.nu
    if motors(e):
        assert all(c[-2:] == [0, 0] for c, _ in log["commands"])
        for i in range(2):
            assert m.actuator(12 + i).name == f"arm{i}_tool_drive"
            limit = fromstring(urdf).find(f"joint[@name='arm{i}_tool_slide0']/limit")
            assert float(limit.get("effort")) == pytest.approx(drive_force(e))


def test_mobile_controls_disjoint_from_idle_tool_motor():
    s, _, m = compile_design(arm(base="wheels", motors=8, task="travel", payload=0))
    log = {"commands": []}
    simulate(s, m, commands=log)
    controls = np.array([c for c, _ in log["commands"]])
    assert np.any(controls[:, :2]) and np.any(controls[:, 2:7])
    assert not np.any(controls[:, 7])


@pytest.mark.parametrize("family", ["serial", "parallel"])
def test_finger_projection_changes_tool_center_and_jacobian(family):
    q = (
        np.linspace(-0.14, 0.10, 6)
        if family == "serial"
        else np.linspace(-0.002, 0.002, 6)
    )
    spec = arm(family, 6)
    s, _, m = compile_design(spec)
    original = solve(s, m, inputs=q)[0]
    spec["effector"] = spec["effector"] | {"finger": 0.067}
    s, _, m = compile_design(spec)
    pose, _ = solve(s, m, inputs=q)
    shift = np.asarray(pose["point"]) - original["point"]
    assert np.linalg.norm(shift) == pytest.approx(0.027)

    def point(v):
        return np.asarray(solve(s, m, inputs=v)[0]["point"])

    h = 1e-7
    finite = np.column_stack(
        [(point(q + d) - point(q - d)) / (2 * h) for d in np.eye(6) * h]
    )
    np.testing.assert_allclose(finite, pose["jacobian"], atol=1e-6)
