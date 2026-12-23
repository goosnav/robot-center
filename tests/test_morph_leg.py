"""Generated limb structure, actuator accounting and motor-space motion."""

import io
import json
import subprocess
import sys
import zipfile
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
import pytest

from center.design import morph_leg
from center.design.analysis import solve
from center.design.bom import deck_motors
from center.design.engine import compile_design, trial
from center.design.spec import component
from center.design.starts import STARTS

WALK = STARTS["rrr"]["walk"]["4"] | {
    "base": "walker",
    "task": "walk",
    "linkage": "morph",
    "distance": 0.12,
    "legs": 4,
    "motors": 12,
}


def test_reproducible_native_genes_and_recombinable_modules():
    a, b = np.random.default_rng(321), np.random.default_rng(321)
    shapes = set()
    for n in [1, 2, 3]:
        for _ in range(10):
            g = morph_leg.generate(a, n)
            assert g == morph_leg.generate(b, n)
            parent = json.loads(json.dumps(g, allow_nan=False))
            offspring = morph_leg.generate(a, n, g)
            assert morph_leg.generate(b, n, g) == offspring
            assert g == parent
            assert any(g[k] != offspring[k] for k in morph_leg.OPTIONS)
            s, _, m = compile_design(WALK | {"motors": 4 * n, "legGenome": offspring})
            assert m.nu == 4 * n
            shapes.add((m.njnt, m.ntendon))
            rows = morph_leg.describe(s)
            assert (
                sum(r["passive"] for r in rows) == sum(m.jnt_stiffness > 0) // s["legs"]
            )
    assert len(shapes) >= 6


@pytest.mark.parametrize(
    "invalid",
    [
        {"upperSplit": float("nan")},
        {"upperJoint": "free"},
        {"route": False},
        {"coupling": 3},
        {"link": {"name": "retry"}},
        {"slide": -2},
    ],
)
def test_reject_nonphysical_or_unknown_genes(invalid):
    with pytest.raises(ValueError):
        compile_design(WALK | {"legGenome": invalid})


@pytest.mark.parametrize(
    "motors,legs", [(2, 4), (2, 6), (2, 8), (4, 4), (8, 4), (12, 4), (6, 2)]
)
def test_motor_mass_moves_without_duplication_or_actuation_of_passive_joints(
    motors, legs
):
    g = {
        "upperJoint": "hinge",
        "lowerJoint": "slide",
        "foot": "fork",
        "route": "differential",
    }
    s, xml, m = compile_design(
        WALK | {"legs": legs, "motors": motors, "legGenome": g}, seed=311
    )
    assert m.nu == motors == morph_leg.outboard(s)
    assert deck_motors(s) == 0
    assert m.joint("root").type[0] == mj.mjtJoint.mjJNT_FREE
    assert m.neq == (legs - 2 if motors < legs else 0)
    assert m.ntendon == legs
    assert m.joint("leg1_lower_flex").type[0] == mj.mjtJoint.mjJNT_SLIDE
    for end in ("toe", "heel"):
        hinge = m.joint(f"leg1_{end}_rocker").id
        assert m.jnt_stiffness[hinge] > 0
        assert hinge not in m.actuator_trnid[:, 0]
        assert m.geom(f"leg1_{end}").contype[0]
    elems = ET.fromstring(xml).findall(".//geom")
    motors_kg = sum(
        float(geom.get("mass", "0"))
        for geom in elems
        if geom.get("name", "").endswith(("_motor", "_drum_hub"))
    )
    expected = component(s, "motor")["kg"] * motors * s["conditions"]["massScale"]
    assert motors_kg == pytest.approx(expected)
    chassis = next(geom for geom in elems if geom.get("name") == "chassis")
    packed = sum(
        box["kg"] * s["conditions"]["massScale"] for box in s["layout"]["boxes"]
    )
    assert float(chassis.get("mass")) + packed + motors_kg == pytest.approx(s["mass"])


def test_elastic_tendon_exchanges_force_with_real_rotor_and_lightens_limb():
    s, _, m = compile_design(
        WALK | {"legGenome": {"route": "differential", "drumRatio": 1.2}}
    )
    _, _, direct = compile_design(WALK | {"legGenome": {"route": "direct"}})
    assert direct.ntendon == 0 and direct.nu == m.nu
    assert np.sum(m.body_mass) == pytest.approx(np.sum(direct.body_mass))
    lost = direct.body("leg1_hip_link").mass[0] - m.body("leg1_hip_link").mass[0]
    assert lost == pytest.approx(component(s, "motor")["kg"])
    d = mj.MjData(m)
    d.joint("leg1_knee_drum").qpos[0] = 0.025
    mj.mj_forward(m, d)
    knee = m.joint("leg1_knee").dofadr[0]
    drum = m.joint("leg1_knee_drum").dofadr[0]
    hip = m.joint("leg1_hip").dofadr[0]
    assert d.qfrc_passive[knee] == pytest.approx(
        0.025 * 1.2 * s["legGenome"]["cableStiffness"]
    )
    assert d.qfrc_passive[drum] == pytest.approx(-1.2 * d.qfrc_passive[knee])
    assert d.qfrc_passive[hip] != 0
    q = d.qpos.copy()
    morph_leg.drive(s, m, d, 1.0, 0.5)
    np.testing.assert_array_equal(q, d.qpos)
    assert not d.qfrc_applied.any() and not d.xfrc_applied.any()


@pytest.mark.parametrize(
    "motors,key,route,angles",
    [
        (2, "leg3", "cable", [0.2]),
        (4, "leg1", "direct", [-0.2]),
        (8, "leg1", "differential", [0.1, 0.26]),
        (12, "leg4", "cable", [-0.15, 0.1, -0.5]),
        (12, "leg1", "direct", [0.25, 0.2, 0.15]),
    ],
)
def test_inverse_and_jacobian_use_motor_coordinates(motors, key, route, angles):
    g = {
        "route": route,
        "hipAxis": "roll",
        "upperJoint": "hinge",
        "foot": "fork",
        "drumRatio": 0.88,
    }
    s, _, m = compile_design(WALK | {"motors": motors, "legGenome": g})
    pose, d = solve(s, m, key, angles)
    json.dumps(pose, allow_nan=False)
    assert not pose["singular"]
    if motors == 2:
        assert d.joint("leg1_hip").qpos[0] == pytest.approx(0.2)
        assert d.joint("leg3_hip").qpos[0] == pytest.approx(-0.2)
    restored, _ = solve(s, m, key, target=pose["point"])
    assert restored["reached"]
    assert len(pose["controls"]) == len(angles)

    def measured(inputs):
        _, data = solve(s, m, key, inputs)
        return data.geom(key + "_sole").xpos - data.body("base").xpos

    steps = np.eye(len(angles)) * 1e-6
    fd = [(measured(angles + du) - measured(angles - du)) / 2e-6 for du in steps]
    np.testing.assert_allclose(pose["jacobian"], np.array(fd).T, atol=1e-8)
    outside, _ = solve(s, m, key, target=[1, 1, 1])
    assert not outside["reached"]
    reference, _ = solve(s, m, key, time=0.62)
    assert len(reference["trace"]) == 97
    np.testing.assert_allclose(reference["trace"][0], reference["trace"][-1], atol=1e-9)


@pytest.mark.parametrize("task", ["walk", "turn", "run", "jump"])
def test_same_generated_hardware_passes_four_distinct_physics_checks(task):
    spec = WALK | {"task": task}
    if task == "jump":
        spec.update(distance=0.006)
    elif task == "run":
        spec.update(frequency=4.36, duty=0.46, stride=0.034, lift=0.010)
    result = trial(spec)
    assert result["success"], result["reason"]
    assert not result["report"]["violations"]
    if task in ("walk", "run"):
        assert min(result["stepsByLeg"]) >= 2
    if task == "run":
        assert result["flightLandings"] >= 2
    elif task == "turn":
        assert result["heading"] > 0.2
    elif task == "jump":
        assert result["jump"] >= spec["distance"]


def test_stiff_differential_cable_and_flexures_do_not_reset_physics():
    g = {
        "route": "differential",
        "drumRatio": 1.4,
        "coupling": 1.4,
        "cableStiffness": 40,
        "lowerJoint": "slide",
        "slide": 5400,
        "upperJoint": "roll",
        "flex": 30,
        "foot": "fork",
    }
    s, _, m = compile_design(WALK | {"ratio": 0.25, "legGenome": g, "task": "run"})
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    for _ in range(100):
        morph_leg.drive(s, m, d, 1.0, 0.4)
        mj.mj_step(m, d, nstep=round(0.01 / m.opt.timestep))
    assert d.time == pytest.approx(1.0)
    assert not d.warning.number.any()
    assert np.isfinite(d.qacc).all() and max(abs(d.qacc)) < 1e6


def test_portable_tendon_simulation_replays_at_original_command_rate(tmp_path):
    from center.design.export import bundle

    with zipfile.ZipFile(io.BytesIO(bundle(WALK))) as archive:
        archive.extractall(tmp_path)
        controller = json.loads(archive.read("controller.json"))
        assert controller["timestep"] * controller["substeps"] == pytest.approx(0.010)
        constraints = json.loads(archive.read("constraints.json"))
        assert len(constraints["tendons"]) == 4
        assert len(constraints["springs"]) >= 4
        assert "Paired lines" in archive.read("kinematics.txt").decode("utf8")
    subprocess.run([sys.executable, "replay.py", "--check"], cwd=tmp_path, check=True)
