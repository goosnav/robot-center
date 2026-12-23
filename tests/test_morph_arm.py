"""Exercise the generated joint graph through kinematics and actual MuJoCo trials."""

import json
from copy import deepcopy
from xml.etree.ElementTree import fromstring

import mujoco as mj
import numpy as np
import pytest

from center.design.analysis import solve
from center.design.effector import PRESETS, motors
from center.design.engine import compile_design, simulate
from center.design.morph_arm import Chain, describe, generate, outboard, validate
from center.design.spec import public, resolve
from center.design.urdf import robot


def arm(n, **edits):
    return {
        "base": "fixed",
        "armType": "morph",
        "arms": 1,
        "armMotors": n,
        "task": "reach",
        "payload": 0.04,
        **edits,
    }


@pytest.mark.parametrize("n", [3, 4, 5, 6])
def test_evolution_preserves_actuator_count_and_changes_topology(n):
    rng = np.random.default_rng(61)
    genome = generate(rng, n)
    seen = set()
    for _ in range(100):
        original = deepcopy(genome)
        child = generate(rng, n, genome)
        assert genome == original
        genome = validate(child, n)
        assert sum(g["source"] < 0 for g in genome) == n
        seen.add(tuple((g["axis"], g["source"]) for g in genome))
    assert len(seen) > 10
    assert {len(shape) for shape in seen} == {n, n + 1, n + 2}
    assert validate(json.loads(json.dumps(genome)), None) == genome


def test_reject_dangling_or_inconsistent_joint_data():
    genes = validate([], 3)
    for invalid in (
        {"source": 1},
        {"weight": float("nan")},
        {"spring": -1},
        {"axis": "unknown"},
        {"remote": "no"},
    ):
        with pytest.raises(ValueError):
            resolve(arm(3, armGenome=[genes[0] | invalid, *genes[1:]]))
    with pytest.raises(ValueError, match="motor count"):
        resolve(arm(4, armGenome=genes))


@pytest.mark.parametrize("n", [3, 4, 5, 6])
def test_model_matches_joint_math_and_export(n):
    s, xml, m = compile_design(arm(n))
    graph = Chain(s, 0)
    assert resolve(public(s))["armGenome"] == s["armGenome"]
    assert len(describe(s)) == m.njnt > m.nu == n
    assert sum(m.geom(i).name.endswith("_motor") for i in range(m.ngeom)) == outboard(s)
    assert sum(graph.lengths) == pytest.approx(s["reach"])
    q = np.linspace(-0.12, 0.14, n) * graph.stops[:, 1]
    pose, d = solve(s, m, inputs=q)
    np.testing.assert_allclose(d.qpos, graph.expand(q))
    np.testing.assert_allclose(
        pose["point"], d.site("arm0_tool").xpos - d.body("base").xpos, atol=1e-8
    )
    # Compare against MuJoCo's site Jacobian, including follower reactions.
    jac = np.empty((3, m.nv))
    mj.mj_jacSite(m, d, jac, None, m.site("arm0_tool").id)
    np.testing.assert_allclose(pose["jacobian"], jac @ graph.matrix, atol=1e-8)
    solved, _ = solve(s, m, target=graph.goal.tolist())
    assert solved["reached"] and not solved["singular"]
    assert "Joint coupling" in json.dumps(solved, allow_nan=False)
    miss, _ = solve(s, m, target=[1.0, 1.0, 1.0])
    assert not miss["reached"] and miss["distance"] > 1
    urdf, sidecar = robot(s, m, xml)
    assert len(fromstring(urdf).findall("joint/mimic")) == m.njnt - n
    assert len(sidecar["springs"]) == np.count_nonzero(m.jnt_stiffness) > 0
    imported = mj.MjModel.from_xml_string(urdf.decode())
    np.testing.assert_allclose(imported.jnt_range, m.jnt_range)
    run = simulate(s, m)
    assert run["success"] and run["error"] < 0.001
    assert not run["report"]["violations"]


@pytest.mark.parametrize("kind", PRESETS)
def test_mirrored_three_axis_arms_reach_with_mounted_tools(kind):
    s, _, m = compile_design(
        arm(3, arms=2, effector=PRESETS[kind], targetSpread=0.016), seed=1
    )
    assert m.nu == 2 * (3 + motors(s["effector"]))
    for i in range(2):
        graph = Chain(s, i)
        pose, _ = solve(s, m, key=f"arm{i + 1}", target=graph.goal.tolist())
        assert pose["reached"] and len(pose["controls"]) == 3
        assert "End effector" in {r["title"] for r in pose["equations"]}
    run = simulate(s, m)
    assert run["success"] and not run["report"]["violations"]


def test_mixed_walker_does_not_address_the_wrong_chain():
    s, _, m = compile_design(
        arm(3, base="walker", legs=2, linkage="morph", motors=7, task="walk")
    )
    leg, _ = solve(s, m, key="leg1")
    wrist, _ = solve(s, m, key="arm1")
    assert m.nu == 7 and len(leg["controls"]) == 2 and len(wrist["controls"]) == 3
    assert "Generated" in leg["parts"]["leg1"] and "Generated" in wrist["parts"]["arm1"]
