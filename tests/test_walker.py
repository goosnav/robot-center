"""Mechanism synthesis, torque-limited actuation and free-body task checks."""

import mujoco as mj
import numpy as np
import pytest

from center.design.engine import compile_design, trial
from center.design.graph import equivalent, graph, original
from center.design.linkage import synthesize
from center.design.spec import DEFAULTS
from center.design.walker import drive


@pytest.mark.parametrize("legs", [2, 4, 6, 8])
def test_two_motors_walk_without_external_support(legs):
    s = {"legs": legs, "linkage": "parallel", "motors": 2}
    _, _, m = compile_design(s)
    assert m.nu == 2
    assert m.joint("root").type[0] == mj.mjtJoint.mjJNT_FREE
    assert np.sum(m.eq_type == mj.mjtEq.mjEQ_CONNECT) == legs
    outcome = trial(s, 42)
    assert outcome["success"] and outcome["distance"] > 0.22
    assert outcome["closure"] < 0.02 and abs(outcome["heading"]) < 0.1


@pytest.mark.parametrize(
    ("linkage", "motors"),
    [
        ("serial", 2),
        ("serial", 4),
        ("crank", 1),
        ("fourbar", 2),
        ("klann", 2),
        ("jansen", 2),
        ("novel", 2),
    ],
)
def test_actuator_count_and_limits(linkage, motors):
    s = {"linkage": linkage, "motors": motors, "maxWidth": 0.46}
    cfg, _, m = compile_design(s)
    assert m.nu == motors
    assert m.actuator_forcelimited.all()
    assert np.abs(m.actuator_forcerange).max() <= cfg["torque"] + 1e-9
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    q = d.qpos.copy()
    drive(cfg, m, d, 1, 0.75)
    assert not d.xfrc_applied.any() and not d.qfrc_applied.any()
    np.testing.assert_array_equal(q, d.qpos)
    assert np.abs(d.ctrl).max() <= cfg["rpm"] * np.pi / 30 + 1e-9
    outcome = trial(s)
    assert outcome["success"] and not outcome["report"]["violations"]


def test_commanded_turn_and_unsupported_flight():
    turn = trial({"legs": 6, "task": "turn"})
    assert turn["success"] and turn["heading"] > 0.25
    jump = trial(
        {
            "motor": "25d",
            "power": "3s",
            "ratio": 0.6,
            "amplitude": 1,
            "task": "jump",
            "distance": 0.03,
            "duration": 1.5,
        }
    )
    assert jump["success"] and jump["airborne"] > 0.03 and jump["jump"] > 0.03
    assert not jump["report"]["violations"]


def test_reattaching_a_pivot_changes_topology_and_motion():
    # The frame-attached version duplicates a known topology even though
    # its dimensions and motion differ. Move the pivot to the prior rocker.
    frame = [0, 1, 2, 3, 4, 5, 6, 7]
    moving = [0, 1, 4, 3, 4, 5, 6, 7]
    assert not original(tuple(frame))
    assert original(tuple(moving))
    graphs = []
    motion = []
    for genes in [frame, moving]:
        spec = DEFAULTS | {"linkage": "novel", "genes": genes}
        graphs.append(graph(compile_design(spec)[2]))
        links, output = synthesize(spec, 0.0)
        motion.append(output)
        for rod in links:
            lengths = np.linalg.norm(rod.start - rod.end, axis=1)
            assert np.ptp(lengths) < 1e-10
        assert trial(spec, 93)["success"]
    assert len(graphs[0]) == len(graphs[1]) and not equivalent(*graphs)
    assert not np.allclose(*motion)


def test_singular_linkage_rejected():
    with pytest.raises(ValueError, match="pivots"):
        compile_design({"linkage": "fourbar", "crank": 0.04, "upper": 0.04})
