"""Measured contacts distinguish stepping and running from other locomotion."""

import json
from types import SimpleNamespace

import numpy as np
import pytest

from center.design.engine import compile_design, trial
from center.design.footfalls import Footfalls, measure


def sequence(masks):
    masks = np.array(masks, dtype=np.uint16)
    feet = np.zeros((len(masks), 2, 3))
    for i in range(2):
        swing = (masks & (1 << i)) == 0
        feet[:, i, 0] = np.cumsum(swing) * 0.001
        feet[:, i, 2] = swing * 0.005
    return masks, np.zeros(len(masks), dtype=bool), feet, np.arange(len(masks)) * 0.0002


RUN = ([1] * 5 + [0] * 2 + [2] * 5 + [0] * 2) * 3 + [1] * 5
WALK = ([1] * 5 + [2] * 5) * 3 + [1] * 5


def test_measured_footfall_events_with_no_double_support():
    r = measure("run", *sequence(RUN), record=True)
    assert r["gaitPass"] and r["stepsByLeg"] == [3, 2]
    assert r["flights"] == 6 and r["flightLandings"] == 5
    assert r["dutyByLeg"] == pytest.approx([20 / 47, 15 / 47])
    assert r["airborne"] == 0.02
    raster = r["footfalls"]
    assert raster["masks"] == RUN and raster["dt"] == 0.01
    assert raster["landings"] == [[14, 28, 42], [21, 35]]
    assert raster["flights"][0] == [5, 7]
    assert json.loads(json.dumps(r)) == r
    assert measure("walk", *sequence(WALK))["gaitPass"]
    assert not measure("run", *sequence(WALK))["gaitPass"]


def test_contact_chatter_partial_steps_and_unrecovered_flight_do_not_count():
    masks = [0] * 4 + [1, 1, 0, 1, 1] + [0] * 3 + [2] + [0] * 4
    r = measure("walk", *sequence(masks))
    assert not r["gaitPass"] and r["steps"] == r["flights"] == 0
    # Ordinary walking plus a burst of short impact dropouts does not run.
    r = measure("run", *sequence(WALK + ([3] * 4 + [0] * 2) * 3 + [3] * 4))
    assert r["steps"] >= 4 and r["flights"] == 3
    assert r["flightLandings"] == 0 and not r["gaitPass"]


@pytest.mark.parametrize(
    "defect", ["slide", "tap", "bounce", "drag", "pogo", "backward"]
)
def test_no_false_steps(defect):
    masks, blocked, feet, x = sequence(RUN)
    if defect == "slide":
        feet[:, :, 2] = 0
    elif defect == "tap":
        feet[:, :, 0] = 0
    elif defect == "bounce":
        feet[:, :, 0] = x[:, None]
    elif defect == "drag":
        blocked[:] = True
    elif defect == "pogo":
        masks, blocked, feet, x = sequence(([3] * 4 + [0] * 4) * 3 + [3] * 4)
    else:
        feet[:, :, 0] *= -1
    assert not measure("walk", masks, blocked, feet, x)["gaitPass"]


def test_contact_direction_load_toe_heel_and_obstacle_classification():
    _, _, m = compile_design({"obstacle": 0.01})
    detector = Footfalls(m, m.body("base").id, 2, 1)
    ids = np.array(
        [
            [m.geom("floor").id, m.geom("leg1_heel").id],
            [m.geom("leg2_toe").id, m.geom("obstacle0").id],
            [m.geom("floor").id, m.geom("leg2_sole").id],
            [m.geom("chassis").id, m.geom("floor").id],
        ]
    )
    contact = SimpleNamespace(
        geom=ids, efc_address=np.array([0, 1, 2, -1]), frame=np.zeros((4, 9))
    )
    contact.frame[:, 2] = [1, -1, 1, -1]
    d = SimpleNamespace(
        contact=contact,
        ncon=4,
        efc_force=[1, 2, 0],
        geom_xpos=np.zeros((m.ngeom, 3)),
        xpos=np.zeros((m.nbody, 3)),
    )
    detector.sample(d)
    assert detector.masks.tolist() == [3] and not detector.blocked[0]
    contact.frame[1, 2] = 0
    detector = Footfalls(m, m.body("base").id, 2, 1)
    detector.sample(d)
    assert detector.masks.tolist() == [1] and detector.blocked[0]


def test_simulation_uses_contacts_not_commanded_gait():
    spec = {"task": "walk", "linkage": "parallel", "legs": 4, "motors": 2}
    raw = trial(spec)
    assert raw["success"] and min(raw["stepsByLeg"]) >= 2
    assert not raw["flights"] and "footfalls" not in raw
    r = trial(spec | {"task": "run"}, record=True)["result"]
    assert not r["success"] and "airborne" in r["reason"]
    assert len(r["footfalls"]["masks"]) == 400
    assert "steps" not in trial({"base": "wheels"})
