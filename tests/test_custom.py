"""The public controller can operate a platform without any biped assets."""

import math

import pytest

from brain.controller import Controller, ControllerError
from examples.custom.loopback import Session, serve
from examples.custom.rover import Rover


def test_rover_physics():
    rover = Rover()
    rover.advance(1, 1, 0)
    assert rover.x == pytest.approx(0.35)
    assert rover.y == rover.yaw == 0
    rover.advance(math.pi * rover.track / (4 * rover.max_rate * rover.radius), 0, 1)
    assert rover.yaw == pytest.approx(math.pi / 2)
    rover.advance(1, 1, 0)
    assert rover.x == pytest.approx(0.35)
    assert rover.y == pytest.approx(0.35)
    assert rover.rates(1, 1) == (0, 10)


def test_heartbeat_expiry_clips_distance():
    now = 0.0
    session = Session(Rover(), lambda: now)
    session.update({"action": "arm"})
    session.update({"action": "drive", "command": {"forward": 1, "turn": 0}})
    now = 5.0
    state = session.telemetry()
    assert not state["armed"]
    assert state["pose"]["x"] == pytest.approx(0.35 * 0.35)
    assert state["rates"] == (0, 0)


def test_portable_controller_integration():
    with serve(Rover()) as (url, code):
        with Controller(url, robot="rover", revision="rover-v1") as board:
            with pytest.raises(ControllerError):
                board.pair("bad")
            board.pair(code)
            with pytest.raises(ControllerError):
                board.pair(code)
            assert len(board.setup()["drives"]) == 2
            board.arm()
            board.hold(0.12, forward=0.5)
            assert board.telemetry()["pose"]["x"] > 0
            board.hold(0.12, turn=-0.25)
            assert board.telemetry()["pose"]["yaw"] < 0
        state = board.telemetry()
        assert not state["armed"] and state["rates"] == [0, 0]
