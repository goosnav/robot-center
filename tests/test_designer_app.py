"""Standalone launcher, editor presets and timing shared with MuJoCo."""

from argparse import Namespace

import pytest
from fastapi.testclient import TestClient

from center.__main__ import show
from center.api import create_app
from center.design.spec import resolve


def test_standalone_launch_ignores_robot(capsys):
    for robot in (None, "hm", "fb"):
        show(8765, Namespace(design=True, robot=robot, no_browser=True))
        assert (
            capsys.readouterr().out.strip()
            == "Robot Designer · http://127.0.0.1:8765/designer"
        )


@pytest.mark.parametrize(
    "motors,family", [(2, "parallel"), (8, "fivebar"), (12, "rrr")]
)
def test_budget_preview(motors, family):
    s = resolve({"legs": 4, "motors": motors, "task": "walk"})
    assert s["linkage"] == family
    assert s["driveMotors"] == motors


@pytest.mark.parametrize("family,channels", [("rrr", 3), ("fivebar", 2)])
def test_replay_support_and_phases(tmp_path, family, channels):
    with TestClient(create_app(tmp_path)) as client:
        lib = client.get("/api/designs").json()
        spec = {
            **lib["defaults"],
            **lib["starts"][family]["run"]["4"],
            "linkage": family,
            "legs": 4,
            "motors": 0,
            "task": "run",
        }
        view = client.post("/api/designs/preview", json=spec).json()
        assert view["phases"] == [0, 0.5, 0.5, 0]
        assert view["report"]["motors"] == 4 * channels
        assert view["spec"]["units"] == "in"
        replay = client.post("/api/designs/simulate", json=spec).json()
        assert replay["phases"] == view["phases"]
        data = replay["result"]["footfalls"]
        assert len(replay["frames"]) == len(data["masks"]) + 1 == 401
        assert replay["result"]["flightLandings"] >= 2
        for a, b in data["flights"]:
            assert b - a >= 2
            assert all(mask == 0 for mask in data["masks"][a:b])
            for j in range(a, b):
                f = replay["frames"][j + 1]
                assert f["time"] == pytest.approx((j + 1) * data["dt"])
        spec["gait"] = "bound"
        assert client.post("/api/designs/preview", json=spec).json()["phases"] == [
            0,
            0,
            0.5,
            0.5,
        ]
