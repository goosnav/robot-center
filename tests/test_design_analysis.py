"""Designer analysis through the public HTTP contract and portable package."""

from math import pi

import pytest
from fastapi.testclient import TestClient

from center.api import create_app
from center.design.analysis import reference
from center.design.engine import compile_design


@pytest.fixture
def client(tmp_path):
    with TestClient(create_app(tmp_path)) as session:
        yield session


def analyze(client, spec, **params):
    result = client.post("/api/designs/analysis", json={"spec": spec, **params})
    assert result.status_code == 200, result.text
    return result.json()


def test_walking_manipulator_does_not_change_draft(client):
    spec = {
        "legs": 6,
        "arms": 2,
        "motors": 8,
        "task": "carry",
        "armType": "scara",
        "linkage": "novel",
    }
    before = client.post("/api/designs/preview", json=spec).json()
    arm = analyze(client, spec, part="arm2", inputs=[-0.2, 0.01])
    assert arm["part"] == "arm2" and len(arm["parts"]) == 8
    assert "Chassis to world" in arm["worksheet"] and "SCARA" in arm["worksheet"]
    target = arm["point"].copy()
    target[0] += 0.001
    missed = analyze(client, spec, part="arm2", target=target)
    assert not missed["reached"] and missed["distance"] == pytest.approx(0.001)
    assert missed["error"] == pytest.approx([-0.001, 0, 0])
    assert "Target" in missed["worksheet"] and "Error" in missed["worksheet"]
    leg = analyze(client, spec, part="leg6", time=0.25)
    assert leg["time"] == 0.25 and "Loop 2" in leg["worksheet"]
    assert "P₂ = " in leg["worksheet"] and "Synchronized drive" in leg["worksheet"]
    frame = leg["frame"]
    assert len(frame["poses"]) == len(before["geoms"])
    for j in [2, 4, 6]:
        i = next(
            i
            for i, joint in enumerate(before["joints"])
            if joint["name"] == f"leg{j}_hip"
        )
        assert frame["angles"][i] == pytest.approx(leg["controls"][0]["value"])
    assert client.post("/api/designs/preview", json=spec).json() == before
    assert client.get("/api/designs").json()["designs"] == []


def test_display_round_trip_and_limit(client):
    first = analyze(client, {}, inputs=[pi / 3])
    assert first["part"] == "leg1"
    other = analyze(client, {"units": "mm"}, target=first["point"])
    assert other["point"] == pytest.approx(first["point"])
    assert (
        other["reached"] and " mm" in other["worksheet"] and " in" in first["worksheet"]
    )
    drive = analyze(client, {"base": "tracks"}, target=[10, 1, 0])
    assert "distance" not in drive and not drive["reached"]
    assert "Speed limit" in drive["worksheet"]
    assert drive["point"][0] == pytest.approx(10 * drive["point"][1])


def test_failed_requests_are_validation_errors(client):
    for body in [
        {},
        {"spec": {}, "part": "leg3"},
        {"spec": {}, "part": "arm1"},
        {"spec": {}, "inputs": [0, 1]},
        {"spec": {}, "inputs": [True]},
        {"spec": {}, "inputs": []},
        {"spec": {}, "time": 31},
        {"spec": {}, "target": [1, 2]},
        {"spec": {}, "target": [1, 2, 3], "time": 0},
        {"spec": {"base": "wheels"}, "target": [0, 0, 1]},
        {"spec": {"base": "wheels"}, "time": 0},
        {"spec": {}, "ssh": "any"},
    ]:
        assert client.post("/api/designs/analysis", json=body).status_code == 422


def test_package_reference_has_every_mechanism():
    s, _, m = compile_design(
        {"base": "tracks", "arms": 2, "motors": 8, "armType": "parallel"}
    )
    sheet = reference(s, m)
    for label in [
        "Arm 1",
        "Arm 2",
        "Four-bar closure",
        "Differential drive",
        "Velocity Jacobian",
    ]:
        assert label in sheet
