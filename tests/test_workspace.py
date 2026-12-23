"""Every displayed sample carries a configuration the pose solver can reproduce."""

import numpy as np
import pytest
from fastapi.testclient import TestClient

from center.api import create_app
from center.design.analysis import solve
from center.design.effector import PRESETS
from center.design.engine import compile_design
from center.design.morph_arm import generate
from center.design.workspace import WorkspaceRequest, workspace


def arm(kind, motors):
    return {
        "base": "fixed",
        "task": "reach",
        "armType": kind,
        "arms": 1,
        "armMotors": motors,
        "distance": 0.12,
        "payload": 0.04,
    }


@pytest.mark.parametrize(
    "kind,drives,mode",
    [
        ("serial", 3, "plane"),
        ("parallel", 3, "plane"),
        ("scara", 3, "plane"),
        ("serial", 5, "spatial"),
        ("serial", 6, "spatial"),
        ("parallel", 6, "level"),
        ("morph", 3, "spatial"),
        ("morph", 5, "spatial"),
        ("morph", 6, "spatial"),
    ],
)
def test_workspace_witnesses_and_limits(kind, drives, mode):
    spec = arm(kind, drives)
    if kind == "morph" and drives == 5:
        # A rack and a passive joint coupled to the first hinge.
        spec["armGenome"] = generate(np.random.default_rng(1), drives)
    if drives > 3:
        spec["effector"] = PRESETS["parallel"]
    s, _, m = compile_design(spec)
    data = workspace(WorkspaceRequest(spec=spec))
    assert data["mode"] == mode
    samples = np.array(data["samples"])
    assert 1000 <= len(samples) <= 2048 and np.isfinite(samples).all()
    if mode == "plane":
        assert data["outline"][0] == data["outline"][-1]
        assert np.ptp(samples[:, 0]) == 0
    else:
        assert len(data["limits"]) == (6 if mode == "level" else 1)
        for ball in data["limits"]:
            assert (
                np.max(np.linalg.norm(samples[:, :3] - ball[:3], axis=1))
                <= ball[3] + 1e-8
            )
    for row in data["samples"][::321]:
        pose, _ = solve(s, m, key="arm1", inputs=row[3:])
        assert pose["point"] == pytest.approx(row[:3], abs=1e-7)
        # Level-platform selections restart at the neutral orientation.
        hint = [0.0] * 6 if mode == "level" else row[3:]
        target, _ = solve(s, m, key="arm1", inputs=hint, target=row[:3])
        assert target["reached"]


def test_route_handles_moving_base_and_invalid_parts(tmp_path):
    body = {"spec": {"arms": 2, "task": "carry", "base": "wheels", "armType": "serial"}}
    route = "/api/designs/workspace"
    with TestClient(create_app(tmp_path)) as client:

        def request(part):
            return client.post(route, json={**body, "part": part})

        left = request("arm1").json()
        right = request("arm2").json()
        l, r = np.array(left["samples"]), np.array(right["samples"])
        assert np.max(l[:, 0]) < 0 < np.min(r[:, 0])
        assert np.array_equal(l[:, 1:], r[:, 1:])
        assert request("leg1").status_code == 422
        body["spec"] = arm("serial", 3)
        assert request("arm2").status_code == 422
        assert client.get("/api/designs").json()["designs"] == []
