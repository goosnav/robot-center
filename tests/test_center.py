"""Mechanical, dynamic, persistence and browser-server contracts on the shipped robots."""

import hashlib
import json
import time
from itertools import product

import mujoco
import numpy as np
import pytest
from fastapi.testclient import TestClient

from brain.motion import validate_gait as board_gait
from center.api import create_app
from center.gait import targets
from center.jobs import Store
from center.learn import evaluate
from center.sim import (
    DEFAULT_WORLD,
    MODEL_KEYS,
    ROBOTS,
    Simulation,
    profile,
    validate_gait,
    validate_world,
)
from center.worker import train


@pytest.mark.parametrize(
    "robot,links,n",
    [("hm", 7, 2), ("fb", 19, 6), ("hm-original", 7, 2), ("fb-original", 19, 6)],
)
def test_mechanism(robot, links, n):
    s = Simulation(robot)
    for filename in ["robot.urdf", "scene.xml"]:
        m = mujoco.MjModel.from_xml_path(str(ROBOTS / robot / filename))
        assert m.nmesh == links and m.nbody == links + 1
        assert m.njnt == links - int(filename == "robot.urdf")
        np.testing.assert_allclose(m.body_mass, s.m.body_mass, atol=1e-7)
        assert np.all(m.body_inertia[1:] > 0)
    assert s.m.neq == n and len(s.drives) == n
    for corner in product(*[(j["min"], j["max"]) for j in s.profile["drives"]]):
        frame = s.inspect(corner)
        assert frame["metrics"]["closure"] < 1e-8
    for g in s.profile["gaits"]:
        s.gait = validate_gait(s.profile, g)
        if robot.endswith("-original"):
            assert g["revision"] == s.profile["revision"]
        elif g["kind"] == "jump":
            with pytest.raises(ValueError):
                board_gait(s.profile, g)
        else:
            assert board_gait(s.profile, g) == s.gait
        for phase in np.linspace(0, 1, 25):
            assert s.inspect(phase=phase)["metrics"]["closure"] < 1e-8
            for f, t in ((0, 0), (1, 0.75), (-1, -1), (0, -1)):
                cmd = {"forward": f, "turn": t}
                q = targets(s.profile, s.gait, phase, cmd)
                assert len(q) == n
                assert all(
                    j["min"] <= v <= j["max"] for j, v in zip(s.profile["drives"], q)
                )
                if f == t == 0:
                    assert not any(q)


@pytest.mark.parametrize("robot", MODEL_KEYS)
def test_physics(robot):
    s = Simulation(robot)
    m = evaluate(s, s.gait, {"forward": 1, "turn": 0}, 4.0)
    assert m["steps"] > 2 and not m["fallen"]
    assert m["peakClosure"] < 0.002 and m["energy"] > 0
    assert m["distance"] > 0
    for obj in ("ramp", "box"):
        obstacle = {
            "kind": obj,
            "x": 0.3,
            "y": 0,
            "w": 0.08,
            "d": 0.26,
            "h": 0.04,
            "yaw": 0.2,
        }
        sim = Simulation(robot, dict(DEFAULT_WORLD, obstacles=[obstacle]))
        assert sim.m.ngeom == s.m.ngeom + 1
        m = evaluate(sim, sim.gait, {"forward": 1, "turn": 0}, 1.0)
        assert np.isfinite(m["distance"])


@pytest.mark.parametrize("method,robot", [("cma", "hm"), ("ppo", "fb")])
def test_reproducible_checkpoint(robot, method):
    g = profile(robot)["gaits"][0]
    run = {
        "robot": robot,
        "initial": g,
        "world": DEFAULT_WORLD,
        "method": method,
        "seed": 100,
        "epoch": 0,
        "epochs": 2,
        "checkpoint": {},
        "best": None,
    }
    a, b = train(run)
    again = next(train({**run, **json.loads(json.dumps(a))}))
    assert b == again
    assert a["checkpoint"] and a["checkpoint"] != b["checkpoint"]


def wait_run(client, id, epoch):
    for _ in range(200):
        current = client.get(f"/api/runs/{id}/export").json()
        if current["status"] in ("complete", "failed"):
            break
        time.sleep(0.05)
    assert current["status"] == "complete" and current["epoch"] == epoch, current.get(
        "error"
    )
    return current


def test_library_and_control(tmp_path):
    g = profile("hm")["gaits"][0]
    with TestClient(create_app(tmp_path)) as c:
        assert c.get("/health/ready").json()["ok"]
        assert (
            c.get(
                "/api/library/hm", headers={"Origin": "http://unrelated.test"}
            ).status_code
            == 403
        )
        assert (
            c.get("/api/library/hm", headers={"Host": "unrelated.test"}).status_code
            == 403
        )
        assert c.post("/api/gaits/fb", json={"gait": g}).status_code == 422
        assert c.post("/api/gaits/hm", json={"gait": g}).is_success
        assert c.post(
            "/api/worlds/hm", json={"name": "Flat", "world": DEFAULT_WORLD}
        ).is_success
        with c.websocket_connect("/ws?robot=hm") as w:
            assert w.receive_json()["paused"]
            w.send_json({"type": "mechanics", "phase": 0.3})
            assert w.receive_json()["mode"] == "mechanics"
            w.send_json({"type": "action", "action": "reset"})
            assert w.receive_json()["time"] == 0
            w.send_json({"type": "drive", "forward": 2, "turn": 0})
            assert w.receive_json()["type"] == "error"
            w.send_json({"type": "drive", "forward": 1, "turn": 0})
            w.send_json({"type": "action", "action": "step"})
            assert w.receive_json()["time"] == pytest.approx(0.04)
        req = {
            "gait": g,
            "world": DEFAULT_WORLD,
            "seed": 8,
            "method": "cma",
            "epochs": 1,
        }
        id = c.post("/api/train/hm", json=req).json()["id"]
        wait_run(c, id, 1)
        assert c.post(f"/api/runs/{id}/extend", json={"epochs": 1}).is_success
        assert len(wait_run(c, id, 2)["history"]) == 2
        assert len(c.get(f"/api/runs/{id}/replay").json()["frames"]) > 10
        id2 = c.post("/api/train/hm", json={**req, "epochs": 500}).json()["id"]
        assert c.post(f"/api/runs/{id2}/pause", json={}).json()["status"] == "paused"
        assert c.post(f"/api/runs/{id2}/resume", json={}).is_success
        assert (
            c.post(f"/api/runs/{id2}/cancel", json={}).json()["status"] == "cancelled"
        )
    store = Store(tmp_path)
    assert store.get(id2)["status"] == "cancelled"
    assert store.library("hm")["gaits"] == [g]
    assert store.library("hm")["worlds"][0]["world"] == DEFAULT_WORLD
    assert not store.library("fb")["runs"]
    store.close()


def test_validation():
    with pytest.raises(ValueError):
        validate_world(dict(DEFAULT_WORLD, friction=float("nan")))
    with pytest.raises(ValueError):
        validate_world(dict(DEFAULT_WORLD, obstacles=[{}] * 65))
    with pytest.raises(ValueError):
        validate_gait(profile("hm"), dict(profile("hm")["gaits"][0], policy=[[1]]))
    with pytest.raises(ValueError):
        profile("../")


@pytest.mark.parametrize("robot", MODEL_KEYS)
def test_evidence(robot):
    model = (ROBOTS / robot / "scene.xml").read_bytes()
    evidence = json.loads((ROBOTS.parent / "evidence" / (robot + ".json")).read_text())
    assert evidence["model"] == hashlib.sha256(model).hexdigest()
    assert evidence["summary"]["Trail gait"]["forward"]["trials"] == 30
    release = json.loads((ROBOTS / robot / "controllers.json").read_text())
    assert release["gaits"] == profile(robot)["gaits"]
    assert release["model"] == evidence["model"]
    assert release["steering"] == profile(robot)["steering"]
    assert release["steering"]["kind"] == "turn"


def test_station_reuse_and_interrupt(tmp_path):
    import os
    import signal
    import subprocess
    import sys

    cmd = [sys.executable, "-m", "center", "--port", "0", "--no-browser"]
    env = {**os.environ, "ROBOT_CENTER_DATA": str(tmp_path)}
    with subprocess.Popen(
        cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=env, text=True
    ) as proc:
        try:
            first = proc.stdout.readline().strip()
            assert first.startswith("Robot Center · http://127.0.0.1:")
            second = subprocess.run(
                [*cmd, "--robot", "fb"],
                capture_output=True,
                env=env,
                text=True,
                check=True,
                timeout=20,
            )
            assert second.stdout.strip() == first + "?robot=fb"
            proc.send_signal(signal.SIGINT)
            assert proc.wait(timeout=10) == 0, proc.stderr.read()
            assert not (tmp_path / "station.json").exists()
        finally:
            if proc.poll() is None:
                proc.terminate()


@pytest.mark.parametrize(
    "file",
    sorted((ROBOTS.parent / "examples" / "fb").glob("*.json")),
    ids=lambda f: f.stem,
)
def test_specialists_load_and_transfer(file):
    data = json.loads(file.read_text())
    s = Simulation(data["robot"], data["world"])
    g = validate_gait(s.profile, data["gait"])
    assert board_gait(s.profile, g) == g
    s.gait = g
    for phase in np.linspace(0.0, 1.0, 31):
        assert s.inspect(phase=phase)["metrics"]["closure"] < 1e-8
    for f in (1.0, -1.0):
        s.reset()
        for _ in range(100):
            s.advance({"forward": f, "turn": 0.0})
            assert s.closure() < 0.002
        if file.stem == "alternating":
            assert not s.fallen
            assert s.metrics()["distance"] * f > 0.04


@pytest.mark.parametrize("robot,parts", [("hm", 14), ("fb", 67)])
def test_saved_geometry_and_isolation(robot, parts, tmp_path):
    from starlette.websockets import WebSocketDisconnect

    key = robot + "-original"
    p = profile(key)
    assert p["source"] == "SolidWorks assembly"
    assert p["revision"] != profile(robot)["revision"]
    assert sum(len(b["materials"]) for b in p["bodies"]) == parts
    for b in p["bodies"]:
        triangles = sum(section["count"] for section in b["materials"]) // 3
        assert (ROBOTS / key / b["mesh"]).stat().st_size == 84 + triangles * 50
    with TestClient(create_app(tmp_path)) as c:
        with (
            pytest.raises(WebSocketDisconnect) as error,
            c.websocket_connect("/control?robot=" + key),
        ):
            pytest.fail("Original CAD has no board harness")
        assert error.value.code == 4403
        assert not c.get("/api/build/" + key).json()["available"]
        assert (
            c.post("/api/gaits/" + robot, json={"gait": p["gaits"][0]}).status_code
            == 422
        )
        assert c.post("/api/gaits/" + key, json={"gait": p["gaits"][0]}).is_success
        assert (
            c.get("/api/library/" + key).json()["gaits"][0]["revision"] == p["revision"]
        )
        assert all(
            g["revision"] != p["revision"]
            for g in c.get("/api/library/" + robot).json()["gaits"]
        )


@pytest.mark.parametrize("key", MODEL_KEYS)
def test_body_frame_and_drive_direction(key):
    from center.gait import targets

    s = Simulation(key)
    p = s.profile
    if p["id"] == "fb":
        assert p["forwardSign"] == -1
        assert p["anchors"]["A19"][0] > p["anchors"]["A3"][0]
        assert p["anchors"]["A19"][1] > 0 > p["anchors"]["B19"][1]
        assert p["drives"][0]["label"].startswith("Left")
        assert p["drives"][-1]["label"].startswith("Right")
        # Rotation must preserve drive signs and avoid double reversal in blends.
        raw = {**p, "forwardSign": 1}
        for turn in (0, 0.4, -0.6):
            for t in (0.1, 0.2, 0.4):
                assert targets(p, s.gait, t, {"forward": 1, "turn": turn}) == targets(
                    raw, s.gait, t, {"forward": -1, "turn": turn}
                )
    for f, yaw in [(1, 0), (-1, 0), (0, 1), (0, -1)]:
        m = evaluate(s, s.gait, {"forward": f, "turn": yaw}, 6.0)
        assert not m["fallen"]
        assert m["distance"] * f + m["turn"] * yaw > 0.01
