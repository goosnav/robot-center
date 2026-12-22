"""Loopback handset, legacy convention and offline package update checks."""

import json
import socket
import threading
from pathlib import Path

import pytest
import uvicorn
from fastapi.testclient import TestClient

from brain.api import create_app
from brain.controller import Controller, ControllerError
from brain.deploy import copy_runtime, replace_runtime
from brain.station import Drive, Harness, backup, restore
from brain.virtual import initialize

ROOT = Path(__file__).resolve().parents[1]


def machine(robot):
    p = json.loads((ROOT / "robots" / robot / "profile.json").read_text())
    drives = tuple(
        Drive(i, d["name"], "+X" if d["name"].endswith("19") else "+Y", d["label"])
        for i, d in enumerate(p["drives"], 1)
    )
    return Harness(robot, p["revision"], -1 if robot == "fb" else 1, drives)


@pytest.mark.parametrize("robot", ["hm", "fb"])
def test_virtual_controller(robot, tmp_path):
    harness = machine(robot)
    p = harness.profile()
    bus, code = initialize(tmp_path, p)
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        sock.listen()
        url = f"http://127.0.0.1:{sock.getsockname()[1]}"
        server = uvicorn.Server(
            uvicorn.Config(create_app(tmp_path, bus), log_level="error", ws="none")
        )
        runner = threading.Thread(
            target=server.run, kwargs={"sockets": [sock]}, daemon=True
        )
        runner.start()
        try:
            with pytest.raises(ControllerError):
                Controller(url, robot=robot, revision="wrong")
            with harness.connect(url) as client:
                state = client.status()
                assert state["virtual"] and state["forwardSign"] == harness.forward_sign
                assert not state["radio"]
                client.pair(code)
                assert client.arm()["mine"]
                client.hold(0.16, forward=0.4)
                assert client.telemetry()["target"] != [0] * len(p["drives"])
            assert not client.telemetry()["armed"]
            filename = tmp_path / "copy.json"
            backup(client, filename)
            result = json.loads(filename.read_text())
            assert result["virtual"] and result["saved"] == []
            client.command("assign", id=1, isolated=True)
            restore(client, p, filename, True)
            assert client.status()["calibrated"]
            assert "token" not in result
        finally:
            server.should_exit = True
            runner.join(timeout=5)
            assert not runner.is_alive()


def test_virtual_cannot_touch_host(tmp_path):
    bus, code = initialize(tmp_path, machine("hm").profile())
    with TestClient(create_app(tmp_path, bus)) as c:
        token = c.post("/api/pair", json={"code": code}).json()["token"]
        c.headers.update({"Authorization": "Bearer " + token})
        assert c.post("/api/poweroff", json={"motors_off": True}).status_code == 409
        assert c.post("/api/network", json={"mode": "direct"}).status_code == 409
        assert c.get("/api/camera.jpg").status_code == 409


@pytest.mark.parametrize(("reported", "expected"), [(None, -0.3), (1, -0.3), (-1, 0.3)])
def test_old_fb_board_adaptation(monkeypatch, reported, expected):
    calls = []

    def send(self, route, payload=None, **kwargs):
        if route == "status":
            reply = {"robot": "fb", "revision": "fb-v13"}
            if reported:
                reply["forwardSign"] = reported
            return reply
        calls.append(payload)
        return {"mine": True}

    monkeypatch.setattr(Controller, "_request", send)
    client = machine("fb").connect()
    client.arm()
    client.drive(0.3, -0.2)
    assert calls[-1]["command"] == {"forward": expected, "turn": -0.2}


def test_upgrade_preserves_calibration_and_private_state(tmp_path):
    p = machine("fb").profile()
    old = tmp_path / "opt/robot-center"
    copy_runtime(old)
    info = old / "robots/fb/profile.json"
    before = json.loads(info.read_text())
    before.pop("forwardSign")
    info.write_text(json.dumps(before))
    state = tmp_path / "var/lib/robot-center"
    state.mkdir(parents=True)
    initialize(state, p)
    data = {f.name: f.read_bytes() for f in state.iterdir()}
    with pytest.raises(ValueError, match="Wrong board"):
        replace_runtime(tmp_path, machine("hm").profile())
    previous = replace_runtime(tmp_path, p)
    assert (previous / "robots/fb/profile.json").read_text() == json.dumps(before)
    assert json.loads(info.read_text())["forwardSign"] == -1
    assert {f.name: f.read_bytes() for f in state.iterdir()} == data
    assert not list(old.rglob("access.json"))
