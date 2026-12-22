"""Exercise the onboard service without motor power, Linux privileges or a network."""

import json
import math
import struct
from pathlib import Path

import pytest
from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect

from brain import motion, sensors, servo
from brain.api import create_app
from brain.bootstrap import profiles
from brain.motion import PERIOD, STEP, Motion, calibration, validate_gait
from brain.provision import ROBOTS, build_seed, validate, write_private

ROOT = Path(__file__).resolve().parents[1]


class Bench:
    """A stand-in for the servo interface. No serial devices are opened."""

    def __init__(self):
        self.raw = 500
        self.voltage = 7.4
        self.temp = 23
        self.actions = []

    def sample(self, address):
        self.actions.append(("sample", address))
        return self.raw, self.voltage, self.temp

    def check_mode(self, address):
        self.actions.append(("mode", address))

    def assign(self, address):
        self.actions.append(("assign", address))

    def move(self, counts):
        self.actions.append(("move", counts))

    def stop(self):
        self.actions.append(("stop",))

    def torque(self, enabled):
        self.actions.append(("torque", enabled))

    def close(self):
        self.actions.append(("close",))


def profile(robot="hm"):
    return json.loads((ROOT / "robots" / robot / "profile.json").read_text())


def rows(p):
    return [
        {
            "name": d["name"],
            "zero": 500,
            "sign": 1 if i % 2 == 0 else -1,
            "min": -0.08,
            "max": 0.08,
        }
        for i, d in enumerate(p["drives"])
    ]


def config(state, robot="hm"):
    seed, code = build_seed(robot)
    write_private(state / "unit.json", seed)
    write_private(
        state / "access.json", {"pair_digest": seed["pair_digest"], "tokens": []}
    )
    return code


@pytest.mark.parametrize("robot", ROBOTS)
def test_seed(robot, tmp_path):
    seed, code = build_seed(robot, ssid=" My;é", password="a test password")
    assert code not in json.dumps(seed)
    assert seed["revision"] == ROBOTS[robot]
    assert "a test password" not in json.dumps(seed)
    networks = dict(profiles(seed))
    assert networks["home"].count("ssid=32;77;121;59;195;169;") == 1
    assert "mode=ap" in networks["direct"]
    assert "10.42.0.1/24" in networks["direct"]
    assert "psk=" + seed["wifi_psk"] in networks["home"]
    assert list(dict(profiles(build_seed(robot)[0]))) == ["direct"]
    for bad in ["A", "ab\nother", "z" * 27]:
        with pytest.raises(ValueError):
            validate({**seed, "name": bad})
    write_private(tmp_path / "seed", seed)
    assert not (tmp_path / "seed").stat().st_mode & 0o077


def test_serial_link(monkeypatch):
    assert servo.packet(1, 28) == bytes.fromhex("555501031cdf")
    assert servo.packet(254, 12) == bytes.fromhex("5555fe030cf2")

    class Port:
        bad = False
        address = 1

        def reset_input_buffer(self):
            self.reply = b""

        def write(self, data):
            self.written = data
            if data[4] == 13:
                self.address = data[5]
            if data[4] in (14, 26, 27, 28, 30):
                self.reply = servo.packet(
                    self.address,
                    data[4],
                    {
                        14: bytes([self.address]),
                        26: b"\x18",
                        27: struct.pack("<H", 7400),
                        28: struct.pack("<h", 501),
                        30: bytes(4),
                    }[data[4]],
                )
            return len(data)

        def read(self, size):
            assert len(self.reply) == size
            if self.bad:
                return self.reply[:-1] + bytes([self.reply[-1] ^ 1])
            return self.reply

    port = Port()
    bus = servo.Bus()
    bus.port = port
    monkeypatch.setattr(servo.time, "sleep", lambda _: None)
    bus.assign(2)
    assert port.address == 2
    bus.check_mode(2)
    assert bus.sample(2) == (501, 7.4, 24)
    bus.move([499, 501])
    assert port.written == servo.packet(
        1, 7, struct.pack("<HH", 499, 40)
    ) + servo.packet(2, 7, struct.pack("<HH", 501, 40)) + servo.packet(254, 11)
    with pytest.raises(OSError):
        bus.sample(1)
    port.bad = True
    with pytest.raises(OSError):
        bus.sample(2)


@pytest.mark.parametrize("robot", ROBOTS)
def test_motion(robot, tmp_path, monkeypatch):
    p = profile(robot)
    bench = Bench()
    now = 1.0
    controller = Motion(p, tmp_path, bench, lambda: now)
    cmd = lambda action, owner="me", **kw: controller.command(
        owner, {"action": action, **kw}
    )
    controller.step()
    assert not bench.actions
    with pytest.raises(ValueError):
        cmd("arm")
    with pytest.raises(ValueError):
        cmd("assign", id=1)
    cmd("assign", id=1, isolated=True)
    assert bench.actions == [("assign", 1)]
    cmd("calibrate", verified=True, drives=rows(p))
    bench.raw = 520
    with pytest.raises(ValueError, match="Center"):
        cmd("arm")
    bench.raw = 500
    bench.voltage = 5.9
    with pytest.raises(ValueError, match="voltage"):
        cmd("arm")
    bench.voltage = 7.4
    cmd("scan")
    assert not any(a[0] in ("move", "torque") for a in bench.actions)
    cmd("arm")
    assert bench.actions[-2:] == [("stop",), ("torque", True)]
    with pytest.raises(ValueError):
        cmd("drive", "other", command={"forward": 1, "turn": 0})
    with pytest.raises(ValueError):
        cmd("drive", command={"forward": float("nan"), "turn": 0})
    with pytest.raises(ValueError):
        cmd("assign", id=1, isolated=True)
    times = []

    def targets(p, g, t, d):
        times.append(t)
        return [d["forward"]] * len(p["drives"])

    monkeypatch.setattr(motion, "targets", targets)
    n = len(p["drives"])
    now += 0.1
    cmd("drive", command={"forward": 1, "turn": 0})
    now += 0.01
    controller.step()
    assert times[-1] == 0
    assert controller.status("me")["mine"] and not controller.status("other")["mine"]
    assert bench.actions[-1] == (
        "move",
        [500 + int(math.pi / 2 * PERIOD / STEP) * r["sign"] for r in rows(p)],
    )
    for i in range(n):
        now += PERIOD
        controller.step()
    assert times[-1] == pytest.approx(n * PERIOD)
    assert all(0 <= x <= 0.08 for x in controller.status()["target"])
    assert controller.status()["age_ms"] < 250
    now += 0.4
    controller.step()
    assert not controller.status()["armed"] and bench.actions[-1] == ("stop",)
    assert "heartbeat" in controller.fault
    cmd("calibrate", verified=True, qualified=True, drives=rows(p))
    assert Motion(p, tmp_path, bench).rate_limit == 4.2
    cmd("arm")
    cmd("stop", "observer")
    cmd("release")
    assert bench.actions[-2:] == [("stop",), ("torque", False)]
    cmd("assign", id=n, isolated=True)
    assert not Motion(p, tmp_path, bench).rows


def test_saved_patterns(tmp_path):
    p = profile()
    c = Motion(p, tmp_path, Bench())
    gait = {
        **p["gaits"][0],
        "name": "My walk",
        "policy": [[0.5] * 10] * 2,
        "metadata": "omit",
    }
    for changes in [
        {"kind": "jump"},
        {"robot": "fb"},
        {"revision": "old"},
        {"policy": [[1]]},
        {"policy": [[math.inf] * 10] * 2},
    ]:
        with pytest.raises(ValueError):
            validate_gait(p, {**gait, **changes})
    c.command("a", {"action": "save_gait", "gait": gait})
    c = Motion(p, tmp_path, Bench())
    assert c.gaits()[-1]["name"] == "My walk" and "metadata" not in c.gaits()[-1]
    c.command("a", {"action": "calibrate", "drives": rows(p), "verified": True})
    c.command("a", {"action": "arm", "gait": "My walk"})
    c.command("a", {"action": "drive", "command": {"forward": 1, "turn": -0.5}})
    c.step()
    assert c.bus.actions[-1][0] == "move"
    with pytest.raises(ValueError):
        c.command("a", {"action": "save_gait", "gait": gait})


def test_limits():
    p = profile("fb")
    for change in [
        {"name": "B19"},
        {"sign": True},
        {"zero": 999},
        {"max": 0.5},
        {"min": 0},
    ]:
        values = rows(p)
        values[0].update(change)
        with pytest.raises(ValueError):
            calibration(p, values)


@pytest.mark.parametrize("robot", ROBOTS)
def test_api(robot, tmp_path):
    code = config(tmp_path, robot)
    p = profile(robot)
    bench = Bench()
    with TestClient(create_app(tmp_path, bus=bench)) as client:
        assert client.get("/").status_code == 200
        assert client.get("/handset/control.js").status_code == 200
        assert client.get("/ui/fieldwork.css").status_code == 200
        assert client.get("/api/status").json()["robot"] == robot
        assert client.get("/api/setup").status_code == 401
        assert client.post("/api/command", json={"action": "arm"}).status_code == 401
        assert not bench.actions
        with (
            pytest.raises(WebSocketDisconnect),
            client.websocket_connect("/api/ws") as w,
        ):
            w.send_json({"token": "no"})
            w.receive_json()
        auth = client.post("/api/pair", json={"code": code}).json()
        assert client.post("/api/pair", json={"code": code}).status_code == 403
        assert auth["token"] not in (tmp_path / "access.json").read_text()
        headers = {"Authorization": "Bearer " + auth["token"]}
        invite = client.post("/api/invite", json={}, headers=headers).json()
        assert (
            client.post("/api/pair", json={"code": invite["code"]}).status_code == 200
        )
        assert (
            client.post("/api/pair", json={"code": invite["code"]}).status_code == 403
        )
        body = {"action": "calibrate", "drives": rows(p), "verified": True}
        assert client.post("/api/command", json=body, headers=headers).json()[
            "calibrated"
        ]
        with client.websocket_connect("/api/ws") as w:
            w.send_json(auth)
            state = w.receive_json()
            assert not state["mine"]
            w.send_json({"action": "arm", "gait": state["gaits"][0]})
            assert w.receive_json()["mine"]
            w.send_json({"action": "drive", "command": {"forward": 0.5, "turn": 0}})
            assert w.receive_json()["armed"]
            remote = client.get("/api/telemetry", headers=headers).json()
            assert remote["armed"] and not remote["mine"]
        assert not client.get("/api/status").json()["armed"]
        assert bench.actions[-1] == ("stop",)


def test_sensor_discovery(tmp_path):
    dev = tmp_path / "iio:device1"
    dev.mkdir()
    (dev / "in_accel_scale").write_text("0.01")
    for axis, value in zip("xyz", ["100", "-200", "981"]):
        (dev / f"in_accel_{axis}_raw").write_text(value)
    result = sensors.sensors(tmp_path, tmp_path / "missing")
    assert not result["camera"]
    assert result["imu"]["iio:device1/accel"]["xyz"] == [1, -2, 9.81]


def test_poweroff_request_only_when_stopped(tmp_path, monkeypatch):
    from brain import api

    signal = tmp_path / "poweroff"
    monkeypatch.setattr(api, "POWER_REQUEST", signal)
    code = config(tmp_path)
    with TestClient(create_app(tmp_path, bus=Bench())) as c:
        body = {"motors_off": True}
        assert c.post("/api/poweroff", json=body).status_code == 401
        token = c.post("/api/pair", json={"code": code}).json()["token"]
        c.headers.update({"Authorization": "Bearer " + token})
        assert c.post("/api/poweroff", json={}).status_code == 409
        c.post(
            "/api/command",
            json={"action": "calibrate", "drives": rows(profile()), "verified": True},
        )
        assert c.post("/api/command", json={"action": "arm"}).json()["mine"]
        assert c.post("/api/poweroff", json=body).status_code == 409
        assert not signal.exists()
        c.post("/api/command", json={"action": "stop"})
        assert c.post("/api/poweroff", json=body).json() == {"requested": True}
        assert signal.exists()
        assert c.post("/api/command", json={"action": "arm"}).status_code == 409


def test_live_network_switch(tmp_path, monkeypatch):
    from brain import api, bootstrap

    requests = {mode: tmp_path / mode for mode in ("direct", "home")}
    monkeypatch.setattr(api, "WIFI_REQUESTS", requests)
    monkeypatch.setattr(bootstrap.time, "sleep", lambda _: None)
    calls = []
    monkeypatch.setattr(bootstrap, "ensure_wifi", lambda mode=None: calls.append(mode))
    code = config(tmp_path)
    path = tmp_path / "unit.json"
    write_private(path, {**json.loads(path.read_text()), "home": True})
    with TestClient(create_app(tmp_path, bus=Bench())) as c:
        token = c.post("/api/pair", json={"code": code}).json()["token"]
        assert c.post("/api/network", json={"mode": "home"}).status_code == 401
        c.headers.update({"Authorization": "Bearer " + token})
        assert c.get("/api/setup").json()["home"]
        assert c.post("/api/network", json={"mode": "unknown"}).status_code == 422
        c.post(
            "/api/command",
            json={"action": "calibrate", "drives": rows(profile()), "verified": True},
        )
        assert c.post("/api/command", json={"action": "arm"}).json()["mine"]
        assert c.post("/api/network", json={"mode": "home"}).status_code == 409
        c.post("/api/command", json={"action": "stop"})
        for mode in ("home", "direct"):
            assert (
                c.post("/api/network", json={"mode": mode}).json()["requested"] == mode
            )
            assert requests[mode].exists()
            assert c.post("/api/command", json={"action": "arm"}).status_code == 409
            bootstrap.connect(tmp_path)
            assert not requests[mode].exists()
        assert calls == ["home", "direct"]


@pytest.mark.parametrize("robot", ROBOTS)
def test_simulator_and_board_request_identical_targets(robot, tmp_path):
    """Compare positions before gear lash or physical loading, at ideal tick times."""
    from center.sim import Simulation

    p = profile(robot)
    now = 0.0
    board = Motion(p, tmp_path, Bench(), lambda: now)
    drives = [
        {"name": d["name"], "zero": 500, "sign": 1, "min": d["min"], "max": d["max"]}
        for d in p["drives"]
    ]
    board.command(
        "client",
        {"action": "calibrate", "drives": drives, "verified": True, "qualified": True},
    )
    sim = Simulation(robot)
    assert sim.period == PERIOD
    for gait in board.gaits():
        sim.gait = gait
        sim.reset()
        board.command("client", {"action": "arm", "gait": gait})
        states = [(4, 0, 0), (40, 1, 0), (20, 0, 0.9), (11, 0, 0), (25, -0.35, -0.6)]
        for ticks, forward, turn in states:
            command = {"forward": forward, "turn": turn}
            for _ in range(ticks):
                board.command("client", {"action": "drive", "command": command})
                board.step()
                sim.advance(command)
                assert board.target == sim.requested, (robot, gait["name"], now)
                now += PERIOD
        board.command("client", {"action": "stop"})


@pytest.mark.parametrize("robot", ROBOTS)
def test_pyserial_session_over_virtual_wire(robot, tmp_path, monkeypatch):
    """Exercise actual pyserial, no physical device. The peer applies only synchronized moves."""
    import os
    import select
    import threading
    from concurrent.futures import ThreadPoolExecutor

    pty = pytest.importorskip("pty")
    p = profile(robot)
    master, slave = pty.openpty()
    positions = dict.fromkeys(range(1, len(p["drives"]) + 1), 500)
    pending = {}
    commands = []
    stop = threading.Event()
    ready = threading.Event()
    monkeypatch.setenv("ROBOT_BUS", os.ttyname(slave))

    def emulator():
        buffer = b""
        ready.set()
        while not stop.is_set():
            if not select.select([master], [], [], 0.1)[0]:
                continue
            buffer += os.read(master, 2048)
            while len(buffer) >= 4 and len(buffer) >= buffer[3] + 3:
                n = buffer[3] + 3
                frame, buffer = buffer[:n], buffer[n:]
                assert frame[:2] == b"UU" and sum(frame[2:]) % 256 == 255
                address, command = frame[2], frame[4]
                commands.append(command)
                if command == 7:
                    target, duration = struct.unpack("<HH", frame[5:-1])
                    assert duration == 40 and 0 <= target <= 1000
                    pending[address] = target
                elif command == 11:
                    assert address == 254 and pending.keys() == positions.keys()
                    positions.update(pending)
                    pending.clear()
                elif command == 12:
                    assert address == 254
                    if commands.count(12) == 2:
                        return
                elif command == 31:
                    assert address == 254 and frame[5] == 1
                else:
                    payload = {
                        30: bytes(4),
                        26: bytes([24]),
                        27: struct.pack("<H", 7400),
                        28: struct.pack("<h", positions[address]),
                    }[command]
                    reply = bytes([address, len(payload) + 3, command]) + payload
                    os.write(master, b"UU" + reply + bytes([255 - sum(reply) % 256]))

    now = 1.0
    board = Motion(p, tmp_path, clock=lambda: now)
    try:
        with ThreadPoolExecutor(max_workers=1) as pool:
            peer = pool.submit(emulator)
            try:
                assert ready.wait(2)
                board.command(
                    "test", {"action": "calibrate", "drives": rows(p), "verified": True}
                )
                board.command("test", {"action": "arm"})
                for _ in range(10):
                    board.command(
                        "test",
                        {"action": "drive", "command": {"forward": 0.5, "turn": 0.2}},
                    )
                    board.step()
                    now += PERIOD
                now += 0.4
                board.step()
                peer.result(timeout=2)
                assert commands.count(11) == 10 and commands[-1] == 12
                assert "heartbeat" in board.fault and not board.status()["armed"]
                assert any(count != 500 for count in positions.values())
            finally:
                stop.set()
    finally:
        board.bus.close()
        os.close(slave)
        os.close(master)
