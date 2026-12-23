"""Desktop WebSocket to a real temporary brain server, with no serial hardware."""

import socket
import threading

import pytest
import uvicorn
from fastapi.testclient import TestClient

from brain.api import create_app as board_app
from brain.virtual import initialize
from center.api import create_app
from center.sim import profile


@pytest.mark.parametrize("robot", ["hm", "fb"])
def test_desktop_to_virtual_brain(robot, tmp_path):
    p = profile(robot)
    board = tmp_path / "board"
    board.mkdir()
    bus, code = initialize(board, p)
    home = tmp_path / "desktop"
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        sock.listen()
        host = f"http://127.0.0.1:{sock.getsockname()[1]}/"
        server = uvicorn.Server(
            uvicorn.Config(
                board_app(board, bus), log_level="error", ws="websockets-sansio"
            )
        )
        runner = threading.Thread(
            target=server.run, kwargs={"sockets": [sock]}, daemon=True
        )
        runner.start()
        try:
            with (
                TestClient(create_app(home)) as c,
                c.websocket_connect("/control?robot=" + robot) as link,
            ):
                link.send_json({"action": "connect", "host": host, "code": code})
                state = link.receive_json()
                assert state["virtual"] and state["revision"] == p["revision"]
                assert state["calibrated"] and not state["armed"]
                link.send_json({"action": "arm", "gait": p["gaits"][0]})
                for _ in range(5):
                    if link.receive_json()["armed"]:
                        break
                else:
                    pytest.fail("Virtual controller never acquired its lease")
                link.send_json(
                    {"action": "drive", "command": {"forward": 0.5, "turn": 0}}
                )
                for _ in range(4):
                    state = link.receive_json()
                    if any(state["target"]):
                        break
                assert state["mine"] and any(state["target"])
                link.send_json({"action": "stop"})
                for _ in range(5):
                    state = link.receive_json()
                    if not state["armed"]:
                        break
                assert not state["armed"] and not list(home.glob("pair-*"))
        finally:
            server.should_exit = True
            runner.join(timeout=5)
            assert not runner.is_alive()
