"""Synchronous Robot Center client. Requires only Python's standard library."""

from __future__ import annotations

import http.client
import json
import math
import time
from urllib.parse import urlsplit


class ControllerError(RuntimeError):
    """An endpoint rejected the request or belongs to another machine."""


class Controller:
    """One paired HTTP session. Each drive() call is a single expiring heartbeat.

    Positive forward is the robot's nose. The optional forward_sign describes
    the *expected* machine frame when talking to an older board. Leave it unset
    to follow the board's own convention. A steering request always keeps +Z yaw.
    """

    def __init__(
        self,
        url: str,
        *,
        robot: str,
        revision: str,
        forward_sign: int | None = None,
        token: str | None = None,
        timeout: float = 2,
    ):
        remote = urlsplit(url)
        if (
            remote.scheme not in ("http", "https")
            or not remote.hostname
            or remote.username is not None
            or remote.path not in ("", "/")
            or remote.query
            or remote.fragment
        ):
            raise ValueError(
                "Supply the board origin without credentials, query or path"
            )
        if forward_sign is not None and forward_sign not in (-1, 1):
            raise ValueError("Forward sign must be +1 or −1")
        self._transport = (
            http.client.HTTPSConnection
            if remote.scheme == "https"
            else http.client.HTTPConnection
        )
        self._host = remote.hostname
        self._port = remote.port
        self._timeout = timeout
        self._token = token
        self.robot = robot
        self.revision = revision
        self._expected_sign = forward_sign
        self._factor = 1
        self._armed = False
        self.status()

    def _request(self, route, payload=None, *, authenticated=True):
        headers = {"Accept": "application/json"}
        if authenticated:
            if not self._token:
                raise ControllerError("Pair this client first")
            headers["Authorization"] = "Bearer " + self._token
        data = None
        if payload is not None:
            data = json.dumps(payload, allow_nan=False).encode()
            headers["Content-Type"] = "application/json"
        conn = self._transport(self._host, self._port, timeout=self._timeout)
        try:
            conn.request(
                "POST" if data is not None else "GET", "/api/" + route, data, headers
            )
            reply = conn.getresponse()
            raw = reply.read(1_048_576)
            if reply.status != 200:
                try:
                    message = json.loads(raw).get("detail")
                except (ValueError, AttributeError):
                    message = None
                raise ControllerError(f"{reply.status} {message or reply.reason}")
            result = json.loads(raw)
            if not isinstance(result, dict):
                raise ControllerError("Bad controller response")
            return result
        finally:
            conn.close()

    def status(self):
        state = self._request("status", authenticated=False)
        if state.get("robot") != self.robot or state.get("revision") != self.revision:
            raise ControllerError(
                f"Expected {self.robot} {self.revision}, received {state.get('revision')}"
            )
        sign = state.get("forwardSign", 1)
        if sign not in (-1, 1):
            raise ControllerError("Unknown forward convention")
        # Apply compatibility only at the remote client boundary.
        self._factor = (self._expected_sign or sign) * sign
        return state

    def pair(self, code: str):
        """Return the reusable token. Store it privately or discard at exit."""
        self._token = self._request("pair", {"code": code}, authenticated=False)[
            "token"
        ]
        return self._token

    def setup(self):
        return self._request("setup")

    def telemetry(self):
        return self._request("telemetry")

    def command(self, action: str, **fields):
        """Send a protocol command. For steering use drive(), which handles legacy frames."""
        if action == "drive":
            return self.drive(**fields["command"])
        if action == "arm":
            self.status()
        state = self._request("command", {"action": action, **fields})
        self._armed = bool(state.get("mine"))
        return state

    def save_gait(self, gait: dict):
        return self.command("save_gait", gait=gait)

    def arm(self, gait: str | dict | None = None):
        state = self.command("arm", gait=gait)
        if not self._armed:
            raise ControllerError("No control lease")
        return state

    def drive(self, forward: float = 0, turn: float = 0):
        if not self._armed:
            raise ControllerError("Arm before driving")
        if not all(type(x) in (float, int) and -1 <= x <= 1 for x in (forward, turn)):
            raise ValueError("Both axes must be within [-1,1]")
        state = self._request(
            "command",
            {
                "action": "drive",
                "command": {"forward": self._factor * forward, "turn": turn},
            },
        )
        if not state.get("mine"):
            self._armed = False
            raise ControllerError("Control lease expired")
        return state

    def stop(self):
        try:
            return self.command("stop")
        finally:
            self._armed = False

    def hold(self, seconds: float, *, forward: float = 0, turn: float = 0):
        """Send explicit, bounded heartbeats for a single segment. Requires arm()."""
        if not math.isfinite(seconds) or seconds <= 0:
            raise ValueError("Enter a positive duration in seconds")
        end = time.monotonic() + seconds
        while (start := time.monotonic()) < end:
            self.drive(forward, turn)
            time.sleep(max(0, min(end, start + 0.1) - time.monotonic()))

    def __enter__(self):
        return self

    def __exit__(self, _kind, _error, _traceback):
        if self._armed:
            self.stop()
