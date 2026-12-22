"""One writer, one expiring control lease. No bus writes at boot."""

import contextlib
import json
import math
import threading
import time

from center.gait import parameters, targets

from .provision import write_private
from .servo import Bus

STEP = math.radians(0.24)
PERIOD = 0.05
TIMEOUT = 0.35


def value(x, lo, hi):
    if type(x) not in (int, float) or not lo <= x <= hi:
        raise ValueError(f"Expected a number between {lo} and {hi}")
    return x


def validate_gait(profile, gait):
    if (
        not isinstance(gait, dict)
        or gait.get("robot") != profile["id"]
        or gait.get("revision") != profile["revision"]
        or gait.get("kind") not in ("walk", "rock", "fast", "turn")
    ):
        raise ValueError("Select a walking gait for this exact robot revision")
    for key, limits in parameters(profile["id"]).items():
        value(gait["params"][key], limits["min"], limits["max"])
    if gait.get("policy"):
        weights = gait["policy"]
        if not isinstance(weights, list) or len(weights) != len(profile["drives"]):
            raise ValueError("Policy output count mismatch")
        for row in weights:
            if not isinstance(row, list) or len(row) != 10:
                raise ValueError("Policy needs ten coefficients per drive")
            for item in row:
                value(item, -100, 100)
    return gait


def calibration(profile, rows):
    if not isinstance(rows, list) or len(rows) != len(profile["drives"]):
        raise ValueError("Calibrate every drive in ID order")
    accepted = []
    for row, drive in zip(rows, profile["drives"]):
        sign = row["sign"]
        center = row["zero"]
        if (
            type(sign) != int
            or sign not in (-1, 1)
            or type(center) != int
            or not 0 < center < 1000
            or row["name"] != drive["name"]
        ):
            raise ValueError("Check joint names, signs and raw center positions")
        lower = value(row["min"], drive["min"] - 1e-8, -STEP)
        upper = value(row["max"], STEP, drive["max"] + 1e-8)
        if not all(
            0 <= center + sign * limit / STEP <= 1000 for limit in (lower, upper)
        ):
            raise ValueError("Travel exceeds the physical servo range")
        accepted.append(
            {
                "name": drive["name"],
                "zero": center,
                "sign": sign,
                "min": lower,
                "max": upper,
            }
        )
    return accepted


class Motion:
    def __init__(self, profile, state, bus=None, clock=time.monotonic):
        self.profile = profile
        self.bus = bus or Bus()
        self.clock = clock
        self.lock = threading.RLock()
        self.lease = None
        self.last = None
        self.fault = None
        self.started = None
        self.index = 0
        self.n = len(profile["drives"])
        self.target = [None] * self.n
        self.raw = [None] * self.n
        self.volts = [None] * self.n
        self.temps = [None] * self.n
        self.path = state / "calibration.json"
        self.rows = []
        if self.path.exists():
            try:
                stored = json.loads(self.path.read_text())
                if stored["revision"] == profile["revision"]:
                    self.rows = calibration(profile, stored["drives"])
            except (ValueError, TypeError, KeyError):
                self.fault = "Calibration unreadable. Recalibrate before arming."

    def position(self, index):
        if self.raw[index] is None or not self.rows:
            return None
        row = self.rows[index]
        return (self.raw[index] - row["zero"]) * STEP * row["sign"]

    def status(self):
        with self.lock:
            return {
                "armed": self.lease is not None,
                "calibrated": bool(self.rows),
                "fault": self.fault,
                "age_ms": None
                if self.last is None
                else int(max(0, self.clock() - self.last) * 1000),
                "positions": [self.position(i) for i in range(self.n)],
                "target": self.target.copy(),
                "raw": self.raw.copy(),
                "volts": self.volts.copy(),
                "temperatures": self.temps.copy(),
            }

    def sample(self, index, arming=False):
        self.raw[index], self.volts[index], self.temps[index] = self.bus.sample(
            index + 1
        )
        if not 6.0 <= self.volts[index] <= 8.4 or self.temps[index] >= 60:
            raise ValueError(f"Check voltage or temperature on ID {index + 1}")
        if self.rows and (arming or self.lease):
            row = self.rows[index]
            angle = self.position(index)
            if not row["min"] - STEP <= angle <= row["max"] + STEP:
                raise ValueError(f"ID {index + 1} outside calibrated range")
            if arming and abs(angle) > math.radians(3):
                raise ValueError(f"Center ID {index + 1} before arming")

    def end(self, reason=None):
        with self.lock:
            active = self.lease is not None
            self.lease = None
            self.target = [None] * self.n
            if reason:
                self.fault = reason
            if active:
                try:
                    self.bus.stop()
                except OSError:
                    self.fault = "Stop unconfirmed. Cut motor power."
                    self.bus.close()

    def expire(self):
        if self.lease is not None and self.clock() - self.last >= TIMEOUT:
            self.end("Drive heartbeat lost. Re-arm to continue.")

    def command(self, owner, body):
        with self.lock:
            self.expire()
            action = body.get("action")
            if action in ("disarm", "stop"):
                self.end()
                return
            if action == "drive":
                if self.lease != owner:
                    raise ValueError("Arm this controller first")
                self.commanded = {
                    k: value(body["command"][k], -1, 1) for k in ("forward", "turn")
                }
                self.last = self.clock()
                return
            if self.lease is not None:
                raise ValueError("Stop active control first")
            if action == "assign":
                address = body["id"]
                if (
                    type(address) != int
                    or not 1 <= address <= self.n
                    or body.get("isolated") is not True
                ):
                    raise ValueError("Connect just one servo for ID assignment")
                self.rows = []
                self.path.unlink(missing_ok=True)
                self.bus.assign(address)
            elif action == "release":
                self.bus.torque(False)
            elif action == "calibrate":
                if body.get("verified") is not True:
                    raise ValueError(
                        "Confirm unpowered fit, polarity and free travel first"
                    )
                rows = calibration(self.profile, body["drives"])
                write_private(
                    self.path, {"revision": self.profile["revision"], "drives": rows}
                )
                self.rows = rows
            elif action in ("scan", "arm"):
                arming = action == "arm"
                if arming:
                    if not self.rows:
                        raise ValueError("Calibrate first")
                    self.gait = validate_gait(
                        self.profile, body.get("gait") or self.profile["gaits"][0]
                    )
                self.raw, self.volts, self.temps = ([None] * self.n for _ in range(3))
                for index in range(self.n):
                    self.bus.check_mode(index + 1)
                    self.sample(index, arming)
                if arming:
                    self.commanded = {"forward": 0.0, "turn": 0.0}
                    self.target = [self.position(i) for i in range(self.n)]
                    self.bus.torque(True)
                    self.lease = owner
                    self.started = self.last = self.clock()
            else:
                raise ValueError("Unknown action")
            self.fault = None

    def step(self):
        with self.lock:
            self.expire()
            if self.lease is None:
                return
            self.sample(self.index)
            self.index = (self.index + 1) % self.n
            self.expire()
            if self.lease is None:
                return
            desired = targets(
                self.profile, self.gait, self.clock() - self.started, self.commanded
            )
            counts = []
            for i, (angle, row) in enumerate(zip(desired, self.rows, strict=True)):
                # Short bounded segments. Round inward if a measured stop lies between ticks.
                cap = math.radians(90) * PERIOD
                lower = max(row["min"], self.target[i] - cap)
                upper = min(row["max"], self.target[i] + cap)
                count = round(angle / STEP)
                ticks = min(
                    math.floor(upper / STEP), max(math.ceil(lower / STEP), count)
                )
                self.target[i] = ticks * STEP
                counts.append(row["zero"] + row["sign"] * ticks)
            self.bus.move(counts)

    def run(self, shutdown):
        while not shutdown.is_set():
            start = self.clock()
            try:
                self.step()
            except (
                OSError,
                ArithmeticError,
                ValueError,
                IndexError,
                KeyError,
                TypeError,
                RuntimeError,
            ) as exc:
                self.end(str(exc))
                with contextlib.suppress(OSError):
                    self.bus.close()
            shutdown.wait(max(0.001, PERIOD - (self.clock() - start)))
        self.end()
        self.bus.close()
