"""In-memory LX-16A transport for exercising the hand controls without electronics."""

from __future__ import annotations

import math
import time

from .motion import PERIOD
from .provision import build_seed, write_private


class VirtualBus:
    virtual = True

    def __init__(self, count, clock=time.monotonic):
        self.clock = clock
        self.start = self.clock()
        self.current = [500] * count
        self.target = self.current.copy()
        self.enabled = False

    def _position(self):
        progress = max(0, min(1, (self.clock() - self.start) / PERIOD))
        return [
            round(a + (b - a) * progress)
            for a, b in zip(self.current, self.target, strict=True)
        ]

    def check_mode(self, address):
        if not 1 <= address <= len(self.current):
            raise OSError("No such virtual servo")

    def assign(self, address):
        self.check_mode(address)

    def sample(self, address):
        self.check_mode(address)
        return self._position()[address - 1], 7.4, 24

    def move(self, counts):
        if not self.enabled:
            raise OSError("Virtual torque is off")
        if len(counts) != len(self.current):
            raise OSError("Drive count mismatch")
        self.current = self._position()
        self.target = counts.copy()
        self.start = self.clock()

    def stop(self):
        self.current = self._position()
        self.target = self.current.copy()

    def torque(self, enabled):
        self.stop()
        self.enabled = enabled

    def close(self):
        self.torque(False)


def initialize(state, profile):
    """Use a fresh temporary directory. Never accept an existing physical state."""
    if any(state.iterdir()):
        raise ValueError("Virtual board needs an empty temporary directory")
    seed, code = build_seed(profile["id"])
    wiring = [d["name"] for d in profile["drives"]]
    write_private(
        state / "unit.json",
        {
            "name": "virtual-" + profile["id"],
            "wiring": wiring,
            "robot": profile["id"],
            "revision": profile["revision"],
        },
    )
    write_private(
        state / "access.json", {"pair_digest": seed["pair_digest"], "tokens": []}
    )
    write_private(
        state / "calibration.json",
        {
            "revision": profile["revision"],
            "qualified": False,
            "drives": [
                {
                    "name": d["name"],
                    "zero": 500,
                    "sign": 1,
                    "min": max(-math.pi / 2, d["min"]),
                    "max": min(math.pi / 2, d["max"]),
                }
                for d in profile["drives"]
            ],
        },
    )
    return VirtualBus(len(wiring)), code
