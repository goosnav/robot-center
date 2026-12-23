"""Ideal differential drive on a level surface, in metres and radians."""

from dataclasses import dataclass
from math import cos, sin


@dataclass
class Rover:
    robot = "rover"
    revision = "rover-v1"
    drives = ("left wheel", "right wheel")

    radius: float = 0.035
    track: float = 0.16
    max_rate: float = 10.0
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    left: float = 0.0
    right: float = 0.0

    def rates(self, forward, turn):
        # Saturate the pair together so the requested curvature is preserved.
        scale = self.max_rate / max(1.0, abs(forward) + abs(turn))
        return (forward - turn) * scale, (forward + turn) * scale

    def advance(self, seconds, forward, turn):
        left, right = self.rates(forward, turn)
        self.left += left * seconds
        self.right += right * seconds
        distance = self.radius * (right + left) * seconds / 2
        delta = self.radius * (right - left) * seconds / self.track
        # Integrate a constant-curvature arc, with the straight limit at zero.
        chord = distance * (sin(delta / 2) / (delta / 2) if delta else 1)
        self.x += chord * cos(self.yaw + delta / 2)
        self.y += chord * sin(self.yaw + delta / 2)
        self.yaw += delta

    def telemetry(self, forward, turn):
        return {
            "positions": [self.left, self.right],
            "rates": self.rates(forward, turn),
            "pose": {"x": self.x, "y": self.y, "yaw": self.yaw},
        }
