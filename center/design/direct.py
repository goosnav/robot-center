"""Independently driven hip roll, hip pitch and knee pitch chains.

Joint coordinates are incremental rotations from a bent neutral stance. Each
leg is an open tree. All translation of the base must come from contact.
"""

from dataclasses import dataclass
from math import acos, atan2, cos, pi, remainder, sin, sqrt, tau

from .stride import cycle
from .walker import ORANGE, PIN, SHOE, STEEL, TEAL, tag

# The shank rests at a fixed bend relative to the thigh. The controller
# moves each joint by an increment from this pose at a 100 Hz update rate.
KNEE_REST = 1.12
POSITION_GAIN = 110.0


def clip(x, lo, hi):
    return max(lo, min(hi, x))


def pad(s):
    return max(0.006, s["section"] * 0.78)


def drop(s):
    a, b = s["upper"], s["lower"]
    return sqrt(a * a + b * b + 2 * a * b * cos(KNEE_REST))


def height(s):
    z = drop(s) + pad(s)
    if z < s["height"] * 0.5 + 0.003:
        raise ValueError("Lengthen the RRR links for chassis clearance")
    return z + 0.0002


@dataclass(frozen=True)
class Leg:
    mount: tuple
    offset: float
    a: float
    b: float
    hip: float
    knee: float
    limits: tuple

    @classmethod
    def geometry(cls, s, i):
        row, side = divmod(i, 2)
        rows = s["legs"] // 2
        direction = 1 if not side else -1
        a, b = s["upper"], s["lower"]
        x = s["length"] * 0.39 * (1 - 2 * row / (rows - 1)) if rows > 1 else 0.0
        mount = (x, direction * (s["width"] * 0.5 + s["section"] * 0.8), 0.0)
        offset = direction * max(0.016, 2.25 * s["section"])
        # Front legs flex toward the front, rear legs toward the rear.
        bend = 1 if x > 0 else -1
        k = bend * KNEE_REST
        h = -atan2(b * sin(k), a + b * cos(k))
        bound = 2 * pi / (3 * s["ratio"]) if s["motor"] == "lx16" else pi

        def limit(lo, hi):
            return (max(-bound, lo), min(bound, hi))

        limits = (
            limit(-0.82, 0.82),
            limit(-1.32, 1.32),
            limit(-1.04, 1.30) if bend == 1 else limit(-1.30, 1.04),
        )
        return cls(mount, offset, a, b, h, k, limits)

    def ik(self, x, y, z, branch=1):
        """Closed-form solution in roll-axis coordinates, fixed bend branch."""
        rho = branch * sqrt(max(0, y * y + z * z - self.offset**2))
        roll = atan2(y, -z) - atan2(self.offset, rho)
        k = acos(
            clip(
                (x * x + rho * rho - self.a**2 - self.b**2) / (2 * self.a * self.b),
                -1,
                1,
            )
        )
        if self.knee < 0:
            k = -k
        h = atan2(-x, rho) - atan2(self.b * sin(k), self.a + self.b * cos(k))
        return tuple(
            clip(q, *limits)
            for q, limits in zip(
                (remainder(roll, tau), remainder(h - self.hip, tau), k - self.knee),
                self.limits,
            )
        )


def build(body, actuator, equality, contact, s):
    legs = [Leg.geometry(s, i) for i in range(s["legs"])]
    s["_rrr"] = legs
    for i, leg in enumerate(legs):
        _build_leg(body, actuator, s, i, leg)


def _build_leg(body, actuator, s, i, leg):
    r = s["section"] * 0.5
    torque = s["torque"]
    speed = s["rpm"] * pi / 30
    prefix = f"leg{i + 1}_"

    def link(parent, name, offset, pitch, axis, bounds):
        child = tag(
            parent,
            "body",
            name=prefix + name + "_link",
            pos=offset,
            euler=(0, pitch, 0),
        )
        tag(
            child,
            "joint",
            name=prefix + name,
            axis=axis,
            range=bounds,
            damping=0.002,
            armature=0.000055 + 0.0016 * torque / speed,
        )
        tag(
            actuator,
            "velocity",
            name=prefix + name + "_servo",
            joint=prefix + name,
            kv=torque / speed,
            ctrlrange=(-speed, speed),
            forcerange=(-torque, torque),
        )
        return child

    def bar(child, name, end, color):
        tag(
            child,
            "geom",
            name=prefix + name,
            type="capsule",
            fromto=[0, 0, 0, *end],
            size=r,
            rgba=color,
            density=s["density"],
        )

    def pin(child, name, axis, color):
        length = 1.45 * r
        tag(
            child,
            "geom",
            name=prefix + name + "_pin",
            type="cylinder",
            fromto=[*(-length * x for x in axis), *(length * x for x in axis)],
            # The roll bearing housing meets the chassis side wall.
            size=(1.7 if name == "roll" else 1.48) * r,
            rgba=color,
            contype=0,
            conaffinity=0,
            mass=0,
        )

    sideways = (0, leg.offset, 0)
    down = (0, 0, -leg.a)
    pitch_axis = (0, 1, 0)
    roll = link(body, "roll", leg.mount, 0, (1, 0, 0), leg.limits[0])
    pin(roll, "roll", (1, 0, 0), PIN)
    bar(roll, "yoke", sideways, STEEL)
    hip = link(roll, "hip", sideways, leg.hip, pitch_axis, leg.limits[1])
    pin(hip, "hip", pitch_axis, ORANGE)
    bar(hip, "thigh", down, TEAL)
    knee = link(hip, "knee", down, leg.knee, pitch_axis, leg.limits[2])
    pin(knee, "knee", pitch_axis, ORANGE)
    bar(knee, "shank", (0, 0, -leg.b), STEEL)
    foot = {"type": "sphere", "size": pad(s)}
    if s["legs"] == 2:
        foot = {
            "type": "box",
            "size": (0.26 * drop(s), 0.13 * drop(s), pad(s)),
            "euler": (0, -leg.hip - leg.knee, 0),
        }
    tag(
        knee,
        "geom",
        name=prefix + "sole",
        pos=(0, 0, -leg.b),
        density=940,
        rgba=SHOE,
        friction="1 .003 .0001",
        solref=".008 1",
        **foot,
    )


def target(s, i, time, forward=1.0, turn=0.0):
    return foot_path(s, s["_rrr"][i], i, time, drop(s), forward, turn)


def foot_path(s, leg, i, time, d, forward, turn):
    if s["task"] == "jump":
        scale = min(0.14 * d, s["lift"])
        squat = clip(time / 0.18, 0, 1) - clip((time - 0.18) / 0.055, 0, 1)
        # Allow the speed-limited joints another 65 ms to finish the push.
        launch = clip((time - 0.18) / 0.055, 0, 1) - clip((time - 0.30) / 0.09, 0, 1)
        return 0, leg.offset, -d + scale * (1.5 * squat - launch)
    p = cycle(s, i, time)
    duty = s["duty"]
    # Match the stance velocity at both ends of the swing cubic.
    if p < duty:
        t = p / duty
        u = 0.5 - t
        lift = 0.0
    else:
        t = (p - duty) / (1 - duty)
        u = -0.5 + t * t * (3 - 2 * t) - (1 - duty) / duty * t * (1 - t) * (1 - 2 * t)
        lift = s["lift"] * sin(pi * t) ** 2
    step = s["stride"] * s["amplitude"]
    ramp = min(1.0, time * s["frequency"] * 2)
    active = min(1.0, abs(forward) + abs(turn))
    side = 1 if not i % 2 else -1
    x = step * u * (forward - side * turn) * ramp
    y = (
        leg.offset
        + step * u * turn * leg.mount[0] / abs(leg.mount[1] + leg.offset) * ramp
    )
    if s["task"] == "run":
        pulse = min(0.102 * d, 0.8 * s["lift"]) * cos(pi * t)
        lift += pulse if p < duty else -pulse
    return x, y, -d + active * lift


def drive(s, m, d, forward, turn):
    speed = s["rpm"] * pi / 30
    for i, leg in enumerate(s["_rrr"]):
        q = leg.ik(*target(s, i, d.time, forward, turn))
        for j, angle in enumerate(q):
            idx = 3 * i + j
            current = d.qpos[m.jnt_qposadr[m.actuator_trnid[idx, 0]]]
            d.ctrl[idx] = clip(POSITION_GAIN * (angle - current), -speed, speed)
