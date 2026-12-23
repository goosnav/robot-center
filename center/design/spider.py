"""Radial coxa, femur and tibia legs with independent yaw/pitch/pitch drives.

Each yaw shaft is vertical. The next two shafts are parallel in the moving
radial plane. Command angles are offsets from the bent assembly pose.
"""

from dataclasses import dataclass
from math import acos, atan2, cos, hypot, pi, remainder, sin, tau

from .direct import POSITION_GAIN, clip
from .spec import component
from .stride import cycle
from .walker import ORANGE, PIN, SHOE, STEEL, TEAL, tag

FEMUR = -0.36
KNEE = 2.08
SWEEP = 0.79


def drop(s):
    return s["upper"] * sin(FEMUR) + s["lower"] * sin(FEMUR + KNEE)


def pad(s):
    return max(0.007, 0.8 * s["section"])


def height(s):
    if s["legs"] not in (4, 6, 8):
        raise ValueError("Choose four, six or eight legs for a radial spider")
    if drop(s) < 0.5 * s["height"] + 0.005:
        raise ValueError(
            "Lengthen the tibia or reduce the chassis height for clearance"
        )
    if s["crank"] < 1.75 * s["section"]:
        raise ValueError("Lengthen the coxa to separate the yaw and femur shafts")
    if 0.8 * s["length"] / (s["legs"] // 2 - 1) < 2.6 * s["section"]:
        raise ValueError("Lengthen the chassis for the radial hip mounts")
    return drop(s) + pad(s) + 0.0003


@dataclass(frozen=True)
class Leg:
    mount: tuple
    yaw: float
    c: float
    a: float
    b: float
    limits: tuple

    @classmethod
    def geometry(cls, s, i):
        row, right = divmod(i, 2)
        side = 1 - 2 * right
        station = 1 - 2 * row / (s["legs"] // 2 - 1)
        y = s["width"] * 0.5 + 1.1 * s["section"]
        mount = (0.40 * s["length"] * station, side * y, 0)
        yaw = side * (pi / 2 - SWEEP * station)
        bound = tau / (3 * s["ratio"]) if s["motor"] == "lx16" else pi
        limits = tuple(
            (max(-bound, lo), min(bound, hi))
            for lo, hi in ((-0.94, 0.94), (-0.95, 1.34), (-1.92, 0.74))
        )
        return cls(mount, yaw, s["crank"], s["upper"], s["lower"], limits)

    def radius(self):
        return self.c + self.a * cos(FEMUR) + self.b * cos(FEMUR + KNEE)

    def ik(self, x, y, z, branch=1):
        """Invert mount-relative positions. Keep the installed knee bend."""
        radial = branch * hypot(x, y) - self.c
        yaw = atan2(branch * y, branch * x)
        k = acos(
            clip(
                (radial**2 + z * z - self.a**2 - self.b**2) / (2 * self.a * self.b),
                -1,
                1,
            )
        )
        h = atan2(-z, radial) - atan2(self.b * sin(k), self.a + self.b * cos(k))
        q = (remainder(yaw - self.yaw, tau), remainder(h - FEMUR, tau), k - KNEE)
        return tuple(clip(v, *limit) for v, limit in zip(q, self.limits))


def build(body, actuator, equality, contact, s):
    # The initial chassis allowance includes all drives, including those of
    # any arm. Only redistribute the leg servos here, preserving total mass.
    motor_mass = component(s, "motor")["kg"] * s["conditions"]["massScale"]
    chassis = body.find("geom[@name='chassis']")
    chassis.set("mass", str(float(chassis.get("mass")) - 3 * s["legs"] * motor_mass))
    s["_spider"] = [Leg.geometry(s, i) for i in range(s["legs"])]
    for i, leg in enumerate(s["_spider"]):
        _build_leg(body, actuator, s, i, leg, motor_mass)


def _build_leg(body, actuator, s, i, leg, motor_mass):
    prefix = f"leg{i + 1}_"
    speed = s["rpm"] * pi / 30
    torque = s["torque"]
    t = s["section"]

    def hinge(parent, name, pos, axis, rest, limits):
        child = tag(
            parent,
            "body",
            name=prefix + name + "_link",
            pos=pos,
            euler=tuple(rest * x for x in axis),
        )
        tag(
            child,
            "joint",
            name=prefix + name,
            axis=axis,
            range=limits,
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
        # The motor case rides on the preceding link. Its shaft and
        # output hub rotate with the child. Housing geometry approximates
        # mass distribution, not the packaging clearance of a vendor part.
        origin = (0, 0, 0)
        for frame, center, suffix, r, half, color, mass in (
            (parent, pos, "housing", 1.02, 0.72, STEEL, motor_mass),
            (child, origin, "hub", 0.76, 0.98, ORANGE, 0),
            (child, origin, "pin", 0.34, 1.09, PIN, 0),
        ):
            ends = [
                a + v * half * t * sign
                for sign in (-1, 1)
                for a, v in zip(center, axis)
            ]
            tag(
                frame,
                "geom",
                name=prefix + name + "_" + suffix,
                type="cylinder",
                fromto=ends,
                size=r * t,
                rgba=color,
                mass=mass,
                contype=0,
                conaffinity=0,
            )

        return child

    def bar(child, name, length, color):
        tag(
            child,
            "geom",
            name=prefix + name,
            type="capsule",
            fromto=(0, 0, 0, length, 0, 0),
            size=0.5 * t,
            density=s["density"],
            rgba=color,
        )

    x, y, _ = leg.mount
    tag(
        body,
        "geom",
        name=prefix + "mount",
        type="box",
        pos=(x, y - (1 - 2 * (i % 2)) * 0.55 * t, 0),
        size=(1.08 * t, 0.55 * t, 0.66 * t),
        density=s["density"],
        rgba=STEEL,
    )
    vertical = (0, 0, 1)
    tangent = (0, 1, 0)
    yaw = hinge(body, "yaw", leg.mount, vertical, leg.yaw, leg.limits[0])
    bar(yaw, "coxa", leg.c, STEEL)
    hip = hinge(yaw, "hip", (leg.c, 0, 0), tangent, FEMUR, leg.limits[1])
    bar(hip, "femur", leg.a, TEAL)
    knee = hinge(hip, "knee", (leg.a, 0, 0), tangent, KNEE, leg.limits[2])
    bar(knee, "tibia", leg.b, STEEL)
    tag(
        knee,
        "geom",
        name=prefix + "sole",
        type="sphere",
        pos=(leg.b, 0, 0),
        size=pad(s),
        density=940,
        rgba=SHOE,
        friction="1 .003 .0001",
        solref=".008 1",
    )


def target(s, i, time, forward=1.0, turn=0.0):
    """Move feet along body X with a tangential component for yaw."""
    leg = s["_spider"][i]
    radius = leg.radius()
    x, y = radius * cos(leg.yaw), radius * sin(leg.yaw)
    depth = drop(s)
    if s["task"] == "jump":
        squat = clip(time / 0.18, 0, 1)
        launch = clip((time - 0.18) / 0.065, 0, 1)
        recover = clip((time - 0.30) / 0.12, 0, 1)
        return (
            x,
            y,
            -depth + min(0.2 * depth, s["lift"]) * (squat - 2 * launch + recover),
        )
    p = cycle(s, i, time)
    duty = s["duty"]
    if p < duty:
        u = p / duty
        shift = 0.5 - u
        lift = 0.0
    else:
        u = (p - duty) / (1 - duty)
        shift = (
            -0.5 + u * u * (3 - 2 * u) - (1 - duty) / duty * u * (1 - u) * (1 - 2 * u)
        )
        lift = s["lift"] * sin(pi * u) ** 2
    if s["task"] == "run":
        lift += (
            min(0.13 * depth, 0.8 * s["lift"]) * cos(pi * u) * (1 if p < duty else -1)
        )
    step = shift * s["stride"] * s["amplitude"] * min(1, 2 * time * s["frequency"])
    fx, fy = leg.mount[0] + x, leg.mount[1] + y
    scale = turn / hypot(fx, fy)
    return (
        x + step * (forward - scale * fy),
        y + step * scale * fx,
        -depth + min(1, abs(forward) + abs(turn)) * lift,
    )


def drive(s, m, d, forward, turn):
    speed = s["rpm"] * pi / 30
    for i, leg in enumerate(s["_spider"]):
        q = leg.ik(*target(s, i, d.time, forward, turn))
        for j, angle in enumerate(q):
            idx = 3 * i + j
            current = d.qpos[m.jnt_qposadr[m.actuator_trnid[idx, 0]]]
            d.ctrl[idx] = clip(POSITION_GAIN * (angle - current), -speed, speed)
