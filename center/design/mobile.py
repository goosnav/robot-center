"""Differential wheels and skid steering, including an articulated two-belt option."""

from math import atan2, cos, hypot, pi, sin
from xml.etree.ElementTree import SubElement as node

TIRE = "0.145 0.164 0.172 1"
TREAD = "0.236 0.268 0.282 1"
HUB = "0.53 0.58 0.61 1"


def _vec(*xs):
    return " ".join(f"{x:.10g}" for x in xs)


def height(s):
    if s["base"] == "fixed":
        return s["height"] / 2
    radius, _, _, z = _layout(s)
    if s["base"] == "tracks" and s["belt"]:
        radius *= 0.94 / cos(pi / 12) + 0.06
    return radius - z + 0.00035


def _belt(chassis, eq, side, span, y, z, radius, width, rubber):
    """Pin-jointed shoes free in the X/Z plane of a guide. Sprockets drive by contact."""
    steps = 6
    r = (radius - rubber * 0.5) / cos(pi / (steps * 2))
    n = max(3, min(14, round(span * 2 / (pi * r / steps))))
    path = []
    for sign in (1, -1):
        path.extend((sign * span * (2 * i / n - 1), -sign * r) for i in range(n))
        for i in range(steps):
            a = i * pi / steps
            path.append((sign * (span + r * sin(a)), -sign * r * cos(a)))
    parent = chassis
    prior_angle = length = 0.0
    root = f"{side}_shoe0"
    for i, (x, z0) in enumerate(path):
        dx, dz = path[(i + 1) % len(path)]
        dx -= x
        dz -= z0
        angle = atan2(dz, dx)
        key = f"{side}_shoe{i}"
        body = node(
            parent,
            "body",
            name=key,
            pos=_vec(length, 0, 0) if i else _vec(x, y, z + z0),
            euler=_vec(0, prior_angle - angle, 0),
        )
        if not i:
            for axis, label in [("1 0 0", "x"), ("0 0 1", "z")]:
                node(
                    body,
                    "joint",
                    name=f"{key}_{label}",
                    type="slide",
                    axis=axis,
                    damping=".01",
                )
        node(
            body,
            "joint",
            name=f"{key}_pin",
            axis="0 1 0",
            damping=".00002",
            armature=".0000004",
        )
        length = hypot(dx, dz)
        node(
            body,
            "geom",
            name=f"{key}_pad",
            type="box",
            size=_vec(length * 0.482, width * 0.55, rubber * 0.5),
            pos=_vec(length * 0.5, 0, 0),
            density="1110",
            friction="1.2 .0001 .00005",
            rgba=TREAD,
            solref=".005 1",
            margin="0.00005",
        )
        parent, prior_angle = body, angle
    node(
        eq,
        "connect",
        name=f"{side}_closing_pin",
        body1=root,
        body2=key,
        anchor="0 0 0",
        solref=".005 1",
    )


def _layout(s):
    r = s["radius"]
    width = min(0.026, r * 0.46)
    z = min(-0.34 * s["height"], -0.5 * s["height"] + 0.35 * r)
    return r, width, s["width"] * 0.5 + width * 0.58 + 0.003, z


def build(body, actuator, equality, contact, s):
    if s["base"] == "fixed":
        return
    r, width, gauge, z = _layout(s)
    tracks = s["base"] == "tracks"
    span = s["length"] * 0.36
    linked = tracks and s.get("belt", False)
    rubber = r * 0.12 if linked else 0
    if not tracks:
        caster = min(0.015, r * 0.46)
        for i, x in enumerate((-s["length"] * 0.41, s["length"] * 0.41)):
            # Ball transfers support fore/aft load without lateral steering constraint.
            node(
                body,
                "geom",
                name=f"transfer{i}",
                type="sphere",
                rgba=HUB,
                pos=_vec(x, 0, z - r + caster + 0.0001),
                size=str(caster),
                mass=".009",
                priority="3",
                friction=".015 .0001 .0001",
                solref=".005 1",
            )
            depth = r - z - 0.5 * s["height"] - caster - 0.0001
            if depth > caster:
                node(
                    body,
                    "geom",
                    name=f"transfer_mount{i}",
                    type="cylinder",
                    size=_vec(caster * 0.55, depth * 0.5),
                    pos=_vec(x, 0, -0.5 * (s["height"] + depth)),
                    rgba=HUB,
                    density=str(s["density"]),
                )
    for sign, side in ((1, "left"), (-1, "right")):
        # Keep sprockets separate on small chassis.
        roller_spacing = max(2 * r + 0.002, span * 2)
        offsets = [-roller_spacing * 0.5, roller_spacing * 0.5] if tracks else [0]
        for i, x in enumerate(offsets):
            key = f"{side}_wheel{i}"
            wheel = node(body, "body", name=key, pos=_vec(x, sign * gauge, z))
            node(
                wheel,
                "joint",
                name=f"{key}_axis",
                axis="0 1 0",
                damping=".0006",
                armature=".00015",
            )
            node(
                wheel,
                "geom",
                name=f"{key}_rim",
                type="cylinder",
                size=_vec(r - rubber, width * 0.5),
                rgba=HUB if linked else TIRE,
                density="440",
                euler=_vec(-pi * 0.5, 0, 0),
                friction="1.7 .0003 .0001" if linked else ".8 .0003 .0001",
                solref=".005 1",
            )
            gap = gauge - 0.5 * (s["width"] + width)
            node(
                wheel,
                "geom",
                name=key + "_hub",
                type="cylinder",
                size=_vec(min(0.004, r * 0.18), gap / 2),
                pos=_vec(0, -sign * (gap + width) / 2, 0),
                rgba=HUB,
                density="2700",
                euler=_vec(-pi * 0.5, 0, 0),
            )
            if not i:
                vmax = s["rpm"] * pi / 30
                torque = s["torque"]
                node(
                    actuator,
                    "velocity",
                    name=f"{side}_drive",
                    joint=f"{key}_axis",
                    kv=str(torque / vmax),
                    ctrlrange=_vec(-vmax, vmax),
                    forcerange=_vec(-torque, torque),
                )
            else:
                node(
                    equality,
                    "joint",
                    name=f"{side}_shaft{i}",
                    joint1=f"{key}_axis",
                    joint2=f"{side}_wheel0_axis",
                    polycoef="0 1 0 0 0",
                    solref=".005 1",
                )
        if linked:
            _belt(
                body,
                equality,
                side,
                roller_spacing * 0.5,
                sign * gauge,
                z,
                r,
                width,
                rubber,
            )


def drive(s, model, data, forward, turn):
    if s["base"] == "fixed":
        return
    vmax = s["rpm"] * pi / 30
    for side, sign in (("left", -1), ("right", 1)):
        data.actuator(f"{side}_drive").ctrl[0] = vmax * max(
            -1, min(1, forward + sign * turn)
        )
