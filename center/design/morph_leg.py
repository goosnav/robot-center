"""Generate leg trees and realize their transmissions in the dynamics model.

A leg has two load paths in series (upper and lower) with optional compliant
inserts, a selectable hip axis, and an optional pair of sprung digits. The
genome describes a repeated module. Joint coordinates are offsets from its
neutral, bent-knee assembly pose.
"""

from dataclasses import replace
from math import atan2, copysign, cos, pi, sin, sqrt, tau

import numpy as np

from ..sim import bounded
from . import direct
from .spec import component
from .stride import cycle
from .walker import ORANGE, PIN, SHOE, STEEL, TEAL, tag

# A generated case uses the same upper/lower span limits as the other
# mechanisms. Split coordinates below are fractions of those spans.
OPTIONS = {
    "upperJoint": ("solid", "hinge", "slide", "roll", "twist"),
    "lowerJoint": ("solid", "hinge", "slide", "roll", "twist"),
    "foot": ("pad", "fork"),
    "hipAxis": ("fixed", "roll"),
    "bend": ("out", "in", "front", "back"),
    "route": ("direct", "cable", "differential"),
}
BOUNDS = {
    "upperSplit": (0.30, 0.70),
    "lowerSplit": (0.30, 0.70),
    "flex": (2.0, 30.0),  # torsion stiffness, N m/rad
    "slide": (900.0, 5400.0),  # axial stiffness, N/m
    "bendAngle": (0.82, 1.50),
    "coupling": (0.25, 1.40),
    "drumRatio": (0.72, 1.4),
    "cableStiffness": (
        16.0,
        40.0,
    ),  # effective output stiffness at the pulley (N m/rad)
    "damping": (0.04, 0.36),  # passive knee damping (N m s/rad)
}
DEFAULT = {
    "upperJoint": "solid",
    "lowerJoint": "slide",
    "foot": "pad",
    "hipAxis": "fixed",
    "bend": "out",
    "route": "cable",
    "upperSplit": 0.45,
    "lowerSplit": 0.55,
    "flex": 14.0,
    "slide": 3400.0,
    "bendAngle": 1.12,
    "coupling": 0.79,
    "drumRatio": 1.0,
    "cableStiffness": 26.0,
    "damping": 0.18,
}
X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)
FLEXURE = {
    "hinge": (Y, "Y hinge"),
    "slide": (Z, "Z slide"),
    "roll": (X, "X hinge"),
    "twist": (Z, "Z hinge"),
}
GOLD = ".89 .61 .15 1"
SPRING = ".51 .28 .57 1"


def validate(genome, drives):
    """No arbitrary graph XML or body references are accepted."""
    if not isinstance(genome, dict) or genome.keys() - DEFAULT.keys():
        raise ValueError("Unknown generated leg field")
    if drives is not None and drives not in (1, 2, 3):
        raise ValueError("Choose one to three drives per generated leg")
    if not genome and drives is None:
        return {}
    g = DEFAULT | genome
    for k, choices in OPTIONS.items():
        if g[k] not in choices:
            raise ValueError("Unknown leg gene " + k)
    for k, (lo, hi) in BOUNDS.items():
        g[k] = bounded(g[k], lo, hi)
    if drives == 1 and g["route"] == "differential":
        # A single drive has no second input to mix into its tendon.
        g["route"] = "cable"
    if drives == 3:
        g["hipAxis"] = "roll"
    return g


def generate(rng, drives, parent=None):
    """Grow a new tree, or edit a parent and perturb its dimensions."""

    def choose(values):
        return values[int(rng.integers(len(values)))]

    if parent:
        g = validate(parent, drives)
        c = choose(tuple(k for k in OPTIONS if drives != 3 or k != "hipAxis"))
        choices = ("direct", "cable") if drives == 1 and c == "route" else OPTIONS[c]
        g[c] = choose([v for v in choices if v != g[c]])
        for k in rng.choice(list(BOUNDS), size=3, replace=False):
            a, b = BOUNDS[k]
            g[str(k)] = float(np.clip(g[k] + rng.normal(0, 0.10 * (b - a)), a, b))
    else:
        g = {key: float(rng.uniform(a, b)) for key, (a, b) in BOUNDS.items()}
        for k in ("upperJoint", "lowerJoint"):
            g[k] = choose(["solid"] * 4 + list(FLEXURE))
        g["hipAxis"] = choose(["fixed", "fixed", "roll"])
        g["foot"] = choose(["pad", "pad", "pad", "fork"])
        g["bend"] = choose(["out", "out", "out", "front", "back", "in"])
        g["route"] = choose(["cable", "cable", "direct", "differential"])
    return validate(g, drives)


def count(s):
    return max(1, s["driveMotors"] // s["legs"])


def outboard(s):
    return s["driveMotors"]


def describe(s):
    """Rows describe a representative leg, including any passive branches."""
    g = s["legGenome"]
    n = count(s)
    rows = []

    def add(name, axis, drive, length, spring=0.0, passive=False, remote=False):
        rows.append(
            {
                "name": name,
                "axis": axis,
                "drive": drive,
                "length": length,
                "spring": spring,
                "passive": passive,
                "remote": remote,
            }
        )

    if g["hipAxis"] == "roll":
        powered = n == 3
        add(
            "roll",
            "X hinge",
            "Joint servo" if powered else "Spring",
            max(0.016, 2.25 * s["section"]),
            0.0 if powered else g["flex"],
            not powered,
        )
    for key, name in (("upper", "hip"), ("lower", "knee")):
        kind = g[key + "Joint"]
        span = s[key]
        length = span if kind == "solid" else span * g[key + "Split"]
        if key == "upper":
            add(
                name,
                "Y hinge",
                "Side shaft" if s["driveMotors"] < s["legs"] else "Joint servo",
                length,
            )
        elif n == 1:
            add(
                name,
                "Y hinge",
                "Hip tendon" if g["route"] != "direct" else "Spring",
                length,
                knee_spring(g),
                True,
                g["route"] != "direct",
            )
        else:
            label = {
                "direct": "Joint servo",
                "cable": "Paired cable",
                "differential": "Hip differential",
            }[g["route"]]
            add(name, "Y hinge", label, length, remote=g["route"] != "direct")
        if kind != "solid":
            sliding = kind == "slide"
            add(
                key + "_flex",
                FLEXURE[kind][1],
                "Spring",
                span - length,
                g["slide"] if sliding else g["flex"],
                True,
            )
    if g["foot"] == "fork":
        for name in ("toe", "heel"):
            add(
                name + "_rocker",
                "Y hinge",
                "Spring",
                pad(s) * 2.5,
                g["flex"] * 0.16,
                True,
            )
    return rows


def knee_spring(g):
    return g["flex"] * 0.24


def drop(s):
    a, b = s["upper"], s["lower"]
    return sqrt(a * a + b * b + 2 * a * b * cos(s["legGenome"]["bendAngle"]))


def pad(s):
    return max(0.006, s["section"] * 0.78)


def height(s):
    if drop(s) < s["height"] / 2 + 0.005:
        raise ValueError("Generated leg needs more chassis clearance")
    return drop(s) + pad(s) + 0.0002


def geometry(s, i):
    g = s["legGenome"]
    ref = direct.Leg.geometry(s, i)
    bend = {"out": ref.knee > 0, "in": ref.knee < 0, "front": True, "back": False}[
        g["bend"]
    ]
    k = g["bendAngle"] * (1 if bend else -1)
    h = -atan2(ref.b * sin(k), ref.a + ref.b * cos(k))
    stops = ref.limits
    if (k < 0) != (ref.knee < 0):
        stops = (*stops[:2], (-stops[2][1], -stops[2][0]))
    return replace(ref, hip=h, knee=k, limits=stops)


def build(body, actuator, equality, contact, s):
    motor = component(s, "motor")["kg"] * s["conditions"]["massScale"]
    chassis = body.find("geom[@name='chassis']")
    chassis.set("mass", str(float(chassis.get("mass")) - motor * outboard(s)))
    s["_morph"] = [geometry(s, i) for i in range(s["legs"])]
    for i, leg in enumerate(s["_morph"]):
        _build_leg(body, actuator, equality, s, i, leg, motor)


def cable_parameters(s, leg):
    """Terms of shaft excursion q_k - r*q_motor - h*q_hip, in radians."""
    g = s["legGenome"]
    if g["route"] == "direct":
        return 1.0 if count(s) > 1 else 0.0, 0.0, 0.0
    if count(s) == 1:
        return 0.0, copysign(g["coupling"], leg.knee), g["cableStiffness"] * 0.13
    return (
        g["drumRatio"],
        (-g["coupling"] * 0.45 if g["route"] == "differential" else 0.0),
        g["cableStiffness"],
    )


def _build_leg(body, actuator, equality, s, i, leg, motor):
    prefix = f"leg{i + 1}_"
    t = s["section"]
    r = t * 0.5
    g = s["legGenome"]
    n = count(s)
    speed = s["rpm"] * pi / 30
    torque = s["torque"]
    ratio, mix, elastic = cable_parameters(s, leg)
    side = 1 - 2 * (i % 2)

    def marker(parent, name, shape, pos, size, color, axis=Y, mass=0.0):
        tag(
            parent,
            "geom",
            name=prefix + name,
            type=shape,
            pos=pos,
            size=size,
            zaxis=axis,
            rgba=color,
            mass=mass,
            contype=0,
            conaffinity=0,
        )

    def link(
        parent,
        name,
        pos,
        axis,
        rest,
        stops,
        *,
        spring=0.0,
        damping=0.002,
        driven=False,
        slide=False,
    ):
        child = tag(
            parent,
            "body",
            name=prefix + name + "_link",
            pos=pos,
            euler=tuple(rest * v for v in axis),
        )
        tag(
            child,
            "joint",
            name=prefix + name,
            type="slide" if slide else "hinge",
            axis=axis,
            range=stops,
            stiffness=spring,
            damping=damping,
            armature=0.001
            if slide
            else 0.000055 + 0.0016 * torque / speed
            if driven
            else 0.000075,
        )
        spool = name == "knee_drum"
        if driven:
            tag(
                actuator,
                "velocity",
                name=prefix + name + "_servo",
                joint=prefix + name,
                kv=torque / speed,
                ctrlrange=(-speed, speed),
                forcerange=(-torque, torque),
            )
            # A rotor needs nonzero inertia. Both pieces come from one weighed servo.
            marker(
                parent,
                name + "_motor",
                "cylinder",
                pos,
                (1.02 * t, 0.73 * t),
                STEEL,
                axis,
                motor * (0.98 if spool else 1.0),
            )
        if name != "roll" or driven or spring:
            marker(
                child,
                name + "_hub",
                "cylinder",
                (0, 0, 0),
                ((0.85 if driven else 0.69) * t, (0.95 if driven else 0.7) * t),
                ORANGE if driven else SPRING if spring else PIN,
                axis,
                motor * 0.02 if spool else 0.0,
            )
        return child

    def bar(parent, name, end, color):
        tag(
            parent,
            "geom",
            name=prefix + name,
            type="capsule",
            fromto=(0, 0, 0, *end),
            size=r,
            rgba=color,
            density=s["density"],
        )

    parent = body
    if g["hipAxis"] == "roll":
        parent = link(
            body,
            "roll",
            leg.mount,
            X,
            0.0,
            leg.limits[0],
            driven=n == 3,
            spring=0.0 if n == 3 else g["flex"],
            damping=0.002 if n == 3 else 0.06,
        )
        hip_pos = (0, leg.offset, 0)
        bar(parent, "yoke", hip_pos, STEEL)
    else:
        x, y, z = leg.mount
        hip_pos = (x, y + leg.offset, z)
        tag(
            body,
            "geom",
            name=prefix + "yoke",
            type="capsule",
            fromto=(*leg.mount, *hip_pos),
            size=r,
            rgba=STEEL,
            density=s["density"],
        )

    def span(parent, key):
        kind = g[key + "Joint"]
        length = s[key]
        a = length if kind == "solid" else length * g[key + "Split"]
        color = TEAL if key == "upper" else STEEL

        def section(child, suffix, d):
            if d < 1.15 * t:
                raise ValueError("Generated link too short for the joint collars")
            bar(child, key + suffix, (0, 0, -d), color)
            if key == "upper" and elastic:
                # Routed pair, shown on the outer face of each upper span.
                # The fixed tendon itself supplies the coupling and elastic work.
                for j, sign in enumerate((-1, 1)):
                    marker(
                        child,
                        key + suffix + f"_line{j}",
                        "cylinder",
                        (sign * r, side * t * 0.81, -d / 2),
                        (0.09 * t, d / 2),
                        GOLD,
                        Z,
                    )

        section(parent, "_root", a)
        if kind == "solid":
            return parent, (0, 0, -a)
        sliding = kind == "slide"
        child = link(
            parent,
            key + "_flex",
            (0, 0, -a),
            FLEXURE[kind][0],
            0.0,
            (-0.025 * length, min(0.13 * length, a - t * 0.65, length - a - t * 0.65))
            if sliding
            else (-0.38, 0.38),
            spring=g["slide"] if sliding else g["flex"],
            damping=5.0 if sliding else 0.025,
            slide=sliding,
        )
        section(child, "_tip", length - a)
        return child, (0, 0, -(length - a))

    hip = link(
        parent, "hip", hip_pos, Y, leg.hip, leg.limits[1], driven=i < s["driveMotors"]
    )
    if i >= s["driveMotors"]:
        # Alternate the direction of each follower on a shared side shaft.
        tag(
            equality,
            "joint",
            name=prefix + "shaft",
            joint1=prefix + "hip",
            joint2=f"leg{i % 2 + 1}_hip",
            polycoef=(0, (-1) ** (i // 2), 0, 0, 0),
            solref=".005 1",
        )
    upper, kpos = span(hip, "upper")
    knee = link(
        upper,
        "knee",
        kpos,
        Y,
        leg.knee,
        leg.limits[2],
        driven=n > 1 and not elastic,
        spring=knee_spring(g) if n == 1 else 0.0,
        damping=g["damping"] if n == 1 else 0.002,
    )
    if elastic:
        # Coaxial drum at the chassis, with a single signed extension for
        # the antagonistic pair. Equal and opposite line tensions cancel at
        # zero. No kinematic override, artificial force or massless motor.
        radius = r
        cable = tag(
            s["_tendon"],
            "fixed",
            name=prefix + "knee_cable",
            springlength=0,
            stiffness=elastic / radius**2,
            damping=(0.046 if n > 1 else 0.005) / radius**2,
        )
        tag(cable, "joint", joint=prefix + "knee", coef=radius)
        if mix:
            tag(cable, "joint", joint=prefix + "hip", coef=-mix * radius)
        if n > 1:
            limit = 2 * pi / (3 * s["ratio"]) if s["motor"] == "lx16" else pi
            marker(
                body,
                "drum_bracket",
                "box",
                (leg.mount[0], leg.mount[1] - side * 0.6 * t, 0.975 * t),
                (0.58 * t, 0.42 * t, 0.975 * t),
                STEEL,
                Z,
            )
            link(
                body,
                "knee_drum",
                (leg.mount[0], leg.mount[1], 1.95 * t),
                Y,
                0.0,
                (-limit, limit),
                driven=True,
            )
            tag(cable, "joint", joint=prefix + "knee_drum", coef=-ratio * radius)
        marker(
            knee,
            "knee_pulley",
            "cylinder",
            (0, side * t * 0.81, 0),
            (radius, 0.105 * t),
            GOLD,
        )
    lower, end = span(knee, "lower")
    neutral = -leg.hip - leg.knee
    foot = {"type": "sphere", "size": pad(s)}
    if s["legs"] == 2 and g["foot"] == "pad":
        foot = {
            "type": "box",
            "size": (0.26 * drop(s), 0.13 * drop(s), pad(s)),
            "euler": (0, neutral, 0),
        }
    tag(
        lower,
        "geom",
        name=prefix + "sole",
        pos=end,
        density=940,
        rgba=SHOE,
        friction="1 .003 .0001",
        solref=".008 1",
        **foot,
    )
    if g["foot"] == "fork":
        # Two independent spring-loaded toe branches around the center pad.
        for name, sign in (("toe", 1), ("heel", -1)):
            child = link(
                lower,
                name + "_rocker",
                end,
                Y,
                neutral,
                (-0.34, 0.34),
                spring=g["flex"] * 0.16,
                damping=0.012,
            )
            tip = (sign * 2.5 * pad(s), 0, -0.20 * pad(s))
            # Neighboring rocker beams meet at the same axis. Their outer
            # pads contact independently. The beams are inertial trim.
            tag(
                child,
                "geom",
                name=prefix + name + "_arm",
                type="capsule",
                fromto=(0, 0, 0, *tip),
                size=0.26 * t,
                density=s["density"],
                rgba=TEAL,
                contype=0,
                conaffinity=0,
            )
            tag(
                child,
                "geom",
                name=prefix + name,
                type="sphere",
                pos=tip,
                size=0.8 * pad(s),
                density=940,
                rgba=SHOE,
                friction="1 .003 .0001",
                solref=".008 1",
            )


def target(s, i, time, forward=1.0, turn=0.0):
    leg = s["_morph"][i]
    n = count(s)
    ratio, mix, _ = cable_parameters(s, leg)
    if n == 1 and s["task"] != "jump":
        # On the one-drive chain the knee lags its flexor with a phase
        # determined by inertia, stiffness, damping and ground response.
        p = cycle(s, i, time)
        # Mirrored followers reverse the steering response of the shared
        # drive. Use a smaller differential to avoid stalling one side.
        gain = -0.20 if s["driveMotors"] < s["legs"] else 0.40
        scale = min(1.2, forward - (1 - 2 * (i % 2)) * (turn * gain))
        amp = s["amplitude"] * s["stride"] / (2 * drop(s))
        q = amp * sin(tau * p) * min(1, time * s["frequency"] * 2) * scale
        return (direct.clip(q, *leg.limits[1]),)
    x, y, z = direct.foot_path(s, leg, i, time, drop(s), forward, turn * 0.48)
    q = leg.ik(x, y if n == 3 else leg.offset, z)
    if n == 1:
        return (q[1],)
    knee_drive = (q[2] - mix * q[1]) / ratio
    return (q[0], q[1], knee_drive) if n == 3 else (q[1], knee_drive)


def drive(s, m, d, forward, turn):
    speed = s["rpm"] * pi / 30
    # Hold course when the straight-line benchmark has no steering command.
    # The proportional and rate terms use simulated chassis attitude (an
    # ideal IMU). This only changes motor targets, never base forces or pose.
    if (
        s["task"] in ("walk", "run", "travel")
        and count(s) > 1
        and not turn
        and not s["policy"]
    ):
        base = d.body("base")
        yaw = atan2(base.xmat[3], base.xmat[0])
        turn = direct.clip(-2.5 * yaw - 0.2 * base.cvel[2], -0.65, 0.65)
    for i in range(min(s["legs"], s["driveMotors"])):
        for j, angle in enumerate(target(s, i, d.time, forward, turn)):
            index = i * count(s) + j
            current = d.qpos[m.jnt_qposadr[m.actuator_trnid[index, 0]]]
            d.ctrl[index] = direct.clip(
                direct.POSITION_GAIN * (angle - current), -speed, speed
            )
