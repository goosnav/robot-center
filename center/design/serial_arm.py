"""Four to six independently driven serial axes with a rigid instrument tip."""

from math import dist, pi
from xml.etree.ElementTree import SubElement as node

import numpy as np

from .manipulator import _joint, _motor, mount
from .mobile import _vec
from .serial_math import Chain
from .spec import component

INK = ".12 .18 .22 1"
STEEL = ".70 .77 .80 1"
TEAL = ".07 .44 .46 1"
AMBER = ".92 .49 .11 1"
KP = 42.0


def _assembly(s, arm, body, actuator, motor_mass, tools, equality):
    """Use separate masses for drive housings, structural sections and the load."""
    prefix = arm.prefix
    t = max(s["section"], 0.009)
    x = arm.x
    riser = arm.mount[2] - arm.deck - 0.010
    X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)

    def part(parent, name, shape, size, pos, color, axis=Z, mass=None):
        # The lightweight markings and bearing trims do not affect contacts or inertia.
        options = (
            {"density": str(s["density"])} if mass is None else {"mass": str(mass)}
        )
        if mass == 0:
            options.update(contype="0", conaffinity="0")
        node(
            parent,
            "geom",
            name=prefix + name,
            type=shape,
            size=_vec(*size),
            pos=_vec(*pos),
            zaxis=_vec(*axis),
            rgba=color,
            **options,
        )

    def joint(parent, index, pos, axis, radius, half):
        key = arm.keys[index]
        link = _joint(
            parent,
            prefix + key,
            pos,
            axis,
            arm.stops[index],
            euler=np.array(axis) * arm.home[index],
        )
        _motor(s, actuator, link, kp=KP)
        # _motor may shorten travel to keep within physical servo limits.
        arm.stops[index] = np.fromstring(link.find("joint").get("range"), sep=" ")
        part(
            link,
            key + "_motor",
            "cylinder",
            (radius, half),
            (0, 0, 0),
            INK,
            axis,
            motor_mass,
        )
        return link

    def bearing(parent, key, r, half):
        for side, sign in (("left", -1), ("right", 1)):
            name = f"{key}_{side}"
            part(
                parent,
                name + "_ring",
                "cylinder",
                (r * 0.83, 0.0013),
                (sign * (half + 0.0013), 0, 0),
                STEEL,
                X,
                0,
            )
            part(
                parent,
                name + "_lock",
                "cylinder",
                (r * 0.48, 0.001),
                (sign * (half + 0.0036), 0, 0),
                AMBER,
                X,
                0,
            )

    def beam(parent, key, length, r, end, scale):
        # Box-section spine and visible flanges between the bearing seats.
        span = max(0.001, (length - r - end) / 2)
        center = (length + r - end) / 2
        half = t * scale
        part(
            parent, key, "box", (half * 0.75, span + 0.002, half), (0, center, 0), TEAL
        )
        for side, sign in (("left", -1), ("right", 1)):
            part(
                parent,
                f"{key}_{side}_rail",
                "box",
                (half * 0.14, span, half * 0.59),
                (sign * 0.89 * half, center, 0),
                STEEL,
            )
            part(
                parent,
                f"{key}_{side}_strip",
                "box",
                (0.00045, 0.71 * span, half * 0.21),
                (sign * (1.03 * half + 0.00045), center, 0),
                INK,
                mass=0,
            )

    # Bolt flange, rotating turntable and the fork supporting the shoulder.
    part(body, "flange", "cylinder", (2.5 * t, 0.003), (x, 0, arm.deck + 0.003), STEEL)
    yaw = joint(body, 0, (x, 0, arm.deck + 0.010), Z, 2.05 * t, 0.004)
    part(yaw, "turntable", "cylinder", (1.94 * t, 0.002), (0, 0, 0.006), AMBER)
    for side, sign in (("left", -1), ("right", 1)):
        part(
            yaw,
            side + "_cheek",
            "box",
            (0.22 * t, 1.01 * t, (riser - 0.008) * 0.5),
            (sign * 1.34 * t, 0, (riser + 0.008) * 0.5),
            TEAL,
        )
    upper = joint(yaw, 1, (0, 0, riser), X, 1.38 * t, 1.12 * t)
    bearing(upper, "shoulder", 1.38 * t, 1.56 * t)
    beam(upper, "upper", arm.a, 1.38 * t, 1.21 * t, 0.93)
    fore = joint(upper, 2, (0, arm.a, 0), X, 1.21 * t, 1.28 * t)
    bearing(fore, "elbow", 1.21 * t, 1.28 * t)
    beam(fore, "forearm", arm.b, 1.21 * t, 0.92 * t, 0.78)
    pitch = joint(fore, 3, (0, arm.b, 0), X, 0.92 * t, 1.02 * t)
    bearing(pitch, "pitch", 0.92 * t, 1.02 * t)
    wrist = pitch
    if arm.n == 6:
        part(
            wrist,
            "wrist_fork",
            "box",
            (0.53 * t, arm.c * 0.5, 0.44 * t),
            (0, arm.c * 0.5, 0),
            TEAL,
        )
        wrist = joint(pitch, 4, (0, arm.c, 0), Z, 0.74 * t, 0.74 * t)
        part(
            wrist,
            "swivel_ring",
            "cylinder",
            (0.54 * t, 0.001),
            (0, 0, 0.74 * t + 0.001),
            AMBER,
            Z,
            0,
        )

    offset = 0.74 * t if arm.n == 6 else 0.92 * t
    spindle = 0.48 * arm.flange
    tool = wrist
    if arm.n >= 5:
        tool = joint(wrist, arm.n - 1, (0, spindle, 0), Y, 0.71 * t, 0.18 * arm.flange)
    else:
        part(
            tool,
            "sleeve",
            "cylinder",
            (0.71 * t, 0.18 * arm.flange),
            (0, spindle, 0),
            INK,
            Y,
        )
    part(
        wrist,
        "collar",
        "cylinder",
        (0.64 * t, max(0.001, (spindle - offset) * 0.5)),
        (0, (spindle + offset) * 0.5, 0),
        STEEL,
        Y,
    )
    tip = arm.flange - spindle if arm.n >= 5 else arm.flange
    plate = min(0.004, 0.2 * arm.flange) if s["effector"] else 0.0
    shaft_half = 0.17 * arm.flange - plate / 2
    part(
        tool,
        "instrument",
        "cylinder",
        (0.43 * t, shaft_half),
        (0, tip - plate - shaft_half, 0),
        STEEL,
        Y,
    )
    part(
        tool,
        "index",
        "box",
        (0.16 * t, 0.17 * arm.flange, 0.105 * t),
        (0, tip - 0.52 * arm.flange, 0.77 * t),
        AMBER,
        mass=0,
    )
    if s["effector"]:
        part(
            tool,
            "wrist_adapter",
            "cylinder",
            (s["effector"]["flange"] / 2, plate / 2),
            (0, tip - plate / 2, 0),
            STEEL,
            Y,
        )
        mount(s, tool, tools, equality, prefix, (0, tip, 0))
        return
    part(tool, "probe", "cylinder", (0.50 * t, 0.0016), (0, tip - 0.0016, 0), AMBER, Y)
    node(tool, "site", name=prefix + "tool", pos=_vec(0, tip, 0), size=".001")
    if s["task"] == "reach" and s["payload"]:
        part(
            tool,
            "payload",
            "box",
            (0.008, 0.006, 0.008),
            (0, tip + 0.006, 0),
            AMBER,
            mass=s["payload"] / s["arms"],
        )


def build(body, actuator, equality, contact, world, s, tools):
    motor_mass = component(s, "motor")["kg"] * s["conditions"]["massScale"]
    chassis = body.find("geom[@name='chassis']")
    chassis.set(
        "mass",
        str(float(chassis.get("mass")) - motor_mass * s["arms"] * s["armMotors"]),
    )
    targets = []
    for index in range(s["arms"]):
        arm = Chain(s, index)
        _assembly(s, arm, body, actuator, motor_mass, tools, equality)
        if s["task"] == "reach":
            node(
                world,
                "geom",
                name=f"reach_goal{index}",
                type="sphere",
                size=".005",
                pos=_vec(*(arm.goal + [0, 0, s["z"]])),
                contype="0",
                conaffinity="0",
                rgba=".92 .49 .11 .42",
            )
            targets.extend(arm.trajectory())
        else:
            targets.extend(np.zeros(arm.n))
    s["_serial_targets"] = np.array(targets)


def drive(s, model, data):
    # The drive motors precede the arm actuators. Look up generalized velocity
    # addresses so a floating chassis or passive suspension cannot shift a command.
    slots = slice(s["driveMotors"], model.nu - s["toolMotors"])
    dofs = model.jnt_dofadr[model.actuator_trnid[slots, 0]]
    t = min(1.0, max(0.0, (data.time / s["duration"] - 0.04) / 0.76))
    blend = t**3 * (10 - 15 * t + 6 * t * t)
    demand = blend * s["_serial_targets"] + data.qfrc_bias[dofs] / KP
    if s["policy"] and s["base"] == "fixed":
        a, b, c, d, e, f = s["policy"]
        load = data.actuator_force[slots] / s["torque"]
        demand += 0.02 * np.tanh(
            a
            + b * t
            + c * t * t
            + (d + e * t) * load
            + f * data.actuator_velocity[slots]
        )
    low, high = model.actuator_ctrlrange[slots].T
    rate = 0.01 * s["rpm"] * pi / 30
    ctrl = data.ctrl[slots]
    ctrl += np.clip(np.clip(demand, low, high) - ctrl, -rate, rate)
    return 0.0, 0.0


def result(s, model, data, state):
    error = max(
        dist(data.site(f"arm{i}_tool").xpos, data.geom(f"reach_goal{i}").xpos)
        for i in range(s["arms"])
    )
    return {
        "success": error < 0.005,
        "reason": "" if error < 0.005 else "Tool outside target",
        "error": error,
    }
