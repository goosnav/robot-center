"""Dispatch spatial positioning arms and build three-actuator contact grippers.

Pick and carry use free payloads and world-frame stations. Reach measures
position with an optional fixed proof load. All dimensions are metres.
"""

from math import acos, asin, atan2, cos, hypot, pi, sin
from xml.etree.ElementTree import Element
from xml.etree.ElementTree import SubElement as node

import mujoco as mj
import numpy as np

from .effector import tcp
from .mobile import _layout, _vec

LINK = ".11 .46 .46 1"
WRIST = ".86 .47 .14 1"
PAD = ".13 .18 .20 1"
POST = ".55 .60 .65 1"
CARGO = ".86 .62 .14 1"
# lead screw pinion radius and jaw pinion, m per radian
PINION = 0.024
GRIP = 0.012
TURN = 0.36
OPEN = 0.016
PAD_HALF = 0.003
PAD_DROP = 0.045
HALF_HEIGHT = 0.014
LIFT = 0.045


def _stations(s):
    """Goal is in the world frame, independent of any trial's achieved motion."""
    radius = s["reach"]
    x = yaw = 0.0
    y = 0.55 * radius
    target = 0.90 * radius
    if s["task"] == "carry":
        # Base turns right. The grasp point is on the outside of the turn.
        yaw = -TURN
        arc = s["distance"] / TURN
        y = 0.80 * radius
        x = (arc + y) * sin(TURN)
        target = (arc + y) * cos(TURN) - arc
    if s["task"] == "reach":
        target = s["distance"]
    return y, x, target, yaw


def _cargo_z(s):
    return s["z"] + s["height"] * 0.5 + 0.054


def _half_width(s):
    return 0.052 if s["arms"] == 2 else 0.032


def _mount_x(s, i):
    if s["arms"] == 1:
        return 0.0
    return (1 if i else -1) * (_half_width(s) + OPEN + PAD_HALF)


def _joint(parent, name, pos, axis, limits, linear=False, euler=(0, 0, 0)):
    body = node(parent, "body", name=name + "_link", pos=_vec(*pos), euler=_vec(*euler))
    node(
        body,
        "joint",
        name=name,
        axis=_vec(*axis),
        type="slide" if linear else "hinge",
        range=_vec(*limits),
        damping="1" if linear else ".015",
        armature=".02" if linear else ".00025",
    )
    return body


def _motor(s, actuator, link, scale=1, kp=50):
    joint = link.find("joint")
    name = joint.get("name")
    low, high = (float(v) / scale for v in joint.get("range").split())
    # LX-16A has 240° of position-mode travel. Preserve the starting position
    # when a reduction changes the available range at the output shaft.
    if s["motor"] == "lx16":
        fraction = min(1.0, 4 * pi / (3 * s["ratio"] * (high - low)))
        low *= fraction
        high *= fraction
        joint.set("range", _vec(low * scale, high * scale))
    torque = s["torque"]
    node(
        actuator,
        "position",
        name=name + "_servo",
        joint=name,
        kp=str(kp),
        gear=str(1 / scale),
        ctrlrange=_vec(low, high),
        kv=str(0.10 if scale == 1 else 0.014),
        forcerange=_vec(-torque, torque),
    )


def _couple(eq, joint, reference, factor):
    node(
        eq,
        "joint",
        name=joint + "_coupler",
        joint1=joint,
        joint2=reference,
        polycoef=f"0 {factor} 0 0 0",
        solref=".005 1",
        solimp=".99 .999 .001",
    )


def _arm(s, base, act, eq, prefix, sign, y, z):
    radius = s["reach"]
    t = s["section"]
    density = str(s["density"])
    x = sign * (_half_width(s) + OPEN + PAD_HALF)
    clearance = 0.5 * t + 0.008 + (LIFT if s["armType"] == "scara" else 0)
    z += clearance

    def bar(parent, name, end, rgba=LINK, start=(0, 0, 0)):
        node(
            parent,
            "geom",
            name=prefix + name,
            fromto=_vec(*start, *end),
            type="capsule",
            size=str(0.5 * t),
            density=density,
            rgba=rgba,
        )

    bar(base, "mount", (x, 0, z), PAD, (x, 0, s["height"] * 0.5))
    if s["armType"] == "scara":
        # Geared elbows keep the tool in the shared vertical plane. Opposed
        # arm elbows point outwards so their workspaces can overlap safely.
        a = -(sign or 1) * acos(y / radius)
        first = _joint(
            base, prefix + "extend", (x, 0, z), (0, 0, 1), (-1.5, 1.5), euler=(0, 0, a)
        )
        _motor(s, act, first)
        half = (0, radius * 0.5, 0)
        bar(first, "upper", half)
        second = _joint(
            first, prefix + "elbow", half, (0, 0, 1), (-3, 3), euler=(0, 0, -2 * a)
        )
        _couple(eq, prefix + "elbow", prefix + "extend", -2)
        bar(second, "lower", half)
        wrist = _joint(
            second, prefix + "wrist", half, (0, 0, 1), (-1.5, 1.5), euler=(0, 0, a)
        )
        _couple(eq, prefix + "wrist", prefix + "extend", 1)
        bar(wrist, "rail", (0, 0, 0.02), PAD)
        hand = _joint(
            wrist,
            prefix + "lift",
            (0, 0, -clearance),
            (0, 0, 1),
            (-0.01, LIFT + 0.01),
            True,
        )
        _motor(s, act, hand, PINION, 3)
        bar(hand, "plunger", (0, 0, clearance), WRIST)
    else:
        length = radius * 0.40
        pivot = _joint(base, prefix + "lift", (x, 0, z), (1, 0, 0), (-0.25, 1.2))
        _motor(s, act, pivot)
        bar(pivot, "upper", (0, length, 0))
        wrist = _joint(pivot, prefix + "wrist", (0, length, 0), (1, 0, 0), (-1.2, 0.25))
        if s["armType"] == "parallel":
            offset = max(0.02, t * 1.7)
            link = _joint(
                base, prefix + "follower", (x, 0, z - offset), (1, 0, 0), (-0.25, 1.2)
            )
            bar(link, "follower_bar", (0, length, 0))
            bar(wrist, "bridge", (0, 0, -offset), WRIST)
            node(
                eq,
                "connect",
                name=prefix + "closing_pin",
                body1=prefix + "wrist_link",
                body2=prefix + "follower_link",
                anchor=_vec(0, 0, -offset),
                solref=".005 1",
                solimp=".99 .999 .001",
            )
        else:
            _couple(eq, prefix + "wrist", prefix + "lift", -1)
        bar(wrist, "slide", (0, radius * 0.60, 0))
        hand = _joint(
            wrist,
            prefix + "extend",
            (0, y - length, -clearance),
            (0, 1, 0),
            (0.05 * radius - y + length, radius - y),
            True,
        )
        _motor(s, act, hand, PINION, 3)
        bar(hand, "carriage", (0, 0, clearance), WRIST)
    node(hand, "site", name=prefix + "tool", size=".002", pos=_vec(0, 0, -PAD_DROP))
    if s["task"] == "reach" and s["payload"]:
        node(
            hand,
            "geom",
            name=prefix + "payload",
            type="sphere",
            size=".008",
            pos=_vec(0, 0, -PAD_DROP),
            mass=str(s["payload"] / s["arms"]),
            contype="0",
            conaffinity="0",
            rgba=".95 .65 .19 1",
        )
    grip = _half_width(s) + OPEN + PAD_HALF
    reach = grip if not sign else 0.020
    node(
        hand,
        "geom",
        name=prefix + "palm",
        type="box",
        pos="0 0 0",
        size=_vec(reach + 0.006, 0.011, 0.006),
        density=density,
        rgba=WRIST,
    )
    for i, side in enumerate((sign,) if sign else (1, -1)):
        label = prefix + ("slave" if i else "grip")
        finger = _joint(
            hand,
            label,
            (0 if sign else side * grip, 0, 0),
            (-side, 0, 0),
            (-0.003, 0.024),
            True,
        )
        if i:
            _couple(eq, label, prefix + "grip", 1)
        else:
            _motor(s, act, finger, GRIP, 0.52)
        # A small return lip takes vertical load if the object starts to slip.
        for part, cx, cz, w, h in (
            ("pad", 0, -0.031, PAD_HALF, 0.031),
            ("lip", -0.004 * side, -0.064, 0.007, 0.002),
        ):
            node(
                finger,
                "geom",
                name=label + "_" + part,
                type="box",
                pos=_vec(cx, 0, cz),
                size=_vec(w, 0.020, h),
                density="850",
                friction="1.35 .003 .0003",
                solref=".005 1",
                solimp=".95 .99 .001",
                rgba=PAD,
            )


def spatial(s):
    if s["arms"] and s["armType"] == "morph":
        from . import morph_arm

        return morph_arm
    if s["armMotors"] <= 3:
        return None
    if s["armType"] == "parallel":
        from . import parallel_arm

        return parallel_arm
    from . import serial_arm

    return serial_arm


def mount_note(e):
    if e["kind"] == "vacuum":
        return "The tool center is on the cup contact plane. Vacuum stays off during positioning."
    return "The tool center lies between the pads. Jaws stay open during positioning."


def mount(s, body, tools, equality, prefix, origin):
    """Replace the probe with a wrist tool and a non-contact proof load at its TCP."""
    from .effector_geometry import attach

    e = s["effector"]
    attach(e, body, tools, equality, prefix + "tool_", origin=origin)
    point = _vec(*(np.asarray(origin) + [0, tcp(e), 0]))
    node(body, "site", name=prefix + "tool", pos=point, size=".001")
    if s["task"] == "reach" and s["payload"]:
        # This point load tests positioning effort, without claiming a grasp.
        node(
            body,
            "geom",
            name=prefix + "payload",
            type="sphere",
            size=".003",
            pos=point,
            mass=str(s["payload"] / s["arms"]),
            rgba=CARGO,
            contype="0",
            conaffinity="0",
        )


def build(body, actuator, equality, contact, world, s):
    if arm := spatial(s):
        # Keep all chassis, positioning and tool controls contiguous by type
        # even when both arms have a motorized gripper.
        tools = Element("actuator")
        arm.build(body, actuator, equality, contact, world, s, tools)
        actuator.extend(tools)
        return
    if not s["arms"]:
        return
    y, x, target, yaw = _stations(s)
    z = _cargo_z(s)
    mount = _half_width(s) + OPEN + PAD_HALF
    if s["arms"] == 2 and 2 * mount + s["section"] > s["length"]:
        # A transverse rail carries the shoulder pivots on narrow decks.
        node(
            body,
            "geom",
            name="shoulder_rail",
            type="box",
            pos=_vec(0, 0, (s["height"] + s["section"]) / 2),
            size=_vec(mount + s["section"] * 0.5, s["section"], s["section"] * 0.5),
            density=str(s["density"]),
            rgba=LINK,
        )
    for i in range(s["arms"]):
        # The common pin endpoints and SCARA's sliding sleeve are bearing
        # interfaces. All other link and payload collisions remain active.
        pairs = [("base", "lift")]
        if s["armType"] == "parallel":
            pairs.extend([("base", "follower"), ("follower", "wrist")])
        if s["armType"] == "scara":
            pairs = [("base", "extend"), ("elbow", "lift")]
        for parent, child in pairs:
            node(
                contact,
                "exclude",
                body1="base" if parent == "base" else f"arm{i}_{parent}_link",
                body2=f"arm{i}_{child}_link",
            )
        _arm(
            s,
            body,
            actuator,
            equality,
            f"arm{i}_",
            0 if s["arms"] == 1 else (1 if i else -1),
            y,
            z - s["z"] + PAD_DROP,
        )
    if s["task"] == "reach":
        for i in range(s["arms"]):
            node(
                world,
                "geom",
                name=f"reach_goal{i}",
                type="sphere",
                size=".005",
                pos=_vec(_mount_x(s, i), target, z + s["reachZ"] - 0.054),
                contype="0",
                conaffinity="0",
                rgba=CARGO,
            )
    if s["task"] not in ("pick", "carry"):
        return
    h = (z - HALF_HEIGHT) * 0.5
    for name, X, Y, a in (("source_post", 0, y, 0), ("target_post", x, target, yaw)):
        node(
            world,
            "geom",
            name=name,
            type="box",
            size=_vec(_half_width(s) - 0.014, 0.027, h),
            pos=_vec(X, Y, h),
            euler=_vec(0, 0, a),
            rgba=POST,
            solref=".005 1",
        )
    item = node(world, "body", name="payload", pos=_vec(0, y, z + 0.0002))
    node(item, "freejoint", name="payload_free")
    node(
        item,
        "geom",
        name="payload_box",
        type="box",
        mass=str(s["payload"]),
        size=_vec(_half_width(s), 0.023, HALF_HEIGHT),
        rgba=CARGO,
        solref=".005 1",
    )


def _step(t, start, end):
    x = min(1.0, max(0.0, (t - start) / (end - start)))
    return x * x * (3.0 - 2.0 * x)


def _follow(s, data, t, y):
    """Follow a circular arc with odometry feedback during lift and transfer."""
    base = data.body("base")
    angle = atan2(base.xmat[3], base.xmat[0])
    R = s["distance"] / TURN
    vmax = s["rpm"] * pi / 30
    radius, _, gauge, _ = _layout(s)
    u = max(0.0, min(1.0, (t - 0.21) / 0.49))
    a = TURN * u * u * (3 - 2 * u)
    tx = R * sin(a)
    ty = R * (cos(a) - 1)
    v = s["distance"] * 6 * u * (1 - u) / (0.49 * s["duration"])
    ex = tx - base.xpos[0]
    ey = ty - base.xpos[1]
    linear = v + 3 * (ex * cos(angle) + ey * sin(angle))
    omega = -v / R + 4 * (-a - angle)
    if s["base"] == "tracks":
        # Differential skid steering must overcome lateral friction at rest.
        omega = -v / R * 1.7 + 11 * (-a - angle)
    linear += 1.8 * min(1.0, u * u) * (y * sin(TURN + angle))

    if s["base"] == "walker":
        return max(-1.0, min(1.0, linear / 0.1)), max(-1.0, min(1.0, omega * 0.5))
    return linear / (radius * vmax), omega * gauge / (radius * vmax)


def drive(s, model, data):
    if arm := spatial(s):
        return arm.drive(s, model, data)
    t = data.time / s["duration"]
    task = s["task"]
    y, x, target, _ = _stations(s)
    lift = grip = 0.0
    pos = y
    move = (0.0, 0.0)
    r = s["reach"]
    if task in ("carry", "pick"):
        lift = min(LIFT, 0.30 * r) * (_step(t, 0.13, 0.30) - _step(t, 0.70, 0.82))
        grip = (OPEN + 0.001) * (_step(t, 0.02, 0.12) - _step(t, 0.84, 0.94))
        if task == "carry":
            move = _follow(s, data, t, y)
            base = data.body("base")
            delta = (
                (x - base.xpos[0]) * base.xmat[1]
                + (target - base.xpos[1]) * base.xmat[4]
                - y
            )
            pos += _step(t, 0.55, 0.70) * max(-0.18 * r, min(0.05 * r, delta))
        else:
            pos += (target - y) * _step(t, 0.32, 0.66)
    elif task == "reach":
        blend = _step(t, 0.08, 0.8)
        lift = min(0.39 * r, max(-0.39 * r, s["reachZ"] - 0.054)) * blend
        pos += (min(0.98 * r, max(0.46 * r, target)) - y) * blend
    for i in range(s["arms"]):
        prefix = f"arm{i}_"
        if s["armType"] == "scara":
            angle = acos(pos / r) - acos(y / r)
            extend = angle if s["arms"] == 2 and not i else -angle
            up = lift / PINION
        else:
            up = asin(lift / (0.40 * r))
            extend = (pos - y + 0.40 * r * (1 - cos(up))) / PINION
        if s.get("policy") and s["base"] == "fixed":
            # Small residual commands use gravity/load feedback from the three motors.
            a, b, c, d, e, f = s["policy"]

            def effort(key, prefix=prefix):
                return (
                    float(data.actuator(prefix + key + "_servo").force[0]) / s["torque"]
                )

            extend += 0.03 * (a + b * effort("extend"))
            up += 0.03 * (c + d * effort("lift"))
            grip *= 1 + 0.08 * (e + f * effort("grip"))
        rate = s["rpm"] * pi / 30 * 0.01
        for key, q in (("extend", extend), ("lift", up), ("grip", grip / GRIP)):
            motor = data.actuator(prefix + key + "_servo")
            lo, hi = model.actuator_ctrlrange[motor.id]
            target = max(lo, min(hi, q))
            motor.ctrl[0] += max(-rate, min(rate, target - motor.ctrl[0]))
    return move


def observe(s, model, data, state):
    t = data.time / s["duration"]
    if s["task"] not in ("pick", "carry"):
        return
    h = data.body("payload").xpos[2] - _cargo_z(s)
    state["lift"] = max(state.get("lift", 0.0), h)
    if t > 0.9:
        state["settled"] = (
            state.get("settled", 0) + 1
            if hypot(*data.body("payload").cvel[3:]) < 0.01
            else 0
        )
    if 0.3 < t < 0.7:
        state["samples"] = state.get("samples", 0) + 1
        forces = [0.0] * s["arms"]
        wrench = np.empty(6)
        bid = model.geom("payload_box").id
        for i, (a, b) in enumerate(data.contact.geom):
            if bid == a or bid == b:
                name = model.geom(b if bid == a else a).name
                if name.startswith("arm"):
                    mj.mj_contactForce(model, data, i, wrench)
                    if name.endswith(("_lip", "_pad")):
                        forces[int(name[3])] += float(wrench[0])
        state["gripPeak"] = max(max(forces), state.get("gripPeak", 0.0))
        if h > 0.010 and min(forces) > 0.01:
            state["held"] = state.get("held", 0) + 1
            if hypot(*data.body("base").cvel[3:5]) > 0.01:
                state["transport"] = state.get("transport", 0) + 1


def result(s, model, data, state):
    if arm := spatial(s):
        return arm.result(s, model, data, state)
    _, x, y, a = _stations(s)
    if s["task"] == "reach":
        error = max(
            hypot(*(data.site(f"arm{i}_tool").xpos - data.geom(f"reach_goal{i}").xpos))
            for i in range(s["arms"])
        )
        return {
            "success": error < 0.005,
            "reason": "" if error < 0.005 else "Tool outside target",
            "error": float(error),
        }
    item = data.body("payload")
    base = data.body("base")
    error = hypot(item.xpos[0] - x, item.xpos[1] - y)
    angle = atan2(base.xmat[3], base.xmat[0])
    samples = max(1, state.get("samples", 0))
    shared = state.get("held", 0) / samples
    moving = state.get("transport", 0) / samples
    target = model.geom("target_post").id
    payload = model.geom("payload_box").id
    placed = any(
        (i == target and j == payload) or (i == payload and j == target)
        for i, j in data.contact.geom
    )
    released = all(data.joint(f"arm{i}_grip").qpos[0] < 0.005 for i in range(s["arms"]))
    released = released and not any(
        payload in (i, j)
        and model.geom(j if i == payload else i).name.startswith("arm")
        for i, j in data.contact.geom
    )
    stable = state.get("settled", 0) >= 5
    reason = ""
    if shared < 0.85:
        reason = "Grasp lost during transfer"
    elif s["task"] == "carry" and (
        moving < 0.65 or abs(angle - a) > 0.14 or base.xpos[0] < 0.85 * s["distance"]
    ):
        reason = "Carry did not follow the moving turn"
    elif not (placed and released and stable and error < 0.017 and item.xmat[8] > 0.96):
        reason = "Payload missed the destination"
    return {
        "success": not reason,
        "reason": reason,
        "lift": float(state.get("lift", 0.0)),
        "error": error,
        "shared": shared,
        "moving": moving,
        "yaw": angle,
        "gripPeak": state.get("gripPeak", 0.0),
        "released": bool(released),
        "placed": bool(placed and stable),
    }
