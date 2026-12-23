"""Six universal–prismatic–spherical branches driving one spatial tool.

The first spherical bearing is a three-axis wrist in the URDF tree. The other
five are physical point closures to that same tool plate. All actuators are
on the prismatic joints. No hidden joints or forces carry the plate.
"""

from dataclasses import dataclass
from math import pi
from xml.etree.ElementTree import SubElement as node

import numpy as np
from scipy.spatial.transform import Rotation

from .effector import tcp
from .manipulator import mount
from .mobile import _vec

PINION = 0.016
NOSE_END = 0.114 + 0.017 / 2
ANGLE_LIMIT = 0.95
DARK = ".18 .235 .3 1"
TEAL = ".055 .44 .48 1"
ALLOY = ".62 .71 .74 1"
STEEL = ".30 .39 .46 1"
BRASS = ".9 .50 .13 1"
LOAD = ".95 .65 .19 1"
Z = np.array([0.0, 0.0, 1.0])
Y = np.array([0.0, 1.0, 0.0])


@dataclass(frozen=True)
class Stewart:
    """Plate geometry in chassis coordinates, with local +Y along the tool."""

    mount: np.ndarray
    sockets: np.ndarray
    home: np.ndarray
    joints: np.ndarray
    tool: np.ndarray
    length: np.ndarray
    basis: np.ndarray
    stop: float
    radius: float
    flange: float
    scale: float

    @classmethod
    def layout(cls, s, index):
        reach = s["reach"]
        x = 0.0 if s["arms"] == 1 else (-1 if index == 0 else 1) * 0.30 * s["length"]
        mount = np.array([x, -0.255 * reach, s["height"] / 2 + 0.435 * reach])
        home = mount + 0.65 * reach * Y
        radius = reach * (0.17 + 0.16 * s["armShape"])
        flange = 0.70 * radius
        # Staggering paired anchors gives opposing torques about the tool axis.
        pairs = np.repeat(np.arange(3) * 120.0, 2)
        side = np.tile([-1.0, 1.0], 3)

        def ring(r, offset):
            angles = np.radians(pairs + side * offset)
            return r * np.stack([np.cos(angles), np.zeros(6), np.sin(angles)], axis=1)

        sockets = mount + ring(radius, 13)
        joints = ring(flange, 44)
        delta = home + joints - sockets
        length = np.linalg.norm(delta, axis=1)
        ez = delta / length[:, None]
        ex = np.cross(ez, Z)
        ex /= np.linalg.norm(ex, axis=1)[:, None]
        basis = np.stack([ex, np.cross(ez, ex), ez], axis=2)
        stop = 0.16 * reach
        if s["motor"] == "lx16":
            stop = min(stop, 2 * pi / 3 * PINION / s["ratio"])
        tool = (
            NOSE_END * reach + tcp(s["effector"])
            if s.get("effector")
            else 0.145 * reach
        )
        return cls(
            mount,
            sockets,
            home,
            joints,
            tool * Y,
            length,
            basis,
            stop,
            radius,
            flange,
            reach,
        )

    def goal(self, s):
        return np.array(
            [self.mount[0], s["distance"], s["height"] / 2 + s["reachZ"]]
        ) + s.get("conditions", {}).get("targetOffset", 0)

    def inverse(self, center, rotation):
        delta = center + self.joints @ rotation.T - self.sockets
        return np.linalg.norm(delta, axis=1) - self.length

    def travel(self, center, rotation, directions):
        """Distance along each unit ray to its first slide stop at fixed attitude."""
        v = center + self.joints @ rotation.T - self.sockets
        b = directions @ v.T
        c = np.sum(v * v, axis=1)
        # ||v_i + t u||² = (L_i ± stop)². The inner sphere blocks only
        # inward motion. Select the first intersection over all six rods.
        inner = b * b - c + (self.length - self.stop) ** 2
        outer = b * b - c + (self.length + self.stop) ** 2
        near = np.where(
            (b < 0) & (inner > 0), -b - np.sqrt(np.maximum(inner, 0)), np.inf
        )
        far = -b + np.sqrt(np.maximum(outer, 0))
        return np.maximum(np.minimum(near, far).min(axis=-1), 0.0)

    def target(self, s):
        # Keep the desired world point independent of the actuator travel.
        if s["task"] != "reach":
            return np.zeros(6)
        offset = self.goal(s) - self.tool - self.home
        size = np.linalg.norm(offset)
        if size < 1e-10:
            return np.zeros(6)
        ray = offset / size
        return self.inverse(
            self.home + ray * min(size, self.travel(self.home, np.eye(3), ray)),
            np.eye(3),
        )


def _quat(matrix):
    return _vec(*Rotation.from_matrix(matrix).as_quat(scalar_first=True))


def _visual(body, name, kind, size, pos, color, **kwargs):
    return node(
        body,
        "geom",
        name=name,
        type=kind,
        size=_vec(*size),
        pos=_vec(*pos),
        rgba=color,
        **kwargs,
    )


def _disk(parent, name, center, r, h, tint, density):
    _visual(
        parent,
        name,
        "cylinder",
        (r, h / 2),
        center,
        tint,
        euler=_vec(pi / 2, 0, 0),
        density=str(density),
    )


def _fastener(body, name, pos, axis, t):
    # Bolt heads mark the mounting pattern. Hardware mass is a separate allowance.
    _visual(
        body,
        name,
        "cylinder",
        (0.44 * t, 0.20 * t),
        pos + axis * 0.20 * t,
        ALLOY,
        zaxis=_vec(*axis),
        mass="0",
        contype="0",
        conaffinity="0",
    )


def _base(body, p, g, s, t):
    # A cantilevered foot extends inboard to meet a narrow deck. The motor
    # allowance is stationary, included in the chassis mass.
    if -0.5 * s["width"] > g.mount[1] + 0.06 * g.scale:
        raise ValueError(
            "Increase the chassis width to support the parallel arm pedestal"
        )
    material = s["density"]
    seat = g.mount - 0.066 * g.scale * Y
    _disk(
        body,
        p + "backplate",
        seat,
        g.radius + 1.2 * t,
        0.036 * g.scale,
        STEEL,
        material,
    )
    _disk(
        body,
        p + "drive_hub",
        seat - 0.037 * g.scale * Y,
        0.58 * g.radius,
        0.038 * g.scale,
        DARK,
        material,
    )
    _disk(
        body,
        p + "center_cap",
        seat + 0.019 * g.scale * Y,
        0.35 * g.radius,
        0.008 * g.scale,
        TEAL,
        material,
    )
    z = s["height"] / 2
    tall = seat[2] - z
    for side in [-1, 1]:
        _visual(
            body,
            p + ("left" if side < 0 else "right") + "_pedestal",
            "box",
            (t, 0.04 * g.scale, tall / 2),
            [seat[0] + side * 0.53 * g.radius, seat[1] - 0.035 * g.scale, z + tall / 2],
            DARK,
            density=str(material),
        )
    rear = seat[1] - 0.12 * g.scale
    front = max(seat[1] + 0.05 * g.scale, -0.5 * s["width"] + 0.12 * g.scale)
    _visual(
        body,
        p + "saddle",
        "box",
        (0.84 * g.radius, (front - rear) * 0.5, t * 0.45),
        [seat[0], (front + rear) * 0.5, z + t * 0.45],
        TEAL,
        density=str(material),
    )
    for side, sign in (("left", -1), ("right", 1)):
        anchor = np.array(
            [seat[0] + sign * 0.55 * g.radius, front - 0.034 * g.scale, z + 0.90 * t]
        )
        _fastener(body, p + side + "_fastener", anchor, Z, t)
    for j, a in enumerate(g.sockets):
        _disk(
            body,
            p + f"strut{j + 1}_socket",
            a - 0.025 * g.scale * Y,
            t,
            0.052 * g.scale,
            DARK,
            material,
        )


def _strut(s, p, j, g, t, base, actuator, contact):
    key = p + f"strut{j + 1}_"
    barrel = node(
        base,
        "body",
        name=key + "barrel",
        pos=_vec(*g.sockets[j]),
        quat=_quat(g.basis[j]),
    )
    # A universal joint at the base, aligned with the reference strut axis.
    for axis, name in [("1 0 0", "pitch"), ("0 1 0", "yaw")]:
        node(
            barrel,
            "joint",
            name=key + name,
            axis=axis,
            range=_vec(-ANGLE_LIMIT, ANGLE_LIMIT),
            damping=".001",
            armature=".000008",
        )
    node(contact, "exclude", body1="base", body2=key + "barrel")
    L = g.length[j]
    mat = s["density"]
    _visual(barrel, key + "trunnion", "sphere", (t,), Z * 0, ALLOY, density=str(mat))
    _visual(
        barrel,
        key + "tube",
        "cylinder",
        (0.83 * t, 0.22 * L),
        Z * 0.27 * L,
        TEAL if j % 2 == 0 else STEEL,
        density=str(mat),
    )
    _visual(
        barrel,
        key + "collar",
        "cylinder",
        (0.97 * t, 0.032 * L),
        Z * 0.51 * L,
        BRASS,
        density=str(mat),
    )
    _visual(
        barrel,
        key + "gland",
        "cylinder",
        (0.65 * t, 0.018 * L),
        Z * 0.558 * L,
        DARK,
        density=str(mat),
    )
    # The sleeve and telescoping rack overlap in their own bearing bore.
    rod = node(barrel, "body", name=key + "rod", pos=_vec(0, 0, L))
    # Reflected motor inertia estimate: J / r² = 3.07e-5 / .016² kg.
    node(
        rod,
        "joint",
        name=key + "stroke",
        type="slide",
        axis="0 0 1",
        range=_vec(-g.stop, g.stop),
        armature=".12",
        damping="1.5",
    )
    _visual(
        rod,
        key + "rack",
        "cylinder",
        (0.415 * t, 0.35 * L),
        Z * (-0.35 * L),
        ALLOY,
        density=str(mat),
    )
    _visual(rod, key + "ball", "sphere", (0.94 * t,), Z * 0, DARK, density=str(mat))
    node(
        actuator,
        "position",
        joint=key + "stroke",
        name=key + "servo",
        gear=str(1 / PINION),
        kp="4.6",
        kv=".018",
        ctrlrange=_vec(-g.stop / PINION, g.stop / PINION),
        forcerange=_vec(-s["torque"], s["torque"]),
    )
    return rod


def _flange(body, p, g, t, s, tools, equality):
    # The body origin is the centre of the first ball joint, so export
    # requires no virtual chassis-to-plate translation.
    plate = node(body, "body", name=p + "flange", quat=_quat(g.basis[0].T))
    for key, axis in zip("xyz", np.eye(3)):
        node(
            plate,
            "joint",
            name=p + "bearing_" + key,
            axis=_vec(*axis),
            damping=".0004",
            armature=".00001",
        )
    c = -g.joints[0]
    mat = s["density"]
    # Axial station, radius and thickness of each concentric tool feature.
    for name, station, radius, depth, color in (
        ("platform", 0.043, g.flange + t, 0.025, TEAL),
        ("face", 0.063, 0.84 * g.flange, 0.015, DARK),
        ("spindle", 0.088, 0.45 * g.flange, 0.035, ALLOY),
        ("nose", 0.114, 0.33 * g.flange, 0.017, BRASS),
        ("tool_probe", 0.134, 0.13 * g.flange, 0.022, STEEL),
    ):
        if name == "nose" and s["effector"]:
            name = "wrist_adapter"
            radius = s["effector"]["flange"] / 2
        if name == "tool_probe" and s["effector"]:
            continue
        _disk(
            plate,
            p + name,
            c + Y * station * g.scale,
            radius,
            depth * g.scale,
            color,
            mat,
        )

    for j, a in enumerate(g.joints):
        _fastener(
            plate,
            p + f"strut{j + 1}_fastener",
            c + 0.645 * a + 0.0705 * g.scale * Y,
            Y,
            t,
        )
        _disk(
            plate,
            p + f"strut{j + 1}_clevis",
            c + a + 0.022 * g.scale * Y,
            0.87 * t,
            0.04 * g.scale,
            ALLOY,
            mat,
        )
    if s["effector"]:
        mount(s, plate, tools, equality, p, c + Y * NOSE_END * g.scale)
        return plate
    node(plate, "site", name=p + "tool", pos=_vec(*(c + g.tool)), size=".001")
    if s["task"] == "reach" and s["payload"]:
        _visual(
            plate,
            p + "payload",
            "box",
            (0.014, 0.009, 0.014),
            c + g.tool + Y * 0.009,
            LOAD,
            mass=str(s["payload"] / s["arms"]),
        )
    return plate


def build(body, actuator, equality, contact, world, s, tools):
    count = s["arms"]
    s["_stewart"] = []
    for i in range(count):
        p = f"arm{i}_"
        g = Stewart.layout(s, i)
        t = max(s["section"] * 0.58, g.scale * 0.027)
        if 2 * t > 0.35 * g.radius:
            raise ValueError(
                "Increase parallel arm length or anchor radius to separate the strut bearings"
            )
        if count == 2 and 0.3 * s["length"] < g.radius + 1.2 * t:
            raise ValueError(
                "Increase chassis length for the two parallel arm mounting flanges"
            )
        _base(body, p, g, s, t)
        rods = [_strut(s, p, j, g, t, body, actuator, contact) for j in range(6)]
        plate = _flange(rods[0], p, g, t, s, tools, equality)
        for j, rod in enumerate(rods[1:], start=2):
            node(
                equality,
                "connect",
                name=p + f"strut{j}_closure",
                body1=rod.get("name"),
                body2=plate.get("name"),
                anchor="0 0 0",
                solref=".0045 1",
                solimp=".995 .999 .001",
            )
            node(contact, "exclude", body1=rod.get("name"), body2=plate.get("name"))
        if s["task"] == "reach":
            _visual(
                world,
                f"reach_goal{i}",
                "sphere",
                (0.0045,),
                g.goal(s) + Z * s["z"],
                LOAD,
                contype="0",
                conaffinity="0",
            )
        s["_stewart"].append((g, g.target(s) / PINION))


def drive(s, model, data):
    t = min(1.0, max(0.0, data.time / (s["duration"] * 0.72)))
    u = t * t * (3 - 2 * t)
    first = s["driveMotors"]
    for i, (_, command) in enumerate(s["_stewart"]):
        axes = slice(first + 6 * i, first + 6 * i + 6)
        demand = u * command
        if s["policy"] and s["base"] == "fixed":
            # One bounded load compensation gain per rack, sharing the same
            # normalized motor torque signal across both arms.
            gain = np.asarray(s["policy"])
            demand = demand + 0.02 * np.tanh(
                gain * data.actuator_force[axes] / s["torque"]
            )
            demand = np.clip(demand, *model.actuator_ctrlrange[axes].T)
        data.ctrl[axes] = demand
    return 0.0, 0.0


def result(s, model, data, state):
    error = max(
        float(
            np.linalg.norm(
                data.site(f"arm{i}_tool").xpos - data.geom(f"reach_goal{i}").xpos
            )
        )
        for i in range(s["arms"])
    )
    return {
        "success": error < 0.005,
        "reason": "" if error < 0.005 else "Tool outside target",
        "error": error,
    }
