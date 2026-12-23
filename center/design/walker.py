"""Planar walking mechanisms for the concept designer, in SI and radians.

The chassis and every link are free to respond to contact. Connections shared
between legs represent ideal transmissions with a single torque-limited drive.
"""

import math
from xml.etree import ElementTree as ET

import numpy as np

from .linkage import synthesize

ORANGE = ".86 .47 .14 1"
TEAL = ".09 .44 .46 1"
STEEL = ".34 .46 .55 1"
SHOE = ".14 .21 .26 1"
PIN = ".77 .8 .78 1"
COMPOUND = ("fourbar", "klann", "jansen", "novel")


def tag(parent, element, **attrs):
    return ET.SubElement(
        parent,
        element,
        {
            k: " ".join(f"{x:.10g}" for x in v)
            if isinstance(v, (tuple, list, np.ndarray))
            else str(v)
            for k, v in attrs.items()
        },
    )


def _pitch(s):
    """Hip pitch leaves room between adjacent feet at opposite crank extremes."""
    return max(
        s["length"] * 0.72 / max(1, s["legs"] // 2 - 1),
        2.4 * s["crank"] + 3 * s["section"],
    )


def _phase(s, i):
    if s["task"] == "jump":
        return math.pi
    row, side = divmod(i, 2)
    return row * math.pi + side * (math.pi + s["phase"])


def articulated(s):
    if s["linkage"] == "morph":
        from . import morph_leg

        return morph_leg
    if s["linkage"] == "spider":
        from . import spider

        return spider
    if s["linkage"] == "rrr":
        from . import direct

        return direct
    if s["linkage"] == "fivebar":
        from . import fivebar

        return fivebar


def height(s):
    if mechanism := articulated(s):
        return mechanism.height(s)
    drop = s["lower"] + s["crank"]
    if s["linkage"] == "serial":
        drop += s["upper"]
    if s["task"] == "jump":
        if s["linkage"] in COMPOUND:
            _, output = synthesize(s, math.pi)
            drop -= output[0, 1] - np.min(output[1:, 1])
        else:
            drop -= 2 * s["crank"]
    if drop <= s["height"] * 0.5:
        raise ValueError("Increase ground clearance or shorten the crank.")
    return drop + s["section"] * 0.85 + 0.001


def _vec(p, y):
    return (p[0], y, p[1])


class Leg:
    """Body positions and anchors are defined in one shared reference pose."""

    def __init__(self, base, equality, s, i):
        self.s, self.eq, self.i = s, equality, i
        self.prefix = f"leg{i + 1}_"
        self.sign = 1 if i % 2 == 0 else -1
        self.x = _pitch(s) * ((s["legs"] // 2 - 1) * 0.5 - i // 2)
        layers = (
            0
            if s["linkage"] in COMPOUND
            or _pitch(s) > s["upper"] + 2 * s["crank"] + s["section"]
            else (i // 2) % 2
        )
        self.y = self.sign * (s["width"] * 0.5 + s["section"] * (0.9 + 2.3 * layers))
        self.t = s["section"]
        # Keep the separately stacked rods just clear of the neighboring
        # layer. Each planar module uses the same stack for the entire cycle.
        self.lane_pitch = self.t + 0.0005 if s["linkage"] in COMPOUND else self.t * 1.15
        self.root = base
        self.origins = {base: np.array([-self.x, -self.y, 0.0])}

    def _pin(self, body, name, start, dy):
        # Joint pins symbolize bearings already included in the hardware
        # allowance. Contact with their own bearing would overconstrain the pin.
        if abs(dy) > 1e-6:
            tag(
                body,
                "geom",
                name=self.prefix + name + "_axle",
                type="cylinder",
                fromto=[*start, *(start + [0, dy, 0])],
                size=0.31 * self.t,
                rgba=PIN,
                mass=0,
                contype=0,
                conaffinity=0,
            )

    def hinge(self, parent, name, p, lane):
        loc = np.array(_vec(p, self.sign * lane * self.lane_pitch))
        body = tag(
            parent,
            "body",
            name=self.prefix + name + "_link",
            pos=loc - self.origins[parent],
        )
        self.origins[body] = loc
        if name not in ("guide", "carriage", "extension"):
            offset = self.origins[parent][1] - loc[1]
            if parent is self.root:
                offset += self.sign * self.s["width"] * 0.5
            self._pin(body, name, np.zeros(3), offset)

        tag(
            body,
            "joint",
            name=self.prefix + name,
            axis=(0, 1, 0),
            armature=0.0003 if name == "hip" else 0.000008,
            damping=0.0004,
        )
        return body

    def bar(self, body, name, to, tint=TEAL):
        origin = self.origins[body]
        end = np.array(_vec(to, origin[1])) - origin
        tag(
            body,
            "geom",
            type="capsule",
            name=self.prefix + name,
            fromto=[0, 0, 0, *end],
            size=self.t * 0.5,
            density=self.s["density"],
            rgba=tint,
        )

    def couple(self, joint1, joint2, ratio=1):
        tag(
            self.eq,
            "joint",
            name=self.prefix + joint1 + "_transmission",
            joint1=self.prefix + joint1,
            joint2=joint2,
            polycoef=(0, ratio, 0, 0, 0),
            solref=".005 1",
            solimp=".99 .999 .001",
        )

    def close(self, body, other, p):
        origin = self.origins[body]
        anchor = np.array(_vec(p, origin[1])) - origin
        self._pin(
            body,
            other.get("name").removeprefix(self.prefix),
            anchor,
            self.origins[other][1] - origin[1],
        )
        tag(
            self.eq,
            "connect",
            name=other.get("name") + "_pin",
            body1=body.get("name"),
            body2=other.get("name"),
            anchor=anchor,
            solref=".005 1",
            solimp=".99 .999 .001",
        )

    def sole(self, body, p):
        s = self.s
        origin = self.origins[body]
        pos = np.array(_vec(p, origin[1])) - origin
        half_height = self.t * 0.425
        pos[2] -= half_height
        if s["legs"] == 2:
            # Stagger the inboard toes so each foot can support the COM on its
            # own. Clear both cranks over their complete relative sweep.
            spacing = 2 * s["crank"] + 1.7 * self.t
            end = spacing * (0.5 if self.i else 1.5)
            toe = abs(origin[1] + self.y) + s["width"] * 0.155
            for j, dx in enumerate([-end, end]):
                tag(
                    body,
                    "geom",
                    name=self.prefix + ["heel", "toe"][j],
                    type="box",
                    size=(0.72 * self.t, toe / 2, half_height),
                    pos=pos + [dx, -self.sign * toe / 2, 0],
                    density=s["density"],
                    rgba=SHOE,
                )
            half_length = end
            half_width = self.t * 0.5
            pos[2] += half_height * 0.25
        else:
            half_length = max(
                self.t, min(0.32 * _pitch(s), 0.47 * (_pitch(s) - 2 * s["crank"]))
            )
            half_width = 1.2 * self.t
            pos[1] -= self.sign * (half_width - self.t * 0.5)
        tag(
            body,
            "geom",
            name=self.prefix + "sole",
            type="box",
            size=(half_length, half_width, half_height),
            pos=pos,
            density=s["density"],
            rgba=SHOE,
            friction=".93 .003 .0001",
        )

    def compound(self, phi):
        """Generate a connected linkage, with a passive XZ carriage at the output."""
        s = self.s
        links, output = synthesize(s, phi)
        bodies = []
        for k, link in enumerate(links):
            parent = self.root if link.parent < 0 else bodies[link.parent]
            name = ("hip", "knee", "rocker")[k] if k < 3 else "pivot" + str(k)
            limb = self.hinge(parent, name, link.start[0], k)
            bodies.append(limb)
            self.bar(
                limb,
                "crank" if not k else "rod" + str(k),
                link.end[0],
                ORANGE if not k else TEAL if k % 2 else STEEL,
            )
            if k and k % 2 == 0:
                self.close(bodies[-2], limb, link.end[0])
        # An unpowered cross-slide lets the terminal coupler place the foot
        # without pitching the sole. Both coordinates are solved by contact and
        # the pin constraint. There are no commanded Cartesian coordinates.
        p = output[0]
        x = (p[0], 0.0)
        x0, x1 = output[:, 0].min() - self.t, output[:, 0].max() + self.t
        # Grounded horizontal guide and a vertical guide on the carriage.
        guide_y = self.y + self.sign * len(links) * self.lane_pitch
        tag(
            self.root,
            "geom",
            name=self.prefix + "rail",
            type="box",
            size=((x1 - x0) * 0.5, 0.25 * self.t, 0.25 * self.t),
            rgba=STEEL,
            density=s["density"],
            pos=(self.x + (x0 + x1) * 0.5, guide_y, 0),
        )
        for name, dx in [("front", x1), ("rear", x0)]:
            self._pin(
                self.root,
                name,
                np.array([self.x + dx, guide_y, 0]),
                self.sign * s["width"] * 0.5 - guide_y,
            )

        guide = self.hinge(self.root, "guide", x, len(links))
        guide.find("joint").attrib.update(type="slide", axis="1 0 0")
        z0, z1 = (
            min(0, output[:, 1].min()) - self.t,
            max(0, output[:, 1].max()) + self.t,
        )
        tag(
            guide,
            "geom",
            name=self.prefix + "bearing",
            type="box",
            size=(0.48 * self.t, self.t * 0.47, (z1 - z0) * 0.5),
            pos=(0, 0, (z0 + z1) * 0.5),
            density=s["density"],
            rgba=PIN,
        )
        slide = self.hinge(guide, "carriage", p, len(links) + 1)
        slide.find("joint").attrib.update(type="slide", axis="0 0 1")
        self.close(bodies[-2], slide, p)
        shoe = p - [
            np.mean(output[1:-1, 0]),
            s["lower"] + s["crank"] + np.min(output[1:, 1]),
        ]

        self.bar(slide, "shank", shoe)
        self.sole(slide, shoe)

    def build(self):
        s = self.s
        phi = _phase(s, self.i)
        if s["linkage"] in COMPOUND:
            self.compound(phi)
            return
        r = s["crank"]
        a = s["upper"] * 0.5 if s["linkage"] == "parallel" else 0
        pin = np.array([a, 0])
        knee = pin + r * np.array([-math.sin(phi), -math.cos(phi)])
        driver = self.hinge(self.root, "hip", pin, 0)
        self.bar(driver, "crank", knee, ORANGE)
        foot = self.hinge(driver, "knee", knee, 1)
        if s["linkage"] == "parallel":
            # A geared follower carries the load through both dead centers.
            ground = pin - [2 * a, 0]
            rear = knee - [2 * a, 0]
            rock = self.hinge(self.root, "rocker", ground, 0)
            self.bar(rock, "return", rear, STEEL)
            self.bar(foot, "coupler", rear)
            self.close(foot, rock, rear)
            self.couple("rocker", self.prefix + "hip")
        else:
            self.couple("knee", self.prefix + "hip", -1)
        if s["linkage"] == "serial":
            # The nested rotary and prismatic stages form a serial leg. A
            # torsion transmission keeps the telescope vertical as it orbits.
            knee = knee - [0, s["upper"]]
            self.bar(foot, "thigh", knee)
            foot = self.hinge(foot, "extension", knee, 2)
            spring = foot.find("joint")
            spring.set("type", "slide")
            spring.set("axis", "0 0 1")
            spring.set("range", f"-{self.t} {min(s['upper'], s['lower']) * 0.5}")
            spring.set("stiffness", "1600")
            spring.set("damping", "6")
        shoe = knee - [a, s["lower"]]
        self.bar(foot, "shank", shoe)
        self.sole(foot, shoe)


def build(body, actuator, equality, contact, s):
    if mechanism := articulated(s):
        return mechanism.build(body, actuator, equality, contact, s)
    count = s["driveMotors"]
    torque = s["torque"]
    rail = max(0, _pitch(s) * (s["legs"] // 2 - 1) * 0.5) + s["upper"] * 0.6
    if rail > s["length"] * 0.5:
        for sign in (-1, 1):
            # Extend the frame to the outer hip mounts on long multi-leg designs.
            tag(
                body,
                "geom",
                name="hip_rail_" + ("left" if sign == 1 else "right"),
                type="box",
                size=(rail, s["section"] * 0.5, s["section"] * 0.5),
                pos=(0, sign * (s["width"] - s["section"]) * 0.5, 0),
                density=s["density"],
                rgba=STEEL,
            )
    for i in range(s["legs"]):
        leg = Leg(body, equality, s, i)
        leg.build()
        if i >= count:
            source = 0 if count == 1 else i % 2
            leg.couple("hip", f"leg{source + 1}_hip")
            continue
        tag(
            actuator,
            "velocity",
            name=f"stride{i + 1}",
            joint=leg.prefix + "hip",
            kv=torque * 60 / (math.tau * s["rpm"]),
            forcelimited="true",
            forcerange=(-torque, torque),
        )
    for i in range(count - s["legs"]):
        # Low-gain assistance augments the passive spring.
        # The extra motor drives a rack through a pinion of crank radius.
        # ctrl and force remain rotary (rad/s and N m), as for the hip.
        tag(
            actuator,
            "velocity",
            name=f"lift{i + 1}",
            joint=f"leg{i + 1}_extension",
            kv=0.05 * torque * 60 / (math.tau * s["rpm"]),
            gear=1 / s["crank"],
            forcelimited="true",
            forcerange=(-torque, torque),
        )


def drive(s, model, data, forward, turn):
    if mechanism := articulated(s):
        return mechanism.drive(s, model, data, forward, turn)
    speed = min(s["frequency"] * math.tau, s["rpm"] * math.tau / 60)
    for i in range(min(s["driveMotors"], s["legs"])):
        value = forward + (-turn if i % 2 == 0 else turn)
        q = data.qpos[model.jnt_qposadr[model.actuator_trnid[i, 0]]]
        # Time the stance and recovery independently about the nominal
        # constant-speed setting. The motor's free-speed bound still applies.
        if s["task"] != "jump":
            value *= 1 + 0.42 * (s["amplitude"] - 0.8) * math.cos(q + _phase(s, i))
        else:
            speed = math.tau * s["rpm"] / 60
            value = 0 if data.time < 0.18 else min(1, s["amplitude"], 3 * (math.pi - q))
        data.ctrl[i] = speed * max(-1, min(1, value))

    for i in range(s["driveMotors"] - s["legs"]):
        shank = i + s["legs"]
        q = data.qpos[model.jnt_qposadr[model.actuator_trnid[i, 0]]] + _phase(s, i)
        z = data.qpos[model.jnt_qposadr[model.actuator_trnid[shank, 0]]]
        travel = min(s["crank"] * 0.25, s["upper"] * 0.2, s["lower"] * 0.2)
        target = travel * min(1, s["amplitude"]) * max(0, -math.cos(q))
        data.ctrl[shank] = max(-speed, min(speed, 28 * (target - z) / s["crank"]))
