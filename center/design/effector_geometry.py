"""Shared MJCF solids for tool inspection, pick trials and wrist mounting.

The mounting plane is Y=0. Jaw frames point in local +X away from the tool
axis, so the contact face is x=0 and every slide closes in local -X.
"""

from math import cos, sin, tau
from xml.etree import ElementTree as ET
from xml.etree.ElementTree import SubElement as node

import mujoco as mj

from .effector import density, fingers
from .mobile import _vec

STOCK = {
    "pla": ".82 .84 .79 1",
    "petg": ".31 .53 .61 1",
    "aluminum": ".64 .69 .73 1",
}
STEEL = ".49 .56 .6 1"
COVER = ".22 .27 .31 1"
RECESS = ".105 .13 .15 1"
PAD = ".94 .47 .14 1"
FOLD = ".64 .24 .09 1"
PALM = 0.024
LINING = 0.002


def _width(e, offset):
    # Keep each rectangular section in a 120° wedge even at full closure.
    if fingers(e) == 3:
        return min(0.012, 1.6 * (e["opening"] - 2 * e["stroke"] + 2 * offset))
    return 0.012


def pad_width(e):
    return _width(e, 0)


def finger_width(e):
    return _width(e, LINING)


class _Parts:
    """Place centre-based primitives in a local radial frame, in metres."""

    def __init__(self, body, prefix, origin=(0, 0, 0), angle=0.0):
        self.body, self.prefix, self.origin = body, prefix, origin
        self.quat = _vec(cos(angle / 2), 0, -sin(angle / 2), 0)
        self.c, self.s = cos(angle), sin(angle)

    def pos(self, x, y, z):
        a, b, c = self.origin
        return _vec(a + self.c * x - self.s * z, b + y, c + self.s * x + self.c * z)

    def solid(self, name, kind, center, size, color, rho=0, **attrs):
        if rho:
            attrs["density"] = str(rho)
        elif "mass" not in attrs:
            # Surface details are already included in the host part's mass.
            attrs.update(mass="0", contype="0", conaffinity="0")
        node(
            self.body,
            "geom",
            name=self.prefix + name,
            type=kind,
            pos=self.pos(*center),
            size=_vec(*size),
            rgba=color,
            **attrs,
        )

    def box(self, name, center, dimensions, color, rho=0, **attrs):
        self.solid(
            name,
            "box",
            center,
            [v / 2 for v in dimensions],
            color,
            rho,
            quat=self.quat,
            **attrs,
        )

    def disc(self, name, start, end, radius, color, rho=0, *, x=0, z=0, **attrs):
        self.solid(
            name,
            "cylinder",
            (x, (start + end) / 2, z),
            (radius, (end - start) / 2),
            color,
            rho,
            zaxis="0 1 0",
            **attrs,
        )


def _mount(p, e):
    p.disc("flange", 0, 0.004, e["flange"] / 2, STOCK[e["material"]], density(e))
    circle = e["boltCircle"] / 2
    for i in range(4):
        angle = tau * (i + 0.5) / 4
        at = {"x": circle * cos(angle), "z": circle * sin(angle)}
        p.disc(f"bolt{i}", 0.004, 0.0056, 0.00265, STEEL, mass=".0007", **at)
        p.disc(f"socket{i}", 0.0056, 0.0058, 0.00125, RECESS, **at)
    p.disc("boss", 0.004, 0.006, min(0.007, circle - 0.0028), COVER, density(e))


def _vacuum(p, e):
    p.box("manifold", (0, 0.011, 0), (0.012, 0.010, 0.012), COVER, density(e))
    # Push-fit hose connection on the flat side wall.
    for name, lo, hi, r, color in [
        ("port", 0.006, 0.012, 0.004, STEEL),
        ("collet", 0.012, 0.013, 0.0034, PAD),
        ("hose_socket", 0.013, 0.0133, 0.002, RECESS),
    ]:
        p.solid(
            name, "cylinder", (0, 0.011, (hi + lo) / 2), (r, (hi - lo) / 2), color, 2200
        )
    p.disc("stem", 0.016, 0.022, 0.004, STEEL, 3200)
    p.disc("retainer", 0.022, 0.024, 0.005, RECESS, 1100)
    # Bellows are solid envelope slices at a reduced effective density.
    # No vacuum force is inferred from touching the circular lip.
    r = e["cup"] / 2
    for i in range(3):
        y = 0.024 + 0.005 * i
        p.disc(f"fold{i}", y, y + 0.002, r * (0.42 + i * 0.09), FOLD, 210)
        p.disc(f"bellows{i}", y + 0.002, y + 0.005, r * (0.68 + i * 0.1), PAD, 210)
    p.disc("skirt", 0.039, 0.0413, r, PAD, 210)
    p.disc("lip", 0.0413, 0.042, r, RECESS, 210)


def _drive(p, e, count, outer):
    p.box("drive_case", (0, 0.010, 0), (0.018, 0.008, 0.018), COVER, mass=".012")
    p.box("connector", (0, 0.010, 0.0105), (0.008, 0.004, 0.003), RECESS)
    for i in range(3):
        p.box(f"pin{i}", (0.002 * (i - 1), 0.010, 0.0121), (0.001, 0.002, 0.0002), PAD)
    p.disc("hub", 0.014, 0.016, 0.011, STEEL, 1500)
    color = STOCK[e["material"]]
    if count == 2:
        p.box("beam", (0, 0.0185, 0), (outer * 2, 0.005, 0.016), color, density(e))
    else:
        p.disc("spider", 0.016, 0.021, 0.005, color, density(e))
    p.disc("cap", 0.021, 0.023, 0.0029, COVER, 1500)
    p.disc("index", 0.023, 0.0232, 0.0014, PAD)


def _jaw(e, p, i, count, outer):
    # Three radial webs meet at the hub. The parallel pair shares one beam.
    color = STOCK[e["material"]]
    rho = density(e)
    if count == 3:
        p.box(
            f"web{i}",
            ((outer + 0.005) / 2, 0.0185, 0),
            (outer - 0.005, 0.005, 0.016),
            color,
            rho,
        )
    p.box(
        f"guide{i}",
        ((outer + 0.003) / 2, 0.022, 0),
        (outer - 0.003, 0.002, 0.010),
        COVER,
        1500,
    )
    # The slide models this bearing. Contact here would duplicate it and
    # introduce spurious dry friction when the wrist is welded to the world.
    p.box(
        f"rail{i}",
        ((outer + 0.003) / 2, 0.0235, 0),
        (outer - 0.003, 0.001, 0.007),
        STEEL,
        2700,
        contype="0",
        conaffinity="0",
    )
    # Witness lines mark the heel centre at both mechanical travel stops.
    heel = LINING + e["thickness"] + 0.002
    for j, stop in enumerate((0, e["stroke"])):
        for k, side in enumerate((-1, 1)):
            p.box(
                f"datum{i}_{j}_{k}",
                (e["opening"] / 2 + heel - stop, 0.0185, side * 0.0081),
                (0.0005, 0.0035, 0.0002),
                COVER if j else PAD,
            )
    body = node(
        p.body,
        "body",
        name=f"{p.prefix}jaw{i}",
        pos=p.pos(e["opening"] / 2, PALM, 0),
        quat=p.quat,
    )
    node(
        body,
        "joint",
        name=f"{p.prefix}slide{i}",
        type="slide",
        axis="-1 0 0",
        limited="true",
        range=_vec(0, e["stroke"]),
        damping="1.6",
        armature=".01",
        solreflimit=".002 1",
        solimplimit=".995 .999 .001",
    )
    jaw = _Parts(body, p.prefix)
    w, t, h = finger_width(e), e["thickness"], e["finger"]
    jaw.box(f"finger{i}", (LINING + t / 2, h / 2, 0), (t, h, w), color, rho)
    jaw.box(f"heel{i}", (LINING + t + 0.002, 0.004, 0), (0.004, 0.008, w), COVER, rho)
    jaw.box(
        f"gusset{i}",
        (LINING + t + 0.001, 0.011, 0),
        (0.002, 0.006, w * 0.65),
        STEEL,
        rho,
    )
    for j, z in enumerate([-0.002, 0.002]):
        jaw.solid(
            f"stud{i}_{j}",
            "cylinder",
            (LINING + t + 0.0045, 0.004, z),
            (0.00125, 0.0005),
            STEEL,
            zaxis="1 0 0",
        )
    for j, y in enumerate((0.004, h - 0.0025)):
        for k, side in enumerate((-1, 1)):
            jaw.solid(
                f"seat{i}_{j}_{k}",
                "cylinder",
                (LINING + t / 2, y, side * (w / 2 + 0.0001)),
                (min(0.0015, 0.4 * t), 0.0001),
                COVER,
            )
    jaw.box(
        f"rib{i}",
        (LINING + t + 0.0004, (h + 0.012) / 2, 0),
        (0.0008, h - 0.016, 0.43 * w),
        STEEL,
    )
    jaw.box(
        f"pad{i}",
        (LINING / 2, h - e["pad"] / 2, 0),
        (LINING, e["pad"], pad_width(e)),
        PAD,
        1100,
        friction=_vec(e["friction"], 0.0008, 0.0001),
        priority="2",
        condim="4",
        solref=".003 1",
        solimp=".95 .995 .001",
    )


def attach(e, body, actuator, equality, prefix, origin=(0, 0, 0)):
    """Install a tool directly on an existing wrist, preserving its local frame."""
    p = _Parts(body, prefix, origin)
    _mount(p, e)
    count = fingers(e)
    if not count:
        _vacuum(p, e)
        return
    outer = e["opening"] / 2 + LINING + e["thickness"] + 0.005
    _drive(p, e, count, outer)
    for i in range(count):
        _jaw(e, _Parts(body, prefix, origin, i * tau / count), i, count, outer)
        if i:
            node(
                equality,
                "joint",
                name=f"{prefix}sync{i}",
                joint1=f"{prefix}slide{i}",
                joint2=prefix + "slide0",
                polycoef="0 1 0 0 0",
                solref=".002 1",
                solimp=".995 .999 .001",
            )
    limit = e["torque"] * e["efficiency"]
    node(
        actuator,
        "motor",
        name=prefix + "drive",
        joint=prefix + "slide0",
        gear=str(1 / e["pinion"]),
        ctrllimited="true",
        ctrlrange=_vec(-limit, limit),
        forcelimited="true",
        forcerange=_vec(-limit, limit),
    )


def assembly(e):
    """Compile the same tool by itself for the viewer, mass roll-up and exports."""
    root = ET.Element("mujoco", model="End effector")
    node(root, "compiler", angle="radian", autolimits="true")
    node(root, "option", timestep=".0005", integrator="implicitfast", cone="elliptic")
    world = node(root, "worldbody")
    node(
        world,
        "geom",
        name="floor",
        type="plane",
        size="0 0 .1",
        pos="0 0 -.12",
        contype="0",
        conaffinity="0",
    )
    base = node(world, "body", name="base")
    node(root, "contact")
    attach(e, base, node(root, "actuator"), node(root, "equality"), "tool_")
    xml = ET.tostring(root, encoding="unicode")
    return xml, mj.MjModel.from_xml_string(xml)
