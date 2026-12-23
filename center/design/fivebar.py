"""Two actuators per parallel leg, with a physical pin closing both lower links.

The front and rear hips are mounted a distance 2a apart along X. Each drive
rotates about +Y, and both passive knees meet at one ankle. The selected
branch keeps the elbows outside the foot and the ankle below the knee line.
"""

from dataclasses import dataclass
from math import acos, asin, atan2, cos, hypot, pi, sin, sqrt, tau

from .stride import cycle
from .walker import ORANGE, PIN, SHOE, STEEL, TEAL, tag


def clamp(x, lo, hi):
    return min(hi, max(lo, x))


@dataclass(frozen=True)
class Geometry:
    upper: float
    lower: float
    half: float
    drop: float
    radius: float
    rest: float
    limits: tuple

    @classmethod
    def design(cls, s):
        u, l, a = s["upper"], s["lower"], s["crank"]
        t = s["section"]
        if a < 0.65 * t or a >= l * 0.86:
            raise ValueError(
                "Set five-bar half-spacing above the journal radius and below 86% of lower link length"
            )
        # Keep the nominal pose on the lower-intersection branch.
        drop = 0.82 * (u + sqrt(l * l - a * a))
        r = max(t * 0.85, min(0.012, 0.07 * (u + l)))
        if drop + r < s["height"] / 2 + 0.005:
            raise ValueError("Lengthen the legs or reduce chassis height")
        d = hypot(a, drop)
        if not abs(u - l) < d < u + l:
            raise ValueError("Use more evenly matched five-bar lengths")
        rest = atan2(a, drop) - acos((d * d + u * u - l * l) / (2 * d * u))
        # Joint stops keep the knees ordered and apart while leaving room
        # to close the two lower links for any independent command pair.
        lo = -asin(min(0.985, (0.965 * l - a) / u))
        hi = asin(min(0.93, (a - 0.4 * t) / u))
        if not lo < rest < hi or drop <= u * cos(rest):
            raise ValueError("Lengthen the lower links or reduce five-bar spacing")
        if s["motor"] == "lx16":
            half_travel = tau / (3 * s["ratio"])
            lo = max(lo, rest - half_travel)
            hi = min(hi, rest + half_travel)
        return cls(
            u, l, a, drop, r, rest, ((lo - rest, hi - rest), (rest - hi, rest - lo))
        )

    def knees(self, drive):
        return tuple(
            (
                sign * self.half - self.upper * sin(q + sign * self.rest),
                -self.upper * cos(q + sign * self.rest),
            )
            for sign, q in zip((1, -1), drive)
        )

    def endpoint(self, drive):
        (xf, zf), (xr, zr) = self.knees(drive)
        dx, dz = xf - xr, zf - zr
        d = hypot(dx, dz)
        h = sqrt(self.lower**2 - d * d / 4) / d
        return ((xf + xr) / 2 + dz * h, (zf + zr) / 2 - dx * h)

    def inverse(self, x, z):
        """Elbow-out angles, saturated at the shaft stops for servo targeting."""
        angles = []
        for sign, (lo, hi) in zip((1, -1), self.limits):
            dx = sign * self.half - x
            d = max(1e-12, hypot(dx, z))
            c = (d * d + self.upper**2 - self.lower**2) / (2 * d * self.upper)
            q = atan2(dx, -z) - sign * (acos(clamp(c, -1, 1)) + self.rest)
            angles.append(clamp(q, lo, hi))
        return tuple(angles)


def height(s):
    g = Geometry.design(s)
    return g.drop + g.radius + 0.0005


def mount(s, i):
    row, side = divmod(i, 2)
    pairs = s["legs"] // 2
    t = s["section"]
    pitch = max(
        (s["length"] - 2 * s["crank"] - t) / max(1, pairs - 1),
        2 * s["crank"] + 2 * t,
        s["stride"] + 3 * t,
        s["lower"] + 1.5 * t,
    )
    return (
        (0.5 * (pairs - 1) - row) * pitch,
        (1 - 2 * side) * (s["width"] / 2 + 2.2 * t),
    )


def _pin(body, name, x, y, z, r, dy):
    # Bearing and pin mass is included in the chassis hardware allowance.
    tag(
        body,
        "geom",
        name=name,
        type="cylinder",
        size=(r, abs(dy) / 2),
        pos=(x, y + dy / 2, z),
        euler=(pi / 2, 0, 0),
        mass=0,
        rgba=PIN,
        contype=0,
        conaffinity=0,
    )


def _bar(body, name, x, z, s, color):
    tag(
        body,
        "geom",
        name=name,
        type="capsule",
        size=(s["section"] / 2,),
        fromto=(0, 0, 0, x, 0, z),
        density=s["density"],
        rgba=color,
    )


def build(body, actuator, equality, contact, s):
    g = Geometry.design(s)
    t = s["section"]
    reach = mount(s, 0)[0] + g.half + t
    if reach > s["length"] / 2:
        for side, key in ((1, "left"), (-1, "right")):
            tag(
                body,
                "geom",
                name=key + "_fivebar_rail",
                type="box",
                pos=(0, side * (s["width"] + t) / 2, 0),
                size=(reach, t / 2, t * 0.65),
                density=s["density"],
                rgba=STEEL,
            )
    omega = tau * s["rpm"] / 60
    torque = s["torque"]
    for i in range(s["legs"]):
        pre = f"leg{i + 1}_"
        x, y = mount(s, i)
        side = 1 - 2 * (i % 2)
        rods = []
        for j, (sign, key, knee) in enumerate(
            zip((1, -1), ("front", "rear"), g.knees((0, 0)))
        ):
            prefix = pre + key
            # Parallel planes allow the lower links to meet at a shared axle.
            lane = y - sign * side * 0.65 * t
            hip = tag(
                body, "body", name=prefix + "_upper", pos=(x + sign * g.half, lane, 0)
            )
            tag(
                hip,
                "joint",
                name=prefix + "_hip",
                axis=(0, 1, 0),
                range=g.limits[j],
                damping=0.003,
                armature=0.00032,
            )
            tag(
                actuator,
                "velocity",
                name=prefix + "_motor",
                joint=prefix + "_hip",
                kv=torque / omega,
                ctrlrange=(-omega, omega),
                forcerange=(-torque, torque),
            )
            dx = knee[0] - sign * g.half
            _bar(hip, prefix + "_thigh", dx, knee[1], s, ORANGE if j == 0 else TEAL)
            _pin(
                hip,
                prefix + "_shaft",
                0,
                side * t * 0.65,
                0,
                0.66 * t,
                side * s["width"] / 2 - lane - side * t * 0.65,
            )
            shin = tag(hip, "body", name=prefix + "_lower", pos=(dx, 0, knee[1]))
            tag(
                shin,
                "joint",
                name=prefix + "_knee",
                axis=(0, 1, 0),
                damping=0.00045,
                armature=0.000012,
            )
            _bar(
                shin,
                prefix + "_shin",
                -knee[0],
                -g.drop - knee[1],
                s,
                STEEL if j == 0 else TEAL,
            )
            _pin(shin, prefix + "_journal", 0, -0.57 * t, 0, 0.55 * t, 1.14 * t)
            rods.append(shin)
        contact_point = (
            -g.knees((0, 0))[0][0],
            side * 0.65 * t,
            -g.drop - g.knees((0, 0))[0][1],
        )
        if s["legs"] == 2:
            foot = tag(rods[0], "body", name=pre + "ankle", pos=contact_point)
            tag(
                foot,
                "joint",
                name=pre + "pitch",
                axis=(0, 1, 0),
                range=(-0.8, 0.8),
                stiffness=2.0,
                damping=0.02,
                armature=0.00003,
            )
            tag(
                foot,
                "geom",
                name=pre + "sole",
                type="box",
                size=(0.26 * g.drop, 0.13 * g.drop, g.radius),
                density=460,
                rgba=SHOE,
                friction="1 .003 .0001",
            )
            tag(contact, "exclude", body1=foot.get("name"), body2=rods[1].get("name"))
        else:
            tag(
                rods[0],
                "geom",
                name=pre + "sole",
                type="sphere",
                size=(g.radius,),
                pos=contact_point,
                density=750,
                rgba=SHOE,
                friction="1 .003 .0001",
            )
        tag(
            equality,
            "connect",
            name=pre + "closure",
            body1=rods[0].get("name"),
            body2=rods[1].get("name"),
            anchor=contact_point,
            solref=".0045 1",
            solimp=".99 .999 .001",
        )
        # The overlapping ankle ends are the physical bearing interface.
        tag(contact, "exclude", body1=rods[0].get("name"), body2=rods[1].get("name"))


def trajectory(s, g, i, time, forward, turn):
    """A stationary stance line in the ground frame and a lifted recovery."""
    phase = cycle(s, i, time)
    duty = s["duty"]
    scale = clamp(forward + (-1 if i % 2 == 0 else 1) * turn, -1.5, 1.5)
    step = scale * s["stride"]
    if s["task"] == "jump":
        bend = clamp((time - 0.05) / 0.2, 0, 1) - clamp((time - 0.25) / 0.06, 0, 1)
        extend = clamp((time - 0.31) / 0.04, 0, 1) - clamp((time - 0.35) / 0.1, 0, 1)
        return 0.0, -g.drop + s["lift"] * s["amplitude"] * (bend - extend)
    if phase < duty:
        p = phase / duty
        push = 0
        if s["task"] == "run":
            push = 0.7 * s["lift"] * s["amplitude"] * sin(pi * p) ** 2
        return step * (0.5 - p), -g.drop - push
    p = (phase - duty) / (1 - duty)
    return step * (p * p * (3 - 2 * p) - 0.5), -g.drop + s["lift"] * sin(pi * p) ** 2


def command(s, g, i, time, forward, turn):
    tx, tz = trajectory(s, g, i, time, forward, turn)
    ramp = min(1.0, time / 0.28)
    return g.inverse(ramp * tx, -g.drop + ramp * (tz + g.drop))


def drive(s, m, d, forward, turn):
    g = Geometry.design(s)
    max_rate = tau * s["rpm"] / 60
    for i in range(s["legs"]):
        now = command(s, g, i, d.time, forward, turn)
        nxt = command(s, g, i, d.time + 0.01, forward, turn)
        for j in (0, 1):
            k = i * 2 + j
            angle = d.qpos[m.jnt_qposadr[m.actuator_trnid[k, 0]]]
            rate = (nxt[j] - now[j]) * 100 + 50 * (now[j] - angle)
            d.ctrl[k] = clamp(rate, -max_rate, max_rate)
