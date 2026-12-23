"""Closed-form positioning for the designer's arm tool sites, in chassis coordinates.

Read offsets, shaft limits and gearing from the compiled model. Kinematics
ignore gravity and interference. MuJoCo's independent body transforms provide
the mechanism overlay at the solved pose.
"""

from dataclasses import dataclass
from math import acos, asin, atan2, cos, degrees, hypot, isfinite, sin
from numbers import Real

import mujoco as mj
import numpy as np


def _clip(value, limits):
    return max(limits[0], min(value, limits[1]))


def _vector(raw, size, label):
    if (
        not isinstance(raw, (list, tuple, np.ndarray))
        or len(raw) != size
        or any(
            isinstance(x, bool) or not isinstance(x, Real) or not isfinite(x)
            for x in raw
        )
    ):
        raise ValueError(f"Provide {size} finite numbers for {label}")
    return tuple(float(x) for x in raw)


@dataclass(frozen=True)
class _Arm:
    family: str
    prefix: str
    mount: tuple[float, float, float]
    length: float
    drop: float
    offset: float  # shoulder zero yaw for SCARA, home wrist extension otherwise
    angular: tuple[float, float]
    linear: tuple[float, float]
    pinion: float

    @classmethod
    def from_model(cls, family, model, index):
        prefix = f"arm{index}_"
        scara = family == "scara"
        axis, slide = ("extend", "lift") if scara else ("lift", "extend")
        mount = model.body(prefix + axis + "_link")
        wrist = model.body(prefix + "wrist_link")
        hand = model.body(prefix + slide + "_link")
        site = model.site(prefix + "tool")
        if scara:
            offset = 2 * atan2(mount.quat[3], mount.quat[0])
            length = wrist.pos[1] + model.body(prefix + "elbow_link").pos[1]
        else:
            offset = hand.pos[1]
            length = wrist.pos[1]
        return cls(
            family,
            prefix,
            tuple(map(float, mount.pos)),
            float(length),
            float(-hand.pos[2] - site.pos[2]),
            float(offset),
            tuple(map(float, model.joint(prefix + axis).range)),
            tuple(map(float, model.joint(prefix + slide).range)),
            1 / float(model.actuator(prefix + slide + "_servo").gear[0]),
        )

    @property
    def scara(self):
        return self.family == "scara"

    def fk(self, theta, slide):
        x, y, z = self.mount
        if self.scara:
            return [
                x,
                y + self.length * cos(self.offset + theta),
                z - self.drop + slide,
            ]
        return [
            x,
            y + self.offset + self.length * cos(theta) + slide,
            z - self.drop + self.length * sin(theta),
        ]

    def jacobian(self, theta):
        if self.scara:
            return [
                [0.0, 0.0],
                [-self.length * sin(self.offset + theta), 0.0],
                [0.0, 1.0],
            ]
        return [
            [0.0, 0.0],
            [-self.length * sin(theta), 1.0],
            [self.length * cos(theta), 0.0],
        ]

    def _yaw_extrema(self):
        # The hard stops always keep the total SCARA angle in (-pi,pi).
        return [*self.angular, _clip(-self.offset, self.angular)]

    def ik(self, target, hint):
        """Nearest tool point in Euclidean distance. A tied branch follows the slider."""
        _, y, z = target
        y -= self.mount[1]
        z -= self.mount[2] - self.drop
        if self.scara:
            d = _clip(z, self.linear)
            a = acos(_clip(y / self.length, (-1.0, 1.0)))
            angles = self._yaw_extrema() + [
                _clip(sign * a - self.offset, self.angular) for sign in (-1, 1)
            ]
            return min(
                angles,
                key=lambda q: (
                    round(abs(self.length * cos(self.offset + q) - y), 13),
                    abs(q - hint),
                ),
            ), d

        # z is monotone on the polar lift range. Test its exact inverse, both
        # end segments and the radial projection onto each slide-limit arc.
        y -= self.offset
        q = asin(_clip(z / self.length, (-1.0, 1.0)))
        candidates = []
        for theta in (*self.angular, _clip(q, self.angular), hint):
            candidates.append((theta, _clip(y - self.length * cos(theta), self.linear)))
        for d in self.linear:
            candidates.append((_clip(atan2(z, y - d), self.angular), d))

        def error(pair):
            q, d = pair
            return hypot(y - d - self.length * cos(q), z - self.length * sin(q))

        return min(candidates, key=error)

    def trace(self):
        if self.scara:
            extremes = sorted(self._yaw_extrema(), key=lambda q: cos(self.offset + q))
            a, b = extremes[0], extremes[-1]
            lo, hi = self.linear
            return [
                self.fk(q, d) for q, d in [(a, lo), (b, lo), (b, hi), (a, hi), (a, lo)]
            ]
        sweep = np.linspace(*self.angular, 49).tolist()
        trace = [self.fk(q, self.linear[0]) for q in sweep]
        trace.extend(self.fk(q, self.linear[1]) for q in reversed(sweep))
        return trace + [trace[0]]

    def pose(self, m, d, theta, slide):
        if self.scara:
            angles = {
                "extend": theta,
                "elbow": -2 * theta,
                "wrist": theta,
                "lift": slide,
            }
        else:
            angles = {"lift": theta, "wrist": -theta, "extend": slide}
            if self.family == "parallel":
                angles["follower"] = theta
        for key, q in angles.items():
            d.joint(self.prefix + key).qpos[0] = q
        for key in ("lift", "extend"):
            servo = self.prefix + key + "_servo"
            d.actuator(servo).ctrl[0] = angles[key] * m.actuator(servo).gear[0]
        mj.mj_forward(m, d)
        base = d.body("base")
        rotation = base.xmat.reshape(3, 3)

        def local(world):
            return ((world - base.xpos) @ rotation).tolist()

        names = (
            ["extend", "elbow", "wrist", "lift"]
            if self.scara
            else ["lift", "wrist", "extend"]
        )
        chain = [local(d.body(self.prefix + name + "_link").xpos) for name in names]
        if not self.scara:
            # Follow the rail to the carriage before descending to the palm.
            chain.insert(-1, [chain[-1][0], chain[-1][1], chain[-2][2]])
        chain.append(local(d.site(self.prefix + "tool").xpos))
        return chain


def _equations(arm, theta, slide, ratio, units, target):
    scale = 1 / 0.0254 if units == "in" else 1000

    def fmt(length):
        return f"{length * scale:.4f}".rstrip("0").rstrip(".")

    def angle(q):
        return f"{degrees(q):.2f}°"

    x, y, z = arm.mount
    height = z - arm.drop
    point = arm.fk(theta, slide)
    rows = []

    def add(title, formula, values, note):
        rows.append(
            {"title": title, "formula": formula, "values": values, "note": note}
        )

    add(
        "Shoulder and tool offset",
        "M = (xₘ, yₘ, zₘ), z₀ = zₘ − b",
        f"M = ({fmt(x)}, {fmt(y)}, {fmt(z)}) {units}, z₀ = {fmt(z)} − {fmt(arm.drop)} = {fmt(height)} {units}",
        "M is the shoulder in the chassis frame. The vertical drop b includes the wrist and palm.",
    )
    add(
        "Drive reduction",
        "θ = φ₁ / g, d = r φ₂ / g",
        f"g = {ratio:.3g}, r = {fmt(arm.pinion)} {units}/rad, φ₁ = {angle(theta * ratio)}, φ₂ = {angle(slide * ratio / arm.pinion)}",
        "Input shaft travel is measured from home. Use radians in the pinion equation.",
    )
    if arm.scara:
        a = arm.offset + theta
        add(
            "Coupled yaw",
            "α = α₀ + θ, qₑ = −2θ, qᵥ = θ",
            f"α = {angle(arm.offset)} + ({angle(theta)}) = {angle(a)}, qₑ = {angle(-2 * theta)}, qᵥ = {angle(theta)}",
            "The two equal links point at α and −α. Their X displacements cancel and the wrist stays level.",
        )
        add(
            "Forward kinematics",
            "x = xₘ, y = yₘ + L cos α, z = z₀ + d",
            f"y = {fmt(y)} + {fmt(arm.length)} cos({angle(a)}) = {fmt(point[1])} {units}, z = {fmt(height)} + ({fmt(slide)}) = {fmt(point[2])} {units}",
            f"Each link measures L/2 = {fmt(arm.length * 0.5)} {units}.",
        )
        add(
            "Inverse kinematics",
            "θ = ±acos((y − yₘ)/L) − α₀, d = z − z₀",
            f"cos α = {fmt(point[1] - y)} / {fmt(arm.length)}, θ = {angle(theta)}, d = {fmt(slide)} {units}",
            "At the reachable point, choose the allowed elbow branch nearest the previous yaw.",
        )
        formula = "J = [[0, 0], [−L sin α, 0], [0, 1]]"
        note = "At α = 0° the horizontal gain vanishes. The tool can only move vertically to first order."
    else:
        if arm.family == "parallel":
            add(
                "Four-bar closure",
                "qᶠ = θ, qᵥ = −θ",
                f"qᶠ = {angle(theta)}, qᵥ = {angle(-theta)}",
                "The equal follower and lift links rotate together on the parallelogram branch. The bridge remains vertical.",
            )
        else:
            add(
                "Wrist transmission",
                "qᵥ = −θ, θ + qᵥ = 0",
                f"{angle(theta)} + ({angle(-theta)}) = 0°",
                "The 1 to 1 reversing drive keeps the extension rail horizontal.",
            )
        add(
            "Forward kinematics",
            "x = xₘ, y = yₘ + L cos θ + u₀ + d, z = z₀ + L sin θ",
            f"y = {fmt(y)} + {fmt(arm.length)} cos({angle(theta)}) + {fmt(arm.offset)} + ({fmt(slide)}) = {fmt(point[1])} {units}, z = {fmt(height)} + {fmt(arm.length)} sin({angle(theta)}) = {fmt(point[2])} {units}",
            "L is the lift link length. u₀ is the home extension and d is the change along the rail.",
        )
        add(
            "Inverse kinematics",
            "θ = asin((z − z₀)/L), d = y − yₘ − L cos θ − u₀",
            f"θ = asin({fmt(point[2] - height)} / {fmt(arm.length)}) = {angle(theta)}, d = {fmt(slide)} {units}",
            "The lift limits select one branch. For an unreachable target, compare the two end segments and both rail-limit arcs.",
        )
        formula = "J = [[0, 0], [−L sin θ, 1], [L cos θ, 0]]"
        note = (
            "The slide moves along Y. The lift controls height while cos θ is nonzero."
        )
    a, b = arm.angular
    lo, hi = arm.linear
    add(
        "Joint limits",
        "θₘᵢₙ ≤ θ ≤ θₘₐₓ, dₘᵢₙ ≤ d ≤ dₘₐₓ",
        f"{angle(a)} ≤ θ ≤ {angle(b)}, {fmt(lo)} ≤ d ≤ {fmt(hi)} {units}",
        "The compiled joint ranges include the available stroke at the selected reduction.",
    )
    if target is not None:
        errors = [p - t for p, t in zip(point, target, strict=True)]
        add(
            "Nearest reachable point",
            "min ‖p(θ,d) − t‖₂ within the joint limits",
            f"p − t = ({', '.join(fmt(x) for x in errors)}) {units}, distance = {fmt(hypot(*errors))} {units}",
            "The X offset is fixed. The inverse equations above use the reachable point.",
        )
    J = arm.jacobian(theta)
    add(
        "Velocity Jacobian",
        "v = J [θ̇, ḋ]ᵀ   " + formula,
        f"∂p/∂θ = (0, {fmt(J[1][0])}, {fmt(J[2][0])}) {units}/rad, ∂p/∂d = (0, {J[1][1]:g}, {J[2][1]:g})",
        note,
    )
    return rows


def solve(s, m, d, index, inputs=None, target=None, units="in"):
    """Set the selected arm and its followers. Inputs are radians and metres."""
    if type(index) is not int or not 0 <= index < s["arms"]:
        raise ValueError("Choose an arm on this robot")
    if units not in ("in", "mm"):
        raise ValueError("Choose inches or millimeters")
    arm = _Arm.from_model(s["armType"], m, index)
    hint = (0.0, 0.0) if inputs is None else _vector(inputs, 2, "arm controls")
    q, distance = _clip(hint[0], arm.angular), _clip(hint[1], arm.linear)
    notes = [
        "The gripper changes contact spacing. Its motor does not move the tool reference point.",
        "The workspace shows joint limits before collision, torque and payload checks.",
    ]
    if target is not None:
        target = _vector(target, 3, "tool target")
        q, distance = arm.ik(target, q)
        if abs(target[0] - arm.mount[0]) > 1e-8:
            notes.append(
                "This arm moves in a fixed YZ plane. X stays at the shoulder offset."
            )
    elif (q, distance) != hint:
        notes.append("The requested control was clipped to its mechanical stop.")
    point = arm.fk(q, distance)
    chain = arm.pose(m, d, q, distance)
    if hypot(*(np.array(chain[-1]) - point)) > 1e-7:
        raise ValueError("The compiled arm and tool equations disagree")
    jac = arm.jacobian(q)
    singular = abs(jac[1][0] * jac[2][1] - jac[2][0] * jac[1][1]) < arm.length * 1e-7
    if singular:
        notes.append(
            "The positioning Jacobian loses rank here. Move away from full extension to recover both axes."
        )
    return {
        "controls": [
            {
                "label": "Shoulder yaw" if arm.scara else "Shoulder lift",
                "symbol": "θ",
                "value": q,
                "min": arm.angular[0],
                "max": arm.angular[1],
                "unit": "rad",
            },
            {
                "label": "Vertical slide" if arm.scara else "Extension",
                "symbol": "d",
                "value": distance,
                "min": arm.linear[0],
                "max": arm.linear[1],
                "unit": "m",
            },
        ],
        "point": point,
        "axes": [1, 2],
        "trace": arm.trace(),
        "chain": chain,
        "equations": _equations(arm, q, distance, s["ratio"], units, target),
        "jacobian": jac,
        "singular": singular,
        "notes": notes,
    }
