"""Spatial probe arm kinematics shared by the model, reach controller and worksheet.

Joint inputs are shaft deflections from the folded home pose. The analytic
solution fixes the redundant wrist angles first, subtracts the wrist from
the target and solves a planar two-link triangle in the rotated frame.
"""

import itertools
from math import acos, atan2, cos, degrees, dist, hypot, pi, radians, sin, sqrt

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares

from .arm_math import _vector
from .effector import tcp
from .manipulator import mount_note


class Chain:
    def __init__(self, s, index):
        self.n = s["armMotors"]
        self.prefix = f"arm{index}_"
        self.deck = s["height"] / 2
        self.x = (2 * index - 1) * 0.30 * s["length"] if s["arms"] == 2 else 0.0
        self.mount = np.array([self.x, 0, self.deck + max(0.046, 3.5 * s["section"])])
        self.goal = np.array([self.x, s["distance"], self.deck + s["reachZ"]]) + s.get(
            "conditions", {}
        ).get("targetOffset", 0)
        self.a = 0.76 * s["reach"] * s["armShape"]
        self.b = 0.76 * s["reach"] * (1 - s["armShape"])
        # The sixth drive splits the tool length across both sides of its yaw pivot.
        self.c = 0.09 * s["reach"] if self.n == 6 else 0.0
        self.flange = 0.24 * s["reach"] - self.c
        self.e = self.flange + (tcp(s["effector"]) if s.get("effector") else 0)
        self.keys = ["yaw", "shoulder", "elbow", "pitch"]
        home = [-34 if self.x >= 0 else 34, 66, -87, -35]
        stops = [(-112, 112), (-32, 158), (-155, 28), (-120, 110)]
        if self.n == 6:
            self.keys.append("swivel")
            home.append(0)
            stops.append((-85, 85))
        if self.n >= 5:
            self.keys.append("roll")
            home.append(0)
            stops.append((-115, 115))
        self.home = np.radians(home)
        self.stops = np.radians(stops) - self.home[:, None]

    def angles(self, q):
        theta = self.home + q
        yaw, shoulder, elbow, wrist = theta[:4]
        gamma = shoulder + elbow + wrist
        psi = theta[4] if self.n == 6 else 0.0
        return yaw, shoulder, elbow, gamma, psi

    def fk(self, q):
        yaw, h, k, gamma, psi = self.angles(q)
        length = self.c + self.e * cos(psi)
        x = -self.e * sin(psi)
        y = self.a * cos(h) + self.b * cos(h + k) + length * cos(gamma)
        z = self.a * sin(h) + self.b * sin(h + k) + length * sin(gamma)
        return self.mount + [
            x * cos(yaw) - y * sin(yaw),
            x * sin(yaw) + y * cos(yaw),
            z,
        ]

    def ik(self, target, hint):
        """Try both elbow branches at the hinted attitude and nearby pitches.

        Keep the input roll because it has no effect on the probe center.
        Limits come from the actuator compiler, including gear reduction.
        A residual means no exact solution was found in the sampled branches.
        """
        x, y, z = target - self.mount
        radius = hypot(x, y)
        yaw, _, _, pitch, swivel = self.angles(hint)
        low, high = self.stops.T
        best = hint
        error = dist(target, self.fk(best))
        if error < 1e-9:
            return best
        pitches = [pitch] + sorted(
            np.linspace(-pi, pi, 73), key=lambda a: abs(a - pitch)
        )
        swivels = [swivel, 0.0] if swivel else [0.0]
        if self.n == 6:
            # Close to the yaw axis, large swivel angles can expose a
            # different IK branch even when the pitched tool cannot reach.
            swivels.extend([0.82 * low[4], 0.82 * high[4]])
        for psi in swivels:
            lateral = -self.e * sin(psi)
            radial = sqrt(max(0, radius**2 - lateral**2))
            length = self.c + self.e * cos(psi)
            for direction in (1, -1):
                r = radial * direction
                turn = atan2(-x, y) - atan2(-lateral, r) if radius else yaw
                turn = (turn + pi) % (2 * pi) - pi
                for gamma in pitches:
                    u, v = r - length * cos(gamma), z - length * sin(gamma)
                    c = (u * u + v * v - self.a**2 - self.b**2) / (2 * self.a * self.b)
                    bend = acos(max(-1, min(1, c)))
                    for k in (-bend, bend):
                        h = atan2(v, u) - atan2(
                            self.b * sin(k), self.a + self.b * cos(k)
                        )
                        h = (h + pi) % (2 * pi) - pi
                        w = (gamma - h - k + pi) % (2 * pi) - pi
                        q = hint.copy()
                        q[:4] = [turn, h, k, w] - self.home[:4]
                        if self.n == 6:
                            q[4] = psi
                        q = np.clip(q, low, high)
                        residual = dist(target, self.fk(q))
                        if residual < error:
                            best, error = q, residual
                        if residual < 1e-9:
                            return q
        # A feasible point near a joint stop may require an intermediate
        # pitch or a nonzero swivel. Refine only inside the geometric
        # reach sphere, leaving the axial roll at the requested value.
        if dist(target, self.mount) <= self.a + self.b + self.c + self.e:
            active = 5 if self.n == 6 else 4

            def residual(q):
                return self.fk(np.r_[q, best[active:]]) - target

            result = least_squares(
                residual,
                best[:active],
                bounds=(low[:active], high[:active]),
                max_nfev=80,
                gtol=1e-12,
                ftol=1e-12,
                xtol=1e-12,
            )
            best = best.copy()
            best[:active] = result.x
        return best

    def trajectory(self):
        """Probe approach pose. These orientation preferences are soft constraints."""
        hint = np.zeros(self.n)
        hint[3] = radians(-18) - sum(self.home[1:4])
        if self.n == 6:
            hint[4] = radians(12)
        if self.n >= 5:
            hint[-1] = radians(35)
        return self.ik(self.goal, np.clip(hint, *self.stops.T))

    def trace(self, q):
        """Boundary of the (shoulder, elbow) control rectangle, projected by FK."""
        h, k = self.stops[1:3]
        corners = [(h[0], k[0]), (h[0], k[1]), (h[1], k[1]), (h[1], k[0]), (h[0], k[0])]
        pose = q.copy()
        points = []
        for start, end in itertools.pairwise(corners):
            for pose[1:3] in np.linspace(start, end, 41):
                points.append(self.fk(pose).tolist())
        return points


def _equations(arm, q, point, jac, rank, ratio, units):
    scale = 1 / 0.0254 if units == "in" else 1000
    _yaw, h, k, gamma, psi = arm.angles(q)
    length = arm.c + arm.e * cos(psi)
    u = arm.a * cos(h) + arm.b * cos(h + k)
    v = arm.a * sin(h) + arm.b * sin(h + k)
    angles = arm.home + q

    def vector(values, multiplier=scale):
        return "(" + ", ".join(f"{x * multiplier:.5g}" for x in values) + ")"

    rows = []

    def add(title, formula, values, note):
        rows.append(
            {"title": title, "formula": formula, "values": values, "note": note}
        )

    add(
        "Shaft travel",
        "θ = θ₀ + q,  φ = g q",
        f"θ₀ = {vector(arm.home, degrees(1))}°, g = {ratio:.4g}, φ = {vector(q * ratio, degrees(1))}°",
        "The sliders set joint deflections q from home. Motor travel φ includes the selected reduction.",
    )
    if arm.e > arm.flange:
        add(
            "End effector",
            "E = E₀ + d",
            f"E₀ = {arm.flange * scale:.5g} {units}, d = {(arm.e - arm.flange) * scale:.5g} {units}",
            "Measure d along local +Y from the flange to the pad centerline or the cup contact plane. Roll leaves this point fixed.",
        )
    add(
        "Shoulder and tool",
        "γ = h + k + w,  L = C + E cos ψ,  X = −E sin ψ",
        f"M = {vector(arm.mount)} {units}, (A, B, C, E) = {vector([arm.a, arm.b, arm.c, arm.e])} {units}, γ = {degrees(gamma):.3f}°, L = {length * scale:.5g} {units}",
        "A and B join the shoulder, elbow and wrist. C and E span the tool on either side of wrist yaw ψ. A fixed wrist yaw gives ψ = 0.",
    )
    add(
        "Forward kinematics",
        "Y = A cos h + B cos(h+k) + L cos γ,  Z = A sin h + B sin(h+k) + L sin γ,  p = M + Rz(α) [X, Y, Z]ᵀ",
        f"(α, h, k, w) = {vector(angles[:4], degrees(1))}°, p = {vector(point)} {units}",
        "Turn the shoulder plane about Z by α after accumulating shoulder h, elbow k and wrist pitch w.",
    )
    roll = angles[-1] if arm.n >= 5 else 0
    add(
        "Tool attitude",
        "R = Rz(α) Rx(γ) Rz(ψ) Ry(ρ)",
        f"ψ = {degrees(psi):.3f}°, ρ = {degrees(roll):.3f}°",
        "Tool roll ρ rotates the index mark about the probe axis without moving the tool center."
        if arm.n >= 5
        else "This arm has fixed wrist yaw and tool roll. The last joint sets tool pitch.",
    )
    add(
        "Wrist center",
        "α = atan2(−Δx, Δy) − atan2(−X, Y),  u = Y − L cos γ,  v = Δz − L sin γ",
        f"(u, v) = {vector([u, v])} {units}",
        "For Δ = p − M, choose the sign of Y = ±√(Δx² + Δy² − X²) and subtract the tool offset.",
    )
    add(
        "Inverse kinematics",
        "k = ±acos((u² + v² − A² − B²)/(2AB)),  h = atan2(v,u) − atan2(B sin k,A+B cos k),  w = γ − h − k",
        f"(h, k, w) = {vector(angles[1:4], degrees(1))}°",
        "This triangle uses the achieved point. The solver tries alternate pitch and elbow branches, then refines residuals inside the reach sphere by bounded least squares.",
    )
    add(
        "Velocity Jacobian",
        "ṗ = J q̇,  Jᵢ = aᵢ × (p − oᵢ)",
        "J = ["
        + ", ".join(vector(row) for row in jac)
        + f"] {units}/rad, rank = {rank}",
        f"Each joint contributes one column from its axis aᵢ and center oᵢ. {arm.n - rank} independent instantaneous joint motions leave position unchanged to first order.",
    )
    return rows


def solve(s, m, d, index, inputs=None, target=None, units="in"):
    if type(index) is not int or not 0 <= index < s["arms"]:
        raise ValueError("Choose an arm on this robot")
    if units not in ("in", "mm"):
        raise ValueError("Choose inches or millimeters")
    arm = Chain(s, index)
    ids = [m.joint(arm.prefix + key).id for key in arm.keys]
    arm.stops = m.jnt_range[ids]
    hint = (
        np.zeros(arm.n)
        if inputs is None
        else np.array(_vector(inputs, arm.n, "arm controls"))
    )
    q = np.clip(hint, *arm.stops.T)
    notes = [
        "The YZ projection traces the shoulder and elbow limits with the other joints held. Collision and torque checks run in simulation."
    ]
    if s.get("effector"):
        notes.append(mount_note(s["effector"]))
    if not np.array_equal(q, hint):
        notes.append("Joint commands were clipped to their mechanical stops.")
    if target is not None:
        target = np.array(_vector(target, 3, "tool target"))
        q = arm.ik(target, q)
        if dist(arm.fk(q), target) > 1e-6:
            notes.append(
                "No exact solution found in the sampled wrist poses. The residual is measured at the returned joint settings."
            )
    d.qpos[m.jnt_qposadr[ids]] = q
    mj.mj_forward(m, d)
    base = d.body("base")
    rot = base.xmat.reshape(3, 3)
    point = arm.fk(q)
    tool = d.site(arm.prefix + "tool").xpos
    if dist(point, (tool - base.xpos) @ rot) > 1e-7:
        raise ValueError("The compiled arm and tool equations disagree")
    anchors = d.xanchor[ids]
    jac = (np.cross(d.xaxis[ids], tool - anchors) @ rot).T
    rank = int(np.linalg.matrix_rank(jac, tol=s["reach"] * 1e-7))
    if rank < 3:
        notes.append(
            "The tool loses a translation direction here. Bend the elbow or change wrist pitch to move away from the singularity."
        )
    labels = {
        "yaw": "Turntable yaw",
        "shoulder": "Shoulder pitch",
        "elbow": "Elbow pitch",
        "pitch": "Wrist pitch",
        "swivel": "Wrist yaw",
        "roll": "Tool roll",
    }
    controls = [
        {
            "label": labels[key],
            "symbol": f"q{i + 1}",
            "value": float(q[i]),
            "min": float(lo),
            "max": float(hi),
            "unit": "rad",
        }
        for i, (key, (lo, hi)) in enumerate(zip(arm.keys, arm.stops))
    ]
    return {
        "controls": controls,
        "point": point.tolist(),
        "axes": [1, 2],
        "trace": arm.trace(q),
        "chain": ((anchors - base.xpos) @ rot).tolist() + [point.tolist()],
        "equations": _equations(arm, q, point, jac, rank, s["ratio"], units),
        "jacobian": jac.tolist(),
        "singular": rank < 3,
        "notes": notes,
    }
