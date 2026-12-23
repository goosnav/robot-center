"""Spatial spider leg equations, pose inspection and inverse positioning."""

from math import cos, degrees, pi, sin
from numbers import Real

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares

from . import spider
from .leg_math import _values
from .stride import cycle, phase

AXES = ("yaw", "hip", "knee")


def _forward(leg, q):
    yaw = leg.yaw + q[0]
    h = spider.FEMUR + q[1]
    hk = h + spider.KNEE + q[2]
    c, s = cos(yaw), sin(yaw)
    radius = leg.c + leg.a * cos(h) + leg.b * cos(hk)
    z = -leg.a * sin(h) - leg.b * sin(hk)
    jacobian = np.array(
        [
            [-radius * s, z * c, -leg.b * sin(hk) * c],
            [radius * c, z * s, -leg.b * sin(hk) * s],
            [0, leg.c - radius, -leg.b * cos(hk)],
        ]
    )
    return np.add(leg.mount, (radius * c, radius * s, z)), jacobian


def _inverse(leg, goal, hint):
    def residual(q):
        return _forward(leg, q)[0] - goal

    def score(q):
        return round(np.linalg.norm(residual(q)), 10), np.linalg.norm(q - hint)

    seeds = [leg.ik(*(goal - leg.mount), sign) for sign in (1, -1)]
    best = min(seeds, key=score)
    if score(best)[0] < 1e-9:
        return best
    # At a shaft stop the closest configuration can bend the knee to
    # compensate. Project in Cartesian space rather than clipping each axis.
    bounds = np.asarray(leg.limits).T
    candidates = [*seeds, hint, *bounds]
    refined = [
        least_squares(
            residual,
            start,
            jac=lambda q: _forward(leg, q)[1],
            bounds=bounds,
            max_nfev=80,
            gtol=1e-12,
        ).x
        for start in candidates
    ]
    return min(candidates + refined, key=score)


def solve(s, m, d, index, inputs=None, target=None, units="in", time=None):
    if (
        s["base"] != "walker"
        or s["linkage"] != "spider"
        or type(index) is not int
        or not 0 <= index < s["legs"]
    ):
        raise ValueError("Select a spider leg")
    if units not in ("in", "mm"):
        raise ValueError("Select inches or millimeters")
    if time is not None:
        if not isinstance(time, Real) or isinstance(time, bool) or not 0 <= time <= 30:
            raise ValueError("Gait time must be between 0 and 30 seconds")
        if inputs is not None or target is not None:
            raise ValueError("Gait time replaces the joint inputs and target")

    leg = s["_spider"][index]
    steering = 0.55 if s["task"] == "turn" else 0.0

    def reference(i, t):
        return s["_spider"][i].ik(*spider.target(s, i, t, turn=steering))

    def place(i, q):
        for axis, v in zip(AXES, q):
            d.joint(f"leg{i + 1}_{axis}").qpos[0] = v

    mj.mj_resetData(m, d)
    if time is not None:
        d.time = time
        for i in range(s["legs"]):
            place(i, reference(i, time))
        q = reference(index, time)
    else:
        q = (
            np.zeros(3)
            if inputs is None
            else np.clip(_values(inputs, 3, "joint"), *np.asarray(leg.limits).T)
        )
        if target is not None:
            target = _values(target, 3, "target")
            q = _inverse(leg, target, q)
        place(index, q)
    spider.drive(s, m, d, 1.0, steering)
    mj.mj_forward(m, d)
    point, J = _forward(leg, q)
    base = d.body("base").xpos
    prefix = f"leg{index + 1}_"
    if np.linalg.norm(d.geom(prefix + "sole").xpos - base - point) > 1e-7:
        raise ValueError("Spider endpoint disagrees with the compiled sole")
    chain = [(d.joint(prefix + name).xanchor - base).tolist() for name in AXES]
    chain.append(point.tolist())
    controls = [
        {
            "symbol": symbol,
            "label": label,
            "unit": "rad",
            "value": float(v),
            "min": low,
            "max": high,
        }
        for symbol, label, v, (low, high) in zip(
            "αβκ", ("Coxa yaw", "Femur pitch", "Knee pitch"), q, leg.limits
        )
    ]
    period = 1 / s["frequency"]
    times = (
        np.linspace(0, 0.42, 97)
        if s["task"] == "jump"
        else np.linspace(period, 2 * period, 97)
    )
    trace = [_forward(leg, reference(index, t))[0].tolist() for t in times]
    equations, notes = _sheet(s, index, leg, q, point, J, target, time, units, steering)
    return {
        "controls": controls,
        "point": point.tolist(),
        "axes": [0, 2],
        "trace": trace,
        "chain": chain,
        "jacobian": J.tolist(),
        "singular": bool(np.linalg.matrix_rank(J, tol=(leg.a + leg.b) * 1e-6) < 3),
        "equations": equations,
        "notes": notes,
    }


def _sheet(s, i, leg, q, point, J, target, time, units, turn):
    def length(v):
        return f"{v * (1 / 0.0254 if units == 'in' else 1000):.4f}"

    def vector(p):
        return "(" + ", ".join(map(length, p)) + ")"

    def angle(x):
        return f"{degrees(x):.2f}°"

    rows = []

    def add(title, formula, values, note):
        rows.append(
            {"title": title, "formula": formula, "values": values, "note": note}
        )

    h, k = spider.FEMUR + q[1], spider.KNEE + q[2]
    radius = leg.c + leg.a * cos(h) + leg.b * cos(h + k)
    add(
        "Mount and joint frames",
        "θ = θ₀ + α,  h = h₀ + β,  k = k₀ + κ",
        f"M = {vector(leg.mount)}, c = {length(leg.c)}, a = {length(leg.a)}, b = {length(leg.b)} {units}\n"
        f"θ₀ = {angle(leg.yaw)}, h₀ = {angle(spider.FEMUR)}, k₀ = {angle(spider.KNEE)}",
        "The coxa c yaws around the vertical axis at M. The femur a and tibia b pitch downward in the moving radial plane. Angles are increments from the neutral assembly.",
    )
    add(
        "Forward kinematics",
        "R = c + a cos h + b cos(h+k)\nz = −a sin h − b sin(h+k)\nP = M + (R cos θ, R sin θ, z)",
        f"R = {length(radius)}, z = {length(point[2])}, P = {vector(point)} {units}",
        "R measures the signed radial distance from the yaw axis. P is the sole center in chassis coordinates.",
    )
    add(
        "Inverse kinematics",
        "(x,y,z) = T − M,  σ = ±1,  r = σ√(x²+y²) − c\n"
        "θ = atan2(σy, σx),  k = acos((r²+z²−a²−b²)/(2ab))\n"
        "h = atan2(−z,r) − atan2(b sin k, a+b cos k)",
        f"T = {vector(point if target is None else target)} {units}, α = {angle(q[0])}, β = {angle(q[1])}, κ = {angle(q[2])}",
        "Both radial directions are checked against shaft limits on the bent-knee branch. An out-of-reach target gets a bounded least-squares fit.",
    )
    add(
        "Endpoint Jacobian",
        "Ṗ = Jα α̇ + Jβ β̇ + Jκ κ̇\nJα = R (−sin θ, cos θ, 0)\n"
        "Jβ = (z cos θ, z sin θ, c−R)\nJκ = −b (sin(h+k) cos θ, sin(h+k) sin θ, cos(h+k))",
        f"Jα = {vector(J[:, 0])}, Jβ = {vector(J[:, 1])}, Jκ = {vector(J[:, 2])} {units}/rad",
        "The sole loses an independent velocity direction when R or sin k vanishes.",
    )
    t = 0 if time is None else time
    command = spider.target(s, i, t, turn=turn)
    if s["task"] == "jump":
        add(
            "Launch law",
            "S = min(0.2d, lift),  z = −d + S (r₁ − 2r₂ + r₃)",
            f"t = {t:.3f} s, d = {length(spider.drop(s))}, z = {length(command[2])} {units}",
            "Each ramp rises from zero to one. Crouch during 0–0.18 s, launch during 0.18–0.245 s and recover during 0.30–0.42 s.",
        )
    else:
        p = cycle(s, i, t)
        add(
            "Gait timing",
            "p = (φ + f t) mod 1\nStance p < δ: u = p/δ, g = ½ − u\nSwing: u = (p−δ)/(1−δ), g = −½ + u²(3−2u) − (1−δ)u(1−u)(1−2u)/δ",
            f"φ = {phase(s, i):.3f} cycles, f = {s['frequency']:.3f} Hz, δ = {s['duty']:.3f}, t = {t:.3f} s, p = {p:.3f}",
            "The foot sweeps backward in stance. The cubic swing joins both ends at the same speed. Alternating diagonals on six legs give two tripods.",
        )
        add(
            "Sole trajectory",
            "L = stride × amplitude × min(1, 2ft)\nΔ(x,y) = Lg ((1,0) + w(−Y,X)/√(X²+Y²))\n"
            "z = −d + H + B,  H = 0 in stance or lift sin²(πu) in swing",
            f"d = {length(spider.drop(s))}, w = {turn:.2f}, command relative to M = {vector(command)} {units}",
            "At full forward speed, steering w adds a tangential shift around the neutral horizontal foot position (X,Y) in the chassis frame. "
            + (
                "Push-off B = min(0.13d,0.8 lift) cos(πu) in stance with opposite sign in swing."
                if s["task"] == "run"
                else "B = 0."
            ),
        )
    add(
        "Servo limits",
        "ω = π n / 30, cᵥ = clip(K (q* − q), −ω, ω)\nτ = clip((τ₀ / ω)(cᵥ − q̇), −τ₀, τ₀)",
        f"n = {s['rpm']:.2f} rpm, K = {spider.POSITION_GAIN:.0f} s⁻¹, ω = {s['rpm'] * pi / 30:.3f} rad/s, τ₀ = {s['torque']:.3f} N·m",
        "The controller samples joint position at 100 Hz. Gravity and contact forces can cause tracking error.",
    )
    notes = [
        "The fixed-chassis trace shows joint targets. Simulate to measure foot loading, clearance and slip."
    ]
    if time is None:
        notes.append(
            "Manual joint angles set this pose independently of the trajectory example at time zero."
        )
    elif np.linalg.norm(point - leg.mount - command) > 1e-6:
        notes.append(
            "The commanded foot path exceeds the workspace. The displayed target is limited by the joints."
        )
    return rows, notes
