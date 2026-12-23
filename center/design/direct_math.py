"""Three-axis sole kinematics on the same bent branches as the simulated legs."""

from math import cos, degrees, pi, sin
from numbers import Real

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares

from . import direct
from .leg_math import _values
from .stride import cycle, phase


def _forward(leg, q):
    roll, hip, knee = q
    h = leg.hip + hip
    h_k = h + leg.knee + knee
    x = -leg.a * sin(h) - leg.b * sin(h_k)
    depth = leg.a * cos(h) + leg.b * cos(h_k)
    c, s = cos(roll), sin(roll)
    y = leg.offset * c + depth * s
    z = leg.offset * s - depth * c
    jacobian = np.array(
        [
            [0, -depth, -leg.b * cos(h_k)],
            [-z, x * s, -leg.b * sin(h_k) * s],
            [y, -x * c, leg.b * sin(h_k) * c],
        ]
    )
    return np.add(leg.mount, [x, y, z]), jacobian


def _inverse(leg, target, hint):
    """Check both roll solutions, then refine a bounded fit for unreachable goals."""

    def residual(q):
        return _forward(leg, q)[0] - target

    def score(q):
        return round(np.linalg.norm(residual(q)), 11), np.linalg.norm(q - hint)

    candidates = [leg.ik(*(target - leg.mount), branch) for branch in (1, -1)]
    best = min(candidates, key=score)
    if score(best)[0] < 1e-9:
        return np.asarray(best)
    limits = np.asarray(leg.limits).T
    fits = [
        least_squares(
            residual,
            start,
            jac=lambda q: _forward(leg, q)[1],
            bounds=limits,
            max_nfev=80,
            gtol=1e-12,
        ).x
        for start in [*candidates, hint, *limits]
    ]
    return min([*fits, hint], key=score)


def solve(s, m, d, index, inputs=None, target=None, units="in", time=None):
    if (
        s["base"] != "walker"
        or s["linkage"] != "rrr"
        or type(index) is not int
        or not 0 <= index < s["legs"]
    ):
        raise ValueError("Select a direct R–R–R leg")
    if units not in ("mm", "in"):
        raise ValueError("Select inches or millimeters")
    if time is not None and (
        not isinstance(time, Real) or isinstance(time, bool) or not 0 <= time <= 30
    ):
        raise ValueError("Gait time must be between 0 and 30 seconds")
    if time is not None and (inputs is not None or target is not None):
        raise ValueError("Gait time replaces the joint inputs and target")
    leg = s["_rrr"][index]
    steering = 0.55 if s["task"] == "turn" else 0.0

    def reference(i, t):
        return s["_rrr"][i].ik(*direct.target(s, i, t, turn=steering))

    def place(i, angles):
        for name, angle in zip(("roll", "hip", "knee"), angles):
            d.joint(f"leg{i + 1}_{name}").qpos[0] = angle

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

    direct.drive(s, m, d, 1.0, steering)
    mj.mj_forward(m, d)
    point, J = _forward(leg, q)
    prefix = f"leg{index + 1}_"
    base = d.body("base").xpos
    if np.linalg.norm(point - (d.geom(prefix + "sole").xpos - base)) > 1e-7:
        raise ValueError("Kinematic endpoint disagrees with the compiled sole")
    chain = [
        (d.joint(prefix + j).xanchor - base).tolist() for j in ("roll", "hip", "knee")
    ]
    chain.append(point.tolist())
    controls = [
        {
            "symbol": symbol,
            "label": label,
            "unit": "rad",
            "value": float(angle),
            "min": lo,
            "max": hi,
        }
        for symbol, label, angle, (lo, hi) in zip(
            "αβκ", ("Hip roll", "Hip pitch", "Knee pitch"), q, leg.limits
        )
    ]
    period = 1 / s["frequency"]
    times = (
        np.linspace(0, 0.39, 97)
        if s["task"] == "jump"
        else np.linspace(period, 2 * period, 97)
    )
    trace = [_forward(leg, reference(index, t))[0].tolist() for t in times]
    equations, notes = _sheet(s, index, leg, q, point, J, target, units, time, steering)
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


def _sheet(s, i, leg, q, point, J, target, units, time, steering):
    scale = 1 / 0.0254 if units == "in" else 1000

    def length(x):
        return f"{x * scale:.4f}"

    def vec(p):
        return "(" + ", ".join(map(length, p)) + ")"

    def angle(x):
        return f"{degrees(x):.2f}°"

    rows = []

    def add(title, formula, values, note):
        rows.append(
            {"title": title, "formula": formula, "values": values, "note": note}
        )

    h, k = leg.hip + q[1], leg.knee + q[2]
    x, y, z = point - leg.mount
    depth = leg.a * cos(h) + leg.b * cos(h + k)
    wanted = point if target is None else target
    add(
        "Joint frames",
        "h = h₀ + β,  k = k₀ + κ",
        f"M = {vec(leg.mount)}, e = {length(leg.offset)}, a = {length(leg.a)}, b = {length(leg.b)} {units}\n"
        f"h₀ = {angle(leg.hip)}, k₀ = {angle(leg.knee)}, h = {angle(h)}, k = {angle(k)}",
        "At mount M the hip rolls by α about X. The signed yoke offset e reaches the hip pitch axis. The thigh a and shank b rotate about successive local Y axes.",
    )
    add(
        "Forward kinematics",
        "x = −a sin h − b sin(h + k)\nD = a cos h + b cos(h + k)\n"
        "y = e cos α + D sin α,  z = e sin α − D cos α\nP = M + (x, y, z)",
        f"D = {length(depth)}, (x, y, z) = {vec([x, y, z])}, P = {vec(point)} {units}",
        "D is the signed depth before roll. P is the center of the ground pad in the chassis frame.",
    )
    add(
        "Inverse kinematics",
        "(x, y, z) = T − M,  D = ±√(y² + z² − e²)\nα = atan2(y, −z) − atan2(e, D)\n"
        "k = sign(k₀) acos((x² + D² − a² − b²)/(2ab))\n"
        "h = atan2(−x, D) − atan2(b sin k, a + b cos k)\nβ = h − h₀,  κ = k − k₀",
        f"T = {vec(wanted)} {units}, α = {angle(q[0])}, β = {angle(q[1])}, κ = {angle(q[2])}",
        "Keep the installed knee bend. Test both depth signs against the joint stops and use the input angles to break ties. If neither fits, minimize Cartesian error numerically within the stops.",
    )
    add(
        "Endpoint Jacobian",
        "Ṗ = Jα α̇ + Jβ β̇ + Jκ κ̇\nJα = (0, −z, y)\nJβ = (−D, x sin α, −x cos α)\n"
        "Jκ = b (−cos(h + k), −sin(h + k) sin α, sin(h + k) cos α)",
        f"Jα = {vec(J[:, 0])}, Jβ = {vec(J[:, 1])}, Jκ = {vec(J[:, 2])} {units}/rad",
        "Multiply each column by its joint rate in rad/s. At D = 0 or sin k = 0 the sole loses one or more independent velocity directions.",
    )
    t = 0.0 if time is None else time
    d = direct.drop(s)
    foot = direct.target(s, i, t, turn=steering)
    notes = [
        "The trace shows ideal joint targets with the chassis fixed. Simulate to measure ground contact, slip and flight under motor limits."
    ]
    if s["task"] == "jump":
        add(
            "Launch law",
            "S = min(0.14d, lift), x = 0, y = e\nz = −d + S (1.5 r₁ − 2.5 r₂ + r₃)",
            f"t = {t:.3f} s, d = {length(d)}, S = {length(min(0.14 * d, s['lift']))}, z = {length(foot[2])} {units}",
            "Each r ramps linearly from zero to one. Crouch at 0–0.18 s, extend at 0.18–0.235 s, hold until 0.30 s, then recover by 0.39 s.",
        )
    else:
        p = cycle(s, i, t)
        duty = s["duty"]
        add(
            "Gait timing",
            "p = (φ + f t) mod 1\nStance p < δ: u = p/δ,  g = ½ − u\n"
            "Swing: u = (p − δ)/(1 − δ)\ng = −½ + u²(3 − 2u) − (1 − δ) u(1 − u)(1 − 2u)/δ",
            f"t = {t:.3f} s, f = {s['frequency']:.3g} Hz, φ = {phase(s, i):.3f} cycles, δ = {duty:.3f}, p = {p:.3f} ({'stance' if p < duty else 'swing'})",
            "The swing cubic joins both stance ends at the same rearward speed. Timing describes commanded phases. The contact timeline measures actual support.",
        )
        add(
            "Sole trajectory",
            "L = stride × amplitude × min(1, 2ft)\nx = Lg(1 − σw),  y = e + Lgw Mx / |My + e|\n"
            "z = −d + H + B,  H = 0 in stance or lift sin²(πu) in swing",
            f"d = {length(d)}, L = {length(s['stride'] * s['amplitude'] * min(1, 2 * t * s['frequency']))}, lift = {length(s['lift'])} {units}, w = {steering:.2f}\n"
            f"Requested (x, y, z) = {vec(foot)} {units}",
            "At full forward command, σ is +1 left or −1 right. Steering w changes stride and lateral placement. "
            + (
                "B = min(0.102d, 0.8 lift) cos(πu) in stance, with opposite sign in swing. Extension through stance produces push-off."
                if s["task"] == "run"
                else "B = 0."
            ),
        )
    speed = s["rpm"] * pi / 30
    add(
        "Servo limits",
        "ω = π n / 30,  c = clip(K (q* − q), −ω, ω)\n"
        "τ = clip((τ₀ / ω)(c − q̇), −τ₀, τ₀)",
        f"K = {direct.POSITION_GAIN:.0f} s⁻¹, n = {s['rpm']:.2f} rpm, ω = {speed:.3f} rad/s, τ₀ = {s['torque']:.3f} N·m",
        "Each servo computes its velocity command c from the joint target q* every 10 ms. The simulation applies the resulting torque against gravity, joint damping and contact forces.",
    )
    if time is None:
        notes.append(
            "Manual joint angles set the displayed pose independently of the gait example at t = 0."
        )
    elif np.linalg.norm(point - leg.mount - foot) > 1e-6:
        notes.append(
            "The requested foot path exceeds the reachable workspace at this time. The pose shows the limited joint commands."
        )
    return rows, notes
