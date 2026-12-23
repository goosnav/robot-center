"""Chassis-frame five-bar analysis with two independent hip inputs.

Analytic pin closure and derivatives use the same lower intersection as the
driver. A bounded solve projects unreachable targets onto this assembly.
"""

from itertools import product
from math import acos, atan2, cos, degrees, dist, hypot, remainder, sin, tau
from numbers import Real

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares

from .fivebar import Geometry, clamp, command, drive, mount
from .leg_math import _values
from .stride import cycle, phase


def _jacobian(g, q):
    # Differentiating (P-K)² = L² gives (P-K)·P' = (P-K)·K'.
    angles = (q[0] + g.rest, q[1] - g.rest)
    rates = g.upper * np.array([[-cos(a), sin(a)] for a in angles])
    A = np.array(g.endpoint(q)) - g.knees(q)
    return np.linalg.solve(A, np.diag(np.sum(A * rates, axis=1)))


def _inverse(g, goal, hint):
    """Try both intersections about each hip, keeping the actual closed loop."""
    x, z = goal
    choices = []
    for sign, (lo, hi) in zip((1, -1), g.limits):
        dx = sign * g.half - x
        radius = max(1e-12, hypot(dx, z))
        gamma = acos(
            clamp((radius**2 + g.upper**2 - g.lower**2) / (2 * radius * g.upper), -1, 1)
        )
        beta = atan2(dx, -z) - sign * g.rest
        choices.append(
            [clamp(remainder(beta + b, tau), lo, hi) for b in (-gamma, gamma)]
        )

    def score(q):
        return (round(dist(g.endpoint(q), goal), 12), dist(q, hint))

    candidates = [hint, *product(*choices)]
    best = min(candidates, key=score)
    if score(best)[0] < 1e-10:
        return best

    # A constrained projection can lie on a shaft stop or along a folded
    # workspace boundary. Seed small local solves from several regions.
    candidates.extend(product(*(np.linspace(lo, hi, 5) for lo, hi in g.limits)))
    starts = [best, hint, *sorted(candidates, key=score)[:3]]
    for start in starts:
        fit = least_squares(
            lambda q: np.subtract(g.endpoint(q), goal),
            start,
            bounds=np.array(g.limits).T,
            jac=lambda q: _jacobian(g, q),
            ftol=1e-13,
            xtol=1e-13,
            gtol=1e-13,
            max_nfev=65,
        )
        candidates.append(fit.x)
    return min(candidates, key=score)


def _pose(g, d, i, q):
    """Set both passive knees so the two legs of the loop share one pin."""
    x, z = g.endpoint(q)
    for j, (key, k0, k) in enumerate(
        zip(("front", "rear"), g.knees((0, 0)), g.knees(q))
    ):
        prefix = f"leg{i + 1}_{key}_"
        d.joint(prefix + "hip").qpos[0] = q[j]
        start = atan2(k0[0], k0[1] + g.drop)
        lower = atan2(k[0] - x, k[1] - z)
        d.joint(prefix + "knee").qpos[0] = remainder(lower - start - q[j], tau)


def solve(s, m, d, index, inputs=None, target=None, units="in", time=None):
    if (
        s["base"] != "walker"
        or s["linkage"] != "fivebar"
        or type(index) is not int
        or not 0 <= index < s["legs"]
    ):
        raise ValueError("Select a five-bar leg on this walker")
    if units not in ("mm", "in"):
        raise ValueError("Select inches or millimeters")
    if time is not None and (
        not isinstance(time, Real) or isinstance(time, bool) or not 0 <= time <= 30
    ):
        raise ValueError("Gait time must be between 0 and 30 seconds")
    if time is not None and (inputs is not None or target is not None):
        raise ValueError("Gait time replaces joint inputs and target")

    g = Geometry.design(s)
    x0, y = mount(s, index)
    turn = 0.55 if s["task"] == "turn" else 0.0

    def chassis(xz):
        return [float(x0 + xz[0]), float(y), float(xz[1])]

    mj.mj_resetData(m, d)
    q = (
        np.zeros(2)
        if inputs is None
        else np.clip(_values(inputs, 2, "joint"), *np.asarray(g.limits).T)
    )
    if target is not None:
        tx, _, tz = _values(target, 3, "target")
        q = _inverse(g, (tx - x0, tz), q)
    if time is not None:
        d.time = time
        for i in range(s["legs"]):
            pair = command(s, g, i, time, 1.0, turn)
            _pose(g, d, i, pair)
            if i == index:
                q = pair
    else:
        _pose(g, d, index, q)
    drive(s, m, d, 1.0, turn)
    mj.mj_forward(m, d)
    point = chassis(g.endpoint(q))
    base = d.body("base")
    expected = base.xpos + base.xmat.reshape(3, 3) @ point
    if dist(expected, d.geom(f"leg{index + 1}_sole").xpos) > 1e-7:
        raise ValueError("Five-bar solution disagrees with the compiled sole")

    front, rear = g.knees(q)
    chain = [
        point,
        chassis(rear),
        chassis((-g.half, 0.0)),
        chassis((g.half, 0.0)),
        chassis(front),
        point,
    ]
    interval = (0, 0.55) if s["task"] == "jump" else (0.28, 0.28 + 1 / s["frequency"])
    trace = [
        chassis(g.endpoint(command(s, g, index, t, 1.0, turn)))
        for t in np.linspace(*interval, 121)
    ]
    J = _jacobian(g, q)
    equations, notes = _sheet(s, g, index, q, J, target, time, units)
    return {
        "controls": [
            {
                "label": key + " hip",
                "symbol": symbol,
                "unit": "rad",
                "value": float(value),
                "min": lo,
                "max": hi,
            }
            for key, symbol, value, (lo, hi) in zip(
                ("Front", "Rear"), ("q₁", "q₂"), q, g.limits
            )
        ],
        "point": point,
        "axes": [0, 2],
        "trace": trace,
        "chain": chain,
        "jacobian": np.insert(J, 1, 0.0, axis=0).tolist(),
        "singular": bool(np.linalg.matrix_rank(J, tol=g.upper * 1e-6) < 2),
        "equations": equations,
        "notes": notes,
    }


def _sheet(s, g, index, q, J, target, time, units):
    scale = 1 / 0.0254 if units == "in" else 1000
    x0, y = mount(s, index)
    K = g.knees(q)
    P = g.endpoint(q)
    goal = P if target is None else (target[0] - x0, target[2])
    rows = []

    def vector(pair):
        return "(" + ", ".join(f"{v * scale:.4f}" for v in pair) + ")"

    def add(title, formula, values, note):
        rows.append(
            {"title": title, "formula": formula, "values": values, "note": note}
        )

    add(
        "Hip geometry",
        "Hᵢ = (σᵢa, 0),   αᵢ = qᵢ + σᵢα₀,   Kᵢ = Hᵢ − u(sin αᵢ, cos αᵢ)",
        f"a = {g.half * scale:.4f}, u = {g.upper * scale:.4f}, ℓ = {g.lower * scale:.4f} {units}, α₀ = {degrees(g.rest):.3f}°",
        "Measure X and Z from the hip midpoint. Front σ₁ = +1, rear σ₂ = −1. Each input turns one upper link of length u about +Y.",
    )
    add(
        "Forward kinematics",
        "D = K₁ − K₂,   h = √(ℓ² − |D|²/4),   P = (K₁ + K₂)/2 + h(Dᶻ, −Dˣ)/|D|",
        f"K₁ = {vector(K[0])}, K₂ = {vector(K[1])}, P = {vector(P)} {units}",
        f"Both lower links of length ℓ end at P, the lower circle intersection. Add {vector((x0, y, 0))} {units} to (Pˣ, 0, Pᶻ) for chassis coordinates.",
    )
    add(
        "Inverse kinematics",
        "rᵢ = |T − Hᵢ|,   γᵢ = acos((rᵢ² + u² − ℓ²)/(2urᵢ)),   qᵢ = atan2(Hᵢˣ − Tˣ, −Tᶻ) ± γᵢ − σᵢα₀",
        f"T = {vector(goal)} {units}, q₁ = {degrees(q[0]):.3f}°, q₂ = {degrees(q[1]):.3f}°, planar error = {dist(P, goal) * scale:.5f} {units}",
        "Check both signs against the lower intersection and shaft limits. Inputs break ties. A bounded fit approximates inaccessible targets. Lateral reach is fixed.",
    )
    add(
        "Jacobian",
        "Aᵢ = (P − Kᵢ)ᵀ,   Bᵢᵢ = Aᵢ u(−cos αᵢ, sin αᵢ),   J = A⁻¹B,   Ṗ = J q̇,   τ = Jᵀ F",
        f"J = [{vector(J[0])}, {vector(J[1])}] {units}/rad",
        "Rows give X and Z sensitivity to the two hip angles. B is diagonal. Convert lengths to metres for torque in N·m with endpoint force in newtons.",
    )
    add(
        "Transmission",
        "ωₕ = ωₘ / G,   τₕ = η G τₘ,   τ = clamp(kᵥ(ωcmd − ωₕ), ±τₕ)",
        f"G = {s['ratio']:.3f}, hip speed limit = {s['rpm'] * tau / 60:.4f} rad/s, peak torque = {s['torque']:.4f} N·m",
        "The drive limits shaft speed and torque. The passive knees transmit load through the ankle pin.",
    )
    if s["task"] == "jump":
        add(
            "Jump reference",
            "R(t,a,b) = clamp((t − a)/(b − a), 0, 1),   z = −d + LA(R(t,.05,.25) − R(t,.25,.31) − R(t,.31,.35) + R(t,.35,.45))",
            f"d = {g.drop * scale:.4f}, L = {s['lift'] * scale:.4f} {units}, A = {s['amplitude']:.3f}",
            "All hips crouch, extend and recover together. The time arguments are in seconds.",
        )
    else:
        angle = phase(s, index)
        duty = s["duty"]
        step = s["stride"] * (
            (1.5 if index % 2 else 0.45) if s["task"] == "turn" else 1.0
        )
        push = 0.7 * s["lift"] * s["amplitude"] if s["task"] == "run" else 0.0
        add(
            "Foot timing",
            "φ = (f t + φ₀) mod 1,   p = φ/b in stance or (φ − b)/(1 − b) in swing",
            f"f = {s['frequency']:.4g} Hz, φ₀ = {angle:.4g}, b = {duty:.4g}, φ({time or 0:.4g} s) = {cycle(s, index, time or 0):.4g}",
            "Phase below duty b commands stance. Actual contact and flight intervals are measured in simulation.",
        )
        add(
            "Stance and swing",
            "Stance P = (S(½ − p), −d − H sin²(πp)),   swing P = (S(3p² − 2p³ − ½), −d + L sin²(πp))",
            f"S = {step * scale:.4f}, d = {g.drop * scale:.4f}, H = {push * scale:.4f}, L = {s['lift'] * scale:.4f} {units}",
            "The foot sweeps back in stance and returns along a raised arc. Running adds a downward push H.",
        )
    notes = [
        "The trace shows commanded motion with joint stops. Displacement from rest ramps up over the first 0.28 s. Terrain, inertia, tracking error and feedback can change the simulated footfall.",
        "Two independent hip drives position the ankle in a plane. The two knees rotate freely and share a pin at the sole center.",
    ]
    if s["legs"] == 2:
        notes.append(
            "A passive spring lets the biped sole pitch at its center. The kinematic view uses its unloaded angle."
        )
    return rows, notes
