"""Unloaded generated leg kinematics in *motor*, rather than joint, coordinates.

At a free hinge the two series pieces remain collinear in the unloaded pose.
For a one-drive chain the knee spring and cable equilibrate at the same time.
MuJoCo solves the full moving chain, including all flexures, during a trial.
"""

from numbers import Real

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares

from . import morph_leg as limb
from .direct_math import _forward
from .leg_math import _values


def _transmission(s, index):
    """Map motor excursion to roll, hip and knee offsets before joint stops."""
    n = limb.count(s)
    ratio, mix, elastic = limb.cable_parameters(s, s["_morph"][index])
    transform = np.zeros((3, n))
    shared = s["driveMotors"] < s["legs"]
    transform[1, int(n == 3)] = (-1) ** (index // 2) if shared else 1
    if n == 3:
        transform[0, 0] = 1
    if n == 1:
        mix *= elastic / (elastic + limb.knee_spring(s["legGenome"]))
    transform[2] = mix * transform[1]
    transform[2, -1] += ratio
    return transform


def _joints(leg, transform, angles):
    return np.clip(transform @ angles, *np.array(leg.limits).T)


def _forward_motor(leg, transform, angles):
    q = _joints(leg, transform, angles)
    point, jacobian = _forward(leg, q)
    if q[2] != (transform @ angles)[2]:
        jacobian[:, 2] = 0
    return point, jacobian @ transform


def _inverse(leg, transform, hint, limits, target):
    """Search motor space, with both analytic bend planes as initial guesses."""

    def error(u):
        return _forward_motor(leg, transform, u)[0] - target

    def score(u):
        return round(np.linalg.norm(error(u)), 11), np.linalg.norm(u - hint)

    starts = [hint, np.zeros(len(hint))]
    for branch in (1, -1):
        angles = leg.ik(*(target - leg.mount), branch)
        estimate = np.linalg.lstsq(transform, angles, rcond=None)[0]
        starts.append(np.clip(estimate, *limits))
    best = min(starts, key=score)
    if score(best)[0] < 1e-9:
        return best
    fits = [
        least_squares(
            error,
            u,
            jac=lambda v: _forward_motor(leg, transform, v)[1],
            bounds=limits,
            max_nfev=80,
            gtol=1e-12,
        ).x
        for u in [*starts, *limits]
    ]
    return min([*starts, *fits], key=score)


def solve(s, m, d, index, inputs=None, target=None, units="in", time=None):
    if (
        s["base"] != "walker"
        or s["linkage"] != "morph"
        or type(index) is not int
        or not 0 <= index < s["legs"]
    ):
        raise ValueError("Select a generated leg")
    if units not in ("mm", "in"):
        raise ValueError("Select inches or millimeters")
    if time is not None and (
        not isinstance(time, Real)
        or isinstance(time, bool)
        or not 0 <= time <= 30
        or inputs is not None
        or target is not None
    ):
        raise ValueError("Use gait time alone in the range 0 to 30 seconds")
    n = limb.count(s)
    leg = s["_morph"][index]
    shared = s["driveMotors"] < s["legs"]
    motor_index = index % 2 if shared else index
    transform = _transmission(s, index)
    _, _, elastic = limb.cable_parameters(s, leg)
    steering = 0.55 if s["task"] == "turn" else 0.0
    axes = []
    if n == 3:
        axes.append(("roll", "α", "Hip roll"))
    axes.append(("hip", "β", "Side shaft" if shared else "Hip pitch"))
    if n > 1:
        axes.append(
            ("knee_drum", "δ", "Knee drum") if elastic else ("knee", "κ", "Knee pitch")
        )
    limits = np.array(
        [m.joint(f"leg{motor_index + 1}_{name}").range for name, _, _ in axes]
    ).T

    def reference(i, t):
        return np.clip(limb.target(s, i, t, turn=steering), *limits)

    def place(i, angles):
        prefix = f"leg{i + 1}_"
        q = _joints(s["_morph"][i], _transmission(s, i), angles)
        if s["legGenome"]["hipAxis"] == "roll":
            d.joint(prefix + "roll").qpos[0] = q[0]
        d.joint(prefix + "hip").qpos[0] = q[1]
        d.joint(prefix + "knee").qpos[0] = q[2]
        if n > 1 and elastic:
            d.joint(prefix + "knee_drum").qpos[0] = angles[-1]

    mj.mj_resetData(m, d)
    if time is None:
        u = (
            np.zeros(n)
            if inputs is None
            else np.clip(_values(inputs, n, "motor"), *limits)
        )
        if target is not None:
            u = _inverse(leg, transform, u, limits, _values(target, 3, "target"))
        for i in range(motor_index, s["legs"], 2) if shared else [index]:
            place(i, u)
    else:
        d.time = time
        u = reference(motor_index, time)
        for i in range(s["legs"]):
            place(i, reference(i % 2 if shared else i, time))
    limb.drive(s, m, d, 1.0, steering)
    mj.mj_forward(m, d)
    point, J = _forward_motor(leg, transform, u)
    prefix = f"leg{index + 1}_"
    base = d.body("base").xpos
    if np.linalg.norm(point - (d.geom(prefix + "sole").xpos - base)) > 1e-7:
        raise ValueError("Generated endpoint disagrees with compiled sole")
    chain = [
        (d.joint(prefix + row["name"]).xanchor - base).tolist()
        for row in limb.describe(s)
        if not row["name"].endswith("_rocker")
    ]
    chain.append(point.tolist())
    period = 1 / s["frequency"]
    times = (
        np.linspace(0, 0.39, 97)
        if s["task"] == "jump"
        else np.linspace(period, 2 * period, 97)
    )
    trace = [
        _forward_motor(leg, transform, reference(motor_index, t))[0].tolist()
        for t in times
    ]
    equations, notes = _sheet(s, leg, transform, u, point, units)
    return {
        "controls": [
            {
                "label": label,
                "symbol": symbol,
                "unit": "rad",
                "value": float(value),
                "min": float(lo),
                "max": float(hi),
            }
            for (_, symbol, label), value, (lo, hi) in zip(axes, u, limits.T)
        ],
        "point": point.tolist(),
        "axes": [0, 2],
        "trace": trace,
        "chain": chain,
        "jacobian": J.tolist(),
        "singular": bool(np.linalg.matrix_rank(J, tol=(leg.a + leg.b) * 1e-6) < n),
        "equations": equations,
        "notes": notes,
    }


def _sheet(s, leg, transform, u, point, units):
    scale = 1 / 0.0254 if units == "in" else 1000
    rows = []

    def add(title, formula, values, note):
        rows.append(
            {"title": title, "formula": formula, "values": values, "note": note}
        )

    a, b = leg.a * scale, leg.b * scale
    roll, hip, knee = _joints(leg, transform, u)
    matrix = "  ".join(
        "[" + ", ".join(f"{v:.4g}" for v in row) + "]" for row in transform
    )
    add(
        "Motor transmission",
        "q = clip(T u, stops),   Jᵤ = J_q T",
        f"T = {matrix}    q = ({roll:.4f}, {hip:.4f}, {knee:.4f}) rad",
        "The three rows map the listed drives to roll, hip and knee. A stopped knee contributes no motion past its limit.",
    )
    ratio, mix, elastic = limb.cable_parameters(s, leg)
    if elastic and len(u) == 1:
        add(
            "Unloaded passive knee",
            "Kₜ(κ − c βₕ) + Kₖ κ = 0",
            f"Kₜ = {elastic:.4g}, Kₖ = {limb.knee_spring(s['legGenome']):.4g} N m/rad, c = {mix:.4g}",
            "Hip motion tensions the paired lines. The knee spring opposes the line torque. βₕ includes the shaft direction.",
        )
    elif elastic:
        add(
            "Paired lines",
            "τₖ = −Kₜ (κ − r δ − c β)",
            f"Kₜ = {elastic:.4g} N m/rad, r = {ratio:.4g}, c = {mix:.4g}",
            "The unloaded knee balances line tension at zero net torque, within its stops. In motion the drum and knee may lag each other.",
        )
    add(
        "Sagittal chain",
        "x = −a sin h − b sin(h+k),   d = a cos h + b cos(h+k)",
        f"a = {a:.4f}, b = {b:.4f} {units}, h = {leg.hip + hip:.4f}, k = {leg.knee + knee:.4f} rad",
        "Angles include the neutral bend. The two spans include any unloaded inline spring joints.",
    )
    xyz = ", ".join(f"{p * scale:.4f}" for p in point)
    add(
        "Sole center",
        "p = mount + (x, w cos α + d sin α, w sin α − d cos α)",
        f"w = {leg.offset * scale:.4f} {units}, α = {roll:.4f} rad, p = ({xyz}) {units}",
        "w is the signed hip offset. The sole is measured at the center pad, between the digits for a forked foot.",
    )
    add(
        "Inverse position",
        "min ‖p(u) − target‖² subject to motor stops",
        f"{len(u)} independent motor coordinates per selected chain.",
        "Bounded least squares starts from the bent-link solutions and current inputs. A residual indicates the nearest pose found.",
    )
    notes = [
        "The trace uses controller targets at zero external load. Use a trial for sag, inertia, spring deflection, contact and slip."
    ]
    if s["driveMotors"] < s["legs"]:
        notes.append(
            "One motor drives all hips on its side. Successive rows rotate in opposite directions."
        )
    return rows, notes
