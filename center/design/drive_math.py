"""Ideal differential drive kinematics, with SI inputs and a one-second body path."""

from math import ceil, cos, degrees, isfinite, pi, sin
from numbers import Real

import mujoco as mj

from . import mobile


def _vector(values, n):
    if (
        not hasattr(values, "__len__")
        or len(values) != n
        or any(
            isinstance(x, bool) or not isinstance(x, Real) or not isfinite(x)
            for x in values
        )
    ):
        raise ValueError(f"Expected {n} finite drive values")
    return tuple(map(float, values))


def _path(v, yaw):
    # The half-angle form avoids both subtraction near zero and a turning
    # radius that diverges as the two wheel rates approach equality.
    samples = min(720, max(60, ceil(abs(yaw) * 24 / pi)))
    path = []
    for i in range(samples + 1):
        t = i / samples
        half = yaw * t / 2
        chord = v * t * (sin(half) / half if half else 1)
        path.append([chord * cos(half), chord * sin(half), 0.0])
    return path


def solve(s, m, d, index, inputs=None, target=None, units="in"):
    """Solve the sole drive pair. The arm or leg selection has no effect here."""
    if s["base"] not in ("wheels", "tracks"):
        raise ValueError("Choose a wheeled or tracked base")
    if units not in ("in", "mm"):
        raise ValueError("Choose inches or millimeters")

    nominal, width, gauge, _ = mobile._layout(s)
    span = 2 * gauge
    linked = s["base"] == "tracks" and s["belt"]
    # For a linked belt the driven rim touches the inner face of the shoe.
    # The wheel radius setting includes the shoe thickness.
    radius = float(m.geom("left_wheel0_rim").size[0]) if linked else nominal
    if radius <= 0 or span <= 0:
        raise ValueError("The drive radius and track width must be positive")
    actuators = [m.actuator(side + "_drive") for side in ("left", "right")]
    ranges = [tuple(map(float, a.ctrlrange)) for a in actuators]
    wmax = min(min(-lo, hi) for lo, hi in ranges)
    if wmax <= 0:
        raise ValueError("Both drives must permit motion in both directions")

    notes = [
        "Ideal rolling on level ground. Load, acceleration and traction affect actual travel."
    ]
    if s["base"] == "tracks":
        notes.append(
            "Skid steering requires lateral slip. The effective turning width varies with terrain."
        )
        if linked:
            notes.append(
                "Belt speed uses the drive rim. Shoe articulation and sprocket slip are omitted."
            )
    if target is not None:
        desired_v, desired_yaw, lateral = _vector(target, 3)
        if lateral:
            notes.append(
                "The drive has no independent lateral control. The third velocity remains zero."
            )
        requested = [
            (desired_v + sign * gauge * desired_yaw) / radius for sign in (-1, 1)
        ]
    elif inputs is not None:
        requested = _vector(inputs, 2)
    else:
        requested = (0.4 * wmax, 0.75 * wmax)

    scale = 1.0
    if target is not None:
        for rate, (lo, hi) in zip(requested, ranges):
            if not isfinite(rate):
                raise ValueError("Target velocity is too large")
            if rate > hi or rate < lo:
                scale = min(scale, (hi if rate > hi else lo) / rate)
        if scale < 1 - 1e-12:
            notes.append(
                f"Speed limit reached. Both rates scaled to {scale:.2%} to preserve curvature."
            )
    rates = [
        min(hi, max(lo, rate * scale)) for rate, (lo, hi) in zip(requested, ranges)
    ]
    if target is None and any(x != y for x, y in zip(rates, requested)):
        notes.append(
            "Requested drive rates were clipped to their individual actuator limits."
        )
    controls = []
    part = "sprocket" if linked else ("wheel" if s["base"] == "wheels" else "roller")
    for a, rate, (lo, hi), side in zip(actuators, rates, ranges, ("Left", "Right")):
        d.ctrl[a.id] = rate
        controls.append(
            {
                "label": f"{side} {part}",
                "symbol": "ω" + side[0],
                "value": rate,
                "min": lo,
                "max": hi,
                "unit": "rad/s",
            }
        )
    mj.mj_forward(m, d)
    left, right = rates
    v = radius * (left + right) / 2
    yaw = (radius / span) * (right - left)
    trace = _path(v, yaw)
    x, y, _ = trace[-1]
    jacobian = [[radius / 2, radius / 2], [-radius / span, radius / span], [0.0, 0.0]]

    k = 1 / 0.0254 if units == "in" else 1000
    r, b = radius * k, span * k
    velocity = v * k
    goal_v, goal_yaw = (desired_v, desired_yaw) if target is not None else (v, yaw)
    equations = [
        {
            "title": "Drive geometry",
            "formula": "b = W + 2(0.58 w + c)"
            + ("   r = R − shoe thickness" if linked else "   r = R"),
            "values": f"b = {s['width'] * k:.4g} + 2(0.58 × {width * k:.4g} + {0.003 * k:.4g}) = {b:.4g} {units}   R = {nominal * k:.4g} {units}   r = {r:.4g} {units}",
            "note": "W is chassis width, w is rim width and c is mounting clearance. b spans the two drive centerlines.",
        },
        {
            "title": "Forward kinematics",
            "formula": "v = r(ωL + ωR)/2   Ω = r(ωR − ωL)/b",
            "values": f"v = {r:.4g} × ({left:.4g} + {right:.4g})/2 = {velocity:.4g} {units}/s   Ω = {r:.4g} × ({right:.4g} − {left:.4g})/{b:.4g} = {yaw:.4g} rad/s = {degrees(yaw):.4g}°/s",
            "note": "Shaft rates use rad/s. Positive speed goes forward along +X. Positive yaw turns left about +Z.",
        },
        {
            "title": "Inverse kinematics",
            "formula": "ωL = (v − bΩ/2)/r   ωR = (v + bΩ/2)/r",
            "values": f"({goal_v * k:.4g} {units}/s, {degrees(goal_yaw):.4g}°/s) → ({(goal_v - gauge * goal_yaw) / radius:.4g}, {(goal_v + gauge * goal_yaw) / radius:.4g}) rad/s",
            "note": "Yaw is converted to radians per second before solving. These rates precede speed limiting.",
        },
        {
            "title": "Speed limits",
            "formula": "|v| + (b/2)|Ω| ≤ r ωmax",
            "values": f"ωmax = {wmax:.4g} rad/s   vmax = {r * wmax:.4g} {units}/s   |Ω|max = {degrees(2 * r * wmax / b):.4g}°/s",
            "note": "The straight and in-place limits are separate extremes at the selected reduction.",
        },
        {
            "title": "Velocity Jacobian",
            "formula": "[v, Ω]ᵀ = J [ωL, ωR]ᵀ   J = [[r/2, r/2], [−r/b, r/b]]",
            "values": f"J = [[{r / 2:.4g}, {r / 2:.4g}], [−{r / b:.4g}, {r / b:.4g}]]   det J = {r * r / b:.4g} {units}",
            "note": f"Row one gives {units}/s and row two gives rad/s. Independent rates control speed and yaw. Lateral speed is constrained.",
        },
        {
            "title": "Constant-rate path",
            "formula": "θ = Ωt   x = vt sin(θ)/θ   y = vt (1 − cos(θ))/θ",
            "values": f"t = 1 s   (x, y) = ({x * k:.4g}, {y * k:.4g}) {units}   θ = {degrees(yaw):.4g}°",
            "note": "The origin is the initial chassis center on the ground. At zero yaw the straight-line limit is x = vt, y = 0.",
        },
    ]
    return {
        "controls": controls,
        "point": [v, yaw, 0.0],
        "axes": [0, 1],
        "trace": trace,
        "chain": [],
        "equations": equations,
        "jacobian": jacobian,
        # det J = r²/b > 0 for every admissible assembly, including rest.
        "singular": False,
        "notes": notes,
    }
