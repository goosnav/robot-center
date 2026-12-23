"""Chassis-frame leg kinematics on the assembly branch used by the MJCF.

The endpoint is the center of the named sole box. Slides are measured in
metres, drive angles in radians. Only the strings on the equation sheet use
the operator's display units.
"""

import math
from numbers import Real

import mujoco as mj
import numpy as np
from scipy.optimize import minimize_scalar

from .linkage import synthesize
from .walker import COMPOUND, _phase, drive


def _prefix(i):
    return f"leg{i + 1}_"


def _shaft(s, i):
    n = s["driveMotors"]
    return i if i < n else (0 if n == 1 else i % 2)


def _joint(i):
    return ("hip", "knee", "rocker")[i] if i < 3 else "pivot" + str(i)


def _wrap(q):
    return math.remainder(q, math.tau)


def _lever(a, b, p):
    v = b - a
    return (p - a) @ v / (v @ v)


def _velocity(links, output, crank_rate):
    """Differentiate both squared-length constraints for each new node."""
    zero = np.zeros(2)
    rates = [(zero, crank_rate)]

    def velocity(i, p):
        if i < 0:
            return zero
        member = links[i]
        t = _lever(member.start[0], member.end[0], p)
        a, b = rates[i]
        return a + t * (b - a)

    for i in range(1, len(links), 2):
        first, second = links[i : i + 2]
        p, q, r = first.start[0], second.start[0], first.end[0]
        dp = velocity(first.parent, p)
        dq = velocity(second.parent, q)
        a, b = r - p, r - q
        dr = np.linalg.solve([a, b], [a @ dp, b @ dq])
        rates.extend([(dp, dr), (dq, dr)])
    return velocity(len(links) - 2, output)


def _pose(s, d, i, q, u):
    """Map one shaft rotation to all hinge and slider coordinates of a leg."""
    name = _prefix(i)
    d.joint(name + "hip").qpos[0] = q
    if s["linkage"] not in COMPOUND:
        d.joint(name + "knee").qpos[0] = -q
        if s["linkage"] == "parallel":
            d.joint(name + "rocker").qpos[0] = q
        elif s["linkage"] == "serial":
            d.joint(name + "extension").qpos[0] = u
        return
    phi = _phase(s, i)
    links, output = synthesize(s, phi + q)
    reference, start = synthesize(s, phi)
    rotations = [q]
    for j in range(1, len(links)):
        initial, live = reference[j], links[j]
        a = initial.end[0] - initial.start[0]
        b = live.end[0] - live.start[0]
        # Positive right-hand Y rotation is clockwise in the XZ plane.
        angle = math.atan2(a[1] * b[0] - a[0] * b[1], a @ b)
        parent = rotations[live.parent] if live.parent >= 0 else 0.0
        d.joint(name + _joint(j)).qpos[0] = _wrap(angle - parent)
        rotations.append(angle)
    dx, dz = output[0] - start[0]
    d.joint(name + "guide").qpos[0] = dx
    d.joint(name + "carriage").qpos[0] = dz


class Locus:
    """The planar endpoint as a function of shaft angle and slide offset."""

    def __init__(self, s, i, home):
        self.spec = s
        self.phase = _phase(s, i)
        self.radius = s["crank"]
        self.y = home[1]
        self.compound = s["linkage"] in COMPOUND
        if self.compound:
            _, path = synthesize(s, self.phase)
        else:
            theta = np.r_[self.phase, np.linspace(0, math.tau, 97)]
            path = -self.radius * np.column_stack([np.sin(theta), np.cos(theta)])
        self.offset = home[[0, 2]] - path[0]
        self.path = path[1:] + self.offset

    def evaluate(self, q, u=0.0):
        theta = q + self.phase
        if self.compound:
            links, output = synthesize(self.spec, theta)
            xz = output[0]
        else:
            links = None
            xz = -self.radius * np.array([math.sin(theta), math.cos(theta)])
        x, z = xz + self.offset
        return np.array([x, self.y, z + u]), links, xz

    def inverse(self, target, hint, bounds):
        """Minimize XZ distance. Y is fixed throughout each leg's motion."""
        goal = target[[0, 2]]
        options = []

        def add(angle):
            q = _wrap(angle - self.phase)
            pt = self.evaluate(q)[0]
            u = min(bounds[1], max(bounds[0], target[2] - pt[2]))
            pt[2] += u
            error = np.linalg.norm(pt[[0, 2]] - goal)
            change = abs(_wrap(q - hint[0])) + abs(u - hint[1]) / self.radius
            options.append((round(error, 10), change, q, u))

        if self.compound:
            # Bracket every sampled local minimum on the closed curve. Refine
            # against the actual dyad equations, never an interpolated polygon.
            dist = np.sum((self.path[:-1] - goal) ** 2, axis=1)
            minima = np.where((dist <= np.roll(dist, 1)) & (dist <= np.roll(dist, -1)))[
                0
            ]
            step = math.tau / len(dist)

            def objective(theta):
                point = self.evaluate(theta - self.phase)[0]
                return float(np.sum((point[[0, 2]] - goal) ** 2))

            for j in minima:
                angle = j * step
                opt = minimize_scalar(
                    objective,
                    bounds=(angle - step, angle + step),
                    method="bounded",
                    options={"xatol": 1e-11},
                )
                add(opt.x)
        else:
            # Each boundary of the telescopic workspace is a translated
            # circle or the vertical tangent at either lateral extremum.
            dx = self.offset[0] - target[0]
            for u in bounds:
                add(math.atan2(dx, self.offset[1] + u - target[2]))
            if bounds[0] != bounds[1]:
                a = math.asin(max(-1, min(1, dx / self.radius)))
                add(a)
                add(math.pi - a)
                add(math.pi * 0.5)
                add(-math.pi * 0.5)
        add(self.phase + hint[0])
        return min(options)[2:]


def _reference_drive(s, m, d):
    drive(s, m, d, 1.0, 0.55 if s["task"] == "turn" else 0.0)


def _gait(s, m, time):
    """Integrate unloaded motor rates with the same command period as trial()."""
    elapsed = 0.0
    d = mj.MjData(m)
    actuators = s["driveMotors"]
    slots = m.jnt_qposadr[m.actuator_trnid[:actuators, 0]]
    gears = m.actuator_gear[:actuators, 0]
    while elapsed < time:
        h = min(0.01, time - elapsed)
        d.time = elapsed
        _reference_drive(s, m, d)
        d.qpos[slots] += h * d.ctrl[:actuators] / gears
        elapsed += h
    return d.qpos[slots]


def _joint_path(d, name, links, serial):
    def anchor(key):
        return d.joint(name + key).xanchor

    if links is None:
        return [anchor("hip"), anchor("knee")] + (
            [anchor("extension")] if serial else []
        )
    # An arm emerging from a grounded rocker receives motion across the
    # closure pin. Include that pin instead of drawing through the pivot.
    nodes = {0: [anchor("hip")]}
    for i in range(1, len(links), 2):
        a, b = links[i].parent, links[i + 1].parent
        nodes[i] = nodes[a] + [anchor(_joint(i))]
        nodes[i + 1] = (
            nodes[b] + [anchor(_joint(i + 1))]
            if b >= 0
            else nodes[i] + [d.geom(name + _joint(i + 1) + "_link_axle").xpos]
        )
    return nodes[len(links) - 2] + [anchor("carriage")]


def _values(values, n, label):
    if not isinstance(values, (list, tuple, np.ndarray)) or len(values) != n:
        raise ValueError(f"Expected {n} {label} values")
    if any(not isinstance(x, Real) or isinstance(x, bool) for x in values):
        raise ValueError(f"Invalid {label} values")
    arr = np.asarray(values, dtype=float)
    if arr.shape != (n,) or not np.isfinite(arr).all():
        raise ValueError(f"Invalid {label} values")
    return arr


def solve(s, m, d, index, inputs=None, target=None, units="in", time=None):
    """Set the FK or nearest IK pose and return a display-ready derivation."""
    if s["base"] != "walker" or type(index) is not int or not 0 <= index < s["legs"]:
        raise ValueError("Select a leg on this walker")
    if units not in ("mm", "in"):
        raise ValueError("Select inches or millimeters")
    if time is not None and (
        not isinstance(time, Real) or isinstance(time, bool) or not 0 <= time <= 30
    ):
        raise ValueError("Gait time must be between 0 and 30 seconds")
    if time is not None and (target is not None or inputs is not None):
        raise ValueError("Gait time replaces the joint inputs and target")
    name = _prefix(index)
    serial = s["linkage"] == "serial"
    powered = serial and index + s["legs"] < s["driveMotors"]
    bounds = m.joint(name + "extension").range if powered else (0.0, 0.0)
    hint = np.zeros(2)
    if inputs is not None:
        n = 2 if powered else 1
        hint[:n] = _values(inputs, n, "joint")
    q, u = _wrap(hint[0]), min(bounds[1], max(bounds[0], hint[1]))
    selected = _shaft(s, index)
    coupled = [i for i in range(s["legs"]) if _shaft(s, i) == selected]
    mj.mj_resetData(m, d)
    mj.mj_forward(m, d)
    base = d.body("base")

    def local(x):
        return base.xmat.reshape(3, 3).T @ (x - base.xpos)

    locus = Locus(s, index, local(d.geom(name + "sole").xpos))
    if target is not None:
        target = _values(target, 3, "target")
        q, u = locus.inverse(target, hint, bounds)
    if time is not None:
        rates = _gait(s, m, time)
        q = _wrap(rates[selected])
        for i in range(s["legs"]):
            slide = 0.0
            if serial and i + s["legs"] < s["driveMotors"]:
                limits = m.joint(_prefix(i) + "extension").range
                slide = float(np.clip(rates[i + s["legs"]], *limits))
            if i == index:
                u = slide
            _pose(s, d, i, _wrap(rates[_shaft(s, i)]), slide)
    else:
        for i in coupled:
            _pose(s, d, i, q, u if i == index else 0.0)
    d.time = time or 0.0
    _reference_drive(s, m, d)
    mj.mj_forward(m, d)
    point, links, xz = locus.evaluate(q, u)
    if np.linalg.norm(point - local(d.geom(name + "sole").xpos)) > 1e-7:
        raise ValueError("Kinematic endpoint disagrees with the compiled sole")
    theta = q + locus.phase
    rate = locus.radius * np.array([-math.cos(theta), math.sin(theta)])
    if locus.compound:
        rate = _velocity(links, xz, rate)
    J = np.array([[rate[0], 0.0], [0.0, 0.0], [rate[1], 1.0]])[:, : 2 if powered else 1]
    controls = [
        {
            "symbol": "q",
            "label": f"Drive {selected + 1}",
            "unit": "rad",
            "value": float(q),
            "min": -math.pi,
            "max": math.pi,
        }
    ]
    if powered:
        controls.append(
            {
                "symbol": "u",
                "label": "Slide lift",
                "unit": "m",
                "value": float(u),
                "min": float(bounds[0]),
                "max": float(bounds[1]),
            }
        )
    trace = np.insert(locus.path, 1, locus.y, axis=1)
    trace[:, 2] += u
    chain = [local(x).tolist() for x in _joint_path(d, name, links, serial)]
    chain.append(point.tolist())
    singular = np.linalg.matrix_rank(J, tol=locus.radius * 1e-6) < len(controls)
    equations, notes = _sheet(
        s,
        index,
        locus,
        q,
        u,
        links,
        xz,
        point,
        rate,
        d.ctrl[selected],
        powered,
        coupled,
        target,
        time,
        units,
    )
    return {
        "controls": controls,
        "point": point.tolist(),
        "axes": [0, 2],
        "trace": trace.tolist(),
        "chain": chain,
        "jacobian": J.tolist(),
        "singular": bool(singular),
        "equations": equations,
        "notes": notes,
    }


def _sheet(
    s,
    index,
    locus,
    q,
    u,
    links,
    xz,
    point,
    rate,
    command,
    powered,
    coupled,
    target,
    time,
    units,
):
    scale = 1 / 0.0254 if units == "in" else 1000.0
    digits = 4 if units == "in" else 2

    def length(x):
        return f"{scale * x:.{digits}f}"

    def vector(pair):
        return "(" + ", ".join(length(x) for x in pair) + ") " + units

    def angle(q):
        return f"{math.degrees(q):.2f}°"

    equations = []

    def add(title, formula, values, note):
        equations.append(
            {"title": title, "formula": formula, "values": values, "note": note}
        )

    phi = locus.phase
    theta = phi + q
    r = locus.radius
    notes = [
        "The point is the sole center in the chassis frame. Ground contact, loads and collisions require a physics trial."
    ]
    shaft = _shaft(s, index)
    numbers = ", ".join(str(i + 1) for i in coupled)
    add(
        "Shaft and mounting phase",
        "θ = q + φ",
        f"{angle(theta)} = {angle(q)} + {angle(phi)}",
        f"Drive {shaft + 1} rotates {'leg' if len(coupled) == 1 else 'legs'} {numbers} together. "
        + (
            "All cranks start at 180° for launch."
            if s["task"] == "jump"
            else f"φ = row × 180° + side × (180° + {angle(s['phase'])}), counting from zero."
        ),
    )
    add(
        "Drive reduction",
        "α = g q, n = n₀ / g",
        f"α = {angle(q * s['ratio'])}, g = {s['ratio']:.3f}, n = {s['rpm']:.2f} rpm",
        "α is the motor shaft travel for the displayed crank turn. The reduction g converts the motor speed n₀ to the output limit n.",
    )
    speed = min(s["frequency"] * math.tau, s["rpm"] * math.tau / 60)
    if s["task"] == "jump":
        speed = math.tau * s["rpm"] / 60
        add(
            "Launch law",
            "q̇ = 0 before 0.18 s, then ω clip(min(A, 3(π − q)), −1, 1)",
            f"ω = {math.degrees(speed):.1f}°/s, A = {s['amplitude']:.3f}, "
            f"q̇ = {math.degrees(command):.1f}°/s",
            "Hold for 0.18 s. Drive all cranks together from the crouch, then brake near a half turn.",
        )
    else:
        steering = (-0.55 if shaft % 2 == 0 else 0.55) if s["task"] == "turn" else 0.0
        gain = 0.42 * (s["amplitude"] - 0.8)
        # A shared shaft follows the phase at the driven hip. Followers may
        # have another mounting phase even though the shaft angle is common.
        driver_phase = _phase(s, shaft)
        add(
            "Gait rate",
            "θᵈ = q + φᵈ, q̇ = ω clip((v ± w)(1 + k cos θᵈ), −1, 1)",
            f"θᵈ = {angle(q + driver_phase)}, ω = {math.degrees(speed):.1f}°/s, v ± w = {1 + steering:.2f}, k = {gain:.3f}, q̇ = {math.degrees(command):.1f}°/s",
            f"Timing uses the driven hip on leg {shaft + 1} with φᵈ = {angle(driver_phase)}. "
            f"ω = min(2πf, 2πn/60) at f = {s['frequency']:.3g} Hz. k = 0.42(A − 0.8) at amplitude A = {s['amplitude']:.3g}. "
            "v is the forward command and w the turn command. Left drives use v − w, right drives v + w.",
        )
    if time is None:
        notes.append(
            "The angle sweep holds independent drives fixed. The trace covers one crank turn."
            + (" The slide stays at its selected position." if powered else "")
        )
    else:
        add(
            "Synchronized drive",
            "q(t + Δt) = q(t) + Δt q̇(t)",
            f"t = {time:.3f} s, Δt ≤ 0.010 s, q = {angle(q)}",
            "Integrate the drive commands at 100 Hz from rest, wrapping displayed angles to one turn.",
        )
        notes.append(
            "Time assumes ideal speed tracking on an unloaded chassis. Learned corrections and object handling are excluded."
        )
    if s["task"] in ("carry", "pick", "reach"):
        notes.append(
            "Manipulation uses the straight walking reference here. Simulate for arm and object feedback."
        )
    add(
        "Crank pin",
        "C = (−r sin θ, −r cos θ)",
        f"r = {length(r)} {units}, C = {vector([-r * math.sin(theta), -r * math.cos(theta)])}",
        "Components are X and Z relative to the hip. Positive rotation about +Y moves the low pin rearward.",
    )
    if links is not None:
        # Express the synthesized topology itself, including where a pivot
        # attaches along an earlier bar. Two similar-looking loops can be
        # driven by different moving links.
        origin = links[0].start[0]
        add(
            "Crank attachment",
            "H = (0.4 L, 0), P₁ = H + C",
            f"L = {length(s['upper'])} {units}, H = {vector(origin)}, P₁ = {vector(links[0].end[0])}",
            "All loop coordinates share the linkage frame. H is the crank center. L is the upper link setting.",
        )

        def sub(i):
            return str(i).translate(str.maketrans("12345", "₁₂₃₄₅"))

        def attachment(link):
            if link.parent < 0:
                return vector(link.start[0])
            member = links[link.parent]
            t = _lever(member.start[0], member.end[0], link.start[0])
            if link.parent == 0:
                return "H + C" if t == 1 else f"H + {t:.3g} C"
            j = sub((link.parent + 1) // 2)
            anchor = ("P" if link.parent % 2 else "Q") + j
            return f"{anchor} + {t:.3g}(R{j} − {anchor})"

        for k in range(1, len(links), 2):
            p, b, tip = links[k].start[0], links[k + 1].start[0], links[k].end[0]
            a = np.linalg.norm(tip - p)
            span = np.linalg.norm(b - p)
            normal = np.array([b[1] - p[1], p[0] - b[0]]) / span
            sign = "+" if normal @ (tip - p) > 0 else "−"
            j = sub((k + 1) // 2)
            add(
                f"Loop {(k + 1) // 2}",
                f"P{j} = {attachment(links[k])}, Q{j} = {attachment(links[k + 1])}\n"
                f"R{j} = (P{j} + Q{j})/2 {sign} n √(a² − d²/4)",
                f"P{j} = {vector(p)}, Q{j} = {vector(b)}, a = {length(a)} {units}, d = {length(span)} {units}, R{j} = {vector(tip)}",
                "Two rods of length a meet at R. d = ‖Q − P‖ and n is the clockwise unit normal to PQ.",
            )
        segment = links[-2]
        t = _lever(segment.start[0], segment.end[0], xz)
        add(
            "Passive cross-slide",
            f"S = P{j} + λ(R{j} − P{j})",
            f"λ = {t:.3f}, S = {vector(xz)}",
            "The pin on the last coupler sets both slide coordinates and the guide keeps the foot level.",
        )
    else:
        add(
            "Transmission",
            "qₖ = −q" + (", qᵣ = q" if s["linkage"] == "parallel" else ""),
            f"qₖ = {angle(-q)}"
            + (f", qᵣ = {angle(q)}" if s["linkage"] == "parallel" else ""),
            "The knee cancels the crank angle to keep the foot level."
            + (
                " The rear crank follows the drive."
                if s["linkage"] == "parallel"
                else ""
            ),
        )
    if powered:
        lift = (
            min(r * 0.25, s["upper"] * 0.2, s["lower"] * 0.2)
            * min(1, s["amplitude"])
            * max(0, -math.cos(theta))
        )
        add(
            "Rack and pinion",
            "u̇ = clip(28(u* − u), −rω, rω)",
            f"u = {length(u)} {units}, u* = {length(lift)} {units}, rω = {length(r * speed)} {units}/s",
            "u* = min(r/4, upper/5, lower/5) min(1, A) max(0, −cos θ). The rack travels one crank radius per output radian.",
        )
    elif s["linkage"] == "serial":
        notes.append(
            "The passive spring is held at its unloaded length. It can compress in simulation."
        )
    add(
        "Forward kinematics",
        "(x, z) = B + "
        + ("S" if locus.compound else "C")
        + (" + (0, u)" if powered else ""),
        f"B = {vector(locus.offset)}, {'S' if locus.compound else 'C'} = {vector(xz)}, (x, z) = {vector(point[[0, 2]])}",
        f"The fixed offset includes the leg mount and shank. The sole plane is y = {length(locus.y)} {units}.",
    )
    inverse = (
        "arg min ‖F(q, u) − T‖"
        if powered
        else "arg min ‖F(q) − T‖"
        if locus.compound
        else "q = atan2(Bx − Tx, Bz − Tz) − φ"
    )
    wanted = point if target is None else target
    add(
        "Inverse kinematics",
        inverse,
        f"T = {vector(wanted)}, q = {angle(q)}"
        + (f", u = {length(u)} {units}" if powered else ""),
        "Refine the sampled minima on the closed path within the current assembly branch."
        if locus.compound
        else "Compare the two limiting circles and the straight edges of the slide stroke."
        if powered
        else "Project the target to the nearest point on the crank circle. The input angle breaks ties.",
    )
    if locus.compound:
        add(
            "Loop differentiation",
            "(R − P) · (R′ − P′) = (R − Q) · (R′ − Q′) = 0",
            f"S′ = {vector(rate)}/rad",
            "Both rods keep constant length. Solve these two linear equations at each pair of pivots.",
        )
    add(
        "Endpoint Jacobian",
        "Jq = "
        + ("S′" if locus.compound else "(−r cos θ, r sin θ)")
        + (", Ju = (0, 1)" if powered else ""),
        f"Jq = {vector(rate)}/rad, ‖Jq‖ = {length(np.linalg.norm(rate))} {units}/rad",
        "Multiply by the shaft rate in rad/s to get XZ velocity."
        + (
            " Add the slide rate to Z."
            if powered
            else " One drive follows a curve, so arbitrary planar motion is unavailable."
        ),
    )
    return equations, notes
