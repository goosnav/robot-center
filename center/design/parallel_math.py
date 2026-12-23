"""Position, differential kinematics and working envelope of the six-strut arm.

A global pose cannot in general be inferred uniquely from six lengths. Follow
the non-reflected assembly from home, rejecting branch changes and reporting
clipped requests. Distances and joint inputs are metres in the chassis frame.
"""

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .arm_math import _vector
from .manipulator import mount_note
from .parallel_arm import ANGLE_LIMIT, NOSE_END, PINION, Stewart


def _geometry(g, c, R):
    rb = g.joints @ R.T
    v = c + rb - g.sockets
    lengths = np.linalg.norm(v, axis=1)
    u = v / lengths[:, None]
    # v̇_i = ċ + ω × R b_i; q̇_i = u_i · v̇_i.
    A = np.column_stack((u, np.cross(rb, u)))
    local = np.einsum("nji,nj->ni", g.basis, u)
    angles = np.column_stack(
        (np.arctan2(-local[:, 1], local[:, 2]), np.arcsin(np.clip(local[:, 0], -1, 1)))
    )
    return lengths - g.length, A, angles


def _newton(g, q):
    """Solve the six loop equations with incremental chassis-frame rotations."""
    c, R = g.home, np.eye(3)
    for _ in range(24):
        strokes, A, angles = _geometry(g, c, R)
        if np.linalg.det(A) <= 0:  # Positive on the home assembly.
            return None
        residual = q - strokes
        if np.max(abs(residual)) < 1e-11:
            if np.max(abs(angles)) <= ANGLE_LIMIT:
                return c, R
            return None
        try:
            step = np.linalg.solve(A, residual)
        except np.linalg.LinAlgError:
            return None
        # Limit steps near a singular direction. A determinant change marks a
        # different assembly branch, which is not reachable by this solve.
        fraction = 1 / max(
            1,
            np.linalg.norm(step[3:]) / 0.3,
            np.linalg.norm(step[:3]) / (0.24 * g.scale),
        )
        c = c + fraction * step[:3]
        R = Rotation.from_rotvec(fraction * step[3:]).as_matrix() @ R
        if R[1, 1] <= 0 or c[1] <= g.mount[1]:
            return None
    return None


def _forward(g, inputs, notes):
    requested = (
        np.zeros(6) if inputs is None else np.array(_vector(inputs, 6, "strut strokes"))
    )
    q = np.clip(requested, -g.stop, g.stop)
    if np.any(q != requested):
        notes.append("Stroke limited to the available rack and motor travel.")
    pose = _newton(g, q)
    if pose is not None:
        return pose
    # Individual stroke stops are necessary but not sufficient. Retain the
    # last solved pose on the commanded ray instead of drawing open links.
    low, high = 0.0, 1.0
    pose = g.home, np.eye(3)
    for _ in range(14):
        mid = (low + high) * 0.5
        trial = _newton(g, q * mid)
        if trial is None:
            high = mid
        else:
            pose = trial
            low = mid
    notes.append(
        f"Only {low:.1%} of this stroke combination could be solved from home. The displayed rods form a closed assembly."
    )
    return pose


def _inverse(g, c, R, target, notes):
    # Keep the attitude established by the user's six stroke controls.
    v = target - (c + R @ g.tool)
    dist = np.linalg.norm(v)
    if dist < 1e-12:
        return c
    ray = v / dist
    step = min(dist, g.travel(c, R, ray))
    if np.max(abs(_geometry(g, c + step * ray, R)[2])) > ANGLE_LIMIT:
        low, high = 0.0, step
        for _ in range(30):
            mid = (low + high) / 2
            if np.max(abs(_geometry(g, c + mid * ray, R)[2])) <= ANGLE_LIMIT:
                low = mid
            else:
                high = mid
        step = low
    if step < dist - 1e-8:
        notes.append(
            "The target exceeds travel at this orientation. The probe stops at the first limit along the requested line."
        )
    return c + step * ray


def _set_pose(m, d, g, index, q, angles, R, point):
    p = f"arm{index}_"
    for j, ((pitch, yaw), stroke) in enumerate(zip(angles, q), 1):
        key = p + f"strut{j}_"
        d.joint(key + "pitch").qpos[0] = pitch
        d.joint(key + "yaw").qpos[0] = yaw
        d.joint(key + "stroke").qpos[0] = stroke
    # The plate hangs from rod 1 in the tree. Undo its universal joint
    # rotation, then apply the desired plate orientation at its ball stud.
    B = g.basis[0]
    rod = B @ Rotation.from_euler("XY", angles[0]).as_matrix() @ B.T
    bearing = Rotation.from_matrix(rod.T @ R).as_euler("XYZ")
    for axis, value in zip("xyz", bearing):
        d.joint(p + "bearing_" + axis).qpos[0] = value
    mj.mj_forward(m, d)
    base = d.body("base")
    check = base.xpos + base.xmat.reshape(3, 3) @ point
    if np.linalg.norm(check - d.site(p + "tool").xpos) > 1e-7:
        raise ValueError("The compiled platform and tool equations disagree")


def _equations(g, q, c, R, A, J, s, units, condition):
    ratio = s["ratio"]
    scale = 1 / 0.0254 if units == "in" else 1000

    def values(v, k=scale):
        return "(" + ", ".join(f"{x * k:.4g}" for x in v) + ")"

    rows = []

    def add(title, formula, values, note):
        rows.append(
            {"title": title, "formula": formula, "values": values, "note": note}
        )

    add(
        "Paired anchors",
        "aᵢ = m + rₐ (cos αᵢ, 0, sin αᵢ),   bᵢ = rᵦ (cos βᵢ, 0, sin βᵢ)",
        f"m = {values(g.mount)}, rₐ = {g.radius * scale:.4g}, rᵦ = {g.flange * scale:.4g} {units}",
        "For each sector at 0°, 120° and 240°, use paired angles α = sector ± 13° and β = sector ± 44° with matching signs. Base anchors use chassis coordinates and ball studs use plate coordinates.",
    )
    if s.get("effector"):
        flange = NOSE_END * g.scale
        add(
            "End effector",
            "h = (0, h₀ + d, 0)",
            f"h₀ = {flange * scale:.5g} {units}, d = {(g.tool[1] - flange) * scale:.5g} {units}",
            "Measure h₀ from the plate center to the flange and d from the flange to the tool center on local +Y.",
        )
    add(
        "Forward kinematics",
        "‖c + R bᵢ − aᵢ‖ = Lᵢ + qᵢ,   p = c + R h",
        f"c = {values(c)}, h = {values(g.tool)}, p = {values(c + R @ g.tool)} {units}. Rotation vector = {values(Rotation.from_matrix(R).as_rotvec(), 180 / np.pi)}°",
        "Solve all six length equations from home for plate center c and rotation R. The tool extends by h along the local Y axis. Other mathematical assemblies can have the same lengths.",
    )
    add(
        "Inverse kinematics",
        "c = p − R h,   vᵢ = c + R bᵢ − aᵢ,   qᵢ = ‖vᵢ‖ − Lᵢ",
        f"L₁ = {g.length[0] * scale:.4g}, v₁ = {values(c + R @ g.joints[0] - g.sockets[0])}, q = {values(q)} {units}",
        "Hold the current plate orientation while moving the tool. Positive travel extends a rack from its neutral length Lᵢ.",
    )
    add(
        "Pinion travel",
        "φᵢ = g qᵢ / r,   Fᵢ = τᵢ / r",
        f"g = {ratio:g}, r = {PINION * scale:.4g} {units}, φ = {values(q * ratio / PINION, 180 / np.pi)}°",
        "Shaft angle φ is in radians before conversion. F follows from the reduced pinion torque τ before rack friction.",
    )
    add(
        "Velocity Jacobian",
        "uᵢ = vᵢ / ‖vᵢ‖,   Aᵢ = [uᵢᵀ, (R bᵢ × uᵢ)ᵀ],   q̇ = A [ċ, ω]ᵀ",
        f"u₁ = {values(A[0, :3], 1)}, κ = {condition:.4g}, ∂p/∂q₁ = {values(J[:, 0], 1)}",
        "Invert A to recover plate velocity and angular velocity ω. Tool velocity is ċ + ω × R h. Condition number κ uses rotation columns scaled by the plate radius. Large values warn of lost control authority.",
    )
    return rows


def solve(s, m, d, index, inputs=None, target=None, units="in"):
    if type(index) is not int or not 0 <= index < s["arms"]:
        raise ValueError("Choose an arm on this robot")
    if units not in ("in", "mm"):
        raise ValueError("Choose inches or millimeters")
    g = Stewart.layout(s, index)
    notes = [
        "The YZ outline follows the first rack stop at fixed X and orientation. Check bearing angles, interference, load and drive limits separately."
    ]
    if s.get("effector"):
        notes.append(mount_note(s["effector"]))
    c, R = _forward(g, inputs, notes)
    if target is not None:
        c = _inverse(g, c, R, np.array(_vector(target, 3, "tool target")), notes)
    q, A, angles = _geometry(g, c, R)
    h = R @ g.tool
    point = c + h
    _set_pose(m, d, g, index, q, angles, R, point)
    # ω × h gives the probe velocity relative to the plate center.
    J = np.column_stack((np.eye(3), np.cross(np.eye(3), h).T)) @ np.linalg.pinv(A)
    condition = np.linalg.cond(
        A / np.array([1.0, 1.0, 1.0, g.flange, g.flange, g.flange])
    )
    singular = bool(condition > 1e4)
    if singular:
        notes.append(
            "The length Jacobian is near singular. Return toward neutral before commanding motion."
        )
    theta = np.linspace(0.0, 2 * np.pi, 97)
    rays = np.column_stack((np.zeros_like(theta), np.cos(theta), np.sin(theta)))
    outline = point + rays * g.travel(c, R, rays)[:, None]
    return {
        "controls": [
            {
                "label": f"Strut {i + 1}",
                "symbol": "q" + "₁₂₃₄₅₆"[i],
                "min": -g.stop,
                "max": g.stop,
                "value": float(np.clip(stroke, -g.stop, g.stop)),
                "unit": "m",
            }
            for i, stroke in enumerate(q)
        ],
        "point": point.tolist(),
        "axes": [1, 2],
        "trace": outline.tolist(),
        "chain": [
            a.tolist() for a in (g.mount, g.sockets[0], c + R @ g.joints[0], c, point)
        ],
        "equations": _equations(g, q, c, R, A, J, s, units, condition),
        "jacobian": J.tolist(),
        "singular": singular,
        "notes": notes,
    }
