"""Vertical pinch trial on a prescribed two-axis slide. The payload is always free."""

import math
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from .effector import drive_force, fingers, tcp, validate
from .effector_geometry import LINING, attach
from .scene import Scene

_LIFT = 0.04
_TRANSFER = 0.06
_DT = 0.0005


def _model(e):
    w, h = e["width"] / 2, e["height"] / 2
    root = ET.Element("mujoco", model="Vertical pick and place")
    node = ET.SubElement
    node(
        root,
        "option",
        timestep=str(_DT),
        cone="elliptic",
        impratio="100",
        integrator="implicitfast",
    )
    world = node(root, "worldbody")
    node(world, "geom", name="floor", type="plane", pos="0 0 -.05", size="0 0 .1")
    node(
        world,
        "geom",
        name="table",
        type="box",
        pos=f"0 {_TRANSFER / 2} -.004",
        size=f"{w + 0.024} {w + 0.024 + _TRANSFER / 2} .004",
        rgba=".44 .48 .50 1",
        solref=".003 1",
    )
    # Map the tool's local +Y to world -Z, local +Z to world +Y.
    rail = node(world, "body", name="rail", pos=f"0 0 {tcp(e) + h}", quat="1 -1 0 0")
    node(rail, "inertial", mass="5", pos="0 0 0", diaginertia=".01 .01 .01")
    node(rail, "joint", name="transfer", type="slide", axis="0 0 1")
    node(rail, "joint", name="raise", type="slide", axis="0 -1 0")
    base = node(rail, "body", name="base")
    actuator = node(root, "actuator")
    attach(e, base, actuator, node(root, "equality"), "tool_")
    for joint in ("transfer", "raise"):
        node(actuator, "motor", name=f"rail_{joint}", joint=joint)
    payload = node(world, "body", name="payload", pos=f"0 0 {h}")
    node(payload, "freejoint", name="payload_free")
    node(
        payload,
        "geom",
        type=e["object"],
        name="workpiece",
        size=f"{w} {w} {h}" if e["object"] == "box" else f"{w} {h}",
        mass=str(e["mass"]),
        rgba=".07 .52 .54 1",
        condim="4",
        friction=f"{e['friction']} .0008 .0001",
        solref=".003 1",
    )
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def _move(t, start, duration, distance):
    """Rest-to-rest quintic with zero endpoint acceleration."""
    u = max(0.0, min(1.0, (t - start) / duration))
    return (
        distance * u**3 * (10 + u * (-15 + 6 * u)),
        distance * 30 * u * u * (1 - u) ** 2 / duration,
        distance * 60 * u * (1 - u) * (1 - 2 * u) / duration**2,
    )


def _measure(d, m, piece, pads, table, wrench):
    """Sum the normal forces over each contact manifold, counting each pad once."""
    loaded = set()
    supported = False
    normal = compression = 0.0
    for i, (a, b) in enumerate(d.contact.geom):
        if piece != a and piece != b:
            continue
        other = b if piece == a else a
        mj.mj_contactForce(m, d, i, wrench)
        if wrench[0] > 0.0001:
            if other in pads:
                loaded.add(other)
                normal += float(wrench[0])
                compression = max(compression, -float(d.contact.dist[i]))
            elif other == table:
                supported = True
    return len(loaded), normal, supported, compression


def test_grasp(e):
    """Test one centered pickup, carry, placement and release at nominal drive torque."""
    e = validate(e)
    count = fingers(e)
    if not count:
        raise ValueError("Vacuum sealing needs a separate test. Choose a jaw gripper.")
    if count == 3 and e["object"] != "cylinder":
        raise ValueError("Use a round workpiece for the three-jaw trial.")
    clearance = (e["opening"] - e["width"]) / 2
    if clearance < 0:
        raise ValueError("The workpiece is wider than the open jaws.")
    if e["pad"] > e["height"]:
        raise ValueError("Shorten the pads to clear the table.")
    if e["height"] / 2 > e["finger"] - e["pad"] / 2 + 1e-9:
        raise ValueError("Lengthen the fingers to clear the top of the workpiece.")

    m = _model(e)
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    scene = Scene(m)
    geoms = scene.describe(m, d)["geoms"]
    pads = {m.geom(f"tool_pad{i}").id for i in range(count)}
    piece, table = m.geom("workpiece").id, m.geom("table").id
    carriage = [m.joint(name).id for name in ("transfer", "raise")]
    pos, vel = m.jnt_qposadr[carriage], m.jnt_dofadr[carriage]
    carriage_mass = m.body_subtreemass[m.body("rail").id]
    rail = [m.actuator(f"rail_{name}").id for name in ("transfer", "raise")]
    drive = m.actuator("tool_drive").id
    wrench = np.zeros(6)

    # At a low requested acceleration, use a finite slow traverse. The quintic's
    # peak acceleration is 10/sqrt(3) times the travel divided by duration².
    acceleration = max(0.25, e["acceleration"])
    vertical = math.sqrt(10 / math.sqrt(3) * _LIFT / acceleration)
    horizontal = math.sqrt(10 / math.sqrt(3) * _TRANSFER / acceleration)
    # Approach at limited force against the slider damping. Ramp to the full
    # drive torque after contact rather than slamming the object at startup.
    damping = sum(float(m.joint(f"tool_slide{i}").damping[0]) for i in range(count))
    force = drive_force(e)
    approach = min(force, damping * 0.07)
    closing = min(clearance, e["stroke"]) * damping / approach + 0.05
    if clearance > e["stroke"] + 1e-9:
        force = approach  # Avoid loading the end stop against an empty grip.
    lift = closing + 0.20
    transfer = lift + vertical
    lower = transfer + horizontal
    release = lower + vertical + 0.04
    retract = release + closing + 0.06
    end = retract + vertical + 0.10
    phases = [
        {"name": name, "time": time}
        for name, time in (
            ("Close", 0.0),
            ("Lift", lift),
            ("Transfer", transfer),
            ("Lower", lower),
            ("Release", release),
            ("Retract", retract),
        )
    ]

    frames = []
    jaw_work = 0.0
    peak = slip = grip = compression = cycle_grip = 0.0
    contacts = count
    steps = math.ceil(end / _DT)
    # Keep every move at 50 Hz or better in the replay. Only thin out the
    # approach and reopening if a very weak drive makes them unusually slow.
    slow_stride = max(40, math.ceil(closing / (_DT * 50)))
    for i in range(steps + 1):
        t = i * _DT
        y, vy, ay = _move(t, transfer, horizontal, _TRANSFER)
        z, vz, az = _move(t, lift, vertical, _LIFT)
        dz, dv, da = _move(t, lower, vertical, _LIFT)
        up, dup, dd = _move(t, retract, vertical, _LIFT)
        z += up - dz
        vz += dup - dv
        # A critically damped stage tracks the path. Feed forward the
        # carriage inertia and weight, without assuming any payload support.
        d.ctrl[rail] = carriage_mass * (
            np.array([ay, az + dd - da + 9.81])
            + 600 * ([vy, vz] - d.qvel[vel])
            + 300**2 * ([y, z] - d.qpos[pos])
        )
        command = approach + (force - approach) * min(
            1.0, max(0.0, (t - closing) / 0.12)
        )
        d.ctrl[drive] = (-approach if t >= release else command) * e["pinion"]
        mj.mj_step(m, d)
        jaw_work += max(0.0, d.actuator_force[drive] * d.actuator_velocity[drive]) * _DT
        carry = lift <= t < release
        stride = slow_stride if t < closing or release < t < retract else 40
        sample = i % stride == 0 or i == steps
        x, cy, cz = d.geom_xpos[piece]
        rise = float(cz - e["height"] / 2)
        _, wrist_y, wrist_z = d.xpos[scene.base]
        drift = math.hypot(x, cy - wrist_y, cz - wrist_z + tcp(e))
        if not math.isfinite(drift) or d.time < t:
            raise ValueError(
                "Unstable contact solution. Reduce grip force or change workpiece size."
            )
        loaded, normal, supported, depth = _measure(d, m, piece, pads, table, wrench)
        cycle_grip = max(cycle_grip, normal)
        if carry:
            compression = max(compression, depth)
            peak = max(peak, rise)
            slip = max(slip, drift)
            grip = max(grip, normal)
            if transfer <= t <= lower:
                contacts = min(contacts, loaded)
        if sample:
            frames.append(
                scene.frame(
                    m,
                    d,
                    float(np.maximum(0, d.actuator_force * d.actuator_velocity).sum()),
                )
                | {
                    "time": t,
                    "lift": rise,
                    "slip": drift if carry else 0.0,
                    "gripN": normal,
                    "pads": loaded,
                }
            )

    error = math.hypot(x, cy - _TRANSFER, rise)
    velocity = d.joint("payload_free").qvel
    settled = (
        np.linalg.norm(velocity[:3]) < 0.01 and np.linalg.norm(velocity[3:]) < 0.25
    )
    reason = ""
    if clearance > e["stroke"] + 1e-9:
        reason = "The jaws ran out of travel before reaching the workpiece."
    elif e["maxClamp"] and cycle_grip > e["maxClamp"]:
        reason = "Measured clamp force exceeded the workpiece limit."
    elif compression > LINING / 2:
        reason = (
            "Contact penetration exceeded half the pad thickness. Reduce grip torque."
        )
    elif peak < 0.9 * _LIFT:
        reason = "The workpiece did not reach the requested lift."
    elif contacts < count:
        reason = "A pad lost contact during the transfer."
    elif slip > min(0.004, e["pad"] / 4):
        reason = "The workpiece slipped too far during the carry."
    elif loaded or not supported or not settled or error > 0.003:
        reason = "The workpiece did not settle at the target after release."
    return {
        "geoms": geoms,
        "frames": frames,
        "phases": phases,
        "success": not reason,
        "reason": reason or "Picked up, carried and released at the target.",
        "lift": peak,
        "slip": slip,
        "contacts": contacts,
        "gripN": grip,
        "cycleClamp": cycle_grip,
        "penetration": compression,
        "error": error,
        "acceleration": acceleration,
        "jawWork": float(jaw_work),
    }
