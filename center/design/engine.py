"""One compiled MuJoCo model is authoritative for the viewport, trials and exports."""

import math
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from . import mobile, walker
from .engineering import electrical, report, size
from .footfalls import Footfalls
from .packing import layout
from .scene import Scene
from .spec import component, public, resolve


def vec(xs):
    return " ".join(f"{x:.12g}" for x in xs)


def compile_design(spec, seed=0):
    s = resolve(spec)
    size(s)
    s["layout"] = layout(s)
    scale = 1.0
    rng = np.random.default_rng(seed)
    w = s["world"] or {}
    mu = w.get("friction", s["friction"])
    gravity = w.get("gravity", 9.81)
    if seed:
        mu *= rng.uniform(0.78, 1.18)
        scale = rng.uniform(0.95, 1.08)
        s["mass"] *= scale
        s["torque"] *= rng.uniform(0.87, 1.02)
        s["payload"] *= rng.uniform(0.96, 1.1)
    s["conditions"] = {
        "seed": seed,
        "friction": mu,
        "massScale": scale,
        "torque": s["torque"],
        "payload": s["payload"],
    }
    if s["task"] == "reach" and s["targetSpread"]:
        # One common target per condition, independent of mechanism or candidate.
        # Offset the task, never the nominal concept used for replay/export.
        offset = (
            (rng.uniform(-1, 1, 3) * s["targetSpread"]).tolist()
            if seed
            else [0.0, 0.0, 0.0]
        )
        s["conditions"]["targetOffset"] = offset
    incline = math.radians(s["slope"])
    root = ET.Element("mujoco", model="Concept")
    node = ET.SubElement
    node(root, "compiler", angle="radian", autolimits="true")
    node(
        root,
        "option",
        # Generated cable pairs and sprung joints can oscillate too fast
        # for 2 ms steps. Keep the 100 Hz controller independent of this.
        timestep=".001" if s["legGenome"] else ".002",
        integrator="implicitfast",
        cone="elliptic",
        gravity=vec([-gravity * math.sin(incline), 0, -gravity * math.cos(incline)]),
    )
    world = node(root, "worldbody")
    floor = {"friction": vec([mu, 0.001, 0.0001]), "priority": "1", "solref": ".006 1"}
    node(world, "geom", name="floor", type="plane", size="0 0 .1", **floor)
    obstacles = list(w.get("obstacles", []))
    if s["obstacle"]:
        obstacles.append(
            {
                "kind": "box",
                "x": s["length"] / 2 + 0.055,
                "y": 0,
                "w": 0.036,
                "d": 1.0,
                "h": s["obstacle"],
                "yaw": 0,
            }
        )
    for i, o in enumerate(obstacles):
        pitch = math.atan2(o["h"], o["w"]) if o["kind"] == "ramp" else 0
        length = math.hypot(o["w"], o["h"]) if pitch else o["w"]
        h = 0.005 if pitch else o["h"]
        node(
            world,
            "geom",
            type="box",
            name=f"obstacle{i}",
            pos=vec([o["x"], o["y"], o["h"] / 2]),
            size=vec([length / 2, o["d"] / 2, h / 2]),
            xyaxes=vec(
                [
                    math.cos(o["yaw"]) * math.cos(pitch),
                    math.sin(o["yaw"]) * math.cos(pitch),
                    math.sin(pitch),
                    -math.sin(o["yaw"]),
                    math.cos(o["yaw"]),
                    0,
                ]
            ),
            **floor,
        )
    drive = walker if s["base"] == "walker" else mobile
    s["z"] = drive.height(s)
    body = node(world, "body", name="base", pos=vec([0, 0, s["z"]]))
    if s["base"] != "fixed":
        node(body, "freejoint", name="root")
    node(
        body,
        "geom",
        name="chassis",
        type="box",
        size=vec([s[k] / 2 for k in ("length", "width", "height")]),
        mass=str(s["mass"] - sum(b["kg"] * scale for b in s["layout"]["boxes"])),
        rgba=".6 .68 .72 1",
    )
    for box in s["layout"]["boxes"]:
        node(
            body,
            "geom",
            name=box["name"],
            type="box",
            size=vec(np.array(box["size"]) * 0.5),
            pos=vec(box["center"]),
            mass=str(box["kg"] * scale),
            contype="0",
            conaffinity="0",
            rgba=".10 .51 .38 1" if box["name"] == "sbc" else ".33 .36 .4 1",
        )
    if s["payload"] and s["task"] not in ("carry", "pick", "reach"):
        node(
            body,
            "geom",
            name="load",
            type="box",
            size=".026 .02 .012",
            pos=vec([0, 0, s["height"] / 2 + 0.012]),
            mass=str(s["payload"]),
            rgba=".9 .63 .24 1",
        )
    if s["legGenome"]:
        s["_tendon"] = node(root, "tendon")
    actuator = node(root, "actuator")
    equality = node(root, "equality")
    contact = node(root, "contact")
    drive.build(body, actuator, equality, contact, s)
    if s["arms"]:
        from . import manipulator

        manipulator.build(body, actuator, equality, contact, world, s)
    s.pop("_tendon", None)
    xml = ET.tostring(root, encoding="unicode")
    m = mj.MjModel.from_xml_string(xml)
    return s, xml, m


def trial(spec, seed=0, record=False):
    s, _, m = compile_design(spec, seed)
    return simulate(s, m, record)


def preview(spec):
    s, _, m = compile_design(spec)
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    scene = Scene(m)
    scene.sample(d)
    r = report(s, m, scene, d.subtree_com[scene.base].tolist())
    return dict(
        spec=public(s),
        **scene.describe(m, d),
        report=r,
        frames=[scene.frame(m, d, r["watts"])],
    )


def simulate(s, m, record=False, commands=None):
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    scene = Scene(m)
    scene.sample(d)
    base = scene.base
    drive = walker if s["base"] == "walker" else mobile
    state = {}
    if s["arms"]:
        from . import manipulator
    idle, copper = electrical(s)
    frames = [scene.frame(m, d, idle / 0.9)] if record else []
    geometry = scene.describe(m, d) if record else {}
    com = d.subtree_com[base].tolist()
    max_z = s["z"]
    fallen = False
    air = longest = 0
    launched = False
    tilt = closure = travel = 0.0
    penetration = 0.0
    chassis = m.geom("chassis").id
    clearance = s["z"] - s["height"] / 2
    farthest = 0.0
    prior = d.xpos[base, :2].copy()
    bad = False
    count = round(s["duration"] * 100)
    contacts = Footfalls(m, base, s["legs"], count) if s["base"] == "walker" else None
    # Tool actuators remain idle during positioning. Exclude them from the
    # selected chassis/arm motor model, including its speed and torque limits.
    main_drives = m.nu - s["toolMotors"]
    effort = np.zeros((count, main_drives))
    velocity = np.zeros_like(effort)
    power = component(s, "power")
    cables = power["Wh"] == 0
    # A 20 ms flight can fall between two ordinary 25 Hz replay frames.
    # Keep 100 Hz for short gait trials and 50 Hz on larger recordings.
    replay_step = 4
    if s["task"] in ("walk", "run"):
        replay_step = 2 if count > 800 or count * m.ngeom > 60000 else 1
    substeps = round(0.01 / m.opt.timestep)
    if commands is not None:
        commands["substeps"] = substeps
    for i in range(count):
        forward, turn = 1.0, 0.55 if s["task"] == "turn" else 0.0
        if s["task"] == "turn" and s["base"] in ("wheels", "tracks"):
            yaw = math.atan2(d.xmat[base, 3], d.xmat[base, 0])
            v_max = s["radius"] * s["rpm"] * math.pi / 30
            # Ramp the desired heading during travel, then hold it. Leave drive
            # authority on both sides for yaw error correction.
            forward = min(
                0.78, max(0.28, 1.3 * s["distance"] / (s["duration"] * v_max))
            )
            target = 0.65 * min(1.0, d.time / (0.8 * s["duration"]))
            turn = max(-0.55, min(0.55, 1.4 * (target - yaw)))
        if s["arms"]:
            v, w = manipulator.drive(s, m, d)
            if s["task"] in ("carry", "pick", "reach"):
                forward, turn = v, w
        if s["policy"]:
            # Low-dimensional feedback policy, learned via episodic rewards.
            a, b, c, e, f, g = s["policy"]
            forward *= 1 + 0.2 * math.tanh(
                a + b * d.xmat[base, 6] + c * d.cvel[base, 1]
            )
            turn += 0.35 * math.tanh(e + f * d.xmat[base, 3] + g * d.cvel[base, 2])
        if cables:
            pos = d.xpos[base, :2]
            dist = np.linalg.norm(pos)
            drag = 0.08 + max(0, dist - s["cable"]) * 100
            d.xfrc_applied[base, :2] = -drag * pos / max(dist, 0.001)
        drive.drive(s, m, d, forward, turn)
        if commands is not None:
            commands["commands"].append(
                (d.ctrl.tolist(), d.xfrc_applied[base, :2].tolist())
            )
        mj.mj_step(m, d, nstep=substeps)
        if not d.time > i * 0.01 or not np.isfinite(d.qpos).all():
            bad = True
            break
        if contacts is not None:
            contacts.sample(d)
        if s["arms"]:
            manipulator.observe(s, m, d, state)
        max_z = max(max_z, d.xpos[base, 2])
        fallen = fallen or d.xmat[base, 8] < 0.45
        tilt = max(tilt, math.acos(float(np.clip(d.xmat[base, 8], -1, 1))))
        if s["task"] == "jump":
            # Require floor contact both before launch and after flight. Single
            # support samples are valid here, unlike sustained running steps.
            if scene.floor in d.contact.geom:
                longest = max(longest, air)
                launched = True
                air = 0
            elif launched:
                air += 1
        clearance = min(
            clearance,
            float(d.xpos[base, 2] - np.abs(d.xmat[base, 6:]) @ m.geom_size[chassis]),
        )
        xy = d.xpos[base, :2]
        farthest = max(farthest, math.hypot(*xy))
        travel += math.hypot(*(xy - prior))
        prior[:] = xy
        effort[i] = d.actuator_force[:main_drives]
        velocity[i] = d.actuator_velocity[:main_drives]
        if i % 4 == 3 or i == count - 1:
            scene.sample(d)
            for dist, (a, b) in zip(d.contact.dist, d.contact.geom):
                if dist < -penetration and a in scene.robot and b in scene.robot:
                    penetration = float(-dist)
            if m.neq:
                # Equality rows precede limits and unilateral contacts.
                closure = max(closure, float(np.abs(d.efc_pos[: d.ne]).max(initial=0)))
        if record and ((i + 1) % replay_step == 0 or i == count - 1):
            frames.append(scene.frame(m, d, 0))
    watts = (
        idle
        + np.sum(copper * effort**2 + np.maximum(0, effort * velocity) / 0.75, axis=1)
    ) / 0.90
    if record:
        for f in frames[1:]:
            f["watts"] = float(watts[min(count - 1, round(f["time"] * 100) - 1)])
    stats = {
        "peakW": float(watts.max()),
        "watts": float(watts.mean()),
        "peakTorque": float(np.abs(effort).max()),
        "rms": float(np.sqrt((effort**2).mean(axis=0).max())),
    }
    if commands is not None:
        commands["final"] = d.qpos.tolist()
    r = report(s, m, scene, com, stats)
    if penetration > 0.002:
        r["violations"].append("Self-interference during motion")
    utilization = (
        np.abs(velocity) / (s["rpm"] * math.pi / 30) + np.abs(effort) / s["torque"]
    )
    if np.mean((utilization > 1.1) & (effort * velocity > 0), axis=0).max() > 0.05:
        r["violations"].append("Exceeds motor torque and speed envelope")
    if cables and farthest > s["cable"] + 0.001:
        r["violations"].append("Motion exceeded tether reach")
    if cables and travel > s["cable"]:
        r["warnings"].append("Check tether routing and slack along this course")
    x, y, _z = d.xpos[base]
    yaw = math.atan2(d.xmat[base, 3], d.xmat[base, 0])
    result = dict(
        distance=float(x),
        lateral=float(y),
        speed=math.hypot(x, y) / (count * 0.01),
        clearance=clearance,
        jump=float(max_z - s["z"]),
        heading=yaw,
        wh=float(watts.sum() / 360000),
        airborne=longest * 0.01,
        tilt=tilt,
        closure=closure,
        travel=travel,
        penetration=penetration,
        conditions=s["conditions"],
        **stats,
    )
    if contacts is not None:
        evidence = contacts.result(s["task"], record)
        if s["task"] == "jump":
            evidence.pop("airborne", None)
        result.update(evidence)
    reason = ""
    if s["arms"] and s["task"] in ("carry", "pick", "reach"):
        arm = manipulator.result(s, m, d, state)
        result.update(arm)
        reason = arm["reason"]
    elif s["task"] == "jump":
        if result["airborne"] < 0.03 or air or result["jump"] < s["distance"]:
            reason = "Jump height or landing missed"
    elif s["task"] == "turn":
        if yaw < 0.25 or math.hypot(x, y) < s["distance"]:
            reason = "Turn or travel target missed"
    elif s["task"] in ("walk", "run") and not result.get("gaitPass"):
        reason = result.get("gaitReason", "Walking requires legs")
    elif x < s["distance"]:
        reason = "Short of target"
    elif abs(y) > max(0.04, x * 0.3) or abs(yaw) > 0.45:
        reason = "Off course"
    if (
        s["obstacle"]
        and s["task"] in ("travel", "walk", "run", "turn")
        and x < s["length"] / 2 + 0.073
    ):
        reason = "Threshold not cleared"
    if (
        s["minSpeed"]
        and result["speed"] < s["minSpeed"]
        and s["task"] in ("travel", "walk", "run", "turn", "carry")
    ):
        reason = "Below minimum mean speed"
    if s["maxError"] and result.get("error", 0) > s["maxError"]:
        reason = "Outside position tolerance"
    if s["minClearance"] and clearance < s["minClearance"]:
        r["violations"].append("Insufficient chassis clearance above the floor")
    if fallen:
        reason = "Fell"
    if closure > 0.04:
        reason = "Linkage closure lost"
    if bad:
        reason = "Unstable simulation"
    result.update(success=not reason, reason=reason or "Completed")
    if record:
        return dict(spec=public(s), **geometry, report=r, frames=frames, result=result)
    return {**result, "report": r}
