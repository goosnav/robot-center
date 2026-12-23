"""Free-body dynamics and analytical mechanism inspection share the same profile."""

import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from . import gait
from .kinematics import solve

ROOT = Path(__file__).resolve().parents[1]
ROBOTS = ROOT / "robots"
DEFAULT_WORLD = {"gravity": 9.81, "friction": 0.85, "obstacles": []}


MODEL_KEYS = ("hm", "fb", "hm-original", "fb-original")


def profile(robot):
    if robot not in MODEL_KEYS:
        raise ValueError("Unknown robot")
    return json.loads((ROBOTS / robot / "profile.json").read_text())


def bounded(x, lo, hi):
    if isinstance(x, bool) or not isinstance(x, (int, float)) or not lo <= x <= hi:
        raise ValueError(f"Expected a value between {lo} and {hi}")
    return float(x)


def validate_world(w):
    if (
        not isinstance(w, dict)
        or not isinstance(w.get("obstacles"), list)
        or len(w["obstacles"]) > 64
    ):
        raise ValueError("Choose up to 64 obstacles")
    clean = {
        "gravity": bounded(w["gravity"], 0.5, 25),
        "friction": bounded(w["friction"], 0.05, 2),
        "obstacles": [],
    }
    for o in w["obstacles"]:
        if o["kind"] not in ("box", "ramp"):
            raise ValueError("Unsupported obstacle")
        clean["obstacles"].append(
            {
                "kind": o["kind"],
                "x": bounded(o["x"], -10, 10),
                "y": bounded(o["y"], -10, 10),
                "w": bounded(o["w"], 0.01, 4),
                "d": bounded(o["d"], 0.01, 4),
                "h": bounded(o["h"], 0.001, 2),
                "yaw": bounded(o.get("yaw", 0), -100, 100),
            }
        )
    return clean


def validate_gait(p, g):
    if (
        not isinstance(g, dict)
        or g.get("robot") != p["id"]
        or g.get("revision") != p["revision"]
    ):
        raise ValueError("Gait belongs to another robot or revision")
    if g.get("kind") not in ("walk", "turn", "fast", "jump", "rock"):
        raise ValueError("Unknown movement")
    opts = {
        k: bounded(g["params"][k], a["min"], a["max"])
        for k, a in p["parameters"].items()
    }
    result = {
        "robot": p["id"],
        "revision": p["revision"],
        "kind": g["kind"],
        "params": opts,
        "name": str(g["name"])[:80],
    }
    if "policy" in g:
        if len(g["policy"]) != len(p["drives"]) or any(
            len(row) != 10 for row in g["policy"]
        ):
            raise ValueError("Invalid policy dimensions")
        result["policy"] = [[bounded(v, -10, 10) for v in row] for row in g["policy"]]
    return result


def model_for(robot, w):
    tree = ET.parse(ROBOTS / robot / "scene.xml")
    root = tree.getroot()
    # The server sends body transforms, not pixels. No need to load decorative meshes.
    root.remove(root.find("asset"))
    for body in root.iter("body"):
        for obj in body.findall("geom"):
            if "mesh" in obj.attrib:
                body.remove(obj)
    world = root.find("worldbody")
    for i, o in enumerate(w["obstacles"]):
        x, y, width, depth, h, yaw = [o[k] for k in ("x", "y", "w", "d", "h", "yaw")]
        attr = {"name": "obstacle" + str(i), "contype": "1", "conaffinity": "2"}
        if o["kind"] == "box":
            ET.SubElement(
                world,
                "geom",
                **attr,
                type="box",
                pos=f"{x} {y} {h / 2}",
                size=f"{width / 2} {depth / 2} {h / 2}",
                euler=f"0 0 {yaw}",
            )
        else:
            asset = root.find("asset")
            if asset is None:
                asset = ET.SubElement(root, "asset")
            verts = [
                (u * width / 2, v * depth / 2, z)
                for u, z in [(-1, 0), (1, 0), (1, h)]
                for v in [-1, 1]
            ]
            ET.SubElement(
                asset,
                "mesh",
                name=f"ramp{i}",
                vertex=" ".join(str(v) for row in verts for v in row),
            )
            ET.SubElement(
                world,
                "geom",
                **attr,
                type="mesh",
                mesh=f"ramp{i}",
                pos=f"{x} {y} 0",
                euler=f"0 0 {yaw}",
            )
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def xyz_angles(q):
    w, x, y, z = q
    return (
        math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
        math.asin(max(-1, min(1, 2 * (w * y - z * x)))),
        math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
    )


class Simulation:
    period = 0.04

    def __init__(self, robot, world=None):
        self.profile = profile(robot)
        self.robot = robot
        self.gait = self.profile["gaits"][0]
        self.world = validate_world(world or DEFAULT_WORLD)
        self.m = model_for(robot, self.world)
        self.d = mj.MjData(self.m)
        self.m.opt.gravity[2] = -self.world["gravity"]
        self.m.geom_friction[:, 0] = self.world["friction"]
        self.nominal_mass = self.m.body_mass.copy()
        self.nominal_inertia = self.m.body_inertia.copy()
        self.lash = 0.002
        self.velocity_limit = 4.2
        self.trace_air = False
        self.names = [b["name"] for b in self.profile["bodies"]]
        self.ids = {n: self.m.body(n).id for n in self.names}
        self.drives = [
            self.m.joint("q_" + item["body"]).qposadr[0]
            for item in self.profile["drives"]
        ]
        self.feet = [self.m.geom("c_" + n).id for n in self.profile["soles"]]
        self.reset()

    def reset(self):
        mj.mj_resetData(self.m, self.d)
        self.energy = self.slip = self.flight = self.max_flight = self.moving_time = 0.0
        self.touched = False
        self.air_ticks = self.landed_ticks = 0
        self.takeoff_height = self.jump_peak = self.jump_rise = 0.0
        self.fallen = False
        self.contacts = [False, False]
        self.phase = None
        self.mode = "simulate"
        self.start_height = self.d.qpos[2]
        self.air_height = 0.0
        self.fall_time = None
        self.contact_seconds = [0.0, 0.0]
        self.steps = 0
        self.previous_feet = None
        self.requested = [0.0] * len(self.drives)
        mj.mj_forward(self.m, self.d)

    def randomize(self, seed):
        rng = np.random.default_rng(seed)
        scale = rng.uniform(0.92, 1.08, len(self.nominal_mass))
        self.m.body_mass[:] = self.nominal_mass * scale
        self.m.body_inertia[:] = self.nominal_inertia * scale[:, None]
        self.lash = rng.uniform(0, 0.006)
        self.velocity_limit = rng.uniform(3.65, 4.2)
        self.m.geom_friction[:, 0] = self.world["friction"] * rng.uniform(0.7, 1.28)
        self.m.actuator_forcerange[:] = np.array([-1.45, 1.45]) * rng.uniform(
            0.81, 1.02
        )
        self.m.opt.gravity[:2] = rng.uniform(-0.15, 0.15, 2)
        mj.mj_setConst(self.m, self.d)
        self.reset()

    def inspect(self, joints=None, phase=None):
        if phase is not None:
            phase = bounded(phase, 0, 1)
            joints = gait.targets(
                self.profile,
                self.gait,
                phase / self.gait["params"]["hz"],
                {"forward": 0, "turn": 1}
                if self.gait["kind"] == "turn"
                else {"forward": 1, "turn": 0},
            )
        if joints is None or len(joints) != len(self.drives):
            raise ValueError("Wrong drive count")
        values = [
            bounded(v, j["min"] - 1e-6, j["max"] + 1e-6)
            for v, j in zip(joints, self.profile["drives"])
        ]
        solved, _ = solve(self.profile, values)
        self.reset()
        for name, value in solved.items():
            self.d.joint("q_" + name).qpos[0] = value
        self.d.ctrl[:] = values
        self.phase = phase
        self.mode = "mechanics"
        mj.mj_forward(self.m, self.d)
        return self.frame()

    def closure(self):
        def point(name, delta):
            i = self.ids[name]
            return self.d.xpos[i] + self.d.xmat[i].reshape(3, 3) @ delta

        return float(
            max(
                np.linalg.norm(point(c["a"], c["pointA"]) - point(c["b"], c["pointB"]))
                for c in self.profile["closures"]
            )
        )

    def advance(self, command):
        if self.mode != "simulate":
            self.reset()
        m = self.m
        d = self.d
        dt = self.period
        target = gait.targets(self.profile, self.gait, self.moving_time, command)
        if any(command.values()):
            self.moving_time += dt
        else:
            self.moving_time = 0.0
        # Keep electrical position commands inside a conservative servo slew envelope.
        for i, value in enumerate(target):
            cap = self.velocity_limit * dt
            tick = math.radians(0.24)
            prev = self.requested[i]
            limit = self.profile["drives"][i]["max"]
            low = math.ceil(max(-limit, prev - cap) / tick)
            high = math.floor(min(limit, prev + cap) / tick)
            self.requested[i] = max(low, min(round(value / tick), high)) * tick
            # Deadband around the last engaged gear position, including reversals.
            d.ctrl[i] = max(
                self.requested[i] - self.lash,
                min(self.requested[i] + self.lash, d.ctrl[i]),
            )
        n = round(dt / m.opt.timestep)
        if self.trace_air:
            # Qualify only uninterrupted, contact-free motion after support and before landing.
            for _ in range(n):
                mj.mj_step(m, d)
                if d.ncon:
                    if self.air_ticks > self.landed_ticks:
                        self.landed_ticks = self.air_ticks
                        self.jump_rise = self.jump_peak - self.takeoff_height
                    self.touched = True
                    self.air_ticks = 0
                elif self.touched:
                    if self.air_ticks == 0:
                        self.takeoff_height = self.jump_peak = d.subtree_com[1, 2]
                    self.jump_peak = max(self.jump_peak, d.subtree_com[1, 2])
                    self.air_ticks += 1
        else:
            mj.mj_step(m, d, nstep=n)
        self.energy += float(np.abs(d.actuator_force * d.actuator_velocity).sum()) * dt
        touching = set(d.contact.geom.flatten()) if d.ncon else set()
        new = [foot in touching for foot in self.feet]
        centers = d.geom_xpos[self.feet, :2]
        for i, contact in enumerate(new):
            if contact:
                self.contact_seconds[i] += dt
                if not self.contacts[i]:
                    self.steps += 1
                elif self.previous_feet is not None:
                    self.slip += math.hypot(*(centers[i] - self.previous_feet[i]))
        self.previous_feet = centers
        self.contacts = new
        self.flight = 0 if any(new) else self.flight + dt
        self.max_flight = max(self.max_flight, self.flight)
        self.air_height = max(self.air_height, d.qpos[2] - self.start_height)
        if not self.fallen and (
            d.xmat[self.ids["base"], 8] < 0.58 or d.qpos[2] < self.start_height * 0.55
        ):
            self.fallen = True
            self.fall_time = d.time

    def metrics(self):
        d = self.d
        roll, pitch, yaw = xyz_angles(d.qpos[3:7])
        return {
            "distance": float(d.qpos[0]),
            "lateral": float(d.qpos[1]),
            "speed": float(d.qvel[0]),
            "height": float(d.qpos[2]),
            "roll": roll,
            "pitch": pitch,
            "yaw": yaw,
            "energy": self.energy,
            "slip": self.slip,
            "fallen": self.fallen,
            "contacts": self.contacts,
            "closure": self.closure(),
            "flight": self.max_flight,
            "steps": self.steps,
            "rise": float(self.air_height),
        }

    def frame(self):
        d = self.d
        return {
            "type": "frame",
            "time": d.time,
            "mode": self.mode,
            "phase": self.phase,
            "paused": True,
            "poses": {
                n: d.xpos[i].tolist() + d.xquat[i].tolist() for n, i in self.ids.items()
            },
            "joints": d.qpos[self.drives].tolist(),
            "metrics": self.metrics(),
        }
