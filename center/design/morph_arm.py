"""Joint-level synthesis for spatial positioning arms.

Each gene contributes one joint followed by a +Y link. Length weights divide
the requested reach. The same expansion matrix drives kinematics, follower
constraints, and the projection of joint loads into actuator coordinates.
"""

from math import cos, dist, pi, sin
from xml.etree.ElementTree import SubElement as node

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares

from ..sim import bounded
from .arm_math import _vector
from .effector import tcp
from .manipulator import _couple, _joint, _motor, mount, mount_note
from .mobile import _vec
from .spec import component

AXES = {"X": (1, 0, 0), "Y": (0, 1, 0), "Z": (0, 0, 1), "P": (0, 1, 0)}
LABELS = {"X": "Pitch X", "Y": "Roll Y", "Z": "Yaw Z", "P": "Slide Y"}
PITCH = 0.015  # effective rack travel, m per output radian
TORQUE_KP = 42.0
RACK_KP = 2.5
GAINS = (-1.0, -0.5, 0.5, 1.0)


def _gene(rng, axis, home=0.0, source=-1):
    return {
        "axis": axis,
        "weight": round(rng.uniform(0.65, 1.55), 5),
        "home": round(home, 5),
        "remote": bool(source < 0 and rng.random() < 0.52),
        "source": source,
        "gain": float(rng.choice(GAINS)) if source >= 0 else 1.0,
        "spring": 0.0
        if axis == "P" or rng.random() < 0.53
        else round(rng.uniform(0.01, 0.12), 5),
    }


def generate(rng, drives, parent=None):
    """Sample axes or inherit a chain, including insertion and deletion of followers."""
    if drives not in (3, 4, 5, 6):
        raise ValueError("Generated arms need 3–6 independent drives")
    inherited = bool(parent) and sum(g["source"] < 0 for g in parent) == drives
    if inherited:
        genes = [g.copy() for g in parent]
        # Replacing an active hinge must not invalidate a downstream follower.
        k = int(rng.integers(len(genes)))
        g = genes[k]
        fixed = g["source"] >= 0 or any(j["source"] == k for j in genes)
        mutation = int(rng.integers(5))
        if mutation == 0 or (mutation == 1 and g["source"] >= 0):
            choices = [a for a in AXES if a != g["axis"] and (a != "P" or not fixed)]
            g["axis"] = str(rng.choice(choices))
            g["home"] = 0.0
            if g["axis"] == "P":
                g["spring"] = 0.0
        elif mutation == 1:
            g["remote"] = not g["remote"]
        elif mutation == 2 and g["axis"] != "P":
            g["spring"] = round(rng.uniform(0.005, 0.18), 5)
        elif mutation == 3 and g["axis"] != "P":
            g["home"] = round(float(np.clip(g["home"] + rng.normal(0, 0.2), -2, 2)), 5)
        elif g["source"] >= 0:
            upstream = [
                i
                for i, j in enumerate(genes[:k])
                if j["source"] < 0 and j["axis"] != "P"
            ]
            g["source"] = int(rng.choice(upstream))
            g["gain"] = float(rng.choice(GAINS))
        # Mutate link proportions on every birth, even when the graph stays fixed.
        g["weight"] = round(
            float(np.clip(g["weight"] * rng.uniform(0.68, 1.4), 0.35, 2.0)), 5
        )
        followers = [i for i, j in enumerate(genes) if j["source"] >= 0]
        if followers and rng.random() < 0.25:
            remove = int(rng.choice(followers))
            genes.pop(remove)
            for j in genes:
                if j["source"] > remove:
                    j["source"] -= 1
            return genes
        insert = rng.random() < 0.35
    else:
        # Seed enough translation directions for a position task, varying the
        # order of joints, their placement and home bend. Mutation can break it.
        axes = rng.choice(list(AXES), size=drives).tolist()
        first = int(rng.integers(2))
        second = int(rng.integers(first + 1, drives))
        yaw = int(rng.choice([i for i in range(drives) if i not in (first, second)]))
        axes[first] = axes[second] = "X"
        axes[yaw] = "Z"
        bends = {
            first: rng.uniform(0.75, 1.2),
            second: -rng.uniform(1.12, 1.55),
            yaw: rng.uniform(-0.48, -0.15),
        }
        genes = [_gene(rng, a, bends.get(i, 0.0)) for i, a in enumerate(axes)]
        insert = rng.random() < 0.60
    hinges = [i for i, g in enumerate(genes) if g["source"] < 0 and g["axis"] != "P"]
    if insert and hinges and len(genes) < drives + 2:
        src = int(rng.choice(hinges))
        at = int(rng.integers(src + 1, len(genes) + 1))
        for j in genes:
            if j["source"] >= at:
                j["source"] += 1
        genes.insert(at, _gene(rng, str(rng.choice(["X", "Y", "Z"])), source=src))
    if drives == 3 and not inherited and rng.random() < 0.33:
        # At the minimum budget no free axis remains after seeding pitch,
        # yaw and elbow flexion. Also explore a slide or axial rotation.
        sources = {j["source"] for j in genes}
        pitch = [
            i
            for i, g in enumerate(genes)
            if g["source"] < 0 and g["axis"] == "X" and i not in sources
        ]
        if pitch:
            genes[int(rng.choice(pitch))] = _gene(rng, str(rng.choice(["P", "Y"])))
    return genes


def validate(genome, drives):
    if not isinstance(genome, list) or len(genome) > 8:
        raise ValueError("Use up to eight generated arm joints")
    if not genome:
        if drives is None:
            return []
        # Stable initial assemblies were selected against the probe and each
        # standard mounted tool. Search uses its own RNG to breed alternatives.
        seed = {3: 5, 4: 5, 5: 1, 6: 9}.get(drives)
        return generate(np.random.default_rng(seed), drives)
    result = []
    for gene in genome:
        if not isinstance(gene, dict) or set(gene) != {
            "axis",
            "weight",
            "home",
            "remote",
            "source",
            "gain",
            "spring",
        }:
            raise ValueError("Invalid generated arm joint fields")
        a, src = gene["axis"], gene["source"]
        if (
            not isinstance(a, str)
            or a not in AXES
            or type(gene["remote"]) != bool
            or type(src) != int
        ):
            raise ValueError("Check generated arm axis, drive and source")
        g = gene.copy()
        for k, lo, hi in [
            ("home", -2, 2),
            ("weight", 0.35, 2),
            ("spring", 0, 0.2),
            ("gain", -1, 1),
        ]:
            g[k] = bounded(g[k], lo, hi)
        if a == "P" and (src != -1 or g["home"] or g["spring"]):
            raise ValueError("Use an independent centered rack")
        if src != -1:
            if (
                not (0 <= src < len(result))
                or result[src]["source"] != -1
                or result[src]["axis"] == "P"
                or g["remote"]
                or g["gain"] not in GAINS
            ):
                raise ValueError("Couple a follower to a preceding powered hinge")
        elif g["gain"] != 1:
            raise ValueError("Driven joints have unit gain")
        result.append(g)
    n = sum(g["source"] < 0 for g in result)
    if (
        n not in (3, 4, 5, 6)
        or len(result) > n + 2
        or (drives is not None and drives != n)
    ):
        raise ValueError(
            "Match the generated arm motor count and allow at most two followers"
        )
    return result


def outboard(s):
    return s["arms"] * sum(not g["remote"] and g["source"] < 0 for g in s["armGenome"])


def describe(s):
    genes = s["armGenome"]
    unit = s["reach"] / sum(g["weight"] for g in genes)
    rows = []
    for i, g in enumerate(genes):
        passive = g["source"] >= 0
        drive = "Remote" if g["remote"] else "Direct"
        if passive:
            drive = f"Coupled to joint {g['source'] + 1} × {g['gain']:g}"
        rows.append(
            {
                "name": f"Joint {i + 1}",
                "axis": LABELS[g["axis"]],
                "drive": drive,
                "length": unit * g["weight"],
                "spring": g["spring"],
                "passive": passive,
                "remote": g["remote"],
            }
        )
    return rows


def _rotation(axis, angle):
    c, s = cos(angle), sin(angle)
    if axis == "X":
        return ((1, 0, 0), (0, c, -s), (0, s, c))
    if axis == "Y":
        return ((c, 0, s), (0, 1, 0), (-s, 0, c))
    return ((c, -s, 0), (s, c, 0), (0, 0, 1))


class Chain:
    def __init__(self, s, index):
        self.genes = s["armGenome"]
        self.prefix = f"arm{index}_"
        self.keys = [f"joint{i + 1}" for i in range(len(self.genes))]
        self.active = [i for i, g in enumerate(self.genes) if g["source"] < 0]
        self.n = len(self.active)
        x = (2 * index - 1) * 0.30 * s["length"] if s["arms"] == 2 else 0.0
        deck = s["height"] / 2
        self.mount = np.array([x, 0, deck + max(0.047, 3.5 * s["section"])])
        self.goal = np.array([x, s["distance"], deck + s["reachZ"]]) + s.get(
            "conditions", {}
        ).get("targetOffset", 0)
        self.lengths = [row["length"] for row in describe(s)]
        self.extra = tcp(s["effector"]) if s.get("effector") else 0.0
        self.axes = [g["axis"] for g in self.genes]
        self.home = [
            g["home"] * (-1 if x < 0 and g["axis"] == "Z" else 1) for g in self.genes
        ]
        self.matrix = np.zeros((len(self.genes), self.n))
        self.stops = np.zeros((self.n, 2))
        for i, g in enumerate(self.genes):
            src = g["source"]
            j = self.active.index(src if src >= 0 else i)
            self.matrix[i, j] = g["gain"]
            if src < 0:
                slide = g["axis"] == "P"
                limit = min(0.27 * self.lengths[i], 0.026) if slide else 1.95
                if s["motor"] == "lx16":
                    limit = min(
                        limit, 2 * pi / (3 * s["ratio"]) * (PITCH if slide else 1)
                    )
                self.stops[j] = [-limit, limit]

    def expand(self, q):
        return self.matrix @ q

    def _evaluate(self, q):
        p = self.mount.copy()
        rotation = np.eye(3)
        axes = np.empty((len(self.genes), 3))
        origins = np.empty_like(axes)
        for i, v in enumerate(self.expand(q)):
            a = self.axes[i]
            origins[i] = p
            axes[i] = rotation @ AXES[a]
            if a == "P":
                p += v * axes[i]
            else:
                rotation = rotation @ _rotation(a, self.home[i] + v)
            p += self.lengths[i] * rotation[:, 1]
        p += self.extra * rotation[:, 1]
        return p, origins, axes

    def fk(self, q):
        return self._evaluate(q)[0]

    def jacobian(self, q):
        p, origins, axes = self._evaluate(q)
        jac = np.cross(axes, p - origins)
        for i, axis in enumerate(self.axes):
            if axis == "P":
                jac[i] = axes[i]
        return jac.T @ self.matrix

    def ik(self, target, hint):
        """Find a bounded least-squares pose, reporting residuals at local minima."""
        best = hint
        error = dist(self.fk(best), target)
        for seed in (hint, 0.45 * self.stops[:, 0], 0.45 * self.stops[:, 1]):
            if error < 1e-8:
                break
            opt = least_squares(
                lambda q: self.fk(q) - target,
                seed,
                jac=self.jacobian,
                bounds=self.stops.T,
                method="dogbox",
                max_nfev=26,
                gtol=1e-10,
                xtol=1e-10,
                ftol=1e-10,
            )
            residual = dist(opt.fun, [0, 0, 0])
            if residual < error:
                best, error = opt.x, residual
        return best


def _assembly(s, arm, body, actuator, motor_mass, tools, equality):
    steel, ink, teal, amber = (
        ".58 .64 .67 1",
        ".16 .22 .24 1",
        ".08 .48 .46 1",
        ".95 .53 .15 1",
    )
    t = s["section"]

    def part(parent, key, shape, size, pos, color, axis=None, mass=None):
        geom = node(
            parent,
            "geom",
            name=arm.prefix + key,
            type=shape,
            size=_vec(*size),
            pos=_vec(*pos),
            rgba=color,
            density=str(s["density"]),
        )
        if axis is not None:
            geom.set("zaxis", _vec(*axis))
        if mass is not None:
            geom.set("mass", str(mass))
        if mass == 0:
            geom.set("contype", "0")
            geom.set("conaffinity", "0")

    x, _, top = arm.mount
    deck = s["height"] / 2
    part(body, "flange", "cylinder", (1.8 * t, 0.0025), (x, 0, deck + 0.0025), ink)
    # Leave clearance at the first bearing seat. A fixed pedestal participates
    # in contacts with the first link even with parent filtering enabled.
    seat = min(1.22 * t, 0.34 * arm.lengths[0])
    if arm.axes[0] == "Z":
        seat = 0.77 * seat + (0.0036 if arm.genes[0]["spring"] else 0.0)
    half_post = (top - seat - 0.0006 - deck) / 2
    part(body, "post", "cylinder", (t, half_post), (x, 0, deck + half_post), steel)
    link = body
    for i, g in enumerate(arm.genes):
        key = arm.keys[i]
        k = arm.prefix + key
        source = g["source"]
        slide = g["axis"] == "P"
        axis = AXES[g["axis"]]
        limits = arm.stops[arm.active.index(i)] if source < 0 else (-2, 2)
        pos = arm.mount if not i else (0, arm.lengths[i - 1], 0)
        guide = link
        link = _joint(link, k, pos, axis, limits, slide, arm.home[i] * np.asarray(axis))
        if source >= 0:
            _couple(equality, k, arm.prefix + arm.keys[source], g["gain"])
        else:
            _motor(
                s,
                actuator,
                link,
                scale=PITCH if slide else 1,
                kp=RACK_KP if slide else TORQUE_KP,
            )
        length = arm.lengths[i]
        r = min(1.22 * t, 0.34 * length, 0.34 * arm.lengths[i - 1] if i else t * 1.5)
        half = 0.91 * r if slide else 0.77 * r
        if source >= 0:
            label, color, mass = "_follower", amber, 0.002
        elif g["remote"]:
            label, color, mass = "_pulley", steel, 0.003
        else:
            label, color, mass = "_motor", ink, motor_mass
        if slide:
            # Fixed guide bridges to the moving carriage across its stroke.
            # The nested rail and carriage intentionally overlap.
            part(
                guide,
                key + "_guide",
                "box",
                (0.35 * r, max(0.35 * r, limits[1] - 0.60 * half), 0.36 * r),
                pos,
                ink,
            )
            part(link, key + label, "box", (r, half, r), (0, 0, 0), color, mass=mass)
        else:
            part(link, key + label, "cylinder", (r, half), (0, 0, 0), color, axis, mass)
            part(
                link,
                key + "_cap",
                "cylinder",
                (0.55 * r, 0.001),
                (half + 0.001) * np.asarray(axis),
                steel if source >= 0 else amber,
                axis,
                0,
            )
        if g["spring"]:
            link.find("joint").set("stiffness", str(g["spring"]))
            part(
                link,
                key + "_spring",
                "cylinder",
                (0.82 * r, 0.0018),
                -(half + 0.0018) * np.asarray(axis),
                amber,
                axis,
                0.001,
            )
        # Structural channel and wear rail. Rack travel adds to the nominal span.
        part(
            link,
            key + "_beam",
            "box",
            (0.49 * r, length / 2, 0.45 * r),
            (0, length / 2, 0),
            steel if slide else teal,
        )
        part(
            link,
            key + "_rail",
            "box",
            (0.31 * r, 0.39 * length, 0.07 * r),
            (0, length / 2, 0.52 * r),
            ink if slide else steel,
        )
    tip = arm.lengths[-1]
    if s.get("effector"):
        part(
            link,
            "wrist_adapter",
            "cylinder",
            (s["effector"]["flange"] / 2, 0.0015),
            (0, tip - 0.0015, 0),
            steel,
            AXES["Y"],
        )
        mount(s, link, tools, equality, arm.prefix, (0, tip, 0))
        return
    part(
        link,
        "probe",
        "cylinder",
        (0.63 * r, 0.0016),
        (0, tip - 0.0016, 0),
        amber,
        AXES["Y"],
    )
    node(link, "site", name=arm.prefix + "tool", pos=_vec(0, tip, 0), size=".001")
    if s["task"] == "reach" and s["payload"]:
        part(
            link,
            "payload",
            "box",
            (0.008, 0.006, 0.008),
            (0, tip + 0.006, 0),
            amber,
            mass=s["payload"] / s["arms"],
        )


def build(body, actuator, equality, contact, world, s, tools):
    motor_mass = component(s, "motor")["kg"] * s["conditions"]["massScale"]
    chassis = body.find("geom[@name='chassis']")
    chassis.set("mass", str(float(chassis.get("mass")) - motor_mass * outboard(s)))
    arms = []
    for index in range(s["arms"]):
        arm = Chain(s, index)
        _assembly(s, arm, body, actuator, motor_mass, tools, equality)
        target = np.zeros(arm.n)
        if s["task"] == "reach":
            node(
                world,
                "geom",
                name=f"reach_goal{index}",
                type="sphere",
                size=".005",
                pos=_vec(*(arm.goal + [0, 0, s["z"]])),
                contype="0",
                conaffinity="0",
                rgba=".92 .49 .11 .42",
            )
            target = arm.ik(arm.goal, target)
        slide = np.array([arm.axes[i] == "P" for i in arm.active])
        pitch = np.where(slide, PITCH, 1.0)
        kp = np.where(slide, RACK_KP, TORQUE_KP)
        arms.append((arm, target / pitch, pitch / kp))
    s["_morph_arms"] = arms
    s.pop("_morph_dofs", None)


def drive(s, model, data):
    slots = slice(s["driveMotors"], model.nu - s["toolMotors"])
    t = min(1.0, max(0.0, (data.time / s["duration"] - 0.04) / 0.76))
    blend = t**3 * (10 - 15 * t + 6 * t * t)
    if "_morph_dofs" not in s:
        s["_morph_dofs"] = [
            np.array([model.joint(arm.prefix + k).dofadr[0] for k in arm.keys])
            for arm, _, _ in s["_morph_arms"]
        ]
    demand = np.empty(s["armMotors"] * s["arms"])
    for i, (arm, target, inverse_stiffness) in enumerate(s["_morph_arms"]):
        # Virtual work includes loads at coupled pivots and spring reactions.
        dofs = s["_morph_dofs"][i]
        load = arm.matrix.T @ (data.qfrc_bias[dofs] - data.qfrc_spring[dofs])
        demand[i * arm.n : (i + 1) * arm.n] = blend * target + load * inverse_stiffness
    if s["policy"] and s["base"] == "fixed":
        a, b, c, d, e, f = s["policy"]
        load = data.actuator_force[slots] / s["torque"]
        demand += 0.02 * np.tanh(
            a
            + b * t
            + c * t * t
            + (d + e * t) * load
            + f * data.actuator_velocity[slots]
        )
    low, high = model.actuator_ctrlrange[slots].T
    rate = 0.01 * s["rpm"] * pi / 30
    ctrl = data.ctrl[slots]
    ctrl += np.clip(np.clip(demand, low, high) - ctrl, -rate, rate)
    return 0.0, 0.0


def result(s, model, data, state):
    from .serial_arm import result as probe_result

    return probe_result(s, model, data, state)


def _equations(arm, q, point, jac, rank, units):
    scale = 1 / 0.0254 if units == "in" else 1000

    def vector(v):
        return "(" + ", ".join(f"{x * scale:.5g}" for x in v) + f") {units}"

    rows = []

    def add(title, formula, values, note):
        rows.append(
            {"title": title, "formula": formula, "values": values, "note": note}
        )

    coupling = []
    for i, j in enumerate(arm.matrix):
        source = int(np.argmax(abs(j)))
        coupling.append(f"u{i + 1} = {j[source]:g} q{source + 1}")
    add(
        "Joint coupling",
        "u = C q",
        ", ".join(coupling),
        "The q values are independent output deflections. Each follower copies one upstream hinge through its signed ratio.",
    )
    add(
        "Forward kinematics",
        "R₀ = I,   Rᵢ = Rᵢ₋₁ Rot(aᵢ, hᵢ + uᵢ),   pᵢ = pᵢ₋₁ + Lᵢ Rᵢ ŷ",
        f"p₀ = {vector(arm.mount)},   L = {vector(arm.lengths)},   TCP = {vector(point)}",
        "Accumulate local rotations and links in joint order. A slide keeps the old rotation and replaces Lᵢ with Lᵢ + uᵢ.",
    )
    add(
        "Joint sequence",
        "θᵢ = hᵢ + uᵢ,   dᵢ = uᵢ for slides",
        ", ".join(
            f"{a}{i + 1} = "
            + (f"{scale * v:.5g} {units}" if a == "P" else f"{arm.home[i] + v:.5g} rad")
            for i, (a, v) in enumerate(zip(arm.axes, arm.expand(q)))
        ),
        "Home offsets h in radians by joint are "
        + ", ".join(f"{v:.5g}" for v in arm.home)
        + ". Axis P slides along local +Y.",
    )
    if arm.extra:
        add(
            "End effector",
            "p = pₙ + Lₜ Rₙ ŷ",
            f"Lₜ = {arm.extra * scale:.5g} {units}",
            "The tool extends the final link from its flange to its contact center.",
        )
    add(
        "Inverse kinematics",
        "min ‖p(q) − target‖²,   qₘᵢₙ ≤ q ≤ qₘₐₓ",
        f"Position = {vector(point)}",
        "Bounded least squares first tries the displayed controls, then alternate starting poses. Orientation is free.",
    )
    add(
        "Velocity Jacobian",
        "ṗ = J q̇,   J = Jᵤ C,   Jᵤᵢ = aᵢ × (p − oᵢ) or aᵢ for slides",
        f"Rank = {rank},   J columns = "
        + ", ".join(
            vector(col) + ("/rad" if arm.axes[i] != "P" else "/m")
            for col, i in zip(jac.T, arm.active)
        ),
        "Each axis aᵢ and pivot oᵢ is expressed in chassis coordinates. Slider inputs use metres.",
    )
    if any(g["spring"] for g in arm.genes):
        add(
            "Torsion springs",
            "τₛ = −Cᵀ diag(k) u",
            "k = (" + ", ".join(f"{g['spring']:g}" for g in arm.genes) + ") N·m/rad",
            "The unloaded spring position is the home pose. Coupled joints transmit their reactions back to the driving hinge.",
        )
    return rows


def solve(s, m, d, index, inputs=None, target=None, units="in"):
    if type(index) is not int or not 0 <= index < s["arms"]:
        raise ValueError("Choose an arm on this robot")
    if units not in ("in", "mm"):
        raise ValueError("Choose inches or millimeters")
    arm = Chain(s, index)
    ids = [m.joint(arm.prefix + key).id for key in arm.keys]
    hint = (
        np.zeros(arm.n)
        if inputs is None
        else np.array(_vector(inputs, arm.n, "arm controls"))
    )
    q = np.clip(hint, *arm.stops.T)
    notes = []
    if s.get("effector"):
        notes.append(mount_note(s["effector"]))
    if any(g["remote"] for g in arm.genes):
        notes.append(
            "Remote drives keep motor mass on the deck. Transmission is ideal, without cable stretch or routing losses."
        )
    if not np.array_equal(q, hint):
        notes.append("Commands were clipped to the joint limits.")
    if target is not None:
        target = np.array(_vector(target, 3, "tool target"))
        q = arm.ik(target, q)
        if dist(arm.fk(q), target) > 1e-6:
            notes.append(
                "No exact position found from the sampled starting poses. The residual describes this local solution."
            )
    d.qpos[m.jnt_qposadr[ids]] = arm.expand(q)
    mj.mj_forward(m, d)
    base = d.body("base")
    rot = base.xmat.reshape(3, 3)
    point = arm.fk(q)
    tool = d.site(arm.prefix + "tool").xpos
    if dist(point, (tool - base.xpos) @ rot) > 1e-7:
        raise ValueError("The compiled arm and tool equations disagree")
    jac = arm.jacobian(q)
    rank = int(np.linalg.matrix_rank(jac, tol=s["reach"] * 1e-7))
    if rank < 3:
        notes.append("The tool loses at least one translation direction at this pose.")
    controls = [
        {
            "label": f"J{i + 1} · {LABELS[arm.axes[i]]}",
            "symbol": f"q{j + 1}",
            "value": float(q[j]),
            "min": float(lo),
            "max": float(hi),
            "unit": "m" if arm.axes[i] == "P" else "rad",
        }
        for j, (i, (lo, hi)) in enumerate(zip(arm.active, arm.stops))
    ]
    # Show a single continuous YZ slice selected by first-order travel.
    pivot = int(np.argmax(np.linalg.norm(jac[1:, :], axis=0) * arm.stops[:, 1]))
    sweep = q.copy()
    trace = []
    for angle in np.linspace(*arm.stops[pivot], 101):
        sweep[pivot] = angle
        trace.append(arm.fk(sweep).tolist())
    notes.append(
        f"The blue trace sweeps q{pivot + 1} at the displayed settings of the other drives. Check collisions and loading in simulation."
    )
    return {
        "controls": controls,
        "point": point.tolist(),
        "axes": [1, 2],
        "trace": trace,
        "chain": ((d.xanchor[ids] - base.xpos) @ rot).tolist() + [point.tolist()],
        "equations": _equations(arm, q, point, jac, rank, units),
        "jacobian": jac.tolist(),
        "singular": rank < 3,
        "notes": notes,
    }
