"""Build a conceptual bill of materials from the actual compiled mechanism.

The motor and hardware budgets are already in the simulation. Split them by
function without adding a second copy of their mass. Costs are estimates.
"""

import math
import re
from collections import Counter, defaultdict

from .allocation import JOINT_DRIVES
from .effector import evaluate
from .scene import label
from .spec import component


def deck_motors(s):
    """Separate the enclosure volume budget from externally mounted shafts."""
    external = 0
    if s["base"] == "walker" and s["linkage"] in JOINT_DRIVES:
        external += s["driveMotors"]
    if s["armType"] == "serial" and s["armMotors"] > 3:
        external += s["arms"] * s["armMotors"]
    if s.get("legGenome"):
        from .morph_leg import outboard

        external += outboard(s)
    if s.get("armGenome"):
        from .morph_arm import outboard

        external += outboard(s)
    return s["motors"] - s.get("toolMotors", 0) - external


def _role(actuator):
    """Collapse repeated limbs, retaining the function of each motor."""
    if actuator.startswith("arm"):
        key = re.sub(r"^arm\d+_|_servo$", "", actuator)
        role = {
            "yaw": "turntable yaw",
            "shoulder": "shoulder pitch",
            "elbow": "elbow pitch",
            "pitch": "wrist pitch",
            "swivel": "wrist yaw",
            "roll": "tool roll",
            "grip": "gripper",
            "extend": "extension",
        }.get(key, key)
        if key.startswith("strut"):
            role = "telescoping strut"
        return "Arm drives", role
    if actuator in ("left_drive", "right_drive"):
        return "Base drives", "differential steering"
    if actuator.startswith("stride"):
        return "Leg drives", "stride crank"
    if actuator.startswith("lift"):
        return "Leg drives", "extension rack"
    key = re.sub(r"^leg\d+_|_servo$|_motor$", "", actuator)
    return "Leg drives", {"front": "front crank", "rear": "rear crank"}.get(key, key)


def _solids(s, m, scene):
    """Group matching stock by geometry and role. Sizes are local XYZ extents."""
    groups = Counter()
    bought = defaultdict(float)
    for i in scene.robot:
        name = m.geom(i).name
        if s.get("effector") and re.match(r"arm\d+_tool_", name):
            continue
        if name in ("sbc", "power", "load") or name.endswith(
            ("_payload", "_motor", "_housing")
        ):
            continue
        if not (m.geom_contype[i] or m.geom_conaffinity[i]):
            continue  # trim, witness marks and symbolic shafts
        shape = label(m.geom_type[i])
        r, h, d = map(float, m.geom_size[i])
        # Exclude purchased components from fabrication and move their
        # existing modeled mass from raw material into the respective row.
        if "_strut" in name and name.endswith(("_ball", "_trunnion", "_rack")):
            volume = math.pi * r * r * (2 * h if shape == "cylinder" else 4 * r / 3)
            bought[name.rsplit("_", 1)[1]] += s["density"] * volume
            continue
        if re.fullmatch(r"transfer\d+", name):
            bought["caster"] += 0.009
            continue
        if "_wheel" in name and name.endswith(("_rim", "_hub")):
            bought["wheel"] += (
                math.pi * r * r * 2 * h * (440 if name.endswith("_rim") else 2700)
            )
            continue
        if "_shoe" in name and name.endswith("_pad"):
            bought["belt"] += 8 * r * h * d * 1110
            continue
        sizes = {
            "box": (r, h, d),
            "capsule": (r, r, r + h),
            "cylinder": (r, r, h),
            "sphere": (r, r, r),
        }[shape]
        dims = tuple(round(2 * v, 9) for v in sizes)
        role = re.sub(r"(leg|arm|strut|transfer_mount)\d+", r"\1", name)
        role = re.sub(r"(^|_)(left|right)(?=_|$)", "", role).strip("_")
        groups[role.replace("_", " ").capitalize(), shape, dims] += 1
    fabrication = [
        {"name": role, "qty": qty, "shape": shape, "dimensions": list(dims)}
        for (role, shape, dims), qty in groups.items()
    ]
    return fabrication, bought


def generate(s, m, scene, mass):
    """Return line totals for this trial's mass perturbation and nominal prices."""
    material, motor, power, sbc, kit = [
        component(s, k) for k in ("material", "motor", "power", "sbc", "kit")
    ]
    fabrication, bought = _solids(s, m, scene)
    scale = s["conditions"]["massScale"]
    arms, n = s["arms"], s["motors"] - s.get("toolMotors", 0)
    rows = []

    def row(assembly, name, qty, kg, price, note):
        if qty:
            rows.append(
                {
                    "assembly": assembly,
                    "name": name,
                    "qty": int(qty),
                    "kg": kg,
                    "cost": price,
                    "note": note,
                }
            )

    # Material price includes a process waste allowance. Installed weight
    # excludes both that waste and any carried or attached task payload.
    price = material["price"] * 1.18
    row(
        "Frame",
        material["name"] + " · enclosure",
        1,
        s["shell"] * scale,
        s["shell"] * price,
        "Shell estimate with 18% material waste included in price.",
    )
    tool_kg = 0.0
    if s.get("effector"):
        tool = evaluate(s["effector"])
        tool_kg = tool["kg"] * arms
        for part in tool["bom"]:
            row(
                part["assembly"],
                part["name"],
                part["qty"] * arms,
                part["kg"] * arms,
                part["cost"] * arms,
                part["note"],
            )
    other = max(0.0, mass - s["mass"] - tool_kg - sum(bought.values()))
    count = sum(group["qty"] for group in fabrication if group["name"] != "Chassis")
    row(
        "Frame",
        material["name"] + " · links and fittings",
        count,
        other,
        other * price,
        "Grouped concept solids include contact pads. Confirm pad material and joint tolerances.",
    )
    drives = defaultdict(list)
    for i in range(m.nu):
        name = m.actuator(i).name
        if s.get("effector") and re.match(r"arm\d+_tool_", name):
            continue
        drives[_role(name)].append(name)
    for (group, role), names in drives.items():
        row(
            group,
            motor["name"] + " · " + role,
            len(names),
            motor["kg"] * len(names) * scale,
            motor["price"] * len(names),
            ", ".join(names),
        )

    if s["base"] == "wheels":
        row(
            "Running gear",
            "Drive wheel and hub",
            2,
            bought["wheel"],
            6,
            "One wheel per drive motor. Check shaft bore and tire grip.",
        )
        row(
            "Running gear",
            "Ball transfer",
            2,
            bought["caster"],
            4,
            "One stabilizer at each end of the chassis.",
        )
    if s["base"] == "tracks":
        row(
            "Running gear",
            "Track roller and hub",
            4,
            bought["wheel"],
            16,
            "Two rollers per side, including a driven roller.",
        )
        row(
            "Running gear",
            "Track belt",
            2,
            bought["belt"],
            12,
            "One per side. Size to roller spacing."
            if s["belt"]
            else "Roller approximation. Belt mass is absent until linked belts are enabled.",
        )

    # Keep chassis and arm allowances distinct even on a mobile manipulator.
    pivot = kit["pivotPrice"]
    bearing = "bearing" if s["kit"] == "bearing" else "bushing"
    if s["base"] == "walker":
        count = sum(m.joint(j).name.startswith("leg") for j in scene.joints)
        count += sum(
            m.equality(i).name.startswith("leg") and m.equality(i).type[0] == 0
            for i in range(m.neq)
        )
        row(
            "Hardware",
            f"Leg joint {bearing} and pin set",
            count,
            4 * s["legs"] * kit["pivotKg"] * scale,
            count * pivot,
            "Joint allowance includes captive fasteners. Verify sliding and pivot interfaces.",
        )
    else:
        role = (
            "Base anchor set" if s["base"] == "fixed" else f"Drive axle {bearing} set"
        )
        row(
            "Hardware",
            role,
            2,
            2 * kit["pivotKg"] * scale,
            2 * pivot,
            "Allowance for paired mounts and retaining hardware.",
        )

    arm_kg = kit["armKg"] * arms * scale
    if s["armType"] == "parallel" and s["armMotors"] == 6:
        from .parallel_arm import PINION

        count = arms * 6
        row(
            "Arm hardware",
            "Rack and pinion drive set",
            count,
            bought["rack"] + arm_kg * 0.5,
            count * 4.5,
            f"{PINION * 1000:g} mm pinion pitch radius. Match stroke and tooth pitch to each strut.",
        )
        row(
            "Arm hardware",
            "Base universal joint",
            count,
            bought["trunnion"] + arm_kg * 0.25,
            count * 3.5,
            "Two intersecting pivot axes per strut at the backplate.",
        )
        row(
            "Arm hardware",
            "Platform ball stud and socket",
            count,
            bought["ball"] + arm_kg * 0.25,
            count * 2,
            "One spherical connection per strut at the tool plate.",
        )
    elif arms:
        spatial = s["armMotors"] > 3 or s["armType"] == "morph"
        count = sum(
            m.joint(j).name.startswith("arm")
            and not (s.get("effector") and "_tool_" in m.joint(j).name)
            for j in scene.joints
        )
        row(
            "Arm hardware",
            f"Arm {bearing} and retainer set",
            count,
            0.55 * arm_kg,
            count * pivot,
            "One support set per modeled joint. Check thrust and radial loads.",
        )
        if spatial:
            row(
                "Arm hardware",
                "Turntable mounting kit",
                arms,
                0.15 * arm_kg,
                arms * 2.5,
                "Deck flange, mount screws and locking hardware.",
            )
            row(
                "Arm hardware",
                "Link yoke fittings",
                arms * 2,
                0.20 * arm_kg,
                arms * 2,
                "Shoulder and elbow attachments.",
            )
            row(
                "Arm hardware",
                "Instrument spindle fittings",
                arms,
                0.10 * arm_kg,
                arms * 1.5,
                "Check the tool adapter against the wrist interface."
                if s.get("effector")
                else "Retains a rigid probe at the wrist.",
            )
        else:
            row(
                "Arm hardware",
                "Opposing jaw drive kit",
                arms,
                0.45 * arm_kg,
                arms * 3,
                "Paired jaws, reversing linkage and fasteners.",
            )

    row(
        "Power",
        power["name"],
        1,
        power["kg"] * scale,
        power["price"],
        f"{power['V']:g} V, {power['amps']:g} A. Check rail current against peak demand.",
    )
    row(
        "Power",
        "Protection and conversion",
        1,
        0.30 * kit["driverKg"] * scale,
        0.30 * kit["driverPrice"],
        f"Allow for input protection, disconnect and regulated rails for logic and {motor['V']:g} V drives.",
    )
    row(
        "Control",
        sbc["name"],
        1,
        sbc["kg"] * scale,
        sbc["price"],
        "Verify interfaces and connector clearance.",
    )
    row(
        "Control",
        kit["name"],
        1,
        0.70 * kit["driverKg"] * scale,
        0.70 * kit["driverPrice"],
        "Driver or bus adapter allowance. Confirm motor protocol and channel capacity.",
    )
    row(
        "Control",
        "Motor connection and harness",
        n,
        kit["channelKg"] * n * scale,
        kit["channelPrice"] * n,
        f"One channel per motor. Output ratio {s['ratio']:g} to 1. Verify gearing separately.",
    )
    if s.get("legGenome") or s.get("armGenome"):
        from .morphology import structure

        for limb in structure(s):
            for joint in limb["joints"]:
                qty = limb["count"]
                if limb["kind"] == "Arm" and joint["passive"]:
                    row(
                        "Transmission",
                        joint["name"] + " follower",
                        qty,
                        0.0,
                        qty * 3.5,
                        joint["drive"]
                        + ". Verify gear ratio and backlash. Mass in link solids.",
                    )
                if "slide" in joint["axis"].lower():
                    row(
                        "Transmission",
                        limb["kind"] + " · " + joint["name"] + " linear guide",
                        qty,
                        0.0,
                        qty * 4.0,
                        "Include guide and carriage. Powered slides require a drive rack. Mass in structural allowance.",
                    )
                if joint["spring"] > 0:
                    unit = "N/m" if "slide" in joint["axis"].lower() else "N·m/rad"
                    row(
                        "Compliance",
                        limb["kind"] + " · " + joint["name"] + " spring",
                        limb["count"],
                        0.0,
                        1.75 * limb["count"],
                        f"Stiffness {joint['spring']:.4g} {unit}. Check available stroke, fatigue and preload. Mass in structural allowance.",
                    )
                if joint["remote"]:
                    row(
                        "Transmission",
                        limb["kind"] + " · " + joint["name"] + " remote drive",
                        limb["count"],
                        0.0,
                        5 * limb["count"],
                        "Drum, line, guides and tensioning allowance. Verify routing, slack and load. Mass in structural allowance.",
                    )
    return rows, fabrication
