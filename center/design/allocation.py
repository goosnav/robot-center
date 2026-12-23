"""Feasible drive layouts shared by the editor, model builder and search."""

from .effector import motors as tool_drives

# The conventional sagittal families also support two-legged builds.
LEG_DRIVES = {"rrr": 3, "fivebar": 2}
JOINT_DRIVES = {**LEG_DRIVES, "spider": 3}
ARM_DRIVES = {"serial": (3, 4, 5, 6), "parallel": (3, 6), "scara": (3,)}
MAX_MOTORS = 8 * 3 + 2 * (6 + 1)


def arm_choices(s, count):
    mounted = s.get("effector") is not None
    if not count:
        if mounted:
            return []
        return [("serial" if s["armType"] == "auto" else s["armType"], 0)]
    if s["armType"] == "morph":
        if s["task"] in ("pick", "carry"):
            return []
        return [("morph", n) for n in (3, 4, 5, 6) if s["armMotors"] in (0, n)]
    families = ARM_DRIVES if s["armType"] == "auto" else [s["armType"]]
    result = []
    for family in families:
        for n in ARM_DRIVES[family]:
            if s["armMotors"] and s["armMotors"] != n:
                continue
            if n == 3 and (mounted or (s["task"] == "reach" and s["targetSpread"])):
                continue
            if n != 3 and (
                s["task"] in ("pick", "carry")
                or (
                    not mounted
                    and not s["armMotors"]
                    and s["task"] != "reach"
                    and not s["motors"]
                )
            ):
                continue
            result.append((family, n))
    return result


def leg_choices(s, base, family, legs):
    per = s["legMotors"]
    if base != "walker":
        return [] if per else [0 if base == "fixed" else 2]
    if family == "morph":
        if per:
            return [legs * per]
        return [legs * 2, legs, legs * 3] + ([2] if legs > 2 else [])
    if family == "spider" and legs < 4:
        return []
    if family in JOINT_DRIVES:
        drives = JOINT_DRIVES[family]
        return [legs * drives] if per in (0, drives) else []
    maximum = legs * (2 if family == "serial" else 1)
    if per:
        return [legs * per] if legs * per <= maximum else []
    return [2, 1, *range(3, maximum + 1)]


def allocations(s, base, family, legs, arms, total=0):
    """Yield arm type, drives per arm, base drives and complete motor count."""
    extra = tool_drives(s.get("effector"))
    for kind, per_arm in arm_choices(s, arms):
        for drives in leg_choices(s, base, family, legs):
            n = drives + (per_arm + extra) * arms
            if n and (not total or n == total):
                yield kind, per_arm, drives, n


def assign(s):
    """Resolve one preview without altering the requested budget."""
    if s.get("effector") is not None and not arm_choices(s, s["arms"]):
        raise ValueError(
            "Mount end effectors on serial arms with 4–6 axes or parallel arms with 6 axes. "
            "Use Reach for positioning and the end effector bench for grasp trials."
        )
    if s["task"] in ("pick", "carry") and s["armMotors"] not in (0, 3):
        raise ValueError(
            "Pick and carry need the three-motor gripper arm. Select Reach for positioning arms."
        )
    if s["task"] in ("pick", "reach", "carry") and not s["arms"]:
        raise ValueError("Add at least one arm")
    if s["base"] == "fixed" and not s["arms"]:
        raise ValueError("Add an arm to the fixed base")
    if s["linkage"] == "spider" and s["legs"] == 2 and s["base"] == "walker":
        raise ValueError("A radial spider requires 4, 6 or 8 legs")
    tools = tool_drives(s.get("effector")) * s["arms"]
    bases = [s["base"]]
    if s["base"] == "auto":
        bases = (
            ["walker"]
            if s["task"] in ("walk", "run", "jump")
            else ["walker", "wheels", "tracks"]
        )
        if s["task"] in ("reach", "pick"):
            bases.insert(0, "fixed")
    for base in bases:
        families = [s["linkage"]]
        if s["linkage"] == "auto":
            families = ["parallel"]
            if base == "walker":
                families = (
                    [*JOINT_DRIVES, "parallel", "serial"]
                    if s["task"] in ("walk", "run")
                    or s["motors"] - tools > (s["legs"] or 2) + 3 * s["arms"]
                    else ["parallel", "serial", *JOINT_DRIVES]
                )
        for family in families:
            for legs in [s["legs"]] if s["legs"] else [2, 4, 6, 8]:
                match = next(
                    allocations(s, base, family, legs, s["arms"], s["motors"]), None
                )
                if match:
                    kind, per_arm, drives, total = match
                    s.update(
                        base=base,
                        linkage=family,
                        legs=legs,
                        armType=kind,
                        armMotors=per_arm,
                        motors=total,
                        driveMotors=drives,
                        toolMotors=tools,
                    )
                    return
    if tools:
        raise ValueError(
            "Check total motors. Include the base, positioning axes and one extra "
            "motor for each gripper, or choose Auto."
        )
    if (
        s["targetSpread"]
        and s["task"] == "reach"
        and (
            s["armMotors"] == 3
            or s["armType"] == "scara"
            or (s["base"] == "fixed" and s["motors"] == s["arms"] * 3)
        )
    ):
        raise ValueError(
            "A target region needs 4–6 positioning motors per arm. Set target spread to zero for gripper arms."
        )
    if s["arms"] and not arm_choices(s, s["arms"]):
        raise ValueError(
            "Use 3–6 motors for serial, 3 or 6 for parallel, or 3 for SCARA."
        )
    if s["base"] == "walker" and s["linkage"] in JOINT_DRIVES:
        drives = JOINT_DRIVES[s["linkage"]]
        raise ValueError(
            f"This mechanism needs {drives} drives per leg. Check the arm count and total motors or choose Auto."
        )
    raise ValueError(
        "No compatible motor counts. Check the total and per-limb settings or select Auto."
    )
