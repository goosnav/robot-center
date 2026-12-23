"""First-order sizing and electrical load model. Inputs in SI, strengths in MPa."""

import math

from . import bom, effector
from .spec import component


def beam(force, span, material, diameter):
    # Round cantilever. Printed moduli and strengths already include orientation derating.
    inertia = math.pi * diameter**4 / 64
    ei = inertia * material["modulus"] * 1e6
    stress = force * span * diameter / (2 * inertia * 1e6)
    return {
        "stress": stress,
        "margin": material["strength"] / max(stress, 1e-9),
        "deflection": force * span**3 / (3 * ei),
        "buckling": math.pi**2 * ei / (2 * span) ** 2,
    }


def size(s):
    mat, motor, power, sbc = [
        component(s, k) for k in ("material", "motor", "power", "sbc")
    ]
    kit = component(s, "kit")
    s["density"] = mat["density"] * mat["fill"]
    s["torque"] = (
        motor["torque"] * s["ratio"] * (kit["gearEfficiency"] if s["ratio"] != 1 else 1)
    )
    s["rpm"] = motor["rpm"] / s["ratio"]
    L, W, H = s["length"], s["width"], s["height"]
    s["shell"] = s["density"] * (L * W * 2 + (L + W) * 2 * H) * mat["wall"] * 0.6
    n = s["motors"] - s.get("toolMotors", 0)
    tip_mass = effector.evaluate(s["effector"])["kg"] if s.get("effector") else 0
    s["driveMass"] = kit["driverKg"] + kit["channelKg"] * n
    s["hardware"] = (
        s["driveMass"]
        + kit["pivotKg"] * (s["legs"] * 4 if s["base"] == "walker" else 2)
        + kit["armKg"] * s["arms"]
    )
    s["mass"] = s["shell"] + s["hardware"] + sbc["kg"] + motor["kg"] * n + power["kg"]
    # Iterate section weight into the worst simple cantilever load.
    d = 0.008
    span = max(
        s["reach"] * 0.65 if s["arms"] else 0.01,
        max(s["upper"], s["lower"]) if s["base"] == "walker" else s["radius"],
    )
    for _ in range(8):
        moving = s["density"] * math.pi * d * d / 4 * span
        F = (
            9.81
            * max(
                (
                    s["mass"]
                    + s["arms"] * tip_mass
                    + s["payload"]
                    + moving * 3 * s["legs"]
                )
                / max(1, s["legs"] // 2)
                if s["base"] == "walker"
                else s["mass"] / 4,
                tip_mass + s["payload"] / max(1, s["arms"]) + 2 * moving,
            )
            * 1.45
        )
        stress_d = (
            32 * F * span * max(2, s["minMargin"]) / (math.pi * mat["strength"] * 1e6)
        ) ** (1 / 3)
        stiffness_d = (
            64 * F * span**2 * 80 / (3 * math.pi * mat["modulus"] * 1e6)
        ) ** 0.25
        step = 0.0005 if mat["fill"] < 1 else 0.001
        d = math.ceil(max(stress_d, stiffness_d, mat["wall"] * 2) / step) * step
    s.update(section=d, force=F, span=span)


def electrical(s):
    motor = component(s, "motor")
    # Effective winding loss at blocked shaft and board-side idle draw.
    idle = (
        component(s, "sbc")["watts"]
        + component(s, "kit")["driverW"]
        + (s["motors"] - s.get("toolMotors", 0)) * motor["idleA"] * motor["V"]
    )
    copper = max(0, motor["stallA"] - motor["idleA"]) * motor["V"] / s["torque"] ** 2
    return idle, copper


def report(s, m, scene, com, stats=None):
    motor, power, mat, sbc = [
        component(s, k) for k in ("motor", "power", "material", "sbc")
    ]
    n = s["motors"] - s.get("toolMotors", 0)
    mass = float(m.body_subtreemass[scene.base]) - (
        s["payload"] if s["task"] not in ("carry", "pick") else 0
    )
    rows, fabrication = bom.generate(s, m, scene, mass)
    cost = sum(r["cost"] for r in rows)
    idle, copper = electrical(s)
    nominal = motor["continuous"] * 0.45 * s["ratio"]
    watts = (
        idle + n * (nominal * s["rpm"] * math.pi / 60 / 0.75 + nominal**2 * copper)
    ) / 0.90
    stats = stats or {}
    watts = stats.get("watts", watts)
    peak = stats.get("peakW", (idle + n * motor["V"] * motor["stallA"]) / 0.9)
    runtime = power["Wh"] * 0.8 * 60 / watts if power["Wh"] > 0 else None
    dimensions = (scene.high - scene.low).tolist()
    warnings = [
        "Estimated loads, heat, prices and material properties. Verify on a prototype.",
        "Verify actuator fit, wiring and clearances. The packing check only resolves the board and power package.",
    ]
    onboard = bom.deck_motors(s)
    if onboard < n:
        warnings.append(
            f"{n - onboard} external motors are outside the enclosure budget. Check each joint housing against its actual motor envelope."
        )
    joint_motors = 0
    if s["base"] == "walker" and s["linkage"] == "spider":
        joint_motors += s["driveMotors"]
    if s["armType"] == "serial" and s["armMotors"] > 3:
        joint_motors += s["armMotors"] * s["arms"]
    if s.get("legGenome") or s.get("armGenome"):
        warnings.append(
            "Generated mechanism. Check bearings, preload, transmission routing, motor clearance and link stiffness before fabrication."
        )
        if s.get("armGenome"):
            warnings.append(
                "Remote arm drives use ideal unit-ratio transmission. Measure losses and backlash."
            )
        if s.get("legGenome") and s["legGenome"]["route"] != "direct":
            warnings.append(
                "Knee cable uses a compliant antagonistic pair. Check preload, pulley radii and slack."
            )
    else:
        warnings.append(
            f"Motor mass model places {joint_motors} drives at their joints and {n - joint_motors} in the chassis."
        )
    violations = []
    if s["overrides"]:
        warnings.append("Includes local component overrides.")
    if not stats:
        warnings.append(
            "Preview uses assumed duty and simultaneous stall demand. Simulate to sample electrical loads."
        )
    if s["base"] == "tracks" and not s["belt"]:
        warnings.append("Roller approximation. Use linked belts for validation.")
    if s["base"] == "walker" and s["driveMotors"] == 1 and s["task"] == "turn":
        violations.append("Steering needs independent drives")
    if s["task"] in ("travel", "turn") and s["base"] == "fixed":
        violations.append("A stationary base cannot travel")
    for k, val in zip(
        ("maxLength", "maxWidth", "maxHeight", "maxMass", "maxCost"),
        [*dimensions, mass, cost],
    ):
        if s[k] and val > s[k] + 1e-8:
            units = "in" if s["units"] == "in" else "mm"
            required = (
                f"{val / (0.0254 if units == 'in' else 0.001):.3f} {units}"
                if k not in ("maxMass", "maxCost")
                else (f"{val:.3f} kg" if k == "maxMass" else f"${val:.2f}")
            )
            violations.append(f"{k[3:]} requires {required}")
    if stats and runtime is not None and runtime < s["minRuntime"]:
        violations.append(f"Estimated runtime only {runtime:.1f} min")
    if runtime is None and s["distance"] > s["cable"] and s["base"] != "fixed":
        violations.append("Tether shorter than requested travel")
    if any(not a <= s[k] <= b for k, (a, b) in s["ranges"].items()):
        violations.append("Outside a requested parameter range")
    if s.get("effector"):
        tool = effector.evaluate(s["effector"])
        violations.extend("Tool · " + v for v in tool["violations"])
        warnings.extend(tool["warnings"])
        warnings.append(
            f"{s['arms']} × {s['effector']['name']} included. Tool drive or vacuum supply power is external to this estimate. Reach uses a fixed load at the tool center. Test grasp separately in End Effectors."
        )
    if s["motors"] != m.nu:
        violations.append("Unallocated motor budget")
    if peak / power["V"] > power["amps"]:
        (violations if stats else warnings).append(
            f"Power rail needs {peak / power['V']:.1f} A"
        )
    if abs(motor["V"] - power["V"]) > 0.2:
        warnings.append("Include regulated motor supply and verify peak current.")
    if stats.get("rms", 0) > motor["continuous"] * s["ratio"]:
        warnings.append("RMS torque exceeds estimated continuous rating.")
    L, W, H = (s[k] - mat["wall"] * 2 for k in ("length", "width", "height"))
    volume = motor["volume"] * onboard + sum(
        c["length"] * c["width"] * c["height"] for c in [sbc, power]
    )
    if not s["layout"]["fits"]:
        violations.append(s["layout"]["reason"])
    elif volume > L * W * H * 0.82:
        violations.append("Insufficient space for drive and electronics volumes")
    b = beam(s["force"], s["span"], mat, s["section"])
    if b["margin"] < max(1, s["minMargin"]) or b["buckling"] < s["force"]:
        violations.append("Section fails preliminary load check")
    ranges = {
        k: [v * (1 - r), v * (1 + r)]
        for k, v, r in [
            ("mass", mass, 0.15),
            ("watts", watts, 0.35),
            ("cost", cost, 0.25),
            ("stress", b["stress"], 0.40),
        ]
    }
    if runtime is not None:
        ranges["runtime"] = [runtime * 0.9 / 1.35, runtime * 1.1 / 0.65]
    mechanism = {}
    if s.get("legGenome") or s.get("armGenome"):
        from .morphology import structure

        mechanism["limbs"] = structure(s)
    return dict(
        **mechanism,
        **b,
        layout=s["layout"],
        section=s["section"],
        mass=mass,
        cost=cost,
        bom=rows,
        fabrication=fabrication,
        watts=watts,
        peakA=peak / power["V"],
        peakTorque=stats.get("peakTorque", nominal),
        runtime=runtime,
        motors=m.nu,
        warnings=warnings,
        violations=violations,
        com=com,
        dimensions=dimensions,
        ranges=ranges,
        temperatureRise=stats.get("rms", nominal) ** 2 * copper * 7,
        load=s["force"],
        span=s["span"],
    )
