"""Replaceable end-effector specifications. Absolute dimensions are SI."""

import math
from functools import lru_cache

import mujoco as mj

from ..sim import bounded

DEFAULTS = {
    "version": 1,
    "name": "Parallel gripper",
    "units": "in",
    "kind": "parallel",
    "object": "box",
    "width": 0.032,
    "height": 0.032,
    "mass": 0.05,
    "friction": 0.65,
    "maxClamp": 0.0,
    "acceleration": 2.0,
    "factor": 2.0,
    "flange": 0.028,
    "boltCircle": 0.020,
    "material": "pla",
    "opening": 0.052,
    "stroke": 0.015,
    "finger": 0.040,
    "thickness": 0.005,
    "pad": 0.014,
    "torque": 0.22,
    "pinion": 0.008,
    "efficiency": 0.7,
    "cup": 0.025,
    "vacuum": 55000.0,
    "seal": 0.65,
}
PRESETS = {
    "parallel": DEFAULTS,
    "radial": dict(
        DEFAULTS, name="Three-jaw gripper", kind="radial", object="cylinder"
    ),
    "vacuum": dict(DEFAULTS, name="Vacuum cup", kind="vacuum"),
}
LIMITS = {
    "width": (0.006, 0.16),
    "height": (0.008, 0.18),
    "mass": (0.001, 5.0),
    "friction": (0.03, 1.5),
    "maxClamp": (0.0, 500.0),
    "acceleration": (0.0, 15.0),
    "factor": (1.0, 6.0),
    "flange": (0.018, 0.07),
    "boltCircle": (0.009, 0.062),
    "opening": (0.012, 0.17),
    "stroke": (0.001, 0.08),
    "finger": (0.018, 0.11),
    "thickness": (0.002, 0.016),
    "pad": (0.005, 0.045),
    "torque": (0.005, 1.5),
    "pinion": (0.003, 0.02),
    "efficiency": (0.1, 1.0),
    "cup": (0.005, 0.09),
    "vacuum": (1000.0, 100000.0),
    "seal": (0.01, 1.0),
}


def validate(raw):
    if (
        not isinstance(raw, dict)
        or type(raw.get("version", 1)) is not int
        or raw.get("version", 1) != 1
    ):
        raise ValueError("Choose a version 1 end effector")
    if raw.keys() - DEFAULTS.keys():
        raise ValueError("Unknown field in end effector")
    for key, choices in (
        ("kind", tuple(PRESETS)),
        ("units", ("in", "mm")),
        ("object", ("box", "cylinder")),
        ("material", ("pla", "petg", "aluminum")),
    ):
        if key in raw and raw[key] not in choices:
            raise ValueError("Unknown end effector " + key)
    e = PRESETS[raw.get("kind", "parallel")] | raw
    if (
        not isinstance(e["name"], str)
        or not e["name"].strip()
        or not e["name"].isprintable()
        or len(e["name"]) > 80
    ):
        raise ValueError("Enter a tool name of 1–80 printable characters")
    e["name"] = e["name"].strip()
    for k, (lo, hi) in LIMITS.items():
        try:
            e[k] = bounded(e[k], lo, hi)
        except ValueError:
            raise ValueError(f"Check {k}. Choose {lo:g}–{hi:g} in SI units.") from None
    if e["kind"] != "vacuum" and (
        2 * e["stroke"] + 0.0001 > e["opening"] or e["pad"] > e["finger"]
    ):
        raise ValueError(
            "Keep travel at least 0.05 mm below half the jaw opening and pad length within the finger."
        )
    return e


def fingers(e):
    return {"parallel": 2, "radial": 3, "vacuum": 0}[e["kind"]]


def motors(e):
    return int(bool(e and fingers(e)))


def stock(e):
    from .spec import CATALOG

    return CATALOG["material"]["al" if e["material"] == "aluminum" else e["material"]]


def density(e):
    mat = stock(e)
    return mat["density"] * mat["fill"]


def tcp(e):
    return 0.024 + e["finger"] - e["pad"] / 2 if fingers(e) else 0.042


def drive_force(e):
    return e["torque"] * e["efficiency"] / e["pinion"] if fingers(e) else 0.0


def loads(e):
    """Centered lift. The factor applies to demand once, before comparison."""
    from .effector_geometry import finger_width, pad_width

    demand = e["mass"] * (9.81 + e["acceleration"]) * e["factor"]
    n = fingers(e)
    failures = []
    if e["flange"] - e["boltCircle"] < 0.006 - 1e-9:
        failures.append("Allow at least 3 mm from each bolt center to the flange edge.")
    out = {"demand": demand, "violations": failures, "tcp": tcp(e), "motors": motors(e)}
    if n:
        gap = e["opening"] - 2 * e["stroke"]
        entry = (e["opening"] - e["width"]) / 2
        reserve = (e["width"] - gap) / 2
        span = e["finger"] - e["pad"] / 2
        headroom = span - e["height"] / 2
        if n == 3 and e["object"] != "cylinder":
            failures.append("Radial jaws require a round workpiece.")
        if entry < 0.001 - 1e-9:
            failures.append("Increase the opening for 1 mm entry clearance per jaw.")
        if reserve < 0.0005 - 1e-9:
            failures.append("Increase jaw travel to leave 0.5 mm beyond contact.")
        if headroom < 0.001 - 1e-9:
            failures.append("Extend fingers to clear the top of the part by 1 mm.")
        if e["height"] - e["pad"] < 0.002 - 1e-9:
            failures.append("Shorten pads to clear the table by 1 mm.")
        if pad_width(e) < 0.003:
            failures.append("Increase the minimum gap for wider radial pads.")
        drive = drive_force(e)
        hold = drive * e["friction"]
        if e["maxClamp"] and drive > e["maxClamp"]:
            failures.append(
                "Clamp exceeds the workpiece limit. Reduce drive torque or increase the effective pinion radius."
            )
        force = drive / n
        width = finger_width(e)
        t = e["thickness"]
        mat = stock(e)
        inertia = width * t**3 / 12
        stress = force * span * t / (2 * inertia * 1e6)
        bend = force * span**3 / (3 * mat["modulus"] * 1e6 * inertia)
        if mat["strength"] / stress < e["factor"]:
            failures.append(
                "Increase finger thickness or reduce gripping torque to meet the strength factor."
            )
        if bend > min(0.001, max(0, reserve)):
            failures.append("Finger flex exceeds 1 mm or remaining travel.")
        out.update(
            gap=gap,
            entry=entry,
            reserve=reserve,
            headroom=headroom,
            normal=drive,
            perJaw=force,
            stress=stress,
            strength=mat["strength"],
            deflection=bend,
            fingerWidth=width,
            padWidth=pad_width(e),
            pressure=force / (pad_width(e) * e["pad"]) / 1000,
            minTorque=demand * e["pinion"] / e["friction"] / e["efficiency"],
        )
    else:
        land = (e["width"] - e["cup"]) / 2
        if land < 0.001 - 1e-9:
            failures.append("Keep 1 mm of flat sealing land around the cup.")
        hold = e["seal"] * e["vacuum"] * math.pi * e["cup"] ** 2 / 4
        out.update(
            land=land,
            minCup=math.sqrt(4 * demand / (math.pi * e["seal"] * e["vacuum"])),
        )
    if hold < demand:
        failures.append("Estimated axial hold is below the factored lifting load.")
    return dict(out, hold=hold, ratio=hold / demand)


def evaluate(e):
    return _estimate(tuple(sorted(e.items())))


@lru_cache(maxsize=128)
def _estimate(items):
    from .effector_geometry import assembly

    e = dict(items)
    _, model = assembly(e)
    kg = float(model.body_subtreemass[model.body("base").id])
    rows = []

    def line(name, qty, weight, price, note):
        rows.append(
            {
                "assembly": "End effector",
                "name": name,
                "qty": qty,
                "kg": weight,
                "cost": price,
                "note": note,
            }
        )

    out = loads(e)
    d = mj.MjData(model)
    mj.mj_forward(model, d)
    tool_center = float(d.subtree_com[model.body("base").id, 1])
    object_center = tcp(e) + (0 if fingers(e) else e["height"] / 2)
    out.update(
        toolCenter=tool_center,
        wristMoment=9.81 * (kg * tool_center + e["mass"] * object_center),
    )
    n = fingers(e)
    mat = stock(e)
    unit = e["units"]

    def dim(x):
        return f"{x / (0.0254 if unit == 'in' else 0.001):.4g} {unit}"

    line(
        "M3 flange screw",
        4,
        0.0028,
        0.8,
        f"4 at 90° on {dim(e['boltCircle'])} circle. Verify engagement and wrench clearance.",
    )
    warnings = [
        "Concept solids and budget allowances. Verify bolt pattern, wrist load, part tolerances and service routing."
    ]
    if n:
        line(
            "Geared jaw drive and lead",
            1,
            0.012,
            24,
            f"{e['torque']:.3g} N·m input. Confirm package, continuous torque, supply and travel speed.",
        )
        line(
            "Elastomer contact pad",
            n,
            n * 0.002 * e["pad"] * out["padWidth"] * 1100,
            1.25 * n,
            f"{dim(out['padWidth'])} × {dim(e['pad'])} × {dim(0.002)} each.",
        )
        fingers_kg = n * out["fingerWidth"] * e["thickness"] * e["finger"] * density(e)
        line(
            mat["name"] + " finger",
            n,
            fingers_kg,
            fingers_kg * mat["price"] * 1.18,
            f"{dim(e['finger'])} × {dim(out['fingerWidth'])} × {dim(e['thickness'])} each.",
        )
        rails = (
            n
            * (e["opening"] / 2 + e["thickness"] + 0.004)
            * (0.002 * 0.010 * 1500 + 0.001 * 0.007 * 2700)
        )
        line(
            "Synchronized guide and rack",
            n,
            rails,
            6 * n,
            f"{dim(e['stroke'])} inward travel. Shared drive, effective pinion radius {dim(e['pinion'])}.",
        )
        warnings.append(
            "Assumes equal force sharing and rigid guides. Check friction, crushing, print direction, linkage losses and off-center loads."
        )
    else:
        bellows = (
            math.pi
            * (e["cup"] / 2) ** 2
            * 210
            * (
                0.003
                + sum(
                    0.002 * (0.42 + i * 0.09) ** 2 + 0.003 * (0.68 + i * 0.1) ** 2
                    for i in range(3)
                )
            )
        )
        line(
            "Bellows cup",
            1,
            bellows,
            8,
            f"{dim(e['cup'])} nominal diameter. Verify effective area.",
        )
        line(
            "External vacuum supply, valve and hose",
            1,
            0.0,
            48,
            "Off wrist. Supply allowance only, verify flow, duty and fittings.",
        )
        warnings.append(
            "Axial estimate on a flat, airtight face. Seal, leakage, side loads and peel require testing. No simulated adhesion."
        )
    body = kg - sum(r["kg"] for r in rows)
    line(
        mat["name"] + " flange and " + ("palm" if n else "manifold"),
        1,
        body,
        body * mat["price"] * 1.18 + 4,
        f"Ø {dim(e['flange'])}. Includes hardware, hub and fittings as applicable.",
    )
    return dict(
        out, kg=kg, bom=rows, cost=sum(r["cost"] for r in rows), warnings=warnings
    )


def refine(e):
    """Keep the workpiece, family, material, mounting and service limits fixed."""
    from itertools import product

    def candidates():
        if not fingers(e):
            for d in range(5, 91):
                yield dict(e, cup=d * 0.001)
            return
        h = e["height"]
        for entry, reserve, fraction, extra, t, r in product(
            (0.002, 0.005, 0.01),
            (0.0015, 0.003),
            (0.38, 0.62),
            (0.002, 0.006),
            (0.003, 0.004, 0.005, 0.006, 0.008, 0.01, 0.012, 0.016),
            (0.005, 0.008, 0.012, 0.016),
        ):
            pad = round(min(0.045, max(0.005, h * fraction)), 5)
            yield dict(
                e,
                opening=e["width"] + 2 * entry,
                stroke=entry + reserve,
                pad=pad,
                finger=max(0.018, (h + pad) / 2 + extra, pad),
                thickness=t,
                pinion=r,
            )

    feasible = []
    tried = 0
    for c in candidates():
        try:
            c = validate(c)
        except ValueError:
            continue
        tried += 1
        r = loads(c)
        if not r["violations"]:
            feasible.append((c, r))
    options = []
    if feasible:
        if fingers(e):
            # Use a stock-volume proxy to shortlist eight compact designs.
            def light(p):
                c = p[0]
                return (
                    c["finger"] * c["thickness"]
                    + c["opening"] * 0.002
                    + c["pad"] * 0.002
                )

            scores = [
                ("Compact", light),
                ("Stiff fingers", lambda p: p[1]["deflection"]),
                (
                    "More clearance",
                    lambda p: (-p[1]["entry"], -p[1]["reserve"], light(p)),
                ),
            ]
        else:
            scores = [
                ("Smallest cup", lambda p: p[0]["cup"]),
                ("More reserve", lambda p: abs(p[1]["ratio"] - 2)),
                ("Largest seal", lambda p: -p[0]["cup"]),
            ]
        for label, score in scores:
            best = sorted(feasible, key=score)[: 8 if label == "Compact" else 1]
            c = min(best, key=lambda p: evaluate(p[0])["kg"])[0]
            if all(x["spec"] != c for x in options):
                options.append({"label": label, "spec": c, "report": evaluate(c)})
    return {"tried": tried, "feasible": len(feasible), "options": options}
