"""Public DesignSpec v1. Display units never affect the underlying SI model."""

from copy import deepcopy

from ..sim import bounded, validate_world

CATALOG = {
    "material": {
        "pla": {
            "name": "PLA · printed",
            "density": 1240,
            "fill": 0.61,
            "modulus": 1850,
            "strength": 19,
            "wall": 0.003,
            "price": 24,
        },
        "petg": {
            "name": "PETG · printed",
            "density": 1270,
            "fill": 0.66,
            "modulus": 1350,
            "strength": 20,
            "wall": 0.003,
            "price": 26,
        },
        "nylon": {
            "name": "PA-CF · printed",
            "density": 1150,
            "fill": 0.7,
            "modulus": 3600,
            "strength": 32,
            "wall": 0.0025,
            "price": 89,
        },
        "al": {
            "name": "6061-T6 · stock",
            "density": 2700,
            "fill": 1.0,
            "modulus": 69000,
            "strength": 240,
            "wall": 0.0016,
            "price": 16,
        },
        "steel": {
            "name": "Mild steel · stock",
            "density": 7850,
            "fill": 1.0,
            "modulus": 200000,
            "strength": 235,
            "wall": 0.001,
            "price": 7,
        },
    },
    "motor": {
        "lx16": {
            "name": "LX-16A",
            "kg": 0.054,
            "torque": 1.60,
            "rpm": 62,
            "continuous": 0.35,
            "V": 7.4,
            "stallA": 2.4,
            "idleA": 0.09,
            "price": 18.0,
            "volume": 0.000035,
            "source": "https://www.hiwonder.com/products/lx-16a",
        },
        "25d": {
            "name": "25D HP 47:1 + encoder",
            "kg": 0.105,
            "torque": 0.78,
            "rpm": 220,
            "continuous": 0.39,
            "V": 12.0,
            "stallA": 5.0,
            "idleA": 0.25,
            "price": 44.0,
            "volume": 0.000042,
            "source": "https://www.pololu.com/product/4845",
        },
        "mini": {
            "name": "Micro gearmotor",
            "kg": 0.018,
            "torque": 0.18,
            "rpm": 125,
            "continuous": 0.045,
            "V": 6.0,
            "stallA": 1.5,
            "idleA": 0.07,
            "price": 11.0,
            "volume": 0.000009,
        },
        "heavy": {
            "name": "High torque servo",
            "kg": 0.095,
            "torque": 3.5,
            "rpm": 50,
            "continuous": 0.85,
            "V": 8.4,
            "stallA": 4.0,
            "idleA": 0.1,
            "price": 42.0,
            "volume": 0.000052,
        },
    },
    "kit": {
        "compact": {
            "name": "Compact driver + bushings",
            "driverKg": 0.019,
            "channelKg": 0.007,
            "pivotKg": 0.0018,
            "armKg": 0.009,
            "driverW": 0.65,
            "gearEfficiency": 0.90,
            "driverPrice": 14,
            "channelPrice": 3,
            "pivotPrice": 0.72,
        },
        "bearing": {
            "name": "Enclosed driver + bearings",
            "driverKg": 0.034,
            "channelKg": 0.012,
            "pivotKg": 0.0032,
            "armKg": 0.015,
            "driverW": 1.1,
            "gearEfficiency": 0.94,
            "driverPrice": 22,
            "channelPrice": 5.5,
            "pivotPrice": 2.1,
        },
    },
    "power": {
        "2s": {
            "name": "2S · 1.5 Ah",
            "kg": 0.089,
            "Wh": 11.1,
            "V": 7.4,
            "amps": 18.0,
            "price": 19.0,
            "length": 0.074,
            "width": 0.036,
            "height": 0.018,
        },
        "3s": {
            "name": "3S · 2.2 Ah",
            "kg": 0.179,
            "Wh": 24.42,
            "V": 11.1,
            "amps": 28.0,
            "price": 29.0,
            "length": 0.106,
            "width": 0.035,
            "height": 0.025,
        },
        "mini": {
            "name": "2S · 500 mAh",
            "kg": 0.032,
            "Wh": 3.7,
            "V": 7.4,
            "amps": 5.0,
            "price": 13.0,
            "length": 0.05,
            "width": 0.03,
            "height": 0.014,
        },
        "plug": {
            "name": "DC tether",
            "kg": 0.026,
            "Wh": 0.0,
            "V": 12.0,
            "amps": 8.0,
            "price": 27.0,
            "length": 0.03,
            "width": 0.018,
            "height": 0.015,
        },
    },
    "sbc": {
        "potato": {
            "name": "Le Potato",
            "kg": 0.05,
            "watts": 3.6,
            "price": 35.0,
            "length": 0.085,
            "width": 0.056,
            "height": 0.021,
        },
        "zero": {
            "name": "Pi Zero 2 W",
            "kg": 0.012,
            "watts": 2.2,
            "price": 18.0,
            "length": 0.065,
            "width": 0.03,
            "height": 0.013,
        },
        "mcu": {
            "name": "RP2040 board",
            "kg": 0.004,
            "watts": 0.3,
            "price": 6.0,
            "length": 0.051,
            "width": 0.021,
            "height": 0.006,
        },
    },
}
for group in CATALOG.values():
    for item in group.values():
        item.setdefault("source", "Engineering estimate")

LEG_DRIVES = {"rrr": 3, "fivebar": 2}

DEFAULTS = {
    "version": 1,
    "name": "Untitled concept",
    "units": "in",
    "base": "walker",
    "legs": 2,
    "arms": 0,
    "motors": 2,
    "linkage": "auto",
    "armType": "serial",
    "task": "travel",
    "material": "pla",
    "motor": "lx16",
    "kit": "compact",
    "sbc": "potato",
    "power": "2s",
    "payload": 0.0,
    "distance": 0.12,
    "duration": 4.0,
    "friction": 0.9,
    "slope": 0.0,
    "obstacle": 0.0,
    "world": None,
    "maxLength": 0.3556,
    "maxWidth": 0.3048,
    "maxHeight": 0.3048,
    "maxMass": 0.0,
    "maxCost": 0.0,
    "minRuntime": 0.0,
    "minSpeed": 0.0,
    "minClearance": 0.0,
    "maxError": 0.0,
    "minMargin": 0.0,
    "length": 0.155,
    "width": 0.095,
    "height": 0.05,
    "upper": 0.065,
    "lower": 0.078,
    "crank": 0.022,
    "radius": 0.039,
    "reach": 0.19,
    "frequency": 0.9,
    "gait": "auto",
    "duty": 0.64,
    "stride": 0.046,
    "lift": 0.016,
    "amplitude": 0.8,
    "phase": 0.0,
    "ratio": 1.0,
    "genes": [0, 1, 4, 3, 4, 5, 6, 7],
    "locks": [],
    "ranges": {},
    "overrides": {},
    "belt": False,
    "policy": [],
    "cable": 3.0,
}
BOUNDS = {
    "length": (0.04, 1.5),
    "width": (0.035, 1.5),
    "height": (0.012, 0.5),
    "upper": (0.015, 0.6),
    "lower": (0.015, 0.6),
    "crank": (0.004, 0.25),
    "reach": (0.05, 1.5),
    "radius": (0.012, 0.4),
    "frequency": (0.1, 8),
    "duty": (0.15, 0.9),
    "stride": (0.004, 0.6),
    "lift": (0.001, 0.3),
    "amplitude": (0.05, 1.5),
    "phase": (-3.142, 3.142),
    "ratio": (0.25, 10),
    "motors": (0, 30),
    "legs": (0, 8),
    "arms": (0, 2),
}
LIMITS = {
    "payload": (0, 25),
    "distance": (0.005, 20),
    "duration": (0.5, 30),
    "friction": (0.05, 2),
    "slope": (-35, 35),
    "obstacle": (0, 0.5),
    "maxLength": (0, 10),
    "maxWidth": (0, 10),
    "maxHeight": (0, 10),
    "maxMass": (0, 1000),
    "maxCost": (0, 1000000),
    "minRuntime": (0, 10000),
    "minSpeed": (0, 50),
    "minClearance": (0, 2),
    "maxError": (0, 2),
    "minMargin": (0, 100),
    "cable": (0.1, 100),
}
CHOICES = dict(
    base=["auto", "walker", "wheels", "tracks", "fixed"],
    gait=["auto", "trot", "pace", "bound", "ripple"],
    linkage=[
        *LEG_DRIVES,
        "auto",
        "crank",
        "fourbar",
        "klann",
        "jansen",
        "serial",
        "parallel",
        "novel",
    ],
    armType=["auto", "serial", "scara", "parallel"],
    task=["walk", "run", "travel", "turn", "jump", "carry", "reach", "pick"],
    units=["in", "mm"],
    **{k: ["auto", *items] for k, items in CATALOG.items()},
)


def validate(raw):
    if not isinstance(raw, dict) or raw.get("version", 1) != 1:
        raise ValueError("Expected a version 1 design")
    s = deepcopy(DEFAULTS)
    s.update({k: deepcopy(raw[k]) for k in s if k in raw})
    s["name"] = (
        "".join(c for c in str(s["name"]) if c.isprintable()).strip()[:80]
        or DEFAULTS["name"]
    )
    for key, vals in CHOICES.items():
        if s[key] not in vals:
            raise ValueError(f"Unknown {key}")
    for key, (lo, hi) in (BOUNDS | LIMITS).items():
        try:
            s[key] = bounded(s[key], lo, hi)
        except ValueError:
            raise ValueError(
                f"{key} must be between {lo} and {hi} in SI units"
            ) from None
    for key in ("motors", "legs", "arms"):
        if not s[key].is_integer():
            raise ValueError("Use whole counts")
        s[key] = int(s[key])
    if "motors" not in raw and (
        s["linkage"] in LEG_DRIVES or s["task"] in ("walk", "run")
    ):
        s["motors"] = 0
    if s["legs"] % 2:
        raise ValueError("Select paired legs")
    if type(s["belt"]) != bool:
        raise TypeError("Expected a belt setting")
    if (
        not isinstance(s["genes"], list)
        or len(s["genes"]) != 8
        or not all(type(g) == int and 0 <= g <= 7 for g in s["genes"])
    ):
        raise ValueError("Use eight linkage genes from 0 to 7")
    if not isinstance(s["policy"], list) or len(s["policy"]) not in (0, 6):
        raise ValueError("Invalid learned policy")
    s["policy"] = [bounded(x, -2, 2) for x in s["policy"]]
    if s["world"] is not None:
        s["world"] = validate_world(s["world"])
    if not isinstance(s["locks"], list) or any(k not in BOUNDS for k in s["locks"]):
        raise ValueError("Unknown parameter lock")
    if not isinstance(s["ranges"], dict) or not isinstance(s["overrides"], dict):
        raise TypeError("Invalid design limits")
    for key, pair in s["ranges"].items():
        if key not in BOUNDS or not isinstance(pair, list) or len(pair) != 2:
            raise ValueError("Unknown range")
        a, b = [bounded(x, *BOUNDS[key]) for x in pair]
        if a > b:
            raise ValueError(f"Reversed range for {key}")
        if key in ("motors", "legs", "arms") and (
            not a.is_integer()
            or not b.is_integer()
            or (key == "legs" and (a % 2 or b % 2))
        ):
            raise ValueError("Use whole counts and paired legs")
        if key in s["locks"] and not a <= s[key] <= b:
            raise ValueError(f"Locked {key} outside range")
    for group, items in s["overrides"].items():
        if group not in CATALOG or not isinstance(items, dict):
            raise ValueError("Unknown component")
        for key, v in items.items():
            if key not in next(iter(CATALOG[group].values())) or key in (
                "name",
                "source",
            ):
                raise ValueError("Unknown component field")
            low, high = {
                "density": (10, 30000),
                "fill": (0.01, 1),
                "strength": (0.1, 5000),
                "modulus": (1, 1e6),
                "kg": (0.0001, 100),
                "wall": (0.0001, 0.1),
                "price": (0, 1e6),
                "Wh": (0, 1e5),
                "length": (0.001, 2),
                "width": (0.001, 2),
                "height": (0.001, 2),
                "volume": (1e-9, 1),
                "rpm": (0.1, 5000),
                "torque": (0.001, 200),
                "continuous": (0.001, 200),
                "V": (0.1, 300),
                "idleA": (0, 100),
                "stallA": (0.01, 500),
                "amps": (0.01, 500),
                "watts": (0.001, 5000),
                "driverKg": (0, 100),
                "channelKg": (0, 100),
                "pivotKg": (0, 10),
                "armKg": (0, 50),
                "driverW": (0, 5000),
                "gearEfficiency": (0.01, 1),
                "driverPrice": (0, 1e6),
                "channelPrice": (0, 1e6),
                "pivotPrice": (0, 1e6),
            }[key]
            bounded(v, low, high)
    return s


def component(s, k):
    return CATALOG[k][s[k]] | s["overrides"].get(k, {})


def public(s):
    return {k: s[k] for k in DEFAULTS}


def resolve(raw):
    s = validate(raw)
    # When previewing a budget, pick a compatible representative before search.
    family = s["linkage"]
    if family == "auto" and s["base"] in ("walker", "auto"):
        family = "parallel"
        if not s["motors"] and s["task"] in ("walk", "run"):
            family = "rrr"
        elif s["motors"]:
            drives = s["motors"] - 3 * s["arms"]
            sizes = (s["legs"],) if s["legs"] else (2, 4, 6, 8)
            matched = next(
                (
                    (name, n)
                    for name, count in LEG_DRIVES.items()
                    for n in sizes
                    if n * count == drives
                ),
                None,
            )
            if matched:
                family, s["legs"] = matched
            elif drives > (s["legs"] or 2):
                if not s["legs"] and drives <= 8:
                    s["legs"] = drives + drives % 2
                elif s["legs"] and drives <= 2 * s["legs"]:
                    family = "serial"
    for k, v in [
        ("base", "walker"),
        ("linkage", family if family != "auto" else "parallel"),
        ("armType", "serial"),
        *[(k, next(iter(d))) for k, d in CATALOG.items()],
    ]:
        if s[k] == "auto":
            s[k] = v
    if s["task"] in ("carry", "pick") and not s["payload"]:
        s["payload"] = 0.08
    motor = component(s, "motor")
    if motor["continuous"] > motor["torque"] or motor["idleA"] >= motor["stallA"]:
        raise ValueError("Check motor rating and no-load current against peak values")
    s["legs"] = s["legs"] or 2
    n = 3 * s["arms"]
    per_leg = LEG_DRIVES.get(s["linkage"]) if s["base"] == "walker" else None
    if not s["motors"]:
        s["motors"] = n + (
            per_leg * s["legs"] if per_leg else 0 if s["base"] == "fixed" else 2
        )
    s["driveMotors"] = s["motors"] - n
    b = s["base"]
    if b == "walker":
        if per_leg:
            required = per_leg * s["legs"] + n
            if s["motors"] != required:
                raise ValueError(
                    f"This mechanism needs {per_leg} drives per leg and 3 per arm. Select {required} motors or Auto."
                )
        elif (
            not 1
            <= s["driveMotors"]
            <= s["legs"] * (2 if s["linkage"] == "serial" else 1)
        ):
            raise ValueError(
                "Allow 1 drive per leg or fewer, up to 2 per serial leg, plus 3 motors per arm"
            )
    elif s["driveMotors"] != (0 if b == "fixed" else 2):
        raise ValueError(
            "Allow 3 motors per arm plus 2 for mobile drive, or choose automatic motor count"
        )
    if s["task"] in ("pick", "reach", "carry") and not s["arms"]:
        raise ValueError("Add at least one arm")
    if s["task"] == "carry" and b == "fixed":
        raise ValueError("Carrying requires a mobile base")
    if b == "fixed" and not s["arms"]:
        raise ValueError("Add an arm to the fixed base")
    if s["task"] in ("walk", "run") and b != "walker":
        raise ValueError("Choose a legged robot for walking or running")
    if s["task"] == "jump" and b != "walker":
        raise ValueError("Jump requires a walker")
    return s
