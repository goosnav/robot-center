"""Portable phase controller. All drive positions are radians from calibrated zero."""

import math


def parameters(robot):
    fields = {
        "hz": ("Frequency", 0.3, 2.5, 0.05, "Hz"),
        "stride": ("Stride", 0.1, 1.0, 0.01, ""),
        "phase": ("Phase offset", 0.2, 0.8, 0.01, "cycles"),
        "bias": ("Pitch trim", -0.4, 0.4, 0.01, ""),
        "lift": ("Lift", -0.9, 0.9, 0.01, ""),
        "dwell": ("Stance dwell", -0.7, 0.7, 0.01, ""),
        "steer": ("Steer gain", 0.1, 1.0, 0.01, ""),
    }
    if robot == "fb":
        fields.update(
            roll=("Roll", -0.85, 0.85, 0.01, ""),
            lead=("Roll lead", -0.5, 0.5, 0.01, "cycles"),
        )
    return {
        k: dict(zip(("label", "min", "max", "step", "unit"), v))
        for k, v in fields.items()
    }


def presets(robot, revision):
    base = {
        "hz": 1.4,
        "stride": 0.54,
        "phase": 0.5,
        "bias": -0.30,
        "lift": -0.36,
        "dwell": -0.22,
        "steer": 0.65,
    }
    if robot == "fb":
        base.update(hz=1.15, stride=0.55, roll=-0.31, lead=0.22, lift=0.26, bias=-0.13)

    def gait(name, kind="walk", **kwargs):
        return {
            "name": name,
            "robot": robot,
            "revision": revision,
            "kind": kind,
            "params": {**base, **kwargs},
        }

    return [
        gait("Alternating stride"),
        gait("Short steps", hz=1.05, stride=0.31, dwell=0.38),
        gait("Long stride", hz=0.95, stride=0.81, lift=0.21),
        gait("Quick steps", "fast", hz=1.9, stride=0.47, dwell=-0.22),
        gait("Differential turn", "turn", steer=0.95, phase=0.43),
        gait("Paired push-off", "jump", hz=0.68, stride=0.8, lift=0.85),
        gait("Rock in place", "rock", hz=0.7, stride=0.48),
    ]


def features(t, forward, turn):
    a = math.tau * t
    return [
        1.0,
        math.cos(a),
        math.sin(a),
        math.cos(2 * a),
        math.sin(2 * a),
        forward,
        turn,
        forward * math.sin(a),
        turn * math.sin(a),
        turn * math.cos(a),
    ]


def targets(profile, gait, t, command):
    """Translate body-forward once, including for blended and mirrored policies."""
    return _targets(
        profile,
        gait,
        t,
        {
            "forward": command["forward"] * profile.get("forwardSign", 1),
            "turn": command["turn"],
        },
    )


def _targets(profile, gait, t, command):
    p = gait["params"]
    fb = profile["id"] == "fb"
    f = max(-1.0, min(1.0, float(command["forward"])))
    turn = max(-1.0, min(1.0, float(command["turn"])))
    if gait["kind"] in ("walk", "fast") and "steering" in profile and abs(turn) > 0.001:
        # Blend the selected forward gait with the independently tuned pivot.
        straight = _targets(profile, gait, t, {"forward": f, "turn": 0})
        steer = _targets(
            profile,
            profile["steering"],
            t,
            {"forward": 0, "turn": math.copysign(1.0, turn)},
        )
        weight = abs(turn) * (1 - 0.38 * abs(f))
        return [(1 - weight) * a + weight * b for a, b in zip(straight, steer)]
    if gait["kind"] == "turn" and turn < 0:
        opposite = _targets(profile, gait, t, {"forward": f, "turn": -turn})
        width = len(opposite) // 2
        return [
            (-v if fb and i % 3 == 0 else v)
            for i, v in enumerate(opposite[width:] + opposite[:width])
        ]
    phase = t * p["hz"]
    amp = max(abs(f), abs(turn))
    out = []
    for i, side in enumerate((1, -1)):
        a = math.tau * (phase + i * p["phase"])
        v = max(-1.0, min(1.0, f * (1 - abs(turn) * 0.6) + side * turn * p["steer"]))
        x = math.sin(a + p["dwell"] * math.sin(a))
        lift = p["lift"] * abs(v) * math.cos(a)
        stride = p["stride"] * v * x
        bias = p["bias"] * amp
        if gait["kind"] == "jump":
            u = phase % 1.0
            # Smooth preload, paired extension and landing recovery.
            v0 = 0.5 - 0.5 * math.cos(math.tau * min(1.0, u / 0.72))
            v1 = 0.5 - 0.5 * math.cos(math.tau * max(0.0, min(1.0, (u - 0.43) / 0.24)))
            lift = amp * p["stride"] * (v0 - v1 * (1 + p["lift"] * 0.75))
            stride = 0
            out.extend(
                [side * p["roll"] * lift, lift, -0.19 * lift + bias]
                if fb
                else [lift + bias]
            )
        elif fb:
            sway = p["roll"] * amp * math.sin(math.tau * (phase + p["lead"]))
            out.extend([sway, stride + 0.15 * lift, bias + 0.26 * lift - 0.18 * stride])
        else:
            out.append(
                p["bias"] * v
                + stride
                + lift * math.sin(a)
                + p["dwell"] * 0.3 * abs(v) * math.cos(2 * a)
            )
    if gait.get("policy"):
        feat = features(phase, f, turn)
        out = [
            u + amp * 0.32 * math.tanh(sum(x * y for x, y in zip(feat, w)))
            for u, w in zip(out, gait["policy"])
        ]
    return [
        max(d["min"], min(u * min(d["max"], -d["min"]), d["max"]))
        for d, u in zip(profile["drives"], out)
    ]
