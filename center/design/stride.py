"""Timing for independently placed feet. Positive phase advances the right side."""

from math import tau


def phase(s, i):
    row, right = divmod(i, 2)
    gait = s["gait"]
    if gait == "auto":
        gait = "ripple" if s["legs"] > 4 else "trot"
    offset = {
        "trot": (row + right) / 2,
        "pace": right / 2,
        "bound": row / 2,
        "ripple": (row + right * (s["legs"] // 2)) / s["legs"],
    }[gait]
    return (offset + right * s["phase"] / tau) % 1.0


def cycle(s, i, time):
    return (phase(s, i) + time * s["frequency"]) % 1.0
