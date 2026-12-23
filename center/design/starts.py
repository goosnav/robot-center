"""Shared SI starting points for manual edits and local gait searches.

Each pair changes timing and motion while keeping the same physical design.
These are simulation seeds, always subject to user constraints and evaluation.
"""

_RRR = {"gait": "trot", "phase": 0, "amplitude": 1, "ratio": 1, "height": 0.06}
_R2 = dict(_RRR, upper=0.066, lower=0.08, length=0.18, width=0.12)
_R4 = dict(_RRR, upper=0.075, lower=0.082, length=0.21, width=0.118)
_FIVE = {
    "gait": "trot",
    "phase": 0,
    "upper": 0.065,
    "lower": 0.078,
    "crank": 0.022,
    "length": 0.19,
}
_F2 = dict(_FIVE, width=0.1, height=0.05)
_F4 = dict(_FIVE, width=0.115, height=0.055)

STARTS = {
    "rrr": {
        "walk": {
            "2": dict(_R2, frequency=3.8, duty=0.75, stride=0.034, lift=0.012),
            "4": dict(_R4, frequency=1.8, duty=0.66, stride=0.048, lift=0.016),
        },
        "run": {
            "2": dict(
                _R2, frequency=6.876, duty=0.341, stride=0.007, lift=0.006, ratio=0.659
            ),
            "4": dict(_R4, frequency=5, duty=0.4, stride=0.042, lift=0.012, ratio=0.8),
        },
    },
    "fivebar": {
        "walk": {
            "2": dict(
                _F2,
                frequency=6.65,
                duty=0.87,
                lift=0.015,
                stride=0.019,
                amplitude=0.8,
                ratio=0.64,
            ),
            "4": dict(
                _F4,
                frequency=1.3,
                duty=0.68,
                lift=0.016,
                stride=0.046,
                amplitude=0.8,
                ratio=1,
            ),
        },
        "run": {
            "2": dict(
                _F2,
                frequency=6.98,
                duty=0.82,
                lift=0.012,
                stride=0.021,
                amplitude=1.15,
                ratio=0.71,
            ),
            "4": dict(
                _F4,
                frequency=4.15,
                duty=0.36,
                lift=0.013,
                stride=0.027,
                amplitude=1.09,
                ratio=0.85,
            ),
        },
    },
}

_SPIDER = dict(
    _R4,
    crank=0.030,
    upper=0.064,
    lower=0.092,
    frequency=1.5,
    stride=0.042,
    lift=0.016,
    duty=0.66,
)
ALL_STARTS = STARTS | {
    "spider": {
        "walk": {"4": _SPIDER},
        "run": {"4": dict(_SPIDER, frequency=5.5, duty=0.38, stride=0.025, lift=0.020)},
    }
}
