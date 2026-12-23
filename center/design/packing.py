"""Two-package, orthogonal layout in the enclosure frame (metres and kg).

The envelopes include the components only. Mounts, thermal paths, cable bend
radii, motor placement and connector access remain assembly checks.
"""

from itertools import permutations

from .spec import component

AXES = ("length", "width", "height")
GAP = 0.002  # working allowance between the two packages
CLEARANCE = 0.001  # working allowance inside each enclosure wall


def _candidate(a, b, masses, space, axis, bottom):
    # With two axis-aligned boxes, feasible packing requires separation along
    # at least one principal axis. Along that axis translate the pair together
    # to center its mass, clamping to the two limiting inner faces. Along Z
    # both packages sit as low as possible to reduce overturning moment.
    size = (a, b)
    center = [[0.0, 0.0, (part[2] - space[2]) * 0.5] for part in size]
    top = 1 - bottom
    separation = (a[axis] + b[axis]) * 0.5 + GAP
    low = (size[bottom][axis] - space[axis]) * 0.5
    high = (space[axis] - size[top][axis]) * 0.5 - separation
    balanced = -separation * masses[top] / sum(masses)
    start = low if axis == 2 else max(low, min(balanced, high))
    center[bottom][axis] = start
    center[top][axis] = start + separation
    com = [
        sum(m * p[i] for m, p in zip(masses, center)) / sum(masses) for i in range(3)
    ]
    return center, com


def layout(s):
    """Rank non-overlapping placements by lateral balance, then low mass center."""
    parts = [component(s, key) for key in ("sbc", "power")]
    masses = [part["kg"] for part in parts]
    offset = 2 * (component(s, "material")["wall"] + CLEARANCE)
    space = [s[axis] - offset for axis in AXES]
    dim = [tuple(p[axis] for axis in AXES) for p in parts]
    candidates = []
    closest = None
    for a in dict.fromkeys(permutations(dim[0])):
        for b in dict.fromkeys(permutations(dim[1])):
            for axis in range(3):
                span = [max(u, v) for u, v in zip(a, b)]
                span[axis] = a[axis] + b[axis] + GAP
                excess = [max(0.0, d - room) for d, room in zip(span, space)]
                required = [d + offset for d in span]
                if max(excess) > 1e-10:
                    score = (sum(excess), max(excess), required)
                    if closest is None or score < closest:
                        closest = score
                    continue
                for bottom in (0, 1) if axis == 2 else (0,):
                    centers, com = _candidate(a, b, masses, space, axis, bottom)
                    rotations = (a != dim[0]) + (b != dim[1])
                    # Ignore roundoff in a theoretically centered placement.
                    score = (
                        round(com[0] ** 2 + com[1] ** 2, 14),
                        round(com[2], 10),
                        rotations,
                    )
                    candidates.append((score, axis, required, (a, b), centers, com))
    result = {
        "fits": bool(candidates),
        "gap": GAP,
        "clearance": CLEARANCE,
        "reason": "",
        "alternatives": [],
    }
    if not candidates:
        required = closest[-1]
        unit = s["units"]
        scale = 0.0254 if unit == "in" else 0.001
        sizes = " × ".join(f"{d / scale:.3f}" for d in required)
        reason = f"Board and power supply need at least {sizes} {unit} in the nearest arrangement."
        return dict(
            result, boxes=[], com=None, split=None, reason=reason, required=required
        )

    def describe(candidate):
        _, axis, required, sizes, centers, com = candidate
        return {
            "split": AXES[axis],
            "com": com,
            "required": required,
            "boxes": [
                {"name": name, "center": center, "size": list(size), "kg": mass}
                for name, center, size, mass in zip(
                    ("sbc", "power"), centers, sizes, masses
                )
            ],
        }

    candidates.sort(key=lambda c: c[0])
    best = candidates[0]
    # Prefer a different separation axis when showing alternatives.
    variants = {}
    for c in candidates[1:]:
        if c[1] != best[1]:
            variants.setdefault(c[1], c)
    options = [*variants.values(), *(c for c in candidates[1:] if c[1] == best[1])]
    result.update(describe(best), alternatives=[describe(c) for c in options[:3]])
    return result
