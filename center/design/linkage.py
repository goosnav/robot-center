"""Synthesize planar linkages by attaching zero-mobility link pairs.

A two-pin link pair adds two rotational coordinates and two independent
closure constraints. Reattaching either end therefore changes the graph while
preserving the single input coordinate unless the triangle goes singular.
"""

from dataclasses import dataclass

import numpy as np


@dataclass
class Member:
    parent: int
    start: np.ndarray
    end: np.ndarray

    def point(self, fraction):
        return self.start + fraction * (self.end - self.start)


def _pair(p, q, radius, sign):
    """Equal-length two-link branch with one continuous assembly mode."""
    delta = q - p
    span = np.linalg.norm(delta, axis=1)
    if span.min() < 0.05 * radius or span.max() >= 1.98 * radius:
        raise ValueError(
            "A generated dyad toggles. Spread the pivots or shorten the crank."
        )
    normal = np.column_stack((delta[:, 1], -delta[:, 0])) / span[:, None]
    return (p + q) * 0.5 + sign * normal * np.sqrt(radius**2 - 0.25 * span**2)[:, None]


def synthesize(s, phase):
    """Sample a full turn including the exact reference angle in row zero.

    A gene chooses a new pivot on a previous member or on the frame. Coordinates
    are evaluated for every angle so each resulting bar has constant length.
    Parent -1 denotes the frame, 0 the crank and 1..N the new members.
    """
    family = s["linkage"]
    genes = s["genes"]
    novel = family == "novel"
    stages = (
        2 + genes[0] % 4 if novel else {"fourbar": 1, "klann": 2, "jansen": 5}[family]
    )
    r, L = s["crank"], s["upper"]
    phase_grid = np.r_[phase, np.linspace(0, np.pi * 2, 97)]
    pivot = np.array([0.4 * L, 0.0])
    circle = pivot - r * np.column_stack((np.sin(phase_grid), np.cos(phase_grid)))
    links = [Member(-1, np.broadcast_to(pivot, circle.shape), circle)]
    ground = np.broadcast_to(pivot - [L, 0], circle.shape)
    for k in range(stages):
        code = genes[1 + k] if novel else (0, 3, 4, 6, 2)[k]
        # Move one attachment down the active branch or onto a rocker.
        parent = 0 if k == 0 else (len(links) - 1 if code == 7 else len(links) - 2)
        p = links[parent].point(1 if k == 0 else (0.17 + 0.07 * (code % 3)))
        target = -1
        q = ground
        if k and code >= 4:
            target = (len(links) - 1) if code in (4, 5) else max(0, len(links) - 4)
            if target == parent:
                target = 0
            q = links[target].point(0.34 if code != 6 else 0.12)
        elif code >= 2:
            q = ground + [0.13 * L * k, -0.24 * L]
        span = np.linalg.norm(p - q, axis=1)
        # Set both rod lengths once from the required span. The extra reserve
        # keeps the branches apart throughout rotation, including dead center.
        radius = 0.57 * span[1:].max() + L * (0.10 + 0.025 * (code % 3))
        branch = -1 if k % 2 else 1
        if novel and (genes[6] >> (k % 3)) & 1:
            branch = -branch
        tip = _pair(p, q, radius, branch)
        links.extend([Member(parent, p, tip), Member(target, q, tip)])
    output = links[-2].point(0.18 + 0.045 * genes[7] if novel else 0.22)
    if np.ptp(output[:, 0]) < 0.05 * r or np.ptp(output[:, 1]) < 0.05 * r:
        raise ValueError("The generated output has insufficient two-axis travel.")
    return links, output
