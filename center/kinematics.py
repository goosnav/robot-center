"""Planar linkage closure in each carrier's XZ plane. Solve in the manufacturing datum."""

from math import atan2, cos, hypot, remainder, sin, sqrt, tau


def sub(p, q):
    return p[0] - q[0], p[1] - q[1]


def length(p, q):
    return hypot(*sub(p, q))


def rotate(p, o, t):
    x, z = sub(p, o)
    return o[0] + x * cos(t) + z * sin(t), o[1] - x * sin(t) + z * cos(t)


def circle(a, b, r, s, branch):
    x, z = sub(b, a)
    d = hypot(x, z)
    if d < 1e-9 or d > r + s + 1e-10 or d < abs(r - s) - 1e-10:
        raise ValueError("Linkage cannot close at these angles")
    u = (r * r - s * s + d * d) / (2 * d)
    v = branch * sqrt(max(0, r * r - u * u))
    return a[0] + (u * x - v * z) / d, a[1] + (u * z + v * x) / d


def solve(profile, drive):
    """Return all hinge coordinates and world-plane pivot centers by side."""
    if len(drive) != len(profile["drives"]):
        raise ValueError("Wrong drive count")
    sign = profile.get("forwardSign", 1)
    out = {}
    points = {}
    for side in "AB":
        p = {
            int(k[1:]): (sign * v[0], v[2])
            for k, v in profile["anchors"].items()
            if k[0] == side
        }
        q = p.copy()

        def close(j, a, b, p=p, q=q):
            x, z = sub(p[b], p[a])
            u, v = sub(p[j], p[a])
            q[j] = circle(
                q[a],
                q[b],
                length(p[j], p[a]),
                length(p[j], p[b]),
                1 if x * v - z * u > 0 else -1,
            )

        def angle(i, j, p=p, q=q):
            x, z = sub(p[j], p[i])
            a, b = sub(q[j], q[i])
            return remainder(atan2(z, x) - atan2(b, a), tau)

        if profile["id"] == "hm":
            t = drive[int(side == "B")]
            q[4] = rotate(p[4], p[2], t)
            close(3, 1, 4)
            angles = {"leg2": t, "leg1": angle(1, 3), "ski": angle(3, 4) - t}
        else:
            i = 3 * int(side == "B")
            roll, a, b = drive[i : i + 3]
            q[15] = rotate(p[15], p[3], a)
            q[17] = rotate(p[17], p[4], b)
            for joint in [(12, 18, 17), (16, 15, 17), (14, 16, 17), (13, 12, 14)]:
                close(*joint)
            knee = angle(12, 17)
            lower = angle(17, 16)
            angles = {
                "022": roll,
                "021": a,
                "032": b,
                "027": angle(18, 12),
                "036": angle(15, 16) - a,
                "029": knee - b,
                "034": lower - b,
                "030": angle(12, 13) - knee,
                "031": angle(13, 14) - lower,
            }
        out.update({k + side: remainder(v, tau) for k, v in angles.items()})
        points[side] = {k: (sign * x, z) for k, (x, z) in q.items()}
    return out, points
