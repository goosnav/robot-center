"""A portable concept, mechanical drawing, load ledger and repeatable simulation."""

import csv
import hashlib
import io
import json
import math
import zipfile
from html import escape
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from .analysis import reference
from .engine import compile_design, simulate
from .graph import fingerprint, graph
from .spec import CATALOG, component, validate
from .urdf import robot


def table(rows):
    out = io.StringIO()
    writer = csv.writer(out)
    writer.writerows(rows)
    return out.getvalue()


def samples(g, p):
    r, h, d = g["size"]
    if g["type"] == "box":
        v = [[x * r, y * h, z * d] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]
    else:
        v = []
        if g["type"] == "sphere":
            h = 0.0
        for sign in (-1, 1):
            for a in (
                np.linspace(0, math.pi / 2, 7) if g["type"] != "cylinder" else [0.0]
            ):
                for t in np.arange(32) * math.pi / 16:
                    v.append(
                        [
                            r * math.cos(a) * math.cos(t),
                            r * math.cos(a) * math.sin(t),
                            sign * (h + r * math.sin(a)),
                        ]
                    )
    return Rotation.from_quat(p[3:], scalar_first=True).apply(v) + p[:3]


def drawings(view):
    s = view["spec"]
    unit = s["units"]
    scale = 1 / (0.0254 if unit == "in" else 0.001)

    def fmt(v):
        return f"{v * scale:.4f}"

    parts = []
    dims = [
        [
            "Link",
            "Solid",
            "Form",
            f"X size ({unit})",
            f"Y size ({unit})",
            f"Z size ({unit})",
            f"Pin span ({unit})",
            f"Center X ({unit})",
            f"Center Y ({unit})",
            f"Center Z ({unit})",
        ]
    ]
    for g, p in zip(view["geoms"], view["frames"][0]["poses"]):
        if g["body"] in ("world", "payload") or g["name"] == "load":
            continue
        r, h, d = g["size"]
        span = ""
        if g["type"] == "capsule":
            span = fmt(2 * h)
        a, b, c = {
            "capsule": (r, r, h + r),
            "box": (r, h, d),
            "sphere": (r, r, r),
            "cylinder": (r, r, h),
        }[g["type"]]
        dims.append(
            [
                g["body"],
                g["name"],
                g["type"],
                fmt(2 * a),
                fmt(2 * b),
                fmt(2 * c),
                span,
                *map(fmt, p[:3]),
            ]
        )
        parts.append((samples(g, p), g["color"]))
    pivots = [
        [
            "ID",
            "Joint",
            "Type",
            "Drive",
            *[f"{c} ({unit})" for c in "XYZ"],
            "Axis X",
            "Axis Y",
            "Axis Z",
        ]
    ]
    for i, j in enumerate(view["joints"]):
        pivots.append(
            [
                i + 1,
                j["name"],
                j["type"],
                "Motor" if j["powered"] else "Passive",
                *map(fmt, j["xyz"]),
                *j["axis"],
            ]
        )
    allpoints = np.vstack([points for points, _ in parts])
    lo = allpoints.min(axis=0)
    hi = allpoints.max(axis=0)
    mid = (lo + hi) / 2
    extent = hi - lo
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1440 960" font-family="monospace" fill="#183334">',
        '<rect width="1440" height="960" fill="#fafaf6"/>',
    ]

    def text(x, y, string, size=16):
        svg.append(
            f'<text x="{x}" y="{y}" font-size="{size}">{escape(str(string))}</text>'
        )

    text(44, 54, s["name"][:55], 29)
    text(1080, 50, f"ROBOT CENTER  /  {unit}  /  NTS", 18)
    for title, (u, v), x, y in [
        ("SIDE  XZ", (0, 2), 355, 268),
        ("END   YZ", (1, 2), 1060, 268),
        ("PLAN  XY", (0, 1), 355, 697),
    ]:
        zoom = min(520 / extent[u], 270 / extent[v])

        def project(a, x=x, y=y, u=u, v=v, zoom=zoom):
            return (a[..., u] - mid[u]) * zoom + x, y - (a[..., v] - mid[v]) * zoom

        text(x - 305, y - 158, title)
        for pts, color in parts:
            xy = np.column_stack(project(pts))
            line = " ".join(f"{a:.2f},{b:.2f}" for a, b in xy[ConvexHull(xy).vertices])
            tint = "#" + "".join(f"{int(c * 255):02x}" for c in color[:3])
            svg.append(
                f'<polygon points="{line}" fill="{tint}" fill-opacity=".55" stroke="#213435" stroke-width="1.1"/>'
            )
        for j in view["joints"]:
            a, b = project(np.array(j["xyz"]))
            tint = "#ac3d17" if j["powered"] else "#183334"
            svg.append(
                f'<circle cx="{a}" cy="{b}" r="3.4" fill="{tint}" stroke="white"/>'
            )
        left, bottom = project(lo)
        right, top = project(hi)
        svg.append(
            f'<path d="M {left} {y + 149} v 12 m 0 -6 H {right} m 0 -6 v 12 M {x + 276} {top} h 12 m -6 0 V {bottom} m -6 0 h 12" stroke="#214645" fill="none"/>'
        )
        text(x - 42, y + 178, fmt(extent[u]))
        svg.append(
            f'<text transform="translate({x + 302},{y + 34}) rotate(-90)">{fmt(extent[v])}</text>'
        )
    text(761, 583, "REFERENCE POSE", 22)
    for i, (key, value) in enumerate(
        [
            ("Envelope", " × ".join(map(fmt, extent)) + " " + unit),
            ("Link section", fmt(view["report"]["section"]) + " " + unit),
            ("Base", s["base"]),
            ("Motors", s["motors"]),
            ("Solids", len(parts)),
            ("Joints", len(view["joints"])),
            ("Primary dimensions", "dimensions.csv"),
            ("Joint coordinates", "pivots.csv"),
        ]
    ):
        text(761, 620 + i * 32, key)
        text(985, 620 + i * 32, value)
    text(
        44,
        928,
        "CONCEPT GEOMETRY   /   +X forward, +Z up   /   Powered pivots in orange   /   Verify fit before manufacture",
    )
    svg.append("</svg>")
    return {
        "dimensions.svg": "\n".join(svg),
        "dimensions.csv": table(dims),
        "pivots.csv": table(pivots),
    }


def bundle(spec):
    from .step import assembly

    s, xml, m = compile_design(spec)
    commands = {"commands": [], "substeps": 5, "timestep": m.opt.timestep}
    view = simulate(s, m, True, commands)
    urdf, constraints = robot(s, m, xml)
    r = view["report"]
    rows = [["Assembly", "Description", "Qty", "Total kg", "Total USD"]]
    rows.extend(
        [[b[k] for k in ("assembly", "name", "qty", "kg", "cost")] for b in r["bom"]]
    )
    rows.append(["Total", "", "", r["mass"], r["cost"]])
    data = {
        "design.json": view["spec"],
        "kinematics.txt": reference(s, m),
        "requirements.json": validate(spec),
        "robot.urdf": urdf,
        "constraints.json": constraints,
        "assembly.step": assembly(view),
        "scene.xml": xml,
        "parts.csv": table(rows),
        "controller.json": commands,
        "replay.json": view,
        "replay.py": Path(__file__).with_name("replay.py").read_bytes(),
        "report.json": {
            "version": 1,
            "physics": mj.__version__,
            "topology": fingerprint(graph(m)),
            "components": {k: component(s, k) for k in CATALOG},
            "report": r,
            "result": view["result"],
        },
        "README.md": f"""# Robot Center concept

Open design.json in Design to edit this resolved concept. requirements.json retains the search choices.
kinematics.txt contains worked equations for each mechanism at reference inputs in the chassis frame.
The drawing, pivot and solid tables and STEP use {s["units"]}. Poses use metres and quaternions in w x y z order.
The origin is at ground level under the chassis. +X points forward and +Z points up.
The URDF contains the joint tree. constraints.json describes closure and transmission edges.
Unbounded slides have a nominal ±2 m URDF range. MJCF is authoritative for dynamics and collisions.

Install mujoco=={mj.__version__} and numpy. Run `python replay.py --check` here for a headless comparison.
Use `mjpython replay.py` on macOS or `python replay.py` on Linux for the viewer.
controller.json contains the sampled open-loop inputs for this run. Keep these separate from hardware control.

Engineering values are estimates. The simulation uses lumped component masses and idealized drive couplings.
The structure check uses a round cantilever under a factored load. Power includes estimated idle draw,
winding losses and positive shaft work. Ranges indicate sensitivity assumptions, not measured intervals.
Check section strength, continuous motor load, battery limits, fit and fasteners before fabrication.
""",
        **drawings(view),
    }
    out = io.BytesIO()
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
        ledger = []
        for name, entry in data.items():
            if not isinstance(entry, (bytes, str)):
                entry = json.dumps(
                    entry, allow_nan=False, indent=None if name == "replay.json" else 2
                )
            if isinstance(entry, str):
                entry = entry.encode()
            z.writestr(name, entry)
            ledger.append(hashlib.sha256(entry).hexdigest() + "  " + name)
        z.writestr("SHA256SUMS", "\n".join(ledger) + "\n")
    return out.getvalue()
