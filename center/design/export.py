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


def channels(m, constraints):
    """Describe each column of the replay control vector in actuator order."""
    return [
        {
            "index": i,
            "actuator": drive["name"],
            "joint": drive["joint"],
            "mode": drive["type"],
            "unit": "N·m"
            if drive["type"] == "motor" and "tool_drive" in drive["name"]
            else "rad/s"
            if drive["type"] == "velocity"
            else "rad",
            "shaftRadiansPerJointUnit": float(m.actuator_gear[i, 0]),
            "jointUnit": "m"
            if m.joint(drive["joint"]).type[0] == mj.mjtJoint.mjJNT_SLIDE
            else "rad",
            "commandRange": m.actuator_ctrlrange[i].tolist()
            if m.actuator_ctrllimited[i]
            else None,
            "torqueRangeNm": m.actuator_forcerange[i].tolist()
            if m.actuator_forcelimited[i]
            else None,
        }
        for i, drive in enumerate(constraints["actuator"])
    ]


def footfall_table(evidence):
    """One line per contact sample, at the full control rate."""
    landings = [set(times) for times in evidence["landings"]]
    flight = {i for a, b in evidence["flights"] for i in range(a, b)}
    names = [f"leg{i + 1}" for i in range(len(landings))]
    rows = [
        [
            "time_s",
            "nonsole_contact",
            "recovered_flight",
            *[n + "_support" for n in names],
            *[n + "_step" for n in names],
        ]
    ]
    for i, mask in enumerate(evidence["masks"]):
        rows.append(
            [
                f"{(i + 1) * evidence['dt']:.4f}",
                evidence["blocked"][i],
                int(i in flight),
                *[(mask >> j) & 1 for j in range(len(names))],
                *[int(i in times) for times in landings],
            ]
        )
    return table(rows)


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


def closure_points(m, constraints):
    """Locate loop pins in the reference pose alongside the URDF tree joints."""
    d = mj.MjData(m)
    mj.mj_kinematics(m, d)
    for pin in constraints["closures"]:
        body = d.body(pin["body1"])
        yield {
            "name": pin["name"],
            "type": "connect",
            "powered": False,
            "xyz": body.xpos + body.xmat.reshape(3, 3) @ pin["anchor1"],
            "axis": ["", "", ""],
        }


def drawings(view, closures=()):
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
        if (
            g["body"] in ("world", "payload")
            or g["name"] == "load"
            or g["name"].endswith("_payload")
        ):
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
    joints = [*view["joints"], *closures]
    for i, j in enumerate(joints):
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
        for j in joints:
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
            ("Tool offset", fmt(view["report"]["tcp"]) + " " + unit)
            if s["base"] == "wrist"
            else ("Link section", fmt(view["report"]["section"]) + " " + unit),
            ("Base", s["base"]),
            ("Motors", s["motors"]),
            ("Solids", len(parts)),
            ("Joints incl. closures", len(joints)),
            ("Primary dimensions", "dimensions.csv"),
            ("Joint coordinates", "pivots.csv"),
        ]
    ):
        text(761, 620 + i * 32, key)
        text(985, 620 + i * 32, value)
    text(
        44,
        928,
        "TOOL CONCEPT   /   +Y from wrist to workpiece   /   Verify clearances before manufacture"
        if s["base"] == "wrist"
        else "CONCEPT GEOMETRY   /   +X forward, +Z up   /   Powered pivots in orange   /   Verify fit before manufacture",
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
    commands["channels"] = channels(m, constraints)
    evidence = view["result"].get("footfalls")
    contact_note = (
        "footfalls.csv lists loaded foot contacts, forward landings, recovered flight and other terrain contacts at each command interval.\n"
        if evidence
        else ""
    )
    r = view["report"]
    rows = [
        [
            "Assembly",
            "Description",
            "Qty",
            "Total kg",
            "Total USD",
            "Installation notes",
        ]
    ]
    rows.extend(
        [
            [b[k] for k in ("assembly", "name", "qty", "kg", "cost", "note")]
            for b in r["bom"]
        ]
    )
    rows.append(["Total", "", "", r["mass"], r["cost"], "Excludes task payload"])
    unit = s["units"]
    scale = 1 / 0.0254 if unit == "in" else 1000
    fabrication = [
        ["Part", "Qty", "Shape", *[f"Local {axis} ({unit})" for axis in "XYZ"]]
    ]
    for group in r["fabrication"]:
        fabrication.append(
            [
                group["name"],
                group["qty"],
                group["shape"],
                *[f"{v * scale:.5f}" for v in group["dimensions"]],
            ]
        )
    data = {
        "design.json": view["spec"],
        "kinematics.txt": reference(s, m),
        "requirements.json": validate(spec),
        "robot.urdf": urdf,
        "constraints.json": constraints,
        "assembly.step": assembly(view),
        "scene.xml": xml,
        "parts.csv": table(rows),
        "fabrication.csv": table(fabrication),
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

Open design.json in Robot Designer to edit this resolved concept. requirements.json retains the search choices.
kinematics.txt contains worked equations for each mechanism at reference inputs in the chassis frame.
parts.csv lists estimated line totals including material waste and hardware allowances. The task payload is excluded.
fabrication.csv groups concept solids by function, shape and full local XYZ size. Circular sections run along local Z.
Capsule sizes include both end caps. Check machining allowances, hole locations and fits before manufacturing.
The drawing, pivot and solid tables and STEP use {s["units"]}. Poses use metres and quaternions in w x y z order.
The origin is at ground level under the chassis. +X points forward and +Z points up.
The URDF contains the joint tree. constraints.json describes closures, springs and transmissions.
Each closure joins anchor1 in the local frame of body1 to anchor2 in body2, in metres.
The tree alone leaves these loops open. Use scene.xml for closed-chain simulation.
Unbounded slides have a nominal ±2 m URDF range. MJCF is authoritative for dynamics and collisions.

Install mujoco=={mj.__version__} and numpy. Run `python replay.py --check` here for a headless comparison.
Use `mjpython replay.py` on macOS or `python replay.py` on Linux for the viewer.
controller.json maps each actuator channel to its joint and command units. Each sampled entry contains
the channel vector and the external XY tether force in newtons, held for substeps × timestep seconds.
{contact_note}Keep these simulated commands separate from hardware control.

Engineering values are estimates. The simulation uses lumped component masses and idealized drive couplings.
The structure check uses a round cantilever under a factored load. Power includes estimated idle draw,
winding losses and positive shaft work. Ranges indicate sensitivity to modeling assumptions.
Check section strength, continuous motor load, battery limits, fit and fasteners before fabrication.
""",
        **drawings(view, closure_points(m, constraints)),
    }
    if s.get("effector"):
        from .effector import evaluate

        data.update(
            {
                "effector.json": s["effector"],
                "effector-report.json": evaluate(s["effector"]),
            }
        )
    if evidence:
        data["footfalls.csv"] = footfall_table(evidence)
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
