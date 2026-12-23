"""Stand-alone tool library and local experiment endpoints. No robot connection."""

import hashlib
import io
import json
from zipfile import ZIP_DEFLATED, ZipFile

import mujoco as mj
from fastapi import APIRouter
from fastapi.responses import Response

from ..jobs import read, write
from .effector import LIMITS, PRESETS, evaluate, fingers, refine, validate
from .effector_bench import test_grasp
from .effector_geometry import assembly
from .scene import Scene


def inspect(e, model):
    scene = Scene(model)
    d = mj.MjData(model)
    mj.mj_forward(model, d)
    result = scene.describe(model, d)
    frames = [scene.frame(model, d, 0)]
    if fingers(e):
        d.qpos[:] = e["stroke"]
        mj.mj_forward(model, d)
        frames.append(scene.frame(model, d, 0))
    return dict(result, frames=frames, report=evaluate(e), spec=e)


def bundle(e):
    from .export import drawings, table
    from .step import assembly as step
    from .urdf import robot

    xml, model = assembly(e)
    view = inspect(e, model)
    report = view["report"]
    view["spec"] = dict(e, base="wrist", motors=model.nu)
    urdf, constraints = robot({"effector": e, "base": "fixed", "z": 0.0}, model, xml)
    rows = [["Assembly", "Description", "Qty", "Total kg", "Total USD", "Notes"]]
    rows.extend(
        [
            [r[k] for k in ("assembly", "name", "qty", "kg", "cost", "note")]
            for r in report["bom"]
        ]
    )
    rows.append(["Total", "", "", report["kg"], report["cost"], "Excludes workpiece"])
    files = {
        "effector.json": e,
        "report.json": report,
        "scene.xml": xml,
        "tool.urdf": urdf,
        "constraints.json": constraints,
        "tool.step": step(view),
        "parts.csv": table(rows),
        **drawings(view),
        "README.md": """# End effector

Import effector.json in End Effectors. The reference assembly is open with the
mounting plane at Y = 0. Local +Y points toward the part. Lengths in JSON and
URDF are metres. TCP is the grip center for jaws or the cup face for vacuum.
The four M3 screw centers are spaced 90° apart starting 45° from +X in XZ.
Fasteners mark the intended pattern. STEP solids show envelopes without drilled
holes, gear teeth or internal details. Check fit with the actual wrist.

Use scene.xml for the fixed tool and constraints.json for URDF couplings.
Jaw slides move inward in metres. The MJCF command is effective pinion torque
in N·m after losses. URDF jaw velocity is a 0.1 m/s placeholder.
The trial file, when present, records a separate vertical pick on a moving
carriage. Poses use metres followed by quaternion w x y z. Vacuum is an
axial force estimate only. Prices, forces and masses are preliminary.
""",
    }
    if fingers(e):
        try:
            files["trial.json"] = test_grasp(e)
        except ValueError as err:
            files["trial.json"] = {"skipped": True, "reason": str(err)}
    out = io.BytesIO()
    with ZipFile(out, "w", ZIP_DEFLATED) as z:
        for name, data in files.items():
            z.writestr(
                name,
                data
                if isinstance(data, (bytes, str))
                else json.dumps(
                    data, allow_nan=False, indent=2 if name != "trial.json" else None
                ),
            )
    return out.getvalue()


def shortlist(e):
    """Compare nominal and perturbed transfers after the dimensional screen."""
    result = refine(e)
    if not fingers(e):
        return result
    for option in result["options"]:
        c = option["spec"]
        cases = [("Nominal", c)]
        # Never rate a repeat at identical parameters as a second test.
        if c["friction"] * 0.8 >= LIMITS["friction"][0]:
            cases.append(("20% less friction", dict(c, friction=c["friction"] * 0.8)))
        if c["mass"] * 1.1 <= LIMITS["mass"][1]:
            cases.append(("10% more mass", dict(c, mass=c["mass"] * 1.1)))
        runs = []
        for label, case in cases:
            try:
                t = test_grasp(case)
                runs.append(
                    dict(
                        label=label,
                        **{k: t[k] for k in ("success", "slip", "jawWork", "reason")},
                    )
                )
            except ValueError as err:
                runs.append({"label": label, "success": False, "reason": str(err)})
        option.update(runs=runs, passed=sum(t["success"] for t in runs))

    def score(p):
        succeeded = [t["jawWork"] for t in p["runs"] if t["success"]]
        return (
            not p["runs"][0]["success"],
            -p["passed"],
            sum(succeeded) / max(1, len(succeeded)),
            p["report"]["kg"],
            p["report"]["cost"],
        )

    result["options"].sort(key=score)
    return result


def tools(home):
    api = APIRouter(prefix="/effectors")

    @api.get("")
    def library():
        saved = sorted(
            home().glob("*.json"), key=lambda p: p.stat().st_mtime, reverse=True
        )
        return {"presets": PRESETS, "limits": LIMITS, "saved": [read(p) for p in saved]}

    @api.post("/save")
    def save(body: dict):
        e = validate(body)
        key = hashlib.sha256(json.dumps(e, sort_keys=True).encode()).hexdigest()[:16]
        item = {"id": key, "spec": e}
        write(home() / f"{key}.json", item)
        return item

    @api.post("/preview")
    def preview(body: dict):
        e = validate(body)
        return inspect(e, assembly(e)[1])

    @api.post("/size")
    def size(body: dict):
        return shortlist(validate(body))

    @api.post("/test")
    def trial(body: dict):
        return test_grasp(validate(body))

    @api.post("/export")
    def export(body: dict):
        return Response(
            bundle(validate(body)),
            media_type="application/zip",
            headers={"Content-Disposition": 'attachment; filename="effector.zip"'},
        )

    return api
