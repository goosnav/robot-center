"""Position analysis on the same model as the designer's dynamics and drawings."""

from math import degrees, dist
from typing import Annotated

import mujoco as mj
from pydantic import BaseModel, ConfigDict, Field

from . import arm_math, drive_math, leg_math
from .engine import compile_design
from .scene import Scene

# Limit arithmetic on user-supplied numbers, well beyond any supported design.
Scalar = Annotated[float, Field(ge=-1e6, le=1e6)]


class AnalysisRequest(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True, allow_inf_nan=False)
    spec: dict
    part: str | None = None
    inputs: list[Scalar] | None = Field(default=None, min_length=1, max_length=6)
    target: list[Scalar] | None = Field(default=None, min_length=3, max_length=3)
    time: float | None = Field(default=None, ge=0, le=30)


def mechanisms(s):
    arm = "SCARA" if s["armType"] == "scara" else s["armType"].capitalize()
    if s["armType"] == "morph":
        arm = f"Generated chain · {s['armMotors']} drives"
    elif s["armMotors"] > 3:
        arm = (
            "Stewart platform" if s["armType"] == "parallel" else "Spatial serial"
        ) + f" · {s['armMotors']} drives"
    parts = {f"arm{i + 1}": f"Arm {i + 1} · {arm}" for i in range(s["arms"])}
    if s["base"] == "walker":
        family = {
            "spider": "Radial spider",
            "morph": "Generated chain",
            "rrr": "Direct R–R–R",
            "fivebar": "Parallel five-bar",
            "fourbar": "Four-bar",
            "novel": "Synthesized",
            "klann": "Klann-inspired",
            "jansen": "Jansen-inspired",
        }.get(s["linkage"], s["linkage"].capitalize())
        for i in range(s["legs"]):
            parts[f"leg{i + 1}"] = f"Leg {i + 1} · {family}"
    elif s["base"] != "fixed":
        parts["drive"] = "Differential drive · " + s["base"]
    return parts


def worksheet(s, pose):
    """Plain-text worked example, also used in the portable concept package."""
    key = pose["part"]
    drive = key == "drive"
    unit = s["units"]
    scale = 1 / 0.0254 if unit == "in" else 1000

    def point(p):
        if drive:
            return f"v = {p[0] * scale:.6g} {unit}/s, Ω = {degrees(p[1]):.6g}°/s"
        return "  ".join(f"{a} = {v * scale:.6g} {unit}" for a, v in zip("XYZ", p))

    lines = [
        f"{s['name']}  /  {pose['parts'][key]}",
        f"{pose['endpoint']} · {len(pose['controls'])} DOF",
        "Chassis frame · +X forward, +Y left, +Z up",
    ]
    if pose["time"] is not None:
        lines.append(f"Unloaded gait reference at {pose['time']:.4g} s")
    for c in pose["controls"]:
        k, suffix = (
            (scale, unit)
            if c["unit"] == "m"
            else ((1, "rad/s") if drive else (degrees(1), "°"))
        )
        lines.append(
            f"{c['label']}   {c['symbol']} = {c['value'] * k:.6g} {suffix}"
            f"   [{c['min'] * k:.6g}, {c['max'] * k:.6g}]"
        )
    if pose["target"] is not None:
        lines.append("Target   " + point(pose["target"]))
        lines.append("Error    " + point(pose["error"]) + "   (achieved − target)")
    lines.append("Result   " + point(pose["point"]))
    if pose["singular"]:
        lines.append("Singular position")
    for row in pose["equations"]:
        lines.extend(["", row["title"], row["formula"], row["values"], row["note"]])
    lines.extend(["", *pose["notes"]])
    return "\n".join(lines) + "\n"


def solve(s, m, key=None, inputs=None, target=None, time=None):
    parts = mechanisms(s)
    if key is None:
        key = next(iter(parts))
    if key not in parts:
        raise ValueError("Choose a mechanism on the current design")
    if time is not None and (
        not key.startswith("leg") or inputs is not None or target is not None
    ):
        raise ValueError(
            "Gait time requires a leg and replaces joint inputs and target"
        )
    if key == "drive" and target is not None and target[2] != 0:
        raise ValueError("Specify forward speed, yaw rate and zero lateral speed")
    d = mj.MjData(m)
    kwargs = {"inputs": inputs, "target": target, "units": s["units"]}
    if key == "drive":
        endpoint = "Forward speed and yaw rate"
        pose = drive_math.solve(s, m, d, 0, **kwargs)
    elif key.startswith("arm"):
        endpoint = "Tool center"
        if s["armType"] == "morph":
            from . import morph_arm as arm_solver
        elif s["armMotors"] <= 3:
            arm_solver = arm_math
        elif s["armType"] == "parallel":
            from . import parallel_math as arm_solver
        else:
            from . import serial_math as arm_solver
        pose = arm_solver.solve(s, m, d, int(key[3:]) - 1, **kwargs)
    else:
        endpoint = "Sole center"
        if s["linkage"] == "morph":
            from . import morph_leg_math as solver
        elif s["linkage"] == "spider":
            from . import spider_math as solver
        elif s["linkage"] == "rrr":
            from . import direct_math as solver
        elif s["linkage"] == "fivebar":
            from . import fivebar_math as solver
        else:
            solver = leg_math
        pose = solver.solve(s, m, d, int(key[3:]) - 1, time=time, **kwargs)
    if key != "drive":
        base = d.body("base")
        world = base.xpos + base.xmat.reshape(3, 3) @ pose["point"]
        k = 1 / 0.0254 if s["units"] == "in" else 1000

        def vector(v):
            return "(" + ", ".join(f"{x * k:.4f}" for x in v) + ")"

        pose["equations"].append(
            {
                "title": "Chassis to world",
                "formula": "pᵂ = t + R p,   p = Rᵀ(pᵂ − t)",
                "values": f"R = I, t = {vector(base.xpos)}, pᵂ = {vector(world)} {s['units']}",
                "note": "R is the chassis rotation and t is its center in world coordinates. The analysis holds the chassis at its starting pose.",
            }
        )
    pose.update(part=key, parts=parts, endpoint=endpoint, time=time, target=target)
    if target is not None:
        error = [a - b for a, b in zip(pose["point"], target)]
        pose["error"] = error
        # Never combine angular and linear errors in a scalar distance.
        if key == "drive":
            pose["reached"] = abs(error[0]) <= 1e-7 and abs(error[1]) <= 1e-7
        else:
            pose["distance"] = dist(pose["point"], target)
            pose["reached"] = pose["distance"] <= 1e-6
    return pose, d


def analyze(body: AnalysisRequest):
    s, _, m = compile_design(body.spec)
    pose, d = solve(s, m, body.part, body.inputs, body.target, body.time)
    return {
        **pose,
        "frame": Scene(m).frame(m, d, 0),
        "worksheet": worksheet(s, pose),
    }


def reference(s, m):
    return "\n".join(worksheet(s, solve(s, m, key)[0]) for key in mechanisms(s))
