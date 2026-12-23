"""Arm workspace in the chassis frame, with a joint-space witness for each dot.

The outer bounds are necessary geometric conditions only. Absence of a sample
inside them is inconclusive. No collision, payload or path test is implied.
"""

from typing import Literal

import numpy as np
from pydantic import BaseModel, ConfigDict
from scipy.stats import qmc

from .arm_math import _Arm
from .engine import compile_design
from .parallel_arm import ANGLE_LIMIT, Stewart


class WorkspaceRequest(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)
    spec: dict
    part: Literal["arm1", "arm2"] = "arm1"


def _plane(s, m, index):
    arm = _Arm.from_model(s["armType"], m, index)
    rows = [
        [*arm.fk(theta, slide), theta, slide]
        for theta in np.linspace(*arm.angular, 49)
        for slide in np.linspace(*arm.linear, 25)
    ]
    return "plane", rows, [], arm.trace()


def _spatial(s, m, index):
    if s["armType"] == "morph":
        from .morph_arm import Chain

        arm = Chain(s, index)
        # The triangle inequality includes full extension of every prismatic stage.
        travel = np.abs(arm.matrix) @ np.abs(arm.stops).max(axis=1)
        radius = (
            sum(arm.lengths)
            + arm.extra
            + sum(t for t, axis in zip(travel, arm.axes) if axis == "P")
        )
    else:
        from .serial_math import Chain

        arm = Chain(s, index)
        ids = [m.joint(arm.prefix + key).id for key in arm.keys]
        arm.stops = m.jnt_range[ids]
        radius = arm.a + arm.b + arm.c + arm.e

    # Sobol covers each active range without a six-dimensional Cartesian grid.
    unit = qmc.Sobol(arm.n, scramble=True, seed=71).random_base2(11)
    joints = qmc.scale(unit, *arm.stops.T)
    joints[0] = 0  # Always include the assembly pose.
    points = [arm.fk(q) for q in joints]
    return "spatial", np.column_stack((points, joints)), [[*arm.mount, radius]], []


def _level(s, index):
    """Sample the non-reflected Stewart assembly at the home orientation."""
    g = Stewart.layout(s, index)
    u, v, w = qmc.Sobol(3, scramble=True, seed=71).random_base2(11).T
    z = 2 * u - 1
    r = np.sqrt(1 - z**2)
    rays = np.column_stack((r * np.cos(2 * np.pi * v), r * np.sin(2 * np.pi * v), z))
    # Walk outward to the first stop on each ray. Sample more densely near it.
    distance = g.travel(g.home, np.eye(3), rays) * np.cbrt(w)
    distance[0] = 0
    centers = g.home + rays * distance[:, None]
    rods = centers[:, None, :] + g.joints - g.sockets
    lengths = np.linalg.norm(rods, axis=2)
    strokes = lengths - g.length
    axes = rods / lengths[:, :, None]
    local = np.einsum("nij,bni->bnj", g.basis, axes)
    pitch = np.arctan2(-local[:, :, 1], local[:, :, 2])
    yaw = np.arcsin(local[:, :, 0].clip(-1, 1))
    jac = np.concatenate((axes, np.cross(g.joints, axes)), axis=2)
    keep = (
        (np.max(np.abs(strokes), axis=1) <= g.stop)
        & (np.max(np.abs(pitch), axis=1) <= ANGLE_LIMIT)
        & (np.max(np.abs(yaw), axis=1) <= ANGLE_LIMIT)
        & (np.linalg.det(jac) > 0)
        & (centers[:, 1] > g.mount[1])
    )
    # A level tool must fit in the intersection of all six maximum-stroke balls.
    limits = np.column_stack((g.sockets - g.joints + g.tool, g.length + g.stop))
    return "level", np.column_stack((centers + g.tool, strokes))[keep], limits, []


def workspace(body: WorkspaceRequest):
    s, _, m = compile_design(body.spec)
    index = int(body.part[3:]) - 1
    if index >= s["arms"]:
        raise ValueError("Choose an arm on the current design")
    if s["armType"] == "morph":
        data = _spatial(s, m, index)
    elif s["armMotors"] <= 3:
        data = _plane(s, m, index)
    elif s["armType"] == "parallel":
        data = _level(s, index)
    else:
        data = _spatial(s, m, index)
    mode, samples, limits, outline = data
    return {
        "part": body.part,
        "mode": mode,
        "samples": np.round(samples, 9).tolist(),
        "limits": np.round(limits, 9).tolist(),
        "outline": np.round(outline, 9).tolist(),
    }
