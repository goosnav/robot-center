"""Derive world-space frames and chassis-frame swept bounds directly from MuJoCo."""

import mujoco as mj
import numpy as np


def label(kind):
    return mj.mjtGeom(kind).name[7:].lower()


class Scene:
    def __init__(self, m):
        self.base = m.body("base").id
        self.geoms = [
            i for i in range(m.ngeom) if m.geom_type[i] != mj.mjtGeom.mjGEOM_PLANE
        ]
        self.robot = [
            i
            for i in self.geoms
            if m.body_rootid[m.geom_bodyid[i]] == self.base
            or m.body(m.geom_bodyid[i]).name not in ("world", "payload")
        ]
        self.joints = [
            i for i in range(m.njnt) if m.jnt_type[i] != mj.mjtJoint.mjJNT_FREE
        ]
        self.actuators = {int(k): i for i, k in enumerate(m.actuator_trnid[:, 0])}
        self.low = np.full(3, np.inf)
        self.high = -self.low
        self.extents = m.geom_aabb[self.robot, 3:]
        self.offset = m.geom_aabb[self.robot, :3]
        self.types = m.geom_type[self.robot]
        self.size = m.geom_size[self.robot]
        self.floor = m.geom("floor").id

    def sample(self, d):
        R = d.xmat[self.base].reshape(3, 3)
        rot = R.T @ d.geom_xmat[self.robot].reshape(-1, 3, 3)
        center = (d.geom_xpos[self.robot] - d.xpos[self.base]) @ R + np.einsum(
            "ijk,ik->ij", rot, self.offset
        )
        radii = np.einsum("ijk,ik->ij", np.abs(rot), self.extents)
        # Exact oriented primitive extents. Rotating a cylinder's enclosing box
        # would overestimate a spinning wheel by as much as sqrt(2).
        for kind in (
            mj.mjtGeom.mjGEOM_SPHERE,
            mj.mjtGeom.mjGEOM_CYLINDER,
            mj.mjtGeom.mjGEOM_CAPSULE,
        ):
            ids = self.types == kind
            if not ids.any():
                continue
            axis = np.abs(rot[ids, :, 2])
            radial = (
                np.sqrt(np.maximum(0.0, 1 - axis**2))
                if kind == mj.mjtGeom.mjGEOM_CYLINDER
                else 1.0
            )
            radii[ids] = self.size[ids, :1] * radial + axis * self.size[ids, 1:2]
        self.low = np.minimum(self.low, (center - radii).min(axis=0))
        self.high = np.maximum(self.high, (center + radii).max(axis=0))

    def describe(self, m, d):
        return {
            "geoms": [
                {
                    "name": m.geom(i).name,
                    "body": m.body(m.geom_bodyid[i]).name,
                    "type": label(m.geom_type[i]),
                    "size": m.geom_size[i].tolist(),
                    "color": m.geom_rgba[i].tolist(),
                }
                for i in self.geoms
            ],
            "joints": [
                {
                    "name": m.joint(i).name,
                    "body": m.body(m.jnt_bodyid[i]).name,
                    "xyz": d.xanchor[i].tolist(),
                    "axis": d.xaxis[i].tolist(),
                    "powered": i in self.actuators,
                    "actuator": self.actuators.get(i, -1),
                    "type": "slide" if m.jnt_type[i] == 2 else "hinge",
                    "limits": m.jnt_range[i].tolist() if m.jnt_limited[i] else None,
                }
                for i in self.joints
            ],
        }

    def frame(self, m, d, watts):
        poses = []
        q = np.empty(4)
        for i in self.geoms:
            mj.mju_mat2Quat(q, d.geom_xmat[i])
            poses.append(d.geom_xpos[i].tolist() + q.tolist())
        return {
            "time": d.time,
            "poses": poses,
            "com": d.subtree_com[self.base].tolist(),
            "contacts": d.contact.pos[:64].tolist(),
            "support": [
                pos.tolist()
                for pos, (a, b) in zip(d.contact.pos, d.contact.geom)
                if (a == self.floor and b in self.robot)
                or (b == self.floor and a in self.robot)
            ],
            "torques": d.actuator_force.tolist(),
            "watts": watts,
            "joints": d.xanchor[self.joints].tolist(),
            "angles": d.qpos[m.jnt_qposadr[self.joints]].tolist(),
        }
