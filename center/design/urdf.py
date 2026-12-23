"""URDF spanning tree. Native MJCF and sidecar preserve closure edges."""

import math
import warnings
from xml.etree.ElementTree import Element, indent, tostring
from xml.etree.ElementTree import SubElement as node

import numpy as np
from scipy.spatial.transform import Rotation

from .engine import vec
from .scene import label


def rotation(q):
    return Rotation.from_quat(q, scalar_first=True)


def origin(obj, p, q):
    with warnings.catch_warnings():
        # At gimbal lock the final Euler component is zero. Rotation is unchanged.
        warnings.filterwarnings("ignore", message="Gimbal lock detected.*")
        rpy = rotation(q).as_euler("xyz")
    node(obj, "origin", xyz=vec(p), rpy=vec(rpy))


def solids(link, m, k):
    kind = label(m.geom_type[k])
    pos = m.geom_pos[k]
    quat = m.geom_quat[k]
    size = m.geom_size[k]
    r, h, _ = size
    parts = []
    if kind == "box":
        parts.append(("box", {"size": vec(size * 2)}, pos))
    elif kind == "sphere":
        parts.append(("sphere", {"radius": str(r)}, pos))
    else:
        if kind not in ("cylinder", "capsule"):
            raise ValueError("Unsupported link solid")
        parts.append(("cylinder", {"radius": str(r), "length": str(2 * h)}, pos))
        if kind == "capsule":
            v = rotation(quat).apply([0, 0, h])
            for end in (pos - v, pos + v):
                parts.append(("sphere", {"radius": str(r)}, end))
    # Decorative bearings and packed electronics are visual-only in MJCF.
    roles = (
        ("visual", "collision")
        if m.geom_contype[k] or m.geom_conaffinity[k]
        else ("visual",)
    )
    for no, (shape, args, p) in enumerate(parts):
        name = f"{m.geom(k).name}_{no}"
        for t in roles:
            geo = node(link, t, name=name + "_" + t)
            origin(geo, p, quat)
            node(node(geo, "geometry"), shape, **args)
            if t == "visual":
                node(
                    node(geo, "material", name=name), "color", rgba=vec(m.geom_rgba[k])
                )


def robot(s, m, xml):
    from xml.etree.ElementTree import fromstring

    root = Element("robot", name="concept")
    node(node(root, "mujoco"), "compiler", fusestatic="false")
    joints = {}
    springs = {}
    for i in range(1, m.nbody):
        name = m.body(i).name
        if name == "payload":
            continue
        link = node(root, "link", name=name)
        inertia = node(link, "inertial")
        origin(inertia, m.body_ipos[i], m.body_iquat[i])
        node(inertia, "mass", value=str(m.body_mass[i]))
        xx, yy, zz = m.body_inertia[i]
        node(
            inertia,
            "inertia",
            ixx=str(xx),
            iyy=str(yy),
            izz=str(zz),
            ixy="0",
            iyz="0",
            ixz="0",
        )
        for k in np.flatnonzero(m.geom_bodyid == i):
            solids(link, m, k)
        if name == "base":
            continue
        parent = m.body(m.body_parentid[i]).name
        group = np.flatnonzero(m.jnt_bodyid == i)
        for index, j in enumerate(group):
            child = name
            if index < len(group) - 1:
                child = f"{name}_axis{index}"
                tmp = node(node(root, "link", name=child), "inertial")
                node(tmp, "mass", value="1e-7")
                node(
                    tmp,
                    "inertia",
                    ixx="1e-10",
                    iyy="1e-10",
                    izz="1e-10",
                    ixy="0",
                    ixz="0",
                    iyz="0",
                )
            if np.linalg.norm(m.jnt_pos[j]) > 1e-10:
                raise ValueError("Expected link frame at joint")
            slide = m.jnt_type[j] == 2
            kind = (
                "prismatic"
                if slide
                else ("revolute" if m.jnt_limited[j] else "continuous")
            )
            joint = node(root, "joint", name=m.joint(j).name, type=kind)
            joints[j] = joint
            node(joint, "parent", link=parent)
            node(joint, "child", link=child)
            if not index:
                origin(joint, m.body_pos[i], m.body_quat[i])
            node(joint, "axis", xyz=vec(m.jnt_axis[j]))
            dof = m.jnt_dofadr[j]
            node(
                joint,
                "dynamics",
                damping=str(m.dof_damping[dof]),
                friction=str(m.dof_frictionloss[dof]),
            )
            if m.jnt_stiffness[j]:
                springs[m.joint(j).name] = {
                    "stiffness": float(m.jnt_stiffness[j]),
                    "reference": float(m.qpos_spring[m.jnt_qposadr[j]]),
                }
            motor = np.flatnonzero(m.actuator_trnid[:, 0] == j)
            gear = abs(m.actuator_gear[motor[0], 0]) if len(motor) else 1.0
            tool = (
                s.get("effector") if slide and "tool_slide" in m.joint(j).name else None
            )
            limit = node(
                joint,
                "limit",
                effort=str(
                    (tool["torque"] * tool["efficiency"] if tool else s["torque"])
                    * gear
                    if len(motor)
                    else 0.0
                ),
                velocity=str(0.1 if tool else s["rpm"] * math.pi / 30 / gear),
            )
            if kind != "continuous":
                lower, upper = m.jnt_range[j] if m.jnt_limited[j] else (-2.0, 2.0)
                limit.set("lower", str(lower))
                limit.set("upper", str(upper))
            parent = child
    for i, t in enumerate(m.eq_type):
        if t == 2:
            a, b = m.eq_obj1id[i], m.eq_obj2id[i]
            node(
                joints[a],
                "mimic",
                joint=m.joint(b).name,
                multiplier=str(m.eq_data[i, 1]),
                offset=str(m.eq_data[i, 0]),
            )
    tree = fromstring(xml)
    constraints = {
        k: [dict(type=e.tag, **e.attrib) for e in tree.findall(k + "/*")]
        for k in ("actuator", "equality", "contact")
    }
    constraints.update(version=1, base=s["base"], baseHeight=s["z"], units="SI")
    if tree.findall("tendon/*"):
        constraints["tendons"] = [
            {
                "type": t.tag,
                **t.attrib,
                "path": [{"type": part.tag, **part.attrib} for part in t],
            }
            for t in tree.findall("tendon/*")
        ]
    # MJCF connect specifies an anchor on body 1 and infers its mate at
    # compile time. Export the pair so a tree importer can restore each loop
    # without reproducing MuJoCo's reference-frame calculations.
    constraints["springs"] = springs
    constraints["closures"] = [
        {
            "name": m.equality(i).name,
            "body1": m.body(m.eq_obj1id[i]).name,
            "body2": m.body(m.eq_obj2id[i]).name,
            "anchor1": m.eq_data[i, :3].tolist(),
            "anchor2": m.eq_data[i, 3:6].tolist(),
        }
        for i, kind in enumerate(m.eq_type)
        if kind == 0
    ]
    indent(root)
    return tostring(root, encoding="utf-8", xml_declaration=True), constraints
