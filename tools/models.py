"""Compile a checked assembly manifest into portable link-local SI meshes and two robot formats."""

import argparse
import hashlib
import json
import math
from collections import defaultdict
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import trimesh

from center.gait import parameters, presets

ROOT = Path(__file__).resolve().parents[1]
LINKS = {
    "hm": [
        ("leg1", "base", 1, "Follower"),
        ("leg2", "base", 2, "Drive arm"),
        ("ski", "leg2", 4, "Ski"),
    ],
    "fb": [
        ("022", "base", 19, "Roll carrier"),
        ("021", "022", 3, "Upper crank"),
        ("032", "022", 4, "Knee crank"),
        ("027", "022", 18, "Front link"),
        ("036", "021", 15, "Coupler"),
        ("029", "032", 17, "Knee"),
        ("034", "032", 17, "Rear shin"),
        ("030", "029", 12, "Front shin"),
        ("031", "034", 14, "Foot"),
    ],
}
CLOSE = {
    "hm": [("leg1", "ski", 3)],
    "fb": [("027", "029", 12), ("036", "034", 16), ("030", "031", 13)],
}
COLORS = {
    "base": "#b6c5c7",
    "leg1": "#dcaa49",
    "leg2": "#266568",
    "ski": "#445362",
    "022": "#65848c",
    "021": "#da742f",
    "032": "#177376",
    "027": "#b6c5c7",
    "036": "#f4b94e",
    "029": "#22615d",
    "034": "#81b7b6",
    "030": "#d0a551",
    "031": "#404e59",
}


def vector(data):
    return " ".join(f"{v:.10g}" for v in data)


def tag(parent, element, **attrs):
    return ET.SubElement(
        parent,
        element,
        {
            k: vector(v) if isinstance(v, (list, tuple, np.ndarray)) else str(v)
            for k, v in attrs.items()
        },
    )


def emit(tree, file):
    ET.indent(tree)
    ET.ElementTree(tree).write(file, encoding="utf-8", xml_declaration=True)


def generate(robot, source, out, reference=None):
    assembly = json.loads((source / "assembly.json").read_text())
    geometry = json.loads((reference or source / "joints.json").read_text())
    rev = geometry["robot"]
    out.mkdir(parents=True, exist_ok=True)
    anchors = {j["id"]: np.array(j["origin"]) * 0.001 for j in geometry["joints"]}
    original = assembly.get("source") == "SolidWorks assembly"
    # The FB roll hubs face -X in the manufacturing datum. Rotate the entire
    # assembly about vertical once, preserving all servo IDs and positive angles.
    sign = -1 if robot == "fb" else 1
    frame = np.diag([sign, sign, 1, 1])
    anchors = {k: frame[:3, :3] @ v for k, v in anchors.items()}
    for foot in geometry["soles"]:
        foot["center"] = (frame[:3, :3] @ foot["center"]).tolist()
    soles = {foot["group"]: foot for foot in geometry["soles"]}
    rise = -geometry["soles"][0]["center"][2] * 0.001 + 0.0005
    groups = defaultdict(list)
    labels = defaultdict(list)
    for part in assembly["parts"]:
        m = trimesh.load_mesh(source / part["stl"])
        m.apply_transform(frame @ part["transform"])
        # For the older registered FB kit, match the B side to the level A pose.
        if reference and robot == "fb" and part["group"].endswith("B"):
            continue
        m.apply_scale(0.001)
        groups[part["group"]].append((m, part["mass_g"] * 0.001))
        labels[part["group"]].append(part["id"])
    if reference and robot == "fb":
        for k in list(groups):
            if k.endswith("A"):
                labels[k[:-1] + "B"] = labels[k]
                groups[k[:-1] + "B"] = [
                    (m.copy().apply_transform(np.diag([1, -1, 1, 1])), w)
                    for m, w in groups[k]
                ]
    rname = "Hail Mary" if robot == "hm" else "Featherless Biped"
    profile = {
        "id": robot,
        "name": rname,
        "revision": rev,
        "units": "m, kg, s, rad",
        "bodies": [],
        "drives": [],
        "anchors": {k: v.tolist() for k, v in anchors.items()},
        "gaits": presets(robot, rev),
        "parameters": parameters(robot),
        "closures": [],
        "soles": list(soles),
        "source": assembly.get(
            "source", "registered reference" if reference else "parametric assembly"
        ),
        "forwardSign": sign,
    }
    uri = ET.Element("robot", name=rev)
    tag(
        tag(uri, "mujoco"),
        "compiler",
        discardvisual="false",
        strippath="false",
        fusestatic="false",
    )
    mj = ET.Element("mujoco", model=rev)
    tag(mj, "compiler", angle="radian", inertiafromgeom="false")
    tag(
        mj,
        "option",
        timestep=0.002,
        integrator="implicitfast",
        iterations=35,
        tolerance=1e-9,
        cone="elliptic",
    )
    assets = tag(mj, "asset")
    world = tag(mj, "worldbody")
    tag(world, "light", pos=[0, -1, 2], dir=[0, 1, -2])
    tag(
        world,
        "geom",
        type="plane",
        name="floor",
        size=[0, 0, 0.1],
        friction=[0.85, 0.003, 0.0001],
        contype=1,
        conaffinity=2,
        rgba=[0.83, 0.86, 0.89, 1],
    )
    equal = tag(mj, "equality")
    act = tag(mj, "actuator")
    origins = {"base": np.zeros(3)}
    parents = {None: world}

    def body(short, side, parent, j, label):
        name = short + side
        color = COLORS[short]
        rgba = [int(color[k : k + 2], 16) / 255 for k in (1, 3, 5)] + [1.0]
        origin = origins[name] = anchors[side + str(j)] if j else np.zeros(3)
        xyz = origin - origins[parent] if parent else np.array([0, 0, rise])
        node = parents[name] = tag(parents[parent], "body", name=name, pos=xyz)
        link = tag(uri, "link", name=name)
        loc = origin + [0, 0, rise]
        info = {
            "name": name,
            "label": label,
            "side": (
                {"A": "right", "B": "left", "": "center"}
                if sign == 1
                else {"A": "left", "B": "right", "": "center"}
            )[side],
            "parent": parent,
            "mesh": name + ".stl",
            "color": color,
            "pose": [*loc, 1.0, 0.0, 0.0, 0.0],
        }
        if j:
            axis = [sign, 0, 0] if j == 19 else [0, sign, 0]
            driven = j in ([2] if robot == "hm" else [3, 4, 19])
            limit = math.radians(
                (26 if robot == "hm" else (8 if j == 19 else 8.5)) if driven else 130
            )
            id = side + str(j)
            info["joint"] = {
                "anchor": list(loc),
                "axis": axis,
                "driven": driven,
                "id": id,
            }
            tag(
                node,
                "joint",
                name="q_" + name,
                type="hinge",
                axis=axis,
                limited="true",
                range=[-limit, limit],
                damping=0.018 if driven else 0.001,
                armature=0.00004 if driven else 0.000001,
            )
            hinge = tag(uri, "joint", name="q_" + name, type="revolute")
            tag(hinge, "parent", link=parent)
            tag(hinge, "child", link=name)
            tag(hinge, "origin", xyz=xyz)
            tag(hinge, "axis", xyz=axis)
            tag(
                hinge,
                "limit",
                lower=-limit,
                upper=limit,
                velocity=5.5 if driven else 30,
                effort=1.45 if driven else 0,
            )
            if driven:
                profile["drives"].append(
                    {
                        "name": id,
                        "label": info["side"].title() + " " + label.lower(),
                        "body": name,
                        "min": -limit,
                        "max": limit,
                    }
                )
                tag(
                    act,
                    "position",
                    name=id,
                    joint="q_" + name,
                    kp=26,
                    kv=0.32,
                    ctrlrange=[-limit, limit],
                    forcerange=[-1.45, 1.45],
                )
        else:
            tag(node, "freejoint", name="floating")
        pieces = groups.pop(name)
        if not pieces:
            raise ValueError(name + " has no mesh")
        total = sum(w for _, w in pieces)
        if total <= 0:
            raise ValueError("Nonpositive mass " + name)
        com = np.zeros(3)
        I = np.zeros((3, 3))
        for m, w in pieces:
            m.apply_translation(-origin)
            if m.volume < 0:
                m.invert()
            p = m.center_mass if m.is_volume else m.bounding_box.centroid
            com += w * p
            shape = m if m.is_volume else m.bounding_box
            I += shape.moment_inertia * w / shape.volume + w * (
                np.eye(3) * (p @ p) - np.outer(p, p)
            )
        com /= total
        I -= total * (np.eye(3) * (com @ com) - np.outer(com, com))
        ev = np.linalg.eigvalsh(I)
        if ev.min() <= 0 or ev[0] + ev[1] < ev[2] - 1e-11:
            raise ValueError("Invalid inertia " + name)
        inertias = [*I.diagonal(), I[0, 1], I[0, 2], I[1, 2]]
        info.update(mass=total, com=list(com), inertia=inertias)
        tag(node, "inertial", pos=com, mass=total, fullinertia=inertias)
        inertia = tag(link, "inertial")
        tag(inertia, "mass", value=total)
        tag(inertia, "origin", xyz=com)
        tag(
            inertia,
            "inertia",
            **dict(zip(["ixx", "iyy", "izz", "ixy", "ixz", "iyz"], inertias)),
        )
        palette = {
            "le-potato": "#315449",
            "pololu": "#306c47",
            "ubec": "#3f4c52",
            "battery": "#344153",
            "motor-switch": "#c1462b",
            "buslinker": "#186577",
            "servo": "#353e4b",
            "joint": "#899296",
            "riser": "#697580",
            "sbc": "#b49254",
            "flight-deck": "#adbebd",
        }
        palette.update(assembly.get("colors", {}))
        groups_info = []
        visuals = []
        start = 0
        for (m, w), partid in zip(pieces, labels[name]):
            # Decimate each component independently so small fasteners and
            # rectangular envelopes survive in assemblies with intricate parts.
            if not original and len(m.faces) > 5500:
                m = m.simplify_quadric_decimation(face_count=5500)
            tone = palette.get(partid, palette.get(partid.split("-")[0], color))
            groups_info.append(
                {
                    "start": start,
                    "count": len(m.faces) * 3,
                    "label": partid,
                    "color": tone,
                }
            )
            start += len(m.faces) * 3
            visuals.append(m)
        info["materials"] = groups_info
        mesh = trimesh.util.concatenate(visuals)
        mesh.export(out / info["mesh"])
        tag(assets, "mesh", name="visual_" + name, file=info["mesh"])
        tag(
            node,
            "geom",
            name="v_" + name,
            type="mesh",
            mesh="visual_" + name,
            rgba=rgba,
            contype=0,
            conaffinity=0,
            group=2,
        )
        visual = tag(link, "visual")
        tag(tag(visual, "geometry"), "mesh", filename=info["mesh"])
        tag(tag(visual, "material", name="finish_" + name), "color", rgba=rgba)
        # Separate collision and rendering geometry. Link boxes contact the terrain,
        # while internal clearances are screened against the assembled solid model.
        cen = mesh.bounds.mean(0)
        dims = mesh.extents * 0.82
        if name in soles:
            foot = soles[name]
            dims = np.array([*foot["size"], 6.0]) * 0.001
            cen = np.array(foot["center"]) * 0.001 - origin + [0, 0, 0.003]
        elif name != "base":
            dims *= 0.86
        if name in soles:
            info["sole"] = {"center": list(cen - [0, 0, 0.003]), "size": list(dims[:2])}
        tag(
            node,
            "geom",
            name="c_" + name,
            type="box",
            pos=cen,
            size=dims / 2,
            rgba=[0, 0, 0, 0],
            group=3,
            contype=2,
            conaffinity=1,
            friction=[0.85, 0.002, 0.0001],
            solref=[0.006, 1],
            solimp=[0.95, 0.99, 0.001],
        )
        col = tag(link, "collision")
        tag(col, "origin", xyz=cen)
        tag(tag(col, "geometry"), "box", size=dims)
        profile["bodies"].append(info)

    body("base", "", None, 0, "Chassis")
    for s in "AB":
        for short, parent, j, label in LINKS[robot]:
            body(short, s, parent if parent == "base" else parent + s, j, label)
        for a, b, j in CLOSE[robot]:
            point = anchors[s + str(j)]
            tag(
                equal,
                "connect",
                body1=a + s,
                body2=b + s,
                anchor=point - origins[a + s],
                solref=[0.004, 1],
                solimp=[0.998, 0.999, 0.001],
            )
            profile["closures"].append(
                {
                    "a": a + s,
                    "b": b + s,
                    "pointA": list(point - origins[a + s]),
                    "pointB": list(point - origins[b + s]),
                    "id": s + str(j),
                }
            )
    if groups:
        raise ValueError("Unassigned groups " + str(list(groups)))
    emit(mj, out / "scene.xml")
    emit(uri, out / "robot.urdf")
    controllers = out / "controllers.json"
    if controllers.exists():
        release = json.loads(controllers.read_text())
        if (
            release["model"]
            == hashlib.sha256((out / "scene.xml").read_bytes()).hexdigest()
        ):
            if release["steering"]["kind"] != "turn":
                raise ValueError("A steering release requires a pivot controller")
            profile.update(gaits=release["gaits"], steering=release["steering"])
        else:
            print("Model changed. Using untrained controllers until revalidation.")
    (out / "profile.json").write_text(
        json.dumps(profile, indent=2, allow_nan=False) + "\n"
    )
    print(
        out,
        len(profile["bodies"]),
        "links",
        round(sum(b["mass"] for b in profile["bodies"]), 3),
        "kg",
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("assembly", type=Path)
    parser.add_argument("slug", choices=["hm", "fb"])
    parser.add_argument("--reference", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    generate(
        args.slug,
        args.assembly,
        args.output or ROOT / "robots" / args.slug,
        args.reference,
    )
