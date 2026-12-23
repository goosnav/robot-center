"""Local Engineering records, available only from a linked station."""

import csv
import os
from pathlib import Path

from .sim import ROOT, profile


def project_dirs(robot):
    p = profile(robot)
    project = "hm" if p["id"] == "hm" else "fb-v12"
    if "ROBOT_ENGINEERING" in os.environ:
        projects = Path(os.environ["ROBOT_ENGINEERING"])
    elif ROOT.parent.name == "apps":
        parent = ROOT.parents[1]
        if (parent / "walking-robots").is_dir():
            # Standalone exports carry only their own purchasing data.
            wanted = "hm-v3" if p["id"] == "hm" else "fb-v13"
            return (
                parent if (parent / "revisions" / wanted).is_dir() else None
            ), parent / "walking-robots"
        projects = parent.parent
    else:
        return None, None
    return projects / project, projects / "walking-robots"


def inventory(robot):
    folder, _ = project_dirs(robot)
    if folder is None:
        return None
    if robot.endswith("-original"):
        path = folder / "legacy-BOM.csv"
    else:
        path = folder / "revisions" / profile(robot)["revision"] / "BOM.csv"
    return (
        path
        if path.is_file() and path.resolve().is_relative_to(folder.resolve())
        else None
    )


def manifest(robot):
    path = inventory(robot)
    if path is None:
        return {"rows": []}
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return {"rows": list(csv.DictReader(stream))}


def label(path):
    if path.parent.name == "electronics":
        return "Shared electronics · " + path.name
    if path.name == "BOM.csv":
        return "Complete robot · BOM.csv"
    if path.name == "README.md":
        return "Assembly guide · README.md"
    return path.name
