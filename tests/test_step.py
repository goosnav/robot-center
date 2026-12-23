"""Validate the generated file in a second OCCT transfer, using SI ground truth."""

from io import BytesIO
from math import pi

import numpy as np
import pytest
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from scipy.spatial.transform import Rotation

from center.design.engine import trial
from center.design.step import assembly


def dimensions(geom, pose):
    r, h, d = geom["size"]
    matrix = Rotation.from_quat(pose[3:], scalar_first=True).as_matrix()
    axis = matrix[:, 2]
    match geom["type"]:
        case "capsule":
            return r + np.abs(axis) * h, pi * r**2 * (2 * h + 4 * r / 3)
        case "sphere":
            return np.full(3, r), 4 * pi * r**3 / 3
        case "box":
            return np.abs(matrix) @ geom["size"], 8 * r * h * d
        case "cylinder":
            return np.abs(axis) * h + np.sqrt(
                np.maximum(0, 1 - axis**2)
            ) * r, 2 * pi * r * r * h
        case _:
            pytest.fail(geom["type"])


@pytest.mark.parametrize("units", ["in", "mm"])
@pytest.mark.parametrize(
    "spec",
    [
        {"payload": 0.1},
        {
            "name": "Transport",
            "base": "wheels",
            "arms": 2,
            "motors": 8,
            "task": "carry",
            "payload": 0.08,
            "length": 0.19,
            "width": 0.145,
            "armType": "scara",
        },
    ],
)
def test_step_roundtrip(spec, units):
    view = trial(spec | {"units": units, "duration": 0.5}, record=True)
    data = assembly(view)
    assert (b"INCH" in data) == (units == "in")
    assert b"COLOUR_RGB" in data
    expected = []
    for g, p in zip(view["geoms"], view["frames"][0]["poses"], strict=True):
        if g["body"] in ("world", "payload") or g["name"] == "load":
            assert ("PRODUCT('" + g["name"] + "'").encode() not in data
            continue
        assert ("PRODUCT('" + g["name"] + "'").encode() in data
        radii, volume = dimensions(g, p)
        expected.append((p[:3] - radii, p[:3] + radii, volume))
    reader = STEPControl_Reader()
    assert reader.ReadStream("concept.step", BytesIO(data)) == IFSelect_RetDone
    assert reader.TransferRoots() == 1
    shape = reader.OneShape()
    explorer = TopExp_Explorer(shape, TopAbs_SOLID)
    count = 0
    while explorer.More():
        assert BRepCheck_Analyzer(explorer.Current()).IsValid()
        count += 1
        explorer.Next()
    assert count == len(expected)
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, props)
    assert props.Mass() / 1e9 == pytest.approx(sum(v for _, _, v in expected), rel=1e-7)
    bounds = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, bounds, False, False)
    low, high, _ = zip(*expected, strict=True)
    actual = np.asarray(bounds.Get()) / 1000
    assert actual[:3] == pytest.approx(np.min(low, axis=0), abs=1e-7)
    assert actual[3:] == pytest.approx(np.max(high, axis=0), abs=1e-7)
