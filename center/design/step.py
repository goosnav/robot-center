"""Export the exact resting pose as a coloured XCAF assembly of analytic solids."""

from io import BytesIO
from math import sqrt
from threading import Lock

from OCP.BRepBuilderAPI import (
    BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakeWire,
)
from OCP.BRepPrimAPI import (
    BRepPrimAPI_MakeBox,
    BRepPrimAPI_MakeCylinder,
    BRepPrimAPI_MakeRevol,
    BRepPrimAPI_MakeSphere,
)
from OCP.GC import GC_MakeArcOfCircle
from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt, gp_Quaternion, gp_Trsf, gp_Vec
from OCP.IFSelect import IFSelect_RetDone
from OCP.Interface import Interface_Static
from OCP.Quantity import Quantity_Color, Quantity_TOC_RGB
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFDoc import XCAFDoc_ColorGen, XCAFDoc_DocumentTool

# OpenCascade's STEP unit setting is process-global.
_WRITER = Lock()


def _capsule(r, h):
    """Revolve a meridian through two circular arcs. h excludes the hemispheres."""
    if h == 0:
        return BRepPrimAPI_MakeSphere(r).Shape()
    bottom, top = gp_Pnt(0, 0, -h - r), gp_Pnt(0, 0, h + r)
    a, b = gp_Pnt(r, 0, -h), gp_Pnt(r, 0, h)
    d = r / sqrt(2)
    wire = BRepBuilderAPI_MakeWire()
    wire.Add(
        BRepBuilderAPI_MakeEdge(
            GC_MakeArcOfCircle(bottom, gp_Pnt(d, 0, -h - d), a).Value()
        ).Edge()
    )
    wire.Add(BRepBuilderAPI_MakeEdge(a, b).Edge())
    wire.Add(
        BRepBuilderAPI_MakeEdge(
            GC_MakeArcOfCircle(b, gp_Pnt(d, 0, h + d), top).Value()
        ).Edge()
    )
    wire.Add(BRepBuilderAPI_MakeEdge(top, bottom).Edge())
    face = BRepBuilderAPI_MakeFace(wire.Wire()).Face()
    return BRepPrimAPI_MakeRevol(face, gp_Ax1(gp_Pnt(), gp_Dir(0, 0, 1))).Shape()


def _shape(geom):
    x, y, z = [v * 1000 for v in geom["size"]]
    match geom["type"]:
        case "box":
            return BRepPrimAPI_MakeBox(gp_Pnt(-x, -y, -z), 2 * x, 2 * y, 2 * z).Shape()
        case "cylinder":
            return BRepPrimAPI_MakeCylinder(
                gp_Ax2(gp_Pnt(0, 0, -y), gp_Dir(0, 0, 1)), x, 2 * y
            ).Shape()
        case "sphere":
            return BRepPrimAPI_MakeSphere(x).Shape()
        case "capsule":
            return _capsule(x, y)
        case _:
            raise ValueError(f"Unsupported STEP geometry {geom['type']}")


def _location(pose):
    x, y, z, w, qx, qy, qz = pose
    tr = gp_Trsf()
    tr.SetRotation(gp_Quaternion(qx, qy, qz, w))
    tr.SetTranslationPart(gp_Vec(1000 * x, 1000 * y, 1000 * z))
    return TopLoc_Location(tr)


def _name(label, text):
    TDataStd_Name.Set_s(label, TCollection_ExtendedString(text, True))


def _document(view):
    doc = TDocStd_Document(TCollection_ExtendedString("BinXCAF"))
    XCAFDoc_DocumentTool.SetLengthUnit_s(doc, 0.001)
    shapes = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    colors = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    root = shapes.NewShape()
    _name(root, view["spec"]["name"])
    bodies = {}
    for g, p in zip(view["geoms"], view["frames"][0]["poses"], strict=True):
        body = g["body"]
        if (
            body in ("world", "payload")
            or g["name"] == "load"
            or g["name"].endswith("_payload")
        ):
            continue
        if body not in bodies:
            group = shapes.NewShape()
            _name(group, body)
            _name(shapes.AddComponent(root, group, TopLoc_Location()), body)
            bodies[body] = group
        solid = shapes.AddShape(_shape(g), False)
        _name(solid, g["name"])
        colors.SetColor(
            solid, Quantity_Color(*g["color"][:3], Quantity_TOC_RGB), XCAFDoc_ColorGen
        )
        _name(shapes.AddComponent(bodies[body], solid, _location(p)), g["name"])
    if not bodies:
        raise ValueError("No robot solids in the selected pose")
    shapes.UpdateAssemblies()
    return doc


def assembly(view: dict) -> bytes:
    """MuJoCo metres → OCC millimetres → requested STEP length unit."""
    with _WRITER:
        writer = STEPCAFControl_Writer()
        setting = "write.step.unit"
        original = Interface_Static.CVal_s(setting)
        units = "INCH" if view["spec"]["units"] == "in" else "MM"
        try:
            if not Interface_Static.SetCVal_s(setting, units):
                raise ValueError("STEP writer does not support this unit")
            doc = _document(view)
            data = BytesIO()
            if not writer.Transfer(doc) or writer.WriteStream(data) != IFSelect_RetDone:
                raise RuntimeError("OpenCascade failed to export the STEP assembly")
            return data.getvalue()
        finally:
            Interface_Static.SetCVal_s(setting, original)
