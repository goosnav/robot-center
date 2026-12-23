"""Tool library, sizing and portable artifacts from an isolated local instance."""

from io import BytesIO
from json import loads
from math import pi
from zipfile import ZipFile

import mujoco as mj
import pytest
from fastapi.testclient import TestClient
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_Reader

from center.api import create_app
from center.design.effector import PRESETS, fingers


@pytest.fixture
def client(tmp_path):
    with TestClient(create_app(tmp_path)) as c:
        yield c


def test_library_retains_independent_versions(tmp_path):
    path = "/api/effectors"
    with TestClient(create_app(tmp_path)) as c:
        assert c.get(path).json()["saved"] == []
        original = {"kind": "radial", "name": "Round parts"}
        first = c.post(path + "/save", json=original).json()
        edited = c.post(path + "/save", json=original | {"pad": 0.011}).json()
        assert first["id"] != edited["id"]
        assert first["spec"]["units"] == "in" and first["spec"]["pad"] != 0.011
        assert c.post(path + "/save", json=original).json() == first
    with TestClient(create_app(tmp_path)) as c:
        saved = c.get(path).json()["saved"]
        assert len(saved) == 2 and first in saved and edited in saved
        assert c.get("/api/designs").json()["designs"] == []


def test_invalid_tools_rejected_before_save_or_trial(client):
    for raw in [
        {"version": True},
        {"kind": "other"},
        {"opening": 0.03},
        {"friction": 0},
        {"seal": 2},
        {"name": " "},
        {"extra": 1},
        {"pad": 0.044},
        {"torque": True},
    ]:
        assert client.post("/api/effectors/save", json=raw).status_code == 422
    for raw in [{"kind": "vacuum"}, {"kind": "radial", "object": "box"}]:
        assert client.post("/api/effectors/test", json=raw).status_code == 422
    assert not client.get("/api/effectors").json()["saved"]


@pytest.mark.parametrize("kind", PRESETS)
def test_sizing_keeps_service_limits_and_load(client, kind):
    e = PRESETS[kind] | {
        "mass": 0.08,
        "friction": 0.47,
        "torque": 0.14,
        "vacuum": 37000,
    }
    r = client.post("/api/effectors/preview", json=e).json()["report"]
    assert r["demand"] == pytest.approx(0.08 * 11.81 * 2)
    axial = (
        0.14 * 0.7 * 0.47 / 0.008 if fingers(e) else 37000 * pi * 0.025**2 / 4 * 0.65
    )
    assert r["hold"] == pytest.approx(axial)
    assert sum(row["kg"] for row in r["bom"]) == pytest.approx(r["kg"])
    assert all(row["kg"] >= 0 for row in r["bom"])

    sized = client.post("/api/effectors/size", json=e).json()
    assert sized["tried"] >= sized["feasible"] > 0 and sized["options"]
    geometry = (
        {"opening", "stroke", "finger", "thickness", "pad", "pinion"}
        if fingers(e)
        else {"cup"}
    )
    for opt in sized["options"]:
        if fingers(e):
            assert len(opt["runs"]) == 3
            assert opt["passed"] == sum(x["success"] for x in opt["runs"])
            assert opt["runs"][0]["jawWork"] > 0
        else:
            assert "runs" not in opt
        assert not opt["report"]["violations"]
        for key in e.keys() - geometry:
            assert opt["spec"][key] == e[key]
    impossible = e | {"mass": 5, "friction": 0.03, "torque": 0.005, "vacuum": 1000}
    assert not client.post("/api/effectors/size", json=impossible).json()["options"]
    assert client.post("/api/effectors/preview", json=impossible).json()["report"][
        "violations"
    ]


@pytest.mark.parametrize("kind", PRESETS)
def test_tool_bundle_reopens_without_robot(client, kind):
    spec = PRESETS[kind] | {"units": "mm" if kind == "radial" else "in"}
    response = client.post("/api/effectors/export", json=spec)
    assert response.status_code == 200
    with ZipFile(BytesIO(response.content)) as z:
        assert z.testzip() is None
        saved = loads(z.read("effector.json"))
        preview = client.post("/api/effectors/preview", json=saved).json()
        assert saved == preview["spec"] == spec
        assert preview["report"] == loads(z.read("report.json"))
        assert len(preview["frames"]) == (2 if fingers(spec) else 1)
        model = mj.MjModel.from_xml_string(z.read("scene.xml").decode())
        tree = mj.MjModel.from_xml_string(z.read("tool.urdf").decode())
        assert tree.njnt == model.njnt == fingers(spec)
        assert len(loads(z.read("constraints.json"))["equality"]) == model.neq
        step = z.read("tool.step")
        assert (b"INCH" in step) == (spec["units"] == "in")
        reader = STEPControl_Reader()
        assert reader.ReadStream("tool.step", BytesIO(step)) == IFSelect_RetDone
        assert reader.TransferRoots() == 1
        if fingers(spec):
            assert loads(z.read("trial.json"))["contacts"] == fingers(spec)
        else:
            assert "trial.json" not in z.namelist()


def test_robot_bundle_includes_effort_units(client):
    e = PRESETS["parallel"] | {"torque": 0.18, "efficiency": 0.6, "pinion": 0.01}
    arm = {
        "base": "fixed",
        "armType": "serial",
        "arms": 1,
        "armMotors": 5,
        "task": "reach",
        "effector": e,
    }
    response = client.post("/api/designs/export", json=arm)
    assert response.status_code == 200
    with ZipFile(BytesIO(response.content)) as z:
        assert (
            loads(z.read("design.json"))["effector"]
            == loads(z.read("effector.json"))
            == e
        )
        assert loads(z.read("effector-report.json"))["normal"] == pytest.approx(10.8)
        model = mj.MjModel.from_xml_string(z.read("scene.xml").decode())
        control = loads(z.read("controller.json"))
        assert len(control["channels"]) == model.nu == 6
        drive = control["channels"][model.actuator("arm0_tool_drive").id]
        assert (drive["unit"], drive["jointUnit"], drive["mode"]) == (
            "N·m",
            "m",
            "motor",
        )
        assert drive["shaftRadiansPerJointUnit"] == 100
        assert (
            drive["torqueRangeNm"]
            == drive["commandRange"]
            == pytest.approx([-0.108, 0.108])
        )


def test_sensitive_part_and_wrist_moment(client):
    path = "/api/effectors/"
    e = {"maxClamp": 15}
    r = client.post(path + "preview", json=e).json()["report"]
    assert any("Clamp" in v for v in r["violations"])
    assert r["wristMoment"] == pytest.approx(
        9.81 * (r["kg"] * r["toolCenter"] + 0.05 * r["tcp"])
    )
    t = client.post(path + "test", json=e).json()
    assert not t["success"] and t["cycleClamp"] > 15 and "clamp" in t["reason"]
    options = client.post(path + "size", json=e).json()["options"]
    assert options and all(o["report"]["normal"] <= 15 for o in options)
    assert options[0]["passed"] == 3
