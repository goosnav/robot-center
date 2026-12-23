"""End-to-end local studies, validation accounting, dimensional and artifact contracts."""

import copy
import csv
import io
import json
import math
import subprocess
import sys
import threading
import time
import zipfile
from xml.etree import ElementTree as ET

import mujoco as mj
import networkx as nx
import numpy as np
import pytest
from fastapi.testclient import TestClient

from center.api import create_app
from center.design.engine import compile_design, preview, trial
from center.design.engineering import beam, electrical
from center.design.export import bundle
from center.design.graph import equivalent, graph, original
from center.design.search import advance, assess, confidence, finalize, population, rank
from center.design.spec import DEFAULTS, validate
from center.design.studies import Studies
from center.jobs import read, write


class Serial:
    """Deterministic in-process equivalent of the worker map."""

    _max_workers = 4
    map = staticmethod(map)


def study(**fields):
    return {
        "generation": 0,
        "state": {},
        "history": [],
        "spec": validate(fields),
        "tested": 0,
        "discovery": "novel",
        "learning": True,
        "workers": 4,
        "seed": 52,
    }


def test_units_do_not_change_dynamics_and_bom_conserves_mass():
    a = trial({})
    b = trial({"units": "mm"})
    assert a == b
    assert DEFAULTS["units"] == "in"
    for spec in [
        {},
        {"material": "al"},
        {"material": "steel"},
        {"power": "plug", "payload": 0.3},
    ]:
        t = trial(spec)
        r = t["report"]
        assert sum(row["kg"] for row in r["bom"]) == pytest.approx(r["mass"])
        assert sum(row["cost"] for row in r["bom"]) == pytest.approx(r["cost"])
        assert t["wh"] == pytest.approx(r["watts"] * 4 / 3600)
        assert r["ranges"]["mass"][0] < r["mass"] < r["ranges"]["mass"][1]
        assert (r["runtime"] is None) == (spec.get("power") == "plug")
    assert preview({"material": "al"})["report"]["section"] < a["report"]["section"]
    assert trial({"base": "wheels", "power": "plug", "distance": 1, "cable": 0.15})[
        "report"
    ]["violations"]


def test_cantilever_and_electrical_reference():
    r = beam(10, 0.10, {"modulus": 69000, "strength": 200}, 0.01)
    assert r["stress"] == pytest.approx(32 / math.pi)
    assert r["deflection"] == pytest.approx(0.000098416, rel=1e-4)
    s, _, _ = compile_design({})
    idle, coeff = electrical(s)
    assert idle == pytest.approx(3.6 + 0.65 + 2 * 0.09 * 7.4)
    assert coeff * s["torque"] ** 2 == pytest.approx(7.4 * (2.4 - 0.09))
    assert trial({"maxCost": 1.0})["report"]["violations"]
    assert any(
        "Length requires" in v and "in" in v
        for v in preview({"maxLength": 0.03})["report"]["violations"]
    )


def test_graph_relabel_and_duplicate_control():
    g = graph(compile_design({})[2])
    renamed = nx.relabel_nodes(g, {k: str(k) for k in g})
    assert equivalent(g, renamed)
    assert not equivalent(g, graph(compile_design({"linkage": "novel"})[2]))
    assert not original((0, 1, 2, 3, 4, 5, 6, 7))


def test_held_out_replay_and_resumable_synthesis():
    stop = threading.Event()
    run = study(locks=["length"], ranges={"crank": [0.018, 0.024]})
    advance(run, Serial, stop)
    one = json.loads(json.dumps(run, allow_nan=False))
    advance(run, Serial, stop)
    advance(one, Serial, stop)
    assert one == run
    # Exercise the reconstructed covariance, then a policy generation.
    resumed = json.loads(json.dumps(run, allow_nan=False))
    assert population(resumed)[0] == population(run)[0]
    advance(resumed, Serial, stop)
    assert resumed["tested"] == 25
    before = copy.deepcopy(resumed["state"])
    finalize(resumed, Serial, stop, math.inf)
    assert before == resumed["state"]
    c = resumed["candidates"][0]
    assert c["success"] > 0 and c["trials"] == 5 and not c["violations"]
    assert (
        c["spec"]["length"] == DEFAULTS["length"]
        and 0.018 <= c["spec"]["crank"] <= 0.024
    )
    assert c["spec"]["linkage"] == "novel" and original(tuple(c["spec"]["genes"]))
    assert c["wh"] == pytest.approx(
        sum(r["wh"] for r in c["outcomes"]) / sum(r["success"] for r in c["outcomes"])
    )
    for o in c["outcomes"]:
        assert o["seed"] not in (0, 153)
        check = trial(c["spec"], o["seed"], True)["result"]
        assert all(v == check[k] for k, v in o.items() if k != "seed")


def test_ranking_and_constraints():
    c = assess(({"id": "A", "spec": {"maxMass": 0.01}}, [0]))
    assert c["trials"] == 0 and c["violations"] and c["wh"] is None
    d = assess(({"id": "B", "spec": {"distance": 20}}, [0, 2]))
    assert d["score"] == 0 and d["wh"] is None
    e = assess(({"id": "C", "spec": {}}, [0, 2]))
    assert rank(e) < rank(d) < rank(c)
    assert rank(e) < rank(e | {"wh": e["wh"] + 0.1, "mass": 0.001})
    assert confidence(5, 5) == pytest.approx(0.5655085)
    assert confidence(50, 50) > confidence(5, 5)
    assert preview({"length": 0.04, "width": 0.04})["report"]["violations"]


@pytest.mark.parametrize(
    "spec",
    [
        {"linkage": "novel"},
        {"base": "tracks", "belt": True, "units": "mm"},
        {
            "base": "wheels",
            "arms": 2,
            "motors": 8,
            "task": "carry",
            "duration": 7,
            "width": 0.145,
            "height": 0.06,
            "length": 0.19,
        },
    ],
)
def test_artifacts_reopen_and_repeat(spec, tmp_path):
    with zipfile.ZipFile(io.BytesIO(bundle(spec))) as z:
        assert z.testzip() is None
        z.extractall(tmp_path)
        view = json.loads(z.read("replay.json"))
        sheet = z.read("kinematics.txt").decode()
        assert "Forward kinematics" in sheet and "Inverse kinematics" in sheet
        assert "kinematics.txt" in z.read("SHA256SUMS").decode()
        tree = mj.MjModel.from_xml_string(z.read("robot.urdf"))
        scene = mj.MjModel.from_xml_string(z.read("scene.xml"))
        assert tree.njnt == len(view["joints"])
        assert scene.neq == len(json.loads(z.read("constraints.json"))["equality"])
        assert scene.nu == view["spec"]["motors"]
        assert ET.fromstring(z.read("dimensions.svg")).tag.endswith("svg")
        unit = spec.get("units", "in")
        rows = list(csv.reader(io.StringIO(z.read("dimensions.csv").decode())))
        assert unit in rows[0][3]
        chassis = next(row for row in rows if row[1] == "chassis")
        assert float(chassis[3]) == pytest.approx(
            view["spec"]["length"] / (0.0254 if unit == "in" else 0.001), abs=0.0001
        )
        assert view["spec"] == json.loads(z.read("design.json"))
        assert view["result"]["success"]
        assert len(view["frames"]) > 50
        # Reopen the URDF tree with a fixed root and compare its real joint anchors at rest.
        d = mj.MjData(tree)
        mj.mj_forward(tree, d)
        base_z = scene.body("base").pos[2]
        for j in view["joints"]:
            i = tree.joint(j["name"]).id
            np.testing.assert_allclose(
                d.xanchor[i] + [0, 0, base_z], j["xyz"], atol=1e-8
            )
    subprocess.run([sys.executable, "replay.py", "--check"], cwd=tmp_path, check=True)


def test_api_offline_state_and_errors(tmp_path):
    with TestClient(create_app(tmp_path)) as c:
        assert c.get("/api/designs").json()["defaults"]["units"] == "in"
        for spec in [
            {"genes": [1]},
            {"motors": 22},
            {"units": "cm"},
            {"overrides": {"motor": {"V": 0}}},
            {"ranges": {"legs": [1, 7]}},
        ]:
            assert c.post("/api/designs/preview", json=spec).status_code == 422
        assert c.post("/api/designs/simulate?seed=-1", json={}).status_code == 422
        data = c.post("/api/designs/simulate?seed=88", json={}).json()
        assert data["result"]["conditions"]["seed"] == 88
        assert data["result"] == trial({}, 88, True)["result"]
        saved = c.post("/api/designs/save", json={"name": "Walker"}).json()
        assert c.post("/api/designs/save", json=saved["spec"]).json() == saved
        other = c.post(
            "/api/designs/save", json={**saved["spec"], "length": 0.2}
        ).json()
        assert other["id"] != saved["id"]
        assert (
            c.post("/api/studies", json={"spec": {}, "workers": 20}).status_code == 422
        )
        assert c.get("/api/studies/invalid").status_code == 422
    with TestClient(create_app(tmp_path)) as c:
        assert [d["id"] for d in c.get("/api/designs").json()["designs"]] == [
            other["id"],
            saved["id"],
        ]


def test_pause_recover_resume_cancel(tmp_path):
    store = Studies(tmp_path)
    r = store.start({"spec": {"base": "wheels"}, "workers": 2, "seconds": 30})
    key = r["id"]
    try:
        until = time.monotonic() + 15
        while not store.get(key)["generation"] and time.monotonic() < until:
            time.sleep(0.05)
        assert store.get(key)["generation"]
        saved = store.change(key, "pause", {})
        assert saved["status"] == "paused" and saved["tested"] > 0
    finally:
        store.close()
    path = tmp_path / (key + ".json")
    write(path, {**read(path), "status": "running"})
    recovered = Studies(tmp_path)
    try:
        assert recovered.get(key)["status"] == "paused"
        continued = recovered.change(key, "resume", {})
        assert continued["tested"] == saved["tested"]
        assert recovered.change(key, "cancel", {})["status"] == "cancelled"
        with pytest.raises(ValueError):
            recovered.change(key, "resume", {})
    finally:
        recovered.close()


@pytest.mark.parametrize(
    "spec", [{"base": "wheels"}, {"base": "tracks"}, {"base": "tracks", "belt": True}]
)
def test_ground_turn_uses_yaw_feedback(spec):
    outcome = trial(spec | {"task": "turn"}, 234)
    assert outcome["success"]
    assert 0.50 < outcome["heading"] < 0.75 and outcome["distance"] > 0.12


def test_extra_task_and_catalog_limits():
    baseline = trial({})
    assert not trial({"minSpeed": 1.0})["success"]
    assert trial({"minClearance": 0.2})["report"]["violations"]
    assert trial({"minMargin": 6})["report"]["section"] > baseline["report"]["section"]
    assert trial({"kit": "bearing"})["report"]["mass"] > baseline["report"]["mass"]
    assert trial({"overrides": {"kit": {"driverW": 5}}})["wh"] > baseline["wh"]
    assert trial({"obstacle": 0.2})["success"] is False
    assert trial(
        {"base": "fixed", "motors": 3, "arms": 1, "task": "reach", "policy": [0.01] * 6}
    )["success"]
