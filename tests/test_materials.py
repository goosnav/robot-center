"""A public station includes no private CAD, order rows or assembly documents."""

from fastapi.testclient import TestClient

from center import materials
from center.api import create_app


def test_split_materials(tmp_path, monkeypatch):
    monkeypatch.setenv("ROBOT_ENGINEERING", str(tmp_path))
    project = tmp_path / "fb-v12"
    revision = project / "revisions" / "fb-v13"
    revision.mkdir(parents=True)
    shared = tmp_path / "walking-robots" / "electronics"
    shared.mkdir(parents=True)
    (revision / "BOM.csv").write_text('Item,Need\n"Drive, left",3\n')
    (project / "legacy-BOM.csv").write_text("Part,Quantity\nCase,6\n")
    (shared / "BOM.csv").write_text("Item,Need\nFuse,1\n")
    with TestClient(create_app(tmp_path / "station")) as c:
        assert c.get("/api/materials/fb-original").json()["rows"] == [
            {"Part": "Case", "Quantity": "6"}
        ]
        assert c.get("/api/materials/fb").json()["rows"] == [
            {"Item": "Drive, left", "Need": "3"}
        ]
        assert (
            c.get("/api/materials/fb/csv").content
            == (revision / "BOM.csv").read_bytes()
        )
        assert c.get("/api/materials/hm").json()["rows"] == []
        listing = c.get("/api/build/fb").json()["files"]
        assert len({f["label"] for f in listing}) == 2
        assert (
            len({c.get(f["url"]).headers["content-disposition"] for f in listing}) == 2
        )
        assert c.get("/api/materials/missing/csv").status_code == 422


def test_standalone_inventory_isolation(monkeypatch, tmp_path):
    monkeypatch.delenv("ROBOT_ENGINEERING", raising=False)
    project = tmp_path / "my private robot"
    monkeypatch.setattr(materials, "ROOT", project / "apps" / "robot-center")
    (project / "walking-robots").mkdir(parents=True)
    (project / "revisions" / "hm-v3").mkdir(parents=True)
    path = project / "legacy-BOM.csv"
    path.write_text("Part,Quantity\nSki,2\n")
    assert materials.inventory("hm-original") == path
    assert materials.inventory("fb-original") is None
    assert materials.inventory("fb") is None
    monkeypatch.setattr(materials, "ROOT", tmp_path / "robot-center")
    assert materials.inventory("hm-original") is None
