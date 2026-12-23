"""The estimated procurement list and dimensional stock list share one design."""

import csv
import io
import json
import zipfile

import pytest

from center.design.engine import preview, trial
from center.design.export import bundle

SERIAL = {
    "base": "fixed",
    "motors": 5,
    "arms": 1,
    "task": "reach",
    "armType": "serial",
    "payload": 0.04,
}
STEWART = {**SERIAL, "armType": "parallel", "motors": 6, "width": 0.15}
SPIDER = {"base": "walker", "legs": 6, "motors": 18, "linkage": "spider"}


@pytest.mark.parametrize(
    "spec",
    [
        {},
        SERIAL,
        STEWART,
        SPIDER,
        {"base": "wheels", "motors": 7, "arms": 1, "task": "reach", "armMotors": 5},
        {"base": "tracks", "belt": True},
        {"base": "tracks"},
        {
            "base": "wheels",
            "arms": 2,
            "motors": 8,
            "task": "carry",
            "payload": 0.08,
            "kit": "bearing",
        },
        {
            "base": "walker",
            "legs": 4,
            "linkage": "fivebar",
            "motors": 8,
            "power": "plug",
        },
    ],
)
def test_reports_reconcile_nominal_and_perturbed_simulation(spec):
    nominal = preview(spec)["report"]
    perturbed = trial({**spec, "duration": 0.5}, seed=73)["report"]
    for report in (nominal, perturbed):
        json.dumps(report, allow_nan=False)
        rows = report["bom"]
        assert sum(row["cost"] for row in rows) == pytest.approx(report["cost"])
        assert sum(row["kg"] for row in rows) == pytest.approx(report["mass"])
        assert all(
            row["note"] and row["qty"] > 0 and row["kg"] >= 0 and row["cost"] >= 0
            for row in rows
        )
        assert (
            sum(row["qty"] for row in rows if row["assembly"].endswith("drives"))
            == report["motors"]
        )
        assert all(min(r["dimensions"]) > 0 for r in report["fabrication"])
        assert not any(
            x in row["name"].lower()
            for row in report["fabrication"]
            for x in ("motor", "payload", "load", "power", "sbc", "housing")
        )
    assert nominal["fabrication"] == perturbed["fabrication"]
    assert nominal["cost"] == pytest.approx(perturbed["cost"])


def test_bills_respond_to_topology_and_components():
    spider = preview(SPIDER)["report"]
    assert [b["qty"] for b in spider["bom"] if b["assembly"] == "Leg drives"] == [
        6,
        6,
        6,
    ]
    assert (
        next(r for r in spider["fabrication"] if r["name"] == "Leg femur")["qty"] == 6
    )
    arm = preview(SERIAL)["report"]
    drives = [b["name"] for b in arm["bom"] if b["assembly"] == "Arm drives"]
    assert len(set(drives)) == 5 and any("roll" in n for n in drives)
    assert preview({**SERIAL, "overrides": {"motor": {"price": 28}}})["report"][
        "cost"
    ] == pytest.approx(arm["cost"] + 50)
    paired = preview({**STEWART, "arms": 2, "length": 0.27, "motors": 12})["report"]
    hardware = [b for b in paired["bom"] if b["assembly"] == "Arm hardware"]
    assert [b["qty"] for b in hardware] == [12, 12, 12]
    assert "16 mm" in hardware[0]["note"]
    assert "universal" in hardware[1]["name"] and "ball stud" in hardware[2]["name"]


@pytest.mark.parametrize(("units", "scale"), [("in", 1 / 0.0254), ("mm", 1000)])
def test_downloadable_bill_and_stock_list(units, scale):
    with zipfile.ZipFile(
        io.BytesIO(bundle({**SERIAL, "duration": 0.5, "units": units}))
    ) as z:
        report = json.loads(z.read("report.json"))["report"]
        assert b"arm0_payload" in z.read("scene.xml")
        assert b"arm0_payload" not in z.read("assembly.step")
        assert b"arm0_payload" not in z.read("dimensions.csv")
        rows = list(csv.DictReader(io.StringIO(z.read("parts.csv").decode())))
        assert len(rows) == 1 + len(report["bom"])
        assert float(rows[-1]["Total USD"]) == pytest.approx(report["cost"])
        assert all(row["Installation notes"] for row in rows)
        stock = list(csv.DictReader(io.StringIO(z.read("fabrication.csv").decode())))
        assert len(stock) == len(report["fabrication"])
        for actual, part in zip(stock, report["fabrication"], strict=True):
            assert int(actual["Qty"]) == part["qty"]
            assert [
                float(actual[f"Local {a} ({units})"]) for a in "XYZ"
            ] == pytest.approx([x * scale for x in part["dimensions"]], abs=1e-5)
