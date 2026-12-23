"""Loopback-only routes for designs. No study can request a hardware lease or SSH."""

import hashlib
import json
import re
from pathlib import Path

from fastapi import APIRouter, Query
from fastapi.responses import Response

from ..jobs import read, write
from .analysis import AnalysisRequest, analyze
from .engine import preview, trial
from .spec import CATALOG, DEFAULTS, validate
from .starts import ALL_STARTS
from .stride import phase
from .workspace import WorkspaceRequest, workspace


def with_schedule(model):
    s = model["spec"]
    if (
        s["base"] == "walker"
        and s["linkage"] in ("rrr", "fivebar", "spider", "morph")
        and s["task"] != "jump"
    ):
        model["phases"] = [phase(s, i) for i in range(s["legs"])]
    return model


def install(app):
    api = APIRouter(prefix="/api")

    def home():
        return app.state.store.root / "designer"

    from .effector_api import tools

    api.include_router(tools(lambda: home() / "effectors"))

    @api.get("/designs")
    def library():
        saved = sorted(
            (home() / "designs").glob("*.json"),
            key=lambda f: f.stat().st_mtime,
            reverse=True,
        )
        examples = read(
            Path(__file__).resolve().parents[2] / "evidence" / "joint-search.json", {}
        )
        return {
            "examples": [
                {
                    "spec": study["winner"]["spec"],
                    "profiles": study["winner"]["profiles"],
                }
                for study in examples.get("studies", [])
            ],
            "defaults": DEFAULTS,
            "starts": ALL_STARTS,
            "catalog": CATALOG,
            "designs": [read(f) for f in saved],
            "studies": app.state.studies.list(),
        }

    @api.post("/designs/layouts")
    def feasible_layouts(body: dict):
        from .search import layouts

        mode = body.get("discovery", "discover")
        if mode not in ("families", "both", "novel", "discover", "invent", "scratch"):
            raise ValueError("Unknown search mode")
        return layouts(validate(body.get("spec")), mode)

    @api.post("/designs/preview")
    def show(body: dict):
        return with_schedule(preview(body))

    @api.post("/designs/workspace")
    def map_arm(body: WorkspaceRequest):
        return workspace(body)

    @api.post("/designs/analysis")
    def analysis(body: AnalysisRequest):
        return analyze(body)

    @api.post("/designs/simulate")
    def simulate(body: dict, seed: int = Query(default=0, ge=0, le=2**32 - 1)):
        return with_schedule(trial(body, seed=seed, record=True))

    @api.post("/designs/save")
    def save(body: dict):
        spec = validate(body)
        key = hashlib.sha256(json.dumps(spec, sort_keys=True).encode()).hexdigest()[:16]
        value = {"id": key, "name": spec["name"], "spec": spec}
        write(home() / "designs" / f"{key}.json", value)
        return value

    @api.post("/designs/export")
    def export(body: dict):
        from .export import bundle

        spec = validate(body)
        name = re.sub("[^A-Za-z0-9_-]+", "-", spec["name"]).strip("-") or "concept"
        return Response(
            bundle(spec),
            media_type="application/zip",
            headers={"Content-Disposition": f'attachment; filename="{name}.zip"'},
        )

    @api.post("/studies")
    def study(body: dict):
        return app.state.studies.start(body)

    @api.get("/studies/{key}")
    def status(key: str):
        return app.state.studies.get(key)

    @api.post("/studies/{key}/{action}")
    def change(key: str, action: str, body: dict):
        return app.state.studies.change(key, action, body)

    app.include_router(api)
