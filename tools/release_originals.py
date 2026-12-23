"""Rebuild published gait lists for the saved mechanisms from fixed candidate IDs."""

import json
from pathlib import Path

from center.jobs import model_hash
from center.sim import ROBOTS, profile, validate_gait

ROOT = Path("evidence/originals")
SELECTION = {
    "hm-original": [
        ("Trail gait", "kit/Distance trial", "walk"),
        ("Quick stride trial", "hm-original-1602", "fast"),
        ("Policy stride", "kit/Policy stride", "walk"),
        ("Pivot", "hm-original-1607", "turn"),
        ("Fast pivot", "hm-original-1603", "turn"),
    ],
    "fb-original": [
        ("Trail gait", "steady", "walk"),
        ("Reciprocal stride", "reverse/fb-1825", "walk"),
        ("Short steps", "reverse/fb-1824", "walk"),
        ("Quick stride trial", "reverse/fb-1823", "fast"),
        ("Pivot", "support-1731", "turn"),
        ("Fast pivot", "support-1730", "turn"),
    ],
}


def publish(key):
    p = profile(key)
    kit = {g["name"]: g for g in profile(p["id"])["gaits"]}
    sources = {}
    gaits = []
    for label, origin, kind in SELECTION[key] + [
        ("Push-off experiment", "kit/Push-off experiment", "jump"),
        ("Rock in place", "kit/Rock in place", "rock"),
    ]:
        if origin.startswith("kit/"):
            g = kit[origin[4:]]
        else:
            data = json.loads((ROOT / (origin + ".json")).read_text())
            g = data["gait"] if "gait" in data else data["trials"]["cem"]["best"]
        sources[label] = origin
        gaits.append(
            validate_gait(
                p, {**g, "name": label, "kind": kind, "revision": p["revision"]}
            )
        )
    motion = {
        "gaits": gaits,
        "steering": next(g for g in gaits if g["name"] == "Pivot"),
    }
    for name, obj in [
        ("profile", {**p, **motion}),
        ("controllers", {"model": model_hash(key), **motion}),
    ]:
        (ROBOTS / key / (name + ".json")).write_text(
            json.dumps(obj, indent=2, allow_nan=False) + "\n"
        )
    return sources


if __name__ == "__main__":
    provenance = {key: publish(key) for key in SELECTION}
    (ROOT / "release.json").write_text(json.dumps(provenance, indent=2) + "\n")
