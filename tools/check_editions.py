"""Run fixed controller releases on the same held-out seeds across editions."""

import argparse
import csv
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from center.gait import presets
from center.jobs import model_hash
from center.sim import DEFAULT_WORLD, MODEL_KEYS, profile
from tools.evaluate_steps import assess
from tools.select import stats, trialset

ROOT = Path("evidence")


def checks(key, pool):
    seed = 931200 if key == "fb-original" else 927000
    p = profile(key)
    out = ROOT / (key + ".json")
    release = json.loads(out.read_text())["controllers"] if out.exists() else {}
    cases = [g for g in p["gaits"] if g["kind"] != "rock"]
    cases.append({**presets(p["id"], p["revision"])[0], "name": "Initial controller"})
    if key in ("hm", "fb"):
        stage = json.loads((ROOT / f"trial2/{key}-3-221.json").read_text())["trials"]
        cases.extend({**stage[m]["best"], "name": m} for m in ["cma", "ppo"])
    jobs = []
    for g in cases:
        commands = {"turn": ["left", "right"], "jump": ["push-off"]}.get(
            g["kind"], ["forward", "reverse"]
        )
        if g["name"] in ("Initial controller", "cma", "ppo"):
            commands = ["forward"]
        jobs.extend((key, g["name"], g, cmd, seed, 30, 6.0) for cmd in commands)
    summary = {}
    rows = []
    for job, group in zip(jobs, pool.map(trialset, jobs)):
        result = stats(group)
        summary.setdefault(job[1], {})[job[3]] = result
        rows.extend(group)
        print(
            key,
            job[1],
            job[3],
            result["passed"],
            result["falls"],
            round(result["speed"], 4),
            round(result["turn"], 2),
            flush=True,
        )
    if key.endswith("-original"):
        release = json.loads((ROOT / "originals/release.json").read_text())[key]
    data = {
        "model": model_hash(key),
        "world": DEFAULT_WORLD,
        "seconds": 6,
        "seed": seed,
        "controllers": release,
        "summary": summary,
    }
    out.write_text(json.dumps(data, indent=2) + "\n")
    tabulate(out.with_suffix(".csv"), rows)


def tabulate(file, rows):
    with file.open("w") as fp:
        writer = csv.DictWriter(fp, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def support(pool):
    jobs = []
    report = {"seconds": 6, "source": "examples/fb/alternating.json"}
    for key in MODEL_KEYS:
        cases = [profile(key)["gaits"][0]]
        if key == "fb":
            cases.append(json.loads(Path(report["source"]).read_text())["gait"])
        for g in cases:
            jobs.extend((key, g["name"], g, 30, 438200, d) for d in (1, -1))
    rows = []
    for job, (group, summary) in zip(jobs, pool.map(assess, jobs)):
        report.setdefault(job[0], {}).setdefault(job[1], {})[
            "forward" if job[-1] == 1 else "reverse"
        ] = summary
        rows.extend(group)
    (ROOT / "support.json").write_text(json.dumps(report, indent=2) + "\n")
    tabulate(ROOT / "support.csv", rows)


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("key", nargs="+", choices=(*MODEL_KEYS, "support"))
    args = cli.parse_args()
    with ProcessPoolExecutor(4) as pool:
        for key in args.key:
            if key == "support":
                support(pool)
            else:
                checks(key, pool)
