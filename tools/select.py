"""Select on a validation set, then report results on separate terrain seeds."""

import argparse
import csv
import hashlib
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from center.gait import presets
from center.learn import evaluate
from center.sim import DEFAULT_WORLD, ROBOTS, Simulation

COMMANDS = {
    "forward": (1.0, 0.0),
    "reverse": (-1.0, 0.0),
    "left": (0.0, 1.0),
    "right": (0.0, -1.0),
    "push-off": (1.0, 0.0),
}


def trialset(task):
    robot, name, g, cmd, seed, n, seconds = task
    s = Simulation(robot)
    f, t = COMMANDS[cmd]
    s.trace_air = cmd == "push-off"
    result = []
    for i in range(n):
        trial_seed = None if i == 0 and seed == 13400 else seed + i
        m = evaluate(s, g, {"forward": f, "turn": t}, seconds, trial_seed)
        failed = m["fallen"] or m["peakClosure"] > 0.002
        if cmd == "push-off":
            m.update(
                flight=float(s.landed_ticks * s.m.opt.timestep), rise=float(s.jump_rise)
            )
            passed = not failed and m["flight"] >= 0.08 and m["rise"] >= 0.008
        elif f:
            passed = not failed and f * m["speed"] > 0.005 and abs(m["turn"]) < 0.9
        else:
            passed = not failed and t * m["turn"] > 0.05
        result.append(
            dict(
                robot=robot,
                name=name,
                command=cmd,
                seed=seed + i,
                success=bool(passed),
                **{
                    k: m[k]
                    for k in (
                        "fallen",
                        "distance",
                        "turn",
                        "speed",
                        "energy",
                        "slip",
                        "peakClosure",
                        "peakTorque",
                        "rise",
                        "flight",
                        "score",
                    )
                },
            )
        )
    return result


def stats(rows):
    m = {
        k: float(np.median([r[k] for r in rows]))
        for k in [
            "speed",
            "turn",
            "distance",
            "energy",
            "slip",
            "rise",
            "flight",
            "score",
        ]
    }
    m.update(
        trials=len(rows),
        passed=sum(r["success"] for r in rows),
        falls=sum(r["fallen"] for r in rows),
        worstClosure=max(r["peakClosure"] for r in rows),
        peakTorque=max(r["peakTorque"] for r in rows),
    )
    return m


def rank(groups):
    metrics = [stats(j) for j in groups]
    return (
        -sum(1 for group in groups if group[0]["fallen"]),
        -sum(s["falls"] for s in metrics),
        sum(group[0]["success"] for group in groups),
        min(j["passed"] for j in metrics),
        sum(j["passed"] for j in metrics),
        sum(j["score"] for j in metrics),
    )


def gather(paths, robot):
    result = {}
    for folder in paths:
        for f in sorted(folder.glob(robot + "-*.json")):
            run = json.loads(f.read_text())
            if run["status"] != "complete":
                continue
            for method, stage in run["trials"].items():
                key = folder.name + "-" + f.stem + "-" + method
                result[key] = stage["best"]
    return result


def screen(robot, paths, pool, seed, n):
    candidates = gather(paths, robot)
    if not candidates:
        raise ValueError("No completed trials")
    jobs = []
    for name, g in candidates.items():
        modes = {"turn": ["left", "right"], "jump": ["push-off"]}.get(
            g["kind"], ["forward", "reverse"]
        )
        jobs.extend((robot, name, g, cmd, seed, n, 6.0) for cmd in modes)
    scores = {k: [] for k in candidates}
    for job, rows in zip(jobs, pool.map(trialset, jobs)):
        scores[job[1]].append(rows)
    ranked = sorted(candidates, key=lambda k: rank(scores[k]), reverse=True)
    for name in ranked:
        print(
            name,
            rank(scores[name]),
            [round(stats(group)["speed"], 4) for group in scores[name]],
            flush=True,
        )
    return [(name, candidates[name]) for name in ranked]


def publish(robot, ranked, pool, out, seed, n):
    file = ROBOTS / robot / "profile.json"
    p = json.loads(file.read_text())
    base = presets(robot, p["revision"])
    walk = [a for a in ranked if a[1]["kind"] in ("walk", "fast")]
    turn = next(a for a in ranked if a[1]["kind"] == "turn")
    jump = next(a for a in ranked if a[1]["kind"] == "jump")

    def distinct(a, b):
        return a[1]["params"] != b[1]["params"] or a[1].get("policy") != b[1].get(
            "policy"
        )

    quick = next(a for a in walk if a[1]["kind"] == "fast" and distinct(a, walk[0]))
    policy = next(
        a
        for a in walk
        if "policy" in a[1] and distinct(a, walk[0]) and distinct(a, quick)
    )
    selected = [
        (walk[0], "Trail gait"),
        (quick, "Quick stride trial"),
        (policy, "Policy stride"),
        (turn, "Pivot"),
        (jump, "Push-off experiment"),
    ]
    if robot == "hm" and walk[0][0] != "trial1-hm-0-74-cma":
        selected.append(
            (next(a for a in walk if a[0] == "trial1-hm-0-74-cma"), "Distance trial")
        )
    p["gaits"] = []
    jobs = []
    provenance = {}
    for (src, g), label in selected:
        g = {**g, "name": label}
        modes = {"turn": ["left", "right"], "jump": ["push-off"]}.get(
            g["kind"], ["forward", "reverse"]
        )
        if g["kind"] in ("walk", "fast"):
            g["kind"] = "walk" if label == "Trail gait" else "fast"
        p["gaits"].append(g)
        provenance[label] = src
        jobs.extend((robot, label, g, cmd, seed, n, 6.0) for cmd in modes)
    # Every walking profile can steer using the validated asymmetric pivot.
    p["steering"] = p["gaits"][3]
    p["gaits"].append(base[6])
    jobs.append((robot, "Initial controller", base[0], "forward", seed, n, 6.0))
    for method in ("cma", "ppo"):
        stage = next(a for a in walk if a[0] == f"trial2-{robot}-3-221-{method}")
        provenance[method] = stage[0]
        jobs.append((robot, method, stage[1], "forward", seed, n, 6.0))
    release = {
        "model": hashlib.sha256((file.parent / "scene.xml").read_bytes()).hexdigest(),
        "gaits": p["gaits"],
        "steering": p["steering"],
    }
    (file.parent / "controllers.json").write_text(json.dumps(release, indent=2) + "\n")
    file.write_text(json.dumps(p, indent=2) + "\n")
    rows = []
    summary = {}
    for job, group in zip(jobs, pool.map(trialset, jobs)):
        print(job[0], job[1], job[3], stats(group), flush=True)
        rows.extend(group)
        summary.setdefault(job[1], {})[job[3]] = stats(group)
    out.mkdir(parents=True, exist_ok=True)
    with (out / (robot + ".csv")).open("w") as fp:
        writer = csv.DictWriter(fp, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    info = {
        "model": hashlib.sha256((file.parent / "scene.xml").read_bytes()).hexdigest(),
        "world": DEFAULT_WORLD,
        "seconds": 6,
        "seed": seed,
        "controllers": provenance,
        "summary": summary,
    }
    (out / (robot + ".json")).write_text(json.dumps(info, indent=2) + "\n")


def main():
    cli = argparse.ArgumentParser()
    cli.add_argument("folders", nargs="+", type=Path)
    cli.add_argument("--publish", action="store_true")
    cli.add_argument("--out", type=Path, default=Path("evidence"))
    cli.add_argument("--count", type=int, default=24)
    cli.add_argument("--test-seed", type=int, default=927000)
    args = cli.parse_args()
    with ProcessPoolExecutor(4) as pool:
        for robot in ["hm", "fb"]:
            ranked = screen(robot, args.folders, pool, 13400, args.count)
            if args.publish:
                publish(robot, ranked, pool, args.out, args.test_seed, 30)


if __name__ == "__main__":
    main()
