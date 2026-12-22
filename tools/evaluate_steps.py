"""Evaluate single support independently from the distance criterion."""

import csv
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from statistics import median

from center.sim import DEFAULT_WORLD, Simulation
from tools.steps import measure


def assess(job):
    robot, name, g, count, first, direction = job
    s = Simulation(robot)
    results = []
    for seed in range(first, first + count):
        result = measure(s, g, direction, seed, 6.0)
        result.update(
            seed=seed, name=name, robot=robot, direction=direction, fall=s.fallen
        )
        results.append(result)
    summary = {
        key: median(x[key] for x in results)
        for key in ("speed", "single", "switches", "slip", "flight", "score")
    }
    summary.update(
        trials=count,
        passed=sum(x["passed"] for x in results),
        falls=sum(x["fall"] for x in results),
    )
    print(
        robot,
        name,
        direction,
        summary["passed"],
        summary["falls"],
        round(summary["speed"], 4),
        round(summary["single"], 3),
        summary["switches"],
        round(summary["slip"], 3),
        flush=True,
    )
    return results, summary


def main():
    folder = Path("evidence")
    files = sorted((folder / "reverse").glob("fb-*.json"))
    choices = {f.stem: json.loads(f.read_text())["gait"] for f in files}
    with ProcessPoolExecutor(5) as pool:
        pairs = list(
            pool.map(
                assess,
                [
                    ("fb", key, g, 20, 135828, d)
                    for key, g in choices.items()
                    for d in (1, -1)
                ],
            )
        )
        scores = {}
        for i, key in enumerate(choices):
            a, b = pairs[2 * i][1], pairs[2 * i + 1][1]
            scores[key] = (
                -(a["falls"] + b["falls"]),
                min(a["passed"], b["passed"]),
                a["passed"] + b["passed"],
                a["score"] + b["score"],
            )
        winner = max(scores, key=scores.get)
        g = choices[winner]
        example = {
            "robot": "fb",
            "revision": g["revision"],
            "version": 1,
            "gait": g,
            "world": DEFAULT_WORLD,
        }
        (Path("examples/fb/alternating.json")).write_text(
            json.dumps(example, indent=2) + "\n"
        )
        jobs = []
        for robot in ["hm", "fb"]:
            profile = Simulation(robot).profile
            for candidate in [profile["gaits"][0]] + ([g] if robot == "fb" else []):
                for direction in (1, -1):
                    jobs.append(
                        (robot, candidate["name"], candidate, 30, 438200, direction)
                    )
        rows = []
        report = {"source": winner, "seconds": 6, "scores": scores}
        for job, (group, stats) in zip(jobs, pool.map(assess, jobs)):
            rows.extend(group)
            report.setdefault(job[0], {}).setdefault(job[1], {})[
                "forward" if job[-1] > 0 else "reverse"
            ] = stats
        (folder / "support.json").write_text(json.dumps(report, indent=2) + "\n")
        with (folder / "support.csv").open("w") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)


if __name__ == "__main__":
    main()
