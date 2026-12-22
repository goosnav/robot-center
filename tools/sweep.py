"""Fine search over amplitude and phase around the strongest multistart controllers."""

import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from tools.select import gather, rank, stats, trialset


def main():
    folder = Path("evidence")
    out = folder / "sweep"
    out.mkdir(exist_ok=True)
    with ProcessPoolExecutor(5) as pool:
        for name, robot in [
            ("trial1-hm-0-74-cma", "hm"),
            ("refine-fb-470-cem", "fb"),
            ("refine-hm-472-cem", "hm"),
        ]:
            g = gather([folder / "refine", folder / "trial1"], robot)[name]
            turn = g["kind"] == "turn"
            params = g["params"]
            modes = ["left", "right"] if turn else ["forward", "reverse"]
            candidates = []
            for mult in [0.72, 0.8, 0.87, 0.93, 1]:
                for scale in [1, 0.94, 0.85]:
                    field = "steer" if turn else "stride"
                    p = {
                        **params,
                        field: params[field] * mult,
                        "hz": params["hz"] * scale,
                    }
                    candidates.append({**g, "params": p})
            tasks = [
                (robot, name, c, cmd, 13400, 24, 6.0)
                for c in candidates
                for cmd in modes
            ]
            groups = list(pool.map(trialset, tasks))
            scores = []
            for i in range(len(candidates)):
                pair = groups[2 * i : 2 * i + 2]
                row = rank(pair)
                scores.append(row)
                print(
                    name,
                    i,
                    row,
                    round(stats(pair[0])["speed"], 3),
                    round(stats(pair[0])["turn"], 3),
                    flush=True,
                )
            j = max(range(len(scores)), key=scores.__getitem__)
            data = {
                "robot": robot,
                "source": name,
                "status": "complete",
                "initial": g,
                "trials": {
                    "grid": {"best": candidates[j], "history": scores, "index": j}
                },
            }
            (out / (robot + "-" + g["kind"] + ".json")).write_text(
                json.dumps(data, indent=2) + "\n"
            )


if __name__ == "__main__":
    main()
