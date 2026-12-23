"""Fit gait and steering candidates against saved poses, with separate validation seeds."""

import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from center.gait import presets
from center.sim import profile
from tools.refine import train


def main():
    folder = Path("evidence/originals")
    folder.mkdir(parents=True, exist_ok=True)
    jobs = []
    for i, (robot, source, idx) in enumerate(
        [
            ("fb", "baseline", 0),
            ("fb", "baseline", 4),
            ("hm", "kit", 0),
            ("hm", "kit", 3),
            ("fb", "baseline", 1),
            ("fb", "baseline", 2),
            ("fb", "baseline", 6),
            ("hm", "baseline", 4),
        ]
    ):
        rev = profile(robot + "-original")["revision"]
        seeds = presets(robot, rev) if source == "baseline" else profile(robot)["gaits"]
        initial = {**seeds[idx], "revision": rev}
        if idx == 6:
            initial["kind"] = "turn"
        jobs.append(
            (
                robot + "-original",
                initial,
                source + "-" + str(idx),
                initial["kind"] == "turn",
                1600 + i,
                time.time() + 900,
                folder,
            )
        )
    with ProcessPoolExecutor(6) as pool:
        list(pool.map(train, jobs))


if __name__ == "__main__":
    main()
