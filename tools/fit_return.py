"""Fit the negative command of the original FB without changing its forward trace."""

import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from tools.reverse import search

if __name__ == "__main__":
    root = Path("evidence/originals")
    folder = root / "reverse"
    folder.mkdir(parents=True, exist_ok=True)
    sources = sorted((root / "steps").glob("fb-*.json"))
    with ProcessPoolExecutor(5) as pool:
        list(
            pool.map(
                search,
                [
                    (
                        src,
                        int(src.stem[3:]) + 300,
                        time.time() + 600,
                        "fb-original",
                        folder,
                    )
                    for src in sources
                ],
            )
        )
