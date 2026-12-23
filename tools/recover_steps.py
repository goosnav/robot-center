"""Search the original FB separately for visible alternating single support."""

import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from tools.steps import search

if __name__ == "__main__":
    folder = Path("evidence/originals/steps")
    folder.mkdir(exist_ok=True, parents=True)
    with ProcessPoolExecutor(5) as pool:
        list(
            pool.map(
                search,
                [
                    (seed, time.time() + 450, "fb-original", folder)
                    for seed in range(1821, 1831)
                ],
            )
        )
