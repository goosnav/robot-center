"""Standalone export player. Run with Python and the MuJoCo version in report.json."""

import json
import sys
import time
from pathlib import Path

import mujoco
import numpy as np


def main():
    root = Path(__file__).parent
    controls = json.loads((root / "controller.json").read_text())
    m = mujoco.MjModel.from_xml_path(str(root / "scene.xml"))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    viewer = None
    if "--check" not in sys.argv:
        import mujoco.viewer as display

        viewer = display.launch_passive(m, d)
    try:
        start = time.monotonic()
        for ctrl, force in controls["commands"]:
            d.ctrl[:] = ctrl
            d.xfrc_applied[m.body("base").id, :2] = force
            mujoco.mj_step(m, d, nstep=controls["substeps"])
            if viewer:
                if not viewer.is_running():
                    return
                viewer.sync()
                time.sleep(max(0, d.time + start - time.monotonic()))
        error = float(np.max(np.abs(d.qpos - controls["final"])))
        print("Maximum final joint-coordinate deviation", error)
        if "--check" in sys.argv and error > 1e-6:
            raise SystemExit("Replay diverged. Check MuJoCo version and architecture.")
    finally:
        if viewer:
            viewer.close()


if __name__ == "__main__":
    main()
