"""Optional kernel IIO sensor channels and on-demand USB camera capture."""

import subprocess
import time
from pathlib import Path


def sensors(root=Path("/sys/bus/iio/devices"), video=Path("/dev/video0")):
    found = {}
    for dev in sorted(root.glob("iio:device*")):
        for sensor in ("accel", "anglvel"):
            try:
                scale = float((dev / f"in_{sensor}_scale").read_text())
                values = [
                    float((dev / f"in_{sensor}_{axis}_raw").read_text()) * scale
                    for axis in "xyz"
                ]
                found[f"{dev.name}/{sensor}"] = {
                    "xyz": values,
                    "unit": "m/s²" if sensor == "accel" else "rad/s",
                    "t": time.monotonic(),
                }
            except (OSError, ValueError):
                continue
    return {"camera": video.exists(), "imu": found}


def snapshot():
    result = subprocess.run(
        [
            "fswebcam",
            "--quiet",
            "--device",
            "/dev/video0",
            "--resolution",
            "640x480",
            "--no-banner",
            "--jpeg",
            "75",
            "-",
        ],
        capture_output=True,
        timeout=4,
        check=True,
    )
    if not result.stdout.startswith(b"\xff\xd8"):
        raise OSError("Camera did not return JPEG")
    return result.stdout
