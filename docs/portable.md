# Control another robot from Python

The [Controller](../brain/controller.py) class is a standard-library client for a small HTTP protocol. It does not import a robot registry, the desktop simulator or the LX-16A driver. A compatible endpoint can use different mechanics, electronics and sensors.

## Try the independent rover

From the repository root run the following with Python 3.11 or newer. The `-S` flag disables packages installed in site directories.

```sh
python3 -S -m examples.custom
```

The example opens a temporary loopback endpoint, pairs the regular Python client, drives straight, pivots left, follows a right arc and stops. It prints metres and radians. The final line should show `"armed": false` and zero wheel rates. Timing depends on the local clock.

[The rover](../examples/custom/rover.py) has two 35 mm radius wheels separated by 160 mm. The controller supplies fractions of maximum speed. The rover maps them to left and right wheel rates using forward minus turn and forward plus turn. It scales the pair together to stay within 10 rad/s, then integrates a constant-curvature arc. This is an ideal no-slip model, with no balance, terrain or battery model.

For your own program, run `python3 -m examples.custom --serve` in one terminal. In another terminal, start Python at the repository root and use the printed origin and one-use code.

```python
from getpass import getpass

from brain.controller import Controller

origin = input("Local rover origin: ")
with Controller(origin, robot="rover", revision="rover-v1") as robot:
    if not robot.status().get("virtual"):
        raise RuntimeError("Choose the virtual rover")
    robot.pair(getpass("One-time code: "))
    print(robot.setup()["drives"])
    robot.arm()
    robot.hold(0.5, forward=0.25, turn=0.1)
    print(robot.telemetry()["pose"])
print(robot.telemetry()["armed"])
```

A paired token may be supplied to another client via `token=`. Stop the server with Ctrl-C to discard the session. The example accepts one owner and binds only to this computer.

## Implement a compatible endpoint

Use the [loopback reference](../examples/custom/loopback.py) to test a new **simulated** platform. Supply its own `robot`, `revision` and ordered `drives`, an `advance(seconds, forward, turn)` method, and a `telemetry(forward, turn)` method that returns JSON-compatible values. The example simulates elapsed time only when a request arrives. Never attach real actuators to this fixture.

A real platform needs its own continuously running motor task, authority checks, calibrated travel and rate limits, fault handling and independent loss-of-control stop. Keep the hardware-specific conversion there. The [Le Potato runtime](../brain/api.py) provides an example of the background task and [physical motion lease](../brain/motion.py). The following routes describe the subset used by the portable client.

| Route | Contract |
|---|---|
| GET `/api/status` | Return `robot`, `revision`, `forwardSign`, `virtual` and `armed`. The expected robot and revision must match before pairing. |
| POST `/api/pair` | Accept one private `code` and return `token`. Send it as a bearer token on subsequent requests. |
| GET `/api/setup` | Return drive descriptors, available patterns and capabilities appropriate for the hardware. |
| POST `/api/command` | Support `arm`, `drive` and `stop`. A drive request carries a `command` object with normalized `forward` and `turn` values. Return state including `mine` and `armed`. Reject unsupported operations. |
| GET `/api/telemetry` | Return control state and measurements in documented units. Keep the drive order fixed for one revision. |

Positive forward points toward the machine's nose. Positive turn means left. Supply the intended `forward_sign` to the client only when bridging different frame revisions. The client treats an absent board sign as +1. Avoid applying the same correction twice. For a new live endpoint enforce a short command timeout at the actuator interface. The client sends heartbeats every 100 ms during `hold()`. A failed request or lost network can prevent the context manager's stop from reaching the board.

This path extends the Python control interface. Adding a model to the desktop selector, training it and building a flash image require separate [mechanical and simulator integration](development.md) and physical qualification. Use `python3 -m pytest -q tests/test_custom.py` in the development environment to rerun the rover integration checks.
