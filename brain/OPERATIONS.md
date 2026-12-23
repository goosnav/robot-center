# Board operations

The two engineering projects each contain a small `brain/` directory. Its `machine.py` declares a fixed robot ID, physical revision, forward direction and ordered servo harness. Its `robot` launcher runs [the same station code](station.py) from the pinned `apps/robot-center` checkout. The live board and the simulator use [one gait function](../center/gait.py). The package contains no machine-specific Wi-Fi credentials, servo offsets or keys.

## Start without hardware

In either engineering project, initialize the checkout with `git submodule update --init -- apps/robot-center`. Enter the project's `brain` directory. Commands in the rest of this guide assume that working directory. An exported project with the software already present needs no Git initialization. If the shared software is elsewhere, set `ROBOT_CENTER_ROOT` to the absolute path of a matching release before invoking a launcher.

```sh
./robot info
./robot mock --open
```

On macOS, **Virtual board.command** also launches the second command. Use Python 3.11 or later. The launcher prefers an existing Robot Center virtual environment or a Python installation with the [four runtime requirements](requirements.txt), then tries uv. Set `ROBOT_PYTHON` to an interpreter explicitly if needed.

The virtual handset is served on a free loopback port. The terminal prints its address and a single-use code. Use **Arm**, hold a direction, release it and press **Stop**. To connect Robot Center instead, run `./robot mock --port 8871` and open **Print revision → Control**. Enter `127.0.0.1:8871` and the one-use code from the terminal. A paired handset can issue another code through **Pair another device**. The moving counts follow synchronized servo commands with linear interpolation. Supply and temperature are fixed test values. The mock cannot open a serial port, change networking, take a photo or shut down the host. It models neither foot contact nor balance. For those use Simulate in the desktop application. Ctrl-C discards the virtual unit's temporary state.

## Install and operate the physical SBC

The [flash image](README.md) is the simplest route for an original Le Potato with an AR9271 adapter, onboard Wi-Fi switch, optional non-root SSH and QR provisioning. It starts the controller automatically. No extra install command is needed.

For an existing **Debian 13** system with working networking, systemd, USB serial support and an administrator account, use the following LAN-only installation. Place the complete project and its software on the SBC first. Verify this is the intended dedicated machine. The commands install packages, a non-login service account, runtime files and systemd services. They leave the existing network and SSH setup intact. Only use a trusted local network because the service listens on port 8080 and HTTP is unencrypted.

```sh
sudo apt-get update
sudo apt-get install python3-fastapi python3-uvicorn python3-websockets python3-serial fswebcam
./robot info
sudo ./robot install
systemctl status robot-center
```

Save the one-time code printed during installation. Open the board’s IP on port 8080. For example, if the router assigns 192.168.1.55, open `http://192.168.1.55:8080/`. Pair, then complete [physical commissioning](README.md#commission-the-actuators) before arming. A matching application starts at each boot. For manual service management use `sudo systemctl start robot-center`, `sudo systemctl stop robot-center` and `journalctl -u robot-center -b`. Keep the chassis supported, stop motion and open the physical motor switch before servicing.

## Upgrade an existing board

The 0.1.0 FB firmware treated +X as forward. Current FB profiles use −X, toward the roll carriers. The updated desktop and [Python client](controller.py) detect an old board from a missing `forwardSign` field and compensate at the client. The original board’s own handset keeps its old convention until upgraded. Keep the horn signs and wiring order unchanged. HM retains +X.

### Preserve the installed card

With the mechanism supported and motors switched off, use **Shut down** on the handset. Mount the card's **Linux root partition** on a Linux computer. The 0.1.0 release uses Btrfs. Confirm the mount contains both `opt/robot-center` and `var/lib/robot-center`. Check with `findmnt`, then supply the absolute mount point, such as the following example.

```sh
sudo ./robot upgrade --root /mnt/robot
```

The installer checks the physical revision and servo order. It stages the runtime under `/opt`, retaining the previous tree at the printed backup path. Pairing, network settings, calibrations and saved patterns remain under their existing paths. This updates application code and profiles. It leaves the base OS and systemd units in place. Eject the card cleanly, boot and run `./robot status`. Check that FB reports −1 and HM reports +1. Confirm low-speed travel under support before walking. For rollback while powered down, move the replacement directory aside on the mounted card and restore the printed backup directory to `opt/robot-center`.

On a system where you already have local administrator access, run `sudo ./robot upgrade` directly on the SBC. It restarts a previously running service. The stock image's optional SSH login is for diagnostics and lacks sudo access.

### Migrate using a spare card

From macOS or another computer, use an invitation from **Pair another device** on the stopped old handset. Make a private backup and keep the old card intact until the new one works. Use the real board origin in each example.

```sh
./robot backup ~/fb-calibration.json --url http://fb.local:8080
```

The backup contains the revision, drive order, centers, signs, limits and saved custom gaits. Pairing secrets, WLAN keys and the original speed override are excluded. Flash the new image to a spare card, prepare its seed and pair afresh. On the **same assembly**, verify the neutral pose, polarity, signs, clearances and stop limits. With the robot supported, motors off and the new calibration still empty, request another invitation and run the following.

```sh
./robot restore ~/fb-calibration.json --url http://fb.local:8080 --centers-verified
```

Restore reinstates the initial 1.57 rad/s cap. Inspect the calibration and saved pattern list before powering the motors. If a custom gait fails validation, its import stops. Previously accepted rows remain on the new card. Resolve the offending pattern and import it manually using the handset. Recommission if hardware or linkage geometry changed. Virtual backups are rejected on physical boards.

## Import the client in another project

[Controller](controller.py) uses only the Python standard library. Run a Python program from the Robot Center checkout or put that checkout on the module search path. The client accepts any robot ID and revision speaking the [controller protocol](README.md#communication-and-sensors), with no FB or HM drive-count assumptions. This example reads the board without commanding movement.

```python
from getpass import getpass
from brain.controller import Controller

with Controller(
    "http://fb.local:8080", robot="fb", revision="fb-v13", forward_sign=-1
) as board:
    token = board.pair(getpass("One-time invitation: "))
    print(board.status())
    print(board.setup()["drives"])
    print(board.telemetry()["positions"])
```

Retain the returned token in a private credential store for subsequent sessions and pass it with `token=`. Each new pairing consumes one invitation. In the engineering project, `from machine import MACHINE` and `MACHINE.connect(url, token)` fill in the identity and direction automatically.

A third-party machine may use `Controller("http://hexapod.local:8080", robot="hexapod", revision="hexapod-v1", forward_sign=1, token=token)` once its own controller implements the protocol. Match its actual identifiers and coordinate convention. Adapting the **onboard** runtime to a new design additionally requires a physical profile, verified motor interface and profile registration. Only HM-V3 and FB-V13 are currently registered.

For a motion example, start the virtual handset without opening it and invoke the following with a fresh code. The check requires the virtual flag before sending any command.

```python
from getpass import getpass
from brain.controller import Controller

with Controller("http://127.0.0.1:8080", robot="hm", revision="hm-v3") as board:
    if not board.status().get("virtual"):
        raise RuntimeError("This exercise requires a virtual board")
    board.pair(getpass("Virtual board code: "))
    board.arm()
    board.hold(0.6, forward=0.25)
    board.hold(0.4, turn=0.2)
    board.hold(0.3)
```

`drive()` sends a single heartbeat. `hold()` sends repeated heartbeats for its specified duration. Exiting the context sends Stop when the client owns motion. The board has its own 350 ms expiry for missing commands. On hardware always use a physical motor disconnect in addition to software controls.
