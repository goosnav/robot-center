# Robot Center on Le Potato

The board runs the motion controller, servo bus, sensor readers and a small offline control page. The Mac or PC handles simulation and learning. Both run [the same controller](../center/gait.py). The image supports Hail Mary HM-V3 and Featherless Biped FB-V13. Select the exact physical build when preparing the card.

**Validation boundary** — ARM64 image creation and userspace checks run in CI. The tests exercise controllers against a simulated servo interface. Boot, radio behavior, current capacity, running clearances and gait performance require physical verification.

[Use the project launchers, virtual servo bus and Python client](OPERATIONS.md) · [Upgrade a 0.1.0 board](OPERATIONS.md#upgrade-an-existing-board)

## Prepare the board

Use the [Libre Computer AML-S905X-CC](https://libre.computer/products/aml-s905x-cc/), a 32 GB microSD card, a regulated 5 V supply rated for 3 A at the Micro-USB input, and Ethernet or a [2.4 GHz AR9271 USB radio](https://www.thinkpenguin.com/gnu-linux/penguin-wireless-n-usb-adapter-gnu-linux-tpe-n150usb). The image includes the [ath9k_htc driver](https://wireless.docs.kernel.org/en/latest/en/users/drivers/ath9k_htc.html) and firmware. Leave motor power off initially.

1. Download both `robot-center-aml-s905x-cc.img.xz` and `SHA256SUMS` from [Releases](https://github.com/goosnav/robot-center/releases). In that folder run `shasum -a 256 -c SHA256SUMS` on macOS or `sha256sum --check SHA256SUMS` on Linux. Flash the XZ image using an image writer with verification, such as [Etcher](https://etcher.balena.io/). **Confirm the removable target first. Flashing erases the card.** Do not format the Linux partition when the host asks.
2. Reinsert the card. Find the boot volume with `ROBOT.TXT`. In the desktop app select the robot, then **Build → Prepare card** on localhost. Choose a unique lowercase device name and the correct country for your radio. Leave home Wi-Fi blank for a standalone hotspot. With home Wi-Fi use a 2.4 GHz WPA2 personal network with local clients allowed to reach each other. Optionally include your SSH Ed25519 public key.
3. Download `robot.json` and place it beside `ROBOT.TXT`. Save the two private QR codes or record the hotspot password and one-use pairing code. The file includes Wi-Fi access material. Keep it out of repositories and delete your temporary download after setup. Eject the card, attach the radio or Ethernet and boot. The board consumes and removes the file. A blank image contains no pairing code or Wi-Fi secret.
4. On the same network open [hm.local:8080](http://hm.local:8080/) or [fb.local:8080](http://fb.local:8080/) using the chosen name. With no home profile, or after a failed join, connect to `Robot-hm` or `Robot-fb` using the first QR. Stay connected when the phone reports no internet. Use [10.42.0.1:8080](http://10.42.0.1:8080/) on that hotspot if mDNS fails. On Ethernet obtain the address from the router.
5. Scan the second QR on the robot network or enter the one-use code. Pairing stores a token in this browser for this origin. Use **Pair another device** for a fresh 3-minute code, including when connecting the desktop app through **Control**. Sixteen tokens are retained. **Forget** clears this browser's copy only.

While stopped, use **Wi-Fi → Start hotspot** or **Join saved Wi-Fi** on the handset. One radio changes networks, so reconnect your phone and reopen the same .local address. If you must switch to an IP address, use **Pair another device** before switching to get a code for that origin. A failed join falls back to hotspot. Each reboot tries the saved network first.

For a terminal workflow, run from the repository after installing the desktop dependencies. Replace the example volume path with the mounted volume containing `ROBOT.TXT`. The CLI writes the seed only. It never flashes a disk.

```sh
.venv/bin/python -m brain.provision hm --card "/Volumes/BOOT" --country US
.venv/bin/python -m brain.provision fb --card "/Volumes/BOOT" --country US --wifi "Workshop" --ssh-key ~/.ssh/id_ed25519.pub
```

To revoke all pairings or change networks, shut down, place a new seed on the card and restart. Repeat the SSH key and Wi-Fi settings you wish to keep. Within one revision this retains calibration and saved walks. On a different machine or remounted linkage, always recheck zeros, signs and limits. Reflashing the whole image erases those settings.

## Commission the actuators

Use the [LX‑16A and the matching TTL/USB Debugging Board](https://www.hiwonder.com/products/lx-16a?variant=45023933497431) with **BusLinker V2.5** silkscreen. Verify the revision, data cable and connector pinout in hand. This driver speaks the [115200 baud half-duplex servo protocol](https://engineering.purdue.edu/477grp4/Team/journal/img%20-%20Juho/week7/servo%20bus%20protocol.pdf) directly. A macro controller and a [V3 substitution](https://www.hiwonder.com/products/buslinker) need separate validation.

Supply the motors from a switched, fused 7.4 V rail with individual power leads, isolated from the 5 V board supply. Interconnect the correct signal and common reference. Follow the electronics guide in the print kit for the power harness and board-side supply. Never power servos from USB or the SBC. Do not route a bank's motor current through an unrated adapter or single motor plug. Use a current-limited bench supply first. Support the chassis so every leg is unloaded. Keep the physical motor disconnect accessible throughout.

The table uses the **manufacturing CAD frame**. Both simulation bundles point along +X in navigation coordinates. FB rotates the manufacturing frame by 180° around Z, so its CAD +X and +Y axes appear as −X and −Y in URDF, MuJoCo and Mechanics.

Use each robot’s own heading to identify its sides. HM’s nose points along +X and its right leg is A. FB’s nose points toward the roll mounts along −X (`forwardSign=-1`). Side A is its left leg, and B is its right. Both preserve the original joint IDs and right-hand rotation axes. Turning left means positive yaw about +Z. Do not invert calibrated horn signs to change a heading.

| ID | HM-V3 | FB-V13 | Positive CAD axis |
|---|---|---|---|
| 1 | A2 right | A19 left roll | HM +Y, FB +X |
| 2 | B2 left | A3 left upper | +Y |
| 3 | — | A4 left knee | +Y |
| 4 | — | B19 right roll | +X |
| 5 | — | B3 right upper | +Y |
| 6 | — | B4 right knee | +Y |

1. With power disconnected, check mounting, travel, clearances, harness strain relief, polarity and isolation against the print kit. Measure both sides of neutral for each drive. Leave margin before a bind or hard stop. Confirm the regulator with a meter before attaching anything.
2. In **Servo setup**, assign each ID with only that one actuator on the bus. Power down to rewire. Writing an ID clears prior calibration. Verify each drive is in position mode. Reconnect the complete bank after assignment.
3. Support the body, release torque, set all joints to the model's neutral pose by hand, then **Read centers**. Record raw counts. Determine sign by moving one unloaded joint slightly in the model's positive direction with torque released and reading again. Choose + if raw counts increase, − if they decrease. Restore neutral and read centers again. A single raw step corresponds to 0.24°. Check all signs individually.
4. Enter measured negative and positive limits in degrees. Start with a small range inside both measured and model travel. Check the fit confirmation and **Save calibration**. Keep the initial 1.57 rad/s cap. The 4.2 rad/s option is for a separately load-tested assembly with verified thermal and current margins.
5. **Arm** only from neutral. Start at low drive scale. Hold a direction for a short, observed jog. Releasing it requests neutral. Compare requested and measured joints, current, supply sag and temperatures. Test **Stop**, link loss and the motor disconnect under support before floor trials. Recenter if required before arming again. Physical direction and displacement depend on traction and linkage fit.
6. To finish, support the robot, **Stop**, switch motor power off, use **Shut down** on the handset, wait for the board to halt and disconnect the battery.

**Stop** ends the motion lease and requests a position stop. The servos can still hold torque. **Release torque** allows the mechanism to collapse. Neither replaces the physical switch. A failed USB link can prevent all software stops. The board starts disarmed and writes nothing to the bus until commanded. The driver requires exactly one CH340-family USB device (1a86:7523 or 1a86:5523). For other verified devices configure `ROBOT_BUS` with a persistent device path in the systemd unit at image build time.

## Transfer a walking pattern

Use the desktop Control panel while connected or the handset's **Install a walking pattern** with a single gait JSON object. Saving requires stopped control. Up to 32 named patterns persist across restarts. Reusing a saved name replaces that entry. Built-in names are reserved. Arming accepts a pattern without saving it. The board validates revision, type, parameters and optional numerical policy weights. It never loads executable model files. Jumps stay in simulation. Clipping, rate limits, friction and servo lag can change the real movement. Recheck each new pattern with support.

## Communication and sensors

The HTTP and WebSocket endpoints are for a private, trusted network. Traffic is unencrypted. Do not forward port 8080 to the internet. For a protected laptop connection with a provisioned SSH key, use `ssh -N -L 18080:127.0.0.1:8080 robotadmin@hm.local` and open [localhost:18080](http://127.0.0.1:18080/). Check the SSH host key on first use. SSH supports non-root diagnostics including `journalctl -u robot-seed -u robot-wifi -u robot-center -b`. No default login password is supplied.

| Route | Use |
|---|---|
| GET `/api/status` | Public robot ID, revision, name, forwardSign (+1 or −1), virtual and readiness flags |
| POST `/api/pair` | Send `{"code":"…"}` once to receive a bearer token |
| POST `/api/invite` | Authenticated empty JSON object creates a temporary one-use code |
| GET `/api/setup` | Authenticated drive limits, persisted calibration, rate limit and gaits |
| GET `/api/telemetry` | Authenticated state, target and measured radians, oldest servo sample age, volts, °C, optional sensors |
| GET `/api/camera.jpg` | Authenticated single JPEG from a compatible USB camera |
| POST `/api/command` | Authenticated command object, with refreshed state in response |
| WS `/api/ws` | First message `{"token":"…"}`, then command objects, state updates and errors |
| POST `/api/poweroff` | Authenticated `{"motors_off":true}` while stopped requests system shutdown |
| POST `/api/network` | Authenticated `{"mode":"home"}` or `{"mode":"direct"}` switches the radio while stopped |

Use `Authorization: Bearer <token>` on authenticated HTTP routes. Each socket gets an independent lease identity. A client sends `{"action":"arm","gait":"Trail gait"}` with a name listed in state, or omits gait for the default. Wait for `armed` and `mine` before sending `{"action":"drive","command":{"forward":0.2,"turn":0}}` every 100 ms. Both axes are normalized to ±1, positive turn to the left. The lease expires after 350 ms of missing drive commands. Closing the controlling socket also ends it. Any paired client may send `{"action":"stop"}`. Hardware ticks at a target 25 Hz with synchronized 40 ms servo segments and round-robin position, voltage and temperature reads. Linux scheduling and serial timing can vary.

A UVC camera with a working `/dev/video0` can provide 640×480 stills via fswebcam. For inertial data, enable the correct bus and kernel driver for the sensor. See [Libre's I²C instructions](https://hub.libre.computer/t/how-to-enable-i2c-on-aml-s905x-cc-le-potato/286/1). Check voltage levels before wiring. [The reader](sensors.py) finds Linux IIO `in_accel_{x,y,z}_raw` and `in_anglvel_{x,y,z}_raw` channels with a shared per-type scale. Verify mounting, polarity and calibration. Telemetry is observational. No balance feedback or obstacle perception is enabled by merely adding a sensor.

## Image development

The [image workflow](../.github/workflows/image.yml) uses a native ARM64 Linux runner, a pinned [Libre Debian image](https://libre.computer/downloads/aml-s905x-cc/) and its raw-image SHA-256. It extends the Linux filesystem on a temporary loop device, preserves the boot offsets, installs Debian packages and copies only the runtime and both profiles. A chroot smoke check exercises app initialization, Wi-Fi keyfile parsing and radio firmware presence. The compressed image and checksum go to Actions artifacts. The release tag for this handset and the corrected FB heading is `brain-v0.1.1`. Use manual dispatch for trial builds. The Debian package indexes can change between builds.

Run `.venv/bin/python -m pytest -q tests/test_brain.py` from the repository for host checks. A new robot needs explicit revision registration in [provision.py](provision.py), a verified drive order and controller, matching packaged profile, physical power and travel checks, and tests.
