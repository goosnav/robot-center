# Robot Center

An interactive workbench for Hail Mary HM-V3 and Featherless Biped FB-V13. Rotate the mechanisms, inspect a leg, drive in a physics world and test new gaits. The same joint controller runs on the [Le Potato](brain/README.md).

![FB-V13 with powered axes, passive joints, angle limits and live history](docs/mechanics.jpg)

## Start on a computer

Install [uv](https://docs.astral.sh/uv/) or Python 3.12, plus Node.js 22.12+ and npm. From a macOS or Linux terminal run

```sh
git clone https://github.com/goosnav/robot-center.git
cd robot-center
./robot-center --robot hm
```

On macOS you can also open **Robot Center.command**. The first launch installs pinned Python and browser dependencies locally, builds the interface and opens the browser. Later launches reuse the environment. To start on Featherless Biped, use `./robot-center --robot fb`. Both robots are always available in the upper right. The launcher prefers [127.0.0.1:8750](http://127.0.0.1:8750), prints the active URL and reuses an open station. Stop the station with Control-C in its first terminal window. Options include `--no-browser` and `--port 0`.

| Hail Mary · 2 powered axes | Featherless Biped · 6 powered axes |
|---|---|
| [![HM-V3 on runners](docs/hail-mary.jpg)](robots/hm/) | [![FB-V13 on articulated feet](docs/featherless.jpg)](robots/fb/) |
| One four-bar per side. The runner pitch follows the drive angle. | Each side has one roll carrier and two planar cranks coupled by three closed loops. |

## First session

1. **Mechanics** shows the commanded motion with the body held fixed. Choose one leg, pause and scrub the cycle, or drag a powered joint. Compare the drive angles and foot paths. The displayed limits belong to the model.
2. **Simulate** releases the body under gravity. Hold W/S to move, A/D to turn, or use the arrow pad. Release to stop driving. Space stops and pauses. Use Reset after a fall. Replay reviews the recorded motion.
3. **Environment** lets you place, drag and resize blocks and ramps. Change gravity or friction, then save a world or return to Simulate. The active world follows you into Train.
4. **Train** starts a seeded evolution or reinforcement learning run. Set epochs, compare history and replay a checkpoint. **Train more** extends the selected experiment. **Use best gait** loads the selected controller into simulation. A higher training score can perform worse on unfamiliar ground.
5. **Build** shows an exploded assembly, lets you download a complete model bundle and prepares a card configuration. Manufacturing files appear when launched from a local Engineering checkout containing the revision. This public repository contains only simulation meshes, software and experimental results.
6. **Control** connects to the selected physical revision. Pair and calibrate on the board first. Use a fresh invitation for another browser, including the desktop station. **Store gait** installs a named walk while stopped. Push-off trials run only in simulation.

Use **File → Export setup** for a portable world and gait. **File → Export gait** produces a single controller for the handset. **Export run** preserves the checkpoint, history and optimizer state. Local experiments and paired credentials are stored under `~/Library/Application Support/Robot Center` on Mac or `~/.local/share/Robot Center` on Linux. Keep that directory private. Override with `ROBOT_CENTER_DATA` for a separate station.

## What worked

For a visible walking cycle on FB, select **Reciprocal stride**. The two contact bands in Simulate show the last two seconds of recorded foot support. The straight-line trail preset often shuffles with both feet touching. The [single-support study](evidence/README.md#alternating-support) reports success and falls separately for both directions. Use **Store gait** on the connected desktop to add the newer pattern to the original board image.

The default forward controllers each passed 30 of 30 six-second randomized simulation trials. Median forward speed was **6.93 cm/s for HM** and **3.15 cm/s for FB**. Turns, reversals and separate stress tests exposed failures. The [experiment report](evidence/README.md) includes criteria, failures, faster trials, jump measurements and reproducible CSVs. These short simulations do not establish physical performance or global optimality.

## Put the controller on a robot

Download the [ARM64 image and checksum](https://github.com/goosnav/robot-center/releases/tag/brain-v0.1.0). Follow [card preparation, bench setup and handset instructions](brain/README.md). Use the exact revision, adapter, wiring checks and component allowances in the private build kit. Supply the generated `robot.json` on the flashed boot volume and retain the pairing codes. The board serves its own mobile page over a home network or its own hotspot. It starts disarmed. Motion requires a commissioned servo bank. Hardware boot, fit, wiring, current, radio and walking need physical verification.

## Research and extension

- [Model format, training, remote workers and adding a mechanism](docs/development.md)
- [HM-V3 URDF](robots/hm/robot.urdf) · [HM-V3 constrained MuJoCo model](robots/hm/scene.xml)
- [FB-V13 URDF](robots/fb/robot.urdf) · [FB-V13 constrained MuJoCo model](robots/fb/scene.xml)

Keep each robot's STL files beside the XML. Use the MuJoCo scene for closed-chain dynamics. A plain URDF loader shows the spanning tree without the additional pin constraints. CAD, manufacturing tolerances and printer projects stay in Engineering.
