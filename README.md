# Robot Center

Design a new mechanism from constraints or work with the Hail Mary and Featherless Biped assemblies. Rotate the mechanisms, inspect a leg, drive in a physics world and test new gaits. The same joint controller runs on the [Le Potato](brain/README.md).

![FB-V12 with powered axes, passive joints, angle limits and live history](docs/mechanics.jpg)

## Start on a computer

Install [uv](https://docs.astral.sh/uv/) or Python 3.12, plus Node.js 22.12+ and npm. From a macOS or Linux terminal run

```sh
git clone https://github.com/goosnav/robot-center.git
cd robot-center
./robot-center --robot hm
```

On macOS you can also open **Robot Center.command**. The first launch installs pinned Python and browser dependencies locally, builds the interface and opens the browser. Later launches reuse the environment. To start on Featherless Biped, use `./robot-center --robot fb`. Use the robot selector to switch assemblies. The launcher prefers [127.0.0.1:8750](http://127.0.0.1:8750), prints the active URL and reuses an open station. Stop the station with Control-C in its first terminal window. Options include `--no-browser` and `--port 0`.

| Hail Mary · 2 powered axes | Featherless Biped · 6 powered axes |
|---|---|
| [![HM-V1 on runners](docs/hail-mary.jpg)](robots/hm-original/) | [![FB-V12 on articulated feet](docs/featherless.jpg)](robots/fb-original/) |
| One four-bar per side. The runner pitch follows the drive angle. | Each side has one roll carrier and two planar cranks coupled by three closed loops. |

The **Original CAD** view loads HM-V1 or FB-V12. Choose **Print revision** for HM-V3 or FB-V13. Both editions support inspection, physics, training and model downloads. The print revisions also support hardware commissioning and control. On FB the front faces the roll mounts, with A on the left. The Forward arrow follows the body as you orbit or steer.

## Design a robot

Select **Robot Designer** on the Center home screen, double-click **Robot Designer.command** on macOS or run `./robot-center --design`. The [standalone editor](http://127.0.0.1:8750/designer) starts in inches. It shares Center’s Fieldwork appearance and works without a hardware connection.

**Open → Evolved designs** contains six local search winners. Select a task to load its controls, then **Simulate**. On arms, **Workspace** shows sampled tool positions in 3D and lets you solve for targets in three projections. Use **Geometry** to edit motor placement, link lengths, passive joints and springs.

![Radial spider with an 18-motor budget and editable limits](docs/designer.jpg)

1. Enter `6 motor arm` to compare serial and parallel designs. Specify `serial 5 motor arm`, `parallel 6 motor arm` or `6 legged spider with 3 motors per leg` to fix the mechanism. Use the illustrated catalog for other starting designs.
2. Set a total motor count or range, payload, operating envelope and components. **Geometry** lets you fix dimensions or leave them open to search. **Analysis** shows forward and inverse kinematics for individual arms and legs.
3. In **Evolve**, choose **From scratch** to start every eligible limb with a random joint chain, or **Evolve + compare** to include the selected mechanisms. Pick task tests and a local time budget. **Compare** replays the same task and condition for two finalists. Choose **Edit A** or **Edit B** to work with a result.
4. **Simulate** runs MuJoCo. In **Gait**, use **Next flight** to inspect a running stride. For contact-based manipulation choose **Two-arm carry**. Four- to six-motor positioning arms accept a replaceable tool.
5. Open **BOM** to download the estimated bill of materials and grouped dimensions. **Export** includes STEP, drawings, URDF with loop constraints, MuJoCo, a replay and the calculation report.

[Designer guide and engineering assumptions](docs/designer.md)

![Running in MuJoCo with measured stance and flight intervals](docs/designer-run.jpg)

## Design an end effector

Choose **End Effectors** on the home screen or in Designer, open **End Effectors.command** or run `./robot-center --effectors`. Start with the part, compare jaw geometries or vacuum cup sizes, test jaw transfers in MuJoCo and mount a saved tool on one or two positioning arms. [Tool design guide, equations and limits](docs/effectors.md)

![Gripper transfer with a free workpiece and measured clamp force](docs/effectors.jpg)

## Reproducible motor-budget trials

At revision `8ac4228`, each arm reserved three drives and independent three-axis legs used the direct layout. The updated solver can search all three briefs below. Each study screened 24 proposals across three generations. The first proposal and each winner completed all five unseen trials. The table counts distinct finalists that passed every trial without a constraint violation.

| Mechanism | Motors | Passing finalists | First → best estimated Wh per task | Winner parts estimate |
|---|---:|---:|---:|---:|
| Serial arm | 5 | 5 | 0.009783 → 0.009633 | $187.71 |
| Stewart arm | 6 | 7 | 0.010208 → 0.010204 | $264.83 |
| Six-leg spider | 18 | 7 | 0.022774 → 0.021684 | $466.93 |

The arm task moves a 40 g tip load to a target sampled within ±0.25 in on each axis. The walking task requires forward foot placements and 0.12 m of travel in four seconds. The very small energy difference for the Stewart arm falls within modeling uncertainty. These searches establish local results for the sampled tasks. Physical fit, thermal limits and actual power draw need measurement.

Run `.venv/bin/python -m tools.check_design_briefs` for the [recorded inputs, winner changes and trial totals](evidence/designer-briefs.json). The comparison uses seed 42, two local workers and five separate validation seeds. For the additional browser journey, start a disposable local service with `ROBOT_CENTER_DATA="$(mktemp -d)" ./robot-center --no-browser --design --port 8770`, then run `node web/tests/motor-design.mjs http://127.0.0.1:8770`. The journey creates a short study on that service.

## First session

1. **Mechanics** shows the commanded motion with the body held fixed. Choose one leg, pause and scrub the cycle, or drag a powered joint. Compare the drive angles and foot paths. The displayed limits belong to the model.
2. **Simulate** releases the body under gravity. Hold W/S to move, A/D to turn, or use the arrow pad. Release to stop driving. Space stops and pauses. Use Reset after a fall. Replay reviews the recorded motion.
3. **Environment** lets you place, drag and resize blocks and ramps. Change gravity or friction, then save a world or return to Simulate. The active world follows you into Train.
4. **Train** starts a seeded evolution or reinforcement learning run. Set epochs, compare history and replay a checkpoint. **Train more** extends the selected experiment. **Use best gait** loads the selected controller into simulation. A higher training score can perform worse on unfamiliar ground.
5. **Build** shows an exploded assembly, lets you download a complete model bundle and prepares a card configuration. When launched from Engineering, **Bill of materials** searches the selected kit by part, assembly or action and shows new and reuse costs. **Historical parts** lists the saved CAD references, prior print records and open questions for the originals. Download each list as CSV. This public repository contains only simulation meshes, software and experimental results.
6. **Control** connects to the selected physical revision. Pair and calibrate on the board first. Use a fresh invitation for another browser, including the desktop station. **Store gait** installs a named walk while stopped. Push-off trials run only in simulation.

Use **Tools → Export setup** for a portable world and gait. **Tools → Export gait** produces a single controller for the handset. **Export run** preserves the checkpoint, history and optimizer state. Local experiments and paired credentials are stored under `~/Library/Application Support/Robot Center` on Mac or `~/.local/share/Robot Center` on Linux. Keep that directory private. Override with `ROBOT_CENTER_DATA` for a separate station.

## Walking results

Each entry counts passes in 30 six-second randomized simulations. Travel requires progress over 0.5 cm/s in the commanded direction, final heading error below 0.9 rad, no fall and a sampled pin gap within 2 mm. Speed is the median over all forward trials. A separate foot-support check measures alternating steps.

| Mechanism | Forward | Reverse | Median forward speed |
|---|---:|---:|---:|
| [HM-V1 original](robots/hm-original/) | 30/30 | 30/30 | 10.80 cm/s |
| [FB-V12 original](robots/fb-original/) | 27/30 | 25/30 | 9.69 cm/s |
| [HM-V3 print](robots/hm/) | 30/30 | 29/30 | 6.93 cm/s |
| [FB-V13 print](robots/fb/) | 30/30 | 30/30 | 6.29 cm/s |

Use **Trail gait** for the baseline. On FB-V13 choose **Reciprocal stride** to see stronger alternating foot support in reverse. Turns, payloads and obstacles expose failures, especially on FB. The [experiment report](evidence/README.md) gives the seeds, criteria, failure counts and separate trials for speed and jumping. These results establish neither physical performance nor an optimum.

## Put the controller on a robot

Download the [ARM64 image and checksum](https://github.com/goosnav/robot-center/releases/tag/brain-v0.1.1). Follow [card preparation, bench setup and handset instructions](brain/README.md). Use the exact revision, adapter, wiring checks and component allowances in the private build kit. Supply the generated `robot.json` on the flashed boot volume and retain the pairing codes. The board serves its own mobile page over a home network or its own hotspot. It starts disarmed. Motion requires a commissioned servo bank. Hardware boot, fit, wiring, current, radio and walking need physical verification.

The virtual boards exercise the same desktop connection and handset controls with simulated readings. See [installation and virtual board instructions](brain/OPERATIONS.md). Existing 0.1.0 FB units receive a direction correction when driven from the updated desktop. Upgrade the board for the corrected handset direction.

## Research and extension

- [Use the standalone Python controller on another robot](docs/portable.md)
- [HM-V1 URDF](robots/hm-original/robot.urdf) · [HM-V1 constrained MuJoCo model](robots/hm-original/scene.xml)
- [FB-V12 URDF](robots/fb-original/robot.urdf) · [FB-V12 constrained MuJoCo model](robots/fb-original/scene.xml)

- [Model format, training, remote workers and adding a mechanism](docs/development.md)
- [HM-V3 URDF](robots/hm/robot.urdf) · [HM-V3 constrained MuJoCo model](robots/hm/scene.xml)
- [FB-V13 URDF](robots/fb/robot.urdf) · [FB-V13 constrained MuJoCo model](robots/fb/scene.xml)

Keep each robot's STL files beside the XML. Use the MuJoCo scene for closed-chain dynamics. A plain URDF loader shows the spanning tree without the additional pin constraints. CAD, manufacturing tolerances and printer projects stay in Engineering.
