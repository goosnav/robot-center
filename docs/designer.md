# Robot Designer

Open **Robot Designer** from Robot Center, go directly to `/designer` or run `./robot-center --design`. On a Mac, double-click **Robot Designer.command**. Installation needs internet access. The editor, searches and simulations run locally and work without a robot profile or hardware connection.

## Start with a motor budget

In **Robot type**, choose an illustrated preset or enter a short brief and press **Apply**. Applying a brief starts a fresh concept in your current units. Use **Undo** to restore the previous design.

![Six-legged radial spider with independent joint drives in Robot Designer](designer.jpg)

| Brief | Starting design |
|---|---|
| `serial 5 motor arm` | Stationary chain with turntable yaw, shoulder and elbow pitch, wrist pitch and axial tool roll |
| `6 motor arm` | Compare serial and parallel arms under the same motor budget |
| `parallel 6 motor arm` | Moving tool platform driven by six telescoping struts |
| `two serial arms with 4 motors each` | Two four-axis chains sharing a stationary chassis |
| `6 legged spider with 3 motors per leg` | Six legs with independent yaw, femur and knee drives, 18 motors total |
| `2 motor walker` | Two drives with leg count and mechanism open for search |

The brief field recognizes counts and mechanism names. Write arms as `[count] serial|parallel|Stewart N motor arm[s]` or `[count] serial|parallel|Stewart arms with N motors each`. For legs, use `[N legged] spider|walker|biped|quadruped|hexapod|octopod with M motors [per leg]`. Without **per leg**, the motor count on a walker means the total. Use digits or number words from one through eight. Enter material, dimensions, payload, terrain and task limits in their own fields. An unrecognized brief displays an error.

1. Set **Total motors** to an exact count, **Auto** or a **Range**. Set **Per leg** and **Per arm** separately to reserve drives or leave them on **Auto**. The total includes the base and every arm.
2. Choose leg and arm counts. Under **Base & limb ranges**, select a base or vary the counts within bounds. Legs can be automatic or paired from two to eight. Zero arms removes the arms. Use an arm range to compare counts from zero to two where the task allows.
3. Choose **Mechanism**, **Arm type** and task. For a mixed design, start with the radial spider, add one five-motor serial arm and allow 23 motors. A wheeled or tracked base with the same arm needs seven. A stationary arm needs only its own drives.
4. Open **Evolve** to inspect compatible allocations. The list checks counts and architecture. **Geometry** previews one arrangement. **Simulate** checks the task under gravity. **Evolve designs locally** searches across layouts and unlocked dimensions.

## Match the mechanism to the task

| Mechanism | Motor allocation | Motion |
|---|---|---|
| Radial spider | 3 per leg, 4/6/8 legs | The coxa yaws about a vertical shaft. The femur and tibia pitch in the rotating plane. Six legs on trot alternate tripods. |
| Direct R–R–R | 3 per leg | Hip roll and two pitch joints position the pad in XYZ. |
| Parallel five-bar | 2 per leg | Two powered hips, passive knees and a common ankle close the chain in XZ. The biped adds a sprung sole. |
| Wind walker and coupled cranks | Shared or individual drives | Rotating shafts drive passive links. The Jansen-inspired wind walker models a motorized input. Telescoping legs can add extension drives. |
| Spatial serial arm | 4–6 per arm | Four axes provide shoulder yaw, shoulder pitch, elbow pitch and wrist pitch. The fifth adds axial tool roll. The six-motor version inserts wrist yaw before that roll. |
| Stewart parallel arm | 6 per arm | Six driven struts constrain one platform. The commanded task scores tool positioning. |
| Serial, parallel or SCARA gripper | 3 per arm | Two positioning inputs and a grasp drive support pick and carry tasks. |

Open [End Effectors](effectors.md) to size and test a tool separately. Mount a copy on the spatial serial or Stewart arms. Each powered tool adds one motor to the total. **Edit tool** opens the mounted copy and **Detach** returns to the instrument tip.

**Reach** uses tool distance along +Y and height above the deck. Spatial arm presets start with a 40 g payload and **Spread ± XYZ** of 0.25 in. The nominal trial uses the center target. Seeded trials vary each coordinate within that half-width. A finite set of successful reaches gives evidence at the sampled points. Set spread to zero for a single target or a three-drive gripper.

**Pick and place** transfers a load between 55% and 90% of nominal reach. **Two-arm carry** shows the grippers engaging a shared object, lifting, moving and releasing it onto supports. Inspect simultaneous grasp and support in the replay. The **Walking manipulator** preset combines a six-legged base with two grippers.

**Geometry** lets you drag handles, isolate a limb and inspect individual parts. Choose **Vary**, **Fixed** or **Range** for each dimension. Changing serial link split, parallel anchor scale or spider coxa length changes the available workspace. Lengths start in inches. Switching units updates the display, drawings and STEP units. Internal lengths remain in metres. A zero optional maximum removes that limit.

## Inspect a dynamic stride

Choose **Running quadruped** and press **Simulate**. The free chassis responds to gravity and contact. A walk or run can pass through single support, leave the ground and recover. The **Balance** layer shows ground contacts and center of mass. The gait test permits the center of mass to move outside the support polygon.

![Direct leg run with measured contact timeline](designer-run.jpg)

- **Gait** shows one planned cycle. Stance moves the foot back and swing returns it. Trot alternates diagonals, pace groups each side, bound groups each pair and ripple staggers feet. Right offset advances one side. The controller adds push-off for a run. Joint stops and speed limits can change the path.
- **Simulate** samples loads every 10 ms. Blue bars mark loaded feet, dots mark forward plants, amber bands mark flights and red marks body or side contact. L1 and R1 are the front pair. Scrub time, play at 0.1× or pause with **Next flight**.
- **Walk** requires two forward steps per leg and 60 ms of exchanged support. A step needs 30 ms of swing, 0.039 in of lift above both endpoints, 0.079 in of forward travel over ground and 0.039 in relative to the base. Sustained body or side contact for 50 ms fails the check.
- **Run** also requires two airborne intervals of at least 20 ms each ending in a forward plant. Both tasks check distance, course, speed, obstacles, falls and simulation validity. **Travel only** tests displacement without the stepping requirements.
- **Turn** requires heading change of at least 0.25 rad and the selected displacement. A single shared drive cannot steer independently. **Jump** requires a rise, 30 ms of flight and a grounded finish.

Use **Copy last Center environment** for the last saved browser snapshot of gravity, friction and obstacles. Slope tilts gravity relative to the course. Threshold adds a raised bar. Simulation samples the swept envelope in the chassis frame every 40 ms. Clearance uses the lowest chassis corner and speed uses final horizontal displacement divided by elapsed time.

## Analyze a mechanism

Open **Analysis** and select an arm, leg or differential base. **Isolate** hides the rest of the assembly. The chassis frame has +X forward, +Y left and +Z up.

- **Forward kinematics** maps joint inputs to the endpoint. Move a spider's yaw joint and watch the entire pitch plane rotate. The Stewart solver follows the assembly branch from home as strut lengths change.
- **Inverse kinematics** takes a point on the plot or an XYZ target. Choose **Solve target** and compare the requested ring with the achieved dot. **Use current** copies the endpoint back to the target fields. Multiple poses can reach the same point. Joint limits and assembly constraints can leave residual error.
- **Jacobian** shows endpoint change per input. A singular pose loses an independent direction of first-order motion. **Equations** substitutes current dimensions and angles into the working equations. **Save .txt** saves this example.
- **Play gait** follows the unloaded foot reference. On coupled legs, watch all limbs sharing a shaft. For synthesized links the worksheet traces each pin to its parent bars. On wheels and tracks, **Differential drive** predicts one second of ideal rolling given shaft rates or requested speed and yaw.

Analysis holds the chassis fixed. Use **Simulate** for contacts, tracking error, balance and payload support. The analysis pose is temporary and never commands hardware.

### Arm workspace

Choose **Workspace** beside Fit or select an arm in **Analysis**. Switch between the front, side and top projections. Green samples carry the joint settings that produced each point. Selecting a dot restores the hidden coordinate and solves the target. Selecting a gap keeps the current depth. Gray indicates an unsampled region. Only areas excluded by geometric bounds are marked out of reach. Expand **Sampled ranges** for individual axis spans. The three extreme coordinates can belong to different poses.

The 3D cloud and projection share the same forward-kinematics samples. Stewart platforms use level tool poses. Check collisions, approach paths, deflection, payload and joint effort separately in simulation. Kinematic reach alone cannot certify a move.

![Generated arm with sampled workspace and forward kinematics](designer-workspace.jpg)

## Evolve and compare

Start with **Open → Evolved designs** for a completed search. Select a task to load the winning hardware and that task's control settings. **Simulate** uses nominal conditions. **Geometry** lets you edit the result and **BOM** lists its estimated parts. A live study also offers individual held-out replays in **Compare**.

For a new study, choose **Evolve**. Enter an exact motor budget or range. Expand **Limb counts & families** to set leg and arm counts. Per-limb allocations in Robot type still apply. Only the positioning and locomotion drives are available to the generator after any mounted tool motors have been counted.

| Search | Initial population |
|---|---|
| Evolve + compare | New mechanisms and compatible selected families. Use the family buttons to broaden the comparison. |
| From scratch | Randomize the initial joints, transmissions and unlocked dimensions. No reference limb is inserted. |
| Generated + starting design | Include one editable or reference chain among generated proposals. |
| Selected mechanisms | Refine dimensions and controls within the requested families. |
| Crank graphs only | Search passive link pairs, pivot parents, anchors, assembly branches and output points. Cycle checks reject singular proposals and graph matching excludes built-in planar duplicates. |

### What can change

- **Legs** have two main spans. Either can split around a compliant pitch, roll, twist or slide. Hip roll, knee bend, foot branches, spring rates, damping and pulley ratios can change. Choose one to three drives per leg or two side shafts across several pairs. A knee can carry a motor directly, use an elastic cable driven near the chassis, combine hip and drum travel through a differential, or follow the hip passively. In a single-drive leg the simulation determines actual stance and lift.
- **Positioning arms** have three to six motors per arm. Evolution changes axis order, rotary and linear joints, normalized link lengths, home angles, spring return, remote drive placement and up to two passive followers coupled to earlier hinges. Pick and carry retain their dedicated gripper controller. Remote arm drives assume an ideal transmission with motor mass on the deck.
- **Geometry** lets you edit generated joints, link splits, followers and springs after a search. Link weights on an arm redistribute its specified reach. **Compare** shows estimated motor mass beyond the hip or arm root across generated limbs. Moving mass influences dynamics. The ranking applies no bonus for a particular drive location.
- Generated mechanisms use bounded, repeated limb structures. The search does not synthesize arbitrary spatial loops, dissimilar legs on a single chassis, or physical slack and routing for individual ropes. Generated knee transmissions model an antagonistic pair with signed deflection, damping and elastic energy. Check bearings, cable routing, friction, pulley size, preload and fatigue on hardware. Generated legs use a 1 ms integration step and 100 Hz motor commands. Straight-line control on independently driven knees uses ideal heading feedback.

The search breeds descendants of successful mechanisms and admits unrelated proposals. Tournament selection samples individual skills. Mutation and crossover alter the topology and controller, and CMA-ES refines continuous dimensions. An archive preserves alternatives by joint graph, link proportions and progress. **Retained joint layouts** counts distinct graph fingerprints in the current archive. **Reinforcement learning** optionally tunes a six-coefficient feedback policy with paired perturbations. It runs locally.

### Evaluate the same hardware across tasks

Walkers default to walk, turn, run and jump. Keep one box checked for a single objective. The jump target starts at 0.25 in for a walking brief. Running requires at least two airborne phases ending in forward steps. Jumping requires ground contact before flight, 30 ms airborne, the requested rise and a landing. Turning requires 0.25 rad of heading change and the travel target. Wheeled and tracked bases test travel and turning. Reach tests include the requested target, a target 0.394 in farther away and one 0.394 in higher. Target spread adds the same sampled offset across competing designs for each condition.

Each case reuses the same geometry, mass distribution, gearing and motor count. Task-specific timing can evolve within user locks and ranges. A structural rejection skips simulation. A run exceeding a modeled limit fails that trial. Finalists also repeat the nominal case with their validation hardware. Ranking uses the weakest task pass rate across all six cases, then total completion, nominal passes, the mean per-task 95% Wilson lower endpoint on the five varied conditions and progress on incomplete tasks. Lower electrical Wh per completed task, mass and cost break ties. Energy includes failed attempts. The lower endpoints are descriptive, since tasks share conditions and the finalists are selected using the results.

Screening uses nominal and perturbed conditions. Up to eight finalists face five separate seeds varying friction, mass, torque, payload and requested target spread. Tracks use articulated belts for validation. In **Compare**, choose a task and Replay condition, inspect trial outcomes and lineage, then use **Edit A** or **Edit B** to keep that profile. A recommendation requires all selected trials to pass. Results are local search outcomes, with no guarantee of global optimality or physical performance.

The station runs one local study at a time with one to eight workers. A batch can overrun a short time budget. Pause and cancel wait for the current batch. Resume continues from a saved generation. **Add selected budget** extends a completed study. A seed reproduces the candidate sequence for the same completed generations. Machine speed affects how many generations fit a time budget.

### Reproduce the evaluation

Run `.venv/bin/python -m tools.check_joint_search` to reproduce the [six generated-limb studies](../evidence/joint-search.json). Each used seed 351709, eight designs per generation and five varied validation conditions plus a separate nominal check per task. The two-motor study ran for 24 generations. The others ran for 12. The script also rebuilds the winning designs with frame recording and checks 110 varied trial outcomes and energy values plus 22 nominal results. The six winners passed all 22 nominal tests. The table shows only the five varied conditions for each task. These flat-floor trials use the default terrain and a 0.25 in jump target. The arm carries 40 g with ±0.25 in target spread.

| Winning design | Walk | Turn | Run | Jump | Target / farther / higher |
|---|---|---|---|---|---|
| Two motors, four legs | 5/5 | 5/5 | 3/5 | 4/5 | — |
| Eight motors, four legs | 5/5 | 5/5 | 5/5 | 5/5 | — |
| Twelve motors, four legs | 5/5 | 5/5 | 5/5 | 5/5 | — |
| Five-motor arm | — | — | — | — | 5/5 · 5/5 · 5/5 |
| From scratch, eight motors and four legs | 5/5 | 5/5 | 5/5 | 5/5 | — |
| From scratch, five-motor arm | — | — | — | — | 5/5 · 5/5 · 5/5 |

The two-motor search retained the starting chain. Its controller missed the required flight landings in two runs and missed the jump gate once. The two fully randomized searches both selected descendants produced by crossover or mutation. Their results apply to these simulated loads and conditions.

- [Motor-constrained design searches](../evidence/designer-briefs.json) compare the first proposal and winner on shared validation seeds, including lineage and nominal BOM reconciliation. Run `.venv/bin/python -m tools.check_design_briefs` from the repository root.
- [Direct and five-bar gait trials](../evidence/designer-gaits.csv) cover flat ground, a 3° incline and a 0.118 in threshold. Run `.venv/bin/python -m tools.check_designer_gaits`. These rows describe the tested starting designs under the recorded simulation conditions.

## Generate a bill of materials

Open **BOM** for the current design or load a finalist from **Compare**. **Download BOM (.csv)** exports quantities, unit and line mass, unit and line prices, assumptions and totals. **Download geometry list (.csv)** groups fabricated solids by role, shape and full local XYZ dimensions in the display units. Both downloads work independently of the full model export. Check applied allowances and actual component fit before ordering.

Use the gear beside a component to edit assumptions for this concept. **Electronics** shows candidate board and power placements. Packing checks orthogonal orientations, wall clearances and aggregate volume for onboard drives. Verify external motor envelopes, fasteners, connectors, cable routes and heat paths on the intended hardware.

| Estimate | Model and limits |
|---|---|
| Structure | Round cantilever sizing iterates link weight, strength, stiffness and wall minimum using a 1.45 load factor. Printed stock uses an effective solid fraction and reduced strength and modulus. Check orientation, fatigue, holes and buckling. |
| Mass | Generated solids and electronics contribute mass. Spider and spatial serial drives place mass at their joints. Remaining actuator allowances reside in the chassis. Robot mass excludes task payload. |
| Power | Idle draw, torque-squared winding loss and positive shaft work use 75% shaft conversion, 90% supply conversion, 80% usable battery capacity and no regeneration. Thermal rise assumes 7 °C/W. Check actual current, continuous torque and heating. |
| Cost | USD estimates include components, stock, 18% material waste and drive and joint allowances. Labor, tooling, shipping and tax are excluded. |
| Sensitivity | The assumed bands are ±15% mass, ±25% cost, ±35% input power and ±40% stress. Runtime varies usable capacity and input power. These bands describe engineering assumptions separately from the success interval. |

## Files and recovery

**Save** creates a local snapshot. **Open** restores one or imports JSON. Browser drafts are per origin, so save before switching ports or browsers. Checkpoints live under `designer/studies` in Robot Center's data folder. Interrupted jobs recover as paused. Changed engine versions require fresh studies.

Export records a nominal simulation of the selected concept. The chassis is an envelope surrounding packed electronics. Generated geometry and material lists need engineering review before fabrication.

| Files | Contents |
|---|---|
| `design.json`, `requirements.json` | Resolved design and original choices |
| `kinematics.txt` | Worked equations for each arm, leg and differential drive |
| `assembly.step`, `dimensions.svg`, `dimensions.csv`, `pivots.csv` | Initial assembly, orthographic views, local solid dimensions and world-space joint axes |
| `robot.urdf`, `constraints.json` | Joint tree, drive metadata and supplemental loop constraints |
| `scene.xml`, `controller.json`, `replay.json`, `replay.py` | MuJoCo world, sampled commands, recorded poses and standalone playback |
| `footfalls.csv` | Walking support, step events and flight timing |
| `parts.csv`, `fabrication.csv` | Estimated BOM and grouped geometry list |
| `report.json`, `SHA256SUMS` | Inputs, calculated limits and archive checksums |

Run `python replay.py --check` in the extracted folder with matching MuJoCo and NumPy. On a Mac use `mjpython replay.py` for a window.

## Local API

`GET /api/designs` returns defaults, tuned starts, the component catalog and local library. Version 1 specs use metres, kilograms, seconds and radians. Slope uses degrees and runtime uses minutes.

Send the following body to `POST /api/designs/layouts` to enumerate possible six-motor positioning arms before geometric and physics checks.

```json
{"spec":{"base":"fixed","arms":1,"motors":6,"armType":"auto","task":"reach","width":0.145,"targetSpread":0.00635},"discovery":"families"}
```

Each response group includes `base`, `linkage`, `armType`, allocation `count` and compatible `motors` totals. Discovery accepts `discover` (default), `scratch`, `invent`, `families`, `both` (legacy) or `novel`. Set `motors`, `legs`, `armMotors` or `legMotors` to zero for automatic allocation. Use `ranges` for inclusive bounds on motors, legs or arms during evolution.

- Send a spec directly to `POST /api/designs/preview`, `/api/designs/simulate`, `/api/designs/save` or `/api/designs/export`. Simulation accepts an optional integer `seed` query parameter.
- Send `spec`, `seed`, `seconds`, `workers`, `discovery` and `learning` to `POST /api/studies`. Optional `tasks` is an array such as `["walk","turn","run","jump"]`. Set `jumpHeight` in metres. Replay with the candidate spec overlaid by the selected `profiles[].settings` and the recorded seed. Read `GET /api/studies/{id}` and use pause, resume, extend or cancel actions.
- Send `spec` and `part` (`arm1` or `arm2`) to `POST /api/designs/workspace` for sampled XYZ coordinates, joint inputs and outer bounds.
- Send `spec` and `part` to `POST /api/designs/analysis`. Select `arm1`, `leg2` or `drive`. Pass `inputs` in returned control order for forward positioning, `target` as three chassis coordinates for inverse positioning, or `time` in seconds for a leg trajectory. For a differential drive, inputs are shaft rates in rad/s and the target is [forward m/s, yaw rad/s, 0].

The designer has no physical bus mapping. HM and FB commissioning remain separate.
