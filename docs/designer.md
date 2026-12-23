# Robot Designer

Open **Designer** from Robot Center or launch with `./robot-center --design`. On a Mac, double-click **Robot Designer.command**. Desktop and narrow browser layouts share the same local station. The initial installation needs internet access for dependencies. After setup, searches and simulations use this computer alone.

The editor has its own `/designer` page. Opening it directly loads the design library and local draft without opening a robot profile, hardware session or control socket. A fresh browser opens a direct quadruped. Existing custom drafts and saved concepts remain available. Use **Open → New concept** for a fresh start or **Undo** to reverse a type change.

## Choose the mechanism

![Robot Designer showing the mechanism browser and boundary conditions](designer.jpg)

The illustrated choices load complete starting concepts. Use the **Mechanism** field to change a linkage on the current chassis. Use **Preset** for additional configurations such as a two-motor walker or a walking manipulator. Leg counts are paired from front to rear. Adding arms or changing the leg count switches motor allocation to automatic. Set an exact budget under **Motor budget & search ranges** after configuring the limbs.

| Mechanism | Driven joints per leg | Foot control |
|---|---:|---|
| Direct R–R–R | 3 | Hip roll about X, hip pitch and knee pitch about Y. Each leg can target X, Y and Z. |
| Parallel five-bar | 2 | Two independently driven hips, passive knees and a shared ankle pin. The two link branches close in the X/Z plane. Half-spacing is half the distance between hip shafts. |
| Wind walker | Shared crank | Jansen-inspired compound linkage with five pairs of passive links. The model uses a motorized input. Wind and sail forces are outside this model. |
| Parallel crank and other coupled designs | Configurable | One or more rotating shafts coordinate foot motion through the linkage. Telescopic legs can add a driven extension. |

For a direct or five-bar biped, choose **2 legs**. Four, six and eight legs use the same control convention. The two- and four-leg configurations have separate starting values for walking and running. Switching tasks retunes unlocked drive settings. Check constraints and use **Explore** after changing the geometry, material or number of legs. A five-bar biped adds a passive sprung sole. The direct biped has a rigid pad attached to the shank.

## Inspect a dynamic stride

Choose **Direct R–R–R → Run → Simulate**. The free chassis responds to gravity and contact. A walk or run can pass through single support, leave the ground and recover. The test never requires the center of mass to stay inside a static support polygon. The **Balance** layer shows floor contacts and center of mass for inspection.

![Direct leg run with measured contact timeline](designer-run.jpg)

- **Gait** shows one planned cycle. The stance fraction is the part of each cycle used to move the foot back. Trot alternates diagonals, pace groups each side, bound groups each pair, and ripple staggers feet. Right offset advances the right side. The stride field sets nominal stance travel. Direct legs multiply it by stride gain. The controller adds vertical push-off during a run. Geometry limits and speed saturation can change the actual path.
- **Simulate** records loads every 10 ms. Blue bars indicate loaded feet, dots indicate qualified forward plants, amber bands indicate completed flights and red marks body or side contact. L1 and R1 are the first pair. Select the chart, scrub time or play at 0.1× speed. **Next flight** pauses inside a completed airborne interval. Walk and run poses are recorded at 100 Hz for short trials and 50 Hz when the duration exceeds 8 seconds or the model exceeds 60,000 geometry samples. Other tasks use 25 Hz.
- **Walk** requires at least two completed forward steps per leg and at least 60 ms of exchanged support across the trial. Each step needs at least 30 ms of swing, 0.039 in of lift above both endpoints, 0.079 in of forward travel over ground and 0.039 in of forward travel relative to the base. These are classification thresholds at the scale of the starting designs. A sustained 50 ms body or side contact fails the gait check.
- **Run** adds at least two flights lasting 20 ms or more, each ending in a forward plant. The total flight count can exceed the number with qualifying landings. Both tasks also check travel, course, speed, obstacles, falls and simulation validity. **Travel only** preserves the legacy displacement test.
- **Analysis** solves for one leg in the chassis frame. Move each joint, solve an XYZ target or play the reference trajectory. The five-bar solution keeps the two branches connected, and the direct leg can also change Y. Compare that reference with the actual contacts after a physics trial.

## Start with a question

**What can two motors do in a 14 × 12 × 12 inch envelope?** Choose Two-motor walker. Leave the motor count at 2, choose Auto for legs and Automatic for the mechanism and set a minimum travel distance and a time. For an entirely open choice of drive base and components, try Open search. Choose a material to require it. Choose Auto to include alternatives in the search.

**What would it take to carry something around a corner?** Choose Two-arm carry. Inspect the yellow object, two grippers and support posts. Press Simulate. Scrub through engagement, lifting, transport and release. Choose Balance to see floor contacts and the robot mass center, Electronics to inspect the power and computer packages, and Workspace to see sampled tool motion relative to the chassis. Try a heavier payload or switch to tracks. The Walking manipulator preset uses a six-legged base.

**Will a particular mechanism work?** Start in **Geometry**. Drag the dimension handles, isolate a leg or arm and select a part to inspect its dimensions. Choose Fixed for dimensions that must stay unchanged or Range to set explicit bounds. The first geometry preview uses one concrete arrangement when a selector is automatic. A search can replace that arrangement. A geometry preview has no task result. Simulate applies the controller under gravity.

### Configuration

- Display lengths start in inches. Switching units changes displayed values and the STEP and drawing units. JSON, URDF and MuJoCo use metres, kilograms, seconds and radians. Slope uses degrees and runtime uses minutes. A zero optional limit leaves that check unconstrained.
- Size limits apply to the robot in its chassis frame. Simulation samples the swept envelope every 40 ms. Clearance measures the lowest chassis corner above the floor. The speed requirement measures final horizontal displacement divided by elapsed time.
- Each arm uses two positioning drives and one grasp drive. Differential wheels and tracks require two additional drives. Walkers have 2, 4, 6 or 8 legs with shared drive options. Serial telescoping legs can use extra powered extensions. A single shared drive cannot independently steer. The older crank designs with interleaved two-leg feet favor stability and can resist turning. Try Six-legged turn to study differential motion.
- Use the gear beside a component to edit its assumptions for this concept. Electronics packing checks orthogonal orientations with room between the packages and walls. The motor check reserves aggregate volume. Inspect connectors, harness, heat paths and motor mounts separately.
- **Copy last Center environment** uses the browser’s last snapshot of gravity, friction and obstacles from Environment. A ramp uses an inclined plate. Slope tilts gravity relative to the course. Threshold adds a raised bar across the path.
- Travel checks progress, heading, lateral drift and falls. Turning requires at least 0.25 radians of positive heading change and the selected displacement. Jump requires a rise, at least 0.03 seconds of flight and ground contact at the end.
- Reach measures tool radius. Pick and place transfers a load from 55% to 90% of nominal reach. Carry uses a clockwise 0.36 radian arc with the load on the left. The default object is 0.08 kg. The test checks actual contacts, simultaneous grasp while moving, destination support and release. An optional maximum error further tightens placement tolerance.

## Analyze the mechanism

Choose **Two-arm carry** and open **Analysis**. Set the first shoulder to 25°. The orange point marks the tool center. The blue outline shows the workspace allowed by joint travel. **Isolate** hides the rest of the assembly. Change the reach in Geometry and reopen Analysis to see the revised lengths in the equations. To analyze a search result, first open it for editing in Compare.

- **Forward kinematics** maps joint coordinates to a position. Coordinates start at the chassis center with +X forward, +Y left and +Z up. This arm holds X fixed and moves in YZ. The gripper has a separate contact drive. The serial and parallelogram arms maintain a horizontal slide through different wrist constraints. The geared SCARA has a coupled elbow and a vertical slide.
- **Inverse kinematics** solves for the joint inputs. Select a position on the plot, or enter all three coordinates and choose **Solve target**. Try changing only X on the arm. The ring marks the target in 3D, the dot marks the achieved point, and the miss distance includes the fixed-axis error. **Use current** copies the achieved position back into the target fields. For two possible SCARA poses, move the shoulder toward the branch you want before solving. A position within 0.001 mm counts as reached in this geometry calculation.
- **Jacobian** gives the local change in the endpoint per unit change in each input. The table uses the units on the controls. The analytic equations use radians for angular differentiation. A singular pose loses an independent direction of motion to first order.
- **Equations** shows the relationship, the numbers from this pose and a short explanation. On a phone, tap **Equations** below the model. **Save .txt** saves this worked example. A saved design keeps the geometry and controller settings. The analysis pose is temporary.

On **Six-legged turn**, select a leg, move its drive and watch the other legs sharing that shaft. **Play gait** and the time slider integrate all the unloaded drive commands at 100 Hz. The equations include mounting phase, steering and speed limits. Jumping uses its launch delay and braking law. For synthesized linkages the sheet traces each new pin back to its parent bars. Inverse positioning refines local minima around the sampled foot cycle on the chosen assembly branch. On a powered telescoping leg, the plotted curve holds the current lift fixed and the inverse solve can adjust both inputs.

On wheels or tracks, select **Differential drive**. Set the left and right output rates or request speed and yaw. The plot predicts one second of ideal rolling. Saturated inverse commands preserve curvature by slowing both drives. Track scrub and slip change the actual path.

Analysis holds the chassis at its starting pose. It evaluates each mechanism separately, without checking collision, balance or payload support. **Simulate** starts a full physics trial from the concept's initial conditions, including the programmed task and any learned corrections. Analysis never commands hardware.

## Search and comparison

**Explore** respects the selected leg family unless you choose **Vary linkage** or **New graphs only**. For an automatic walk or run search, the planner tests compatible direct and parallel starting points within motor, arm, leg and dimension constraints. The gait timing selector’s **Automatic** setting allows search over timing patterns. Candidate details include measured steps and flights. Older studies can be viewed and copied into new searches. The changed scoring model requires fresh validation.


Explore runs one study at a time. Select 5 minutes, 1 hour, 8 hours or a custom budget of 1–86,400 seconds. Four local processes are the default. The scheduler reserves time for validation and can finish early. A batch already underway can run past a short budget. Pause and cancellation wait for the current worker batch. Resume returns to a saved generation. **Add selected budget** continues a completed study. Stop the station before moving its data directory.

Each generation explores discrete choices or refines dimensions and control parameters with CMA-ES. A MAP-Elites archive groups candidates by mechanism graph and achieved progress, retaining variants for task performance, mass and cost. Every third generation opens the discrete search again. The optional reinforcement learning route trains six bounded feedback coefficients with paired perturbations and episodic reward. It uses posture and heading on mobile bases and actuator feedback on fixed arms.

The **New graphs only** search starts with a crank and recursively attaches pairs of passive links. Genes choose the number of stages, pivot parents, anchor fractions, assembly branch and output attachment. A passive carriage guides the foot. Full-cycle sampling rejects unreachable and singular branches. Graph comparison ignores labels and dimensions and rejects topologies matching the built-in family references. This is bounded planar linkage synthesis. Its novelty test covers the library only. Klann and Jansen options are inspired arrangements.

Candidates are screened under nominal and perturbed conditions. Up to eight finalists are tested with five separate seeds that vary friction, body mass, available torque and payload. Articulated belt validation replaces the roller approximation on tracks. Select a trial in Compare to repeat that exact seeded condition. Two views track the bases separately. Motion paths show how far the robot traveled. The last 64 parent IDs are retained per candidate.

Hard violations remove a candidate from consideration. Feasible candidates are sorted by the lower endpoint of a 95% Wilson interval for task success, then by total electrical Wh across all attempts divided by successes, then by mass and cost. A 5/5 result has a lower endpoint of about 57%. Review failed trials and try additional seeds before relying on a score. Differences smaller than the uncertainty ranges may have little engineering significance.

## Reference trials

[Download all 520 trial rows](../evidence/designer-gaits.csv). Reproduce them from the repository root with `.venv/bin/python -m tools.check_designer_gaits`. One trial is four simulated seconds with a 4.72 in travel target. Each configuration uses the same 45 flat-course seeds, 10 uphill seeds and 10 threshold seeds. Seeds perturb friction, body mass and available torque. The incline is 3° uphill. The threshold is a 0.118 in raised bar. A pass requires the task gates and no reported engineering violations.

| Leg type | Legs | Task | Flat | Uphill | Threshold | Median flat distance (in) | Median forward landings after flight on flat ground |
|---|---:|---|---:|---:|---:|---:|---:|
| Direct R–R–R | 2 | Walk | 45/45 | 10/10 | 9/10 | 9.11 | 0 |
| Direct R–R–R | 2 | Run | 43/45 | 5/10 | 8/10 | 17.44 | 12 |
| Direct R–R–R | 4 | Walk | 45/45 | 10/10 | 10/10 | 18.55 | 0 |
| Direct R–R–R | 4 | Run | 45/45 | 10/10 | 10/10 | 81.24 | 27 |
| Parallel five-bar | 2 | Walk | 45/45 | 10/10 | 9/10 | 12.65 | 0 |
| Parallel five-bar | 2 | Run | 45/45 | 10/10 | 0/10 | 22.70 | 35 |
| Parallel five-bar | 4 | Walk | 45/45 | 10/10 | 10/10 | 11.32 | 0 |
| Parallel five-bar | 4 | Run | 45/45 | 10/10 | 10/10 | 34.30 | 32 |

Both quadrupeds completed these particular tests. The five-bar biped fell in each running trial over the threshold. The direct biped lost flight or balance on half of the uphill runs. The table describes these presets under these conditions. It does not establish optimality or predict hardware reliability. The models use idealized transmission ratios, actuator saturation and lumped motor mass. High-frequency biped commands need bench measurements of tracking, load and heat.

## Estimation limits

| Quantity | Calculation and remaining checks |
|---|---|
| Structure | Round cantilever sizing iterates link weight, strength, stiffness, wall minimum and a load factor of 1.45. The default bending margin target is 2. Printed values assume an effective solid fraction and reduced modulus and strength. Check actual orientation, fatigue, fastener holes, tolerances and buckling on the selected stock. |
| Mass | The physics model assigns mass to generated solids and packed electronics. The chassis carries the remaining hardware and actuator mass. The estimate excludes the task payload. Moving motor placement and cable forces require further modeling. |
| Power | The model integrates estimated idle draw, winding loss proportional to squared actuator torque and positive shaft work. It assumes 75% shaft conversion, 90% supply conversion, no regeneration and 80% usable battery capacity. The tether model adds drag and a reach constraint. Temperature rise assumes 7 °C/W steady thermal resistance and needs bench measurement. |
| Cost | Component prices, stock usage, 18% material waste, drive and joint allowances in USD. Excludes labor, tooling, shipping and tax. |
| Uncertainty | Sensitivity bands use ±15% mass, ±25% cost, ±35% input power and ±40% stress. Runtime varies usable capacity and input power. These are assumed ranges, separate from the trial success interval. |

The [LX-16A](https://www.hiwonder.com/products/lx-16a) and [Pololu 25D](https://www.pololu.com/product/4845) entries use manufacturer references alongside estimates. The 25D uses a capped intermittent torque in the simulation. Confirm continuous output, current, actual speed, servo mode and thermal behavior. Bearings, guides and transmission constraints are idealized. Contact checks sample the modeled collision shapes. Real axles, assembly order and cable routing still require engineering review.

## Files and recovery

Save keeps an immutable local snapshot. Open restores one or imports JSON. Browser draft storage is per origin. Save before switching ports or browsers. Study checkpoints live under `designer/studies` in Robot Center's local data folder. The station recovers interrupted jobs as paused. A changed engine version requires a fresh study. The seed reproduces the candidate stream for the same completed generations. The number of generations within a time budget depends on the machine.

Edit a candidate as a new concept before exporting it. The package records a nominal simulation of the selected concept.

| File | Use |
|---|---|
| `design.json`, `requirements.json` | Reopen the resolved design or its original choices. |
| `kinematics.txt` | Reference inputs and worked equations for every arm, leg and differential drive on the resolved design. |
| `assembly.step`, `dimensions.svg`, `dimensions.csv`, `pivots.csv` | Named concept solids in the initial pose, orthographic views, local solid dimensions and world-space joint axes. The chassis is an envelope. Electronics inside it intentionally overlap that envelope. |
| `robot.urdf`, `constraints.json` | Joint tree, mimic relationships, drive metadata and supplemental loop constraints. |
| `scene.xml`, `controller.json`, `replay.json`, `replay.py` | Complete MuJoCo world, sampled commands, recorded poses and standalone playback. Run `python replay.py --check` in the extracted folder with matching MuJoCo and NumPy. On Mac use `mjpython replay.py` for a window. |
| `footfalls.csv` | Walking mechanisms include sampled support, forward step events and flight timing. |
| `parts.csv`, `report.json`, `SHA256SUMS` | Estimated assembly costs, inputs, calculated limits and archive checksums. |

For programmatic use, `GET /api/designs` returns backward-compatible defaults, `starts[linkage][task][leg_count]` with tuned geometry and timing, component choices and the local library. Send a version 1 spec as JSON to `POST /api/designs/preview`, `/simulate`, `/save` or `/export` under that prefix. Simulation accepts an optional integer seed. Create a local study via `POST /api/studies` with spec, seed, seconds, workers, discovery and learning. Read `GET /api/studies/{id}` and send JSON to its pause, resume, extend or cancel actions. The generated model has no hardware lease or physical bus mapping. The existing HM and FB commissioning paths remain separate.

### Kinematics API

Send a JSON object containing `spec` to `POST /api/designs/analysis`. The response lists the available `parts` and returns the selected mechanism, controls, endpoint, trace, Jacobian, worked equations and a single MuJoCo frame with the same geometry order as preview. Use `part` to select `arm1`, `leg2` or `drive`. Display numbers count from one. Model joint IDs retain the original zero-based arm prefixes.

For forward positioning, pass `inputs` in the returned control order and SI units. For inverse positioning, pass `target` as three chassis coordinates in metres. Optional inputs guide branch selection. For a leg, `time` in seconds replaces both. For a differential base the input rates are rad/s and the target and returned point are [forward m/s, yaw rad/s, 0]. Angular and linear misses stay separate. The display preference changes worksheet units only.

```json
{"spec":{"base":"fixed","arms":1,"motors":3,"armType":"parallel","task":"pick"},"part":"arm1","inputs":[0.2,0.01]}
```
