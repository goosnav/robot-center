# Robot Designer

Use **Design** on the home screen or launch with `./robot-center --design`. On a Mac, double-click **Robot Designer.command**. Desktop and narrow browser layouts share the same local station. The initial installation needs internet access for dependencies. After setup, searches and simulations use this computer alone.

## Start with a question

**What can two motors do in a 14 × 12 × 12 inch envelope?** Choose Two-motor walker. Leave the motor count at 2, choose Auto for legs and linkage and set a minimum travel distance and a time. For an entirely open choice of drive base and components, try Open search. Choose a material to require it. Choose Auto to include alternatives in the search.

**What would it take to carry something around a corner?** Choose Two-arm carry. Inspect the yellow object, two grippers and support posts. Press Simulate. Scrub through engagement, lifting, transport and release. Choose Balance to see floor contacts and the robot mass center, Electronics to inspect the power and computer packages, and Workspace to see sampled tool motion relative to the chassis. Try a heavier payload or switch to tracks. The Walking manipulator preset uses a six-legged base.

**Will a particular mechanism work?** Start in Design. Drag the dimension handles, isolate a leg or arm and select a part to inspect its dimensions. Choose Fixed for dimensions that must stay unchanged or Range to set explicit bounds. The first geometry preview uses one concrete arrangement when a selector is automatic. A search can replace that arrangement. A geometry preview has no task result. Simulate applies the controller under gravity.

### Requirements

- Display lengths start in inches. Switching units changes displayed values and the STEP and drawing units. JSON, URDF and MuJoCo use metres, kilograms, seconds and radians. Slope uses degrees and runtime uses minutes. A zero optional limit leaves that check unconstrained.
- Size limits apply to the robot in its chassis frame. Simulation samples the swept envelope every 40 ms. Clearance measures the lowest chassis corner above the floor. The speed requirement measures final horizontal displacement divided by elapsed time.
- Each arm uses two positioning drives and one grasp drive. Differential wheels and tracks require two additional drives. Walkers have 2, 4, 6 or 8 legs with shared drive options. Serial telescoping legs can use extra powered extensions. A single shared drive cannot independently steer. The interleaved two-leg feet favor stability and can resist turning. Try Six-legged turn to study differential motion.
- Use the gear beside a component to edit its assumptions for this concept. Electronics packing checks orthogonal orientations with room between the packages and walls. The motor check reserves aggregate volume. Inspect connectors, harness, heat paths and motor mounts separately.
- Copy active environment takes a snapshot of gravity, friction and obstacles from Environment. A ramp uses an inclined plate. Slope tilts gravity relative to the course. Threshold adds a raised bar across the path.
- Travel checks progress, heading, lateral drift and falls. Turning requires at least 0.25 radians of positive heading change and the selected displacement. Jump requires a rise, at least 0.03 seconds of flight and ground contact at the end.
- Reach measures tool radius. Pick and place transfers a load from 55% to 90% of nominal reach. Carry uses a clockwise 0.36 radian arc with the load on the left. The default object is 0.08 kg. The test checks actual contacts, simultaneous grasp while moving, destination support and release. An optional maximum error further tightens placement tolerance.

## Analyze the mechanism

Choose **Two-arm carry** and open **Analysis**. Set the first shoulder to 25°. The orange point marks the tool center. The blue outline shows the workspace allowed by joint travel. **Isolate** hides the rest of the assembly. Change the reach in Design and reopen Analysis to see the revised lengths in the equations. To analyze a search result, first open it for editing in Compare.

- **Forward kinematics** maps joint coordinates to a position. Coordinates start at the chassis center with +X forward, +Y left and +Z up. This arm holds X fixed and moves in YZ. The gripper has a separate contact drive. The serial and parallelogram arms maintain a horizontal slide through different wrist constraints. The geared SCARA has a coupled elbow and a vertical slide.
- **Inverse kinematics** solves for the joint inputs. Select a position on the plot, or enter all three coordinates and choose **Solve target**. Try changing only X on the arm. The ring marks the target in 3D, the dot marks the achieved point, and the miss distance includes the fixed-axis error. **Use current** copies the achieved position back into the target fields. For two possible SCARA poses, move the shoulder toward the branch you want before solving. A position within 0.001 mm counts as reached in this geometry calculation.
- **Jacobian** gives the local change in the endpoint per unit change in each input. The table uses the units on the controls. The analytic equations use radians for angular differentiation. A singular pose loses an independent direction of motion to first order.
- **Equations** shows the relationship, the numbers from this pose and a short explanation. On a phone, tap **Equations** below the model. **Save .txt** saves this worked example. A saved design keeps the geometry and controller settings. The analysis pose is temporary.

On **Six-legged turn**, select a leg, move its drive and watch the other legs sharing that shaft. **Play gait** and the time slider integrate all the unloaded drive commands at 100 Hz. The equations include mounting phase, steering and speed limits. Jumping uses its launch delay and braking law. For synthesized linkages the sheet traces each new pin back to its parent bars. Inverse positioning refines local minima around the sampled foot cycle on the chosen assembly branch. On a powered telescoping leg, the plotted curve holds the current lift fixed and the inverse solve can adjust both inputs.

On wheels or tracks, select **Differential drive**. Set the left and right output rates or request speed and yaw. The plot predicts one second of ideal rolling. Saturated inverse commands preserve curvature by slowing both drives. Track scrub and slip change the actual path.

Analysis holds the chassis at its starting pose. It evaluates each mechanism separately, without checking collision, balance or payload support. **Simulate** starts a full physics trial from the concept's initial conditions, including the programmed task and any learned corrections. Analysis never commands hardware.

## Search and comparison

Explore runs one study at a time. Select 5 minutes, 1 hour, 8 hours or a custom budget of 1–86,400 seconds. Four local processes are the default. The scheduler reserves time for validation and can finish early. A batch already underway can run past a short budget. Pause and cancellation wait for the current worker batch. Resume returns to a saved generation. **Add selected budget** continues a completed study. Stop the station before moving its data directory.

Each generation explores discrete choices or refines dimensions and control parameters with CMA-ES. A MAP-Elites archive groups candidates by mechanism graph and achieved progress, retaining variants for task performance, mass and cost. Every third generation opens the discrete search again. The optional reinforcement learning route trains six bounded feedback coefficients with paired perturbations and episodic reward. It uses posture and heading on mobile bases and actuator feedback on fixed arms.

The **New graphs only** search starts with a crank and recursively attaches pairs of passive links. Genes choose the number of stages, pivot parents, anchor fractions, assembly branch and output attachment. A passive carriage guides the foot. Full-cycle sampling rejects unreachable and singular branches. Graph comparison ignores labels and dimensions and rejects topologies matching the built-in family references. This is bounded planar linkage synthesis. Its novelty test covers the library only. Klann and Jansen options are inspired arrangements.

Candidates are screened under nominal and perturbed conditions. Up to eight finalists are tested with five separate seeds that vary friction, body mass, available torque and payload. Articulated belt validation replaces the roller approximation on tracks. Select a trial in Compare to repeat that exact seeded condition. Two views track the bases separately. Motion paths show how far the robot traveled. The last 64 parent IDs are retained per candidate.

Hard violations remove a candidate from consideration. Feasible candidates are sorted by the lower endpoint of a 95% Wilson interval for task success, then by total electrical Wh across all attempts divided by successes, then by mass and cost. A 5/5 result has a lower endpoint of about 57%. Review failed trials and try additional seeds before relying on a score. Differences smaller than the uncertainty ranges may have little engineering significance.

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
| `parts.csv`, `report.json`, `SHA256SUMS` | Estimated assembly costs, inputs, calculated limits and archive checksums. |

For programmatic use, `GET /api/designs` returns defaults, component choices and the local library. Send a version 1 spec as JSON to `POST /api/designs/preview`, `/simulate`, `/save` or `/export` under that prefix. Simulation accepts an optional integer seed. Create a local study via `POST /api/studies` with spec, seed, seconds, workers, discovery and learning. Read `GET /api/studies/{id}` and send JSON to its pause, resume, extend or cancel actions. The generated model has no hardware lease or physical bus mapping. The existing HM and FB commissioning paths remain separate.

### Kinematics API

Send a JSON object containing `spec` to `POST /api/designs/analysis`. The response lists the available `parts` and returns the selected mechanism, controls, endpoint, trace, Jacobian, worked equations and a single MuJoCo frame with the same geometry order as preview. Use `part` to select `arm1`, `leg2` or `drive`. Display numbers count from one. Model joint IDs retain the original zero-based arm prefixes.

For forward positioning, pass `inputs` in the returned control order and SI units. For inverse positioning, pass `target` as three chassis coordinates in metres. Optional inputs guide branch selection. For a leg, `time` in seconds replaces both. For a differential base the input rates are rad/s and the target and returned point are [forward m/s, yaw rad/s, 0]. Angular and linear misses stay separate. The display preference changes worksheet units only.

```json
{"spec":{"base":"fixed","arms":1,"motors":3,"armType":"parallel","task":"pick"},"part":"arm1","inputs":[0.2,0.01]}
```
