# Working with Robot Center

## Models and coordinates

Robot Center uses metres, kilograms, seconds and radians. The origin is the chassis reference. Positive X points forward, Y left and Z up. Side A is the right leg on HM and the left leg on FB. The FB roll hubs face the front. The compiler maps FB manufacturing coordinates (−X forward) to the navigation frame by rotating meshes, joints, inertial data and contact patches 180° about Z. Positive roll and crank rotations in the FB manufacturing frame appear about −X and −Y in navigation. Engine and board apply `forwardSign` once to translate a travel request into the underlying oscillator convention. Steering always uses +Z for left. Quaternions in the frame stream use w, x, y, z. The controller uses a signed drive angle relative to each calibrated neutral. The driver applies the measured horn sign and zero only at the hardware boundary.

The API uses **hm-original** and **fb-original** for the saved HM-V1 and FB-V12 assemblies, and **hm** and **fb** for the HM-V3 and FB-V13 print revisions. Each revision has its own run history, worlds, controller bundle and contact model. Gaits carry both a family ID and a revision. Board connections only accept print revisions.

Original CAD uses the saved display triangles at the assembly transforms. HM has 14 visible component instances, including both installed drive arms and both skis. The hidden stabilizer and spare ski stay hidden. FB has 67 visible instances including six housings, fourteen detailed pivot screws and the sixteen components of its computer assembly. The two cranks missing from the top-level display list use the referenced 021 part and its mirrored hand. The two FB leg poses are independently registered. The level contact patches retain the saved height difference between the feet. Materials are assigned for readability. These are articulated visual and physics models. Masses, inertia, foot contacts, drive limits and friction are estimates.

Each [robot folder](../robots) includes a link-local mesh per rigid body, a URDF, a MuJoCo scene, a profile with labels, neutral poses, axes and closure points, and a controller release keyed to the scene digest. The model compiler uses assembly transforms and estimates mass properties by piece, including the parallel-axis correction. The shells, hardware and cable loads have uncertain inertia. Power components are represented by fit envelopes. Relative paths keep the bundle portable.

The URDF is the open spanning tree. Its passive hinge angles are coupled by extra pin constraints in the MuJoCo file. Use the scene for dynamics. For inspection, [the analytical solver](../center/kinematics.py) intersects circles in the roll carrier's local plane and preserves the assembled branch. The equations run independently on the two sides. HM has two actuators, two loop closures and seven rigid bodies. FB has six actuators, six loop closures and nineteen bodies. Inspect a candidate with

```sh
.venv/bin/python -m mujoco.viewer --mjcf=robots/fb/scene.xml
```

The server omits rendering meshes during rollout and streams transforms. Rigid boxes approximate the soles and exterior contacts. It does not solve internal collisions between every CAD part. Model limits rely on sampled engineering clearances. Contact, damping, inertia and servo response still need identification on assembled hardware. A 2 ms MuJoCo step runs 20 times per control tick. Targets are quantized to 0.24° with a 4.2 rad/s slew ceiling. Nominal PD gains are 26 and 0.32, with a ±1.45 N·m actuator clamp. The force clamp is a simulation assumption. Continuous capacity requires bench testing.

## Experiments

[The shared oscillator](../center/gait.py) has frequency, stride, timing, trim and lift parameters. FB adds lateral roll and lead. A pivot controller supplies the steering component of normal walking. The separate pivot preset lets you tune turns directly. Direction commands span −1 to 1. PPO augments the oscillator with bounded corrections from a linear Gaussian actor over phase harmonics and command features. The optimization uses a value baseline, generalized advantage estimation, clipped likelihood ratios and multiple policy updates per batch. Only the mean correction is deployed. No camera or IMU is required for this open-loop policy.

CMA-ES evolves normalized parameters using covariance adaptation. The two methods run different numbers of rollouts per epoch. Use the recorded score, distance, turning, slip and falls together. Work is an estimate from sampled actuator effort and velocity. Neither controller senses a fall on the physical robot. Each UI epoch saves an atomic local checkpoint with its seed, world, model hash, best controller and optimizer state. Interrupted experiments can resume. A world edit applies to subsequent jobs.

### Remote execution

Use an existing SSH alias for a user account on a Linux machine with Python 3.12 and venv. Confirm normal host-key verification and noninteractive login. The default alias is `goosnav-server-001`. For another host, set `ROBOT_CENTER_SSH` in the shell used to start the station. Run `./tools/install-worker` once for a new server. It installs NumPy and MuJoCo under the account's `~/.local/share/robot-center/worker`. Select **Use remote training server**. Each job transfers only the numerical source, selected public profile, scene and job data over SSH. A remote worker waits for acknowledgment after each epoch. Loss of the desktop session stops progress and retains the last local checkpoint. Keep the station running.

## Verification and regeneration

After the first launch, run from this repository

```sh
.venv/bin/ruff check center tools tests brain
.venv/bin/python -m pytest -q
(cd web && npm run lint && npm run test:ui)
```

The UI smoke suite uses installed Chrome, disposable storage, a local simulation and a synthetic board. The serial tests use Unix pseudo-terminals. See [the experiments](../evidence/README.md) for evaluation commands. A public checkout is sufficient for simulation and training. A maintainer with the private assembly manifest may run `.venv/bin/python -m tools.models "$REVISION_DIR" hm` or substitute `fb`. A different scene digest intentionally drops the published controllers until revalidation.

## Use the controller on another machine

For a robot with its own motor layer, [run the differential drive example](portable.md). It needs the Python standard library and the [controller client](../brain/controller.py). It can be used independently of the simulator. See [board operations](../brain/OPERATIONS.md) for the two walker harnesses.

## Add a mechanism

1. Create a separate robot directory. Define rigid groups, units, neutral frames, mass/inertia, powered and passive axes, contact shapes and loop points. Supply matching local visual meshes and the URDF and MuJoCo forms. Use [the compiler](../tools/models.py) as the two worked examples.
2. Register the identifier in the Python profile allowlist, CLI and TypeScript robot selector and supply the labels, illustrated constraints and limits in Mechanics. Add the relevant solver and gait functions. Check the neutral pose, motion extrema, pin residuals, symmetry, mass properties and terrain contacts.
3. Start with simulation only. Before enabling a new board revision, add an explicit bus map, travel limits, calibration, provisioning and motor tests in [brain](../brain/). Rebuild the ARM image for a new board profile. There is no automatic CAD upload or generic actuator inference.
