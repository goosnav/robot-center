# End Effectors

Start from a part, even if you have no robot yet. Open **End Effectors** in Robot Center or Robot Designer, double-click **End Effectors.command** on macOS or run `./robot-center --effectors`. The station prints the local URL. Use **Workpiece** to set dimensions in inches or millimeters, mass in grams, planned vertical acceleration and a load factor.

![MuJoCo replay with the part suspended between the two pads](effectors.jpg)

## Choose a grip

| Family | Part | Input | What the check measures |
|---|---|---|---|
| Parallel jaws | Square block or cylinder | One drive shared by two opposing slides | Entry, reserve, flex and contact during a pick and transfer |
| Radial jaws | Cylinder | One drive shared by three slides at 120° | Centered grip and sustained contact on all three pads |
| Vacuum cup | Flat face with space around the lip | External pressure differential and effective seal fraction | Estimated axial hold and available sealing land |

Switching families keeps the workpiece. If a three-jaw tool cannot hold the selected block, select a cylinder or use parallel jaws. **Tool** controls the structure, drive and flange. **Close** stops at nominal contact or the travel limit. Hide **Part** to sweep the full stroke. This slider is a geometric check.

Try a 1.25 in square block weighing 50 g. Enter **15 N** for **Max clamp**. The default drive would exert a total of 19.25 N across both pads. Choose **Size to part** to find alternatives, then **Test grip** to watch a free block move through friction and contact. Use the chart or the phase buttons to replay the moment of transfer. Set the limit to zero to disable that check. A limit rejects overly strong concepts. It does not throttle a motor or predict crushing.

## How sizing compares designs

The jaw search varies entry gap, closing reserve, pad length, finger projection, thickness and effective pinion radius across a finite grid. It holds the part, stock, flange, torque, efficiency and friction fixed. A first pass checks clearance, force, strength and elastic deflection. The **Compact** alternative uses the lightest compiled assembly among eight candidates shortlisted by approximate stock volume. The others favor stiffness or clearance. A cup search varies nominal diameter in 1 mm increments from 5 to 90 mm.

For each distinct jaw finalist, MuJoCo tests the specified part, a 20% reduction in friction and a 10% increase in mass separately. Cases outside the input limits are skipped. Ranking prioritizes a successful nominal transfer, then success count, mean positive jaw work across successful cycles, mass and estimated cost. The dialog shows nominal work. This integrates positive mechanical actuator power over the cycle. Electrical holding current, vacuum generation and moving the carriage are excluded. Small work differences may be solver dependent. The search only compares the sampled designs.

The simulated carriage lifts 40 mm, translates 60 mm, lowers, releases and retracts. The minimum commanded peak acceleration is 0.25 m/s². The part has a free joint. A passing cycle requires at least 36 mm rise, all pads loaded through translation, drift no greater than 4 mm or one quarter pad length (whichever is smaller), contact penetration no greater than half the lining, and a released, settled part within 3 mm of the target. A specified clamp limit applies throughout. The recorded traces use separate peak scales. A rigid contact trial can succeed while the factored estimate fails. Read both checks.

## Equations and assumptions

- With mass *m*, acceleration *a* and load factor *s*, required axial force is *s m (9.81 + a)*. The trial uses the actual input mass.
- With torque *τ*, efficiency *η* and effective pitch radius *r*, the total jaw normal force is *τ η / r*. Axial hold is that force times the dry friction coefficient. A single drive moves all jaws through ideal synchronizing constraints. Radius describes the effective transmission. Housing and gear fit require separate design.
- A finger is a rectangular cantilever loaded at pad center. With width *b*, thickness *t*, span *L*, per-jaw load *N* and elastic modulus *E*, the second moment is *I = bt³ / 12*. Root stress is *NLt / (2I)*. Tip deflection is *NL³ / (3EI)*. The printed-stock estimates use Designer’s effective densities and moduli. Inspect actual print orientation and pad pressure before choosing stock.
- For vacuum, the [theoretical force relation](https://www.schmalz.com/en/support/know-how/glossary/holding-force) uses pressure difference times effective area. This model multiplies nominal disk area by the seal fraction. It assumes a flat, airtight face. Leakage, peel, shear, pump flow and cup deformation need measurements. There is no simulated adhesion.
- The horizontal wrist moment uses gravity times the sum of tool and part mass moments about the flange. The workpiece center lies between the pads or half a part height below the cup. The robot reach task uses a point load at the tool center.

## Save and mount

**Save** stores an independent snapshot in the station’s `designer/effectors` folder. Changing a saved design and saving again creates a version. The current valid draft also stays in the browser. **Open** accepts an exported `effector.json`. **Undo** restores earlier edits in the current page.

**Mount** previews the selected tool on the current compatible robot or a new five-axis serial or six-axis parallel arm. The new-arm path saves the previous robot draft. A robot stores a copy, so library changes cannot silently change a study. On paired arms the same tool is mounted twice. A powered jaw assembly uses one additional motor per arm. Vacuum uses no onboard motor. Automatic counts stay automatic. Exact totals change by the tool drive count. Review any motor ranges before evolving.

The tool center replaces the instrument tip in forward and inverse kinematics. On a parallel arm the mount dialog shifts the reach target by the change in projection to keep the platform in its prior position. Positioning tests leave jaws open and vacuum off. The legacy three-drive pick and carry arms retain their integrated grippers. The tool bench is independent of physical control.

**BOM** exports line quantities, masses and estimated costs. The assembled BOM counts wrist adapters as robot structure and tools separately. **Export** includes editable JSON, STEP envelopes, a reference drawing, solid and pivot tables, URDF and coupling data, MJCF and the report. Jaw packages include a replay or a reason the test could not run. Tool local +Y runs from the flange toward the part. Screw heads mark a four-point M3 pattern. Machined holes, internal transmission, thread engagement, tolerances, wiring and pressure plumbing remain fabrication work. Nothing in this workspace commands a physical tool.

## Reproduce the checks

Run `.venv/bin/python -m tools.check_effectors` after installation. It compares the three preset searches and runs the three tools on serial arms with four, five and six axes and on a parallel arm, each with seeds 0–4. The reach test uses a nominal 40 g load, 0.19 m reach and ±3 mm target spread.

For browser acceptance start a disposable station with `ROBOT_CENTER_DATA="$(mktemp -d)" ./robot-center --effectors --no-browser --port 8770`. Run `node web/tests/effectors.mjs http://127.0.0.1:8770` from another terminal. It saves a tool, tests both successful and failed transfers, checks downloads and phone widths, and mounts the design on a serial arm.
