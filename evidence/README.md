# Locomotion experiments

## Released controllers

These results are simulations using the final assembly-derived scenes. Each cell uses 30 six-second trials on the same held-out conditions. Travel speed is net displacement along the commanded X axis divided by the full six seconds, including for early falls. Columns show passes, falls and median signed speed or rotation across all trials.

| Command | HM-V3 | FB-V13 |
|---|---:|---:|
| Initial oscillator forward | 4 / 30 · 26 falls · 2.56 cm/s | 4 / 30 · 0 falls · 0.46 cm/s |
| Trail gait forward | 30 / 30 · 0 falls · 6.93 cm/s | 30 / 30 · 0 falls · 3.15 cm/s |
| Trail gait reverse | 29 / 30 · 1 fall · −4.55 cm/s | 30 / 30 · 0 falls · −6.22 cm/s |
| Pivot left | 27 / 30 · 0 falls · +2.21 rad | 28 / 30 · 2 falls · +2.13 rad |
| Pivot right | 30 / 30 · 0 falls · −2.34 rad | 28 / 30 · 2 falls · −2.25 rad |
| Quick stride trial forward | 21 / 30 · 9 falls · 10.72 cm/s | 26 / 30 · 0 falls · 1.80 cm/s |
| Push-off | 30 / 30 · 162 ms median flight | 0 / 30 · 9 ms median flight |

[HM raw results](hm.csv) · [FB raw results](fb.csv) · [HM summary and scene hash](hm.json) · [FB summary and scene hash](fb.json)

A walk requires positive progress in the commanded direction above 5 mm/s and less than 0.9 rad total heading error. A pivot requires more than 0.05 rad in the requested direction. These thresholds measure direction response. They permit considerable drift. Every pass requires no fall and a sampled maximum pin gap ≤2 mm. A fall is triggered by the chassis up-axis projection dropping below 0.58 or height dropping below 55% of the initial height. Tilt and height are checked at 25 Hz. Force and pin gaps are sampled at 5 Hz and at a fall. Reported mechanical work and foot-center slip are proxies.

For push-off only, the CSV's flight and rise fields use the longest **completed** airborne interval, sampled every 2 ms between support and recontact. Require at least 80 ms without any contact and 8 mm whole-robot center-of-mass rise from takeoff. HM rose a median 27.5 mm. The other trials' fields measure coarse foot-contact loss and base-height change. A jump in this rigid model does not establish that gears, horns, power supply or printed joints can withstand landing. The board rejects this gait class.

## Search and selection

- Started with analytic, phase-offset leg motion constrained by the original mechanisms. Tuned multiple walking, quick, pivot and push-off families. [First search](trial1/) used a preliminary assembly and timing model. [Second search](trial2/) included discrete 25 Hz commands. A later tie-slot adjustment changed the scene digest. All candidates were screened again on the released geometry and control rate.
- Ran 1,569 CMA-ES generations and 779 PPO epochs on the training server. Stops used generation ceilings and plateau detection. [Multi-condition refinement](refine/) added 336 cross-entropy generations. [Fine sweeps](sweep/) varied amplitude and cadence across 45 combinations. The server work finished well within six hours total. Earlier snapshots retain their original model identifiers, parameters, histories and checkpoints. They are research records for candidate generation.
- Ranked against a nominal condition and seeds 13401–13423. Nominal stability and number of falls come first, then direction success and finally reward, which includes lateral, slip and work penalties. The released test set uses seeds 927000–927029. The straight controller and pivot were selected separately. A simultaneous command blends them. Policy stride is a separate learned option. The matched CMA and PPO branches from seed 221 in each summary show that added PPO epochs did not consistently improve generalization.
- Perturbations include independent link mass and inertia scaling from 92% to 108%, friction from 70% to 128% of the selected coefficient, mild grade from horizontal acceleration within ±0.15 m/s², torque scaling from 81% to 102%, gear deadband up to 0.006 rad and slew limits from 3.65 to 4.2 rad/s. These are assumed ranges. Rigid contact on a plane does not predict carpet, deformable soles or battery sag.

## Stress tests

[240 additional eight-second runs](challenges.csv) used seeds 92001–92020, retaining the default controllers. Straight travel requires 40 mm progress and under 1 rad heading error. A threshold pass also requires the rear edge of both modeled soles beyond the far edge of the bar. An arc requires 40 mm forward progress and positive turn above 0.05 rad. The same fall and closure checks apply.

| Challenge | HM passes / 20 | FB passes / 20 |
|---|---:|---:|
| Low grip, nominal coefficient 0.42 | 20 | 8 |
| High grip, nominal coefficient 1.12 | 18 | 20 |
| Extra 100 g at the chassis center of mass | 19 | 20 |
| Added uphill acceleration of 0.34 m/s² | 18 | 20 |
| 3 mm high, 30 mm deep crossbar | 19 | 0 |
| Full forward plus 45% left | 10 | 12 |

Prefer separate turns when steering. These robots can slip and skid. An obstacle in the simulator is a physical contact, with steering left to the driver.

[Four further FB searches](terrain/) used 35 generations each. On [fresh paired conditions](specialists.csv), the low-grip variants passed 28 and 29 out of 30, against 16 for the standard gait. The second variant reached 1.37 cm/s median. Load **Low grip** in Environment and **FB · low grip trial** in the gait selector, or import [the combined setup](../examples/fb/low-grip.json). Both threshold variants remained at 0/30. The specialist comparison uses seeds 824500–824529. The two variants share the same baseline runs.

## Alternating support

The FB Trail gait travels forward largely by shuffling. Optimizing travel alone rewarded that behavior. A [second experiment](support.csv) measures contact swaps and how often each foot supports the free body alone. The new [Reciprocal stride](../examples/fb/alternating.json) gives FB a distinct walking option. It is bundled with the workstation and can be stored on the board from Control. It remains a bench-unverified experimental controller.

[Six initial searches](steps/) evolved command harmonics for 68 generations each, rewarding balanced single-foot time while penalizing slip, flight and lateral drift. A forward-only candidate fell in 27 of 30 reverse trials. [Five more searches](reverse/) used 48 generations each to adjust signed command features for reverse travel while preserving the full-forward output. We ranked the resulting pairs on 20 validation seeds per direction by fewest falls, weaker-direction pass count, combined pass count and reward. [The final report](support.json) uses 30 additional seeds per direction, 438200–438229.

| Controller | Forward passes · falls | Median speed | Reverse passes · falls | Median speed |
|---|---:|---:|---:|---:|
| HM Trail gait | 27 · 3 | 7.74 cm/s | 30 · 0 | 4.86 cm/s |
| FB Trail gait | 0 · 0 | 3.14 cm/s | 30 · 0 | 6.27 cm/s |
| FB Reciprocal stride | 30 · 0 | 3.83 cm/s | 29 · 1 | 10.59 cm/s |

Each six-second pass requires speed above 1 cm/s in the commanded direction, final heading error below 1 rad, no fall, sampled pin gap ≤2 mm, at least nine side changes between single-support samples, and more than 15% of all ticks on **each** foot alone. Speed here is positive in the commanded direction. The FB forward median went from 4 to 34 support changes and from 3.3% to 59.3% on the balanced support metric (twice the smaller single-support fraction). In the live display the percentage uses the sum over both feet, calculated over the last two seconds of displayed samples. Contact can flicker and sole slip remains significant. Performance on this new sample can differ from the earlier travel tests.

## Repeat a study

Use a disposable checkout. Publishing regenerates the factory profiles and results. Comparing some seeds across processors or MuJoCo versions may reveal differences because contacts are sensitive to rounding.

```sh
.venv/bin/python -m tools.select evidence/trial1 evidence/trial2 evidence/refine evidence/sweep --publish
.venv/bin/python -m tools.challenge
.venv/bin/python -m tools.assess_terrain
.venv/bin/python -m tools.evaluate_steps
```

For a new campaign, run `.venv/bin/python -m tools.campaign .work/study --hours 1 --workers 4 --limit 60`. Reuse its directory to resume within the original elapsed-time budget. Create `.work/study/stop` to stop after the current epoch, and remove that file to resume. Start with a fresh directory if the model changes. The bundled snapshots suffice to replay selection on the final robot. Recreating earlier training exactly would require the earlier assemblies and simulator versions.
