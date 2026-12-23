# Locomotion experiments

## Released controllers

Each cell summarizes 30 six-second simulations on randomized terrain and model conditions. The table gives passes, falls and median signed speed or rotation across all runs. Forward means toward the roll mounts for both FB editions. Each folder contains the model hash and controller IDs used to generate the results.

| Command | HM-V1 | FB-V12 | HM-V3 | FB-V13 |
|---|---:|---:|---:|---:|
| Initial controller forward | 25 · 5 falls · 4.40 cm/s | 30 · 0 falls · 0.71 cm/s | 4 · 26 falls · 2.56 cm/s | 30 · 0 falls · 0.93 cm/s |
| Trail gait forward | 30 · 0 falls · 10.80 cm/s | 27 · 3 falls · 9.69 cm/s | 30 · 0 falls · 6.93 cm/s | 30 · 0 falls · 6.29 cm/s |
| Trail gait reverse | 30 · 0 falls · -8.30 cm/s | 25 · 5 falls · -5.48 cm/s | 29 · 1 fall · -4.55 cm/s | 30 · 0 falls · -3.18 cm/s |
| Pivot left | 27 · 0 falls · +0.84 rad | 30 · 0 falls · +0.16 rad | 27 · 0 falls · +2.21 rad | 29 · 1 fall · +2.20 rad |
| Pivot right | 27 · 0 falls · -0.82 rad | 30 · 0 falls · -0.40 rad | 30 · 0 falls · -2.34 rad | 30 · 0 falls · -2.33 rad |
| Quick stride trial forward | 29 · 1 fall · 11.54 cm/s | 19 · 9 falls · 11.24 cm/s | 21 · 9 falls · 10.72 cm/s | 30 · 0 falls · 7.06 cm/s |
| Push-off | 30 · 0 falls · 147 ms | 0 · 10 falls · 16 ms | 30 · 0 falls · 162 ms | 0 · 0 falls · 9 ms |

[HM-V1 trials](hm-original.csv) [summary](hm-original.json) · [FB-V12 trials](fb-original.csv) [summary](fb-original.json) · [HM-V3 trials](hm.csv) [summary](hm.json) · [FB-V13 trials](fb.csv) [summary](fb.json)

A walk requires positive progress in the commanded direction above 5 mm/s and less than 0.9 rad total heading error. A pivot requires more than 0.05 rad in the requested direction. These thresholds measure direction response. They permit considerable drift. Every pass requires no fall and a sampled maximum pin gap ≤2 mm. A fall is triggered by the chassis up-axis projection dropping below 0.58 or height dropping below 55% of the initial height. Tilt and height are checked at 25 Hz. Force and pin gaps are sampled at 5 Hz and at a fall. Reported mechanical work and foot-center slip are proxies.

For push-off only, the CSV's flight and rise fields use the longest **completed** airborne interval, sampled every 2 ms between support and recontact. Require at least 80 ms without any contact and 8 mm whole-robot center-of-mass rise from takeoff. Flight in the table is the median of that interval. Both HM profiles passed this test. Neither FB profile did. The other trials' fields measure coarse foot-contact loss and base-height change. A jump in this rigid model does not establish that gears, horns, power supply or printed joints can withstand landing. The board rejects this gait class.

## Saved assemblies

The [original-model searches](originals/) use separate dynamics for each mechanism. HM-V1 uses the distance candidate from HM-V3 after testing on the original runners, and a lower-rate pivot. FB-V12 keeps the asymmetric leg placement of the saved assembly. For both robots we searched oscillator parameters for 42 generations per start, then tried FB residual policies for gait and yaw. A further ten FB searches focused on alternating single support, followed by independent reverse adjustments. Six refinements adjusted bias and sinusoidal features for each direction separately. A full-scale request in the opposite direction cancels the adjustment.

Candidates were screened on nominal and randomized trials beginning at 13401. The final FB refinements were ranked on nominal stability and seeds 51340–51369. [The release map](originals/release.json) identifies the shipped choices. The original FB final comparison uses a fresh set of seeds 931200–931229. The other three editions use 927000–927029. The stress and support studies are supplemental comparisons.

## Print revision searches

- Started with analytic, phase-offset leg motion constrained by the original mechanisms. Tuned multiple walking, quick, pivot and push-off families. [First search](trial1/) used a preliminary assembly and timing model. [Second search](trial2/) included discrete 25 Hz commands. A later tie-slot adjustment changed the scene digest. All candidates were screened again on the released geometry and control rate.
- Ran 1,569 CMA-ES generations and 779 PPO epochs on the training server. Stops used generation ceilings and plateau detection. [Multi-condition refinement](refine/) added 336 cross-entropy generations. [Fine sweeps](sweep/) varied amplitude and cadence across 45 combinations. The server work finished well within six hours total. Earlier snapshots retain their original model identifiers, parameters, histories and checkpoints. They are research records for candidate generation.
- Ranked against a nominal condition and seeds 13401–13423. Nominal stability and number of falls come first, then direction success and finally reward, which includes lateral, slip and work penalties. The print revisions use seeds 927000–927029. The straight controller and pivot were selected separately. A simultaneous command blends them. Policy stride is a separate learned option. The matched CMA and PPO branches from seed 221 in the print summaries show that added PPO epochs did not consistently improve generalization.
- Perturbations include independent link mass and inertia scaling from 92% to 108%, friction from 70% to 128% of the selected coefficient, mild grade from horizontal acceleration within ±0.15 m/s², torque scaling from 81% to 102%, gear deadband up to 0.006 rad and slew limits from 3.65 to 4.2 rad/s. These are assumed ranges. Rigid contact on a plane does not predict carpet, deformable soles or battery sag.

## Stress tests

[480 additional eight-second runs](challenges.csv) used seeds 92001–92020, retaining the default controllers. Straight travel requires 40 mm progress and under 1 rad heading error. A threshold pass also requires the rear edge of both modeled soles beyond the far edge of the bar. An arc requires 40 mm forward progress and positive turn above 0.05 rad. The same fall and closure checks apply.

| Challenge | HM-V1 | FB-V12 | HM-V3 | FB-V13 |
|---|---:|---:|---:|---:|
| Low grip, friction 0.42 | 20 | 12 | 20 | 18 |
| High grip, friction 1.12 | 17 | 14 | 18 | 20 |
| Extra 100 g at chassis center of mass | 18 | 16 | 19 | 20 |
| Uphill acceleration of 0.34 m/s² | 16 | 5 | 18 | 20 |
| 3 mm high, 30 mm deep crossbar | 20 | 0 | 19 | 3 |
| Full forward plus 45% left | 6 | 14 | 10 | 6 |

Prefer separate turns when steering. These robots can slip and skid. An obstacle in the simulator is a physical contact, with steering left to the driver.

The corrected FB-V13 [terrain comparisons](specialists.csv) use seeds 824500–824529. On low grip, the two specialist variants passed 28 and 30 of 30 runs. The standard controller passed 29. On the crossbar they passed 1 and 7 of 30, against 10 for the standard controller. Later falls can occur after the crossing. See the per-run data for fall counts.

## Alternating support

The [contact study](support.csv) reports [30 more trials](support.json) in each direction per profile, starting at seed 438200. Each six-second pass requires speed above 1 cm/s in the commanded direction, final heading error below 1 rad, no fall, sampled pin gap ≤2 mm, at least nine changes of single-support side, and more than 15% of all ticks on each foot alone. The balanced fraction is twice the smaller single-support fraction. The live display sums both feet’s single-support samples over its last two seconds. Contact can flicker. Foot slip remains significant.

| Controller | Forward passes · falls | Reverse passes · falls |
|---|---:|---:|
| HM-V1 Trail gait | 29 · 1 | 30 · 0 |
| FB-V12 Trail gait | 27 · 2 | 24 · 5 |
| HM-V3 Trail gait | 27 · 3 | 30 · 0 |
| FB-V13 Trail gait | 30 · 0 | 0 · 0 |
| FB-V13 [Reciprocal stride](../examples/fb/alternating.json) | 30 · 0 | 29 · 1 |

FB-V13 can move in reverse with both feet sliding on the ground. Reciprocal stride improves alternating support. The original FB is especially sensitive to grade, obstacles and payload.

## Repeat a study

Run these commands in a disposable checkout. The contact solver can diverge across processors or MuJoCo versions. The first command evaluates the shipped releases. The others regenerate the obstacle and terrain comparisons.

```sh
.venv/bin/python -m tools.check_editions hm fb hm-original fb-original support
.venv/bin/python -m tools.challenge
.venv/bin/python -m tools.assess_terrain
```

To repeat the original model searches in order, run the following in a fresh copy. The last command replaces the original profiles and controller lists. Recheck all four scenes afterward.

```sh
for study in fit_originals fit_support recover_steps fit_return steady_fb release_originals; do
    .venv/bin/python -m "tools.$study" || exit 1
done
```

For a new campaign, run `.venv/bin/python -m tools.campaign .work/study --hours 1 --workers 4 --limit 60`. Reuse its directory to resume within the original elapsed-time budget. Create `.work/study/stop` to stop after the current epoch, and remove that file to resume. Start with a fresh directory if the model changes. The bundled snapshots suffice to replay selection on the final robot. Recreating earlier training exactly would require the earlier assemblies and simulator versions.
