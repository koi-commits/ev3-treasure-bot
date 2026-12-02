# Calibrated sweep recovery

## Failure accounting at 1f07eb9

The matched runs use realistic noise, three tyre placements per seed, and standard seeds 0–49 or held-out seeds 50–99. The instrumentation reproduces the archived paths for all 300 runs. Each run belongs to exactly one outcome. Never touched is a separate diagnostic and can overlap an outcome below.

| Exclusive outcome | Standard | Held-out |
|---|---:|---:|
| Delivered, strict | 1 | 0 |
| Delivered, within one marker side | 3 | 0 |
| Delivery unconfirmed | 1 | 0 |
| False delivered | 3 | 4 |
| Tyre pushed out | 12 | 13 |
| Robot left arena | 0 | 0 |
| Tyre lost and never recaptured | 10 | 12 |
| Marker never found | 28 | 28 |
| Boundary and map disagree | 60 | 62 |
| Blocked lane change | 25 | 29 |
| Localization failed | 7 | 2 |
| **Total** | **150** | **150** |

| Former “other” | Phase | Last rule that prevented progress | Standard | Held-out |
|---|---|---|---:|---:|
| Boundary and map disagree | `lane_emergency` | Detected white more than 90 mm from the mapped wall | 60 | 62 |
| Blocked lane change | `lane_change` | Two blocked lane entries, with the last fenced reverse making under 5 mm progress | 25 | 29 |
| Localization failed | `loc_drive` | No verified inward retreat for another survey | 6 | 2 |
| Localization failed | `seek` | Localization attempts exhausted | 1 | 0 |
| **Total** | | | **92** | **93** |

The never-touched counts were 34 and 32. No former “other” run ended in the right-guard odometry wait, a completed sweep, or a stand-alone blind-retreat cap. The grid sweep uses its own straight-line and emergency squaring logic. The diagnostic commit reproduces the archived benchmark. [Placement and fixed-scale tables](sweep-lab-calibration.md#step-1--calibrated-defaults)

## Printed paper and hardware corrections

The left and right motors are configured on C and B, respectively. The mission reads the ports from config through the hardware module. Both colour spots are 67 mm ahead of the axle, 32 mm off centre, and 7 mm above the floor. The simulator uses the measured floor and tape reflection of each spot. Its 2D geometry already represents the measured horizontal offsets.

The lab simulator profile models a centered white “1” on the 150 mm red square. The simulated glyph dimensions are an assumption because the print dimensions were unavailable. A short white run after genuine red on the same spot can still trigger braking, but is excluded from white-line fixes. Red geometry still comes from genuine red hits on either spot.

### Printed-paper rerun

Each completed cohort contains 150 runs. Coverage is shown for the random-noise cohorts. The fixed-scale runs omit the coverage sampler.

| Cohort | Placement | Runs | Strict deliveries | Never touched | Tyre out | Robot out | ≥1 wheel out | Coverage |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| standard | centre | 50 | 1 | 7 | 1 | 0 | 2 | 63.0% |
| standard | near_edge | 50 | 0 | 6 | 9 | 0 | 2 | 72.8% |
| standard | corner | 50 | 0 | 21 | 2 | 0 | 0 | 68.6% |
| standard | all | 150 | 1 | 34 | 12 | 0 | 4 | 68.1% |
| held-out | centre | 50 | 0 | 5 | 0 | 0 | 2 | 70.9% |
| held-out | near_edge | 50 | 0 | 9 | 9 | 0 | 2 | 69.2% |
| held-out | corner | 50 | 0 | 18 | 4 | 0 | 0 | 69.7% |
| held-out | all | 150 | 0 | 32 | 13 | 0 | 4 | 69.9% |
| 0.90 | all | 150 | 0 | 43 | 21 | 0 | 0 | — |
| 0.95 | all | 150 | 1 | 31 | 13 | 0 | 1 | — |
| 1.00 | all | 150 | 1 | 40 | 13 | 0 | 6 | — |
| 1.05 | all | 150 | 1 | 38 | 10 | 0 | 1 | — |
| 1.10 | all | 150 | 0 | 67 | 6 | 0 | 0 | — |

| Exclusive outcome | standard | held-out | 0.90 | 0.95 | 1.00 | 1.05 | 1.10 |
|---|---:|---:|---:|---:|---:|---:|---:|
| delivered (strict) | 1 | 0 | 0 | 1 | 1 | 1 | 0 |
| delivered (within MARKER_SIDE_MM) | 3 | 0 | 0 | 0 | 0 | 0 | 0 |
| delivery unconfirmed | 1 | 0 | 0 | 0 | 0 | 1 | 0 |
| false delivered | 3 | 4 | 2 | 1 | 2 | 0 | 1 |
| tyre pushed out | 12 | 13 | 21 | 13 | 13 | 10 | 6 |
| robot left arena | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| tyre lost and never recaptured | 10 | 12 | 8 | 10 | 12 | 10 | 2 |
| marker never found | 28 | 28 | 32 | 37 | 26 | 31 | 17 |
| timeout | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| crash/exception | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| blocked lane change | 25 | 29 | 9 | 24 | 31 | 28 | 13 |
| boundary / map disagreement | 60 | 62 | 47 | 49 | 56 | 63 | 34 |
| localization failed | 7 | 2 | 31 | 15 | 9 | 6 | 77 |
| **Total** | **150** | **150** | **150** | **150** | **150** | **150** | **150** |

| Former other | Phase | Terminal rule | standard | held-out | 0.90 | 0.95 | 1.00 | 1.05 | 1.10 |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|
| blocked lane change | lane_change | fenced retreat made less than 5 mm progress | 25 | 29 | 9 | 24 | 31 | 28 | 13 |
| boundary / map disagreement | lane_emergency | white observation exceeds map tolerance | 60 | 62 | 47 | 49 | 56 | 63 | 34 |
| localization failed | early_drop | reverse release fails rear or footprint guard | 0 | 0 | 1 | 3 | 1 | 2 | 5 |
| localization failed | loc_drive | no verified inward retreat for another survey | 6 | 2 | 5 | 7 | 8 | 4 | 69 |
| localization failed | loc_square | no verified inward retreat for another survey | 0 | 0 | 24 | 2 | 0 | 0 | 3 |
| localization failed | seek | localization attempts exhausted | 1 | 0 | 1 | 3 | 0 | 0 | 0 |
| **Total** | | | 92 | 93 | 87 | 88 | 96 | 97 | 124 |

## Group A calibration ablation

The reference is `f55de30`, with the 1100 × 730 mm arena, the measured plow and the original plain marker. Each row uses the same 300 realistic-noise starts, tyre positions, markers and calibration errors. Nominal wheel diameter and axle track stay at the Group A values of 55.5 and 104.0 mm in this experiment. The archived calibrated default also changed those nominal values to 54.7 and 103.7 mm.

- **a** changes the calibrated turn command to 90°/s at 200°/s² and enables the speed-dependent turn slip model. The Group A mock executed turns at 150°/s with 750°/s² acceleration.
- **b** adds 1.35° of clockwise yaw per completed in-place turn and applies the corresponding fraction to interrupted turns.
- **c** gives each reflection channel its measured floor and tape readings and its own threshold. With RGB-only sensing, no reflection reads reach the controller.
- **d** reads reflection for tape and RGB for red, replacing RGB-only sensing. The simulator models the extra reads in the sensor loop.
- **e** invalidates odometry after a right-guard escape. The full grid route uses its own boundary guard and does not call the right-guard edge follower. The matching rows share the same trajectories.
- **f** enables the calibrated reverse budgets of 160 mm net between line anchors and 120 mm while clearing a localized turn. The footprint and rear clearance checks run in every variant.

The `--ablation` switch in `tests/sweep_report.py` accepts `baseline`, a single letter, or a cumulative combination below. Add `--offset 50` for the held-out cohort. The “other” column retains the historical bucket for comparisons. Never touched can overlap the exclusive outcomes.

### One change at a time

| Variant | Seed set | Strict deliveries | Never touched | Other | Tyre out | Robot out |
|---|---|---:|---:|---:|---:|---:|
| Group A | standard | 17 | 16 | 59 | 16 | 0 |
| Group A | held-out | 13 | 16 | 49 | 22 | 0 |
| a · turn settings and speed slip | standard | 14 | 18 | 55 | 20 | 0 |
| a · turn settings and speed slip | held-out | 13 | 21 | 50 | 20 | 0 |
| b · clockwise bias | standard | 0 | 35 | 93 | 22 | 0 |
| b · clockwise bias | held-out | 5 | 28 | 79 | 16 | 0 |
| c · per-sensor calibration | standard | 17 | 16 | 59 | 16 | 0 |
| c · per-sensor calibration | held-out | 13 | 16 | 49 | 22 | 0 |
| d · dual sensing | standard | 4 | 26 | 63 | 12 | 0 |
| d · dual sensing | held-out | 7 | 26 | 58 | 14 | 0 |
| e · invalidate guard odometry | standard | 17 | 16 | 59 | 16 | 0 |
| e · invalidate guard odometry | held-out | 13 | 16 | 49 | 22 | 0 |
| f · blind retreat caps | standard | 15 | 16 | 58 | 19 | 0 |
| f · blind retreat caps | held-out | 8 | 16 | 49 | 20 | 0 |

### Cumulative changes

| Variant | Seed set | Strict deliveries | Never touched | Other | Tyre out | Robot out |
|---|---|---:|---:|---:|---:|---:|
| Group A | standard | 17 | 16 | 59 | 16 | 0 |
| Group A | held-out | 13 | 16 | 49 | 22 | 0 |
| a · turn settings and speed slip | standard | 14 | 18 | 55 | 20 | 0 |
| a · turn settings and speed slip | held-out | 13 | 21 | 50 | 20 | 0 |
| a + b | standard | 3 | 30 | 90 | 16 | 0 |
| a + b | held-out | 4 | 33 | 87 | 15 | 0 |
| a + b + c | standard | 3 | 30 | 90 | 16 | 0 |
| a + b + c | held-out | 4 | 33 | 87 | 15 | 0 |
| a + b + c + d | standard | 0 | 37 | 90 | 13 | 0 |
| a + b + c + d | held-out | 0 | 36 | 89 | 13 | 0 |
| a + b + c + d + e | standard | 0 | 37 | 90 | 13 | 0 |
| a + b + c + d + e | held-out | 0 | 36 | 89 | 13 | 0 |
| a + b + c + d + e + f | standard | 1 | 36 | 91 | 15 | 0 |
| a + b + c + d + e + f | held-out | 0 | 35 | 91 | 12 | 0 |

Clockwise bias explains most of the delivery loss in these matched runs. Adding it to the calibrated turn profile takes strict deliveries from 14 to 3 on standard seeds and from 13 to 4 on held-out seeds. The later dual-sensing step takes those counts to zero in both cohorts. A physical white tape hit at a location the map places more than 90 mm from the nearest wall accounts for most of the premature stops in the calibrated default.

## Guarded recovery experiments

These prospective cohorts use the printed paper and the measured lab dimensions. The recovery experiments use RGB for the search samples and retain the simulated 1.35° bias. Bias compensation subtracts the expected clockwise yaw from in-place commands of at least 10° and adds the observed fraction back to the odometry estimate. The blocked-lane experiment also tries a checked approach to the nearest reachable measured wall and retries the lane after a white-line square. If there is no usable anchor, it advances to the next lane. It allows four passes and continues searching for the paper after parking a captured tyre.

The waypoint experiment recalculates bearing and distance if a clearance retreat moved the axle. Widening which white hits could directly correct the map led to robot exits in the screening runs. The guarded trials below retain the stop for a fresh white hit that cannot be associated safely with a measured wall.

At archived commit `6d83146`, reproduce the bias-only trial with `python tests/sweep_report.py 'SENSE_MODE="rgb"' GRID_TURN_BIAS_COMPENSATION_DEG=1.35`. Add `GRID_REPLAN_BLOCKED_LANES=True GRID_PASSES=4` for the guarded lane retry. The waypoint variant was evaluated in a simulator checkout. The two exposed trial options are off by default. Each trial used the same 300 random-noise scenarios. The held-out seeds were reused for matched comparisons across trials. The fixed-scale table above applies to the default.

| Trial | Seed set | Strict deliveries | Never touched | Other | Tyre out | Robot out |
|---|---|---:|---:|---:|---:|---:|
| Measured-bias compensation | standard | 13 | 20 | 57 | 19 | 0 |
| Measured-bias compensation | held-out | 12 | 13 | 43 | 12 | 0 |
| Bias compensation and guarded lane retry | standard | 14 | 19 | 55 | 23 | 0 |
| Bias compensation and guarded lane retry | held-out | 15 | 11 | 41 | 17 | 0 |
| Guarded lane retry and waypoint re-aim | standard | 13 | 19 | 55 | 27 | 0 |
| Guarded lane retry and waypoint re-aim | held-out | 21 | 11 | 42 | 17 | 0 |

| Exclusive outcome | Measured-bias compensation, standard | Measured-bias compensation, held-out | Bias compensation and guarded lane retry, standard | Bias compensation and guarded lane retry, held-out | Guarded lane retry and waypoint re-aim, standard | Guarded lane retry and waypoint re-aim, held-out |
|---|---:|---:|---:|---:|---:|---:|
| delivered (strict) | 13 | 12 | 14 | 15 | 13 | 21 |
| delivered (within MARKER_SIDE_MM) | 1 | 1 | 1 | 1 | 1 | 0 |
| delivery unconfirmed | 0 | 0 | 0 | 0 | 0 | 0 |
| false delivered | 7 | 7 | 10 | 7 | 11 | 6 |
| tyre pushed out | 19 | 12 | 23 | 17 | 27 | 17 |
| robot left arena | 0 | 0 | 0 | 0 | 0 | 0 |
| tyre lost and never recaptured | 25 | 30 | 24 | 32 | 20 | 27 |
| marker never found | 28 | 45 | 23 | 37 | 23 | 37 |
| timeout | 0 | 0 | 0 | 0 | 0 | 0 |
| crash/exception | 0 | 0 | 0 | 0 | 0 | 0 |
| blocked lane change | 18 | 12 | 24 | 14 | 24 | 14 |
| boundary / map disagreement | 13 | 13 | 16 | 16 | 16 | 17 |
| contact without capture | 13 | 13 | 3 | 6 | 3 | 6 |
| localization failed | 12 | 5 | 12 | 5 | 12 | 5 |
| sweep finished without touch | 1 | 0 | 0 | 0 | 0 | 0 |
| **Total** | **150** | **150** | **150** | **150** | **150** | **150** |

The guarded lane retry clears the held-out delivery target and falls three deliveries short on the standard set. The waypoint trial raises held-out deliveries to 21 and pushes more tyres out on the standard set. Neither qualifies for the default. Marker First remains off.

### Fixed-scale endpoint screen for the guarded lane retry

| Fixed scale | Runs | Strict deliveries | Never touched | Tyre out | Robot out | ≥1 wheel out |
|---|---:|---:|---:|---:|---:|---:|
| 0.90 | 150 | 6 | 39 | 23 | 0 | 0 |
| 1.10 | 150 | 3 | 53 | 6 | 0 | 0 |

These screens used standard seeds. The complete five-scale table applies to the default above.
