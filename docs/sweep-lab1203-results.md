# Lab1203 sweep benchmark

Each cohort uses 150 runs across centre, near-edge and corner tyre placements. Standard seeds are 0–49 and held-out seeds are 50–99. All runs use the printed paper, the measured 1100 × 730 mm arena, realistic odometry noise, and the RGB lab profile.

The simulator applies 1.35° of physical clockwise bias in both variants. The reversed variant changes the controller's `TURN_BIAS_DIR` to `ccw` while leaving the simulated turn model fixed. The real residual direction is a lab measurement.

Run `python tests/sweep_report.py --jobs 2`. Add `--offset 50` for the held-out cohort, and pass `TURN_BIAS_DIR='"ccw"'` to reverse the correction.

| Correction | Seed set | Placement | Runs | Strict deliveries | Never touched | Tyre exits | Robot exits | ≥1 wheel out | Coverage |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|
| CW | Standard | centre | 50 | 8 | 3 | 8 | 0 | 0 | 76.6% |
| CW | Standard | near_edge | 50 | 5 | 3 | 10 | 0 | 0 | 80.6% |
| CW | Standard | corner | 50 | 1 | 13 | 5 | 0 | 1 | 79.2% |
| CW | Standard | all | 150 | 14 | 19 | 23 | 0 | 1 | 78.8% |
| CW | Held-out | centre | 50 | 9 | 2 | 4 | 0 | 0 | 78.8% |
| CW | Held-out | near_edge | 50 | 4 | 2 | 5 | 0 | 1 | 81.3% |
| CW | Held-out | corner | 50 | 2 | 7 | 8 | 0 | 0 | 78.8% |
| CW | Held-out | all | 150 | 15 | 11 | 17 | 0 | 1 | 79.6% |
| CCW | Standard | centre | 50 | 1 | 10 | 5 | 0 | 0 | 61.6% |
| CCW | Standard | near_edge | 50 | 0 | 9 | 10 | 0 | 0 | 66.5% |
| CCW | Standard | corner | 50 | 0 | 27 | 2 | 0 | 0 | 61.8% |
| CCW | Standard | all | 150 | 1 | 46 | 17 | 0 | 0 | 63.3% |
| CCW | Held-out | centre | 50 | 1 | 7 | 2 | 0 | 0 | 64.9% |
| CCW | Held-out | near_edge | 50 | 0 | 10 | 11 | 0 | 0 | 65.4% |
| CCW | Held-out | corner | 50 | 0 | 27 | 2 | 0 | 0 | 56.4% |
| CCW | Held-out | all | 150 | 1 | 44 | 15 | 0 | 0 | 62.2% |

Robot exits count both wheels simultaneously outside the tape. Never touched is a separate diagnostic and can overlap the exclusive outcomes below.

| Exclusive outcome | CW standard | CW held-out | CCW standard | CCW held-out |
|---|---:|---:|---:|---:|
| delivered (strict) | 14 | 15 | 1 | 1 |
| delivered (within MARKER_SIDE_MM) | 1 | 1 | 0 | 0 |
| delivery unconfirmed | 0 | 0 | 0 | 0 |
| false delivered | 10 | 7 | 3 | 2 |
| tyre pushed out | 23 | 17 | 17 | 15 |
| robot left arena | 0 | 0 | 0 | 0 |
| tyre lost and never recaptured | 24 | 32 | 11 | 8 |
| marker never found | 23 | 37 | 12 | 12 |
| timeout | 0 | 0 | 0 | 0 |
| crash/exception | 0 | 0 | 0 | 0 |
| other | 55 | 41 | 106 | 112 |
| **Total** | **150** | **150** | **150** | **150** |

| Other outcome | Phase | Terminal rule | CW standard | CW held-out | CCW standard | CCW held-out |
|---|---|---|---:|---:|---:|---:|
| blocked lane change | lane_change | fenced retreat made less than 5 mm progress | 24 | 14 | 33 | 47 |
| blocked lane change | lane_change | rear clearance below 5 mm | 0 | 0 | 1 | 0 |
| boundary / map disagreement | lane_emergency | white observation exceeds map tolerance | 16 | 16 | 62 | 57 |
| contact without capture | lane_emergency | available sweep passes exhausted | 2 | 0 | 0 | 0 |
| contact without capture | lane_square | available sweep passes exhausted | 1 | 6 | 0 | 0 |
| localization failed | early_drop | reverse release fails rear or footprint guard | 0 | 0 | 1 | 0 |
| localization failed | loc_drive | localization attempts exhausted | 0 | 0 | 0 | 1 |
| localization failed | loc_drive | no verified inward retreat for another survey | 5 | 5 | 7 | 7 |
| localization failed | loc_square | localization attempts exhausted | 3 | 0 | 1 | 0 |
| localization failed | loc_square | no verified inward retreat for another survey | 1 | 0 | 0 | 0 |
| localization failed | seek | localization attempts exhausted | 3 | 0 | 1 | 0 |
| **Total** | | | 55 | 41 | 106 | 112 |

## After the 2026-12-02 review fixes (CW correction)

These are the same commands and cohorts as above, run after fixes #1–#6: the arming gate, failed-turn detection, startup reverse bound, guarded blocked-lane re-anchor, guarded release, and fresh RIGHT press. The sim harness mirrors the left RGB calibration to the right side and marks it confirmed, so the arming gate passes in simulation.

| Seed set | Strict deliveries | Never touched | Tyre exits | Robot exits | ≥1 wheel out | Coverage |
|---|---:|---:|---:|---:|---:|---:|
| Standard (before → after) | 14 → 14 | 19 → 19 | 23 → 23 | 0 → 0 | 1 → 1 | 78.8% → 79% |
| Held-out (before → after) | 15 → 15 | 11 → 12 | 17 → 17 | 0 → 0 | 1 → 1 | 79.6% → 80% |

The exclusive outcomes are unchanged except for these shifts:

- Standard: false delivered 10 → 9, and tyre lost 24 → 25.
- Held-out: blocked lane change 14 → 13, and contact without capture (lane_square) 6 → 6 with one more run counted as never touched.

No run ended with a turn-failure abort, startup abort, or `DELIVERY_UNCONFIRMED (release blocked)`. The new guards are reached only by the fault-injection tests in `tests/test_review_fixes.py`.

## After the re-review fixes of 6e3c641 (CW correction)

These fixes are on top of the section above:

- R1: backoff failure propagates.
- R2: settle race.
- R3: `CAL_REV` plus a sensor re-check after RIGHT.
- R4: guarded confirmation reverse.
- R5: retry evidence, with both spot hits checked.
- R6: retry target from the guard clearance.

The commands and cohorts are the same.

| Seed set | Strict deliveries | Never touched | Tyre exits | Robot exits | ≥1 wheel out | Coverage |
|---|---:|---:|---:|---:|---:|---:|
| Standard | 14 | 19 | 23 | 0 | 1 | 79% |
| Held-out | 15 | 11 | 17 | 0 | 1 | 80% |

The exclusive outcomes differ from the previous section by at most one run per bucket:

- Standard: false delivered 9 → 10, and tyre lost 25 → 24.
- Held-out: never touched 12 → 11, marker never found 37 → 36, and contact without capture (lane_emergency) 0 → 1.

No run ended with a turn-failure abort, startup abort, ARM REFUSED or `release blocked`.
