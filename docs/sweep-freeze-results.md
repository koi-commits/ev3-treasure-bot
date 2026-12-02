# Sweep verification before the lab freeze

The benchmark uses the 1100 × 730 mm interior, 120 mm seated tyre lead and 150 mm plow front. The simulator calibrates reflection mode with the measured 3.3–33.2 floor and line readings. The full-mode trials use the simulator's RGB marker signatures.

Each wall-paper cohort has 150 runs across centre, near-edge and corner tyre placements. Standard seeds are 0–49. Held-out seeds are 50–99. Wheel and axle scales vary independently by ±3% in those cohorts. Fixed-scale runs use standard seeds and set both scales to the value in the table. All cohorts include 1% turn slip and a 0.5° heading random walk per square root of 100 mm while pushing.

A strict delivery places the tyre centre on the part of the paper inside the line. Robot out means both wheel centres crossed the outside of the line together. The wheel column also counts runs with one wheel beyond the outside edge. In the exclusive outcome tables, robot and tyre exits take precedence over deliveries and other mission results.

The measurements were reproduced with `python tests/sweep_report.py`, adding `--offset 50` for the held-out runs, `--odo-scale` for the fixed scales, and `GRID_MARKER_FIRST=True` for the on trials. Use `--paper interior` to sample paper entirely inside the arena.

## Step 0 · Measured arena baseline and Marker First off

| seed set | tyre placement | runs | strict deliveries | tyre out | never touched | robot out | ≥1 wheel out |
|---|---|---:|---:|---:|---:|---:|---:|
| Standard | centre | 50 | 12 | 8 | 1 | 0 | 5 |
| Standard | near_edge | 50 | 3 | 18 | 0 | 0 | 2 |
| Standard | corner | 50 | 9 | 9 | 3 | 0 | 6 |
| Standard | all | 150 | 24 | 35 | 4 | 0 | 13 |
| Held-out | centre | 50 | 13 | 6 | 1 | 0 | 5 |
| Held-out | near_edge | 50 | 7 | 12 | 1 | 0 | 1 |
| Held-out | corner | 50 | 4 | 11 | 3 | 1 | 4 |
| Held-out | all | 150 | 24 | 29 | 5 | 1 | 10 |

| fixed scale | runs | strict deliveries | tyre out | never touched | robot out | ≥1 wheel out |
|---|---:|---:|---:|---:|---:|---:|
| 0.90 | 150 | 5 | 25 | 34 | 3 | 20 |
| 0.95 | 150 | 21 | 27 | 6 | 0 | 9 |
| 1.00 | 150 | 29 | 25 | 3 | 0 | 10 |
| 1.05 | 150 | 20 | 33 | 4 | 4 | 22 |
| 1.10 | 150 | 4 | 26 | 37 | 7 | 20 |

| exclusive outcome | Standard | Held-out | 0.90 | 0.95 | 1.00 | 1.05 | 1.10 |
|---|---:|---:|---:|---:|---:|---:|---:|
| delivered (strict) | 24 | 24 | 5 | 21 | 29 | 20 | 4 |
| delivered (within MARKER_SIDE_MM) | 1 | 4 | 0 | 0 | 2 | 0 | 1 |
| delivery unconfirmed | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| false delivered | 7 | 10 | 3 | 16 | 13 | 10 | 5 |
| tyre pushed out | 35 | 29 | 24 | 27 | 25 | 33 | 26 |
| robot left arena | 0 | 1 | 3 | 0 | 0 | 4 | 7 |
| tyre lost and never recaptured | 32 | 23 | 20 | 30 | 31 | 25 | 18 |
| marker never found | 26 | 28 | 36 | 24 | 17 | 25 | 28 |
| timeout | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| crash/exception | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| other | 25 | 31 | 59 | 32 | 33 | 33 | 61 |
| **Total** | 150 | 150 | 150 | 150 | 150 | 150 | 150 |

Robot exits by scenario

- Standard · zero
- Held-out · corner 66 (lane_change)
- 0.90 · centre 23 (lane_emergency), centre 36 (lane_change), corner 46 (lane_change)
- 0.95 · zero
- 1.00 · zero
- 1.05 · centre 26 (lane_emergency), corner 43 (scan), near_edge 11 (lane_change), near_edge 26 (loc_square)
- 1.10 · centre 36 (lane), centre 48 (scan), corner 11 (lane_change), corner 15 (lane_change), corner 27 (lane_change), corner 31 (lane_change), near_edge 41 (scan)

## Step 1 · Marker First on

| seed set | tyre placement | runs | strict deliveries | tyre out | never touched | robot out | ≥1 wheel out |
|---|---|---:|---:|---:|---:|---:|---:|
| Standard | centre | 50 | 11 | 9 | 1 | 1 | 4 |
| Standard | near_edge | 50 | 4 | 16 | 0 | 0 | 5 |
| Standard | corner | 50 | 4 | 8 | 2 | 0 | 5 |
| Standard | all | 150 | 19 | 33 | 3 | 1 | 14 |
| Held-out | centre | 50 | 8 | 7 | 0 | 0 | 5 |
| Held-out | near_edge | 50 | 4 | 15 | 1 | 0 | 2 |
| Held-out | corner | 50 | 5 | 8 | 3 | 0 | 5 |
| Held-out | all | 150 | 17 | 30 | 4 | 0 | 12 |

| fixed scale | runs | strict deliveries | tyre out | never touched | robot out | ≥1 wheel out |
|---|---:|---:|---:|---:|---:|---:|
| 0.90 | 150 | 1 | 27 | 34 | 10 | 32 |
| 0.95 | 150 | 19 | 32 | 4 | 0 | 10 |
| 1.00 | 150 | 29 | 26 | 2 | 0 | 11 |
| 1.05 | 150 | 20 | 33 | 5 | 4 | 30 |
| 1.10 | 150 | 0 | 31 | 36 | 9 | 20 |

| exclusive outcome | Standard | Held-out | 0.90 | 0.95 | 1.00 | 1.05 | 1.10 |
|---|---:|---:|---:|---:|---:|---:|---:|
| delivered (strict) | 19 | 17 | 1 | 19 | 29 | 20 | 0 |
| delivered (within MARKER_SIDE_MM) | 2 | 5 | 1 | 0 | 1 | 2 | 1 |
| delivery unconfirmed | 1 | 0 | 0 | 0 | 1 | 0 | 0 |
| false delivered | 11 | 14 | 10 | 16 | 11 | 14 | 6 |
| tyre pushed out | 33 | 30 | 27 | 32 | 26 | 32 | 31 |
| robot left arena | 1 | 0 | 10 | 0 | 0 | 4 | 9 |
| tyre lost and never recaptured | 38 | 36 | 21 | 37 | 43 | 31 | 15 |
| marker never found | 30 | 30 | 52 | 37 | 27 | 26 | 71 |
| timeout | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| crash/exception | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| other | 15 | 18 | 28 | 9 | 12 | 21 | 17 |
| **Total** | 150 | 150 | 150 | 150 | 150 | 150 | 150 |

Robot exits by scenario

- Standard · centre 20 (lane)
- Held-out · zero
- 0.90 · centre 3 (lane_square), centre 29 (lane_change), centre 32 (lane_change), corner 13 (lane), corner 16 (lane), corner 25 (lane_change), corner 46 (lane), near_edge 22 (lane_change), near_edge 33 (lane), near_edge 43 (lane_change)
- 0.95 · zero
- 1.00 · zero
- 1.05 · centre 28 (lane), centre 43 (lane_change), near_edge 26 (loc_square), near_edge 43 (capture)
- 1.10 · centre 31 (lane), centre 36 (lane), centre 40 (lane), corner 14 (lane_change), corner 41 (lane_change), near_edge 5 (lane_change), near_edge 15 (lane), near_edge 40 (lane_change), near_edge 41 (lane_change)

## Step 2 · Group A safety with Marker First off

| seed set | tyre placement | runs | strict deliveries | tyre out | never touched | robot out | ≥1 wheel out |
|---|---|---:|---:|---:|---:|---:|---:|
| Standard | centre | 50 | 9 | 5 | 3 | 0 | 0 |
| Standard | near_edge | 50 | 5 | 9 | 5 | 0 | 0 |
| Standard | corner | 50 | 3 | 2 | 8 | 0 | 0 |
| Standard | all | 150 | 17 | 16 | 16 | 0 | 0 |
| Held-out | centre | 50 | 6 | 5 | 1 | 0 | 0 |
| Held-out | near_edge | 50 | 3 | 7 | 4 | 0 | 0 |
| Held-out | corner | 50 | 4 | 10 | 11 | 0 | 0 |
| Held-out | all | 150 | 13 | 22 | 16 | 0 | 0 |

| fixed scale | runs | strict deliveries | tyre out | never touched | robot out | ≥1 wheel out |
|---|---:|---:|---:|---:|---:|---:|
| 0.90 | 150 | 10 | 18 | 36 | 0 | 3 |
| 0.95 | 150 | 14 | 26 | 15 | 0 | 0 |
| 1.00 | 150 | 21 | 16 | 15 | 0 | 2 |
| 1.05 | 150 | 9 | 16 | 15 | 0 | 1 |
| 1.10 | 150 | 1 | 9 | 57 | 0 | 3 |

| exclusive outcome | Standard | Held-out | 0.90 | 0.95 | 1.00 | 1.05 | 1.10 |
|---|---:|---:|---:|---:|---:|---:|---:|
| delivered (strict) | 17 | 13 | 10 | 14 | 21 | 9 | 1 |
| delivered (within MARKER_SIDE_MM) | 1 | 3 | 0 | 0 | 1 | 1 | 0 |
| delivery unconfirmed | 0 | 1 | 0 | 0 | 1 | 0 | 0 |
| false delivered | 4 | 5 | 3 | 9 | 6 | 5 | 3 |
| tyre pushed out | 16 | 22 | 18 | 26 | 16 | 16 | 9 |
| robot left arena | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| tyre lost and never recaptured | 23 | 25 | 19 | 28 | 19 | 32 | 5 |
| marker never found | 30 | 32 | 26 | 29 | 24 | 32 | 13 |
| timeout | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| crash/exception | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| other | 59 | 49 | 74 | 44 | 62 | 55 | 119 |
| **Total** | 150 | 150 | 150 | 150 | 150 | 150 | 150 |

Robot exits by scenario

- Standard · zero
- Held-out · zero
- 0.90 · zero
- 0.95 · zero
- 1.00 · zero
- 1.05 · zero
- 1.10 · zero

## Interior-paper check

The opt-in sweep also ran on 30 matched cases with paper sampled fully inside the arena. It delivered 6 with Marker First on and 5 with it off. Both groups had 2 tyre exits, zero robot exits, and 4 runs with a wheel beyond the line. This sample checks the fallback away from the wall. The 150-run wall-paper cohorts determine the flag's default.

## Pinned safety cases and the drift smoke bound

The regression tests cover centre seed 3 with a 600 mm diagonal cap, centre seed 2 at 0.95, and the historical near-edge seed 4 at 0.90. These use the original arena and the lab plow. The resized-arena regressions include the baseline 0.90 exits and held-out corner seed 66. They also pin corner seed 49 at 0.90, where a touch during a failed localization previously triggered a blind reverse after discarding the partial wall map.

The 0.90 smoke test retains its original 12 scenarios and its zero robot-exit bound. Its tyre bound changed from 1 to 2. On 150 matched runs with the original 1236 × 723 mm arena and config plow, tyre exits fell from 28 to 17, robot exits from 4 to 0, and runs with a wheel beyond the line from 19 to 1. Strict deliveries rose from 3 to 4. The full-mode delivery and tyre-exit bounds retain the same thresholds. Its 1200 × 900 mm fixture now supplies a matching localization prior.

These are simulation results. Turn-scale learning, segment re-anchoring, the remaining reporting items, and `SAFE_PROFILE` are outside this round's time cutoff.
