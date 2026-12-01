# Sweep results with the lab calibration

The mission commands in-place turns at 90 deg/s and 200 deg/s², with a 54.7 mm wheel diameter and 103.7 mm axle track. S3 uses reflection readings of 3.3 and 33.2 for dark and white. S4 uses 4.3 and 78.5, giving edge thresholds of 18.25 and 41.4. In dual mode, a recognized red sample remains a marker even when its reflection exceeds the edge threshold.

The simulator interpolates the effective axle between 103.7 mm at 90 deg/s and 95.7 mm at 140 deg/s. It models the 1.35° non-cancelling bias as a clockwise yaw per completed turn because the lab notes gave its magnitude. Reflection noise, odometry scale noise, random turn slip, and tyre-carry heading walk remain enabled.

A right-guard escape invalidates position observations until a white-line re-anchor. The calibrated grid also caps net blind retreat between line anchors. The first calibrated held-out pass exposed a scan exit on corner seed 52 when a blocked turn's reverse was followed by a second reverse to release the tyre. The combined retreat limit cleared that replay.

## Step 1 · Calibrated defaults

The 150-run standard and held-out cohorts use seeds 0–49 and 50–99, respectively, across three tyre placements. The five fixed-scale cohorts use standard seeds and set both odometry scales to the stated value. Run `python tests/sweep_report.py` from the repository root. Add `--offset 50` for the held-out cohort or `--odo-scale` for the fixed-scale cohorts.

These cohorts use dual sensing to exercise the measured reflection channels alongside RGB marker classification. The [earlier Group A cohorts](sweep-freeze-results.md) used RGB sensing. The calibrated results combine the updated turning model, dual sensing, and the retreat limit.

| seed set | tyre placement | runs | strict deliveries | tyre out | never touched | robot out | ≥1 wheel out |
|---|---|---:|---:|---:|---:|---:|---:|
| Standard | centre | 50 | 1 | 1 | 7 | 0 | 2 |
| Standard | near_edge | 50 | 0 | 9 | 6 | 0 | 2 |
| Standard | corner | 50 | 0 | 2 | 21 | 0 | 0 |
| Standard | all | 150 | 1 | 12 | 34 | 0 | 4 |
| Held-out | centre | 50 | 0 | 0 | 5 | 0 | 2 |
| Held-out | near_edge | 50 | 0 | 9 | 9 | 0 | 2 |
| Held-out | corner | 50 | 0 | 4 | 18 | 0 | 0 |
| Held-out | all | 150 | 0 | 13 | 32 | 0 | 4 |

| fixed scale | runs | strict deliveries | tyre out | never touched | robot out | ≥1 wheel out |
|---|---:|---:|---:|---:|---:|---:|
| 0.90 | 150 | 0 | 21 | 43 | 0 | 0 |
| 0.95 | 150 | 1 | 13 | 31 | 0 | 1 |
| 1.00 | 150 | 1 | 13 | 40 | 0 | 6 |
| 1.05 | 150 | 1 | 10 | 38 | 0 | 1 |
| 1.10 | 150 | 0 | 6 | 67 | 0 | 0 |

| exclusive outcome | Standard | Held-out | 0.90 | 0.95 | 1.00 | 1.05 | 1.10 |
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
| other | 92 | 93 | 87 | 88 | 96 | 97 | 124 |
| **Total** | 150 | 150 | 150 | 150 | 150 | 150 | 150 |

Robot exits by scenario

- Standard · zero
- Held-out · zero
- 0.90 · zero
- 0.95 · zero
- 1.00 · zero
- 1.05 · zero
- 1.10 · zero

