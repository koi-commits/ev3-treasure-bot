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

## Where Group A lost deliveries

These are matched trials from before and after Group A with the previous simulator calibration. The 24 → 17 and 24 → 13 changes reflect 20 lost deliveries in each cohort, offset by 13 new standard deliveries and 9 new held-out deliveries.

| Exclusive outcome | Standard before | Standard after | Held-out before | Held-out after |
|---|---:|---:|---:|---:|
| delivered (strict) | 24 | 17 | 24 | 13 |
| delivered (within MARKER_SIDE_MM) | 1 | 1 | 4 | 3 |
| delivery unconfirmed | 0 | 0 | 0 | 1 |
| false delivered | 7 | 4 | 10 | 5 |
| tyre pushed out | 35 | 16 | 29 | 22 |
| robot left arena | 0 | 0 | 1 | 0 |
| tyre lost and never recaptured | 32 | 23 | 23 | 25 |
| marker never found | 26 | 30 | 28 | 32 |
| timeout | 0 | 0 | 0 | 0 |
| crash/exception | 0 | 0 | 0 | 0 |
| other | 25 | 59 | 31 | 49 |
| **Total** | 150 | 150 | 150 | 150 |

Twenty-three of the 40 former deliveries ended in the lane-change phase. I replayed all 40 with one Group A safeguard group changed at a time in temporary simulator copies, counting only strict deliveries with no robot exit. These are targeted attribution replays. The deployed safeguards were kept.

| Safeguard changed for replay | Standard recovered | Held-out recovered | Total |
|---|---:|---:|---:|
| Swept wheel checks on turns and swept-footprint checks on repositioning straights | 5 | 3 | 8 |
| Verified lateral clearance before wall-measurement traverse | 3 | 3 | 6 |
| Emergency line check before squaring and map-disagreement stop | 2 | 0 | 2 |

The swept-footprint rule on turns and repositioning straights recovered the most former deliveries in these replays. The result ranks the three tested rule groups on this subset. Estimating net gains requires the full matched cohorts because changed trajectories can also lose deliveries.

## Step 2 · Guarded route trials

The forward-clearance trial uses a checked forward step if it improves estimated wall clearance. The inset-entry trial retries a blocked lane change via an interior waypoint using the existing turn and straight checks. Each trial enables one flag and leaves the other flag off.

| Setting | Standard deliveries | Held-out deliveries | Standard robot exits | Held-out robot exits | Standard tyre exits | Held-out tyre exits |
|---|---:|---:|---:|---:|---:|---:|
| Calibrated default | 1 | 0 | 0 | 0 | 12 | 13 |
| `GRID_FORWARD_TURN_CLEARANCE=True` | 1 | 0 | 0 | 0 | 12 | 13 |
| `GRID_INBOARD_LANE_ENTRY=True` | 2 | 0 | 0 | 0 | 12 | 13 |

Both flags remain off. The inset waypoint gained one standard-set delivery and held-out deliveries stayed at zero. The production route and its fixed-scale results remain as shown in Step 1. Each enabled variant was screened on 300 realistic-noise runs before this decision.

| Exclusive outcome | Forward standard | Forward held-out | Inset standard | Inset held-out |
|---|---:|---:|---:|---:|
| delivered (strict) | 1 | 0 | 2 | 0 |
| delivered (within MARKER_SIDE_MM) | 3 | 0 | 3 | 0 |
| delivery unconfirmed | 1 | 0 | 1 | 0 |
| false delivered | 3 | 4 | 2 | 4 |
| tyre pushed out | 12 | 13 | 12 | 13 |
| robot left arena | 0 | 0 | 0 | 0 |
| tyre lost and never recaptured | 10 | 12 | 10 | 12 |
| marker never found | 28 | 28 | 28 | 28 |
| timeout | 0 | 0 | 0 | 0 |
| crash/exception | 0 | 0 | 0 | 0 |
| other | 92 | 93 | 92 | 93 |
| **Total** | 150 | 150 | 150 | 150 |
