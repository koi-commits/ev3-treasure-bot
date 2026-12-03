# Lab1203 marker estimator

## Diagnosis

The sensor lever arms match the simulator for all 1,602 logged red hits across the 300 unchanged candidate-teacher-test runs. They are 67 mm forward and +32/−32 mm lateral, with left positive. The largest robot-frame difference was <0.000001 mm. The fitted forward-delay intercept was below 0.001 mm in magnitude. The fitted delays were 2.001 ms for the left spot and 1.001 ms for the right. The raw RGB reading is used for each red hit, so the marker debounce does not shift these timestamps. There was no evidence for a coordinate fix on this path. [Calibrated geometry](../src/config.py#L262) [Hit creation](../src/mission.py#L551) [Sequential RGB reads](../src/sensing.py#L72)

| Cohort | Matched RED lines (left / right) | Log quantisation median / max (mm) | Pose registration median / max (mm) | Spot motion between read and log median / max (mm) | Total logged error median / max (mm) |
|---|---|---|---|---|---|
| Standard | 882 (437 / 445) | 0.80 / 1.40 | 23.16 / 167.33 | 0.100 / 0.234 | 23.17 / 166.17 |
| Held-out | 720 (384 / 336) | 0.80 / 1.38 | 25.46 / 419.93 | 0.101 / 0.213 | 25.59 / 419.95 |
| Combined | 1,602 (821 / 781) | 0.80 / 1.40 | 24.03 / 419.93 | 0.100 / 0.234 | 23.91 / 419.95 |

The replay matches the emitted timestamp and integer coordinates to the exact controller hit, including deferred logs and runs that finish in the startup odometry frame. For each hit, the total error is the vector sum of log quantisation, pose registration in the true startup frame, lever-arm error at the logging pose, and true spot motion since the RGB read. The pose term includes odometry corrections and drift. The delay fit regresses the true robot centre's forward displacement between the read and log against signed speed at the read. Spot-motion magnitudes include rotation of the lever arm. The raw replay output retains all positions and timestamps per hit. [Replay](../tools/marker_estimator_replay.py#L110) [Coordinate formats](../src/mission.py#L2601)

| Cohort | True-hit mean, last usable set (runs / error mm) | True-hit mean at last plan (runs / error mm) | At plan, median inward error (mm) | At plan, median absolute along-wall error (mm) | True-hit mean for claimed strict misses (runs / error mm) |
|---|---|---|---:|---:|---|
| Standard | 94 / 60.6 | 64 / 59.8 | 53.3 | 18.3 | 11 / 60.9 |
| Held-out | 89 / 60.0 | 71 / 59.7 | 55.6 | 15.9 | 8 / 69.6 |
| Combined | 183 / 60.1 | 135 / 59.7 | 54.9 | 16.6 | 19 / 66.5 |

For the partial-coverage test, the replay holds the set of accepted hits fixed, substitutes the corresponding true spot centres and applies the legacy coordinate-median rejection and mean. Error is measured to the **full** paper centre. This isolates the centroid's sampling bias from errors in the coordinates of its inputs, conditional on the hits the controller collected. It still tends to infer a centre nearly 55 mm farther into the arena because the spots mostly see the inside part of the paper. The delivery-aim study's 67.4 mm median concerns the fitted paper centre in the 19 claimed misses, which is a different estimator from this true-hit centroid. [Mean estimator](../src/mission.py#L1327) [Delivery-aim trace](https://github.com/koi-commits/ev3-treasure-bot/blob/495f05a/docs/delivery-aim.md)

The default lab1203 scenario selects one of four walls and samples the centre along it between 75 mm and wall length minus 75 mm. The 150 mm square has zero rotation relative to the arena. Its centre is offset uniformly by ±37.5 mm from the centre of the 40 mm tape, spanning 57.5 mm outside to 17.5 mm inside the inner tape edge. The separate interior-paper benchmark also uses an axis-aligned square and samples it fully inside the arena. The physical lab notes describe a 150 mm square over the white line with a white numeral. This experiment assumes its edges are parallel to the arena axes, as in the wall-paper simulator. [Scenario](../tests/sweep_report.py#L72) [Paper placement](../tests/sim.py#L801) [Lab setup](mission-v3.md#1-色标模型2026-11-18-用户确认)

The legacy marker_wall uses a scan's wall family when available, otherwise the closest observed wall, and can use same-wall white hits to refine the plane. The legacy marker_target uses measured along-wall centre and depth where present, otherwise the along-hit midpoint and deepest hit, then aims halfway inside the tape-to-paper-edge strip. The active lab1203 aligned-grid route instead uses grid_measure_paper and grid_target. It probes the inferred wall for red onset depth, averages the available onset depths, and falls back to 25 mm with no depth probes. Its unmeasured target derives depth from the deepest red hit. [Legacy wall and target](../src/mission.py#L1344) [Grid target](../src/mission.py#L4120) [Paper probe](../src/mission.py#L4462) [Unmeasured fallback](../src/boundary.py#L335)

## Interval option

MARKER_ESTIMATOR defaults to "mean". Selecting "interval" retains the existing search, red discovery and paper-probe routes. It collects trusted spot observations after grid localisation. A red RGB label intersects the candidate centre with a square of the known side around the spot. A confidently classified floor sample subtracts its square. White or ambiguous reads carry no negative evidence because the printed numeral can be white. At most 32 red and 96 floor observations are retained in separate FIFO buffers, spatially deduplicated on 10 and 20 mm bins. Localisation reset clears the evidence. [Flag](../src/config.py#L402) [Collection](../src/mission.py#L554) [Buffers](../src/marker_interval.py#L9)

The estimator splits the positive intersection into at most 15 × 15 equal cells in arena axes, with cells up to 10 mm on the 150 mm fixture. A rectangle-difference grid subtracts the floor constraints and a prefix scan finds the remaining cell centres. The estimate is their centre of mass. The result exposes feasible area in mm² and cell count. The solver runs after braking at a delivery-planning checkpoint. A measured wall intersecting the fitted square supplies the along-wall centre and inner depth used by the push target and final position check. Legacy planning remains available if there are too few hits, conflicting evidence, or no suitable measured wall. [Solver](../src/marker_interval.py#L100) [Stopped update and wall fit](../src/mission.py#L4091) [Final position check](../src/mission.py#L4650)

## Evaluation

Each row compares 150 matched runs per arm. The standard and held-out cohorts contain 50 seeds per tyre placement. Each fixed-scale row uses all standard seeds, fixes both odometry scales to the given value, and keeps the other noise settings. The aim error is Euclidean distance from the last planned target, registered against the true robot pose at planning, to the centre of the in-arena paper rectangle. The aim columns count only runs that reached a usable plan, and the sample counts match across arms. All 300 default-off benchmark records matched the detached candidate-teacher-test revision 93b7a498e81a635c4046fced364d598345ccb481 field for field, including the path signature, classification, timings and coverage.

| Cohort / scale | Strict mean → interval | False delivered | Marker never found | Median aim error (mm, planned runs) | Robot exits | Tyre exits |
|---|---|---|---|---|---|---|
| Standard | 14 → 13 | 10 → 13 | 23 → 23 | 37.0 → 33.9 (64) | 0 → 0 | 23 → 23 |
| Held-out | 15 → 15 | 7 → 8 | 36 → 36 | 34.8 → 31.6 (71) | 0 → 0 | 17 → 17 |
| 0.90 | 6 → 3 | 4 → 4 | 25 → 25 | 59.2 → 54.1 (41) | 0 → 0 | 23 → 23 |
| 0.95 | 11 → 12 | 5 → 4 | 27 → 27 | 36.9 → 31.2 (66) | 0 → 0 | 24 → 22 |
| 1.00 | 9 → 6 | 5 → 6 | 25 → 25 | 29.1 → 28.6 (65) | 0 → 0 | 16 → 16 |
| 1.05 | 10 → 11 | 3 → 3 | 25 → 25 | 32.8 → 18.5 (53) | 0 → 0 | 28 → 28 |
| 1.10 | 3 → 1 | 1 → 3 | 18 → 18 | 64.5 → 63.0 (10) | 0 → 0 | 6 → 7 |

Among claims, median aim error was 38.3 → 40.1 mm on standard (25 → 26 claims) and 39.5 → 31.8 mm on held-out (23 claims in each arm).

Safety uses the delivery-aim comparison. Each cell gives the number of runs that worsened against their matched baseline and the maximum worsening. The minimum distances are signed clearances to the inner tape edge for both wheels and the body/plow outline. Time and travel accumulate while the footprint moves within 50 mm of that edge or beyond it. Travel includes rotation, charged at half-track times true heading change. This covers the whole run, including retries. [Clearance measurement](../tools/marker_estimator_replay.py#L146)

| Cohort / scale | Wheel closer, count / worst mm | Footprint closer, count / worst mm | More near-tape time, count / worst s | More near-tape travel, count / worst mm |
|---|---|---|---|---|
| Standard | 3 / 5.54 | 1 / 5.60 | 8 / 234.27 | 8 / 16,145.84 |
| Held-out | 4 / 30.17 | 0 | 12 / 152.02 | 12 / 9,925.80 |
| 0.90 | 1 / 2.08 | 0 | 3 / 63.53 | 3 / 4,929.49 |
| 0.95 | 3 / 3.04 | 1 / 0.58 | 8 / 98.20 | 7 / 6,612.26 |
| 1.00 | 2 / 27.92 | 1 / 5.38 | 6 / 157.77 | 6 / 10,830.09 |
| 1.05 | 1 / 18.75 | 0 | 6 / 56.64 | 6 / 3,667.85 |
| 1.10 | 1 / 18.40 | 0 | 2 / 140.64 | 2 / 10,135.97 |

**The interval option fails the held-out gate.** Strict deliveries gained zero, compared with the required three. Robot and tyre exits met the gate, and both wheel clearance and near-tape movement failed it.

## Confidence and one more crossing

| Cohort | Updates | Feasible regions | Used wall fits | Large updates (runs) | Ideal crossing halves the region (runs) |
|---|---:|---:|---:|---:|---:|
| Standard | 116 | 66 | 64 | 25 (17) | 15 (8) |
| Held-out | 117 | 83 | 83 | 34 (21) | 22 (13) |
| Combined | 233 | 149 | 147 | 59 (38) | 37 (21) |

A large region is at least 2,500 mm². Median feasible area was 1,433 mm² across both cohorts. The offline estimate tests a 120 mm straight spot crossing through the estimate along each arena axis, at 10 mm intervals, retaining in-arena sample positions. It uses an ideal simulator paper hit/miss label and takes the better axis when at least seven samples fit. A crossing helps if it keeps a nonempty region and removes at least half its cells. That happened on 37/59 large updates, in 21/38 runs with a large region. This estimates potential information gain with ideal labels. No robot route or swept-footprint clearance was evaluated for those crossings. [Offline crossing](../tools/marker_estimator_replay.py#L169)

## Timing and reproducibility

The worst observed update used **2.409 ms of simulator host CPU time** across 578 stopped updates. The worst over the two nominal cohorts was **1.379 ms**. The timed call includes the interval fit, wall selection and diagnostic formatting. It excludes offline crossing analysis. The pinned MicroPython 1.22.2 Unix port ran 200 maximum-budget synthetic fits at a median **256 µs**, with a worst of **1.041 ms**. These are desktop measurements. The bounded computation stays at braked planning checkpoints. [MicroPython timing fixture](../tests/mpy_marker_interval_check.py)

All three affected source files compiled with the pinned mpy-cross. A full opt-in run in the MicroPython Unix mock fitted an interval and reached DELIVERED before the interpreter segfaulted. A separate flagged-off smoke reproduced a segfault with byte-identical stdout on the detached baseline. The standalone estimator fixture completed cleanly. EV3 firmware and real-brick latency remain unverified.

Run from the repository root. Use a detached checkout of the candidate-teacher-test revision for the pre-change trace.

~~~sh
MARKER_REPLAY_REPO=/path/to/detached-candidate python tools/marker_estimator_replay.py diagnosis > diagnosis.ndjson
python tools/marker_estimator_replay.py mean > mean.ndjson
python tools/marker_estimator_replay.py interval > interval.ndjson
python tools/marker_estimator_replay.py mean --seeds 50 --scale 0.90 --scale 0.95 --scale 1.00 --scale 1.05 --scale 1.10 > scales-mean.ndjson
python tools/marker_estimator_replay.py interval --seeds 50 --scale 0.90 --scale 0.95 --scale 1.00 --scale 1.05 --scale 1.10 > scales-interval.ndjson
MICROPYPATH=src micropython tests/mpy_marker_interval_check.py
~~~
