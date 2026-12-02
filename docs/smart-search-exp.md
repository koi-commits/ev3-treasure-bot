# Smart search experiment

This simulator experiment compares the four-pass Lab1203 grid at `ee33276` with four search policies. The arena is 1100 × 730 mm. The policies use wheel odometry, white-line squaring, two downward colour spots and the touch switch at the plow apex. The simulator applies a 1.35° clockwise physical bias per in-place turn, turn slip with a standard deviation of 1%, and pushing drift. The controller uses the Lab1203 90°/s turn rate and clockwise bias correction.

## Recommendation

Keep the Lab1203 baseline and leave the four trial flags off. Every candidate matched or exceeded the baseline's 15 held-out deliveries, and all five policies had zero held-out robot exits under nominal noise. Coverage per second gave the largest mean capture reduction at 5.2%, short of the 15% threshold. It captured in 100 of 150 runs compared with 110 for the baseline. On the 86 runs both policies captured, the mean reduction was 2.9%. All four candidates had a slower p90.

Goal anchoring had 15 held-out tyre exits compared with 17 for the baseline and averaged 38.5 in-place turns compared with 39.2. Its mean capture time was 2.6% longer. Short-axis-first averaged 56.2 turns and 27 tyre exits, the highest held-out counts of the trials.

Coverage per second cut mean capture time from 118.3 s to 101.1 s on near-edge runs. In corners, captures fell from 29 to 23 and mean capture time rose from 139.3 s to 148.0 s.

## Policies

Each row enables one trial flag. All four flags default to `False`.

| Policy | Trial flag | Lane selection |
|---|---|---|
| Baseline | All off | Start from the nearest corner, run 80 mm lanes along the long axis, and alternate axes across passes. |
| A. Coverage per second | `GRID_COVERAGE_ORDER=True` | Score remaining lanes by unseen cells in the estimated seat strip per second of lane travel, lateral motion and turns. The coverage map comes from the controller's own odometry. |
| B. Coarse-to-fine | `GRID_COARSE_TO_FINE=True` | Visit widely spaced lanes first, then fill the midpoints in reverse order. The 105 mm mouth plus the 67 mm tyre gives a 172 mm contact-width estimate. Capping the coarse pitch at twice the baseline spacing and retaining both edge lanes gives about 155 mm first-pass spacing and 77.5 mm after filling on the nominal arena. |
| C. Goal anchoring | `GRID_GOAL_ANCHOR_ORDER=True` | Once red spots yield a marker centroid, prefer unvisited lanes nearer the goal across the sweep axis. Break ties by lateral travel from the robot. |
| D. Short axis first | `GRID_SHORT_AXIS_FIRST=True` | Run the shorter lanes first, then alternate axes. Shorter individual traversals can reduce the wait between opportunities to reach a new strip, at the cost of more lane changes. |

The footprint guards, touch interrupt, squaring cadence and delivery procedure are shared across the policies. The planners use the same placement-independent inputs. Goal anchoring favours a shorter possible push and inherits the error in the estimated red position. The coarse spacing estimates first contact and can leave tyres that graze the plow without seating.

## Method

The matrix contains 9,000 runs across 60 cohorts. Each cohort has 150 runs, 50 each for centre, near-edge and corner tyre placements. Standard trials use seeds 0–49. Held-out trials use seeds 50–99. Both use the report's random wheel-diameter and axle-track scale errors of ±3%. Fixed-scale trials use the same value for both scales and retain turn slip and pushing drift. The same seed and placement produce the same initial layout for every policy in a cohort.

A strict delivery means the tyre centre finishes on the part of the red paper inside the white line. A robot exit means both wheels simultaneously cross the outer edge of the tape. A tyre exit means the tyre centre crosses that edge. Capture time is measured from simulator start to the first debounced apex touch, including captures during localization. Mean and nearest-rank p90 capture times use runs with a capture. The capture counts show that denominator. Mean total time and mean in-place turn commands use all runs. Turn commands include interruptions and give a proxy for exposure to turn bias.

The win rule uses held-out mean capture time. A candidate needs at least a 15% reduction, at least as many strict deliveries as the baseline, and zero robot exits. The p90 shows whether the tail also improves.

## Standard and held-out results

| Seeds | Policy | Deliveries | Robot exits | Tyre exits | Captures | Mean capture (s) | p90 capture (s) | Mean total (s) | Mean turns |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 0–49 | Baseline | 14 | 0 | 23 | 100 | 113.9 | 203.7 | 292.3 | 42.6 |
| 0–49 | A. Coverage per second | 14 | 0 | 23 | 98 | 100.1 | 180.2 | 312.2 | 44.9 |
| 0–49 | B. Coarse-to-fine | 18 | 0 | 28 | 101 | 120.8 | 212.5 | 308.6 | 46.9 |
| 0–49 | C. Goal anchoring | 19 | 0 | 21 | 101 | 120.4 | 232.3 | 294.1 | 41.4 |
| 0–49 | D. Short axis first | 16 | 0 | 29 | 92 | 121.6 | 238.0 | 337.7 | 53.5 |
| 50–99 | Baseline | 15 | 0 | 17 | 110 | 118.7 | 203.9 | 273.4 | 39.2 |
| 50–99 | A. Coverage per second | 18 | 0 | 19 | 100 | 112.5 | 213.0 | 305.5 | 43.9 |
| 50–99 | B. Coarse-to-fine | 16 | 0 | 24 | 97 | 113.5 | 232.9 | 306.6 | 45.8 |
| 50–99 | C. Goal anchoring | 17 | 0 | 15 | 106 | 121.8 | 221.3 | 276.3 | 38.5 |
| 50–99 | D. Short axis first | 15 | 0 | 27 | 103 | 137.6 | 250.9 | 343.9 | 56.2 |

The paired comparison uses only runs in which both the baseline and the candidate captured the tyre. Negative reductions indicate slower capture.

| Policy | Mean capture reduction | p90 capture reduction | Both captured | Paired mean reduction | Meets rule |
|---|---:|---:|---:|---:|---|
| A. Coverage per second | 5.2% | -4.4% | 86 | 2.9% | No |
| B. Coarse-to-fine | 4.4% | -14.2% | 89 | 1.1% | No |
| C. Goal anchoring | -2.6% | -8.5% | 103 | -0.3% | No |
| D. Short axis first | -15.9% | -23.1% | 82 | -22.2% | No |

## Fixed odometry scales

Each fixed scale was tested on both seed sets. Each row represents 150 runs. The fixed-scale tables are sensitivity checks. The win rule uses the held-out cohort with random odometry errors.

At 0.90, all five policies had a robot exit on held-out near-edge seed 79 during white-line squaring in localization, before the first lane choice. A fresh baseline replay reproduced the exit. At 1.10, the standard baseline averaged 60.5 s to capture across 51 captures from 150 runs. The lower mean came with fewer captured tyres than in the other baseline cohorts.

### Standard seeds 0–49

| Odometry scale | Policy | Deliveries | Robot exits | Tyre exits | Captures | Mean capture (s) | p90 capture (s) | Mean total (s) | Mean turns |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.90 | Baseline | 6 | 0 | 23 | 81 | 157.8 | 268.7 | 317.7 | 39.5 |
| 0.90 | A. Coverage per second | 8 | 0 | 24 | 85 | 159.9 | 281.1 | 308.9 | 37.5 |
| 0.90 | B. Coarse-to-fine | 3 | 0 | 24 | 86 | 170.3 | 377.2 | 313.6 | 40.0 |
| 0.90 | C. Goal anchoring | 4 | 0 | 22 | 84 | 162.0 | 312.6 | 306.6 | 36.9 |
| 0.90 | D. Short axis first | 10 | 0 | 21 | 82 | 168.7 | 324.8 | 333.1 | 45.0 |
| 0.95 | Baseline | 11 | 0 | 24 | 101 | 126.7 | 234.5 | 325.0 | 47.1 |
| 0.95 | A. Coverage per second | 19 | 0 | 21 | 114 | 116.3 | 208.1 | 315.0 | 44.0 |
| 0.95 | B. Coarse-to-fine | 17 | 0 | 18 | 99 | 111.9 | 196.0 | 291.5 | 41.6 |
| 0.95 | C. Goal anchoring | 11 | 0 | 25 | 103 | 126.4 | 234.5 | 328.3 | 46.2 |
| 0.95 | D. Short axis first | 14 | 0 | 23 | 84 | 139.1 | 260.6 | 357.7 | 55.9 |
| 1.00 | Baseline | 9 | 0 | 16 | 99 | 116.8 | 204.8 | 317.1 | 47.0 |
| 1.00 | A. Coverage per second | 17 | 0 | 34 | 100 | 120.2 | 228.2 | 324.8 | 46.7 |
| 1.00 | B. Coarse-to-fine | 24 | 0 | 26 | 110 | 125.0 | 291.0 | 314.9 | 47.6 |
| 1.00 | C. Goal anchoring | 17 | 0 | 13 | 98 | 120.6 | 209.1 | 310.1 | 44.1 |
| 1.00 | D. Short axis first | 14 | 0 | 30 | 102 | 131.7 | 240.3 | 343.6 | 55.3 |
| 1.05 | Baseline | 10 | 0 | 28 | 89 | 113.8 | 235.3 | 295.5 | 43.7 |
| 1.05 | A. Coverage per second | 18 | 0 | 25 | 102 | 117.6 | 231.1 | 273.0 | 39.1 |
| 1.05 | B. Coarse-to-fine | 15 | 0 | 28 | 98 | 118.5 | 212.4 | 316.4 | 48.7 |
| 1.05 | C. Goal anchoring | 11 | 0 | 27 | 91 | 124.2 | 262.7 | 296.9 | 42.6 |
| 1.05 | D. Short axis first | 18 | 0 | 24 | 102 | 135.7 | 261.3 | 322.5 | 52.0 |
| 1.10 | Baseline | 3 | 0 | 6 | 51 | 60.5 | 113.2 | 122.3 | 15.3 |
| 1.10 | A. Coverage per second | 2 | 0 | 5 | 40 | 49.4 | 91.1 | 123.3 | 15.2 |
| 1.10 | B. Coarse-to-fine | 3 | 0 | 8 | 46 | 50.5 | 101.7 | 121.4 | 15.0 |
| 1.10 | C. Goal anchoring | 2 | 0 | 7 | 51 | 60.5 | 113.2 | 126.8 | 16.1 |
| 1.10 | D. Short axis first | 4 | 0 | 8 | 51 | 61.4 | 108.5 | 127.0 | 16.8 |

### Held-out seeds 50–99

| Odometry scale | Policy | Deliveries | Robot exits | Tyre exits | Captures | Mean capture (s) | p90 capture (s) | Mean total (s) | Mean turns |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.90 | Baseline | 7 | 1 | 32 | 77 | 134.4 | 258.5 | 313.5 | 38.6 |
| 0.90 | A. Coverage per second | 5 | 1 | 28 | 76 | 126.2 | 255.6 | 287.9 | 33.4 |
| 0.90 | B. Coarse-to-fine | 4 | 1 | 30 | 81 | 134.9 | 252.6 | 317.5 | 39.6 |
| 0.90 | C. Goal anchoring | 8 | 1 | 28 | 78 | 130.3 | 258.5 | 311.1 | 36.9 |
| 0.90 | D. Short axis first | 4 | 1 | 35 | 78 | 142.6 | 334.6 | 350.5 | 47.5 |
| 0.95 | Baseline | 14 | 0 | 23 | 107 | 116.3 | 225.9 | 293.0 | 41.8 |
| 0.95 | A. Coverage per second | 12 | 0 | 25 | 101 | 101.9 | 204.1 | 328.2 | 46.9 |
| 0.95 | B. Coarse-to-fine | 14 | 0 | 25 | 102 | 104.7 | 179.9 | 277.2 | 39.5 |
| 0.95 | C. Goal anchoring | 18 | 0 | 21 | 107 | 123.3 | 241.0 | 309.0 | 43.5 |
| 0.95 | D. Short axis first | 14 | 0 | 26 | 96 | 144.3 | 289.7 | 356.3 | 55.9 |
| 1.00 | Baseline | 11 | 0 | 23 | 103 | 121.3 | 208.1 | 309.4 | 44.8 |
| 1.00 | A. Coverage per second | 15 | 0 | 24 | 108 | 110.0 | 204.0 | 278.8 | 38.4 |
| 1.00 | B. Coarse-to-fine | 13 | 0 | 28 | 107 | 125.3 | 288.9 | 321.6 | 48.1 |
| 1.00 | C. Goal anchoring | 10 | 0 | 22 | 97 | 130.4 | 250.7 | 314.8 | 44.6 |
| 1.00 | D. Short axis first | 16 | 0 | 28 | 109 | 141.3 | 264.1 | 356.3 | 57.3 |
| 1.05 | Baseline | 12 | 0 | 18 | 96 | 104.7 | 183.0 | 256.8 | 37.1 |
| 1.05 | A. Coverage per second | 24 | 0 | 20 | 107 | 104.3 | 185.0 | 276.1 | 40.0 |
| 1.05 | B. Coarse-to-fine | 11 | 0 | 21 | 103 | 112.3 | 203.8 | 250.4 | 36.4 |
| 1.05 | C. Goal anchoring | 15 | 0 | 20 | 96 | 102.5 | 188.5 | 273.3 | 38.7 |
| 1.05 | D. Short axis first | 16 | 0 | 21 | 101 | 129.5 | 250.3 | 322.0 | 51.8 |
| 1.10 | Baseline | 1 | 0 | 9 | 47 | 63.2 | 121.0 | 126.3 | 16.1 |
| 1.10 | A. Coverage per second | 1 | 0 | 8 | 42 | 57.7 | 121.0 | 118.5 | 14.6 |
| 1.10 | B. Coarse-to-fine | 0 | 0 | 11 | 47 | 62.8 | 121.0 | 123.2 | 15.5 |
| 1.10 | C. Goal anchoring | 0 | 0 | 8 | 46 | 66.2 | 121.0 | 128.7 | 16.2 |
| 1.10 | D. Short axis first | 1 | 0 | 9 | 41 | 63.3 | 168.6 | 126.9 | 17.0 |

## Matched trajectories

All plots come from `tools/plot_run.py` for standard corner seed 6. They show the controller's odometry and planned lanes. The plot's outcome is the controller's claim. The tables use ground truth for delivery and exits.

| Baseline | A. Coverage per second |
|---|---|
| ![Baseline trajectory](img/smart-search-baseline.png) | ![Coverage-per-second trajectory](img/smart-search-grid-coverage-order.png) |

| B. Coarse-to-fine | C. Goal anchoring |
|---|---|
| ![Coarse-to-fine trajectory](img/smart-search-grid-coarse-to-fine.png) | ![Goal-anchoring trajectory](img/smart-search-grid-goal-anchor-order.png) |

| D. Short axis first |
|---|
| ![Short-axis-first trajectory](img/smart-search-grid-short-axis-first.png) |

## Reproduction

```sh
python tests/sweep_report.py --jobs 2 --seeds 50 --offset 0 --json standard.json
python tests/sweep_report.py --jobs 2 --seeds 50 --offset 50 --json held-out.json
```

Repeat each command with one trial flag from the policy table as a trailing `KEY=True` argument. For fixed scales, add `--odo-scale` with one of `0.90`, `0.95`, `1.00`, `1.05`, or `1.10`.

The batch used CPython and PyPy. Some PyPy batches reused the mocked mission entry point for repeated configurations. All 20 cross-checks spanning the five policies and nominal and fixed-scale scenarios produced identical per-run records with the fresh CPython harness. The full 150-run held-out coverage-per-second cohort also matched per run.

```sh
python tests/sweep_report.py --jobs 1 --placements corner --seeds 1 --offset 6 \
  --logs /tmp/smart-search GRID_GOAL_ANCHOR_ORDER=True
python tools/plot_run.py /tmp/smart-search/corner_06.log --plow-width-mm 112 \
  --output goal-anchor.png
```
