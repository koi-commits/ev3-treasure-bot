# EV3 treasure bot report kit

Reference material for individual lab reports. Use your own observations and analysis. Hardware measurements, simulator ground truth and controller estimates are labelled throughout.

## Hardware and bench measurements

| Part | Port | Geometry or observation |
|---|---|---|
| EV3 Robot Educator differential drive, left motor | C | Left wheel output, confirmed in the December 1 wiring update. |
| Right motor | B | Right wheel output. Swapping the earlier B/C assignment restored clockwise physical motion for a positive turn. |
| Wheels and track | C/B encoders | Effective wheel diameter 54.7 mm. With the old 55.5 mm setting, a 1,000 mm command travelled 985 mm physically. |
| Touch switch | S1 | V-plow apex, about 86.5 mm ahead of the axle. The December 1 presence check read released with the plow empty. |
| Downward colour, left and right | S3 / S4 | Both spots 67 mm forward and 7 mm above floor. Left +32 mm and right −32 mm from centre, giving a 64 mm baseline. |
| Gyro | S2 reserved | No gyro fitted. Heading source is wheel odometry. |
| Plow and tyre | — | Plow front 150 mm ahead of axle. Seated tyre centre 120 mm ahead, tyre Ø67 mm. Estimated protrusion ~3.5 mm, comparable to ruler error. Mouth 105 mm is a design value pending measurement. |
| Arena and goal | — | 1100 × 730 mm interior between inside tape edges. Red paper 150 × 150 mm with a white printed “1”. |
| Battery and hub | — | December 1 environment check 8,356 mV, geometry run 8,172 mV. Hub Platypus, firmware 4.1.2, USB. |

[Config](../src/config.py) · [December 1 measurements](bringup-todo-2026-12-01.md) · [sensor check](../logs/2026-12-01_sensors_1.txt) · [environment](../logs/2026-12-01_check_env_3.txt) · [geometry](../logs/2026-12-01_geometry_3.txt)

| Turn test | Effective axle | Physical and encoder evidence |
|---|---:|---|
| 90°/s, 200°/s² | 103.7 mm | +360° command with a 110.9 mm setting overshot by ~25°. The mission profile uses this rate and acceleration. |
| 140°/s, DriveBase default acceleration | 95.7 mm | +360° command with a 103.7 mm setting overshot by ~30°. The smaller effective axle reflects increased turn slip on the same chassis. |
| Ten +90°/−90° pairs | — | ~27° physical residual over 20 turns (1.35° per turn), versus +0.5° encoder net. Physical direction still needs measuring. The simulator and provisional compensation use CW. |
| Two logged +90° checks | — | Encoder reported +91° in each. |

[Physical turn measurements](bringup-todo-2026-12-01.md) · [encoder odometry](../logs/2026-12-01_odom_1.txt) · [90° checks](../logs/2026-12-01_turn90_1.txt) · [calibrated turn model](sweep-lab-calibration.md)

| Spot | Dark reflection | White tape reflection | Reflection midpoint | RGB edge brightness and floor/white/red signatures |
|---|---:|---:|---:|---|
| S3 left | 3.3 | 33.2 | 18.25 (log prints 18.2) | TODO-1203 |
| S4 right | 4.3 | 78.5 | 41.4 | TODO-1203 |

- December 1 reflection logs use 30 samples per surface. Lab1203 uses RGB for tape and red. Both sides need RGB readings on the current mount, with the marker sample clear of the digit. The committed RGB settings keep the physical arming gate closed pending calibration. [S3 reflection log](../logs/2026-12-01_calibrate_2.txt) · [S4 reflection log](../logs/2026-12-01_calibrate_4_right.txt) · [RGB procedure](bringup-v3.md)
- The older validated edge-follow trial ran 245 s with one observed partial crossing and 38 right-spot guard escapes. The large plotted odometry excursion in that session is an estimate. [Edge-follow notes](bringup-todo-2026-12-01.md)

## Strategy

- Start from an unknown pose, with unknown tyre and paper locations. Use odometry and arena dimensions as a provisional fence.
- Seek tape and square with both spots. Form the corner frame from the first two walls. Survey four walls before sweeping and refresh the pose from credible tape hits.
- Sweep alternating 80 mm lanes, long axis first, across up to four passes. Alternate axes across passes. Replan on a blocked lane or updated wall estimate.
- Interrupt motion on debounced apex touch. Seat the tyre with a short, slow push. Park early captures until localisation succeeds.
- If red is still unknown, park the tyre, scan the walls, then return to it. Estimate the target from red hits and the wall map.
- Stage behind the tyre and push in straight legs. On loss, reverse under guard, spiral around the last estimate, and reseat on touch.
- Check the final push and reverse under guard to release. Score physical deliveries by observing the tyre centre and paper.

![Mission state diagram](report-kit/state-diagram.png)

[Diagram source](report-kit/state-diagram.mmd) · [strategy and display notes](strategy-explainer.md) · [mission implementation](../src/mission.py)

## Safety mechanisms on the full grid route

| Mechanism | Prevents |
|---|---|
| Calibration and live sensor arming checks | Motion with missing/unreadable S1/S3/S4, pressed S1, disabled touch/right sensor, or unverified, stale or inconsistent colour calibration. |
| Fresh RIGHT press and release, followed by repeat live sensor checks | Starting from a held button or after a sensor changes during staging. |
| Battery warning and attended CENTER stop | Starting on a depleted pack when the warning is followed, or continuing an observed unsafe run. |
| Startup reverse with progress and time bounds | Continuing after a failed reverse off a start line. |
| Brake on route exit and unexpected exceptions | Leaving the motors commanded after control ends. |
| Settle check, turn-angle verification and three-failure abort | Driving on a heading that a stalled, timed-out or short turn failed to reach. |
| Mission, seek, survey, sweep, scan and recovery bounds | Unbounded motion when a needed observation never arrives. |
| Two-spot squaring with bounded creep, pivot and heading/position corrections | Driving through tape while squaring or anchoring to an implausible observation. |
| Brake before classifying unexpected boundary hits | Coasting through tape while deciding how to respond. |
| Tape, paper and capture distinguished in guarded slides and initial squaring | Treating red paper as tape, pivoting blindly on paper, or continuing after confirmed touch. |
| Map-disagreement stop and credible white evidence for re-anchor | Correcting the pose from a spurious line, wrong wall or unverified retry approach. |
| Joint frame/map reset and guarded inward retreat before re-survey | Reusing stale bounds or blindly backing across a partially measured wall. |
| 230 mm survey offset, guarded traverse and capture sidestep | Side-swiping tyres near a wall during localisation. |
| Swept footprint on turns and repositioning, plus look-ahead in lanes | Sweeping wheels, plow corners or a carried tyre into unsafe boundary clearance. |
| Corner squaring clearance and inboard lane entry | Swinging the plow into a corner or cutting across tape on a lateral shift. |
| Rear clearance and retreat budgets, 120 mm per turn and 160 mm net between anchors | Compounding blind reverses when backing for clearance, a retry or release. |
| Failed or short white-line backoff propagates | Turning while still too close to a line. |
| Guarded retry from a measured wall or skip the lane | Forcing a blocked lane change or squaring with insufficient tape evidence or clearance. |
| Debounced touch interrupt, brake and bounded seating push | Treating brief contact as capture or continuing a manoeuvre with a seated tyre. |
| Guarded early park, detour and straight staged pushes | Dragging the tyre while turning or striking a parked tyre with a plow arm. |
| Carry fence and end clearance for wall slides | Pushing the tyre across tape or into the next wall. |
| Bounded loss spiral and checked contact before pushing again | Chasing a lost tyre indefinitely or pushing toward a stale seat estimate. |
| Sustained final touch, on-paper estimate on both axes and red or re-touch evidence | Calling delivery on an unsupported final push. An unconfirmed delivery gets one retry. |
| Guarded confirmation retreat and final reverse with required release clearance | Shuffling across the line or calling delivery when the plow cannot clear the tyre. |
| Bounded telemetry queue, stopped display updates and concurrent tones | Print, display or speaker work delaying sensor decisions during motion. |

[Mission safeguards](../src/mission.py) · [arming checks](../src/arming.py) · [settings](../src/config.py) · [review fault-injection tests](../tests/test_review_fixes.py) · [Group A evidence](sweep-lab-calibration.md#where-group-a-lost-deliveries)

## Simulator methodology

- Each cohort has 150 runs, 50 each for centre, near edge and corner. The seed controls start pose, tyre and paper positions and noise. Match seed and placement in A/B comparisons.
- Standard seeds 0–49. Held-out seeds 50–99 provide a separate generalisation check. Later ablations and policy trials reused both sets for matched comparisons.
- Nominal recent cohorts vary wheel-diameter and axle-track scales independently by ±3%. Retain 1% in-place turn slip and heading walk while pushing (0.5° per √100 mm). The lab model adds speed-dependent axle and 1.35° physical CW yaw bias.
- Fixed scales 0.90, 0.95, 1.00, 1.05 and 1.10 set both odometry errors to the same scale while retaining slip and pushing drift. The calibration report uses standard seeds for all five rows. Smart-search also ran held-out fixed-scale cohorts.
- Strict delivery means the simulated tyre centre finishes on the portion of paper inside the white line. Robot exit means both wheel centres are simultaneously beyond the outside tape edge. Track tyre exits and runs with at least one wheel out separately. Never touched and coverage are overlapping diagnostics.
- Exclusive bucket precedence is robot exit → crash/exception → tyre exit → strict delivery → within MARKER_SIDE_MM → unconfirmed delivery → false delivery claim → marker never found → timeout → tyre lost and never recaptured → other. Break down other by terminal rule and phase. Bucket counts sum to cohort size.
- Run **python tests/sweep_report.py --jobs 3** from the repository root. Add **--offset 50** for held-out or **--odo-scale 0.90** (and repeat at each scale) to check calibration sensitivity.

[Harness](../tests/sweep_report.py) · [fixed-scale and exclusive outcomes](sweep-lab-calibration.md) · [Lab1203 bucket counts](sweep-lab1203-results.md)

## Development timeline

Counts are strict deliveries and physical-model exits. Each available cell represents 150 simulated runs. The first two rows use the original arena, geometry and noise assumptions. Later milestones change the simulator as well as the controller.

| Date (UTC) | Milestone from Git history | Std. deliveries | Held-out deliveries | Std. / held-out robot exits | Std. / held-out tyre exits |
|---|---|---:|---:|---:|---:|
| Dec 1 | Main baseline [9719acc](https://github.com/koi-commits/ev3-treasure-bot/commit/9719acc), earlier sweep | 16 | — | 5 / — | 21 / — |
| Dec 1 | Round 1 [edf22e0](https://github.com/koi-commits/ev3-treasure-bot/commit/edf22e0), grid sweep and aligned pushes | 39 | — | 4 / — | 26 / — |
| Dec 1 | Realistic noise [6978f17](https://github.com/koi-commits/ev3-treasure-bot/commit/6978f17), Round 3 checkpoint [16a5580](https://github.com/koi-commits/ev3-treasure-bot/commit/16a5580) re-scored with measured plow | 26 | 14 | 5 / 6 | 25 / 29 |
| Dec 1 | Measured-arena baseline [05a79c1](https://github.com/koi-commits/ev3-treasure-bot/commit/05a79c1), pre-Group A with Marker First off | 24 | 24 | 0 / 1 | 35 / 29 |
| Dec 1 | Group A [f55de30](https://github.com/koi-commits/ev3-treasure-bot/commit/f55de30), tighter footprint and line guards | 17 | 13 | 0 / 0 | 16 / 22 |
| Dec 1 | Calibrated [798bb0c](https://github.com/koi-commits/ev3-treasure-bot/commit/798bb0c), measured turns and dual sensing | 1 | 0 | 0 / 0 | 12 / 13 |
| Dec 2 | Lab1203 RGB [d7d79db](https://github.com/koi-commits/ev3-treasure-bot/commit/d7d79db) and re-review [ee33276](https://github.com/koi-commits/ev3-treasure-bot/commit/ee33276), CW correction and guarded lane retry | 14 | 15 | 0 / 0 | 23 / 17 |
| Dec 3 | Report-kit base [875ecee](https://github.com/koi-commits/ev3-treasure-bot/commit/875ecee), fresh nominal replay with guarded paper/tape handling | 15 | 16 | 0 / 0 | 24 / 17 |

- Main and Round 1 were also re-scored with realistic noise and the measured plow. They gave 19 and 24 standard deliveries and 18 and 18 held-out deliveries.
- Lab1203 reversed correction kept the simulator’s physical CW bias and produced 1 strict delivery in each seed set. CW remains provisional.
- Teacher candidate [93b7a49](https://github.com/koi-commits/ev3-treasure-bot/commit/93b7a49) integrated the demo and reviewed guards. [875ecee](https://github.com/koi-commits/ev3-treasure-bot/commit/875ecee) added guarded tape, paper and capture handling and supplies the trajectories below. Its fresh replay had two standard and one held-out runs with at least one wheel out.

![Historical strict deliveries, robot exits and tyre exits](report-kit/milestones.png)

[Original comparison](sweep-generality.md#results-50-seeds-per-placement) · [realistic-noise comparison](handoff-round3.md#latest-tables-real-plow-geometry-realistic-noise-150-runs-each) · [Group A](sweep-freeze-results.md) · [calibrated results](sweep-lab-calibration.md) · [Lab1203 update](sweep-lab1203-results.md)

## Alternatives considered

| Alternative | Strict deliveries, standard / held-out | Robot exits, standard / held-out | Decision evidence |
|---|---:|---:|---|
| Marker First on | 19 / 17 vs off 24 / 24 | 1 / 0 vs off 0 / 1 | Off kept. At 0.90 scale, on caused 10 robot exits vs 3 off. On gained one delivery in the 30-case interior-paper comparison (6 vs 5). |
| Dual sensing, reflection for tape and RGB for red | 4 / 7 in the Group A one-change test vs RGB 17 / 13. Adding dual sensing to calibrated turns and bias took 3 / 4 to 0 / 0. | 0 / 0 in both comparisons | RGB kept. Dual sensing adds reads and reduced deliveries. Calibrated dual sensing with all safeguards reached 1 / 0. |
| Guarded forward clearance and inset lane entry | 1 / 0 and 2 / 0 vs calibrated default 1 / 0 | 0 / 0 for all | Both left off after 300 runs each. Inset gained one standard delivery with zero held-out gain. |
| Guarded retry plus waypoint re-aim | 13 / 21 vs guarded retry 14 / 15 | 0 / 0 for both | Standard tyre exits rose from 23 to 27. The adopted profile uses guarded lane retry without the waypoint experiment. |

[Marker First](sweep-freeze-results.md) · [dual-sensing and re-aim trials](sweep-recovery-results.md) · [guarded route trials](sweep-lab-calibration.md#step-2--guarded-route-trials)

### Smart-search candidates

The win rule required ≥15% lower held-out mean capture time, ≥15 strict held-out deliveries and zero nominal held-out robot exits. Capture time uses captured runs. All candidates had zero nominal robot exits on both seed sets, and all shared the baseline’s robot exit during localisation on held-out 0.90 near-edge seed 79.

| Policy | Deliveries std. / held-out | Held-out captures / 150 | Held-out mean / p90 capture (s) | Held-out tyre exits | Why it stayed off |
|---|---:|---:|---:|---:|---|
| Lab1203 baseline | 14 / 15 | 110 | 118.7 / 203.9 | 17 | Comparison row |
| Coverage per second | 14 / 18 | 100 | 112.5 / 213.0 | 19 | 5.2% faster mean, 2.9% on paired captures, slower p90 and fewer captures. |
| Coarse-to-fine | 18 / 16 | 97 | 113.5 / 232.9 | 24 | 4.4% faster mean, 1.1% paired, fewer captures and seven more tyre exits. |
| Goal anchoring | 19 / 17 | 106 | 121.8 / 221.3 | 15 | Two fewer tyre exits but 2.6% slower mean. |
| Short axis first | 16 / 15 | 103 | 137.6 / 250.9 | 27 | 15.9% slower mean and 56.2 average turns versus 39.2 for baseline. |

[9,000-run experiment at 35cb4cc](https://github.com/koi-commits/ev3-treasure-bot/blob/35cb4cc/docs/smart-search-exp.md)

## Trajectories

Arena panels show estimated axle-centre paths and planned lanes. The dashed pre-localisation records have their own axes. Arena bounds and estimated swept coverage apply to the aligned path. Score deliveries and exits using simulator ground truth.

**Fast delivery · centre seed 10**

Early touch at 1.861 s, then parking and localisation. Strict delivery at 192.589 s of simulator time, the fastest in the standard replay.

![Fast delivery trajectory](report-kit/trajectory-fast-delivery.png)

**Tyre recovery · near-edge seed 19**

Loss at 185.714 s, recapture at 194.038 s, strict delivery at 222.192 s of simulator time.

![Recovery trajectory](report-kit/trajectory-tyre-recovery.png)

**Blocked-lane replan · corner seed 49**

Lane 1 on a later pass blocked at 283.197 s. The controller skipped it and completed lane 2 at 290.200 s. No wheel crossed the outside tape edge. The controller reported delivery, but the simulator scored a miss.

![Blocked-lane trajectory](report-kit/trajectory-blocked-lane.png)

Reproduce with **python tests/sweep_report.py --jobs 3 --logs /tmp/ev3-report-runs** and **python tools/plot_run.py LOG --plow-width-mm 112 -o FIGURE.png**. Use **centre_10.log**, **near_edge_19.log** and **corner_49.log**. Plot titles use the mission log’s clock and outcome. Captions give the simulator’s scoring clock and outcome.

## Next lab session

| Item to fill in after the test | Result |
|---|---|
| Calibration and setup (date, firmware, battery, mount revision) | TODO-1203 |
| S3 and S4 RGB thresholds and floor/white/red signatures | TODO-1203 |
| Measured plow mouth and seated tyre protrusion | TODO-1203 |
| Physical +90°/−90° residual direction and magnitude, before and after correction | TODO-1203 |
| Touch rest and off-centre seat checks, longest moving release, +90° release, angled approach | TODO-1203 |
| Capture-only and empty sweep outcomes, line crossings and stops | TODO-1203 |
| Full run, centre placement (time, delivery, tyre exit, wheel crossing, stop position, log/video) | TODO-1203 |
| Full run, near-edge placement (same fields) | TODO-1203 |
| Full run, corner placement (same fields) | TODO-1203 |
| Teacher live test result, narration notes and log/video links | TODO-1203 |

[Bring-up sequence](bringup-v3.md) · [live-test runbook](live-test-runbook.md) · [run sheet](run-sheet-v3.csv)
