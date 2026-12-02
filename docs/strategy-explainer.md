# How the EV3 finds and delivers the tyre

The EV3 starts inside a rectangular arena with a detectable white boundary, an unknown pose, and no prior for the tyre or red paper position. It has wheel odometry, down-facing colour sensors, and a touch switch in its V-shaped plow. Arena dimensions provide a provisional fence until the robot measures the lines.

It seeks the boundary, squares on the line with both colour spots, and uses adjacent walls to anchor heading and position. Then it sweeps alternating 80 mm lanes. Later passes rotate the lane family by 90° to reach gaps near the ends. Line observations re-anchor odometry. If a turn is blocked, it can try an inboard entry, skip the lane, or return to a measured line and retry. A newly measured wall can trigger a fresh lane plan.

Debounced touch stops the search. A short seating move checks that the tyre stays in the plow. When the red goal is unknown, the default route parks the tyre, searches the walls, then returns. Delivery stages behind the tyre for straight pushes. Contact loss triggers a short reverse and a bounded spiral around the last estimated tyre position. A fresh touch and seating check allow recovery. Final release requires a guarded reverse with enough clearance and a delivery check.

```mermaid
stateDiagram-v2
    direction LR
    state "SWEEP lane k/N" as SWEEP
    state "LOST-SPIRAL" as LOST
    [*] --> ARMING
    ARMING --> SWEEP: localize on lines
    SWEEP --> RECOVER: blocked lanes
    RECOVER --> SWEEP: re-anchor or resume
    SWEEP --> CAPTURE: debounced touch
    CAPTURE --> SWEEP: park and find red
    CAPTURE --> PUSHING: tyre seated or retrieved
    PUSHING --> DELIVERING: final approach
    PUSHING --> LOST: contact lost
    DELIVERING --> LOST: loss or miss
    LOST --> RECOVER: spiral and reseat
    RECOVER --> PUSHING: tyre recovered
    DELIVERING --> DONE: guarded release and confirmation
    SWEEP --> DONE: search exhausted
```

## Sweep report

Standard seeds 0–49 vary placement, start pose, and wheel/axle scale independently by ±3%. Held-out seeds vary the same inputs and were reserved from tuning. Fixed-scale cohorts apply the same error to wheel and axle odometry, probing sensitivity to systematic calibration error. Generality here means the search can start without a known tyre position. Delivery, especially near corners, remains a limitation.

| Standard placement | Runs | Strict delivery | Tyre out | Never touched | Robot out | One wheel out | Median s (all / delivered) | Coverage |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Centre | 50 | 8 | 8 | 3 | 0 | 0 | 236 / 299 | 77% |
| Near edge | 50 | 5 | 10 | 3 | 0 | 0 | 230 / 295 | 81% |
| Corner | 50 | 1 | 5 | 13 | 0 | 1 | 278 / 255 | 79% |
| **All** | **150** | **14** | **23** | **19** | **0** | **1** | **236 / 295** | **79%** |

Strict delivery uses the simulated tyre centre on the in-bounds part of the red paper. Robot out means both wheels beyond the line simultaneously.

| Generality check | Runs | Strict delivery | Tyre out | Never touched | Robot out | Coverage |
|---|---:|---:|---:|---:|---:|---:|
| Held-out 50–99 | 150 | 15 | 17 | 11 | 0 | 80% |
| Fixed scale 0.95, seeds 0–7 | 24 | 2 | 2 | 3 | 0 | 78% |
| Fixed scale 1.05, seeds 0–7 | 24 | 0 | 9 | 3 | 0 | 84% |

The fixed-scale rows sample eight starts per placement on this branch. The standard cohort had 10 false-delivery calls, 24 unrecovered losses, and 23 runs that ended without finding red. Those are exclusive outcomes, with exits counted first. The full held-out cohort is recorded in the [baseline lab benchmark](sweep-lab1203-results.md#after-the-re-review-fixes-of-6e3c641-cw-correction).

## Demo timing

All 150 standard runs matched `ee33276` with the flags off and with both on at zero I/O delay, including elapsed time and path samples. With 30 ms simulated I/O, outcomes, boundary exits and final tyre positions still matched. The extra time shifted the timestamped path and coverage samples.

The largest controller-clock increase was 4.11 s. The largest I/O budget was 5.22 s (126 frames and 48 tone dispatches at 30 ms each). Budget **about 9 s per run** as a conservative estimate for this cohort, including all 65 ms tones in series and up to 0.5 s for the final stopped screen. Most tones play during the run.

For parity, save four JSON reports with `python tests/sweep_report.py --json FILE` at the baseline, on this branch with defaults, and with `SHOW_MINIMAP=True BEEP_EVENTS=True` at `--demo-delay-ms 0` and `30`. Compare them with `python tests/check_demo_sweep.py base.json off.json on.json delay.json`. The mock charges each LCD refresh and speaker dispatch at 30 ms. It advances the stationary sweep clock for screen I/O, and the audio task runs alongside the controller. This is a simulator estimate.

| Standard centre, seed 8 | Held-out near edge, seed 51 |
| --- | --- |
| <img src="img/strategy_centre_08.png" width="320" alt="Centre route with strict delivery"> | <img src="img/strategy_near_edge_51.png" width="320" alt="Near-edge route with contact loss and recovery"> |
| Strict delivery. | Loss and recapture. The controller reported delivery. The tyre finished short of the paper. |

The plots show the robot’s estimated map and path. The table grades deliveries using simulator ground truth.

In `MISSION_MODE = "full"` with `SEARCH_STRATEGY = "grid"`, set `SHOW_MINIMAP = True` and/or `BEEP_EVENTS = True` in `src/config.py` for the full grid demo. The EV3 screen shows up to 32 recent lane traversals, a pose dot and heading, and an X at the red estimate. It refreshes at stationary checkpoints. The concurrent audio task plays red sighting (970 Hz), capture (740), loss (330), replan (540), and delivery (1180), each for 65 ms.
