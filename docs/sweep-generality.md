# Search generality: grid sweep (mission v4), 2026-12-01 — offline only

Goal: tyre (Ø67, r = 33.5 mm) and red paper placed **anywhere**; current hardware (no gyro,
touch S1 at the plow apex, colour S3 left 67/32 mm for line work, colour S4 right as guard,
plow front 143 mm). Everything below is **simulation**: nothing here has run on the robot.
It is all behind `config.SEARCH_STRATEGY = "grid"`; `"v3"` restores the previous search.

## Fix round 2 (Codex review of PR #11), 2026-12-01 — status

Same 150 scenarios (50 seeds × centre / near edge / corner, 1 % turn slip), report now also
breaks failures down by phase (`python tests/sweep_report.py`).

| step (commit) | delivered | tyre pushed out | never touched | robot out | claimed, not on paper | DELIVERY_UNCONFIRMED | marker never found |
|---|---|---|---|---|---|---|---|
| start of round (PR as opened) | 39 | 26 | 4 | 4 | 15 | – | 15 |
| checkpoint: phase labels, new flags off, lane fence along the lane heading | 31 | 34 | 3 | 2 | 19 | – | 15 |
| Codex #1 localization retry / #5 read-only logging / #6 telemetry queue | (no intended motion change; not re-measured) | | | | | | |
| Codex #4 confirmed delivery | 26 | 37 | 3 | 2 | 14 | 4 | 13 |
| Codex #2 blocked turns, squaring cap, touch interrupt ON | 27 | 34 | 4 | 3 | 16 | 1 | 16 |
| Codex #3 brake-first, footprint check (current) | **26** | **32** | 5 | **1** | 12 | 5 | 22 |

Tyre pushed out by phase (current): wall-measurement traverse 12, lane change 7, lane 3,
lane-end squaring 3, marker scan 3, other 4.

Odometry drift (both scale errors fixed, 150 runs each; before = Codex #2 commit, after = current):

| scale | delivered before → after | tyre out | never touched | robot out |
|---|---|---|---|---|
| 0.90 | 1 → 1 | 22 → 24 | 50 → 51 | 2 → 4 |
| 0.95 | 2 → 3 | 31 → 37 | 21 → 21 | 5 → 6 |
| 1.05 | 1 → 1 | 36 → 30 | 35 → 35 | 20 → 21 |
| 1.10 | 0 → 0 | 32 → 29 | 49 → 49 | 44 → 41 |

**The sweep does not survive a 5 % calibration error**: everything depends on
`WHEEL_DIAMETER_MM` / `AXLE_TRACK_MM` being right to ~1 % (lab: calibrate_geometry.py first).
`tests/test_drift.py` pins the current safety at these scales as a ratchet (12 fixed runs each).
A 360° turn calibration on W1 (`GRID_TURN_CAL`) was tried: with 1 % random slip per turn a
single turn measures the slip, not the scale (±3.6°), so it is off.

Measured and left off: two-wall localization (`GRID_LOC_WALLS = 2`: 19 delivered / 17 out /
1 robot out, but 36 marker misses); slow zone before lines (`GRID_SLOW_ZONE_MM = 150`: 28 vs 27
delivered, but together with the touch interrupt it fails the existing 3/8 full-mode contract
test, which was not loosened).

Not done in this round (in priority order): Codex #8 CAPTURE events in capture/sweep mode,
paper size as `PAPER_W_MM` / `PAPER_H_MM` + minimum paper size always found, both-sensor red
check, corner slide-out, plot_run / summarize_runs PNGs in the PR, Codex #7 held-out seed set
and single-wheel crossing metric.

## Lab test list, session 2 (checks of the simulator's assumptions)

### 0. Odometry test — run this FIRST (10 minutes; these numbers set the simulator noise)

Fresh battery, the competition floor, tyre NOT in the plow unless stated. Write every
number into `docs/run-sheet-v3.csv` (one row per trial).

| # | what | how | write down | sets in the sim |
|---|---|---|---|---|
| 0a | straight 1 m, 3× | mark the axle centre on the floor, `drive.straight(1000)`, measure the real distance with a tape | real mm per 1000 mm commanded | `odo_dist_scale` (= 1000 / real); also fix `WHEEL_DIAMETER_MM` by the same ratio |
| 0b | 4 × 90° in place, 3× | square the robot on a line (or a ruler on the floor), `drive.turn(90)` four times, square again | final heading error in degrees (protractor or the two-spot squaring: `atan2(dL - dR, 64)`) | per-turn error / 360 -> `odo_turn_scale`; spread across the 3 trials -> `turn_slip_sd`; fix `AXLE_TRACK_MM` by the mean |
| 0c | 4 × 90° while pushing the tyre (tyre seated) | same as 0b with the touch pressed | extra heading error vs 0b | carry slip (`carry_walk_deg`) |
| 0d | 10-lane mini sweep, 1× | empty arena, `MISSION_MODE = "sweep"`, stop after 10 lanes (CENTER button) | robot end position vs the `POSE` it printed last (tape from two walls), `turn_k` in the SUMMARY | end-position error / 10 lanes -> overall drift; compare with the sim's ±3 % run |

Pass for this strategy: 0a within ±1 % and 0b within ±2° per 360° after recalibration. If 0b
spread is > 2°, turn slip is worse than the simulator's 1 % and the lane spacing must shrink.

### 1–6. Further checks (write results into `docs/run-sheet-v3.csv`)

1. **Off-centre tyre on a turn.** Put the tyre in the plow 10–20 mm off-centre (touch pressed),
   drive an arc to the side *away from* the tyre (40 mm/s at 35 °/s, then 70 mm/s at 35 °/s),
   5 tries each side. Does it slide out of the V before 90°? (Sim: yes, always; that is why
   delivery uses straight pushes. If not on the robot, `CAPTURE_STOP_SEARCH = True` and arcs
   become usable.)
2. **Where the touch presses.** Push the tyre straight in at lateral 0, 10, 20, 30, 40 mm:
   at which tyre-centre distance from the axle does S1 press, and does a tyre at 20–40 mm
   wedge on an arm without pressing? Measure `OBJ_LEAD_MM` (expected 85–105).
3. **Squaring at a lane end.** Lane toward a wall with a tyre 50 mm in front of the line,
   once in the plow mouth and once at a plow side-wall tip. With `GRID_SQUARE_EVERY = 1`:
   does the squaring creep push it over the line? Measure the plow overhang when both spots
   see the line (sim: 76 mm).
4. **Turn-error learning after 10 lanes.** Empty arena, `MISSION_MODE = "sweep"`, note
   `turn_k` in the SUMMARY and measure by tape the lane positions of lanes 1, 5, 10 at both
   ends (planned spacing 80 mm). Repeat with `GRID_LEARN_TURN_SCALE = False`. Drift > 30 mm
   at lane 10 means the calibration (AXLE_TRACK_MM) is not good enough for this strategy.
5. **Random turn slip.** 10 × `rotate(360)` on the spot, squaring on a line before and after
   each: sd of the error (sim assumes 1 % = 3.6° per 360°).
6. **Telemetry timing.** Run `sweep` with the terminal connected and with `GRID_LOG = False`:
   compare the stop distance at lane ends (log lines are queued, ≤ 2 per 50 ms tick).

## How to reproduce

```
python tests/sweep_report.py                 # 50 seeds x {centre, near_edge, corner}, ~1 min on 4 cores
python tests/sweep_report.py --slip 0        # without random turn slip
python tests/sweep_report.py --json r.json --logs logs/   # per-run JSON + mission logs (docs/log-format.md)
python tests/sweep_report.py LOSS_SPIRAL=False            # any config override
```

Scenario per seed: arena 1236 × 723 (config prior), robot start ≥ 150 mm inside with a random
heading, red paper 150 mm on a random wall at a random position (corners included), offset
±37.5 mm across the line, tyre by placement (`centre` ≥ 150 mm from all lines, `near_edge`
40–100 mm from one line, `corner` 40–100 mm from two). Odometry per seed: wheel diameter and
axle track errors up to ±1 % and a random **slip of sd 1 % on every in-place turn** (new sim
option `turn_slip_sd`, default 0 so old tests are unchanged): that is the heading drift a
robot without a gyro has. Metrics are ground truth: delivered = tyre centre on the part of the
paper inside the line.

## Results (50 seeds per placement)

With 1 % turn slip (main result):

| placement | before (main): delivered / tyre out / never touched / robot out | after (grid): delivered / tyre out / never touched / robot out | median time all (before → after) |
|---|---|---|---|
| centre | 14 / 5 / 2 / 3 | **22** / 4 / 1 / 2 | 268 → 283 s |
| near edge | 2 / 10 / 13 / 1 | **11** / 12 / 0 / 0 | 255 → 310 s |
| corner | 0 / 6 / 17 / 1 | **6** / 10 / 3 / 2 | 263 → 310 s |
| **all** | **16 / 21 / 32 / 5** | **39 / 26 / 4 / 4** | 262 → 306 s |

Without slip (`--slip 0`): before 24 / 18 / 30 / 3 → after **52** / 31 / 5 / 0.

Failure breakdown (with slip, 150 runs):

| | before | after |
|---|---|---|
| delivered | 16 | 39 |
| tyre never touched | 32 | 4 |
| touched, never seated | 34 | 31 |
| seated, then lost / not delivered | 42 | 21 |
| claimed DELIVERED but not on the paper (mostly 3–17 mm short/over across the line) | 5 | 15 |
| captured but marker never found | — | 14 |
| tyre pushed out (phase) | 21 (lane 12, edge_probe 3, marker_scan 4, carry 2) | 26 (lane 13, localize 10, other 3) |
| robot left arena | 5 | 4 (all in lanes) |

### Config flags (each measured against the final defaults, 50 seeds × 3, with slip)

| flag | default | delivered / tyre out / robot out with the flag flipped | final defaults |
|---|---|---|---|
| `GRID_ALIGNED_PUSH` (deliver by straight pushes, no turning with the tyre) | True | 17 / 24 / 6 (False, measured before the last two default changes) | 39 / 26 / 4 |
| `CAPTURE_STOP_SEARCH` (carry the tyre along the walls to find the marker) | **False** | 28 / 37 / 7 (True) | |
| `LOSS_SPIRAL` (back up + spiral around the loss point) | True | 26 / 27 / 4 (False) | |
| `LANE_PLAN = "long_axis"` (start at the nearest corner, lanes along the long axis) | long_axis | 37 / 28 / 7 (`first_wall`) — within noise | |
| `GRID_LEARN_TURN_SCALE` (learn the turn scale from consecutive squarings) | True | 26 / 36 / 5 (False) | |
| `GRID_HUG` (edge lanes creep to the wall until the spot touches it) | **False** | 30 / 28 / 7 (True, before `GRID_SQUARE_EVERY = 3`) | |
| `GRID_SQUARE_EVERY` (line squaring at every n-th lane end) | 3 | 30 / 28 / 7 (1, measured with `GRID_HUG` True) | |
| `GRID_LOG` (event lines + on-board coverage grid) | True | logging only | |

Noise: re-running a variant with an unrelated change moves the total by about ±4.

## What changed (all new keys are at the end of `src/config.py`; no existing value changed)

**Why the old search missed tyres** (coverage maps from `tests/diagnostics_v3.py`, 30 mm
cells): the axis came from a 3–4 point fit of white hits and was often off by tens of
degrees; the boundary model then ended lanes after 0 mm (`geofence 0`) and the sweep stopped
after "3 empty sweeps" with 23 % of the floor never under the plow; the strips along the walls
and the corners were the gaps. Odometry heading errors (no gyro) made odd lanes drift by
~35 mm per lane once a turn-scale error was present.

1. **Localization by line squaring** (`square_free`, `grid_localize`): the first wall is
   squared with both colour spots (`atan2(dL − dR, 64)`) — the axis is measured, not fitted.
   Then the robot measures all four walls at 165 mm from the side wall (clear of the 40–100 mm
   edge band): W2 at one end of W1, W4 at the other, W3 opposite W1. The W1/W2 corner is
   the log frame origin. A tyre met on the way is parked (remembered) and passed beside.
2. **Lanes** (`grid_lanes`, `grid_run_lane`): boustrophedon from the nearest corner along the
   long axis, spacing 80 mm (sim capture width is ±55 mm; tyres at 60–95 mm are pushed
   sideways to 95.5 mm, so 41–110 mm spacing catches them on the next lane), edge lanes at 55 mm
   from the line. **Lanes end at the odometry geofence (plow front 20 mm before the line)**; a
   line under a colour spot is an emergency brake (with a large position fix afterwards).
   Every 3rd lane end, away from corners, squares on the line for heading + position.
   The turn scale is learned from those squarings (no gyro). Lateral shifts drive plow-first and stop 150 mm
   from a wall; edge lanes slant in (≤ 20°). Reverse moves are short (≤ 150 mm) and fenced:
   a long reverse has no sensor on the line and was the main way the robot left the arena.
   In-place turns check that the plow corners do not swing over a line (back off first).
3. **Near-edge tyres**: lanes along a wall push the tyre along it; at lane ends the tyre seats
   64 mm from the line. Delivery never pushes it outward: see 5.
4. **Marker anywhere**: red hits are recorded during the whole mission (carrying included);
   estimate = mean of hits after outlier rejection (`MARKER` line). Before delivering, the
   paper is measured with the empty plow: along-wall extent (scan lane 42 mm from the wall)
   and inner-edge depth (one perpendicular probe); target depth = (depth + 18)/2 because a tyre
   wedged on a plow arm sits ~18 mm ahead of `OBJ_LEAD_MM` in the sim.
5. **Capture**: touch → push 25 mm to seat → stop searching. Marker known: deliver. Unknown:
   leave the tyre (`CAPTURE_STOP_SEARCH = False`), scan the walls with the empty plow
   (two laps, opposite directions), come back. **Delivery = straight pushes** (release, stand
   behind the tyre on the line to the goal, push; via a standoff 250 mm in front of the paper).
   In the sim, any arc with an off-centre tyre slides it out of the V (tangential friction
   model), so no turning with the tyre unless unavoidable. A tyre against a wall is first slid
   along its wall; only if the paper still cannot be reached is it carried out with tight
   arcs (R ≈ 65 mm, 40 mm/s at 35 °/s; R 49 mm loses it).
6. **Loss recovery**: touch released while pushing, or the push passed the tyre estimate by
   90 mm → `LOSS`, back up, square spiral around the estimate (radius +25 mm per 90°, i.e.
   100 mm per lap < 110 mm capture width), `RECOVER` on re-capture.
7. **Logging** for the plot tool: `POSE / ARENA / LANE / RED / MARKER / CAPTURE / LOSS /
   RECOVER / DELIVERED / EXIT`, integers, start-corner frame — see `docs/log-format.md`.
   On-board coverage grid (50 mm) printed as `COVERAGE` + `GRIDROW` at exit.

Simulator: tyre radius is 33.5 mm everywhere the reports use it (`tests/viz.py` was 25);
`turn_slip_sd` added. `tests/test_grid.py`: Arena / coverage / target unit tests, scenario
checks, 3 full sim runs that must deliver with integer log lines, and a guard against
f-strings and `hypot`/`tanh` in `src/`. MicroPython v1.22.2: `mpy-cross` on every `src/*.py`,
`mpy_logic_check`, and `ci_mpy_sim.sh full|edge|demo` pass locally.

## Still weak (in priority order)

1. **Corners** (6/50): in-place turns near a corner sweep the 143 mm plow through the
   corner zone and push the tyre deeper, where it cannot be seated with the plow front kept
   before the line; tyres there are often touched but never seated.
2. **Tyres pushed out during localization** (10/150): the three squarings put the plow front
   ~76 mm over the line at three random places.
3. **Delivery precision** (15 false claims): mostly 3–17 mm across the line on papers whose
   inside part is only 18–35 mm deep. Odometry error ≈ that size. `OBJ_LEAD_MM` must be measured.
4. **Marker not found** (14): the paper scan runs 42 mm from the wall; with drift the wall-side
   spot can stay off thin papers. A parked tyre shoved by a later move is pushed at a stale
   estimate (miss → spiral at the wrong place).
5. The sim's contact model (tangential friction, touch zone 20 mm deep) decides several
   choices above (no arcs with the tyre, seat push); the real plow may behave differently.

## Lab checklist (config only)

1. `MISSION_MODE = "sweep"` first: watch localization (3 squarings, `ARENA` ≈ 1236 × 723) and
   2–3 lanes; lanes must stop with the plow front before the line.
2. Measure `OBJ_LEAD_MM` (tyre centre when the touch is pressed) — delivery depth depends on it.
3. If squaring at lane ends pushes things over the line: `GRID_SQUARE_EVERY = 99`.
4. If the robot drifts toward walls in edge lanes: `GRID_HUG = True`.
5. If turns are clearly over/under: `AXLE_TRACK_MM` first; `GRID_LEARN_TURN_SCALE` then only
   trims it (prints `turn_k` in the SUMMARY).
6. `SEARCH_STRATEGY = "v3"` returns to the previous search.
