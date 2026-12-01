# Search generality: grid sweep (mission v4), 2026-12-01 — offline only

Goal: tyre (Ø67, r = 33.5 mm) and red paper placed **anywhere**; current hardware (no gyro,
touch S1 at the plow apex, colour S3 left 67/32 mm for line work, colour S4 right as guard,
plow front 143 mm). Everything below is **simulation**: nothing here has run on the robot.
It is all behind `config.SEARCH_STRATEGY = "grid"`; `"v3"` restores the previous search.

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
