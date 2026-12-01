# Mission event log format (v4 grid sweep)

`src/mission.py` prints these lines on stdout during `MISSION_MODE = "full"`, `"capture"`
or `"sweep"` with `SEARCH_STRATEGY = "grid"` and `GRID_LOG = True` (the default). The same
lines come from the real robot (Pybricks terminal / `pbrun.cmd` capture) and from the
simulator (`tests/sweep_report.py --logs DIR` writes one file per run). A plot tool only
needs to read lines whose **first token** is one of the tags below and ignore everything
else (the robot also prints `[  t] ...` event text, `  trace ...` lines and a SUMMARY).

`GRID_LOG` only switches printing: the controller never reads anything the logger
produces (a test runs the same seeds with logging on and off and requires identical motion).
All values are **integers** (cheap to print on the EV3; no f-strings), separated by single
spaces, one event per line.

## Coordinate frame

* Origin = the **start corner**: the corner of the first wall the robot squares on (W1) and
  the wall it reaches next driving along W1 (W2). Both are measured by two-spot line
  squaring during localization, about 25 s after start.
* x and y run along the two walls, **positive into the arena**, right-handed
  (counter-clockwise from +x to +y seen from above), in **mm**. So the arena interior is
  roughly `[0, ~1236] x [0, ~723]`, but which wall is x depends on where the robot started:
  read `ARENA` for the extent.
* Heading: degrees, **counter-clockwise from +x** (math convention), -180..180.
* The frame is fixed once defined. Later odometry corrections (line squaring, side-wall
  touches) move the robot inside this frame, they do not move the frame, so a position
  correction can show as a small jump in `POSE`.
* Before the corner is known the robot keeps its poses (`POSE`, every 200 ms, up to 400)
  and events in a buffer; they are printed in the corner frame right after the first
  `ARENA` line, with their original timestamps. Plot tools should sort by `t_ms` if they
  need time order.

If a run ends before the start corner is known, the buffered lines are printed at exit
after a `FRAME odometry` line, in the odometry frame: origin = start pose, +x = heading at
start, +y = its left, heading counter-clockwise from +x.

## Lines

| Line | When | Fields |
|---|---|---|
| `POSE <t_ms> <x_mm> <y_mm> <heading_deg>` | every `POSE_LOG_MS` (200 ms), also during blocking moves | robot axle centre |
| `ARENA <xmin> <ymin> <xmax> <ymax>` | when the frame is made and whenever the wall estimate changes | interior (inner edges of the white line); `xmin = ymin = 0` by construction |
| `LANE <n> <x0> <y0> <x1> <y1>` | before each planned lane (sweep, marker scan) | lane centreline from wall to wall in travel direction; `n` counts from 1 over the whole run |
| `RED <t_ms> <x_mm> <y_mm>` | each red hit (either colour spot, de-duplicated to 15 mm), whole mission incl. carrying | position of the spot that saw red |
| `MARKER <x_mm> <y_mm>` | marker estimate changed by > 5 mm (needs `MARKER_MIN_HITS` = 3 hits) | mean of red hits after outlier rejection (`marker_center()`) |
| `CAPTURE <t_ms> <x_mm> <y_mm>` | touch capture confirmed, in every mode (full, capture, sweep), or tyre met and parked during seek/localization | estimated tyre centre (`OBJ_LEAD_MM` ahead of the axle) |
| `LOSS <t_ms> <x_mm> <y_mm>` | carried tyre lost, or a push to a parked tyre missed it | last tyre estimate (spiral centre) |
| `RECOVER <t_ms> <x_mm> <y_mm>` | tyre re-captured by the loss spiral | new tyre estimate |
| `DELIVERED <t_ms> <x_mm> <y_mm>` | push to the target finished, just before reversing away | estimated tyre centre (robot's belief, not verified) |
| `EXIT <t_ms> <reason...>` | end of the mission (all modes, whenever `GRID_LOG = True`) | `reason` = rest of the line, e.g. `DELIVERED (unverified, check by eye)`, `END object not found`, `ABORT ('mission timeout',)` |

Timing: event lines are queued (at most `GRID_LOG_QUEUE` = 64) and printed at most
`GRID_LOG_LINES_PER_TICK` = 2 per 50 ms control period, at the start of the period (after the
previous drive command, before the next sensor sample), so a slow terminal cannot sit
between a boundary reading and the brake. Lines can therefore appear up to a few hundred
ms after their `t_ms`; sort by `t_ms`. The queue is flushed completely only while the
robot stands still (when the frame is made, and at exit). If the queue ever overflowed,
the oldest lines were dropped and `LOGDROP <n>` is printed before `COVERAGE`.

Extra lines (optional to read):

| Line | Fields |
|---|---|
| `COVERAGE <cell_mm> <covered> <total>` | on-board coverage grid summary at exit (cells whose centres lie inside `ARENA`) |
| `GRIDROW <j> <cells>` | one row of that grid, `j` = row index from y = 0 (printed from the top row down), `cells` = one character per `cell_mm` column from x = 0: `#` = the plow capture zone passed over it, `.` = never. Covered = the seat line of the plow (±40 mm at `OBJ_LEAD_MM`) while not carrying. |

Simulator logs written by `tests/sweep_report.py --logs` additionally end with
`@TRUTH ...` lines (true arena, paper rectangle, start pose, tyre start/end, true robot
and tyre path in **simulator** coordinates). They never reach the robot and are not in the
corner frame.

## Example (simulator, `centre` seed 1)

```
ARENA 0 0 723 723
POSE 0 317 1080 -137
POSE 217 308 1072 -137
...
ARENA 0 0 723 1230
LANE 1 675 1230 675 0
LANE 2 595 0 595 1230
CAPTURE 104563 435 814
RED 185974 2 1000
MARKER 2 1021
DELIVERED 249941 10 1035
COVERAGE 50 330 375
GRIDROW 24 .####..........
EXIT 250991 DELIVERED (unverified, check by eye)
```
