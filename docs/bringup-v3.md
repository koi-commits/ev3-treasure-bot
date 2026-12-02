# EV3 bring-up for 2026-12-03

Use `LAB_PROFILE = "lab1203"` in `src/config.py`. It uses RGB on both colour spots, 90°/s turns at 200°/s², four grid passes, and guarded lane retry. Marker First is off. Verify left motor C, right motor B, touch S1, and colour S3 left and S4 right. Both spots are 67 mm ahead of the axle, 32 mm off centre, and 7 mm above the floor. The arena interior is 1100 × 730 mm.

Run these commands from the repository root in PowerShell. Keep the robot attended on a clear floor. Press RIGHT to start each armed move and keep hands clear once it starts. CENTER stops the running program. Use live terminal output for prompts, or open a second PowerShell with `Get-Content <log> -Wait` while recording the logs. Rename each log before repeating a run.

| Order | Command | Setup and what to record |
|---|---|---|
| 1. Check environment | `.\pbrun.cmd src\check_env.py *> logs\1203-env.txt` | Verify the ports, both colour sensors, and battery. Check plow clearance with the tyre seated. |
| 2. Touch a and b | `.\pbrun.cmd src\probe_touch.py *> logs\1203-touch-static.txt` | Leave `SECTIONS = "ab"`. Press and release the sensor during the 10-second trace. Seat the tyre centred, 20 mm left, and 20 mm right at the three prompts. Press RIGHT to sample and record the yes/no results. |
| 3. Turn bias | `.\pbrun.cmd src\probe_turn_bias.py *> logs\1203-turn-bias.txt` | Use the arena floor surface and an empty plow. Align with a heading line on the floor before each pass. After each set of ten +90°/−90° pairs, record the physical residual in degrees **and** CW or CCW before realigning. Record the printed encoder heading too. |
| 4. Set bias direction | Edit `src/config.py` | Set `TURN_BIAS_DIR` to `"cw"` or `"ccw"` according to the **uncompensated physical residual**. CW is provisional. Check that the compensated pass reduces the residual, repeating the probe if you changed direction. `TURN_BIAS_DEG` controls magnitude independently. |
| 5. Calibrate both spots in RGB | `.\pbrun.cmd src\calibrate.py *> logs\1203-rgb-edge.txt` | With the robot stationary, put both spots on the dark floor, then square the robot to the tape so both spots are on white. Use RIGHT at each prompt. Check both channels report PASS and record the brightness thresholds. |
| 6. Calibrate the marker | `.\pbrun.cmd src\calibrate_marker.py *> logs\1203-marker-left.txt` | Sample floor, tape, and solid red. Keep the active spot clear of the white “1”. Check PASS and live classification. Set `CALIBRATION_SPOT = "right"` and repeat into `logs\1203-marker-right.txt`. Copy both sets of signatures and brightness thresholds into config and set `COLOR_CONFIRMED = True` after both checks pass. |
| 7. Touch c, d, and e | `.\pbrun.cmd src\probe_touch.py *> logs\1203-touch-motion.txt` | Set `SECTIONS = "cde"`. For c, seat the tyre and use a lane with at least 1.5 m clear floor outside the test arena for the 1000 mm push. Record all observed releases and the longest. For d, reseat the tyre in a clear area and record whether it releases on +90°. For e, start with touch open and tape out a 30° approach that meets the tyre on one plow arm within 250 mm. Record whether touch fires. Reposition and press RIGHT separately for each move. |
| 8. Capture | `.\pbrun.cmd src\mission.py *> logs\1203-capture.txt` | Set `MISSION_MODE = "capture"`. Start with the tyre in the interior. Check that the robot sees touch and stops with the tyre seated. |
| 9. Sweep | `.\pbrun.cmd src\mission.py *> logs\1203-sweep.txt` | Set `MISSION_MODE = "sweep"`. Run with an empty arena and check lane ends, line squaring, and blocked-lane retries. |
| 10. Full mission | `.\pbrun.cmd src\mission.py *> logs\1203-full-centre.txt` | Set `MISSION_MODE = "full"`. Run centre, near-edge, and corner tyre placements. Use a separate log and video for each. Record delivery, any tyre or robot exit, and the physical stop position. |

## Mission arming checks (added 2026-12-02)

`mission.py` checks the robot before it shows `RIGHT to start`. If any check fails, the brick light turns red and the screen and log show `ARM REFUSED`, followed by one line for each failed check. The log also prints `result: ARM REFUSED: ...`. The messages stay on screen for 30 s, then the program ends without moving. Fix the listed items and run it again.

| Message | Fix |
|---|---|
| `COLOR_CONFIRMED is False` | Set it to `True` in `src/config.py` only after both spots PASS in step 6. |
| `S3 RGB CAL_REV not v3-2026-11-17` / `S4 …` | That side was not calibrated on the current hardware. Steps 5 and 6 now print `RGB_CAL_REV = "…"` (left) and `RIGHT_RGB_CAL_REV = "…"` (right) next to the values. Paste those lines too. If the sensors are re-mounted, bump `HARDWARE_REV` in `src/config.py` and recalibrate both sides. |
| `S4 RGB threshold missing` / `S4 signatures missing` | Paste `RIGHT_RGB_EDGE_BRIGHT` and `RIGHT_SIGNATURES` from the `CALIBRATION_SPOT = "right"` run. The right spot no longer borrows the left values. |
| `S3/S4 signature bad: floor/white/finish` | A surface is missing from the pasted signatures. Re-run `calibrate_marker.py` for that spot. |
| `S3/S4 threshold not between floor/white` | The threshold and signatures come from different runs. Paste both from the same run. |
| `S3/S4 colour sensor missing` / `not readable` | Check the cable and port. |
| `S1 touch sensor missing` / `not readable` | Check the touch cable on S1. |
| `S1 pressed at start (stuck/tyre)` | Clear the plow and check that the touch sensor springs back. |
| `USE_RIGHT_SENSOR is False` / `USE_TOUCH is False` | Set it back to `True`. |

With the committed `src/config.py`, the gate refuses with `COLOR_CONFIRMED is False`, `S3 RGB CAL_REV not v3-2026-11-17`, `S4 RGB threshold missing`, `S4 RGB CAL_REV not v3-2026-11-17`, and `S4 signatures missing`. Steps 5 and 6 must be completed first.

The sensor checks (S1, S3, S4 readable, S1 not pressed, `USE_TOUCH` on) run again right after RIGHT is released. A refusal can therefore appear after the start press. In that case nothing moves.

Additional run behaviour:

- **Start:** If RIGHT is already held when the prompt appears, release it and press it again.
- **Failed turns:** A failed turn prints `move timeout` / `move stalled` / `move no progress`, then `turn FAILED: x of y raw deg`. The robot brakes and replans. After three failed turns, the result is `ABORT ('turn failed 3 times',)`.
- **Start on a line:** If the robot starts on a line and the reverse is jammed or times out, it prints `start reverse <why> -> abort`, and the result is `ABORT ('startup reverse ...')`.
- **Delivery release:** The delivery release uses the guarded reverse. If it cannot back at least 74 mm away from the tyre, it prints `release: retreat N mm < 74 mm needed, stop` and ends with `DELIVERY_UNCONFIRMED (release blocked)`.
- **Blocked-lane retry:** The retry can print `reanchor: approach ... -> skip` or `line square: inconsistent with wall ... rejected`. In both cases it skips that wall instead of squaring on an unverified line.

The motion probe timestamps observed touch transitions at roughly 10 ms intervals. A release still open when motion stops is counted through the last sample. The turn probe’s encoder heading estimates motion from the wheels. Use the floor tape to measure the physical residual.

## Sim-only starting points

243 parameter sets, each on the same 20 random starts for 20 s, ideal differential drive on a straight 40 mm band. Ranking: keep edge, minimize worst overshoot, maximize progress, minimize twists/m. No slip, corners, read latency or braking delay modelled.

Speed / approach / turn / escape / clear: **65 / 18 / 120 / 300 / 350** (selected), or change clear to **400** or **450**. All three tied: 20/20 kept, 54.76 mm/s, 8.70 mm worst wheel overshoot beyond the band, 7.17 twists/m. The simulation does not distinguish these clear times.
