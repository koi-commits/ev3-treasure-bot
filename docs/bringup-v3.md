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

The motion probe timestamps observed touch transitions at roughly 10 ms intervals. A release still open when motion stops is counted through the last sample. The turn probe’s encoder heading estimates motion from the wheels. Use the floor tape to measure the physical residual.

## Sim-only starting points

243 parameter sets, each on the same 20 random starts for 20 s, ideal differential drive on a straight 40 mm band. Ranking: keep edge, minimize worst overshoot, maximize progress, minimize twists/m. No slip, corners, read latency or braking delay modelled.

Speed / approach / turn / escape / clear: **65 / 18 / 120 / 300 / 350** (selected), or change clear to **400** or **450**. All three tied: 20/20 kept, 54.76 mm/s, 8.70 mm worst wheel overshoot beyond the band, 7.17 twists/m. The simulation does not distinguish these clear times.
