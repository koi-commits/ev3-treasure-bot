# EV3 live test

## Pre-flight

- Run `.\pbrun.cmd src\check_env.py` in PowerShell from the repo root. Charge or swap the pack below 7,000 mV.
- Verify left motor C, right motor B, touch S1 released with the plow empty, left colour S3 and right colour S4. Clean both spots and check the tape and paper.
- In the EV3 deployment copy of **src/config.py**, verify **LAB_PROFILE = "lab1203"**, **MISSION_MODE = "full"**, **SEARCH_STRATEGY = "grid"**, **SHOW_MINIMAP = True** and **BEEP_EVENTS = True**. Keep **GRID_LOG = True**.
- Verify each spot’s measured RGB threshold and floor/white/red signatures. **RGB_CAL_REV** and **RIGHT_RGB_CAL_REV** must both equal **HARDWARE_REV** (currently **v3-2026-11-17**). Set **COLOR_CONFIRMED** only after both checks pass. [Calibration steps](bringup-v3.md)

## Start

1. Place the unladen robot fully inside with both spots on dark floor. Keep the teacher’s layout, clear the arena and keep CENTER reachable.
2. Run `.\pbrun.cmd src\mission.py 2>&1 | Tee-Object logs\live-test-01.txt`. Use a new filename every run. Wait for **ARMING / RIGHT to start**. Release a held RIGHT, then press and release it once. Step clear.
3. The map refreshes at stops. Dot and tail show pose and heading, lines show traversals, X marks estimated red.

| Screen | What to say |
|---|---|
| ARMING | “Waiting for RIGHT, then finding and squaring to the boundary.” ARMING may stay visible during localisation. |
| SWEEP lane k/N | “Searching strip k of this pass.” This display also covers the wall scan for red. |
| CAPTURE | “Touch found the tyre. I’m seating it or parking it until I can continue.” |
| PUSHING | “I’m lining up or making a straight push.” |
| DELIVERING | “I’m aiming at the paper, checking contact and releasing.” |
| LOST-SPIRAL / RECOVER | “I’m searching around the last tyre estimate or replanning a blocked route.” |
| DONE | Read the terminal result, then check the physical tyre position before scoring. |

**Short tones (65 ms)** · 970 Hz first red sighting · 740 Hz capture/recapture · 330 Hz contact lost · 540 Hz replan · 1180 Hz controller reports delivery. **Long low tone (300 Hz, 600 ms)** · ARM REFUSED.

## If the run stops

- **ARM REFUSED** · Read the reasons on the red screen or in the log. Reseat the named cable, clear a pressed S1, or paste the named side’s fresh threshold, signatures and revision. The sensors are checked again after RIGHT.
- **Traceback** · Press CENTER if active and save the log. For import/API errors, check Pybricks firmware and redeploy the matching src tree. For device errors, check port and cable. Keep it stopped if the error repeats.
- **Safe restart** · Press CENTER and wait for the wheels to stop. Record the outcome, restore the teacher’s layout, return the unladen robot to a clear inside start, and run again with a fresh log and RIGHT press.
- **Hands off during motion** · Leave wheels, plow, tyre, paper, tape, sensors and cables alone. Keep the safety settings and measured geometry fixed during the test. Use CENTER before touching the robot.

[Bring-up and refusal messages](bringup-v3.md) · [display and sound](strategy-explainer.md)
