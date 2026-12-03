# 1203 lab notes (working log)

## Setup / step 1

- Working tree clean; `git fetch origin` OK after network restored.
- `origin/sweep-generality` = `ee3327674cdda1555981e0bf88efe013e9bd73a4` ("Record lab1203 cohorts after the re-review fixes").
- Checked out `lab-1203` at ee33276. HEAD confirmed.
- `LAB_PROFILE = "lab1203"` at src/config.py:558.
- Binaries: `D:\python\Scripts\pb.exe` = True, `D:\python\python.exe` = True.

## Test suite — FAIL (accepted as known, no code changes)

Command: `D:\python\python.exe tests\run_all.py`

Expected: 182 tests, 1 skipped.
Actual: 182 tests, **1 failure, 2 skipped**, 127.4 s.

Verbatim:

```
======================================================================
FAIL: test_sim_jammed_release_stops_without_confirmation_moves (test_review_fixes.GuardedReleaseTests.test_sim_jammed_release_stops_without_confirmation_moves)
----------------------------------------------------------------------
Traceback (most recent call last):
  File "D:\ev3机器人作业\ev3-gh\tests\test_review_fixes.py", line 464, in test_sim_jammed_release_stops_without_confirmation_moves
    self.assertIsNotNone(t, "seed 3 no longer delivers; pick another delivering seed")
    ~~~~~~~~~~~~~~~~~~~~^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
AssertionError: unexpectedly None : seed 3 no longer delivers; pick another delivering seed
```

- Deterministic: single test re-run 3/3 fails (~2.5 s each).
- Seed-3 sim run ends `EXIT 581309 END object not found`; it never prints `push leg final ok`.
- Extra skip vs expected: matplotlib not installed in D:\python
  (tests/test_run_plot_tools.py:85 `@unittest.skipUnless(importlib.util.find_spec("matplotlib"), ...)`).
- HEAD commit ee33276 only adds docs/sweep-lab1203-results.md.

TODO:
- [ ] ee33276 已知失败，课后查，可能是测试里的旧模型
      (test_sim_jammed_release_stops_without_confirmation_moves, tests/test_review_fixes.py:464)
- [ ] D:\python 缺 matplotlib -> 182/1skip 的预期差 1 个 skip

## Step 1 env check — BLOCKED: no EV3 on USB

- Windows PnP: no present `VID_0694` device, no COM ports (`USB 串行设备 (COM5)` present=False).
- `.\pbrun.cmd src\check_env.py *> logs\1203-env.txt` -> exit 1:
  `[pbrun] no hub found - is the EV3 switched on and the USB cable plugged in?`
  (log currently holds this; will overwrite once the brick is on)

## Step 2 touch a/b
- type(touch.pressed()) = <class 'bool'>.
- Run 1 (SECTIONS=ab, logs\1203-touch-static-1 = 1203-touch-static.txt): centred no, left no, right no. 10 s trace only True at 9700-9900 ms (manual press).
- Run 2 (SECTIONS=b, logs\1203-touch-static-2.txt): centred yes, 20 mm left no, 20 mm right no.
- User decision: accept the narrow contact window as mechanical/known; continue (run-sheet touch-ab, touch-ab-2).
## Step 3-4 turn bias at 90 deg/s — final (3 baselines + compensated)

- Run 1 `logs\1203-turn-bias.txt`: `encoder_heading_deg 0.7915567`; physical **0 deg** (first look; later judged likely misaligned).
- Run 2 `logs\1203-turn-bias-2.txt`: `encoder_heading_deg 0.7915567`; physical **13 deg CCW**.
- Run 3 `logs\1203-turn-bias-3.txt` baseline: `encoder_heading_deg 0.7915567`; physical **15 deg CCW**.
- Run 3 compensated (`TURN_BIAS_DEG 0.65`, dir ccw => -0.65 deg/turn): `encoder_heading_deg 10.5540904`, `compensated_odom_heading_deg -2.4459096`; physical **12 deg CCW**.
- Decision (per user rule): direction CCW is stable (13/15 in 2 of 3 runs), but compensation only moved the physical residual 15 -> 12 deg while the encoders moved ~+9.8 deg, so most of the commanded correction was lost physically (hypothesis: gear backlash / scrub). Random-slip verdict -> compensation disabled.
- Final config: `TURN_BIAS_DEG = 0.0` (0.0 = disabled, commented), `TURN_BIAS_DIR = "ccw"` kept as the observed direction; `GRID_TURN_BIAS_COMPENSATION_DEG = 0`.
- TODO (after lab): why the compensation is ineffective - confirm whether the compensation is folded into the main turn or applied as a separate small turn, and whether gear backlash swallows rotations < 2 deg.
- Logging reminder for later full runs: record the heading correction amount before/after every line/wall correction.

## Step 7 touch c/d/e (SECTIONS = "cde")

- Run 1 (`logs\1203-touch-motion.txt`, later overwritten): `c SKIPPED: touch was open at start`; `d SKIPPED`; `e touch_fired False distance_mm 250 time_ms 2910` -> invalid c/d (tyre not seated when RIGHT pressed).
- Run 2 (same log, current content): 
  - `c 1000 mm push completed True distance_mm 1000 angle_deg 0.0 released True longest_observed_release_ms 13400`
    - RELEASE start_ms 420 length_ms 60 open_at_stop False
    - RELEASE start_ms 1010 length_ms 13400 open_at_stop True -> the tyre left the plow ~1 s into the push and never came back (13400 ms >> LOST_MS = 400).
  - `d +90 turn completed True distance_mm 0 angle_deg 88.65435 released True longest_observed_release_ms 990`
    - one RELEASE start_ms 470 length_ms 990 open_at_stop True -> the tyre slipped out during the 90 deg turn.
  - `e touch_fired False distance_mm 251 time_ms 2910` -> the 30 deg off-axis hit did not fire the touch (confirm with user that a tyre was staged and filmed).
- Both c and d did fire at start this time (no SKIPPED line), so the seating was accepted.
