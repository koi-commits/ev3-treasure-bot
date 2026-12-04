# EV3 lab session 2026-12-03 — SUMMARY

- Repo: `D:\ev3机器人作业\ev3-gh`, branch `lab-1203`, base `ee33276` ("Record lab1203 cohorts after the re-review fixes")
- `LAB_PROFILE = "lab1203"` (`src/config.py`), `SENSE_MODE = "rgb"`, `TURN_RATE = 90`, `TURN_ACCEL = 200`
- Session stopped early: EV3 battery 7848 mV (< 8.0 V), so capture/full were not run.

## 1. Environment (step 1) — PASS

- `logs/1203-env.txt`: battery 8073 mV at 14:05 (later 7848 mV at 15:23), usb True / ble False, L=Port.C, R=Port.B, C=Port.S3
- `logs/1203-ports.txt`: S1 Touch, S2 empty, S3 Color (labelled Color), S4 Color, A empty, B Motor, C Motor, D empty
  - S3 readings refl 0.7 / amb 2.0 / rgb(2,3,7) / class NONE
  - S4 readings refl 3.2–3.3 / amb 3.0 / rgb(10,26,7) / class GREEN
- USB link is fragile: 19 KB programs failed to download with `WinError 995` until the cable was replaced; the link also drops if the robot is moved while a prompt waits (> ~60 s idle timeout in `pbrun.cmd`).

## 2. Test suite — 1 known failure

`D:\python\python.exe tests\run_all.py` → 182 tests, 1 failure, 2 skipped (127.4 s).
- `tests/test_review_fixes.py:464` `test_sim_jammed_release_stops_without_confirmation_moves`: `AssertionError: unexpectedly None : seed 3 no longer delivers; pick another delivering seed` (deterministic 3/3; seed-3 sim ends `EXIT 581309 END object not found`)
- Extra skip vs eeb4b58: `D:\python` has no matplotlib (`tests/test_run_plot_tools.py:85`)
- Decision: known failure at ee33276, not fixed today (no code changes allowed); see TODO.

## 3. Turn bias (steps 3–4) — measured, compensation disabled

All runs: `src/probe_turn_bias.py`, 10 × (+90/−90) at 90 °/s, 200 °/s² (same for `config.TURN_RATE` and `mission.rotate()`, `src/mission.py:727`).

| run | log | encoder_heading_deg | physical residual (operator, from above) |
|---|---|---|---|
| baseline 1 | `logs/1203-turn-bias.txt` | 0.7915567 | ~0° (near zero, inconsistent) |
| baseline 2 | `logs/1203-turn-bias-2.txt` | 0.7915567 | 13° CCW |
| baseline 3 | `logs/1203-turn-bias-3.txt` | 0.7915567 | 15° CCW |
| compensated (TURN_BIAS_DEG 0.65, ccw) | `logs/1203-turn-bias-3.txt` | 10.5540904 (`compensated_odom −2.4459096`) | 12° CCW |

Baseline physical residual: 15 deg CCW
Compensated physical residual: 12 deg CCW

Decision: compensation was not clearly smaller (15 → 12° physical while the encoder moved +9.8°) → random slip, so `TURN_BIAS_DEG = 0.0` with `TURN_BIAS_DIR = "ccw"` kept; `GRID_TURN_BIAS_COMPENSATION_DEG` therefore 0. The 12-01 value (27° at 140 °/s) is speed-dependent and was not reused.

## 4. Colour calibration (steps 5–6) — both PASS

S3 (`CALIBRATION_SPOT = "left"`, `logs/1203-marker-left.txt`):
- floor `(1.6, 3.0, 8.4)` bright 3.0–5.7; white `(129.2, 144.4, 151.5)` bright 140.0–142.7; finish `(107.9, 7.5, 9.0)` bright 39.0–42.3
- `RGB_EDGE_BRIGHT = 72.8`, RESULT: PASS

S4 (`CALIBRATION_SPOT = "right"`, `logs/1203-marker-right.txt`):
- floor `(7.1, 22.5, 4.2)` bright 10.3–12.0; white `(425.9, 507.3, 237.4)` bright 383.7–395.3; finish `(127.4, 40.0, 11.4)` bright 56.0–68.3
- `RIGHT_RGB_EDGE_BRIGHT = 197.8`, RESULT: PASS

Pasted into `src/config.py`: `SIGNATURES` (left, 3 entries), `RIGHT_SIGNATURES` (3 entries), `RGB_CAL_REV = "v3-2026-11-17"`, `RIGHT_RGB_CAL_REV = "v3-2026-11-17"`, `COLOR_CONFIRMED = True`. Arming compares both revs against `HARDWARE_REV = "v3-2026-11-17"` (`src/arming.py:38,51,69-71`).
S4 gain measured ~2.75× S3 today (2.4× on 12-01) — known asymmetry, handled by per-side thresholds.
LIVE re-check after calibrating showed `label=None` on both sides (left rgb≈(2,3,4), right rgb≈(10,25,11)) — not investigated, see TODO.

## 5. Touch tests (a–e)

- (a) `type(touch.pressed())` → `<class 'bool'>` (`logs/1203-touch-static.txt`)
- (b) static, tyre seated: centred **yes**; 20 mm left **no**; 20 mm right **no** (`logs/1203-touch-static-2.txt`; the first run with SECTIONS="ab" showed no/ no/ no). Contact window is narrow — accepted as mechanical, recorded.
- (c) c 1000 mm push (`logs/1203-touch-motion.txt`): completed True, distance 1000 mm, angle 0.0; release (start 420, len 60, not open at stop) then (start 1010, len 13400, open at stop) → **longest release 13400 ms** vs `LOST_MS = 400`; the tyre left the plow ~1 s in and was pushed along in front of it (operator view).
- (d) d +90° turn: completed True, `angle_deg 88.65435`; release (start 470, len 990, open at stop) → **tyre slipped out during the turn**.
- (e) e 30° off-axis hit: `touch_fired False` at 251 mm / 2910 ms → **plow pushed the tyre without noticing** (video unusable, operator confirms).

## 6. Runs logged today (docs/run-sheet-v3.csv rows added)

| run | command | setup | pass | observed | result |
|---|---|---|---|---|---|
| touch-ab | probe_touch | SECTIONS="ab", tyre centred | FAIL | pressed() bool; centred/20L/20R all no | 1203-touch-static.txt |
| touch-ab-2 | probe_touch | SECTIONS="b", tyre centred | FAIL | centred yes, 20L no, 20R no | 1203-touch-static-2.txt |
| turn-bias | probe_turn_bias | floor, TURN_BIAS_DEG=1.35 cw provisional | PASS | enc 0.7915567, physical ~0° | 1203-turn-bias.txt |
| turn-bias-2 | probe_turn_bias | floor, repeat | PASS | enc 0.7915567, physical 13° CCW | 1203-turn-bias-2.txt |
| turn-bias-3 | probe_turn_bias | floor, TURN_BIAS_DEG=0.65 ccw | PASS | baseline 15° CCW; compensated enc 10.55, physical 12° CCW | 1203-turn-bias-3.txt |
| touch-cde | probe_touch | SECTIONS="cde" | FAIL | c/d SKIPPED (touch open at start) | 1203-touch-motion.txt |
| touch-cde-2 | probe_touch | SECTIONS="cde", tyre seated | PASS | c 13400 ms release; d 88.65°; e not fired at 251 mm | 1203-touch-motion.txt |

Colour calibration is not a run-sheet row (no run column semantics); its evidence is `logs/1203-marker-left.txt` / `-right.txt`.

## 7. Not done

- marker LIVE 实测复核 (both sides returned `label=None` after calibration)
- 4 spots × 20 reads recognition-ratio check (skipped on purpose)
- `calibrate.py` (doc step 5) — not run
- capture (step 8) and full (steps 9–10) — **battery exhausted (7848 mV)**

## 8. TODO

1. `test_sim_jammed_release_stops_without_confirmation_moves` seed 3 no longer delivers (tests/test_review_fixes.py:464) — check whether the sim model or the test is stale.
2. Turn-bias compensation ineffective: confirm whether the correction is merged into the main turn or issued as a separate small turn; check whether gear backlash swallows corrections < 2°.
3. Re-check marker LIVE classification after a full battery charge; investigate `label=None` while calibrated signatures matched in the calibration run.
4. Run the 4-spot × 20-read recognition check.
5. Determine why S4 gain drifted 2.4× → 2.75×; watch per-side thresholds drift over sessions.
6. Add `tools/analyze_lab_session.py` to this branch (it only exists in commit 5c646f3) and wire it to this SUMMARY's two residual lines.
7. USB link reliability: cable already replaced; add a "hub alive" pre-check before long runs.
