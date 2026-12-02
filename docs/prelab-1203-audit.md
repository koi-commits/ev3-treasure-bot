# EV3 prelab audit for 2026-12-03

Audited `ee3327674cdda1555981e0bf88efe013e9bd73a4`, which matched the fetched `origin/sweep-generality`. The initial checkout was clean. Calibration and arming results below use synthetic RGB samples and simulated EV3 devices. Physical readings, motion and the lab PC's USB connection still need their scheduled checks.

## 1. Step commands and script settings — PROBLEM

Every documented entry point exists. Each `pbrun.cmd` invocation takes one script path. PowerShell handles `*>` and the log path, and the wrapper forwards the script path to `pb run` via `%*` with `--hub … --wait`. The section, spot and mission selections are assignments in the source files. The wrapper requires `D:\python\Scripts\pb.exe` and `D:\python\python.exe -m pb_service` and connects over USB. Verify those paths before the session. [bringup-v3.md:5](bringup-v3.md#L5) · [pbrun.cmd:19](../pbrun.cmd#L19) · [pbrun.cmd:44](../pbrun.cmd#L44) · [pbrun.cmd:65](../pbrun.cmd#L65)

| Step | Status | Verification |
|---|---|---|
| 1 | **PROBLEM** | `check_env.py` reports battery, configured C/B motor ports, encoder angles and S3 colour readings. S4 can fail initialization with a warning, and the script can still print `=== OK ===`. It never reads S4 or S1. Use `scan_ports.py` to see both colour sensors and detected port types, then use step 2 to verify S1 changes state. [bringup-v3.md:9](bringup-v3.md#L9) · [check_env.py:27](../src/check_env.py#L27) · [check_env.py:66](../src/check_env.py#L66) · [hardware.py:28](../src/hardware.py#L28) · [scan_ports.py:50](../src/scan_ports.py#L50) |
| 2, 7 | **OK** | Edit `SECTIONS` in `src/probe_touch.py`. `"ab"` runs the 10-second trace and three static positions. `"cde"` runs the 1000 mm push, +90° turn and 250 mm straight approach, each with its own RIGHT press. Stage the 30° approach physically. For c/d, check `completed` and any `SKIPPED` line before interpreting release results. [bringup-v3.md:10](bringup-v3.md#L10) · [bringup-v3.md:15](bringup-v3.md#L15) · [probe_touch.py:8](../src/probe_touch.py#L8) · [probe_touch.py:12](../src/probe_touch.py#L12) · [probe_touch.py:30](../src/probe_touch.py#L30) · [probe_touch.py:63](../src/probe_touch.py#L63) · [probe_touch.py:75](../src/probe_touch.py#L75) · [probe_touch.py:97](../src/probe_touch.py#L97) |
| 3, 4 | **OK** | The probe runs ten +90°/−90° pairs without compensation, then prompts independently for the compensated pass if the configured magnitude is nonzero. A direction change requires restarting the probe. See check 6 for the sign. [bringup-v3.md:11](bringup-v3.md#L11) · [probe_turn_bias.py:22](../src/probe_turn_bias.py#L22) · [probe_turn_bias.py:44](../src/probe_turn_bias.py#L44) |
| 5 | **OK** | Under `lab1203`, `calibrate.py` uses both RGB channels and prints separate S3/S4 results, thresholds and revision assignments when each side passes. [bringup-v3.md:13](bringup-v3.md#L13) · [calibrate.py:49](../src/calibrate.py#L49) · [calibrate.py:77](../src/calibrate.py#L77) · [config.py:558](../src/config.py#L558) |
| 6 | **PROBLEM** | The command and both spot values work. The prompt leaves the edit location implicit. Change `CALIBRATION_SPOT` in `src/calibrate_marker.py`. After red, let the optional EXTRA prompt time out for 15 seconds to reach PASS/FAIL and LIVE. CENTER exits LIVE after the readings have been checked. [bringup-v3.md:14](bringup-v3.md#L14) · [calibrate_marker.py:28](../src/calibrate_marker.py#L28) · [calibrate_marker.py:64](../src/calibrate_marker.py#L64) · [calibrate_marker.py:97](../src/calibrate_marker.py#L97) · [calibrate_marker.py:45](../src/calibrate_marker.py#L45) |
| 8–10 | **OK** | Set `MISSION_MODE` in `src/config.py` to `"capture"`, `"sweep"` or `"full"` for each invocation. All three dispatch to `run_grid` with the committed strategy. In an empty arena, sweep returns after its first sweep result even though the lab profile sets a four-pass limit. [bringup-v3.md:16](bringup-v3.md#L16) · [config.py:223](../src/config.py#L223) · [config.py:452](../src/config.py#L452) · [mission.py:4908](../src/mission.py#L4908) · [mission.py:4824](../src/mission.py#L4824) |

## 2. Config names — PROBLEM

| Status | Names and locations |
|---|---|
| **OK** | `LAB_PROFILE`, `TURN_BIAS_DIR`, `TURN_BIAS_DEG` and `MISSION_MODE` have the documented spelling. The lab profile is already selected. [config.py:223](../src/config.py#L223) · [config.py:551](../src/config.py#L551) · [config.py:558](../src/config.py#L558) |
| **OK** | `COLOR_CONFIRMED`, `RGB_EDGE_BRIGHT`, `RIGHT_RGB_EDGE_BRIGHT`, `SIGNATURES`, `RIGHT_SIGNATURES`, `HARDWARE_REV`, `RGB_CAL_REV`, `RIGHT_RGB_CAL_REV`, `USE_RIGHT_SENSOR`, `USE_TOUCH` and `LOST_MS` exist. `LOST_MS` is 400 ms and is used to detect loss during a push. Step 7 asks for measurements and gives no direction to change it. [bringup-v3.md:15](bringup-v3.md#L15) · [config.py:84](../src/config.py#L84) · [config.py:183](../src/config.py#L183) · [config.py:206](../src/config.py#L206) · [config.py:267](../src/config.py#L267) · [config.py:369](../src/config.py#L369) · [config.py:595](../src/config.py#L595) · [mission.py:4466](../src/mission.py#L4466) |
| **PROBLEM** | `CALIBRATION_SPOT` is local to `src/calibrate_marker.py`. `SECTIONS` is local to `src/probe_touch.py`. Assigning either in `config.py` has no effect on these scripts. [bringup-v3.md:10](bringup-v3.md#L10) · [bringup-v3.md:14](bringup-v3.md#L14) · [bringup-v3.md:15](bringup-v3.md#L15) · [calibrate_marker.py:28](../src/calibrate_marker.py#L28) · [calibrate_marker.py:68](../src/calibrate_marker.py#L68) · [probe_touch.py:8](../src/probe_touch.py#L8) · [probe_touch.py:101](../src/probe_touch.py#L101) |

The documented port assignments, 67 mm forward offsets, lateral offsets of +32/−32 mm, 7 mm height, 1100 × 730 mm prior, 90°/s and 200°/s² turn settings, guarded retry and Marker First off agree with the committed config. [bringup-v3.md:3](bringup-v3.md#L3) · [config.py:27](../src/config.py#L27) · [config.py:262](../src/config.py#L262) · [config.py:278](../src/config.py#L278) · [config.py:406](../src/config.py#L406) · [config.py:547](../src/config.py#L547) · [config.py:560](../src/config.py#L560)

## 3. Paste-ready marker output — OK

Ran both branches of the marker script with separate sample sets. Both PASS blocks parsed as Python and worked unchanged when they replaced their corresponding assignments in scratch `config.py`. Left printed `RGB_EDGE_BRIGHT = 26.7`, `SIGNATURES = {...}` and `RGB_CAL_REV = "v3-2026-11-17"`. Right printed `RIGHT_RGB_EDGE_BRIGHT = 38.7`, `RIGHT_SIGNATURES = {...}` and `RIGHT_RGB_CAL_REV = "v3-2026-11-17"`. The thresholds here are simulation inputs for the audit. Both printed revision strings come directly from `config.HARDWARE_REV`. [calib.py:56](../src/calib.py#L56) · [calib.py:83](../src/calib.py#L83) · [calibrate_marker.py:97](../src/calibrate_marker.py#L97) · [config.py:595](../src/config.py#L595)

**PROBLEM** with the paste location. The section 9 paste banner only locates the threshold and signature settings. Replace the existing revision assignments at the bottom of the file, too. If the complete blocks are inserted in section 9 and the existing bottom assignments are left as `None`, those later assignments win and arming refuses. Use each step 6 threshold with the signatures from that same run. [calibrate_marker.py:97](../src/calibrate_marker.py#L97) · [config.py:183](../src/config.py#L183) · [config.py:206](../src/config.py#L206) · [config.py:595](../src/config.py#L595) · [arming.py:47](../src/arming.py#L47)

## 4. Arming and refusal table — PROBLEM

**OK** for the simulated lab config. With the two pasted blocks, `COLOR_CONFIRMED = True` and both revisions equal to `HARDWARE_REV`, `calibration_problems()` returned an empty list. The actual `mission.py` entry point under simulated devices displayed `RIGHT to start`, passed the recheck on RIGHT release and began simulated capture. An S4 disconnect after the start prompt produced `S4 colour sensor not readable` with zero movement. The stock config produced exactly the five refusals listed in the doc. [bringup-v3.md:36](bringup-v3.md#L36) · [arming.py:58](../src/arming.py#L58) · [mission.py:4989](../src/mission.py#L4989)

| Status | Documented wording or omission | Real output |
|---|---|---|
| **OK** | Confirmation, enables and S1 pressed | `COLOR_CONFIRMED is False`, `USE_RIGHT_SENSOR is False`, `USE_TOUCH is False`, `S1 pressed at start (stuck/tyre)`. [bringup-v3.md:26](bringup-v3.md#L26) · [bringup-v3.md:33](bringup-v3.md#L33) · [arming.py:64](../src/arming.py#L64) · [arming.py:105](../src/arming.py#L105) |
| **OK** | RGB revision, malformed signature and threshold consistency | The table's abbreviations expand to `S3 RGB CAL_REV not v3-2026-11-17` or `S4 RGB CAL_REV not v3-2026-11-17` under the committed revision, `S3 signature bad: floor` and corresponding single-side/single-surface messages for `floor`, `white`, `finish`, and `S3 threshold not between floor/white` or `S4 threshold not between floor/white`. The displayed revision always follows `HARDWARE_REV`. [bringup-v3.md:27](bringup-v3.md#L27) · [bringup-v3.md:29](bringup-v3.md#L29) · [arming.py:33](../src/arming.py#L33) |
| **OK** | S3, S4 and S1 sensor status | `S3 colour sensor missing`, `S3 colour sensor not readable`, `S4 colour sensor missing`, `S4 colour sensor not readable`, `S1 touch sensor missing` and `S1 touch sensor not readable`. Each is a separate string. [bringup-v3.md:31](bringup-v3.md#L31) · [arming.py:93](../src/arming.py#L93) |
| **OK** | Missing right RGB data | `S4 RGB threshold missing` and `S4 signatures missing`. [bringup-v3.md:28](bringup-v3.md#L28) · [arming.py:33](../src/arming.py#L33) · [arming.py:68](../src/arming.py#L68) |
| **PROBLEM** | Missing left RGB data omitted | Add `S3 RGB threshold missing` and `S3 signatures missing`. The helper generates these for S3 as well. [bringup-v3.md:28](bringup-v3.md#L28) · [arming.py:33](../src/arming.py#L33) · [arming.py:68](../src/arming.py#L68) |
| **PROBLEM** | Invalid mode and reflection failures omitted | Add `SENSE_MODE unknown: <value>`, `S3 reflection calib missing`, `S4 reflection calib missing`, `S3 reflection contrast low` and `S4 reflection contrast low`. The reflection rows apply to `reflection`/`dual`. The lab profile selects RGB. [bringup-v3.md:24](bringup-v3.md#L24) · [arming.py:61](../src/arming.py#L61) · [arming.py:72](../src/arming.py#L72) · [config.py:560](../src/config.py#L560) |

There are failures before the table can apply. The left colour sensor is constructed without a fallback during import, so a failed S3 constructor can stop startup before the gate. `Sensing` is constructed before the gate, too. Setting `SIGNATURES = None` reproduced a startup `AttributeError` at `.items()` in scratch. If the mission stops before the prompt without `ARM REFUSED`, read the traceback and check the sensor or pasted config it names. [hardware.py:21](../src/hardware.py#L21) · [sensing.py:38](../src/sensing.py#L38) · [sensing.py:50](../src/sensing.py#L50) · [mission.py:4982](../src/mission.py#L4982)

## 5. Log paths and run sheet — PROBLEM

**OK** for the log paths. The repo tracks files in `logs\`, so the directory exists on checkout. The EV3 scripts print their output and the wrapper relays it. The shell redirects into the exact documented `1203-env.txt`, `1203-touch-static.txt`, `1203-turn-bias.txt`, `1203-rgb-edge.txt`, `1203-marker-left.txt`, `1203-marker-right.txt`, `1203-touch-motion.txt`, `1203-capture.txt`, `1203-sweep.txt` and `1203-full-centre.txt` targets. Use distinct filenames for near-edge, corner and repeat runs. New `logs\` files are ignored by Git, so copy the logs and videos into the handoff explicitly. [bringup-v3.md:5](bringup-v3.md#L5) · [bringup-v3.md:9](bringup-v3.md#L9) · [pbrun.cmd:65](../pbrun.cmd#L65) · [common.py:15](../src/common.py#L15) · [mission.py:5053](../src/mission.py#L5053) · [.gitignore:10](../.gitignore#L10) · [logs/README.txt:1](../logs/README.txt#L1)

**PROBLEM** for the run sheet as a ready-to-use lab template. The bring-up guide gives measurements to record and names no CSV schema. The CSV parses cleanly with the seven columns `run,command,setup,pass,failure_stop,observed,result` and can store those measurements in `observed` and `result`. Its existing rows use old scripts, ports and filenames, omit dedicated turn-bias, touch and per-spot marker rows, and put all full placements into one row. The old motor row says A/D, and the geometry/odometry rows name absent `src\_turn720.py` and `src\_odom.py`. Use fresh rows per trial with the current command, placement, readings and log/video paths. [bringup-v3.md:9](bringup-v3.md#L9) · [run-sheet-v3.csv:1](run-sheet-v3.csv#L1) · [run-sheet-v3.csv:3](run-sheet-v3.csv#L3) · [run-sheet-v3.csv:10](run-sheet-v3.csv#L10) · [run-sheet-v3.csv:14](run-sheet-v3.csv#L14) · [run-sheet-v3.csv:16](run-sheet-v3.csv#L16)

## 6. Physical turn-bias direction — PROBLEM

The step 4 wording should give the mapping explicitly. Look down from above and compare the final nose heading with its starting heading **after the uncompensated 10 × (+90°/−90°) pass**.

| Physical residual | Set | Effect with `TURN_BIAS_DEG = 1.35` |
|---|---|---|
| Nose ends clockwise (CW) | `TURN_BIAS_DIR = "cw"` | Bias is +1.35°, so the probe commands +88.65° and −91.35° per pair, a net 2.7° CCW correction. |
| Nose ends counterclockwise (CCW) | `TURN_BIAS_DIR = "ccw"` | Bias is −1.35°, so the probe commands +91.35° and −88.65° per pair, a net 2.7° CW correction. |

The config defines clockwise as positive, consistent with the hardware note for left C/right B. The probe subtracts the bias from **both** targets, and the grid mission subtracts it before dividing the turn by the odometry scale. The mission suppresses compensation on small adjustments. Select the direction of the physical drift, then check that the compensated **physical** residual decreases. The encoder readout is useful to log but can miss physical drift. A near-zero or inconsistent physical residual calls for another baseline before picking a direction. [bringup-v3.md:11](bringup-v3.md#L11) · [config.py:27](../src/config.py#L27) · [config.py:570](../src/config.py#L570) · [probe_turn_bias.py:22](../src/probe_turn_bias.py#L22) · [probe_turn_bias.py:37](../src/probe_turn_bias.py#L37) · [probe_turn_bias.py:44](../src/probe_turn_bias.py#L44) · [mission.py:725](../src/mission.py#L725)

## 7. Wrap-up and restore — PROBLEM

The supplied commands are in the lab prompt. The tracked bring-up guide ends without a wrap-up section. Ran Git for Windows 2.56.1.windows.2 via `cmd.exe` under Wine, from the root of a throwaway checkout with one dummy commit. Bundle creation failed before the output directory existed. After creating it, the bundle advertised `HEAD` and required `ee33276`. Fetching `HEAD:refs/heads/x` over the literal backslash path recovered the exact dummy commit. The patch redirected by `cmd.exe` applied with `git am` and reproduced the tree. A separate Linux check converted that style of patch to UTF-16LE with BOM, matching Windows PowerShell 5.1 text redirection, and `git am` returned `Patch format detection failed`. [bringup-v3.md:48](bringup-v3.md#L48)

From the repo root in PowerShell, with at least one committed lab change ahead of the base, create the directory and use `cmd.exe` for byte-preserving stdout redirection.

```powershell
New-Item -ItemType Directory -Force .\ev3-2026-12-03 | Out-Null
git bundle create ev3-2026-12-03\lab-1203.bundle origin/sweep-generality..HEAD
cmd.exe /d /c 'git format-patch origin/sweep-generality --stdout > ev3-2026-12-03\lab-1203.patch'
git bundle verify ev3-2026-12-03\lab-1203.bundle
git fetch .\ev3-2026-12-03\lab-1203.bundle HEAD:refs/heads/x
```

For recovery, run the fetch in a checkout that has the required base and where `x` is available. The bundle covers committed changes in the range. Preserve the raw logs and videos alongside it. [.gitignore:10](../.gitignore#L10)

## 8. Offline suite at ee33276 — OK

`python tests/run_all.py` with Python 3.12.14 reported `Ran 182 tests in 153.684s` and `OK (skipped=1)`. The shipped suite uses unittest discovery and the existing skip is an incomplete-drop tap-shadow scenario. The lab-profile arming smoke test in check 4 used the actual lab config because the general script harness defaults to legacy geometry and sensing. [run_all.py:1](../tests/run_all.py#L1) · [test_start_gates.py:59](../tests/test_start_gates.py#L59) · [harness.py:52](../tests/harness.py#L52)

## Tell the operator tomorrow

- Before step 1, confirm `D:\python\Scripts\pb.exe`, `D:\python\python.exe` and USB. Use `scan_ports.py` to verify S3 and S4 produce readings and S1 is detected. `check_env.py` only reads S3.
- In steps 2 and 7 edit `SECTIONS` in `src/probe_touch.py` (`"ab"`, then `"cde"`). Record each c/d motion's completion and any skipped trial alongside its release result.
- In step 3 measure the final nose direction against the floor heading line. **CW residual → `"cw"`. CCW residual → `"ccw"`.** If you change the direction, restart the probe and check that the compensated physical residual shrinks.
- In step 6 edit `CALIBRATION_SPOT` in `src/calibrate_marker.py` for the right run. Let the optional EXTRA prompt time out, verify LIVE on floor, tape and red for each spot, then exit LIVE with CENTER.
- Replace the existing threshold and signatures for each side with the same-run marker output. Replace both revision assignments at the bottom of `config.py` and set `COLOR_CONFIRMED = True` after both sides pass.
- Start missions with S1 open. Add left-side missing RGB data, unknown sensing mode and reflection-only refusals to the troubleshooting table. Read any startup traceback if the mission exits before showing the prompt or `ARM REFUSED`.
- Use fresh CSV rows and distinct log/video filenames per run, including full-centre, near-edge and corner. Record physical outcomes and copy the ignored raw logs and videos into the handoff.
- Commit the intended lab changes, create the wrap-up directory first and use byte-preserving patch redirection. Verify the bundle and restore its `HEAD` into a free branch in a checkout with the base commit.
