# Bring-up TODOs — 2026-12-01 (hardware-only session)

Code changes are out of scope today (no `src/` or `tests/` edits). Items found on the robot.

## 1. CI geometry tests fail with measured values (expected)

`tests/test_config.py` fails 2 checks after the 2026-12-01 measurements:

| check | value | why |
|---|---|---|
| `OBJ_LEAD + TIRE_RADIUS <= PLOW_FRONT` | `120 + 33.5 = 153.5 > 150` | seated tyre protrudes ≈3.5 mm past the plow tips (ruler error is of the same order) |
| `abs(sim_seat - OBJ_LEAD) < 5` | `98.5 vs 120` | `tests/sim.py:124` still has the old chassis touch bumper |

Fix (needs a code PR, not this session):

- `tests/sim.py:124` `bumper_x=38.0` → **≈59.5** (`cb 27 + 59.5 + r 33.5 = 120`). The real touch button sits at 86.5 mm from the axle midpoint.
- Update the stale comments at `tests/sim.py:123` ("实测 143") and `tests/test_config.py` docstring.
- Decide whether the ~3.5 mm tyre overhang is acceptable. If not: lengthen the plow or move the touch button forward so that `seat + 33.5 <= PLOW_FRONT`.

Do **not** tune `OBJ_LEAD_MM` / `PLOW_FRONT_MM` to make the test pass; 120/150 are the measured numbers.

## 2. Other

- `PLOW_MOUTH_MM = 105` is still the design value; measure the real mouth width.
- `SENSOR_HEIGHT_MM` is defined twice (`src/config.py:75` and `:274`); the second one wins. Collapse to one definition.
- The red marker (150 × 150 mm) has a white "1" printed in the middle: `calibrate_marker.py` may sample it as white. Watch the marker run; if samples are ambiguous, mask the centre or resample away from the digit.
- Docs still quote the old geometry (143 mm plow, `OBJ_LEAD 100`); update after the sim fix.

## 3. 2026-12-01 实测配置导致的 CI 红灯（已确认基线 108 OK）

把 src/config.py 换回仓库值再跑 	ests/run_all.py 是 108 OK；换成今天的实测值后 7 fail + 2 error：

- 	est_config.TestConfigGeometry.test_lead_fits_inside_the_plow / 	est_sim_geometry_matches_config —— OBJ_LEAD 120 / PLOW 150 与 sim 的 bumper_x=38 不一致（见第 1 节）。
- 	est_mission_sim.TestBaselineReproduction.test_demo_edge_matches_field_log、TestEdgeToFinish.test_reflection_mode_follows_without_marker、TestFull.test_full_without_markers_refuses、	est_v3_safety.EarlyCaptureTests.test_drop_precedes_mapping_and_geofenced_recapture —— 仿真里的黑白反射模型/阈值仍按 0.7–12.0 标定，实测是 3.3–33.2（阈值 18.2），场地尺寸也换成了 1100x730。
- 	est_start_gates.* 两个 tap-shadow 用例 —— 同上，阈值变化后仿真判白条件不再成立。
- 	est_tools.TestParseLogs.test_parse_mission_and_demo —— 与日志无关（挪走 logs 仍失败），同样是阈值/几何变化的下游。

结论：这些红灯是**实测真值**与测试内旧模型不一致，不是配置错误。按既定决定保留实测值、不调数字凑测试；后续单独开代码 PR 修 sim 模型与几何常量。

## 4. 轮距随转弯速度变化（2026-12-01 实测，未修）

- `calibrate_geometry.py` 用 `drive.settings(turn_rate=90, turn_acceleration=200)` + 阻塞 `drive.turn(...)`；`mission.rotate()` (`src/mission.py:497-508`) **从不调用 `drive.settings()`**，实测 DriveBase 默认值是 `(speed 152, accel 716, turn_rate 140, turn_accel 791)`，且 `drive.turn(deg, wait=False)` 后只轮询 `done()`，下一条 drive 命令可打断。
- 同一物理车，实测等效轮距：90 °/s 时 ≈ **103.7**（110.9 下 +360 多转 25°），140 °/s 时 ≈ **95.7**（103.7 下 +360 多转 30°）。即转速越高打滑越多、实际多转越多。
- 今日 `AXLE_TRACK_MM` 保留 **103.7**（90 °/s 几何真值）。TODO（代码 PR）：`mission.rotate()` 显式 `drive.settings(turn_rate=90, turn_acceleration=200)`，与标定一致；否则 mission 转向系统性多转 ≈8%。
- 方向相关偏差：`+90/−90` 往返 10 次，里程计净 `0.5°`，实物多转 **27°**（≈1.35°/次转弯），不是比例误差；应进仿真噪声模型。
- 巡线 `validated` 实跑 245 s（用户观察）：留在场内（1 次意外半出场），日志里程计跑到 x≈2380/y≈1308 是**里程计发散**，不能用来判出场；右守卫 38 次 escape 是留场的原因，但也让航向累计到 2280°。
- 未跑：`side_a`/`side_b`、`capture`、`calibrate_marker`、`full`（时间/无陀螺限制）。
