# 最后一节课配置

**上课用 `lab-final` 上由标签 `lab-final-classroom` 指向的冻结提交。** 执行 `git rev-parse "lab-final-classroom^{commit}"` 核对完整哈希，PR #13 顶部列出同一提交。先按[最后一节课清单](lab-final-checklist.md)准备。两套配置都运行整场。

## 开课配置

`lab-final` 的 [src/config.py](../src/config.py) 已设好。推板装妥后只用现场尺量值更新两个几何参数。150 mm 和 120 mm 是旧推板实测值，供换回旧推板时核对。

```python
LAB_PROFILE = "lab1203"
SEARCH_STRATEGY = "grid"
HEADING_SOURCE = "odometry"
MISSION_MODE = "full"
ARENA_INTERIOR_W_MM = 1100
ARENA_INTERIOR_H_MM = 730
ARENA_DIAG_MM = 1452

LEFT_MOTOR_PORT = Port.C
RIGHT_MOTOR_PORT = Port.B
LEFT_MOTOR_DIRECTION = Direction.CLOCKWISE
RIGHT_MOTOR_DIRECTION = Direction.CLOCKWISE
TOUCH_SENSOR_PORT = Port.S1
COLOR_SENSOR_PORT = Port.S3
COLOR_SENSOR_RIGHT_PORT = Port.S4

WHEEL_DIAMETER_MM = 54.7
AXLE_TRACK_MM = 103.7
PLOW_FRONT_MM = 150
OBJ_LEAD_MM = 120
SENSOR_OFFSET_MM = 67
SENSOR_LATERAL_MM = 32
SENSOR_RIGHT_OFFSET_MM = 67
SENSOR_RIGHT_LATERAL_MM = -32

COLOR_CONFIRMED = True
HARDWARE_REV = "v3-2026-11-17"
RGB_CAL_REV = "v3-2026-11-17"
RIGHT_RGB_CAL_REV = "v3-2026-11-17"
RGB_EDGE_BRIGHT = 72.8
RIGHT_RGB_EDGE_BRIGHT = 197.8
USE_TOUCH = True
TOUCH_DEBOUNCE_N = 3
SAMPLE_PERIOD_MS = 50

FINISH_ROBUST = False
SQUARE_SLIDE_GUARD = True
SQUARE_CLEAR_SINGLE_GUARD = True
GRID_LANE_SHIFT_GUARD = True
CARRY_CONFIRM_STRAIGHT = False
GRID_INTERIOR_TYRE_TURN_GUARD = False
GRID_INTERIOR_FINAL_STANDOFF = False
TURN_BIAS_DEG = 0.0
TURN_BIAS_DIR = "ccw"
```

`LAB_PROFILE` 生效后，`SENSE_MODE="rgb"`、`TURN_RATE=90`、`TURN_ACCEL=200`、`GRID_PASSES=4`、`GRID_REPLAN_BLOCKED_LANES=True`。双侧签名使用冻结提交中 `SIGNATURES` 和 `RIGHT_SIGNATURES` 的 12-03 标定。课上只根据两点探针决定是否开启 `FINISH_ROBUST`，其余开关按表执行。

## 保守回退配置

**整场出现一次越界就切换到回退配置。** 车轮或轮胎越过白带外缘时，先按 CENTER 停车并记录录像和日志，再用下表切换。回退复现 `875ecee` 的任务行为，继续使用 12-03 RGB 标定并明确设为 `full`。它关闭新增实验护栏，保留 `875ecee` 已有的红纸滑移护栏。回退后再发生越界，停止整场，保留证据。

| 设置 | 开课 | 回退 |
|---|---|---|
| `LAB_PROFILE` / `SEARCH_STRATEGY` / `MISSION_MODE` | `"lab1203"` / `"grid"` / `"full"` | `"lab1203"` / `"grid"` / `"full"` |
| `FINISH_ROBUST` | 默认 `False`，仅两点对照支持时开 | `False` |
| `SQUARE_CLEAR_SINGLE_GUARD` | `True` | `False` |
| `GRID_LANE_SHIFT_GUARD` | `True` | `False` |
| `SQUARE_SLIDE_GUARD` | `True` | `True` |
| `CARRY_CONFIRM_STRAIGHT` | `False` | `False` |
| `GRID_INTERIOR_TYRE_TURN_GUARD` | `False` | `False` |
| `GRID_INTERIOR_FINAL_STANDOFF` | `False` | `False` |
| `TURN_BIAS_DEG` / `TURN_BIAS_DIR` | `0.0` / `"ccw"` | `1.35` / `"cw"` |
| 派生的 `GRID_TURN_BIAS_COMPENSATION_DEG` | `0.0` | `1.35` |
| `COLOR_CONFIRMED` / 两侧 RGB 门限 | `True` / `72.8`、`197.8` | `True` / `72.8`、`197.8` |
| `RGB_CAL_REV` / `RIGHT_RGB_CAL_REV` / `HARDWARE_REV` | 均为 `"v3-2026-11-17"` | 均为 `"v3-2026-11-17"` |

在 `lab-final` 的同一份 `config.py` 改表中的差异即可。保留原双侧签名、场地值和当前所装推板的两个尺量值。切换后重新上传并由同伴核对表格，现场无需检出 `875ecee` 或替换代码。1.35° 是为了复现旧版本而恢复的设置，12-03 在 90°/s 的实机结果没有验证该补偿。
