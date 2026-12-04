# 下次上机和老师测试配置

以下是 PR #13 的**受监护候选配置**。先完成[下次上机清单](lab-next-checklist.md)。目前只有配对仿真结果，整场真机尚未验收。推板基准 1,050 场为 40 次严格送达、124 次轮胎出界、0 次双轮越界。若实机 full 两轮未通过，仅展示已单独通过的步骤。

## 写入本地部署配置

以下值供已复核的 1100 × 730 mm 场地和 EV3 底盘。保留 [config.py 的 12-03 双侧 SIGNATURES](../src/config.py) 原值。若新挡板改变车轴到推板前缘或就位轮心的距离，先用实际测量值替换 `PLOW_FRONT_MM` 和 `OBJ_LEAD_MM`。150/120 mm 是上一套推板的确切值，无法预先给出新推板的实测尺寸。测不到新尺寸就暂停运动验收。

```python
LAB_PROFILE = "lab1203"
SEARCH_STRATEGY = "grid"
HEADING_SOURCE = "odometry"
MISSION_MODE = "full"  # 捕获验收那一轮临时改为 "capture"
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

`LAB_PROFILE` 生效后，`SENSE_MODE="rgb"`、`TURN_RATE=90`、`TURN_ACCEL=200`、`GRID_PASSES=4`、`GRID_REPLAN_BLOCKED_LANES=True`。检查启动日志中的实际值。若色感被重新安装、换口，或实际读数与 12-03 标定不符，按现有标定流程重测两侧及硬件版本。端口、电机方向或轮径出现差异时先跑相应诊断。

| 开关 | 候选值 | 理由 |
|---|---|---|
| `FINISH_ROBUST` | 关 | 做关/开静态对照。候选整场仿真使用关，实机白字混色效果尚待确认。 |
| `SQUARE_CLEAR_SINGLE_GUARD` | 开 | 持续单侧见线时限制清线逆行，阻止 0.90 centre 23 的已知越界。先在监护下验证。 |
| `GRID_LANE_SHIFT_GUARD` | 开 | 横移被白带截短时停车，阻止 corner 44 的已知越界。先在监护下验证。 |
| `SQUARE_SLIDE_GUARD` | 开 | 在红纸旁滑移时保留两侧白带和无进展检查。 |
| `CARRY_CONFIRM_STRAIGHT` | 关 | 开关未改善严格送达，历史对照出现过额外轮胎出界。 |
| `TURN_BIAS_DEG` / `TURN_BIAS_DIR` | `0.0` / `"ccw"` | 12-03 在 90°/s 的实机补偿结果不足以支持开启。 |
| 两个内场试验 | 均关 | 不用于老师测试，保留与实机验收清单一致的配置。 |

老师来前核对本地部署所用 commit、实测几何和最后一次已通过的启动日志。若任一护栏试验未通过，停车复核定位或安装，避免关掉护栏继续整场。老师测试用 `full` 的前提是同一套配置完成清单里的两轮受监护整场，并且侧臂触发后能够真正入兜。
