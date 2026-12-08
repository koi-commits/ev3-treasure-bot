"""
config.py — 全局参数，single source of truth
Pybricks v4.1.2 / LEGO MINDSTORMS EV3

规则 (rules):
  * 所有标 [TBD] 的值都是占位符 (placeholder)，不是测量值。
  * 实物确认后：改数值 + 把对应的 *_CONFIRMED 改为 True + 记录到 docs/calibration.md
  * 其他脚本只 import 这里，不要在测试脚本里写死端口或尺寸。

2026-11-03 实机探测结果（src/diag.py，旧底盘）:
  * 电机在 Port.A 和 Port.D（B、C 空）
  * 颜色传感器在 Port.S1（S2/S3/S4 空）
  * 固件 4.1.2，电池 7477 mV

2026-11-17 硬件重建（v3）: 官方 LEGO Education EV3 "Robot Educator" 驱动底座 +
  颜色传感器朝下居中 + 陀螺仪 + V 形推板（口袋顶点装触感）。端口全部重排、**未复核**。
  换底盘会让颜色标定与巡线参数全部失效，相关行标
  "[TBD - invalidated by chassis rebuild 2026-11-17]"。
"""

from pybricks.parameters import Direction, Port

# ============================================================
# 1. Ports  —— 已由 src/diag.py 实机扫描确认
# ============================================================
# 2026-11-17 硬件 v3（官方 Robot Educator 驱动底座）：端口全部重排，尚未在实物上复核。
LEFT_MOTOR_PORT = Port.C        # 左轮 C（2026-12-01 实机：L=B/R=C 时 drive.turn(+90) 逆时针，对调后顺时针对）
RIGHT_MOTOR_PORT = Port.B       # 右轮 B（同上；实测左口 297 deg、右口 296 deg，均 2.0 s）
COLOR_SENSOR_PORT = Port.S3     # 左侧朝下颜色传感器（巡线用这一个，边在左侧）
COLOR_SENSOR_RIGHT_PORT = Port.S4  # 右侧朝下颜色传感器（2026-11-24 新增；缺了 hardware.color_right = None）
TOUCH_SENSOR_PORT = Port.S1     # [TBD] 触感：V 形推板顶点（口袋深处）
GYRO_SENSOR_PORT = Port.S2      # 仅 HEADING_SOURCE = "gyro" 时使用（队里目前没有陀螺仪）
PORTS_CONFIRMED = False         # 换底盘后必须重跑 diag.py / motor_id.py 再改 True
LEFT_RIGHT_CONFIRMED = False    # 同上：左右由 motor_id.py 复核

# ============================================================
# 2. Motor direction  —— 用 test_motors.py Phase 1 确认
#    目标：给"正速度"时，该轮让小车向前滚。
#    若某个轮子转反，只改这里，不要在代码里加负号。
# ============================================================
LEFT_MOTOR_DIRECTION = Direction.CLOCKWISE    # [TBD] 沿用旧底盘确认值，换底盘后未复核
RIGHT_MOTOR_DIRECTION = Direction.CLOCKWISE   # [TBD] 同上
DIRECTIONS_CONFIRMED = False    # 重跑 motor_id.py 确认后再改 True

# 电机到轮子之间的齿轮组。None = 轮子直接装在电机输出轴上。
# 例：电机 12 齿带动轮轴 36 齿 -> [12, 36]
GEARS = None                    # [TBD] v3 官方底座看着是直连，未拆开确认

# ============================================================
# 3. Geometry (mm)  —— 先用尺子量，再用 1000mm / 360° 实测修正
#    wheel_diameter: 走不够远 -> 调小；走过头 -> 调大
#    axle_track:     转不够   -> 调大；转过头 -> 调小
#    先调 wheel_diameter，再调 axle_track。
# ============================================================
WHEEL_DIAMETER_MM = 54.7        # measured 2026-12-01 (geometry_3): 1000 mm -> 985 mm
AXLE_TRACK_MM = 103.7           # 2026-12-01: +360 over 25 deg at 110.9 -> 103.7; confirm at mission turn settings
GEOMETRY_CONFIRMED = True       # 2026-12-01: 1000->985 mm, 720->675 deg; re-test 720 dead on

# ============================================================
# 4. Test motion profile —— 阶段一刻意保守 (low speed first)
# ============================================================
TEST_WHEEL_SPEED = 180          # deg/s，单轮测试转速
TEST_STRAIGHT_SPEED = 100       # mm/s
TEST_STRAIGHT_ACCEL = 200       # mm/s^2
TEST_TURN_RATE = 60             # deg/s
TEST_TURN_ACCEL = 120           # deg/s^2
TEST_DISTANCE_MM = 200          # 直行/后退测试距离
TEST_TURN_DEG = 90              # 原地转向测试角度
TEST_DRIVE_TIME_MS = 2000       # drive() 连续行驶测试时长

# ============================================================
# 5. Color sensor
#    安装高度建议先试 5–10 mm 离地，需实测确认最稳定的高度。
# ============================================================
SENSOR_HEIGHT_MM = 7.0          # measured 2026-12-01 见下方几何段（重复定义，后者生效）
SAMPLE_PERIOD_MS = 50           # 采样周期
STATS_WINDOW = 20               # 滑动窗口样本数
CAL_SAMPLES = 30                # 标定时每个表面取样数

BLACK_REFLECTION = 3.3          # measured 2026-12-01 左 S3（黑 3.1-3.6，n=30）
WHITE_REFLECTION = 33.2         # measured 2026-12-01 左 S3（白 32.9-33.4）；右 S4 实测 4.3 / 78.5
RIGHT_BLACK_REFLECTION = 4.3     # S4 right
RIGHT_WHITE_REFLECTION = 78.5
COLOR_CONFIRMED = True          # 2026-12-03 lab1203：S3/S4 均 PASS
# 场地实测（src/probe_live.py，2026-11-03，手推过白边 30s）：
#   low20=0.7  high20=11.5  span=10.7  —— 黑白分离 ~16 倍，过渡在 0.5s 内完成（很陡）
# 以上全部是旧底盘的数据，v3 需重测（见 docs/calibration.md 的 v3 段）。

# ============================================================
# 5b. Touch / Gyro  —— 2026-11-17 硬件 v3 新增
# ============================================================
TOUCH_DEBOUNCE_N = 3            # 触感连续 3 个样本（3 × SAMPLE_PERIOD_MS ≈ 150 ms）才算按下
                                # [TBD] 未在实物上验证：推板顶点被物体顶住的判据还要实测
GYRO_POSITIVE_DIRECTION = None  # [TBD] +1 = gyro.angle() 增大方向与 drive.angle() 一致
                                # （drive.angle() 俯视顺时针为正）；probe_new_hw.py c 段打印建议值

# ============================================================
# 6. Safety
# ============================================================
LOW_BATTERY_MV = 7000           # 低于此电压给出警告；低电量会让速度/标定漂移

# ============================================================
# 7. Driving / line following  —— 阶段二
# ============================================================
DRIVE_SPEED = 120               # mm/s，巡线巡航速度
DRIVE_SLOW = 70                 # mm/s，靠近边界/找目标时的慢速
TURN_RATE = 90                  # Mission in-place turns, deg/s
TURN_ACCEL = 200                # Mission in-place turns, deg/s²

# ---- 触边转向式沿边巡线（bang-bang，实测更不容易冲出白边）----
# 实测 2026-11-03：纯比例控制在 70mm/s 下会"扫到白边→转向→仍冲出去"，
# 因为 drive(speed, steer) 保持前进速度，发现白色时车身已经深入白区。
# 改成：深色区朝白边小角度斜行；一旦见白立刻原地转向深色侧。
FOLLOW_SPEED = 60               # [TBD - invalidated by chassis rebuild 2026-11-17] mm/s 沿边前进速度
APPROACH_STEER = 22             # [TBD - invalidated by chassis rebuild 2026-11-17] deg/s 朝白边侧偏转
EDGE_TURN_RATE = 130            # [TBD - invalidated by chassis rebuild 2026-11-17] deg/s 见白后原地转向
EDGE_ESCAPE_MS = 350            # [TBD - invalidated by chassis rebuild 2026-11-17] 见白后必定原地转的时长
                                # 实测：只按"转到不白为止"会在内转角处来回抖，
                                # 因为刚转出去就立刻又斜着撞回来。
EDGE_CLEAR_MS = 400             # [TBD - invalidated by chassis rebuild 2026-11-17] 逃逸后盲走时长

# mission.py 用的巡线参数组（demo_edge.py 始终用上面的已验证参数）
# "validated"：11-03 实机通过的参数。车几乎平行于边时，边侧轮子会压上白带（仿真中最深约 36 mm）
# "steep"    ：同一状态机，更大逃逸角 + 更强回转，碰边入射角更陡，轮子压白更浅（仿真最深约 29 mm），
#              慢约 20%。【只在仿真中验证】白带窄（< 40 mm）或规则不允许压线时在实机 A/B 测试。
V3_SIM_FOLLOW = (65, 18, 120, 300, 350)  # speed, approach, turn, escape, clear
FOLLOW_PROFILE = "validated"
# 巡线器（2026-11-24 两个朝下传感器）：
#   "two_sensor"（默认）：左传感器照旧驱动已验证的 EdgeFollower（边在左侧），外加安全规则：
#       巡线中**右**光斑见白/红 = 车正在越线 -> 立即朝场内（远离边）强力转向 2 × escape_ms，再继续。
#   "single"：只用左传感器（旧行为）。没有右传感器时自动退回 single。
FOLLOWER = "two_sensor"
RIGHT_GUARD_TURN_RATE = 180     # deg/s，右光斑越线时的逃逸转向率（比 EDGE_TURN_RATE 130 更强）
FOLLOW_PROFILES = {
    "validated": (22, 350, 400),     # [TBD - invalidated by chassis rebuild 2026-11-17]
    "steep": (50, 600, 300),         # [TBD - invalidated by chassis rebuild 2026-11-17]
    # 2026-11-24 离线：左光斑实测 67 mm 前 / 32 mm 左。`python tests/tune_follow_v3.py --spot 67 32`
    # （直墙模型，FOLLOW_SPEED 60 / EDGE_TURN_RATE 130）前两组不同的 (approach, escape)；
    # clear_ms 在该模型里几乎不影响结果（56 组里只有 1 组有差别），沿用 validated 的 400。
    # 【只在仿真中】完整仿真 edge_to_finish 20 seeds（光斑 67/32）：validated / side_a / side_b
    # 都有 3–4 个 seed 整车开出场地 —— 这两组**没有**解决那个问题，只是更快（67 / 54 / 48 s）。
    "side_a": (10, 200, 400),
    "side_b": (14, 200, 400),
}

# 巡线增益（比例控制，误差按 black/white 对比度归一化）
KP_NORM = 1.6                   # 归一化误差 -> 转向量比例
STEER_LIMIT = 70                # 转向量限幅 (deg/s)
EDGE_MARGIN = 6                 # 触发转向的反射率余量 (%)

# 白色边界：反射率高于阈值视为"白"（桌子外/边界线）
# 阈值由 test_color.py 标定，未标定时用 DEFAULT_EDGE_THRESHOLD
DEFAULT_EDGE_THRESHOLD = 45.0   # [TBD - invalidated by chassis rebuild 2026-11-17]
EDGE_CONFIRM_SAMPLES = 2        # 连续几个样本超过阈值才认定为边界
                                # 50ms x 2 = 100ms；70mm/s 时约 7mm 越界量，可接受
                                # （场地过渡很陡，3 个样本会多冲 3.5mm，改 2）

# ============================================================
# 8. Mission  —— 阶段三 自主寻宝
# ============================================================
# 旧版 mission 参数（2026-11-03 晚（离线开发）起 mission.py 不再使用，保留供参考）
EXPLORE_SPEED = 130
EXPLORE_TURN_MS = 900
SEARCH_SPIN_DEG = 45

# ============================================================
# 9. 传感模式与色标  —— 2026-11-03 晚新增，全部【待实机验证】
#    流程：probe_timing.py -> color_probe.py -> calibrate_marker.py -> 改这里
# ============================================================
# "reflection" = 已验证基线（只判白边，无色标）
# "rgb"        = 单模式 RGB：白边 + 色标（需 SIGNATURES 与 RGB_EDGE_BRIGHT）
# "dual"       = reflection 判边 + rgb 判色标（每 tick 切两次模式，慎用）
SENSE_MODE = "reflection"      # bring-up 默认：换底盘后 SIGNATURES 已失效，先只用反射率巡线。
                               # v3 重跑 calibrate_marker.py 拿到新签名后，再改回 "rgb"（色标模式）。

# 2026-11-10 实机标定（probe_timing + calibrate_marker + _probe_marker）：
#   probe_timing 结论 A/B/D 都随表面变化（rgb 3.6..51.3）-> 不是模式切换问题，可用单模式 rgb
#   floor  rgb_mean=(4.8,5.9,5.3) bright 2.3..8.7   refl 0.2..1.8
#   white  rgb_mean=(57.3,51.1,34.7) bright 41.3..53.0 refl 5.4..15.1（场地白线 20mm）
#   finish rgb_mean=(58.7,16.4,12.0) bright 28.3..29.3（_probe_marker 重测，50/50 识别）
# 注意：白线外侧是浅黄色木地板，rgb≈(56,47,37) 与白线几乎同色 -> 在 rgb 模式下
# 两者都算 "white"，对沿边巡线有利（越界一定看得见），但不能用颜色区分"线"与"场外"。
RGB_EDGE_BRIGHT = 72.8          # 2026-12-03 实测：floor 4.3 / white 141.7 / finish 41.5
RIGHT_RGB_EDGE_BRIGHT = 197.8   # 2026-12-03 实测：floor 11.3 / white 390.2 / finish 59.6
RIGHT_SIGNATURES = {
    "floor": {"mean": (7.1, 22.4, 4.2, 11.3, 21.0, 66.6), "tol": (3.1, 2.4, 2.8, 2.2, 6.0, 9.3)},
    "white": {"mean": (425.9, 507.3, 237.4, 390.2, 36.4, 43.3), "tol": (12.4, 12.7, 4.7, 9.7, 4.0, 4.0)},
    "finish": {"mean": (127.4, 40.0, 11.4, 59.6, 71.2, 22.4), "tol": (37.0, 5.2, 2.8, 14.5, 4.0, 4.0)},
}
FINISH_ROBUST = False           # 实验：用本侧白色校正红白混色。
MARKER_CONFIRM = 2              # 色标须连续 2 个样本（100 ms）同类才确认。
                                # 2026-11-10 实机：原值 3 时，60 mm/s 掠过色标只有 1-2 个样本，
                                # 明明"扫到了红色"却不停车（日志里有多次孤立的 lab=finish）。
FINISH_LABEL = "finish"         # SIGNATURES 中终点色标的名字

# 红色比例兜底判据 (cr_min, cg_max, bright_min)。
# 实测覆盖同一色标的全部读数：r 48..139、g 1..18、b 2..31（rgb() 可超过 100）。
#   (59,16,12) cr=67.8 cg=18.4 bright=29.0   -> 命中
#   (129,14,6) cr=86.6 cg=9.4  bright=49.7   -> 命中
#   (48,1,2)   cr=94.1 cg=2.0  bright=17.0   -> 命中
#   white (57,51,35) cr=40.1 cg=35.8         -> 不命中
#   floor (5,6,5)    cr=31.3 cg=37.5         -> 不命中
#   暗噪声 (8,3,2)   bright=4.3              -> bright 门槛挡掉
RED_RULE = (60.0, 28.0, 8.0)    # [TBD - invalidated by chassis rebuild 2026-11-17]

# calibrate_marker.py 会打印一段可直接粘贴的 SIGNATURES。
# 特征顺序：(r, g, b, bright, cr, cg)；tol 为 None 的维度不检查。
# 以下为 12-03 的 S3 实测；S4 白纸亮度约为 S3 的 2.75 倍，独立标定。
SIGNATURES = {
    "floor": {"mean": (1.6, 3.0, 8.4, 4.3, 12.1, 23.0), "tol": (2.8, 2.1, 2.5, 2.3, 17.9, 10.6)},
    "white": {"mean": (129.2, 144.4, 151.5, 141.7, 30.4, 34.0), "tol": (2.2, 3.0, 2.5, 2.3, 4.0, 4.0)},
    "finish": {"mean": (108.0, 7.5, 9.0, 41.5, 86.8, 6.0), "tol": (6.9, 2.2, 2.0, 2.9, 4.0, 4.0)},
}

# ============================================================
# 10. 自主任务（mission.py）—— 全部【待实机验证】
# ============================================================
# "edge_to_finish" : 寻边 -> 沿边巡线 -> 遇终点色标停车     （下周二主测）
# "survey"         : 寻边 -> 沿边巡线一段时间，只记录色标与遥测，不停车
# "calib"          : 找终点 -> 色标定位 -> 场上转角自标定（打印 turn_k），不需要物体
# "capture"        : 只做搜索 + 负载嫌疑 + tap 确认（不放物体时测误报率）
# "full"           : 找终点 -> 自标定 -> 随机反弹搜索 -> tap 确认 -> 推送 -> 交付
MISSION_MODE = "full"           # 整场寻宝、推送、交付
MISSION_MAX_MS = 900000         # 整场兜底（full 模式需要数分钟）
# 启动由 mission.py 的 RIGHT 按键明确确认；pbrun.cmd 不会自动触发运动。

EDGE_SIDE = -1                  # 白边在车左侧（与已验证 demo_edge 一致）

# 寻边（随机起点/朝向）
SEEK_SPEED = 90                 # mm/s，与 demo_edge 找边速度一致
SEEK_ATTEMPTS = 6
SEEK_BACKOFF_MM = 30            # 找到边后后退量（demo_edge 的未 await 后退实际更短）
START_BACK_MAX_MM = 200         # 起步光斑就在白边上：最多倒车这么远找回地面

# 巡线监督 / 异常恢复
FOLLOW_MAX_MS = 300000          # 沿边找终点的上限。2026-11-10 实测：场地内部 1236x723，
                                # 周长约 3.9 m，而 20 mm 窄白线让 bang-bang 大部分时间在逃逸，
                                # 有效前进只有约 25 mm/s -> 一圈约 160 s。原 120 s 跑不完整圈。
                                # 300 s 给到 1.5-2 圈，电池与安全兜底由 MISSION_MAX_MS 控制。
LOST_EDGE_MS = 6000             # CRUISE 中这么久没见白 -> 认为丢边，重新直行寻边
OVERRUN_BACK_MM = 60            # 续转用完仍在白区 -> 先倒车这么多
OVERRUN_LIMIT = 4               # 连续越界恢复次数上限，超过则中止
STALL_MS = 600                  # drive.stalled() 持续这么久 -> 撞到东西，后退转开
STALL_BACK_MM = 80
STALL_TURN_DEG = 60

# 出界判定：凸（矩形）场地内，任何不见白的直线段都不可能长于对角线。
# 直行超过 ARENA_DIAG_MM 仍未见白 -> 判定已在场外，朝最近见白位置返回并穿过白带。
ARENA_DIAG_MM = 1452            # measured 2026-12-01 场地内部 1100 x 730 mm -> 对角线 1320，乘 1.1
RETURN_IN_MM = 150              # 穿过白带回到场内后再前进这么多

# 到达终点 / 放下物体
FINISH_BACK_MM = 150            # 送达后倒车离开（V 形推板倒车 = 把物体留在原地）。
                                # 150 而不是 100：轮胎要彻底脱离推板，倒少了会被推板带走。

# 几何 —— 推送与交付要用。以下 4 个是 2026-11-17 换底盘后**实测**值（Robot Educator 底盘、
# 官方 Color Sensor Down 装在 S3、官方陀螺 S2、自定义 V 形推板 + 顶点触碰 S1）。
# 约定：从两轮轴线中点起，向前为正；横向右为正。
# 自检（tests/test_config.py 会检查，改参数时别破坏）：
#   OBJ_LEAD_MM + TIRE_RADIUS_MM <= PLOW_FRONT_MM   （物体坐在推板里，不能伸到推板外面）
#   SENSOR_OFFSET_MM < PLOW_FRONT_MM                （光斑在推板后方，先看见边再压上去）
SENSOR_OFFSET_MM = 67           # measured 2026-11-24 左光斑中心到两轮轴线中点的前向距离（旧：20 mm 居中）
SENSOR_LATERAL_MM = 32          # measured 2026-11-24 左光斑相对车体中线的横向偏移，**左为正**
                                # （mission.ahead() 与仿真都按左为正；旧注释"右为正"是错的）
SENSOR_RIGHT_OFFSET_MM = 67     # measured 2026-11-24 右光斑前向距离
SENSOR_RIGHT_LATERAL_MM = -32   # measured 2026-11-24 右光斑横向偏移（左为正 -> 右侧为负）；两光斑基线 64 mm
USE_RIGHT_SENSOR = True         # False = 只用左传感器（对照 / 右传感器坏了）
OBJ_LEAD_MM = 132               # measured 2026-12-08 classroom v4 (tyre centre to axle midpoint)
                                # 注意：120 + 33.5 = 153.5 vs PLOW_FRONT 150 -> 轮胎可能外凸 ~3.5 mm（尺量误差内），见 TODO
PLOW_FRONT_MM = 213             # measured 2026-12-08 classroom v4 (plow front to axle midpoint)
                                # => 前横梁 CB = 150 - 116 = 34 mm（见 tests/sim.py GEOM，sim 由 PLOW_FRONT 反推侧墙）
PLOW_MOUTH_MM = 105             # [TBD - design value for the 143 mm plow (walls at +-56 mm centre), measure on robot]
# 由上面推出（不要单独改）：侧墙中心线的横向半宽 = 通口一半 + 半根梁（3.5 mm）= 56 mm。
# 推板围栏（geofence）用它当推板前角，仿真 GEOM / 覆盖率统计也用它。
PLOW_TIP_HALF_MM = PLOW_MOUTH_MM / 2.0 + 3.5
TIRE_RADIUS_MM = 33.5           # measured 2026-11-17 目标物 = 平放 LEGO 轮胎 Ø67 x 33
TIRE_DIAMETER_MM = 67.0
SENSOR_HEIGHT_MM = 7.0          # measured 2026-12-01 颜色传感器镜面离地高度（左右各 7 mm；只记录）

# 搜索：随机反弹覆盖（直行到边 -> 退 -> 随机转 100–170°）。不依赖几何标定。
# （往返扫描线方案在仿真中成功率更低且有出界，已删除，见 docs/offline-2026-11-03.md）
BOUNCE_MAX_LEGS = 60
SWEEP_SPEED = 100
SWEEP_END_BACK_MM = 90          # [TBD] 到边后原地转之前的倒车量，须 ≥ 光斑前伸距离 + 20

# 推到物体判定：负载嫌疑（LoadMonitor）+ tap 确认
CAPTURE_MODE = "load"           # "load" 或 "off"（off = 只扫场不判定，无法完成交付）
LOAD_SKIP_N = 6                 # 每段直行前 6 个样本是加速段
LOAD_LEARN_N = 12               # 每段前 12 个样本参与基线（基线只往下更新）
LOAD_WINDOW = 5
LOAD_K = 4.0
LOAD_ABS_MARGIN = 15.0          # [TBD] mNm，probe_load.py 实测后改
LOAD_HOLD_N = 8                 # 连续 8 个样本（≈40 mm）超阈值才算嫌疑
TAP_BACK_MM = 50                # tap：倒车松开物体的距离
TAP_SPEED = 60                  # tap：重新前进速度（mm/s）
TAP_MARGIN = 8.0                # [TBD] mNm，重新接触段比自由段高出这么多才确认
TAP_SEAT_MM = 120               # tap 重新接触后再直推这么远：晚段负载仍高 = 物体在口袋里（不是只蹭到臂外侧）
CARRY_LOST_N = 12               # 推送中负载连续 12 个样本回落到空载水平 -> 判定物体丢失

# 色标定位与交付几何
MAP_MS = 9000                   # 首次确认终点后继续沿边走这么久，求色标中心与场地轴向
MARKER_SIDE_MM = 150.0          # measured 2026-12-01 方形红纸 150x150 mm，纸中间印白色"1"（压在白边线上）
MARKER_WHITE_BRIDGE_MM = 25.0   # White ink near a recent red hit is not a line anchor.
MARKER_SCAN_STEP_MM = 100.0     # 找色标时垂直撞边的沿墙步距（必须 <= 纸边长才能保证撞到）
MARKER_PROBE_STEP_MM = 25.0     # 找到后沿墙小步探测纸的沿墙范围（再二分细化）
APPROACH_STANDOFF_MM = 250      # 交付前先到目标点正前方（场内侧）这么远的待命点，再直线推进
# 场上转角自标定（full 模式，记录终点后在同一条边上做一次，约 20 s）
SELF_CAL = False                # v3 默认不走整段自标定（含原地 720° 旋转）；要复现旧路径把
                                # USE_SELF_CAL 也打开（见第 11 节），两处都开才会执行。
SELFCAL_IN_MM = 160             # 退到离边这么远再原地转（光斑转圈不会碰到白边）
SELFCAL_SPIN = 720              # 原地转的角度（越大越准，误差 ∝ 1/转角）
SELFCAL_FOLLOW_MS = 9000        # 回到边上沿边走多久来测边方向
SELFCAL_MAX_ERR = 60            # 测得误差超过这个（度）视为测量失败，不修正

EDGE_PEEK = False               # 【实验，默认关】碰边后沿边走一小段测边方向、修正里程计航向。
                                # 仿真：每次进入巡线都有小概率轮子越线，十几段累积后几乎必然越线 -> 不启用
PEEK_MS = 4000
PEEK_MAX_CORR = 25              # 单次修正上限（度）；超过说明测量不可信，不修正
BOUNCE_JITTER_DEG = 15          # 随机反弹：对角线方向 ± 抖动（入射角 30–60°）

# 推送模式（carrying）
CARRY_SPEED = 70                # mm/s
CARRY_TURN_RATE = 35            # deg/s，弧线转向（半径约 CARRY_SPEED/rad(rate) ≈ 115 mm）
PURSUIT_GAIN = 1.5              # 纯追踪：转向率(deg/s) = 增益 × 相对方位角(deg)，限幅 CARRY_TURN_RATE
CARRY_ESCAPE_SPEED = 40         # mm/s，推送中沿边 ESCAPE 用前进急弯（0 = 已验证的原地转）


# ------------------------------------------------------------
# 11) Mission v3（陀螺航向 + 车道扫描 + 触碰捕获）—— 2026-11-17 换底盘后
# ------------------------------------------------------------
# 旧的四条路径（负载嫌疑 + tap/seat 确认、learned_capture/GRU 影子、对角线反弹搜索、
# 720° 原地自标定）文件都留着，但默认路径上不再走：下面四个开关默认全 False。
USE_LOAD_CAPTURE = False        # 旧：LoadMonitor + tap_confirm 座位确认
USE_LEARNED_CONTACT = False     # 旧：learned_capture / contact_inference / GRU 影子
USE_BOUNCE_SEARCH = False       # 旧：bounce() 对角线随机反弹搜索
USE_SELF_CAL = False            # 旧：calibrate_and_map() 原地 720° 自标定

# ---- 航向 ----
# 航向来源（sweep / capture / full）："odometry" = drive.angle()（轮子编码器，需要
# AXLE_TRACK_MM 误差 < 1%，见 calibrate_geometry.py）；"gyro" = gyro.angle() × GYRO_POSITIVE_DIRECTION。
# 2026-11-24：队里没有陀螺仪 -> 默认 odometry，任何地方都不读陀螺。hardware.gyro 为 None 时也走 odometry。
HEADING_SOURCE = "odometry"     # "odometry" / "gyro"
GYRO_SETTLE_MS = 2000           # 仅 gyro：起步先静置这么久再 reset 陀螺（EV3 陀螺上电有漂移）
# 边界航向修正（odometry 漂移）：同一条已知墙上的两次**白线**撞线点（红纸内沿不在白线上，
# 不参与），在里程计坐标里连线应当平行于
# 场地轴向；偏差就是两次撞线之间累计的航向误差。只在墙估计可信时用（墙已观测、两点都落在
# 墙估计 HEADING_FIX_WALL_TOL_MM 以内、轴向不是从航向猜的），单次最多 HEADING_FIX_MAX_DEG。
HEADING_FIX = False             # 默认关：20 seeds 离线没有测到收益（见 PR #7），实机有需要再开
# 两光斑对线（line squaring）：车道朝墙直行，左右光斑先后压线的里程差 -> 车头相对墙法向的角度
# atan2(d_left - d_right, 基线)。用来修正里程计航向（不需要陀螺）。只在空推板、轴向是拟合出来的、
# 两个光斑都是白线（红纸内沿不在白线上）时用；单次最多 SQUARE_MAX_FIX_DEG。
LINE_SQUARING = True
SQUARE_BACK_MM = 20.0           # 第一次见线后先退这么多，再慢速前进测两个光斑（时间分辨率 -> 1 mm）
SQUARE_SPEED = 20.0             # mm/s：50 ms 周期 = 1 mm 一次采样（≈ ±1.3° 角度分辨率）
SQUARE_CREEP_MAX_MM = 60.0      # 慢速前进上限（基线 64 mm × tan 15° ≈ 17 mm + 退回的 20 mm + 余量）
SQUARE_MAX_FIX_DEG = 15.0
SQUARE_MIN_FIX_DEG = 0.5        # 小于它当噪声，不改航向
HEADING_FIX_MAX_DEG = 10.0
HEADING_FIX_MIN_DEG = 1.0       # 死区：撞线点沿法向只能定位到一个周期的行程（100 mm/s × 50 ms
                                # = 5 mm），300 mm 跨度上约 ±1°。小于它的偏差当噪声，不修正。
HEADING_FIX_MIN_SPAN_MM = 300.0 # 两次撞线沿墙至少隔这么远（太近时角度被位置噪声放大）
HEADING_FIX_WALL_TOL_MM = 60.0
HEADING_FIX_LOOKBACK = 8        # 只和最近几次撞线配对（中间转向越多，误差越不是常数）
HEADING_FIX_PHASES = ("lane", "edge_walk", "marker_scan", "reacquire_sweep")
KP_HEADING = 2.0                # hold_heading 的比例增益（deg/s per deg）
MAX_TURN_RATE = 120             # hold_heading 的转向率限幅（deg/s）

# ---- 捕获：触碰传感器 ----
USE_TOUCH = True                # 捕获 = 触碰挡板被压住（不再用负载嫌疑 + tap 确认）
CARRY_CONFIRM_STRAIGHT = False  # 实验：内场直推时短暂延长触碰复核窗口。
LOST_MS = 400                   # 推送中连续这么久没压住 = 物体丢了

# ---- 定场地轴向：在边上采样白带点拟合（不贴边巡线） ----
# 理由：光斑只前伸 20 mm，而轮子横向在 ±57 mm，贴边巡线时内侧轮心必然越过 40 mm 白带。
EDGE_PROBE_N = 4                # 采样几个白带点（三点定线，多采一个当冗余）
EDGE_PROBE_MM = 900.0           # 每次采样直行的上限（防止在场上空跑太远）
EDGE_PROBE_BACKOFF_MM = 120.0   # 每次采样后的倒车量（要够大，采样点基线才有 100 mm 以上）
EDGE_PROBE_TURN_DEG = 40.0      # 第二次采样前的转向（两个白带点的横向间隔 = BACKOFF * tan）
EDGE_PROBE_SHIFT_MM = 260.0     # 第三次采样前沿边挪的距离（基线越长，拟合方向越准）

# ---- 找色标：沿场地内侧的"垂直撞边"巡逻 ----
# 不用贴边巡线：光斑只比轴心前伸 20 mm，而轮子横向在 ±57 mm，车头平行白带时内侧轮
# 会压进 40 mm 宽的白带（仿真实测 51-57 mm ⇒ 轮子出界）。垂直撞边时两个轮子和光斑
# 的离边深度一致，轮子最多跟光斑一样深，永远在白带内沿以里。
EDGE_WALK_MM = 200.0            # 每次沿边走多远（要小于色标长度，否则两撞之间会跳过色标）
EDGE_WALK_MS = 300000.0         # 一圈走完的上限（整圈周长约 3.9 m，按 100 mm/s 算 40 s）
MARKER_SCAN_BACKOFF_MM = 40.0   # 找色标时退到离墙约 60 mm（色标带宽 60 mm，光斑要压上去）

# ---- 车道扫描（boustrophedon，从边上出发、车道垂直于这条边） ----
LANE_SPACING_MM = 70            # [TBD] 相邻车道间距；必须小于推板通口 PLOW_MOUTH_MM
LANE_MAX_MM = 1236              # 单条车道的上限=场地内部长边（车道必然在这么远内撞到对面白带）
LANE_MAX_COUNT = 40             # 车道数上限
LANE_CLEAR_MM = 220.0           # 开第一条车道前，沿车道方向先开这么远离开白带 [TBD]
LANE_END_MM = 150.0             # 车道一出发不到这么远就见白 = 这条墙到头了（转角的白带）
SWEEP_PREVIEW_LANES = 4         # MISSION_MODE="sweep" 只扫几条车道（3–5，用来观察色标估计）
BACKOFF_MM = 90                 # 到边/到围栏后先倒车这么多，再转向
DELIVER_TOL_MM = 8.0            # 交付收尾：物体中心距目标点小于这么多就停车（±10 mm 判定窗）
SETTLE_FOLLOW_MS = 8000.0       # 旧做法：定轴向之前先沿边走这么久（v3 已改 edge_probe，留作对照）
MARKER_FIND_MS = 120000.0       # 旧做法：full 先沿边走一圈找色标（v3 改由扫描覆盖，留作对照）

# ---- 色标（红点）估计 ----
MARKER_HIT_DEDUPE_MM = 15       # 相邻两次红点记录的最小间距
MARKER_MIN_HITS = 3             # 少于这么多个红点就不认为"知道色标位置"
MARKER_REJECT_MM = 150          # 距中位数超过这么远的红点当离群点丢掉

# ---- 场地先验（measured 2026-12-01：内部 1100 x 730 mm） ----
ARENA_INTERIOR_W_MM = 1100
ARENA_INTERIOR_H_MM = 730


# ------------------------------------------------------------
def black_white_threshold(right=False):
    """黑白阈值 = 两者中点。未标定时返回 None，调用方必须处理。"""
    black = RIGHT_BLACK_REFLECTION if right else BLACK_REFLECTION
    white = RIGHT_WHITE_REFLECTION if right else WHITE_REFLECTION
    if black is None or white is None:
        return None
    return (black + white) / 2


def edge_threshold(right=False):
    """边界阈值：优先用标定值，否则退回默认值。"""
    t = black_white_threshold(right)
    return t if t is not None else DEFAULT_EDGE_THRESHOLD


def unconfirmed_items():
    """返回还没在实物上确认的参数组名称，测试脚本启动时会打印出来。"""
    items = []
    if not PORTS_CONFIRMED:
        items.append("ports")
    if not LEFT_RIGHT_CONFIRMED:
        items.append("left_right")
    if not DIRECTIONS_CONFIRMED:
        items.append("directions")
    if not GEOMETRY_CONFIRMED:
        items.append("geometry")
    if not COLOR_CONFIRMED:
        items.append("color")
    return items

# Stop the plow front before the estimated white inner boundary.
GEOFENCE_MARGIN_MM = 20
# Parked-tyre recovery starts by reversing until the plow fence has this much
# room (the marker probes end at the wall with the fence off); capped.
RECOVER_FENCE_ROOM_MM = 30.0
RECOVER_BACKOUT_MAX_MM = 200.0

# ============================================================
# 12) Mission v4 —— 网格扫描（SEARCH_STRATEGY = "grid"），2026-12-01 离线，【未上实机】
#     目标：轮胎 / 红纸放在场地任何位置都能找到（见 docs/sweep-generality.md）
# ============================================================
SEARCH_STRATEGY = "grid"        # "grid"（v4）/ "v3"（旧：edge_probe 拟合轴向 + lane_sweep）
# 定位：第一面墙两光斑对线（直接给出轴向，不再三点拟合），再沿墙到相邻墙对线 -> 起始角。
SQUARE_FREE_BACK_MM = 50.0      # 第一次见线后先退这么多再慢速对线
GRID_INTERIOR_TYRE_TURN_GUARD = False  # Keep empty interior lane-change rotations clear of a remembered tyre.
GRID_INTERIOR_FINAL_STANDOFF = False   # Route an interior tyre via the existing standoff before a wall delivery.
GRID_LANE_SHIFT_GUARD = True   # Classroom fallback: False. Otherwise stop on tape before reaching the lane offset.
SQUARE_CLEAR_SINGLE_GUARD = True  # Classroom fallback: False. Normally brakes on persistent one-sided tape while reversing.
SQUARE_SLIDE_GUARD = True       # Watch for white tape and stalled motion while sliding past red paper.
SQUARE_FREE_CREEP_MM = 150.0    # 对线慢速前进上限（入射角 > ~50° 时只有一个光斑见线 -> 原地转 35° 再试）
GRID_SQUARE_PASSES = 2          # 第一面墙对线次数（第二次在第一次转正之后，残差 < 1°）
GRID_SQUARE_BACK_MM = 40.0      # 车道末端/发现墙后，对线前先退这么多
GRID_POS_FIX_MAX_MM = 60.0      # 已知墙对线时，里程计位置沿墙法向最多修正这么多
# 车道
GRID_LANE_SPACING_MM = 80.0     # 仿真实测：推板捕获宽度 ±55 mm，±60..95 mm 的轮胎被车身推到 95.5 mm
                                # -> 间距 41..110 都能在下一条车道收进来；80 留 ±15 mm 漂移余量
GRID_EDGE_OFFSET_MM = 55.0      # 第一条/最后一条车道中心离白线内沿的距离（推板覆盖 0..110 mm；
                                # 靠墙侧轮子在线内 3 mm，靠墙光斑在线内 23 mm，红纸大多能看见）
GRID_CT_GAIN = 0.3              # 横向偏差 -> 航向修正（deg / mm）
GRID_CT_MAX_DEG = 8.0
GRID_LANE_SQUARE = True         # 车道末端（空推板）慢速对线：航向 + 沿墙法向位置修正；触碰即停
GRID_DISCOVER_SPEED = 40.0      # 未知墙：先停在先验尺寸的围栏处，再这么慢地向前找线
GRID_ROT_OVERHANG_MM = 10.0     # 原地转时推板前角最多越过白线内沿这么多（否则先倒车）
GRID_BODY_BACK_MM = 80.0        # 车尾到轮轴（倒车围栏用）
GRID_BODY_HALF_MM = 62.0
GRID_REAR_OVERHANG_MM = -35.0   # 倒车时车尾至少留在白线内沿以内 35 mm（车尾会把靠墙的轮胎推出线）
GRID_PASSES = 2                 # 一整遍没碰到轮胎 -> 车道转 90° 再扫一遍
LANE_PLAN = "long_axis"         # "long_axis"：从起始角出发、车道沿长边（转向少）；"first_wall"：车道平行第一面墙
# 捕获 / 推送
CAPTURE_STOP_SEARCH = False     # True：捕获后色标未知 -> 带着轮胎沿墙找色标。False（默认，50 seeds 更好：39 vs 34 交付）：
                                # 轮胎原地放下，空推板沿墙找色标，再回来直推。两种都是"捕获即停止搜索"。
CARRY_ARC_SPEED = 40.0          # 推送中的紧弧线：40 mm/s @ 35 deg/s，R ≈ 65 mm（仿真：R 49 会掉）
CARRY_ARC_REL_DEG = 25.0        # 目标方位偏差大于这个就走紧弧线，否则纯追踪
CARRY_FENCE_MM = 25.0           # 推送围栏：轮胎中心离白线内沿至少这么远（推板前缘可以越线）
CARRY_WALL_OFFSET_MM = 55.0     # 带着轮胎沿墙找色标时车体中心离线的距离
CARRY_CORNER_ROOM_MM = 25.0     # 带轮胎沿墙到角落：轮胎围栏余量剩这么多就紧弧线转 90°
GRID_SEAT_SPEED = 30.0          # 触碰后慢速前进确认坐稳（围栏内）
NEAR_WALL_MM = 120.0            # 捕获点离墙这么近：先紧弧线把推送方向转向场内，再走
LOSS_SPIRAL = True              # 推送中丢失：倒车 + 绕丢失点做小螺旋找回，再继续
SPIRAL_R0_MM = 60.0
SPIRAL_STEP_MM = 25.0           # 每 90° 半径增加这么多（每圈 100 mm < 捕获宽度 110 mm）
SPIRAL_LEGS = 10
# 日志（tools 侧的画图工具读这些行，格式见 docs/log-format.md）
GRID_LOG = True
SHOW_MINIMAP = False            # Grid mission state and arena on the EV3 screen
BEEP_EVENTS = False             # Grid mission event tones
POSE_LOG_MS = 200
GRID_CELL_MM = 50
GRID_SEAT_MM = 25.0             # 触碰后再直推这么多：让轮胎真正顶到挡板（仿真：只推 12 mm 时偏心轮胎没坐进去，一转弯就滑出）
GRID_ALIGNED_PUSH = True        # 交付 = 放下轮胎 -> 绕到"轮胎->目标"连线后方 -> 直线推（不带着轮胎转弯）
GRID_STAGE_MM = 150.0           # 直推前车体中心在轮胎后方 OBJ_LEAD + 这么远处站好
GRID_STAGE_WALL_MM = 70.0       # 站位点离墙至少这么远，否则这条推送线不可行
GRID_MISS_MM = 90.0             # 走过轮胎估计位置这么远还没碰到 = 没推到
GRID_RELEASE_BACK_MM = 130.0    # 放下轮胎后倒车（原地转时推板角半径 154 mm 不扫到轮胎）
GRID_AVOID_MM = 140.0           # 去站位点的直线离轮胎这么近就绕一个点
GRID_DETOUR_MM = 220.0
GRID_LOC_OFFSET_MM = 230.0      # 定位时沿墙走的车体中心离墙距离。165 时车身侧面（62 mm）会擦到 40..100 mm 的靠边轮胎并把它带出线
                                # （round 3 分析：14 次定位/对线推出里 7 次是车身侧面拖带，触碰从未按下）；230 -> 推出 33 -> 27
GRID_LOC_WALLS = 4              # 定位时对线的墙数：4 = 先量完四面墙；2 = 只量起始角两面墙（另两面用先验 + 车道末端学习）。
                                # 50 seeds：4 -> 28 交付 / 32 推出 / 3 出界；2 -> 19 / 17 / 1（色标找不到 36 次，待查）
GRID_LOC_SIDESTEP_MM = 130.0   # 定位途中碰到轮胎：放下，换一条离墙更远的线再走
GRID_SCAN_OFFSET_MM = 42.0      # 空推板找色标时车体中心离线距离：靠墙光斑在线内 10 mm（纸在场内部分最浅 ~18 mm 也能看见）
GRID_TARGET_SLACK_MM = 18.0     # 交付目标深度 = (纸内沿深度 + 这个) / 2：轮胎卡在臂上时比 OBJ_LEAD 靠前约 18 mm（仿真）
GRID_LEARN_TURN_SCALE = True    # 无陀螺：用相邻两次对线之间的转角误差在线修正转角比例（轮距误差）
GRID_TURN_SCALE_GAIN = 0.2     # 小增益：实机原地转有随机打滑，0.6 会追噪声（50 seeds：0.6 -> 22 交付，0.2 -> 30，0.1 -> 27）
GRID_SQUARE_SIDE_MM = 160.0    # 车道末端对线只在离侧墙 >= 这么远的车道上做（角落区不做：对线爬行时推板越线 ~76 mm）
GRID_HUG = False                # 靠墙车道慢慢贴近墙直到靠墙光斑见线 -> 横向位置归零。50 seeds：开 30 交付 / 7 整车出界，
                                # 关 35 / 3（再配 GRID_SQUARE_EVERY = 3：39 / 4）-> 默认关
GRID_HUG_RATE = 0.1             # 每走 1 mm 想要的离墙距离减少这么多（300 mm 减 30 mm）
GRID_HUG_MIN_MM = 10.0          # 估计的车体中心离线最近这么多：估计准确时光斑在线外 22 mm，必然见线并归零；
                                # 估计偏远 38 mm（仿真 1% 打滑实测）时 30 mm 下限会让光斑永远碰不到线
GRID_EDGE_ENTRY_MM = 150.0     # 靠墙车道的横移最多到离墙这么远，剩下的由车道横向控制斜着切进去（推板在前）
GRID_EDGE_CT_MAX_DEG = 20.0     # 斜切进靠墙车道的最大角度
GRID_SIDE_TOL_MM = 90.0        # 车道中光斑见线：离侧墙估计这么近（且前方墙 > 200 mm）就当侧墙接触，横向位置归零
GRID_SLIDE_END_MM = 130.0      # 沿墙滑动轮胎时，轮胎离两端墙至少这么远
GRID_SQUARE_EVERY = 3          # 每几条车道末端对线一次。对线爬行时推板越线 ~76 mm（可能把卡在臂尖的轮胎推出线），
                                # 但无陀螺时它限制航向漂移、给转角比例学习提供数据。50 seeds（含 1% 原地转打滑）：
                                # 每条 30 交付 / 28 推出 / 7 整车出界，每 3 条 37 / 20 / 6 -> 默认 3（角落区不做）
GRID_SIDE_RUN_MM = 80.0        # 侧墙接触时光斑在线上最多走这么远；更久 = 线在前方，急停
GRID_REAR_PARALLEL_MM = 25.0   # 倒车时与车身近平行的墙：车体中心至少留在线内这么多（倒车没有传感器看线）
GRID_EMERGENCY_FIX_MM = 150.0  # 急停（光斑意外见线）后对线：允许的里程计位置修正上限
GRID_REV_MAX_MM = 150.0        # 倒车横移的最大距离（更长的横移一律车头在前，光斑看线）
GRID_LOC_SPEED = 60.0           # 定位横穿（墙位置未知，无法按距离减速）的速度
GRID_UNKNOWN_WALL_MM = 0.0      # 只来自先验的墙：围栏多留这么多
GRID_SLOW_ZONE_MM = 0.001       # 离围栏最后这么远内减速（150 时 50 seeds 28 vs 27 交付，但与触碰中断一起使 8 次合约测试降到 2/8 -> 默认关）
GRID_SLOW_SPEED = 30.0          # 减速到这个速度（mm/s）
GRID_TOUCH_INTERRUPT = True     # 定位/车道/换道/原地转/对线中触碰一确认：立即刹车，转入捕获/交付
GRID_LOG_QUEUE = 64             # 遥测行队列上限（满了丢最旧的，结束时打印 LOGDROP n）
GRID_PUSH_PRESSED_FRAC = 0.8    # 最后一推：首次接触后至少这么多周期触碰按着，否则 DELIVERY_UNCONFIRMED
GRID_ALONG_TOL_MM = 30.0        # 最后一推结束：轮胎估计沿墙偏离纸中心的容许（实际用 max(这个, 纸宽/2 - 25)）
GRID_CONFIRM_TOL_MM = 25.0      # 放下后慢慢回推：触碰应在轮胎估计位置 ± 这么多处再次按下（否则未确认）
GRID_SQUARE_OVERHANG_MM = 85.0 # 对线爬行：推板前角最多越过估计的白线内沿这么多（光斑在推板尖后 76 mm）
GRID_ROT_OVERHANG_KNOWN_MM = 80.0 # 唯一的轮胎停在已知位置（> 300 mm 远）时，原地转允许推板越线这么多
GRID_LOOKAHEAD_MM = 40.0        # 车道中每周期检查"下一段运动"后的车身位置（轮子 / 推板角 / 携带的轮胎）
GRID_WHEEL_Y_MM = 52.0          # 轮子触地点横向（与仿真 wheel_y 一致；实机按轮距的一半）
GRID_WHEEL_OVER_MM = 15.0       # 任何一个轮子最多越过白线内沿这么多（压线可以，出线不行）
GRID_PLOW_SIDE_OVER_MM = 40.0   # 推板角在当前越线量之外最多再越过这么多
GRID_TURN_CAL = False           # 定位时在第一面墙：退后、原地转 360°、再对线 -> 直接测出转角比例（无陀螺）
GRID_TURN_CAL_BACK_MM = 110.0   # 转 360° 前倒车这么多（推板角半径 154 mm，光斑在线上时车心离线 ~67 mm）
GRID_LOC_TURN_SCALE_GAIN = 0.8 # 定位阶段的对线（每次只隔一次已知的 90/180° 转向）学习转角比例的增益
GRID_REANCHOR_ROTATE = True    # 对线测出的航向误差同时用来把本段直行的位移绕起点转回去（横向位置也重新锚定）
GRID_LOC_SQUARE_MAX_DEG = 35.0 # 定位阶段对线可接受的航向修正上限（10% 转角误差下一次 90° 转向就差 9-10°）

GRID_MARKER_FIRST = False      # Search for paper before seating the tyre in full grid mode.

GRID_TURN_RETREAT_MM = 120.0    # Total retreat while seeking clearance for one localized turn.
GRID_BLIND_RETREAT_MM = 160.0   # Net reverse travel allowed without a new line anchor, mm.
# 90°/s 基线为 0°、13° CCW、15° CCW。0.65° 补偿仅将实偏 15→12°（编码器 +9.8°），关闭。
# Use the same zero compensation in the classroom fallback.
TURN_BIAS_DEG = 0.0
TURN_BIAS_DIR = "ccw"
GRID_REPLAN_BLOCKED_LANES = False     # Trial: retry from a line and keep searching for the paper.
GRID_FORWARD_TURN_CLEARANCE = False  # Try a sensor-guarded forward step before a blocked turn.
GRID_INBOARD_LANE_ENTRY = False      # Retry a blocked lateral entry from an inset waypoint.


LAB_PROFILE = "lab1203"

if LAB_PROFILE == "lab1203":
    SENSE_MODE = "rgb"
    GRID_REPLAN_BLOCKED_LANES = True
    GRID_PASSES = 4
    TURN_RATE = 90
    TURN_ACCEL = 200
elif LAB_PROFILE != "legacy":
    raise ValueError("Unknown LAB_PROFILE")


def turn_bias_compensation():
    """Signed yaw offset in DriveBase coordinates, where clockwise is positive."""
    if TURN_BIAS_DIR not in ("cw", "ccw") or TURN_BIAS_DEG < 0:
        raise ValueError("Set TURN_BIAS_DIR to cw or ccw and TURN_BIAS_DEG to a magnitude")
    if LAB_PROFILE != "lab1203":
        return 0.0
    return TURN_BIAS_DEG if TURN_BIAS_DIR == "cw" else -TURN_BIAS_DEG


# Derived from the profile and the two settings above.
GRID_TURN_BIAS_COMPENSATION_DEG = turn_bias_compensation()

# ---- Motion verification (2026-12-02 review fixes; not lab-measured) ----
TURN_VERIFY_TOL_DEG = 4.0      # rotate(): encoder angle must reach the command within this
TURN_FAIL_LIMIT = 3            # this many failed turns in one mission -> abort (braked)
SETTLE_MIN_PROGRESS = 1.0      # _settle(): mm + raw deg per STALL_MS window below this = no progress
ARM_REFUSED_HOLD_MS = 30000    # mission.py: keep the "ARM REFUSED" reasons on screen this long
GRID_RETRY_APPROACH_TOL_MM = 10.0  # blocked-lane re-anchor: approach counts as complete within this
GRID_RETRY_WALL_TOL_MM = 60.0      # ... or a spot's line must lie this close to the intended wall
BACKOFF_TOL_MM = 3.0          # rotate(): white-line backoff must reach the required distance within this

# ---- Calibration revision (re-review #3, 2026-12-02) ----
# Bump HARDWARE_REV whenever the colour sensors are re-mounted or the chassis changes.
# calibrate.py / calibrate_marker.py print RGB_CAL_REV / RIGHT_RGB_CAL_REV = HARDWARE_REV
# next to the values to paste; mission.py arms only when both equal HARDWARE_REV.
HARDWARE_REV = "v3-2026-11-17"
RGB_CAL_REV = "v3-2026-11-17"
RIGHT_RGB_CAL_REV = "v3-2026-11-17"
