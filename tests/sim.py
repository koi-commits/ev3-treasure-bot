"""
sim.py — 轻量 2D 场地仿真，驱动 tests/mock/pybricks。

这是**逻辑验证工具**，不是物理仿真：
  * 差速车运动学 + 加速度限幅（模拟"见白时车还在往前冲"）
  * 颜色传感器光斑 = 车头前 sensor_offset 处一个小圆的平均值 + 高斯噪声
  * 物体被 V 形推板"捕获"后随车移动，并给电机负载加一个常量
  * 里程计误差：轮径/轮距设错时，DriveBase 报告的距离/角度与真实运动按比例不同

坐标：mm，场地内部 [0, W] x [0, H]；theta 为数学约定（逆时针，弧度）。
DriveBase 约定：turn_rate / angle 正 = 顺时针（右转）。
"""

import math
import random

try:
    import config as _cfg          # src/ 在路径上（harness / MICROPYPATH）
except ImportError:                # CPython 直接 import sim 时补上 src/
    import os as _os
    import sys as _sys
    _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), "..", "src"))
    import config as _cfg



def _hypot(a, b):                       # MicroPython 没有 math.hypot
    return math.sqrt(a * a + b * b)

try:
    _Random = random.Random
except AttributeError:      # MicroPython：没有 Random 类，用模块级函数做一个够用的替身
    class _Random:
        def __init__(self, seed=0):
            random.seed(seed)

        def random(self):
            return random.random()

        def uniform(self, a, b):
            return a + (b - a) * random.random()

        def choice(self, seq):
            return seq[int(random.random() * len(seq))]

        def gauss(self, mu, sd):
            return mu + (sum(random.random() for _ in range(4)) - 2.0) * sd * 1.7


class _Holder:
    sim = None


SIM_HOLDER = _Holder()


class Done:
    """立即完成的 awaitable。"""

    def __await__(self):
        return None
        yield  # noqa: unreachable — makes this a generator

    __iter__ = __await__   # MicroPython 的 await 走迭代器协议


class Value:
    """读传感器：可选读数耗时（模拟模式切换代价）。"""

    def __init__(self, fn):
        self.fn = fn

    def __await__(self):
        cost = SIM_HOLDER.sim.read_cost_ms
        if cost and not SIM_HOLDER.sim.free_read():   # pre-start (arming) reads take no sim time
            yield ("sleep", cost)
        return self.fn()

    __iter__ = __await__   # MicroPython 的 await 走迭代器协议


class Until:
    def __init__(self, pred):
        self.pred = pred

    def __await__(self):
        while not self.pred():
            yield ("sleep", 5)

    __iter__ = __await__   # MicroPython 的 await 走迭代器协议


# -------------------------------------------------------------------
# 表面
# -------------------------------------------------------------------
FLOOR = {"refl": 3.3, "rgb": (5, 5, 5)}
WHITE = {"refl": 33.2, "rgb": (24, 23, 22)}
RED_MARK = {"refl": 22.6, "rgb": (20, 7, 6)}       # Synthetic, above the floor/line midpoint.
PRINTED_RED_MARK = dict(RED_MARK, white_one=True)
BLUE_MARK = {"refl": 12.0, "rgb": (5, 8, 16)}
RIGHT_REFLECTION = (4.3, 78.5)
LAB_TURN_BIAS_DEG = 1.35  # Historical 12-01 fixture, clockwise.
LAB1203_TURN_BIAS_MAX_DEG = 0.75  # 12-03 sensitivity model, counterclockwise.


# 12-03 calibrated RGB endpoints. White ink and outside wood use the tape
# endpoint as a proxy until separate samples from those surfaces are available.
LAB1203_LEFT_SIGNATURES = {
    "floor": {"mean": (1.6, 3.0, 8.4, 4.3, 12.1, 23.0), "tol": (2.8, 2.1, 2.5, 2.3, 17.9, 10.6)},
    "white": {"mean": (129.2, 144.4, 151.5, 141.7, 30.4, 34.0), "tol": (2.2, 3.0, 2.5, 2.3, 4.0, 4.0)},
    "finish": {"mean": (108.0, 7.5, 9.0, 41.5, 86.8, 6.0), "tol": (6.9, 2.2, 2.0, 2.9, 4.0, 4.0)},
}
LAB1203_RIGHT_SIGNATURES = {
    "floor": {"mean": (7.1, 22.4, 4.2, 11.3, 21.0, 66.6), "tol": (3.1, 2.4, 2.8, 2.2, 6.0, 9.3)},
    "white": {"mean": (425.9, 507.3, 237.4, 390.2, 36.4, 43.3), "tol": (12.4, 12.7, 4.7, 9.7, 4.0, 4.0)},
    "finish": {"mean": (127.4, 40.0, 11.4, 59.6, 71.2, 22.4), "tol": (37.0, 5.2, 2.8, 14.5, 4.0, 4.0)},
}

LAB1203_RGB_CALIBRATION = dict(
    SIGNATURES=LAB1203_LEFT_SIGNATURES, RIGHT_SIGNATURES=LAB1203_RIGHT_SIGNATURES,
    RGB_EDGE_BRIGHT=72.8, RIGHT_RGB_EDGE_BRIGHT=197.8,
)
LAB_RGB = {
    name: (LAB1203_LEFT_SIGNATURES[name]["mean"][:3], LAB1203_RIGHT_SIGNATURES[name]["mean"][:3])
    for name in ("floor", "white", "finish")
}


def effective_turn_axle(rate):
    fraction = max(0.0, min(1.0, (abs(rate) - 90.0) / 50.0))
    return 103.7 - fraction * 8.0


class SimTimeout(Exception):
    pass


# 车体几何（车体坐标：x 向前，y 向左，原点 = 两轮轴线中点）。全部是假设值，实机量出后改这里。
#
# v3（2026-11-17 换官方 Robot Educator 底盘）：几何改为 CB 基准
# （CB = 两轮轴线中点到前横梁的前向距离 = 27 mm，实测推板最前端 143 mm）：
#   V 形臂 (CB+16, ±8) -> (CB+80, ±56)；侧墙 y=±56，x ∈ [CB+16, CB+116]；
#   触碰挡板 x = CB+38（横跨 y=±25 的一小段，物体坐进推板时压在它上面）。
# 光斑（2026-11-24 两个朝下传感器）：左 (67, +32)、右 (67, -32)，默认值直接取 src/config.py。
# 旧的 apex/plow_depth/plow_half 模型保留（v3=False 时才用），用于对拍历史结果。
GEOM = dict(
    body_front=45.0, body_back=-80.0, body_half=62.0, wheel_y=52.0,
    plow=True,
    v3=True,
    cb=27.0,            # 结构参考面前向距离（前横梁）measured 2026-11-17
    v_near=16.0,        # V 形臂近端 = cb + 16 = 43
    v_far=80.0,         # V 形臂远端 = cb + 80 = 107
    v_apex_y=8.0,       # V 形臂近端半宽
    v_tip_y=float(_cfg.PLOW_TIP_HALF_MM),       # V 形臂远端半宽 = 侧墙中心线（config：56）
    wall_far=116.0,     # Original plow fixture, 143 mm from axle.
    bumper_x=38.0,      # 触碰挡板 = cb + 38 = 65（+ r 33.5 = 98.5 ≈ OBJ_LEAD 100）
    bumper_half=25.0,   # 触碰挡板半宽
    apex=70.0,          # 旧模型：V 形推板顶点（口袋最深处）
    plow_depth=80.0,    # 旧模型：顶点到臂尖的前向长度
    plow_half=65.0,     # 旧模型：臂尖半宽
    side_plates=True,   # 车身侧面延长板：封住"臂外侧 + 车头"形成的凹角
)


# Real-robot measurements (lab, 2026-12-01). src/config.py is owned by the lab branch, so
# these live here and the reports apply them as config overrides + a sim geometry override.
# Seated tyre centre 120 mm ahead of the axle (touch pressed), plow front 150 mm: the seated
# tyre protrudes ~3.5 mm past the plow tips.
LAB_ARENA = (1100, 730)
LAB_GEOMETRY = dict(OBJ_LEAD_MM=120.0, PLOW_FRONT_MM=150.0)


def lab_geom(obj_lead=LAB_GEOMETRY["OBJ_LEAD_MM"], plow_front=LAB_GEOMETRY["PLOW_FRONT_MM"],
             tire_r=float(_cfg.TIRE_RADIUS_MM)):
    """GEOM overrides for a measured plow: bumper so that the seated tyre centre is at
    obj_lead (cb + bumper_x + r), side walls ending at plow_front."""
    cb = GEOM["cb"]
    return dict(bumper_x=obj_lead - cb - tire_r, wall_far=plow_front - cb)


class Sim:
    def __init__(self, W=1200, H=900, band=40, outside="floor",
                 start=(600, 450, 0.0), sensor_offset=None, spot_r=4.0,
                 noise=0.15, markers=(), objects=(), obstacles=(),
                 accel=750.0, turn_accel=750.0, odo_dist_scale=1.0, odo_turn_scale=1.0,
                 read_cost_ms=1, buttons=(), seed=0, max_ms=400000,
                 geom=None, contact_mu=0.3, load_noise=2.5, coast_decel=900.0, brake_decel=2000.0,
                 legacy_objects=False, sensor_lat=None, battery_mv=7480,
                 battery_events=(), gyro_drift_dpm=1.0, gyro_noise=0.5,
                 touch_eps=1.0, odo_angle_noise=0.08, right_sensor=None, turn_slip_sd=0.0,
                 carry_walk_deg=0.0, lab_turns=False, turn_bias=None, right_gain=True, lab_touch=False, lab_rgb=False,
                 turn_model="legacy", touch_half_mm=None, touch_slip_prob=0.5,
                 touch_release_prob=1.0, touch_oblique=False):
        self.W, self.H, self.band = W, H, band
        self.lab_rgb = lab_rgb
        self.outside = FLOOR if outside == "floor" and not lab_rgb else WHITE
        self.x, self.y, self.th = start
        # 左光斑（巡线用）：前向 sensor_offset、横向 sensor_lat（mm，正 = 车左侧）
        self.sensor_offset = float(_cfg.SENSOR_OFFSET_MM if sensor_offset is None else sensor_offset)
        self.sensor_lat = float(_cfg.SENSOR_LATERAL_MM if sensor_lat is None else sensor_lat)
        # 右光斑：(前向, 横向) 或 None（没有右传感器）。默认取 config。
        if right_sensor is None:
            right_sensor = (float(_cfg.SENSOR_RIGHT_OFFSET_MM), float(_cfg.SENSOR_RIGHT_LATERAL_MM))
        self.right_sensor = right_sensor or None
        self.spot_r = spot_r
        self.noise = noise
        self.markers = list(markers)        # (x0, y0, x1, y1, surface)
        # 物体：{"x","y","r","load"(推动时两电机合计负载 mNm), 可选 "immovable"}
        self.lab_touch = lab_touch
        self._touch_rng = _Random(seed + 1203) if lab_touch else None
        self._release_rng = _Random(seed + 2412) if lab_touch and 0 < touch_release_prob < 1 else None
        self.touch_half_mm = 20 if touch_half_mm is None else touch_half_mm
        self.touch_slip_prob = touch_slip_prob
        self.touch_release_prob = touch_release_prob
        self.touch_oblique = touch_oblique
        self.objects = [dict(o) for o in objects]
        for o in self.objects:
            o.setdefault("out", False)
            o.setdefault("pushed_ms", 0.0)
        self.obstacles = list(obstacles)    # (x0, y0, x1, y1)
        self.accel, self.turn_accel = accel, turn_accel
        self.ds, self.ts = odo_dist_scale, odo_turn_scale
        self.read_cost_ms = read_cost_ms
        self.button_events = list(buttons)  # (t_from, t_to, Button)
        self.battery_initial_mv = battery_mv
        self.battery_events = sorted(battery_events)  # (t_from_ms, voltage_mv)
        self.rng = _Random(seed)
        self.max_ms = max_ms

        self.t = 0.0
        self.v = 0.0        # 实际线速度 mm/s
        self.w = 0.0        # 实际角速度 deg/s（顺时针为正）
        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.man = None     # 定距/定角动作
        self.dist_acc = 0.0
        self.ang_acc = 0.0
        self.stalled = False
        self.block_ms = 0.0
        self.light = None
        self.beeps = []
        self.demo_frames = []
        self.demo_lines = 0
        self.demo_frame_cost_ms = 0
        self.demo_io_ms = 0
        self.screen = []
        self.sensor_trace = []      # (t, sx, sy, surface_name)
        self.max_out = 0.0          # 传感器越出场地内部的最大距离（mm）
        self.max_out_center = 0.0   # 车体中心越出的最大距离
        self.reads = 0
        g = dict(GEOM)
        g.update(geom or {})
        self.g = g
        self.contact_mu = contact_mu
        self.load_noise = load_noise
        self.coast_decel, self.brake_decel = coast_decel, brake_decel
        self.legacy_objects = legacy_objects
        self.stop_mode = None
        self.acc_v = 0.0
        self.load_drift = [0.0, 0.0]
        self.push_load = 0.0
        self.wheel_max_out = 0.0    # 轮子触地点越过白边内沿的最大距离
        self.robot_out = False      # Both wheel centres outside at the SAME instant.
        self.object_out = False     # 有物体中心越过白边外沿（推出场地）
        # 陀螺仪：角度 = 真实航向积分 + 漂移（deg/min，恒定速率）+ 每次读数的白噪声
        self.gyro_drift_dpm = gyro_drift_dpm
        self.gyro_noise = gyro_noise
        self.gyro_deg = 0.0
        # 编码器航向读数噪声（deg sd，每次读 drive.angle()）。EV3 编码器 1° 轮转分辨率
        # ≈ 0.27° 航向（56 mm 轮、104 mm 轮距），均匀量化误差 sd ≈ 0.08°。
        # 不能设 0：完全精确的航向让 hold_heading 一点都不抖，偏心的轮胎就坐不进推板
        # （2026-11-24 实测：40 seeds 场内 0.0 -> 4/40，0.08 -> 16/40，陀螺默认 -> 19/40）。
        self.odo_angle_noise = odo_angle_noise
        # 只在开启时才建：MicroPython 的 _Random 替身会重设全局随机序列
        self._odo_rng = _Random(seed * 7919 + 101) if odo_angle_noise else None
        # 原地转打滑（无陀螺时航向漂移的主要来源）：每次 drive.turn() 抽一个比例误差
        # N(0, turn_slip_sd)，真实转角 = 编码器转角 × (1 + 误差)。默认 0（旧测试不变）。
        self.turn_slip_sd = turn_slip_sd
        self.turn_slip = 0.0
        self.lab_turns = lab_turns
        if turn_bias is None and lab_turns and turn_model == "lab1203":
            # Draw a fixed bias for the run without shifting its slip/colour streams.
            turn_bias = -_Random(seed + 120300).uniform(0, LAB1203_TURN_BIAS_MAX_DEG)
        self.turn_bias = (LAB_TURN_BIAS_DEG if lab_turns else 0.0) if turn_bias is None else turn_bias
        self.right_gain = right_gain
        self.inplace_accel = turn_accel
        # 推着轮胎时的额外打滑：触碰按着时航向随机游走，每 100 mm 行程 sd carry_walk_deg（默认 0）。
        self.carry_walk_deg = carry_walk_deg
        self._slip_rng = _Random(seed * 104729 + 7) if (turn_slip_sd or carry_walk_deg) else None
        # 触碰挡板：由 step() 每步更新（mock 的 TouchSensor.pressed() 读这个属性）
        self.touch_pressed = False
        self.touch_eps = touch_eps
        # 可选采样钩子，供学习数据收集使用。默认关闭，既有测试/脚本行为不变。
        # 签名 hook(sim)；采集器不得改写运动/接触状态。
        self.step_hook = None
        # Fault injection (tests only): (t_from_ms, t_to_ms) windows in which
        # in-place turns / reverse motion are jammed (no motion, motors stalled).
        self.jam_turns = None
        self.jam_reverse = None
        self.touch_forced = None        # (t_from, t_to): touch reads pressed
        self.right_unplug_at = None     # from this time S4 reads raise OSError
        # harness sets this for mission.py: sensor reads before drive.reset() (the
        # arming checks) take no sim time and no noise, so they do not shift the
        # noise stream of every pinned trajectory. cmd_reset() ends it.
        self.free_reads_until_reset = False
        self.reset_done = False
        SIM_HOLDER.sim = self

    # ---------------------------------------------------------- surface
    def surface_at(self, px, py):
        for (x0, y0, x1, y1, surf) in self.markers:
            if x0 <= px <= x1 and y0 <= py <= y1:
                if surf.get("white_one"):
                    # Model the centered white stem, flag and foot. Print
                    # dimensions are an assumption within the measured square.
                    x = px - (x0 + x1) / 2
                    y = py - (y0 + y1) / 2
                    if ((-3 <= x <= 3 and -22 <= y <= 22)
                            or (-10 <= x <= 3 and 15 <= y <= 22)
                            or (-10 <= x <= 10 and -22 <= y <= -16)):
                        return WHITE
                return surf
        inside = 0 <= px <= self.W and 0 <= py <= self.H
        if inside:
            return FLOOR
        b = self.band
        if -b <= px <= self.W + b and -b <= py <= self.H + b:
            return WHITE
        return self.outside

    def sensor_pos(self, which=0):
        """which = 0 左光斑，1 右光斑。"""
        f, lat = (self.sensor_offset, self.sensor_lat) if which == 0 else self.right_sensor
        c, s = math.cos(self.th), math.sin(self.th)
        return (self.x + f * c - lat * s,
                self.y + f * s + lat * c)

    def _spot(self, which=0):
        sx, sy = self.sensor_pos(which)
        r = self.spot_r
        pts = ((0, 0), (r, 0), (-r, 0), (0, r), (0, -r))
        refl = 0.0
        rgb = [0.0, 0.0, 0.0]
        for dx, dy in pts:
            s = self.surface_at(sx + dx, sy + dy)
            refl += s["refl"]
            channels = s["rgb"]
            if self.lab_rgb:
                if s is FLOOR:
                    channels = LAB_RGB["floor"][which]
                elif s is WHITE:
                    channels = LAB_RGB["white"][which]
                elif s is PRINTED_RED_MARK or s is RED_MARK:
                    channels = LAB_RGB["finish"][which]
            for i in range(3):
                rgb[i] += channels[i]
        n = len(pts)
        refl /= n
        if which == 1 and self.right_gain:
            black, white = RIGHT_REFLECTION
            refl = black + (refl - FLOOR["refl"]) * (white - black) / (WHITE["refl"] - FLOOR["refl"])
        return refl, [c / n for c in rgb]

    def free_read(self):
        return self.t == 0 or (self.free_reads_until_reset and not self.reset_done)

    def read_sensor(self, kind, which=0):
        self.reads += 1
        if which == 1 and self.right_sensor is None:
            raise OSError("no right color sensor in this sim")
        if which == 1 and self.right_unplug_at is not None and self.t >= self.right_unplug_at:
            raise OSError("S4 unplugged (fault injection)")
        refl, rgb = self._spot(which)
        g = self.rng.gauss
        if self.free_read():
            # Pre-start reads (mission.py arming check) are noise-free so they do
            # not shift the noise stream of every pinned trajectory.
            g = lambda mu, sd: mu
        if kind == "reflection":
            return max(0.0, round(refl + g(0, self.noise), 1))
        if kind == "rgb":
            return tuple(max(0, int(round(c + g(0, self.noise * 3)))) for c in rgb)
        from pybricks.parameters import Color
        if kind == "hsv":
            return Color(h=0, s=10.0, v=sum(rgb) / 3.0)
        if kind == "color":
            return Color.NONE
        raise NotImplementedError(kind)

    # ---------------------------------------------------------- commands
    def cmd_drive(self, v, w, turn_accel=None):
        self.man = None
        self.stop_mode = None
        self.cmd_v, self.cmd_w = float(v), float(w)
        self.inplace_accel = self.turn_accel if turn_accel is None else turn_accel

    def cmd_stop(self, mode="coast"):
        """Pybricks: stop()=滑行(coast)，brake()=被动制动，hold()=主动保持。都不是瞬间停。"""
        self.man = None
        self.cmd_v = self.cmd_w = 0.0
        self.stop_mode = mode

    def cmd_straight(self, mm, speed):
        self.stop_mode = None
        self.man = {"kind": "d", "start": self.dist_acc, "target": mm, "speed": abs(speed)}

    def cmd_turn(self, deg, rate, turn_accel=None):
        slip = self._slip_rng.gauss(0, self.turn_slip_sd) if self.turn_slip_sd else 0.0
        if self.lab_turns:
            slip += 103.7 / effective_turn_axle(rate) - 1.0
        if self.turn_bias and abs(deg) >= abs(self.turn_bias):
            # Spread the systematic bias over the encoder span so
            # interrupted turns accumulate the fraction actually driven.
            slip += self.turn_bias * self.ts / deg
        self.turn_slip = slip
        self.inplace_accel = self.turn_accel if turn_accel is None else turn_accel
        self.stop_mode = None
        self.man = {"kind": "a", "start": self.ang_acc, "target": deg, "speed": abs(rate)}

    def maneuver_done(self):
        return self.man is None

    def cmd_reset(self, d=0, a=0):
        self.reset_done = True
        self.cmd_stop("hold")
        self.v = self.w = 0.0
        self.dist_acc, self.ang_acc = d / self.ds, a / self.ts

    def odo_distance(self):
        return int(self.dist_acc * self.ds)

    def odo_angle(self):
        a = self.ang_acc * self.ts
        if self.odo_angle_noise:
            a += self._odo_rng.gauss(0, self.odo_angle_noise)
        return a

    def motor_angle(self, side):
        return 0

    def motor_load(self, side):
        """单个电机负载估计（mNm）：摩擦 + 速度项 + 加速度项 + 漂移 + 白噪声 + 推物体 + 堵转。"""
        i = 0 if side == "L" else 1
        base = 18.0 + abs(self.v) * 0.04 + abs(self.w) * 0.03 + abs(self.acc_v) * 0.03
        extra = self.push_load / 2.0
        if self.stalled:
            extra += 150
        return base + extra + self.load_drift[i] + self.rng.gauss(0, self.load_noise)

    def buttons_pressed(self):
        """button_events: (t0, t1, Button) 或 (t0, t1, Button, (x, y, th))。
        带位姿的事件在按下时把车"搬"到该位置（模拟操作员把车放到某个表面上）。"""
        out = set()
        for ev in self.button_events:
            t0, t1, b = ev[0], ev[1], ev[2]
            if t0 <= self.t <= t1:
                out.add(b)
                if len(ev) > 3 and not getattr(self, "_moved_" + str(id(ev)), False):
                    self.x, self.y, self.th = ev[3]
                    setattr(self, "_moved_" + str(id(ev)), True)
        return out

    def battery_voltage(self):
        value = self.battery_initial_mv
        for t_from, voltage_mv in self.battery_events:
            if self.t < t_from:
                break
            value = voltage_mv
        return value

    # ---------------------------------------------------------- gyro / touch
    def gyro_raw(self):
        """陀螺仪角度（不含读数噪声），用于 reset 记账。"""
        return self.gyro_deg

    def gyro_angle(self):
        """陀螺仪角度（deg，正 = 顺时针/右转，与 DriveBase 符号一致）。"""
        return self.gyro_deg + self.rng.gauss(0, self.gyro_noise)

    def gyro_rate(self):
        """角速度（deg/s）——实机 GyroSensor.speed() 的对应量。"""
        return self.w + self.rng.gauss(0, self.gyro_noise)

    def reset_gyro(self, angle=0.0):
        self.gyro_deg = float(angle)

    def _lab_contact(self, o, pushed, dt_ms, x0, y0):
        """One physical encounter, independent of the electrical switch state."""
        g = self.g
        c, s = math.cos(self.th), math.sin(self.th)
        dx, dy = o["x"] - self.x, o["y"] - self.y
        f, lat = dx * c + dy * s, -dx * s + dy * c
        seat = g["cb"] + g["bumper_x"] + o["r"]
        if (f < seat - 25 or f > g["cb"] + g["wall_far"] + o["r"] + 5
                or abs(lat) > g["v_tip_y"] + o["r"] + 5):
            o.pop("contact", None)
            return
        contact = o.get("contact")
        if contact is None:
            if not pushed and abs(f - seat) > 12:
                return
            # Bearing at first impact. A glancing hit may still push the tyre.
            contact = dict(oblique=abs(lat) >= f * math.tan(math.radians(30)) - 0.01,
                           straight=0, turning=0, slipped=False,
                           releases=(self.touch_release_prob == 1 or
                                     (self._release_rng is not None and self._release_rng.random()
                                      < self.touch_release_prob)))
            o["contact"] = contact
        if self.touch_oblique and pushed and "oblique_until" not in contact:
            before_x, before_y = x0 - self.x, y0 - self.y
            before_f = before_x * c + before_y * s
            before_lat = -before_x * s + before_y * c
            # Model an arm-actuated contact at a 30-degree approach. Hold
            # the signal for several sensor ticks, without seating the tyre.
            if before_f > 0 and 28 <= math.degrees(math.atan2(abs(before_lat), before_f)) <= 35:
                contact["oblique_until"] = self.t + 200
        if contact["slipped"]:
            return
        if abs(self.cmd_w) > 12 or (self.man is not None and self.man["kind"] == "a"):
            previous = contact["turning"]
            contact["turning"] += dt_ms
            if previous < 470 <= contact["turning"] and self._touch_rng.random() < self.touch_slip_prob:
                # Approximate escape around the outside arm on a sustained turn.
                side = 1 if self.w > 0 else -1
                offset = side * (g["v_tip_y"] + o["r"] + 1) - lat
                o["x"] -= s * offset
                o["y"] += c * offset
                contact["slipped"] = True
        else:
            contact["turning"] = 0
            if self.v > 0 and abs(lat) < self.touch_half_mm and (pushed or abs(f - seat) < 1):
                contact["straight"] += dt_ms

    def _touch_update(self):
        """触碰挡板是否被物体压住（挡板 = 车体坐标 x = cb+38、|y| <= 25 的窄条，装在漏斗窄端）。

        V 形臂从 cb+16（窄，±8）张开到 cb+80（宽，±56）：物体被往前推时顺着收敛的臂
        滑到窄端，最终顶在挡板上 —— 挡板是"坐进推板"的物理证据。所以判定用座位区域：
        前向位置 f <= cb+38+r（接触面），横向 |l| <= 25+r。
        物体滑出侧壁或跑到开口前面 -> 不再压下 -> 判 lost。
        """
        g = self.g
        self.touch_pressed = False
        if not g.get("v3"):
            return
        c, s = math.cos(self.th), math.sin(self.th)
        cb = g["cb"]
        # 触碰开关装在漏斗窄端的挡板上（物理位置 x = cb+bumper_x）。轮胎只有真正"坐进"
        # 漏斗、顶到挡板上才会压住它：中心前向位置 ≈ cb+bumper_x+r，横向被两臂收进通口。
        # 不能用"整条 V 臂范围"当条件：那样从车道旁边 55 mm 擦过也会算压住，捕获立刻
        # 触发、随后转个弯物体就掉了（实测 carry sweep 每条车道都 lost 0）。
        for o in self.objects:
            if o["out"]:
                continue
            dx, dy = o["x"] - self.x, o["y"] - self.y
            f = dx * c + dy * s
            l = -dx * s + dy * c
            seat = g["cb"] + g["bumper_x"] + o["r"]   # 顶到挡板时的中心位置
            lo = seat - 12.0 - self.touch_eps
            hi = seat + 20.0 + self.touch_eps
            at_seat = lo <= f <= hi
            if self.lab_touch:
                contact = o.get("contact", {})
                if contact.get("slipped"):
                    continue
                if contact.get("oblique_until", -1) > self.t:
                    self.touch_pressed = True
                    return
                if abs(l) >= self.touch_half_mm or contact.get("oblique"):
                    continue
                age = contact.get("straight", 0)
                if contact.get("releases", False) and (420 <= age < 480 or age >= 1010):
                    continue
            elif abs(l) > g["bumper_half"] + o["r"] - 6.0:
                continue
            if at_seat:
                self.touch_pressed = True
                return

    # ---------------------------------------------------------- physics
    def _targets(self):
        if self.man is None:
            return self.cmd_v, self.cmd_w
        m = self.man
        if m["kind"] == "d":
            done = abs(self.dist_acc - m["start"]) * self.ds   # DriveBase 按编码器计量
            rem = abs(m["target"]) - done
            if rem <= 0.5:
                self.man = None
                self.v = 0.0
                return 0.0, 0.0
            sp = min(m["speed"], math.sqrt(2 * self.accel * rem) + 5)
            return math.copysign(sp, m["target"]), 0.0
        done = abs(self.ang_acc - m["start"]) * self.ts    # 轮距误差 -> 实际转角 = 指令 / ts
        rem = abs(m["target"]) - done
        if rem <= 0.3:
            self.man = None
            self.w = 0.0
            return 0.0, 0.0
        sp = min(m["speed"], math.sqrt(2 * self.inplace_accel * rem) + 3)
        return 0.0, math.copysign(sp, m["target"])

    def _blocked(self, nx, ny, nth):
        fx = nx + 90 * math.cos(nth)
        fy = ny + 90 * math.sin(nth)
        for (x0, y0, x1, y1) in self.obstacles:
            if x0 <= fx <= x1 and y0 <= fy <= y1:
                return True
        return False

    def step(self, dt_ms):
        dt = dt_ms / 1000.0
        tv, tw = self._targets()
        if self.stop_mode is not None:
            dec = {"coast": self.coast_decel, "brake": self.brake_decel}.get(self.stop_mode, self.accel)
            dv = dec * dt
            dw = dec * dt
        else:
            dv = self.accel * dt
            dw = self.inplace_accel * dt
        v0 = self.v
        self.v += max(-dv, min(dv, tv - self.v))
        self.w += max(-dw, min(dw, tw - self.w))
        self.acc_v = (self.v - v0) / dt

        slip = self.turn_slip if (self.man is not None and self.man["kind"] == "a") else 0.0
        nth = self.th - math.radians(self.w) * dt * (1.0 + slip)
        if self.carry_walk_deg and self.touch_pressed and self.v:
            step_mm = abs(self.v) * dt
            nth += math.radians(self._slip_rng.gauss(0, self.carry_walk_deg) * math.sqrt(step_mm / 100.0))
        nx = self.x + self.v * dt * math.cos(nth)
        ny = self.y + self.v * dt * math.sin(nth)
        jam = None
        if self.jam_turns and self.jam_turns[0] <= self.t <= self.jam_turns[1] and self.w and not self.v:
            jam = "turn"
        if self.jam_reverse and self.jam_reverse[0] <= self.t <= self.jam_reverse[1] and self.v < 0:
            jam = "reverse"
        if jam is not None:
            # The wheels cannot turn: no pose change and no encoder change.
            self.block_ms += dt_ms
            nx, ny, nth = self.x, self.y, self.th
            moved = 0.0
            self.w = 0.0 if jam == "turn" else self.w
            self.v = 0.0 if jam == "reverse" else self.v
        elif self.v > 0 and (self._blocked(nx, ny, nth) or self._immovable_contact(nx, ny, nth)):
            self.block_ms += dt_ms
            nx, ny = self.x, self.y
            moved = 0.0
        else:
            self.block_ms = 0.0
            moved = self.v * dt
        self.stalled = self.block_ms > 200
        ox, oy, oth = self.x, self.y, self.th
        self.x, self.y, self.th = nx, ny, nth
        self.dist_acc += moved
        self.ang_acc += self.w * dt
        self.gyro_deg += (self.w + self.gyro_drift_dpm / 60.0) * dt
        if self.legacy_objects:
            self._objects_legacy(moved)
        else:
            self._push_objects(ox, oy, oth, dt_ms)
        self._touch_update()
        for i in (0, 1):
            self.load_drift[i] += -0.01 * self.load_drift[i] + self.rng.gauss(0, 0.3)

        sx, sy = self.sensor_pos()
        self.max_out = max(self.max_out, self._outside_dist(sx, sy))
        if self.right_sensor is not None:
            sx, sy = self.sensor_pos(1)
            self.max_out = max(self.max_out, self._outside_dist(sx, sy))
        self.max_out_center = max(self.max_out_center, self._outside_dist(self.x, self.y))
        c, s_ = math.cos(self.th), math.sin(self.th)
        wy = self.g["wheel_y"]
        wheel_out = []
        for sgn in (-1, 1):
            wx, wyy = self.x - sgn * wy * s_, self.y + sgn * wy * c
            wheel_out.append(self._outside_dist(wx, wyy))
        self.wheel_max_out = max(self.wheel_max_out, max(wheel_out))
        self.robot_out = self.robot_out or min(wheel_out) > self.band
        self.t += dt_ms
        if self.step_hook is not None:
            self.step_hook(self)
        if self.t > self.max_ms:
            raise SimTimeout()

    def _outside_dist(self, px, py):
        dx = max(-px, 0, px - self.W)
        dy = max(-py, 0, py - self.H)
        return max(dx, dy)

    # ---------------------------------------------------------- 物体：准静态接触推动
    def segments_robot_frame(self):
        g = self.g
        segs = []
        fr, bk, bh = g["body_front"], g["body_back"], g["body_half"]
        segs += [((fr, -bh), (fr, bh)), ((bk, -bh), (bk, bh)), ((bk, bh), (fr, bh)), ((bk, -bh), (fr, -bh))]
        if g.get("v3"):
            cb = g["cb"]
            near, far = cb + g["v_near"], cb + g["v_far"]
            ay, ty = g["v_apex_y"], g["v_tip_y"]
            wall = cb + g["wall_far"]
            bx, bhh = cb + g["bumper_x"], g["bumper_half"]
            segs += [((near, ay), (far, ty)),        # 左 V 形臂（前宽后窄 -> 口袋）
                     ((near, -ay), (far, -ty)),      # 右 V 形臂
                     ((near, ty), (wall, ty)),       # 左侧墙
                     ((near, -ty), (wall, -ty)),     # 右侧墙
                     ((bx, -bhh), (bx, bhh))]        # 触碰挡板（窄条，物体坐进来时压上）
        elif g["plow"]:
            ax, dp, ph = g["apex"], g["plow_depth"], g["plow_half"]
            segs += [((ax, 0.0), (ax + dp, ph)), ((ax, 0.0), (ax + dp, -ph)),
                     ((fr, 0.0), (ax, 0.0))]      # 推板支架
            if g.get("side_plates", True) and ph >= bh:
                xs = ax + dp * bh / ph            # 臂到达车宽处的 x
                segs += [((fr, bh), (xs, bh)), ((fr, -bh), (xs, -bh))]
        return segs

    def _world_segments(self, x, y, th):
        c, s = math.cos(th), math.sin(th)
        out = []
        for (a, b) in self.segments_robot_frame():
            out.append(((x + a[0] * c - a[1] * s, y + a[0] * s + a[1] * c),
                        (x + b[0] * c - b[1] * s, y + b[0] * s + b[1] * c)))
        return out

    @staticmethod
    def _closest(p, a, b):
        ax, ay = a
        bx, by = b
        ex, ey = bx - ax, by - ay
        L2 = ex * ex + ey * ey
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * ex + (p[1] - ay) * ey) / L2))
        return ax + t * ex, ay + t * ey

    def _immovable_contact(self, nx, ny, nth):
        for o in self.objects:
            if not o.get("immovable"):
                continue
            for (a, b) in self._world_segments(nx, ny, nth):
                cx, cy = self._closest((o["x"], o["y"]), a, b)
                if (o["x"] - cx) ** 2 + (o["y"] - cy) ** 2 < o["r"] ** 2:
                    return True
        return False

    def _push_objects(self, ox, oy, oth, dt_ms):
        """车体/推板线段扫过物体时把物体沿接触法向推出（准静态、无惯性），
        再按接触摩擦系数带走一部分切向运动。物体自己不会动。"""
        self.push_load = 0.0
        segs = self._world_segments(self.x, self.y, self.th)
        for o in self.objects:
            if o["out"] or o.get("immovable"):
                continue
            x0, y0 = o["x"], o["y"]
            r = o["r"]
            for _ in range(30):
                hit = False
                for (a, b) in segs:
                    cx, cy = self._closest((o["x"], o["y"]), a, b)
                    dx, dy = o["x"] - cx, o["y"] - cy
                    d = _hypot(dx, dy)
                    if d >= r:
                        continue
                    hit = True
                    if d < 1e-6:
                        ex, ey = b[0] - a[0], b[1] - a[1]
                        L = _hypot(ex, ey) or 1.0
                        dx, dy, d = -ey / L, ex / L, 1.0
                        nxn, nyn = dx, dy
                        pen = r
                    else:
                        nxn, nyn = dx / d, dy / d
                        pen = r - d
                    o["x"] += nxn * pen
                    o["y"] += nyn * pen
                    # 切向摩擦：接触点随车体移动的切向分量带走一部分
                    if self.contact_mu > 0:
                        rx, ry = cx - self.x, cy - self.y
                        c0, s0 = math.cos(oth - self.th), math.sin(oth - self.th)
                        px_old = ox + (rx * c0 - ry * s0) * 1.0
                        py_old = oy + (rx * s0 + ry * c0) * 1.0
                        mvx, mvy = cx - px_old, cy - py_old
                        tx, ty = -nyn, nxn
                        tang = mvx * tx + mvy * ty
                        o["x"] += self.contact_mu * tang * tx
                        o["y"] += self.contact_mu * tang * ty
                if not hit:
                    break
            moved = _hypot(o["x"] - x0, o["y"] - y0)
            if self.lab_touch and self.g.get("v3"):
                self._lab_contact(o, moved > 0.02, dt_ms, x0, y0)
            if moved > 0.02:
                o["pushed_ms"] += dt_ms
                o.setdefault("first_push_t", self.t)
                self.push_load += o["load"]
            if self.in_pocket(o):
                o.setdefault("captured_t", self.t)
            if self._outside_dist(o["x"], o["y"]) > self.band:
                o["out"] = True
                o["out_t"] = self.t

    def in_pocket(self, o):
        """物体是否在 V 形推板口袋里（仅用于统计）。"""
        g = self.g
        if not g["plow"]:
            return False
        c, s = math.cos(self.th), math.sin(self.th)
        dx, dy = o["x"] - self.x, o["y"] - self.y
        f = dx * c + dy * s
        l = -dx * s + dy * c
        if g.get("v3"):
            # v3：口袋 = 两臂之间（cb+16 .. cb+112），横向在侧墙内
            cb = g["cb"]
            return cb + g["v_near"] <= f <= cb + g["wall_far"] and abs(l) <= g["v_tip_y"]
        k = (f - g["apex"]) / g["plow_depth"]
        return 0 < k <= 1.1 and abs(l) <= k * g["plow_half"] + 2

    # 旧模型（理想化：进口即吸附在顶点，只有倒车才脱落），保留用于对比
    PLOW_D = 95.0
    PLOW_HALF = 70.0

    def _objects_legacy(self, moved):
        c, s = math.cos(self.th), math.sin(self.th)
        self.push_load = 0.0
        for o in self.objects:
            if o.get("carried"):
                if self.v < -5:
                    o["carried"] = False
                    continue
                o["x"] = self.x + (self.PLOW_D - o["r"]) * c
                o["y"] = self.y + (self.PLOW_D - o["r"]) * s
                self.push_load += o["load"]
                continue
            dx, dy = o["x"] - self.x, o["y"] - self.y
            f = dx * c + dy * s
            l = -dx * s + dy * c
            if moved > 0 and 0 < f < self.PLOW_D + o["r"] and abs(l) < self.PLOW_HALF:
                o["carried"] = True
                o["captured_t"] = self.t

    def advance(self, ms):
        n = max(1, int(round(ms / 5.0)))
        for _ in range(n):
            self.step(ms / n)

    # ---------------------------------------------------------- scheduler
    def run(self, coro):
        try:
            while True:
                req = coro.send(None)
                if req is None:
                    self.advance(5)
                elif req[0] == "sleep":
                    self.advance(req[1])
                elif req[0] == "multitask":
                    self.run_with_presentation(*req[1])
                else:
                    raise RuntimeError(req)
        except StopIteration:
            pass
        finally:
            coro.close()


    def run_with_presentation(self, control, *presentation):
        """Sample independent UI tasks at controller yield points without
        splitting the controller's physics steps or adding sensor noise draws."""
        tasks = dict.fromkeys(presentation, self.t)

        def poll_presentation(now):
            for task, due in list(tasks.items()):
                if due > now:
                    continue
                try:
                    request = task.send(None)
                except StopIteration:
                    del tasks[task]
                    continue
                tasks[task] = now + (5 if request is None else request[1])

        try:
            while True:
                try:
                    request = control.send(None)
                except StopIteration:
                    break
                poll_presentation(self.t)
                self.advance(5 if request is None else request[1])
            # Reports describe the instant the controller returns. Let the
            # presentation tasks finish on a braked copy of the terminal state.
            from copy import copy
            terminal = copy(self)
            terminal.objects = [o.copy() for o in self.objects]
            terminal.step_hook = None
            terminal.max_ms = float("inf")
            SIM_HOLDER.sim = terminal
            try:
                while tasks:
                    poll_presentation(terminal.t)
                    if tasks:
                        terminal.advance(max(5, min(tasks.values()) - terminal.t))
                self.demo_io_ms = terminal.demo_io_ms
                self.demo_lines = terminal.demo_lines
            finally:
                SIM_HOLDER.sim = self
        finally:
            control.close()
            for task in tasks:
                task.close()


def rect_arena_marker(W, H, where="right", side_mm=150.0, offset=0.0, along=None,
                      surf=RED_MARK, band=40.0):
    """A square red paper lying ON TOP of the white boundary line.

    The paper hides the white band underneath.  `offset` is the paper centre's
    offset from the white-line centreline, inward positive; the caller keeps it
    within +/- side/4 so the paper always covers the whole 40 mm line.  `along`
    is the centre coordinate along the wall (default: middle of that side).
    """
    s = side_mm
    half = band / 2.0
    if where == "right":
        c = W + half - offset
        a = H / 2.0 if along is None else along
        return (c - s/2.0, a - s/2.0, c + s/2.0, a + s/2.0, surf)
    if where == "top":
        c = H + half - offset
        a = W / 2.0 if along is None else along
        return (a - s/2.0, c - s/2.0, a + s/2.0, c + s/2.0, surf)
    if where == "left":
        c = -half + offset
        a = H / 2.0 if along is None else along
        return (c - s/2.0, a - s/2.0, c + s/2.0, a + s/2.0, surf)
    c = -half + offset
    a = W / 2.0 if along is None else along
    return (a - s/2.0, c - s/2.0, a + s/2.0, c + s/2.0, surf)
