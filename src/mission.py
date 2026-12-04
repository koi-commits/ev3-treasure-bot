r"""
mission.py — 完整自主任务。逻辑全部【离线验证，待实机验证】，
巡线核心复用已实机验证的 fsm.EdgeFollower（与 demo_edge 同参数、同时序）。

    pbrun.cmd src\mission.py

模式（config.MISSION_MODE）：
  edge_to_finish  寻边 -> 沿边巡线 -> 运行中识别终点色标 -> 停车
  survey          寻边 -> 沿边巡线 FOLLOW_MAX_MS，只记录色标/遥测，不停车
  calib           找终点 -> 色标定位 -> 场上转角自标定，打印 turn_k（不需要物体）
  capture         只做搜索 + 负载嫌疑 + tap 确认，确认即停（不放物体 = 测误报率）
  full            找终点 -> 场上转角自标定 + 色标定位（calibrate_and_map）
                  -> 对角线反弹搜索（V 形推板）-> 负载嫌疑 + tap/seat 确认
                  -> 推送：纯追踪到场内待命点，再正对色标推进，让物体中心到目标点 -> 倒车放下
                  （推送中负载回落 = 物体丢失 -> 回到搜索；到不了目标 -> 放弃本次，不虚报）

推送模式（ctx.carrying）的规则（来自仿真接触模型：原地转会把物体甩出推板）：
  * 不倒车、不原地转；转向只用"前进中的弧线"（carry_turn）
  * 沿边时 ESCAPE 用前进中的急弯（EdgeFollower escape_speed>0）
  * 按里程计让**物体**（不是光斑）停在色标点上；光斑先压到色标也立即停
  * 推送中不沿边找色标（仿真：常把物体推出界）

异常恢复（监督层，不改动三状态机本身）：
  * 丢边：CRUISE 中 LOST_EDGE_MS 未见白 -> 重新直行寻边
  * 越界：ESCAPE 续转用完仍在白区 -> 倒车 OVERRUN_BACK_MM，状态机重置
  * 堵转：drive.stalled() 持续 STALL_MS -> 倒车 + 转离边界
  * 出界：直行超过 ARENA_DIAG_MM 仍未见白（凸场地内不可能）-> 朝最近见白位置返回、穿过白带
  * 起步光斑在白边上 -> 先直线倒车回到地面
  * 在白边处停车用 brake（stop() 是滑行，会多冲一段）
  * 所有定距动作都带超时（drive.done() 轮询），不会因堵转卡死；整场 MISSION_MAX_MS 兜底

实机可观测的越界指标（SUMMARY 里）：max_white_run_mm = 光斑连续见白期间车走过的最大距离。

按键：RIGHT 确认后开始（不会超时自动开车），CENTER 随时急停（Pybricks 默认）。
"""

import config
from arming import calibration_problems, sensor_problems
from common import aread, battery_check, log, require_gyro_sign, wait_for_motion
from fsm import (CLEAR, CRUISE, ESCAPE, EdgeFollower, LoadMonitor, Odometry, axis_snap,
                 diagonal_choices, heading_of, rotate_about, straight_run_heading, tap_verdict,
                 wrap180)
from hardware import color, color_right, drive, ev3, gyro, left, right, touch
from sensing import Sensing

from pybricks.parameters import Color
from pybricks.tools import StopWatch, run_task, wait

try:
    from umath import atan2, cos, pi, sin, sqrt
except ImportError:
    from math import atan2, cos, pi, sin, sqrt

def hypot(x, y):
    return sqrt(x*x + y*y)


from boundary import Arena, Boundary, CoverageGrid, fit_axis, orient_axis, paper_target

try:
    import urandom as random
except ImportError:
    import random

PERIOD = config.SAMPLE_PERIOD_MS

LANE_VARIANT_CFG = "LANE_VARIANT_EXPERIMENT"   # 调试用
FINISH = config.FINISH_LABEL
SIDE = config.EDGE_SIDE
INTO_ARENA = -SIDE              # 远离白边的转向符号（与 ESCAPE 方向一致）
TRACE_MS = 1000


def rand_sign():
    return 1 if random.randint(0, 1) else -1


class Abort(Exception):
    pass


class TurnFailed(Exception):
    """An in-place turn did not reach its commanded angle (timeout, stall or
    no encoder progress). The robot has braked. The caller must re-plan or
    re-anchor; it must never translate on the assumed heading."""
    pass


class TouchInterrupt(Exception):
    """v4: the touch sensor confirmed a capture during a manoeuvre that is not
    about the tyre (localization, lanes, turns). The robot has braked; the
    main loop switches to capture / delivery."""
    pass


class Ctx:
    """整场任务共享状态 + 统计。"""

    def __init__(self, sense):
        self.phase = "edge_probe"
        self.boundary = None
        self.boundary_hits = []
        self.white_backoff = None
        self.use_fence = True
        self.boundary_kind = None     # last boundary reading: "white" / "red"
        self.scan_wall_k = None       # wall family being scanned for the marker
        self.marker_wall_k = None     # wall family the marker was found on
        self.marker_along_center = None
        self.marker_inner_mm = None
        self.marker_extent_mm = None
        self.sense = sense
        self.odom = Odometry()
        self.clock = StopWatch()
        self.stall_ms = 0
        self.finish_pose = None      # 确认终点时车体位姿 (x, y, heading)
        self.finish_pt = None        # 确认终点时光斑位置 (x, y) = 交付目标点
        self.markers_seen = {}
        self.last_marker = None
        self.n = 0
        self.white_n = 0
        self.twists = 0
        self.lost = 0
        self.overruns = 0
        self.stalls = 0
        self.seek_fail = 0
        self.suspects = 0            # 负载嫌疑次数
        self.captures = 0            # tap 确认通过次数
        self.carrying = False
        self.last_white = None       # 最近一次见白时的车体位置 (x, y)
        self.outs = 0
        self.edge_trace = []         # 最近几次 ESCAPE 时的车体位置 -> 估计边的方向
        self.axis = None             # 场地轴向（矩形：所有边平行/垂直于它），DriveBase 航向
        self.marker_pts = []         # 光斑落在终点色标上的位置（原始标签，用于求色标中心）
        self.target = None           # 交付目标点：物体中心应停在这里
        self.load_base = None        # tap 自由段负载（推送中判断物体是否丢失的参照）
        self.lost_objects = 0
        self.heading_fixes = 0       # edge peek 航向修正次数
        self.heading_fix_sum = 0.0   # 修正量绝对值累计（度）
        self.turn_k = None           # 场上自标定得到的转角比例
        self.waypoint = None         # 交付前的场内待命点（正对色标）
        self.white_d0 = None         # 本次连续见白开始时的 drive.distance()
        self.max_white_run = 0       # 连续见白期间走过的最大距离（mm）
        self.next_trace = 0
        # ---- Mission v3 ----
        self.use_gyro = False        # main()：HEADING_SOURCE == "gyro" 且 gyro 存在且 v3 模式
        self.v3 = False              # sweep / capture / full（白边后补足倒车再原地转等 v3 行为）
        self.axis_certain = False    # 场地轴向来自拟合（不是从航向猜的）-> 才允许边界航向修正
        self.fix_hits = []           # 上次航向修正以来的撞线点 (point, heading)
        self.boundary_fixes = 0      # 边界航向修正次数
        self.boundary_fix_sum = 0.0  # 修正量绝对值累计（度）
        self.boundary_fix_rejects = 0  # 超过 HEADING_FIX_MAX_DEG 被拒绝的次数
        self.square_fixes = 0        # 两光斑对线修正次数
        self.square_fix_sum = 0.0    # 修正量绝对值累计（度）
        self.square_tries = 0        # 对线测量次数（含没测到 / 被拒绝）
        self.odom_trusted = True      # guard escapes require a fresh white-line anchor
        self.right_escapes = 0       # 两传感器巡线：右光斑越线触发的强制逃逸次数
        self.use_touch = False       # 只有 v3 模式每个 tick 读触碰（老模式省读时间）
        self.gyro_sign = 1.0         # require_gyro_sign() 的结果（+1 = 右转时角度增大）
        self.pressed_n = 0           # 触碰挡板连续 pressed 计数（去抖）
        self.carry_inplace_turns = 0 # 携带中发生过的原地转（应为 0）
        self.last_press = 0          # 最近一次 pressed 的时刻（运丢判定用）
        self.captured = False        # 已通过触碰确认捕获（去抖后锁存）
        self.path = []               # 最近的车体位姿轨迹
        self.last_white_ms = 0       # 最近一次见白的时刻（转角确认要用）
        self.prev_white = False      # 上一周期是否见白（找"刚压上白带"的时刻）
        self.onsets = 0              # 见白的上升沿次数（判断是否真的在沿边）
        self.white_hits = []         # 白带前沿的触碰点（拟合墙线方向，最多 24 个）
        self.lane_log = []           # 每条车道的结果：(方向, 结果, 里程)
        self.lane_dir = None         # 车道前进方向（DriveBase 航向），±90° 于边
        self.object_pt = None        # 捕获时物体中心落在里程计坐标里的位置（色标未知时先存着）
        self.sweep_adv_mm = 0.0      # 本次扫掠沿墙推进的里程（反向补扫前要退回来）
        self.sweep_adv_dir = 0.0     # 沿墙推进的方向
        # ---- Mission v4 (grid) ----
        self.grid = False            # SEARCH_STRATEGY == "grid" and a v3 mode
        self.grid_log = False        # print the plot-tool event lines (docs/log-format.md)
        self.arena = None            # boundary.Arena once the first wall is squared
        self.corner_side = 1         # side of W2 in axis family 1
        self.frame = None            # start-corner frame (origin, x unit, y unit, x angle)
        self.cover = None            # on-board CoverageGrid (start-corner frame)
        self.pose_buf = []           # poses before the frame exists (flushed by make_frame)
        self.log_buf = []
        self.next_pose = 0
        self.out_q = []              # telemetry queue (emit / flush_log), bounded by GRID_LOG_QUEUE
        self.log_drops = 0
        self.arena_logged = None
        self.marker_logged = None
        self.lane_n = 0
        self.side_on = False
        self.pos_fixes = 0
        self.pos_fix_sum = 0.0
        self.emergency = 0           # lanes ended by a line under a spot (not the geofence)
        self.parked = None           # CAPTURE_STOP_SEARCH False: tyre left here until the marker is known
        self.resumes = 0
        self.tyre_pt = None          # latest tyre estimate (odometry frame)
        self.marker_first = False   # full grid mode with GRID_MARKER_FIRST enabled
        self.touch_point = None      # tyre estimate at the debounced touch
        self.recent_red_spot = [None, None]
        self.finding_marker = False # sweep fallback until there is a usable red estimate
        self.scan_marker = False     # grid_marker_scan: stop a lane once the paper is passed
        self.hug_d0 = 0
        self.side_d0 = 0
        self.anchor_pt = None        # start of the current straight run (lateral re-anchor at its squaring)
        self.raw_at_fix = None       # raw encoder angle at the last squaring (turn-scale learning)
        self.localized = False       # v4: grid_localize returned ok (arena + frame consistent)
        self.replan = False          # arena size learned mid-pass: plan the lanes again
        self.touch_irq = False       # TouchInterrupt armed (grid main loop, outside the capture flow)
        self.paper_extent = 0.0
        self.retreat_used = 0.0
        self.last_motion_distance = None
        self.turn_blocks = 0
        self.turn_fails = 0          # rotate() did not reach the commanded angle (review #2)
        self.turn_block_rule = None
        self.sweep_stop_rule = None
        self.push_ticks = 0
        self.push_pressed = 0
        self.push_red_d = None
        self.paper = None            # (wall k, side, along centre, inside depth) from grid_measure_paper

        self.demo_map = None
        self.demo_state = "ARMING"
        self.demo_events = None
        self.demo_red_seen = False
        self.demo_result = None

    def now(self):
        return self.clock.time()


ctx = None


def touch_irq():
    """Brake and hand over to the capture flow (v4 grid, when armed)."""
    if getattr(ctx, "touch_irq", False) and ctx.captured and not ctx.carrying:
        drive.brake()
        ctx.touch_irq = False
        raise TouchInterrupt()


def ev(*args):
    """事件日志：终端带时间戳，屏幕只显示内容。"""
    prefix = "[{:6d}]".format(ctx.now())
    if getattr(ctx, "grid", False):
        emit(prefix, *args)
    else:
        print(prefix, *args)
        ev3.screen.print(*args)


def demo_event(event):
    if ctx.demo_events is not None:
        if not ctx.demo_red_seen and ctx.marker_pts:
            ctx.demo_red_seen = True
            ctx.demo_events.append("red")
        if event is not None:
            ctx.demo_events.append(event)


def demo_checkpoint(state=None, event=None, lane_start=None, result=None):
    """Publish at manoeuvre boundaries using the controller's existing map."""
    demo_event(event)
    view = ctx.demo_map
    if view is None:
        return
    if state is not None:
        ctx.demo_state = state
    o = ctx.odom
    if lane_start is not None:
        view.add_lane(lane_start, (o.x, o.y))
    # A brake command alone does not guarantee that the wheels have stopped.
    if not drive.done():
        return
    _, speed, _, turn_rate = drive.state()
    if speed or turn_rate:
        return

    a = ctx.arena
    if a is None or ctx.frame is None:
        view.draw(ctx.demo_state, result=result)
        return True

    def coords(point):
        return (a.coord(0, *point), a.coord(1, *point))

    goal = marker_center()
    if goal is None and ctx.marker_pts:
        goal = ctx.marker_pts[0]
    pose = None
    if ctx.odom_trusted:
        pose = (coords((o.x, o.y)), coords(ahead(o.x, o.y, o.heading, 75)))
    view.draw(ctx.demo_state, (a.limits(0), a.limits(1)), pose,
              coords(goal) if goal is not None else None, result, coords)
    return True

def load_sum():
    return abs(left.load()) + abs(right.load())


def carry_lost():
    """推送中物体是否掉出推板（v3：触碰挡板连续 LOST_MS 没被压住）。"""
    if not ctx.carrying:
        return False
    if config.USE_TOUCH and touch is not None:
        return ctx.now() - ctx.last_press > config.LOST_MS
    return False


async def read_heading():
    """当前航向（deg，DriveBase 约定：正 = 右转）。

    默认（HEADING_SOURCE = "odometry"）来自 drive.angle()（轮子编码器），不读陀螺。
    HEADING_SOURCE = "gyro" 且有陀螺时：gyro.angle() × GYRO_POSITIVE_DIRECTION。
    """
    if not ctx.use_gyro:
        return drive.angle()
    return (await aread(gyro.angle())) * ctx.gyro_sign


async def read_touch():
    """触碰挡板是否被压住。必须经 aread()：实机上 pressed() 可能是 awaitable。"""
    if touch is None or not config.USE_TOUCH or not ctx.use_touch:
        return False
    return bool(await aread(touch.pressed()))


async def odom_update():
    distance = drive.distance()
    if getattr(ctx, "localized", False):
        previous = ctx.last_motion_distance
        if previous is not None:
            ctx.retreat_used = max(0.0, ctx.retreat_used + previous - distance)
        ctx.last_motion_distance = distance
    ctx.odom.update(distance, await read_heading())
    if getattr(ctx, "grid_log", False) and ctx.now() >= ctx.next_pose:
        ctx.next_pose = ctx.now() + config.POSE_LOG_MS
        log_pose()


def ahead(x, y, heading, d, lat=0.0):
    """从 (x, y) 沿 DriveBase 航向 heading 前进 d、再向左偏移 lat 的点。"""
    rad = -heading * pi / 180.0
    fx, fy = cos(rad), sin(rad)
    return x + d * fx - lat * fy, y + d * fy + lat * fx


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def hold_heading(speed, target):
    """保持航向直行：DriveBase 只给 (速度, 转向率)，转向率由航向误差闭环给出。"""
    err = wrap180(target - ctx.odom.heading)
    drive.drive(speed, clamp(config.KP_HEADING * err, -config.MAX_TURN_RATE, config.MAX_TURN_RATE))


def boundary_heading_fix(point, heading):
    """Odometry heading drift correction from two white hits on one known wall.

    Both hits lie on one straight wall. While the heading error e stays
    constant, every odometry displacement is the true one rotated by e, so the
    vector between the two hits deviates from the wall direction by exactly e.
    Applied only while the wall estimate is trustworthy: fitted axis, wall
    already observed, both hits within HEADING_FIX_WALL_TOL_MM of it, at least
    HEADING_FIX_MIN_SPAN_MM apart along it. Deviations under HEADING_FIX_MIN_DEG
    are hit-position noise and ignored; over HEADING_FIX_MAX_DEG are rejected.
    """
    b = ctx.boundary
    if not config.HEADING_FIX or b is None or not ctx.axis_certain \
            or ctx.phase not in config.HEADING_FIX_PHASES:
        return
    k = b.axis_index(heading)
    u, v = b.axes[k]
    fx, fy = ahead(0.0, 0.0, heading, 1.0)
    side = 1 if u*fx + v*fy > 0 else 0
    wall = b.bounds[k][side]
    hits = ctx.fix_hits
    ctx.fix_hits = (hits + [(point, heading)])[-config.HEADING_FIX_LOOKBACK:]
    tol = config.HEADING_FIX_WALL_TOL_MM
    if wall is None or abs(u*point[0] + v*point[1] - wall) > tol:
        return
    t_now = -v*point[0] + u*point[1]
    for q, hq in reversed(hits):
        if b.axis_index(hq) != k:
            continue
        gx, gy = ahead(0.0, 0.0, hq, 1.0)
        if (1 if u*gx + v*gy > 0 else 0) != side or abs(u*q[0] + v*q[1] - wall) > tol:
            continue
        if abs(t_now - (-v*q[0] + u*q[1])) < config.HEADING_FIX_MIN_SPAN_MM:
            continue
        delta = axis_snap(heading_of(point[0] - q[0], point[1] - q[1]), b.axis)
        if abs(delta) < config.HEADING_FIX_MIN_DEG:
            return                          # within hit-position noise: keep the pair, no fix
        if abs(delta) > config.HEADING_FIX_MAX_DEG:
            ctx.boundary_fix_rejects += 1
            ev("boundary heading fix rejected {:+.1f} deg (> {:.0f})".format(
                delta, config.HEADING_FIX_MAX_DEG))
            return
        ctx.odom.correct_heading(delta)
        ctx.boundary_fixes += 1
        ctx.boundary_fix_sum += abs(delta)
        ctx.fix_hits = [(point, heading)]   # pair only hits taken in the new frame
        ev("boundary heading fix {:+.2f} deg (wall k={} span {:.0f} mm)".format(
            delta, k, abs(t_now - (-v*q[0] + u*q[1]))))
        return


def square_heading(d_left, d_right, heading, axis):
    """Odometry heading correction from the two spots' line-crossing distances.

    The spots sit at lateral +L (left) and -L (right). Driving at angle a
    (math sense, CCW) to the wall normal, the left spot reaches the line after
    d_left and the right one after d_right with d_left - d_right = 2L tan a.
    In DriveBase degrees (+ = clockwise) the true heading is normal - a, where
    the normal is the arena-axis direction (axis + k*90) nearest the heading.
    Returns the delta to add to the odometry heading.
    """
    base = config.SENSOR_LATERAL_MM - config.SENSOR_RIGHT_LATERAL_MM
    a = atan2(d_left - d_right, base) * 180.0 / pi
    k = int(((wrap180(heading - axis) + 45.0) // 90.0))
    normal = wrap180(axis + 90.0 * k)
    return wrap180(normal - a - heading)


async def square_on_line(target):
    """Line squaring at a lane end: back off a little, creep to the line at
    SQUARE_SPEED and record where each spot first sees it; correct the
    odometry heading from the difference. Empty plow only, fitted axis only,
    both spots on WHITE (the red paper's inner edge is not on the line). No
    in-place rotation: the lane heading controller does the squaring."""
    if (not config.LINE_SQUARING or ctx.carrying or ctx.sense.color_right is None
            or ctx.boundary is None or not ctx.axis_certain):
        return
    ctx.square_tries += 1
    drive.brake()
    await straight(-config.SQUARE_BACK_MM)
    d0 = drive.distance()
    dl = dr = None
    red = False
    while True:
        s = await tick()
        d = abs(drive.distance() - d0)
        if dl is None and is_boundary_left(s):
            dl = d
            red = red or paper_sample(s)
        r = s.right
        if dr is None and r is not None and is_boundary_left(r):
            dr = d
            red = red or paper_sample(r)
        if (dl is not None and dr is not None) or d >= config.SQUARE_CREEP_MAX_MM \
                or ctx.captured or ctx.stall_ms >= config.STALL_MS:
            break
        hold_heading(config.SQUARE_SPEED, target)
        await wait(PERIOD)
    drive.brake()
    if dl is None or dr is None or red:
        ev("line square: no fix (left {} right {} red {})".format(dl, dr, red))
        return
    delta = square_heading(dl, dr, ctx.odom.heading, ctx.boundary.axis)
    if abs(delta) > config.SQUARE_MAX_FIX_DEG:
        ev("line square: rejected {:+.1f} deg (dL {:.0f} dR {:.0f})".format(delta, dl, dr))
        return
    if not getattr(ctx, "odom_trusted", True):
        # A single line leaves the old along-wall coordinate unknown.
        # Anchor a fresh local frame instead of reusing the old map.
        o = ctx.odom
        o.correct_heading(delta)
        o.x = o.y = 0.0
        ctx.boundary = Boundary(ctx.boundary.axis, config.ARENA_INTERIOR_W_MM,
                                config.ARENA_INTERIOR_H_MM)
        which = 0 if dl >= dr else 1
        point = ahead(0.0, 0.0, o.heading, SPOTS[which][0], SPOTS[which][1])
        ctx.boundary.observe(point, o.heading)
        ctx.odom_trusted = True
        ev("line square: re-anchored in a fresh frame")
    elif abs(delta) < config.SQUARE_MIN_FIX_DEG:
        return
    else:
        ctx.odom.correct_heading(delta)
    ctx.square_fixes += 1
    ctx.square_fix_sum += abs(delta)
    ev("line square fix {:+.2f} deg (dL {:.0f} dR {:.0f})".format(delta, dl, dr))


async def tick():
    """每个循环周期调用一次：读传感器、更新里程计、堵转计时、触碰/色标记录、超时检查。"""
    s = await ctx.sense.read()
    await odom_update()
    ctx.n += 1
    o = ctx.odom
    mark_paper_white(s)
    b = is_boundary(s)
    if b:
        ctx.white_n += 1
        # The sensor that sees the boundary (left first when both do) gives the hit point.
        left_boundary = (grid_boundary_sample(0, s) if ctx.marker_first and ctx.localized
                         else is_boundary_left(s))
        hit = s if left_boundary else s.right
        which = 0 if hit is s else 1
        ctx.boundary_kind = "red" if paper_sample(hit) else "white"
        if ctx.odom_trusted:
            ctx.last_white = (o.x, o.y)
        ctx.last_white_ms = ctx.now()
        if not ctx.prev_white:
            ctx.white_backoff = 0.0
        if not ctx.prev_white and ctx.odom_trusted:
            point = ahead(o.x, o.y, o.heading, SPOTS[which][0], SPOTS[which][1])
            if hit.white and not paper_sample(hit) and len(ctx.white_hits) < 24:
                # 白带前沿的触碰点：它们都躺在同一条墙线上，用来拟合墙的方向
                ctx.white_hits.append(point)
            ctx.onsets += 1
            if ctx.boundary_kind == "white":
                # Red paper is a boundary for safety, but its inner edge lies up to
                # ~side/4 inside the white line: not on the straight wall.
                boundary_heading_fix(point, o.heading)
            ctx.boundary_hits.append((point, o.heading, ctx.boundary_kind))
            if len(ctx.boundary_hits) > 200:
                ctx.boundary_hits.pop(0)
            if ctx.boundary is not None and not ctx.grid:
                ctx.boundary.observe(point, o.heading)
            if ctx.boundary_kind == "red" and ctx.scan_wall_k is not None:
                ctx.marker_wall_k = ctx.scan_wall_k
        if ctx.white_d0 is None:
            ctx.white_d0 = drive.distance()
        run = abs(drive.distance() - ctx.white_d0)
        if run > ctx.max_white_run:
            ctx.max_white_run = run
    else:
        ctx.white_d0 = None
    ctx.prev_white = b
    if drive.stalled():
        ctx.stall_ms += PERIOD
    else:
        ctx.stall_ms = 0

    # ---- 触碰（v3 捕获）：所有阶段都看，去抖后锁存 ----
    touch_interrupt = False
    if await read_touch():
        ctx.pressed_n += 1
        ctx.last_press = ctx.now()
        if not ctx.carrying and ctx.pressed_n >= config.TOUCH_DEBOUNCE_N and not ctx.captured:
            ctx.captured = True
            if ctx.marker_first:
                ctx.touch_point = seat_point()
            touch_interrupt = ctx.touch_irq
            if touch_interrupt:
                drive.brake()
            ev("touch captured")
            if not ctx.marker_first:
                touch_irq()
    else:
        ctx.pressed_n = 0

    # ---- 红点（色标）记录：光斑位置 = 车体位姿 + 前向/侧向偏移 ----
    # v4 (grid): during the whole mission, carrying included (the spots sit
    # beside/behind the tyre, it never covers them).
    if ctx.odom_trusted and (ctx.grid or not ctx.carrying):
        for which, ss in sensor_samples(s):          # either sensor, at its own spot
            if ss.label == FINISH:
                p = ahead(o.x, o.y, o.heading, SPOTS[which][0], SPOTS[which][1])
                if len(ctx.marker_pts) < 300 and not near_any(p, ctx.marker_pts, config.MARKER_HIT_DEDUPE_MM):
                    ctx.marker_pts.append(p)
                    if ctx.grid:
                        log_red(p)

    if touch_interrupt and ctx.marker_first:
        touch_irq()

    # ---- 轨迹（给 edge_probe 的定轴用；滚动保留最近 240 个 tick）----
    if ctx.odom_trusted:
        if len(ctx.path) == 240:
            ctx.path.pop(0)
        ctx.path.append((o.x, o.y))

    if s.marker is not None and s.marker != ctx.last_marker:
        ctx.markers_seen[s.marker] = ctx.markers_seen.get(s.marker, 0) + 1
        ev("marker", s.marker, "x={:.0f} y={:.0f}".format(o.x, o.y))
        if s.marker == FINISH and ctx.finish_pose is None and ctx.odom_trusted:
            ctx.finish_pose = (o.x, o.y, o.heading)
            side = s.marker_side if s.marker_side is not None else 0
            ctx.finish_pt = ahead(o.x, o.y, o.heading, SPOTS[side][0], SPOTS[side][1])
            if not ctx.grid:
                ev3.speaker.beep(1200, 80)
    ctx.last_marker = s.marker

    if ctx.now() >= ctx.next_trace:
        line = "  trace refl={} rgb={} lab={} w={} xy=({:.0f},{:.0f}) h={:.0f}".format(
            s.refl, s.rgb, s.label, int(s.white), o.x, o.y, o.heading)
        if ctx.grid:
            emit(line)
        else:
            print(line)
        ctx.next_trace = ctx.now() + TRACE_MS

    if ctx.now() > config.MISSION_MAX_MS:
        raise Abort("mission timeout")
    return s


def near_any(p, pts, tol):
    """p 是否落在已有任何一个点的 tol 以内（红点去重）。"""
    for q in pts:
        if abs(p[0] - q[0]) <= tol and abs(p[1] - q[1]) <= tol:
            return True
    return False


def dot(p, q):
    return p[0]*q[0] + p[1]*q[1]


def mark_paper_white(s):
    """Retain physical braking evidence and quarantine possible paper ink as a wall fix."""
    bridge = config.MARKER_WHITE_BRIDGE_MM
    if bridge <= 0.0 or not ctx.odom_trusted or not ctx.sense.marker_enabled:
        return
    o = ctx.odom
    for which, spot in sensor_samples(s):
        if spot.label != FINISH and not spot.white:
            ctx.recent_red_spot[which] = None
            continue
        p = ahead(o.x, o.y, o.heading, SPOTS[which][0], SPOTS[which][1])
        if spot.label == FINISH:
            ctx.recent_red_spot[which] = p
        else:
            previous = ctx.recent_red_spot[which]
            if previous is not None and hypot(p[0] - previous[0], p[1] - previous[1]) <= bridge:
                spot.paper_white = True


def paper_sample(spot):
    return spot.label == FINISH or getattr(spot, "paper_white", False)


def is_boundary_left(s):
    """Left sensor only: white tape or red paper. The validated edge follower uses this."""
    return s.white or getattr(s, "label", None) == FINISH


def is_boundary(s):
    """White tape or the red paper on top of it, on EITHER sensor: the arena edge."""
    if getattr(ctx, "marker_first", False) and ctx.localized:
        return any(grid_boundary_sample(which, spot) for which, spot in sensor_samples(s))
    r = getattr(s, "right", None)
    return is_boundary_left(s) or (r is not None and is_boundary_left(r))


SPOTS = ((config.SENSOR_OFFSET_MM, config.SENSOR_LATERAL_MM),
         (config.SENSOR_RIGHT_OFFSET_MM, config.SENSOR_RIGHT_LATERAL_MM))


def sensor_samples(s):
    """[(which, sample)] for the sensors present this tick: 0 = left, 1 = right."""
    r = getattr(s, "right", None)
    return [(0, s)] if r is None else [(0, s), (1, r)]


def grid_boundary_sample(which, sample):
    if sample.white:
        return True
    if sample.label != FINISH:
        return False
    o = ctx.odom
    p = ahead(o.x, o.y, o.heading, SPOTS[which][0], SPOTS[which][1])
    # A wall paper can extend 3/4 of its side into the arena. Allow for
    # odometry error before treating a red spot as clear floor.
    return wall_margin(p[0], p[1]) <= 0.75 * config.MARKER_SIDE_MM + 25.0


def marker_seen():
    """A red reading is enough to start measuring; 3 hits are only needed for a centroid."""
    return ctx.finish_pose is not None or marker_center() is not None


def marker_anchor():
    c = marker_center()
    if c is not None:
        return c
    return ctx.marker_pts[0] if ctx.marker_pts else None


# -------------------------------------------------------------------
# 基本动作：定距/定角，带超时，结束后更新里程计
# -------------------------------------------------------------------
async def _settle(timeout_ms, watch_boundary=False):
    """Wait for the current DriveBase manoeuvre. Returns True when it finished,
    False after braking on a StopWatch deadline, a sustained stall or no encoder
    progress for STALL_MS (review #2: a jam must not look like success)."""
    sw = StopWatch()
    still_ms = 0
    # Encoder angle as already read by odom_update(): no extra sensor reads.
    last_d = drive.distance()
    last_a = ctx.odom.raw
    stalled_ms = 0
    while not drive.done():
        await wait(PERIOD)
        await odom_update()
        if watch_boundary:
            await check_square_slide_boundary()
        if getattr(ctx, "grid", False) and not ctx.carrying:
            # A blocking turn/straight must also stop the moment the plow
            # captures something (the plow corner sweeps 154 mm on a turn).
            if await read_touch():
                ctx.pressed_n += 1
                ctx.last_press = ctx.now()
                if ctx.pressed_n >= config.TOUCH_DEBOUNCE_N and not ctx.captured:
                    ctx.captured = True
                    if ctx.marker_first:
                        ctx.touch_point = seat_point()
                    if ctx.touch_irq:
                        drive.brake()
                    ev("touch captured (manoeuvre)")
                    touch_irq()
            else:
                ctx.pressed_n = 0
        stalled_ms = stalled_ms + PERIOD if drive.stalled() else 0
        d, a = drive.distance(), ctx.odom.raw
        if abs(d - last_d) + abs(a - last_a) < config.SETTLE_MIN_PROGRESS:
            still_ms += PERIOD
        else:
            still_ms = 0
            last_d, last_a = d, a
        why = None
        if sw.time() > timeout_ms:
            why = "timeout"
        elif stalled_ms >= config.STALL_MS:
            why = "stalled"
        elif still_ms >= config.STALL_MS:
            why = "no progress"
        if why is not None and drive.done():
            # Re-review #2: the firmware finished the move during this poll.
            # Not a failure; rotate() still checks the encoder angle.
            break
        if why is not None:
            drive.brake()
            ev("move " + why)
            await odom_update()
            return False
    await odom_update()
    return True


async def straight(mm):
    """Fixed-distance move. Returns True when it finished. The white-line
    backoff is credited with the MEASURED travel, never the commanded one."""
    await odom_update()
    d0 = drive.distance()
    drive.straight(mm, wait=False)
    ok = await _settle(2000 + abs(mm) * 25)
    if ctx.white_backoff is not None:
        moved = drive.distance() - d0
        if ok and abs(moved - mm) <= config.BACKOFF_TOL_MM:
            moved = mm          # finished: encoder rounding is not a shortfall
        ctx.white_backoff = max(0.0, ctx.white_backoff - moved)
    return ok


async def rotate(deg, watch_boundary=False):
    """In-place turn. Returns True when the encoders confirm the commanded
    angle. In v3 modes a failed turn raises TurnFailed (braked) so that no
    caller can drive on as if the heading had been reached."""
    if ctx.carrying:
        ctx.carry_inplace_turns += 1
        raise AssertionError("in-place turn while carrying")
    if ctx.v3 and ctx.white_backoff is not None:
        required = config.AXLE_TRACK_MM / 2 + 30
        if ctx.white_backoff < required:
            ok = await straight(-(required - ctx.white_backoff))
            if not ok or ctx.white_backoff < required - config.BACKOFF_TOL_MM:
                # Re-review #1: the robot is still beside the line. Do not turn
                # and keep the backoff state; the caller re-plans or aborts.
                drive.brake()
                ctx.turn_fails += 1
                ev("turn refused: backoff {:.0f} of {:.0f} mm".format(ctx.white_backoff, required))
                if ctx.turn_fails >= config.TURN_FAIL_LIMIT:
                    raise Abort("turn failed {} times".format(ctx.turn_fails))
                raise TurnFailed()
        ctx.white_backoff = None
    await odom_update()
    if watch_boundary:
        await check_square_slide_boundary()
    # Command raw encoder degrees so that the believed (scaled) heading turns by deg.
    drive.settings(turn_rate=config.TURN_RATE, turn_acceleration=config.TURN_ACCEL)
    grid = getattr(ctx, "grid", False)
    bias = config.GRID_TURN_BIAS_COMPENSATION_DEG if grid else 0.0
    # Leave very small adjustments alone. This fit comes from full turns.
    if abs(deg) < max(10.0, 2.0 * abs(bias)):
        bias = 0.0
    raw = (deg - bias) / ctx.odom.k if grid else deg
    start = ctx.odom.raw
    drive.turn(raw, wait=False)
    done = False
    try:
        timeout = 2000 + abs(deg) * 25
        if watch_boundary:
            done = await _settle(timeout, watch_boundary=True)
        else:
            done = await _settle(timeout)
    finally:
        if bias:
            fraction = min(1.0, abs(ctx.odom.raw - start) / abs(raw))
            ctx.odom.correct_heading(fraction * bias)
    got = ctx.odom.raw - start
    if done and abs(got - raw) <= config.TURN_VERIFY_TOL_DEG:
        if grid and (config.SHOW_MINIMAP or config.BEEP_EVENTS):
            demo_checkpoint()
        return True
    drive.brake()
    ctx.turn_fails += 1
    ev("turn FAILED: {:.0f} of {:.0f} raw deg ({})".format(
        got, raw, "settled" if done else "not settled"))
    if ctx.v3:
        if ctx.turn_fails >= config.TURN_FAIL_LIMIT:
            raise Abort("turn failed {} times".format(ctx.turn_fails))
        raise TurnFailed()
    return False


async def unstall():
    ctx.stalls += 1
    ev("stall -> back")
    drive.brake()
    await straight(-config.STALL_BACK_MM)
    await rotate(INTO_ARENA * config.STALL_TURN_DEG)
    ctx.stall_ms = 0


async def drive_until(speed, max_mm, stop_on_finish=False, monitor=None, geofence=False,
                      square_slide=False):
    """直行（DriveBase 自带航向保持）直到：
    'white' 连续 EDGE_CONFIRM_SAMPLES 个白样本 | 'finish' 色标确认 |
    'stall' | 'suspect'（monitor 判定负载抬升）| 'distance' |
    'capture'（v3 触碰确认捕获）| 'lost'（推送中物体丢了）|
    'geofence'（geofence=True 且推板前缘到达估计边界）。停车一律 brake。
    A guarded square slide distinguishes paper from tape and counts no
    encoder progress as a stall."""
    d0 = drive.distance()
    whites = 0
    low = 0
    last_d = d0
    still_ms = 0
    drive.drive(speed, 0)
    while True:
        s = await tick()
        r = None
        if geofence and fence_reached(speed):
            drive.brake()
            return "geofence"
        if ctx.captured and not ctx.carrying:
            drive.brake()
            return "capture"
        # 推送中：物体丢了（v3 = 触碰挡板连续 LOST_MS 没被压住；旧 = 负载回落）
        if ctx.carrying and carry_lost():
            drive.brake()
            return "lost"
        if ctx.carrying and ctx.load_base is not None and abs(drive.distance() - d0) > 15:
            if load_sum() < ctx.load_base + config.TAP_MARGIN * 0.5:
                low += 1
            else:
                low = 0
            if low >= config.CARRY_LOST_N:
                drive.brake()
                return "lost"
        if stop_on_finish and s.marker == FINISH:
            r = "finish"
        elif (square_slide_on_tape(s) if square_slide else is_boundary(s)):
            whites += 1
            if whites >= config.EDGE_CONFIRM_SAMPLES:
                r = "white"
        else:
            whites = 0
        if r is None:
            if square_slide:
                distance = drive.distance()
                if abs(distance - last_d) >= config.SETTLE_MIN_PROGRESS:
                    last_d = distance
                    still_ms = 0
                else:
                    still_ms += PERIOD
            if ctx.stall_ms >= config.STALL_MS or (square_slide and still_ms >= config.STALL_MS):
                r = "stall"
            elif monitor is not None and monitor.push(load_sum()):
                r = "suspect"
            elif abs((distance if square_slide else drive.distance()) - d0) >= max_mm:
                r = "distance"
        if r is not None:
            drive.brake()
            return r
        await wait(PERIOD)


# -------------------------------------------------------------------
# 起步检查 + 寻边：随机起点/朝向
# -------------------------------------------------------------------
async def start_check():
    """起步时光斑已压在白边上：直线倒车直到连续看到地面。
    前提：车体中心放在深色场地内（摆放规则），倒车 = 光斑回到场内。
    Review #3: the reverse has its own StopWatch deadline and stall /
    no-progress checks; if the line cannot be cleared the robot brakes and the
    start is aborted (v3 modes also abort when 200 mm did not clear it)."""
    s = await tick()
    if not is_boundary(s):
        return
    ev("start on white -> back")
    d0 = drive.distance()
    dark = 0
    sw = StopWatch()
    deadline = 2000 + config.START_BACK_MAX_MM * 1000 / config.SEEK_SPEED
    last = d0
    still = 0
    why = None
    drive.drive(-config.SEEK_SPEED, 0)
    while abs(drive.distance() - d0) < config.START_BACK_MAX_MM and dark < 3:
        await wait(PERIOD)
        s = await tick()
        dark = 0 if is_boundary(s) else dark + 1
        d = drive.distance()
        if abs(d - last) < config.SETTLE_MIN_PROGRESS:
            still += PERIOD
        else:
            still = 0
            last = d
        if sw.time() > deadline:
            why = "timeout"
        elif ctx.stall_ms >= config.STALL_MS:
            why = "stalled"
        elif still >= config.STALL_MS:
            why = "no progress"
        if why is not None:
            break
    drive.brake()
    if why is not None:
        ev("start reverse " + why + " -> abort")
        raise Abort("startup reverse " + why)
    if dark < 3:
        if ctx.v3:
            ev("start reverse: line not cleared -> abort")
            raise Abort("startup line not cleared")
        ev("still white: turn 180")
        await rotate(180)
    else:
        await straight(-config.SEEK_BACKOFF_MM)


async def seek_edge(stop_on_finish):
    """返回 'edge' / 'finish' / 'capture' / None（全部尝试失败）。
    推着物体时（ctx.carrying）不倒车：V 形推板倒车会把物体留在原地。"""
    for attempt in range(config.SEEK_ATTEMPTS):
        r = await drive_until(config.CARRY_SPEED if ctx.carrying else config.SEEK_SPEED,
                              config.ARENA_DIAG_MM, stop_on_finish)
        if r == "finish":
            return "finish"
        if r == "capture":
            return "capture"
        if r == "white":
            if not (config.BEEP_EVENTS and getattr(ctx, "grid", False)):
                ev3.speaker.beep(900, 60)
            ev("edge found", attempt)
            if not ctx.carrying:
                await straight(-config.SEEK_BACKOFF_MM)
            return "edge"
        if r == "stall":
            await unstall()
        elif ctx.last_white is not None:
            # 直线超过对角线仍未见白：凸场地内不可能 -> 已在场外，走回去
            ctx.seek_fail += 1
            await return_inside()
            continue
        else:  # 还从没见过白：可能场地比配置大，换方向再试
            ctx.seek_fail += 1
            ev("seek: no edge, turn")
        await rotate(random.randint(90, 180) * rand_sign())
    return None


async def park_early_capture():
    """Leave the tyre where it was caught and turn away before seeking again."""
    drive.brake()
    heading = ctx.odom.heading
    point = ahead(ctx.odom.x, ctx.odom.y, heading, config.OBJ_LEAD_MM)
    if getattr(ctx, "marker_first", False) and ctx.touch_point is not None:
        point = ctx.touch_point
    if getattr(ctx, "grid", False):
        ctx.tyre_pt = point             # odometry frame: still valid after localization
        log_xy("CAPTURE", point[0], point[1])
    ctx.phase = "early_drop"
    ev("early capture: park at", point)
    ctx.carrying = False
    await straight(-150)
    ctx.captured = False
    ctx.pressed_n = 0
    await rotate(90 * rand_sign())
    ctx.phase = "seek"
    return point, heading


# -------------------------------------------------------------------
# 沿边巡线 + 监督
# -------------------------------------------------------------------
def invalidate_guard_odometry():
    if not ctx.odom_trusted:
        return
    ctx.odom_trusted = False
    ctx.last_white = None
    ctx.recent_red_spot = [None, None]
    for points in (ctx.white_hits, ctx.boundary_hits, ctx.fix_hits,
                   ctx.edge_trace, ctx.path, ctx.marker_pts):
        points.clear()
    ctx.finish_pose = ctx.finish_pt = None
    ctx.target = ctx.waypoint = None
    ctx.marker_wall_k = ctx.object_pt = None
    ev("guard escape: odometry untrusted until a new white-line anchor")


async def follow(max_ms, until_finish, side=SIDE):
    """返回 'finish' / 'lost' / 'overrun' / 'time'。推送模式下 ESCAPE 用前进急弯。"""
    esc_v = config.CARRY_ESCAPE_SPEED if ctx.carrying else 0
    if config.FOLLOW_PROFILE == "v3_sim":
        speed, steer, rate, esc_ms, clear_ms = config.V3_SIM_FOLLOW
    else:
        steer, esc_ms, clear_ms = config.FOLLOW_PROFILES[config.FOLLOW_PROFILE]
        speed, rate = config.FOLLOW_SPEED, config.EDGE_TURN_RATE
    guard_ms = 2 * esc_ms
    if esc_v == 0 and rate > config.TURN_RATE:
        esc_ms = int(esc_ms * rate / config.TURN_RATE)
        rate = config.TURN_RATE
    f = EdgeFollower(side, speed, steer, rate, esc_ms, clear_ms,
                     escape_speed=esc_v)
    # Two-sensor safety rule: the right spot seeing the boundary while following
    # the LEFT edge means the robot is crossing the line (the left spot has
    # already passed over the band onto the outside floor).
    guard = (config.FOLLOWER == "two_sensor" and ctx.sense.color_right is not None)
    guard_until = -1
    guard_rate = config.RIGHT_GUARD_TURN_RATE
    if esc_v == 0:
        guard_ms = int(guard_ms * guard_rate / config.TURN_RATE)
        guard_rate = config.TURN_RATE
    guard_rate *= -side     # away from the edge, into the arena
    right_prev = True     # trigger on the right spot ARRIVING on the boundary: at the start it may
                          # still sit on the line the seek just found (seek stops on either spot)
    t = 0
    handled_exhaust = 0
    overrun_streak = 0
    seg_n = 0
    seg_white = 0
    prev_state = CRUISE
    while t < max_ms:
        s = await tick()
        seg_n += 1
        if is_boundary_left(s):
            seg_white += 1

        if ctx.captured and not ctx.carrying:
            drive.brake()
            ctx.twists += f.twists
            return "capture"

        if ctx.carrying and carry_lost():
            drive.brake()
            ctx.twists += f.twists
            return "lost"

        if until_finish and s.marker == FINISH:
            drive.brake()
            ctx.twists += f.twists
            return "finish"

        r = getattr(s, "right", None)
        right_now = r is not None and is_boundary_left(r)
        arrived = right_now and not right_prev
        right_prev = right_now
        now = ctx.now()                           # real clock: slow sensor reads must not stretch the turn
        if guard and now >= guard_until and arrived:
            guard_until = now + guard_ms
            ctx.right_escapes += 1
            invalidate_guard_odometry()
            ev("follow: right spot on boundary -> escape {} ms".format(guard_ms))
        if now < guard_until:
            drive.drive(esc_v, guard_rate)        # in place (forward arc while carrying)
            await wait(PERIOD)
            t += PERIOD
            if ctx.now() >= guard_until:
                f.state = CRUISE                  # resume the validated follower
                f.last_white_t = t                # the line was just seen: not "lost"
                prev_state = CRUISE
            continue

        tw = f.twists
        sp, tr = f.step(t, is_boundary_left(s))   # 已验证的巡线：只用左传感器（边在左侧）
        drive.drive(sp, tr)
        if f.twists != tw and ctx.odom_trusted:
            ctx.edge_trace.append((ctx.odom.x, ctx.odom.y))
            if len(ctx.edge_trace) > 10:
                ctx.edge_trace.pop(0)

        # ---- 监督层 ----
        if prev_state == ESCAPE and f.state == CLEAR and f.exhausted == handled_exhaust:
            overrun_streak = 0              # 一次干净的逃逸（转出了白区），清零越界计数
        prev_state = f.state

        if f.exhausted != handled_exhaust:
            handled_exhaust = f.exhausted
            overrun_streak += 1
            ctx.overruns += 1
            ev("overrun", overrun_streak)
            drive.brake()
            await straight(-config.OVERRUN_BACK_MM)
            if overrun_streak > config.OVERRUN_LIMIT:
                ctx.twists += f.twists
                return "overrun"
            f.reset(t)
            handled_exhaust = 0
            prev_state = CRUISE

        elif f.state == CRUISE and t - f.last_white_t > config.LOST_EDGE_MS:
            drive.brake()
            ctx.lost += 1
            ctx.twists += f.twists
            ev("edge lost")
            return "lost"

        elif ctx.stall_ms >= config.STALL_MS:
            await unstall()
            f.reset(t)
            handled_exhaust = 0
            prev_state = CRUISE

        await wait(PERIOD)
        t += PERIOD

    drive.brake()
    ctx.twists += f.twists
    if seg_n:
        print("  follow white_frac={:.2f} twists={}".format(seg_white / seg_n, f.twists))
    return "time"


async def edge_then_follow(max_ms, until_finish, side=SIDE):
    """寻边 + 巡线 + 丢边/越界后重新寻边，直到找到终点或用完时间。"""
    deadline = ctx.now() + max_ms
    if not ctx.carrying:
        await start_check()
    while ctx.now() < deadline:
        r = await seek_edge(until_finish)
        if r == "finish":
            return "finish"
        if r is None:
            return "seek_failed"
        ctx.edge_trace = []
        r = await follow(deadline - ctx.now(), until_finish, side)
        if r == "finish":
            return "finish"
        if r == "time":
            return "time"
        if r == "overrun":
            await rotate(INTO_ARENA * 150)     # 疑似越界：掉头回场地内部再寻边
        # 'lost'：保持当前朝向直接重新直行寻边
        # （试过"朝最后见白位置回头"，会与 seek_edge 的旋转叠加，lost_edge 用例 4/4 -> 1/4）
    return "time"


async def return_inside():
    """直线走了超过场地对角线仍未见白 = 已在场外（凸场地内不可能）。
    朝最近一次见白的位置走回去，穿过白带，再往场内走 RETURN_IN_MM。"""
    if not getattr(ctx, "odom_trusted", True):
        drive.brake()
        raise Abort("outside recovery needs a trusted pose")
    ctx.outs += 1
    ev("outside -> return")
    if ctx.last_white is None:
        await rotate(180)
    else:
        rel, dist = ctx.odom.bearing_to(ctx.last_white[0], ctx.last_white[1])
        await rotate(rel)
    r = await drive_until(config.SEEK_SPEED, config.ARENA_DIAG_MM + 400)
    if r == "white":
        d0 = drive.distance()
        dark = 0
        drive.drive(config.SEEK_SPEED, 0)
        while dark < 3 and abs(drive.distance() - d0) < 300:
            await wait(PERIOD)
            s = await tick()
            dark = 0 if is_boundary(s) else dark + 1
        drive.brake()
        await straight(config.RETURN_IN_MM)


# -------------------------------------------------------------------
# full 模式：搜索 -> 确认 -> 推送 -> 交付
# -------------------------------------------------------------------
def new_monitor():
    return LoadMonitor(config.LOAD_SKIP_N, config.LOAD_LEARN_N, config.LOAD_WINDOW,
                       config.LOAD_K, config.LOAD_ABS_MARGIN, config.LOAD_HOLD_N)


async def tap_confirm(mon):
    """负载嫌疑后的确认（tap + seat）：
      1. 倒车 TAP_BACK_MM 松开物体（物体留在原地）；
      2. 低速前进："自由段"（还没碰到）-> "重新接触早段" -> "推进晚段"（再推约 TAP_SEAT_MM）。
    早段和晚段负载都要比自由段高出 TAP_MARGIN 才算确认。
    晚段很重要：物体若只是被推板**外侧**斜面碰到，继续直推时会滑开、负载回落 —— 那不是"在口袋里"。"""
    ctx.suspects += 1
    drive.brake()
    await wait(150)
    back = config.TAP_BACK_MM
    seat = config.TAP_SEAT_MM
    await straight(-back)
    await wait(150)
    d0 = drive.distance()
    free = []
    early = []
    late = []
    drive.drive(config.TAP_SPEED, 0)
    while True:
        s = await tick()
        trav = abs(drive.distance() - d0)
        if is_boundary(s):
            break
        x = load_sum()
        if 8 <= trav <= back * 0.5:
            free.append(x)
        elif back + 15 <= trav < back + seat * 0.5:
            early.append(x)
        elif trav >= back + seat * 0.6:
            late.append(x)
        if trav >= back + seat:
            break
        await wait(PERIOD)
    drive.brake()
    ok1, d1 = tap_verdict(free, early, config.TAP_MARGIN)
    ok2, d2 = tap_verdict(free, late, config.TAP_MARGIN)
    ok = ok1 and ok2
    ev("tap d_early={:.1f} d_late={:.1f} -> {}".format(d1, d2, "YES" if ok else "no"))
    if ok and free:
        ctx.load_base = sum(free) / len(free)
    return ok


async def carry_turn(deg):
    """推送模式下转向：前进中的弧线（物体被持续压在推板顶点），绝不原地转。"""
    if abs(deg) < 1:
        return "ok"
    a0 = ctx.odom.heading
    sgn = 1 if deg > 0 else -1
    drive.drive(config.CARRY_SPEED, sgn * config.CARRY_TURN_RATE)
    while abs(wrap180(ctx.odom.heading - a0)) < abs(deg):
        s = await tick()
        if s.marker == FINISH:
            drive.brake()
            return "finish"
        if is_boundary(s):
            drive.brake()
            return "white"
        await wait(PERIOD)
    drive.brake()
    return "ok"


async def turn_to(target):
    """转到绝对航向 target。运送中只能走前进弧线：物体一直被压在推板顶点，
    原地转会把物体甩出去（2026-11-17 仿真里捕获后第一次原地转就丢了）。"""
    d = wrap180(target - ctx.odom.heading)
    if abs(d) < 1.0:
        return "ok"
    if ctx.carrying:
        return await carry_turn(d)
    await rotate(d)
    return "ok"


def pick_diagonal():
    """随机反弹的新航向：已知场地轴向时选对角线方向（±BOUNCE_JITTER_DEG），否则返回 None。"""
    if ctx.axis is None:
        return None
    c = diagonal_choices(ctx.axis, ctx.odom.heading)
    if not c:
        return None
    h = c[random.randint(0, len(c) - 1)]
    j = config.BOUNCE_JITTER_DEG
    return h + random.randint(-j, j)


async def turn_for_next_leg():
    h = pick_diagonal()
    if h is None:
        await rotate(rand_sign() * random.randint(100, 170))
    else:
        await rotate(wrap180(h - ctx.odom.heading))


async def edge_peek():
    """搜索中每段碰边后：沿这条边走 PEEK_MS（已验证的巡线），由锯齿点测出这条边的方向，
    吸附到场地轴向（矩形：边 = axis + k*90），把累计的航向误差从里程计里扣掉。
    原地转很多次后航向误差会累积（3% 转角误差 × 十几次转向 ≈ 几十度），不修正就送不准。"""
    if ctx.axis is None or not config.EDGE_PEEK:
        return
    await straight(-config.SEEK_BACKOFF_MM)     # 与 edge_to_finish 相同的入口：先退再巡线
    ctx.edge_trace = []
    await follow(config.PEEK_MS, False)
    m = straight_run_heading(ctx.edge_trace)
    if m is None:
        return
    delta = axis_snap(m, ctx.axis)
    if abs(delta) <= config.PEEK_MAX_CORR:
        ctx.odom.correct_heading(delta)
        ctx.heading_fixes += 1
        ctx.heading_fix_sum += abs(delta)
        ev("heading fix {:.1f}".format(delta))


async def bounce():
    """随机反弹覆盖：直行到白边 -> 倒车 -> 原地转到新方向 -> 再直行。
    新方向优先取场地对角线方向（碰边入射角约 45°，轮子不会先于光斑越过白边）。
    直行中负载可疑 -> tap 确认；确认则返回 'capture'（物体在推板前方）。"""
    mon = new_monitor() if config.CAPTURE_MODE == "load" else None
    for leg in range(config.BOUNCE_MAX_LEGS):
        if mon is not None:
            mon.restart()
        r = await drive_until(config.SWEEP_SPEED, config.ARENA_DIAG_MM, False, mon)
        ev("leg", leg, r)
        if r == "suspect" or r == "stall":
            if r == "stall":
                await straight(-20)
            if await tap_confirm(mon):
                ctx.captures += 1
                ev3.speaker.beep(700, 150)
                return "capture"
            continue                        # 误报：沿当前朝向继续
        if r == "distance":
            await return_inside()
            continue
        await edge_peek()
        await straight(-config.SWEEP_END_BACK_MM)
        await turn_for_next_leg()
    return "done"


def marker_center():
    """色标中心估计：先剔掉距中位数 > MARKER_REJECT_MM 的离群点，再取均值。

    红点可能来自场地别的红色物体（或车身反光），单靠均值会被拉偏。
    """
    pts = ctx.marker_pts
    if len(pts) < config.MARKER_MIN_HITS:
        return None
    mx = sorted(p[0] for p in pts)[len(pts) // 2]
    my = sorted(p[1] for p in pts)[len(pts) // 2]
    keep = [p for p in pts
            if abs(p[0] - mx) <= config.MARKER_REJECT_MM and abs(p[1] - my) <= config.MARKER_REJECT_MM]
    if not keep:
        return None
    return (sum(p[0] for p in keep) / len(keep), sum(p[1] for p in keep) / len(keep))


def marker_wall(c=None):
    """Which arena wall the paper lies on: (axis index, bound, inward/along vectors).

    The marker scan records the wall family it was facing when it found red
    (ctx.marker_wall_k); without that, fall back to the nearest observed bound.
    """
    if ctx.boundary is None:
        return None
    c = marker_anchor() if c is None else c
    if c is None:
        return None
    axes = ctx.boundary.axes
    candidates = []
    for k in ((ctx.marker_wall_k,) if ctx.marker_wall_k is not None else (0, 1)):
        u, v = axes[k]
        q = u*c[0] + v*c[1]
        for side, b in ((0, ctx.boundary.bounds[k][0]), (1, ctx.boundary.bounds[k][1])):
            if b is not None:
                candidates.append((abs(q - b), k, side, b))
    if not candidates:
        return None
    d, k, side, b = min(candidates)
    if d > config.MARKER_REJECT_MM:
        return None
    axis = axes[k]
    # The extrema used by the fence can sit a little past the tape (an oblique
    # hit or an overshoot).  For the marker target use the median of the white
    # hits on that same wall instead.
    vals = []
    for p, h, kind in ctx.boundary_hits:
        if kind != "white" or ctx.boundary.axis_index(h) != k:
            continue
        value = dot(p, axis)
        if (side == 1 and value > 0) or (side == 0 and value < 0):
            vals.append(value)
    if vals:
        b = median(vals)
    v_in = axis if side == 0 else (-axis[0], -axis[1])
    v_along = axes[1-k]
    return dict(k=k, b=b, side=side, axis=axis, v_in=v_in, v_along=v_along,
                line_n=b if side == 0 else -b,
                inward_heading=wrap180(heading_of(v_in[0], v_in[1])),
                along_heading=wrap180(heading_of(v_along[0], v_along[1])))


def marker_target():
    """Target = centre of the part of the paper inside the arena.

    Along the wall it is the paper centre; across it, halfway between the inner
    edge of the white line (the arena boundary) and the paper's inner edge.  The
    target is never past the arena boundary.
    """
    c = marker_anchor()
    if c is None:
        return None, None
    w = marker_wall(c)
    if w is None:
        return c, dict(inner=0.0, along=0.0, extent=0.0, wall=None)
    vi, va = w["v_in"], w["v_along"]
    ns = [dot(p, vi) - w["line_n"] for p in ctx.marker_pts]
    aa = [dot(p, va) for p in ctx.marker_pts]
    inner = max(ns) if ns else 0.0
    if ctx.marker_inner_mm is not None:
        inner = ctx.marker_inner_mm
    inner = clamp(inner, 0.0, config.MARKER_SIDE_MM * 0.75 + 15.0)
    if ctx.marker_along_center is not None:
        along = ctx.marker_along_center
    elif aa:
        along = (min(aa) + max(aa)) / 2.0
    else:
        along = dot(c, va)
    base = (w["b"] * w["axis"][0], w["b"] * w["axis"][1])
    target = (base[0] + along*va[0] + 0.5*inner*vi[0],
              base[1] + along*va[1] + 0.5*inner*vi[1])
    return target, dict(inner=inner, along=along,
                        extent=ctx.marker_extent_mm or 0.0, wall=w)


def marker_edge_inward():
    """色标所在那条边的「朝场内」法向。

    不能用扫掠用的 ctx.axis：那是**扫地时起步的那条边**，和色标所在的边可能垂直，
    于是待命点会落到色标旁边，交付时变成沿着白边推（光斑先压到白带、物体离目标
    还差 150 mm 就判失败）。色标自己的那些点都在同一条边沿上，直接拟合它们。
    """
    c = marker_center()
    if ctx.boundary is not None and c is not None:
        x, y = c
        choices = []
        for k,(u,v) in enumerate(ctx.boundary.axes):
            lo,hi = ctx.boundary.limits(k)
            q = u*x+v*y
            choices.append((abs(q-lo), heading_of(u, v)))
            choices.append((abs(hi-q), wrap180(heading_of(u, v) + 180)))
        return min(choices)[1]
    pts = ctx.marker_pts
    if len(pts) < 3:
        return None
    fit = _fit_line(pts)
    if fit is None:
        return None
    edge = fit[0]
    # 场内方向：路径质心（机器人走过的位置）相对色标中心的投影为正的那一支
    cx = sum(p[0] for p in ctx.path) / len(ctx.path) if ctx.path else 0.0
    cy = sum(p[1] for p in ctx.path) / len(ctx.path) if ctx.path else 0.0
    mx = sum(p[0] for p in pts) / len(pts)
    my = sum(p[1] for p in pts) / len(pts)
    vx, vy = cx - mx, cy - my
    best = None
    for cand in (wrap180(edge + 90.0), wrap180(edge - 90.0)):
        rad = -cand * pi / 180.0
        d = vx * cos(rad) + vy * sin(rad)
        if best is None or d > best[1]:
            best = (cand, d)
    return best[0]


def compute_target():
    """由红纸的实测范围求交付目标点与场内待命点。

    目标 = 纸在场内那部分的中心：沿墙方向取纸中心，横向取"白线内沿 ↔ 纸内沿"
    的中点，永不越过白线内沿。红点不足时退回旧的中心估计。
    """
    target, info = marker_target()
    if target is None:
        ctx.target = None
        ctx.waypoint = None
        return
    ctx.target = target
    w = None if info is None else info.get("wall")
    if w is not None:
        inward = w["inward_heading"]
    else:
        inward = marker_edge_inward()
        if inward is None:
            inward = None if ctx.axis is None else wrap180(ctx.axis + INTO_ARENA * 90.0)
    if inward is None:
        ctx.waypoint = None
    else:
        ctx.waypoint = ahead(ctx.target[0], ctx.target[1], inward, config.APPROACH_STANDOFF_MM)
    if info["inner"] < 20.0:
        ev("marker inside part narrow: {:.0f} mm".format(info["inner"]))
    ev("marker target: along {:.0f} extent {:.0f} inner {:.0f} -> ({:.0f},{:.0f})".format(
        info["along"], info["extent"], info["inner"], ctx.target[0], ctx.target[1]))


async def map_marker():
    """（无自标定时）终点首次确认后继续沿边走 MAP_MS，求色标中心与场地轴向。"""
    await follow(config.MAP_MS, False)
    ax = straight_run_heading(ctx.edge_trace)
    if ax is None:
        await follow(config.MAP_MS, False)    # 可能刚好在拐角附近：再走一段
        ax = straight_run_heading(ctx.edge_trace)
    ctx.axis = ax                             # 仍拟合不出就保持 None：反弹改用随机转向
    compute_target()
    ev("marker map n={} axis={}".format(len(ctx.marker_pts), None if ax is None else int(ax)))


async def leave_wall(dist=120):
    """巡线结束后离开边：原地转向场内，再**向前**开走。
    不能直接倒车 —— 巡线时车头大多斜朝场内，倒车会往白线方向走（仿真里轮子因此越线）。"""
    if ctx.axis is not None:
        await rotate(wrap180(ctx.axis + INTO_ARENA * 90.0 - ctx.odom.heading))
    else:
        await rotate(INTO_ARENA * 90)
    await drive_until(config.SEEK_SPEED, dist)


async def calibrate_and_map():
    """终点确认后：场上转角自标定 + 色标定位（一次完成，约 30 s）。

      A0 = 找终点时这条边的方向（锯齿点拟合）；不够就再沿边走一小段；
      离开边 -> 原地转 SELFCAL_SPIN -> 正对这条边开回去 -> 沿边 SELFCAL_FOLLOW_MS（经过色标，同时记录色标点）-> 测 A1。
      矩形场地任何一条边 ≡ A0 (mod 90)：航向误差 err = (A1 - A0) 的 90° 残差 = 转过角度 × 比例误差。
      修正转角比例 k 和当前航向，并把"原地转之后"记录的位置（当前位置、色标点）绕原地转的位置旋转 err：
      err 是在原地转时产生的，之后的位移都按偏了 err 的航向积分。"""
    a0 = straight_run_heading(ctx.edge_trace)
    if a0 is None:
        await follow(config.MAP_MS // 2, False)
        a0 = straight_run_heading(ctx.edge_trace)
    if a0 is None or not config.SELF_CAL:
        await map_marker()
        return
    ctx.axis = a0
    inward = a0 + INTO_ARENA * 90.0
    r0 = ctx.odom.raw
    await rotate(wrap180(inward - ctx.odom.heading))
    r = await drive_until(config.SEEK_SPEED, config.SELFCAL_IN_MM)
    if r != "distance":
        compute_target()
        return
    await rotate(INTO_ARENA * config.SELFCAL_SPIN)
    pivot = (ctx.odom.x, ctx.odom.y)
    await rotate(wrap180(inward + 180.0 - ctx.odom.heading))
    r = await drive_until(config.SEEK_SPEED, config.SELFCAL_IN_MM + 200)
    if r != "white":
        compute_target()
        return
    await straight(-config.SEEK_BACKOFF_MM)
    ctx.edge_trace = []
    ctx.marker_pts = []                      # 色标点重新记录（原地转之后的坐标）
    await follow(config.SELFCAL_FOLLOW_MS, False)
    a1 = straight_run_heading(ctx.edge_trace)
    rot = ctx.odom.raw - r0
    err = None if a1 is None else -axis_snap(a1, a0)
    if err is None or abs(rot) < 300 or abs(err) > config.SELFCAL_MAX_ERR:
        ev("selfcal: skip")
        compute_target()
        return
    k = 1.0 - err / rot
    # DriveBase 航向偏大 err（顺时针）=> 积分出的位移被顺时针转了 err => 数学约定下逆时针转回 err
    ctx.marker_pts = [rotate_about(p, pivot, err) for p in ctx.marker_pts]
    ctx.odom.x, ctx.odom.y = rotate_about((ctx.odom.x, ctx.odom.y), pivot, err)
    ctx.odom.correct_heading(-err)
    ctx.odom.set_turn_scale(ctx.odom.k * k)
    ctx.turn_k = ctx.odom.k
    compute_target()
    ev("selfcal err={:.1f} rot={:.0f} k={:.4f} marker n={}".format(err, rot, ctx.odom.k, len(ctx.marker_pts)))


async def carry_goto(pt, lead=0.0, tol=25.0, max_ms=25000):
    """推送模式下走到 pt：纯追踪（一直前进，每 tick 朝目标方向修正转向率），不原地转。
    lead>0：让车前 lead 处的物体中心到达 pt。
    返回 'arrived'（到达且基本正对）/ 'missed'（到了但没对准或已经走过）/
         'finish'（光斑压到终点色标）/ 'white' / 'stall' / 'lost' / 'timeout'。"""
    ctx.phase = "deliver" if lead else "carry"
    t = 0
    whites = 0
    low = 0
    best = 1e9                                # 追踪过程中离目标最近的剩余距离
    k = config.PURSUIT_GAIN
    lim = config.CARRY_TURN_RATE
    while t < max_ms:
        s = await tick()
        if carry_lost():
            ev("carry lost: last press {} ms ago".format(ctx.now() - ctx.last_press))
            drive.brake()
            return "lost"
        rel, dist = ctx.odom.bearing_to(pt[0], pt[1])
        if lead == 0 and ctx.boundary is not None:
            # Fence the path to the waypoint along the direction we are about
            # to drive; checking the current heading alone aborts a leg that
            # starts beside the marker wall but heads inward.
            if geofence_mm(wrap180(ctx.odom.heading + rel)) <= \
                    config.CARRY_SPEED * PERIOD / 1000:
                drive.brake()
                return "lost"
        if dist - lead < best:
            best = dist - lead
        r = None
        if is_boundary(s):
            whites += 1
            if whites >= config.EDGE_CONFIRM_SAMPLES:
                r = "white"
        else:
            whites = 0
        if r is None:
            if ctx.stall_ms >= config.STALL_MS:
                r = "stall"
            elif dist - lead < tol:
                r = "arrived" if abs(rel) < 30 else "missed"
            elif abs(rel) > 100 and best < 80 and dist - lead > best + 30:
                r = "missed"                  # 已经接近过、又走远了：错过了
            elif ctx.load_base is not None and t > 400:
                if load_sum() < ctx.load_base + config.TAP_MARGIN * 0.5:
                    low += 1
                else:
                    low = 0
                if low >= config.CARRY_LOST_N:
                    r = "lost"
        if r is not None:
            drive.brake()
            return r
        rate = k * rel
        if rate > lim:
            rate = lim
        elif rate < -lim:
            rate = -lim
        drive.drive(config.CARRY_SPEED, rate)
        await wait(PERIOD)
        t += PERIOD
    drive.brake()
    return "timeout"


async def gyro_align(target):
    drive.brake()
    deadline = ctx.now() + 10000
    stable = 0
    while stable < 3:
        await tick()
        if ctx.target is not None:
            error, _ = ctx.odom.bearing_to(*ctx.target)
        else:
            error = wrap180(target - ctx.odom.heading)
        stable = stable + 1 if abs(error) <= 2 else 0
        if stable:
            drive.brake()
        else:
            drive.drive(min(config.CARRY_SPEED, abs(error)), clamp(2*error, -config.CARRY_TURN_RATE, config.CARRY_TURN_RATE))
        if ctx.now() > deadline:
            drive.brake()
            raise Abort("gyro alignment failed")
        await wait(PERIOD)
    drive.brake()


async def deliver():
    """推着物体去终点：先到场内待命点，再从场内正对色标直线推进，让**物体中心**停在目标点。
    返回 'marker' / 'odometry' / 'lost' / 'fail'。"""
    ctx.phase = "deliver"
    ctx.carrying = True
    if ctx.target is not None:
        for attempt in range(2):
            if ctx.waypoint is not None:
                r = await carry_goto(ctx.waypoint, 0.0, 60.0)
                ev("deliver waypoint:", r)
                if r in ("finish", "white", "lost"):
                    # 去待命点途中就压到色标/白边：说明是在边附近推到的物体，
                    # 物体（在光斑前方）很可能已经越过边线 —— 不声称交付，退回搜索
                    return "lost"
                if r not in ("arrived", "missed"):
                    break
            drive.brake()
            rel, _ = ctx.odom.bearing_to(ctx.target[0], ctx.target[1])
            await gyro_align(wrap180(ctx.odom.heading + rel))
            r = await carry_goto(ctx.target, config.OBJ_LEAD_MM, config.DELIVER_TOL_MM)
            ev("deliver target:", r, "left {:.0f}".format(
                ctx.odom.bearing_to(ctx.target[0], ctx.target[1])[1] - config.OBJ_LEAD_MM))
            if r == "white":
                # 光斑先压到白边了：物体中心离目标还有多远？很近就认，不近就退一步再推一次。
                left = ctx.odom.bearing_to(ctx.target[0], ctx.target[1])[1] - config.OBJ_LEAD_MM
                if left <= 45.0:
                    return "odometry"
                await straight(-70.0)
                r = await carry_goto(ctx.target, config.OBJ_LEAD_MM, config.DELIVER_TOL_MM)
                ev("deliver target (retry):", r)
            if r == "finish":
                return "marker"
            if r == "arrived":
                return "odometry"
            if r == "lost":
                return "lost"
            if r != "missed":
                break
    # 不再"推着物体沿边找色标"：仿真里那样做常把物体推出界、轮子越线。
    # 到不了目标就放弃本次交付（不声称成功），回到搜索。
    return "fail"


# -------------------------------------------------------------------
# Mission v3：陀螺航向 + 车道扫描 + 触碰捕获
#   【整段仅离线仿真验证，未上实机】见 docs/mission-v3.md
# -------------------------------------------------------------------
def median(values):
    v = sorted(values)
    return v[len(v) // 2] if v else None


def geofence_mm(heading=None):
    """Remaining travel before the plow front would reach an estimated wall.

    Empty search uses known walls only: an unobserved wall is found by the
    color sensor, because stopping at the conservative dimension prior would
    end every lane inside the arena. When carrying, the prior stays in the
    fence so an unobserved wall cannot swallow the object. `heading` lets a
    caller ask about the direction of travel rather than the current heading.
    """
    if not getattr(ctx, "odom_trusted", True):
        return 0.0
    if ctx.arena is not None:
        return geofence_grid(heading)
    if not ctx.use_fence or ctx.boundary is None:
        return 1e9
    h = ctx.odom.heading if heading is None else heading
    return ctx.boundary.clearance(ctx.odom.x, ctx.odom.y, h,
                                  config.PLOW_FRONT_MM, config.PLOW_TIP_HALF_MM,
                                  known_only=not ctx.carrying) - config.GEOFENCE_MARGIN_MM


def fence_reached(speed):
    """One tick of travel or less left before the plow front meets a wall."""
    return geofence_mm() <= speed * PERIOD / 1000.0


async def sweep_lane(target, carry, limit=None, speed=None):
    """沿一条车道保持航向直行。返回 (结果, 里程)：
    'white' 光斑到白边 | 'geofence' 推送围栏 | 'far' 车道长度上限 |
    'capture' 触碰捕获 | 'lost' 推送中物体丢了 | 'stall' 堵转。"""
    d0 = drive.distance()
    local = limit is not None
    limit = config.LANE_MAX_MM if limit is None else limit
    speed = config.SWEEP_SPEED if speed is None else speed
    while True:
        s = await tick()
        if ctx.captured and not ctx.carrying:
            drive.brake()
            return "capture", abs(drive.distance() - d0)
        if carry and carry_lost():
            drive.brake()
            return "lost", abs(drive.distance() - d0)
        d = abs(drive.distance() - d0)
        if is_boundary(s):
            drive.brake()
            if local:
                return "white", d
            if not carry:
                await square_on_line(target)
            await straight(-max(config.BACKOFF_MM, config.AXLE_TRACK_MM/2+30))
            return ("end" if d < config.LANE_END_MM else "white"), d
        if ctx.stall_ms >= config.STALL_MS:
            drive.brake()
            if not local:
                await unstall()
            return "stall", d
        if fence_reached(speed):
            drive.brake()
            return "geofence", d
        if d >= limit:
            drive.brake()
            return "far", d
        hold_heading(speed, target)
        await wait(PERIOD)


async def move_along_edge(dist, heading):
    """Parallel motion only off-white; stop on ANY white or plow geofence."""
    d0 = drive.distance()
    while abs(drive.distance() - d0) < dist:
        s = await tick()
        if ctx.captured and not ctx.carrying:
            drive.brake()
            return "capture"
        if ctx.carrying and carry_lost():
            drive.brake()
            return "lost"
        if ctx.stall_ms >= config.STALL_MS:
            drive.brake()
            await unstall()
            return "stall"
        if is_boundary(s) or fence_reached(config.SWEEP_SPEED):
            drive.brake()
            return "end"
        hold_heading(config.SWEEP_SPEED, heading)
        await wait(PERIOD)
    drive.brake()
    return "ok"


def _fit_line(pts):
    """最小二乘拟合一条直线，返回 (航向, 残差 rms, 跨度) 或 None。"""
    n = len(pts)
    if n < 3:
        return None
    mx = sum(p[0] for p in pts) / n
    my = sum(p[1] for p in pts) / n
    sxx = syy = sxy = 0.0
    for p in pts:
        dx, dy = p[0] - mx, p[1] - my
        sxx += dx * dx
        syy += dy * dy
        sxy += dx * dy
    if sxx + syy < 40.0 * 40.0:
        return None
    ang = 0.5 * atan2(2.0 * sxy, sxx - syy)
    ux, uy = cos(ang), sin(ang)
    if ux * (pts[-1][0] - pts[0][0]) + uy * (pts[-1][1] - pts[0][1]) < 0.0:
        ux, uy = -ux, -uy                # 方向取旧 -> 新（与行驶方向一致）
    rms = 0.0
    for p in pts:
        d = -(p[0] - mx) * uy + (p[1] - my) * ux     # 到拟合直线的垂距
        rms += d * d
    rms = (rms / n) ** 0.5
    span = abs((pts[-1][0] - pts[0][0]) * ux + (pts[-1][1] - pts[0][1]) * uy)
    return wrap180(heading_of(ux, uy)), rms, span


def wall_fit(min_pts=None, min_span=None, max_rms=6.0, pts=None):
    """用「压上白带的那些点」拟合墙线。返回 (航向, rms, 点数) 或 None。

    只取最近一段（从新点往回试后缀）：转角处会混进另一条墙的点，整段拟合会被带偏，
    从最新的点往回找第一段「真的在一条直线上」的即可。
    """
    if min_pts is None:
        min_pts = 3                 # 三点才能定一条线（edge_probe 每条边只采 EDGE_PROBE_N 个点）
    if min_span is None:
        min_span = 120.0
    pts = ctx.white_hits if pts is None else pts
    n = len(pts)
    if n < min_pts:
        return None
    for s in range(n - min_pts, -1, -1):
        sub = pts[s:]
        f = _fit_line(sub)
        if f is None:
            continue
        h, rms, span = f
        if rms <= max_rms and span >= min_span:
            return h, rms, len(sub)
    return None


def inward_dir(wall):
    """在 wall 的两个法向里挑朝场内那个：路径质心相对最近白点的方向。

    机器人每次都是"从场内撞上白带再退回来"，所以沿边的历史位置整体在场内一侧，
    质心 - 最近白点 就指向场内，投影到法向上取符号。
    """
    n = len(ctx.path)
    if n < 3 or ctx.last_white is None:
        return wrap180(wall + 90.0 * INTO_ARENA)
    cx = sum(p[0] for p in ctx.path) / n
    cy = sum(p[1] for p in ctx.path) / n
    vx = cx - ctx.last_white[0]
    vy = cy - ctx.last_white[1]
    best = None
    for cand in (wrap180(wall + 90.0), wrap180(wall - 90.0)):
        rad = -cand * pi / 180.0
        d = vx * cos(rad) + vy * sin(rad)
        if best is None or d > best[1]:
            best = (cand, d)
    return best[0]


async def lane_sweep(max_lanes, carry=False, adv_sign=1.0, want_marker=False):
    """从当前（第一条边的转角）出发做 boustrophedon 车道扫描。返回：
    'capture' / 'marker'（推送中扫到色标）/ 'covered'（沿边走到头）/ 'exhausted' / 'time'。

    几何（转角处）：墙线方向用「压上白带的那些点」拟合（它们都在同一条墙线上），
    车道走墙线的法向（朝场内），相邻车道沿墙线平移 LANE_SPACING_MM。
    转角正好是两条边的交线，直接开第一条车道会全程压在转角后那条边的白带上，所以要
    先沿墙线让开半个车道（也顺便退出白带）。
    朝场内那一侧用「路径质心相对最近白点」的方向判定，不依赖转角/边序号的符号假设。
    """
    ctx.phase = "lane"
    if ctx.axis is None:
        ctx.axis = wrap180(ctx.odom.heading)
    wall = ctx.axis
    lane_dir = inward_dir(wall)
    advance = wall if adv_sign > 0 else wrap180(wall + 180.0)
    ctx.lane_dir = lane_dir
    ev("lane frame: wall={:.0f} lane={:.0f} adv={:.0f} hits={}".format(
        wall, lane_dir, advance, len(ctx.white_hits)))
    turn90 = wrap180(advance - lane_dir)
    if not carry:
        await straight(-config.BACKOFF_MM)               # 从白带里退出来
    # 先沿车道方向彻底离开白带（最多 LANE_CLEAR_MM）；还是白的说明这个方向朝场外，
    # 掉头再试一次 —— 转角上超调时车常常已经跑到白带外面了。
    for attempt in range(2):
        await turn_to(lane_dir)
        d0 = drive.distance()
        clean = 0
        while abs(drive.distance() - d0) < config.LANE_CLEAR_MM:
            s = await tick()
            clean = 0 if is_boundary(s) else clean + 1
            if clean >= config.EDGE_CONFIRM_SAMPLES:
                break
            hold_heading(config.SWEEP_SPEED, lane_dir)
        drive.brake()
        if clean >= config.EDGE_CONFIRM_SAMPLES:
            break
        ev("lane start: still on white, flip (try {})".format(attempt + 1))
        lane_dir = wrap180(lane_dir + 180.0)
        turn90 = wrap180(advance - lane_dir)
        ctx.lane_dir = lane_dir
    await turn_to(advance)
    await move_along_edge(config.LANE_SPACING_MM / 2.0, advance)
    await turn_to(lane_dir)
    dirn = 1.0
    # 扫掠必须能自己停下来：沿墙方向的长度最多是场地长边（先验 [TBD]），
    # 而且连续两条车道一次白都没见到就说明已经扫出场地了。
    max_adv = max(config.ARENA_INTERIOR_W_MM, config.ARENA_INTERIOR_H_MM)
    cap = int(max_adv / config.LANE_SPACING_MM) + 1
    if max_lanes > cap:
        max_lanes = cap
    adv = 0.0
    far_run = 0
    for k in range(max_lanes):
        target = lane_dir if dirn > 0 else wrap180(lane_dir + 180.0)
        r, d = await sweep_lane(target, carry)
        ctx.lane_log.append(("+" if dirn > 0 else "-", r, int(d)))
        ev("lane", k, ("+" if dirn > 0 else "-"), r, int(d),
           "at ({:.0f},{:.0f})".format(ctx.odom.x, ctx.odom.y))
        if r == "capture":
            return "capture"
        if r == "lost":
            # 运送中丢了物体：倒车、放弃这次携带，然后照常平移去下一条车道继续扫。
            # （不能只翻方向就 continue —— 那样 adv 不增加，车会在原地来回打圈到超时。）
            ev("carry lost at lane {} -> drop and keep sweeping".format(k))
            await straight(-config.BACKOFF_MM)
            ctx.carrying = False
            ctx.captured = False
            ctx.pressed_n = 0
        if r == "end":
            ev("sweep: lane {} starts on white -> this wall ends here".format(k))
            ctx.sweep_adv_dir = advance
            ctx.sweep_adv_mm = adv
            return "covered"
        if r == "white":
            far_run = 0
            await straight(-config.BACKOFF_MM)     # 运送中见白：立即刹住并倒车
        elif r != "lost":
            far_run += 1 if r == "far" else 0
            if far_run >= 1:
                # 车道从场内出发必然在 LANE_MAX_MM 之内撞到对面的白带；一次白都没见到
                # 只可能是"朝场外开"，立刻收手（否则一条车道就开出去 1.6 m）。
                ev("sweep: no white in lane {} -> heading out of the arena".format(k))
                ctx.sweep_adv_dir = advance
                ctx.sweep_adv_mm = adv
                return "covered"
            await straight(-config.BACKOFF_MM)
        if (carry or want_marker) and marker_seen():
            return "marker"
        # 沿墙平移一个车道宽度。必须显式转向 advance 方向再走：车道方向每轮翻转，
        # 用固定的 ±90 转向会在相邻两条车道之间来回走（原地打圈）。
        await turn_to(advance)
        r2 = await move_along_edge(config.LANE_SPACING_MM, advance)
        if r2 == "capture":
            return "capture"
        if r2 == "end":
            ev("sweep: corner crossed while advancing after lane {}".format(k))
            ctx.sweep_adv_dir = advance
            ctx.sweep_adv_mm = adv
            return "covered"
        if r2 == "covered":
            ev("sweep covered after", k, "lanes")
            return "covered"
        if r2 == "lost":
            ev("lost while moving along edge")
        dirn = -dirn
        nxt = lane_dir if dirn > 0 else wrap180(lane_dir + 180.0)
        await turn_to(nxt)
        adv += config.LANE_SPACING_MM
        if adv >= max_adv:
            ev("sweep: advance {:.0f}mm reached the arena extent".format(adv))
            ctx.sweep_adv_dir = advance
            ctx.sweep_adv_mm = adv
            return "covered"
    ctx.sweep_adv_dir = advance
    ctx.sweep_adv_mm = adv
    return "exhausted"


async def go_capture(pt):
    """走到记下的物体位置，重新把轮胎收进推板。返回 'captured' / 'failed'。

    捕获时如果还不知道色标在哪，就把物体记在里程计坐标里、退回场内继续扫色标；
    等色标找到了再回来按记下的位置重新收一次 —— 比"推着物体满场找色标"稳：
    推着物体转弯时轮胎很容易从 V 口掉出来（实测每条车道都 lost）。
    """
    ctx.captured = False
    ctx.pressed_n = 0
    for attempt in range(3):
        rel, dist = ctx.odom.bearing_to(pt[0], pt[1])
        await turn_to(wrap180(ctx.odom.heading + rel))
        r = await drive_until(config.SWEEP_SPEED, max(150.0, dist + 100.0))
        if ctx.captured:
            ev("re-capture at attempt", attempt, "dist {:.0f}".format(dist))
            return "captured"
        ev("re-capture", attempt, "->", r, "dist {:.0f}".format(dist))
        await straight(-60.0)
        await rotate(20.0 if attempt % 2 == 0 else -20.0)
    return "failed"


async def return_arc(stage, heading):
    """Reach a staging pose with forward motion and the live plow fence."""
    deadline = ctx.now() + 30000
    while ctx.now() < deadline:
        sample = await tick()
        error, dist = ctx.odom.bearing_to(*stage)
        aim_error = wrap180(heading - ctx.odom.heading)
        if dist <= 40 and abs(aim_error) <= 12:
            drive.brake()
            return True
        if is_boundary(sample) or ctx.stall_ms >= config.STALL_MS or ctx.captured:
            break
        # Approach the staging line from behind. Within one turn radius,
        # blend toward its final heading rather than orbiting the waypoint.
        if dist < 70 and abs(aim_error) < 65:
            error = aim_error
        rate = clamp(2 * error, -config.CARRY_TURN_RATE, config.CARRY_TURN_RATE)
        speed = min(config.SWEEP_SPEED, max(9, 38 - abs(error) * 0.35))
        if fence_reached(speed) or geofence_mm(ctx.odom.heading + rate * PERIOD / 1000) <= speed * PERIOD / 1000:
            break
        drive.drive(speed, rate)
        await wait(PERIOD)
    drive.brake()
    return False


async def recover_parked(point, heading):
    """Try the remembered line, then adjacent search lanes around the tyre."""
    # The marker probes end at the wall with the fence off. If the plow is past
    # the fence line, every fenced return arc below would stop on its first tick
    # and recovery would give up without moving: reverse out first.
    room = geofence_mm()
    if room < config.RECOVER_FENCE_ROOM_MM:
        await straight(-min(config.RECOVER_BACKOUT_MAX_MM, config.RECOVER_FENCE_ROOM_MM - room))
    for offset in (0, -config.LANE_SPACING_MM, config.LANE_SPACING_MM):
        ctx.phase = "reacquire" if offset == 0 else "reacquire_sweep"
        ctx.captured = False
        ctx.pressed_n = 0
        target = ahead(*point, heading, 0, offset)
        stage = ahead(*target, heading, -250)
        # Line up using a lead-in to the staging point. It is optional:
        # there may be no room for it next to a wall.
        lead_in = ahead(*stage, heading, -100)
        if geofence_mm(heading) > 100:
            await return_arc(lead_in, heading)
        staged = not ctx.captured and await return_arc(stage, heading)
        if staged:
            # Sweep along this line no farther than 200 mm beyond the tyre.
            end = ahead(*target, heading, 200)
            remaining = dot((end[0] - ctx.odom.x, end[1] - ctx.odom.y),
                            ahead(0, 0, heading, 1))
            await sweep_lane(heading, False, limit=remaining,
                             speed=min(35, config.SWEEP_SPEED))
        if ctx.captured and not fence_reached(config.CARRY_SPEED) and await seat_ok(geofence=True):
            ev("parked tyre recaptured", offset)
            return True
        ctx.captured = False
        ctx.pressed_n = 0
    ev("parked tyre not recovered, resume normal lane sweep")
    return False


async def measure_marker():
    """Measure the paper's along-wall extent and inward edge with local probes.

    A scan hit only gives one point.  Probe perpendicular to the wall at small
    along-wall steps: red means the probe line crosses the paper, white means it
    lands beside it.  Bisect each edge, then keep the red onsets (the paper's
    inner edge) and the measured along interval.
    """
    ctx.phase = "marker_probe"
    w = marker_wall()
    if w is None or not ctx.marker_pts:
        ev("marker measure: no wall estimate")
        return
    vi, va = w["v_in"], w["v_along"]
    line_n = w["line_n"]
    ev("marker wall k={} b={:.0f} line_n={:.0f} bounds={}".format(
        w["k"], w["b"], line_n, ctx.boundary.bounds))
    face = wrap180(w["inward_heading"] + 180.0)
    along_h = w["along_heading"]
    clear = max(80.0, config.MARKER_SIDE_MM * 0.8 + 40.0)
    step = config.MARKER_PROBE_STEP_MM
    max_steps = int((config.MARKER_SIDE_MM * 1.5 + 100.0) / step) + 2
    a_cur = None
    rows = []
    inner = []

    async def probe_at(a_target):
        nonlocal a_cur
        if a_cur is None:
            await turn_to(face)
            n_cur = dot((ctx.odom.x, ctx.odom.y), vi) - line_n
            await straight(-(clear - n_cur))
            a_cur = dot((ctx.odom.x, ctx.odom.y), va)
        delta = a_target - a_cur
        if abs(delta) > 1.0:
            await turn_to(along_h)
            await straight(delta)
            await turn_to(face)
        a_cur = a_target
        n_cur = dot((ctx.odom.x, ctx.odom.y), vi) - line_n
        if abs(n_cur - clear) > 25.0:
            await straight(-(clear - n_cur))
        a_act = dot((ctx.odom.x, ctx.odom.y), va)
        ctx.boundary_kind = None
        # Limit the axle to the estimated line, even if colour is missed.
        n_cur = dot((ctx.odom.x, ctx.odom.y), vi) - line_n
        d0 = drive.distance()
        r = await drive_until(config.SWEEP_SPEED, max(0, n_cur - config.SENSOR_OFFSET_MM))
        kind = ctx.boundary_kind if r in ("white", "capture") else None
        if kind == "red" and ctx.boundary_hits:
            inner.append(dot(ctx.boundary_hits[-1][0], vi) - line_n)
        await straight(-max(drive.distance() - d0, config.AXLE_TRACK_MM/2 + 30))
        rows.append((a_act, kind))
        return kind, a_act

    a0 = sum(dot(p, va) for p in ctx.marker_pts) / len(ctx.marker_pts)
    kind, a_act = await probe_at(a0)
    if kind != "red":
        for off in (step, -step, 2*step, -2*step):
            kind, a_act = await probe_at(a0 + off)
            if kind == "red":
                break
    if kind != "red":
        ev("marker measure: no red at hit")
        return
    centre = a_act
    for direction in (1.0, -1.0):
        a = centre
        miss = 0
        for _ in range(max_steps):
            a += direction * step
            kind, a_act = await probe_at(a)
            if kind == "red":
                miss = 0
            else:
                miss += 1
                if miss >= 2:
                    break
    reds = [a for a, k in rows if k == "red"]
    whites = [a for a, k in rows if k == "white"]
    if not reds:
        ev("marker measure: no red probes")
        return
    a_lo, a_hi = min(reds), max(reds)

    async def bisect(lo, hi, red_at_hi):
        for _ in range(3):
            mid = (lo + hi) / 2.0
            kind, a_act = await probe_at(mid)
            if (kind == "red") == red_at_hi:
                hi = a_act
            else:
                lo = a_act
        return (lo + hi) / 2.0

    left_out = [a for a in whites if a < a_lo]
    right_out = [a for a in whites if a > a_hi]
    left_edge = await bisect(max(left_out), a_lo, True) if left_out else a_lo
    right_edge = await bisect(a_hi, min(right_out), False) if right_out else a_hi
    n_inner = max(inner) if inner else None
    ctx.marker_along_center = (left_edge + right_edge) / 2.0
    ctx.marker_extent_mm = right_edge - left_edge
    ctx.marker_inner_mm = n_inner
    ev("marker measured: along {:.0f} extent {:.0f} inner {} (probes {})".format(
        ctx.marker_along_center, ctx.marker_extent_mm,
        "none" if n_inner is None else "{:.0f}".format(n_inner), len(rows)))


def park_point():
    """A safe interior point (centre of the estimated boundary rectangle)."""
    if ctx.boundary is None:
        return None
    u0, u1 = ctx.boundary.limits(0)
    v0, v1 = ctx.boundary.limits(1)
    u = (u0 + u1) / 2.0
    v = (v0 + v1) / 2.0
    ax0, ax1 = ctx.boundary.axes
    return (u*ax0[0] + v*ax1[0], u*ax0[1] + v*ax1[1])


async def marker_search(turn_away=True):
    """Find the colour marker while the object is parked elsewhere.

    The plow fence keeps the sensor ~140 mm inside a wall, but the marker is a
    60 mm strip against the wall, so a fence-limited lane never sees it. With no
    object in front the plow may cross the tape, so disable the fence and first
    walk the perimeter at ~60 mm standoff; only if that misses, sweep both arena
    orientations as a fallback.
    """
    initial_axis = ctx.axis
    # Turn away from the parked object: the nearest wall in the carry heading
    # may lie beyond it, and driving to that wall would shove it out.
    if turn_away and ctx.object_pt is not None:
        await rotate(180)
    ctx.use_fence = False
    try:
        ctx.captured = False
        ctx.pressed_n = 0
        r = await edge_walk(config.EDGE_WALK_MS, step_mm=config.MARKER_SCAN_STEP_MM,
                            backoff_mm=config.MARKER_SCAN_BACKOFF_MM,
                            fence=False, want_marker=True)
        ev("marker perimeter scan:", r, "marker", marker_center())
        if marker_seen():
            await measure_marker()
            return "marker"
        for turn in range(2):
            ctx.axis = wrap180(initial_axis + 90.0 * turn)
            for sign in (1.0, -1.0):
                ctx.captured = False
                ctx.pressed_n = 0
                r = await lane_sweep(config.LANE_MAX_COUNT, False, sign, want_marker=True)
                ev("marker search:", turn, sign, r, "marker", marker_center())
                if marker_seen():
                    await measure_marker()
                    return "marker"
    finally:
        ctx.use_fence = True
        ctx.axis = initial_axis
        ctx.scan_wall_k = None
    return "none"


async def seat_ok(ms=400, geofence=False):
    """Creep forward and require the touch to stay pressed: a graze is not a capture."""
    for _ in range(int(ms / PERIOD)):
        sample = await tick()
        if (geofence and (is_boundary(sample) or fence_reached(config.CARRY_SPEED))) or not await read_touch():
            drive.brake()
            return False
        drive.drive(config.CARRY_SPEED, 0)
        await wait(PERIOD)
    drive.brake()
    return True


async def after_capture(mode):
    """Confirm a normal capture, then find the marker and deliver."""
    ctx.captured = True
    if mode == "capture":
        ev3.speaker.beep(900, 200)
        return "CAPTURED (touch, unverified)"
    if not await seat_ok():
        ev("capture did not stay seated")
        ctx.captured = False
        ctx.pressed_n = 0
        return "retry"
    if not marker_seen():
        # Carry the object to a safe interior point first: the close boundary
        # scan would otherwise shove a parked object through the paper/tape.
        ev("marker unknown -> park the object in the middle")
        pt = park_point()
        if pt is not None:
            ctx.carrying = True
            rp = await carry_goto(pt, config.OBJ_LEAD_MM, 60.0)
            ev("park carry:", rp, "at ({:.0f},{:.0f})".format(ctx.odom.x, ctx.odom.y))
            if rp in ("lost", "white"):
                ctx.carrying = False
                ctx.captured = False
                ctx.pressed_n = 0
                return "retry"
            ctx.object_pt = ahead(ctx.odom.x, ctx.odom.y, ctx.odom.heading, config.OBJ_LEAD_MM)
        else:
            ctx.object_pt = ahead(ctx.odom.x, ctx.odom.y, ctx.odom.heading, config.OBJ_LEAD_MM)
        ctx.carrying = False
        ctx.captured = False
        ctx.pressed_n = 0
        await straight(-config.BACKOFF_MM)
        r = await marker_search()
        if not marker_seen():
            return "END captured but marker unknown (" + r + ")"
        how = await go_capture(ctx.object_pt)
        ev("re-capture:", how)
        if how != "captured" or not await seat_ok():
            ctx.captured = False
            ctx.carrying = False
            ctx.pressed_n = 0
            return "retry"
    return await deliver_capture()


async def deliver_capture():
    compute_target()
    if ctx.target is None:
        return "END captured, no target"
    ev("target", ctx.target, "marker", marker_center())
    how = await deliver()
    ev("deliver:", how)
    if how in ("lost", "fail"):
        if how == "lost":
            ctx.lost_objects += 1
        ctx.carrying = False
        ctx.captured = False
        ctx.pressed_n = 0
        await straight(-config.BACKOFF_MM)
        return "retry"
    if not await grid_release_delivered():
        return "DELIVERY_UNCONFIRMED (release blocked)"
    # 机器人看不见物体：这是"按计划完成交付"，不是"确认物体落在色标上"
    return "DELIVERED (unverified, check by eye)"


async def edge_walk(max_ms, step_mm=None, backoff_mm=None, fence=True, want_marker=False):
    """Map perimeter with normal approaches and backed-off parallel moves.

    Each leg stops at the plow geofence, or at white when fence=False. A touched
    object is parked and left. backoff_mm controls the standoff for the parallel
    leg; the marker scan uses a small one so the spot passes over the marker band.
    """
    ctx.phase = "marker_scan" if want_marker else "edge_walk"
    step = config.EDGE_WALK_MM if step_mm is None else step_mm
    face = min((wrap180(ctx.axis + 90*k) for k in range(4)),
               key=lambda h: abs(wrap180(h-ctx.odom.heading)))
    deadline = ctx.now() + max_ms
    corners = 0
    if backoff_mm is None:
        backoff = max(config.BACKOFF_MM, config.AXLE_TRACK_MM / 2 + 30)
    else:
        backoff = backoff_mm
    while ctx.now() < deadline and corners < 5 and not (
            want_marker and marker_seen()):
        if ctx.boundary is not None:
            ctx.scan_wall_k = ctx.boundary.axis_index(face)
        await turn_to(face)
        r = await drive_until(config.SWEEP_SPEED, config.EDGE_PROBE_MM, geofence=fence)
        ev("edge walk: face {:.0f} {}".format(face, r))
        if r == "white" and not (want_marker and marker_seen()):
            await square_on_line(face)
        if want_marker and marker_seen():
            return "marker"
        if r == "capture":
            # A touched object is the latest known object position, even while
            # only looking for the marker (the parked one may have been nudged).
            ctx.object_pt = ahead(ctx.odom.x, ctx.odom.y, ctx.odom.heading, config.OBJ_LEAD_MM)
            ctx.captured = False
            ctx.pressed_n = 0
            # The marker scan's 40 mm standoff would leave the touched tyre inside
            # the plow for the turn below; back off like every other tyre drop.
            await straight(-max(0.0, config.BACKOFF_MM - backoff))
        elif r not in ("white", "geofence"):
            return r
        await straight(-backoff)
        along = wrap180(face + 90)
        await turn_to(along)
        r = await drive_until(config.SWEEP_SPEED, step, geofence=fence)
        ev("edge walk: along {:.0f} {}".format(along, r))
        if want_marker and marker_seen():
            return "marker"
        if r == "capture":
            ctx.object_pt = ahead(ctx.odom.x, ctx.odom.y, ctx.odom.heading, config.OBJ_LEAD_MM)
            ctx.captured = False
            ctx.pressed_n = 0
            await straight(-config.BACKOFF_MM)
        if r in ("white", "geofence"):
            await straight(-backoff)
            face = along
            corners += 1
            ev("edge walk corner", corners, r)
    return "mapped" if corners >= 5 else "time"


async def edge_probe(n=3):
    """在离边 BACKOFF 的场内侧采三个白带点，量出这条边的方向。

    不能靠"沿边巡线 + 航向平均"：光斑只前伸 20 mm、半轮距 57 mm，贴边巡线时内侧轮心
    必然越出白带（仿真实测 56 mm，等于半辆车掉到场外）。

    做法：1) 直行撞白 -> P1；2) 倒车后转 EDGE_PROBE_TURN_DEG 再撞 -> P2；3) 沿边平移 SHIFT
    再转回垂直撞 -> P3。三点拟合。试过"全部垂直撞"（平移代替转向）：第二撞的平移方向由
    h_hit 推出来，h_hit 不垂直时第二次撞的点就不在同一条边上，定出来的轴反而更差
    （实测 8 seeds 只有 1 个成功），所以保留斜撞那一撞。
    """
    ctx.phase = "edge_probe"
    ctx.white_hits = []          # 只要这次采样的点：之前寻边阶段的点是别的边/乱转时采的
    r = await drive_until(config.SWEEP_SPEED, config.EDGE_PROBE_MM)
    if r != "white":
        ev("edge probe 0 ->", r)
        return r
    h_hit = wrap180(ctx.odom.heading)
    await straight(-config.EDGE_PROBE_BACKOFF_MM)
    if n >= 2:
        await rotate(config.EDGE_PROBE_TURN_DEG)
        r = await drive_until(config.SWEEP_SPEED, config.EDGE_PROBE_MM)
        if r != "white":
            ev("edge probe 1 ->", r)
            return r
        await straight(-config.EDGE_PROBE_BACKOFF_MM)
    if n >= 3 and len(ctx.white_hits) >= 2:
        a, b = ctx.white_hits[-2], ctx.white_hits[-1]
        edge = wrap180(heading_of(b[0] - a[0], b[1] - a[1]))
        if abs(wrap180(edge - h_hit)) > 90.0:
            edge = wrap180(edge + 180.0)
        await turn_to(edge)
        await drive_until(config.SWEEP_SPEED, config.EDGE_PROBE_SHIFT_MM)
        # 转回"朝白带"的方向：edge 的两个垂直方向里更接近 h_hit 的那个
        c1 = wrap180(edge + 90.0)
        c2 = wrap180(edge - 90.0)
        face = c1 if abs(wrap180(c1 - h_hit)) < abs(wrap180(c2 - h_hit)) else c2
        await turn_to(face)
        r = await drive_until(config.SWEEP_SPEED, config.EDGE_PROBE_MM)
        if r != "white":
            ev("edge probe 2 ->", r)
            return r
        await straight(-config.EDGE_PROBE_BACKOFF_MM)
    return "white"


async def run_v3(mode):
    """v3 主流程：起步 -> 寻边 -> 采样定场地轴向 -> 车道扫描 -> 触碰捕获 -> 交付。

    不做"转角检测"（follower 在刚上边时会乱转十几秒，任何航向突变都不能当转角），
    也不贴边巡线（光斑 20 mm / 半轮距 57 mm 的几何下内侧轮必然越出白带）。
    改为在边上采样三个点拟合出这条边的方向，然后从边上起扫；
    正向扫到底再反向扫一遍，补上起点身后那条还没扫到的窄条。
    """
    if not ctx.sense.marker_enabled:
        ev("WARN: no marker sensing (SENSE_MODE reflection)")
    ctx.phase = "seek"
    await start_check()
    parked = None
    while True:
        r = await seek_edge(False)
        if r == "edge":
            break
        if r == "capture":
            if mode != "full":
                return "CAPTURED (touch, unverified)"
            if not ctx.sense.marker_enabled:
                return "FAIL full needs markers (SENSE_MODE rgb + SIGNATURES)"
            # During initial seek no usable boundary model exists yet.
            parked = await park_early_capture()
            continue
        if r == "finish":
            return "END finish before edge"
        ev("seek retry with a new heading")
        await rotate(random.randint(90, 180) * rand_sign())
    if mode == "full" and not ctx.sense.marker_enabled:
        return "FAIL full needs markers (SENSE_MODE rgb + SIGNATURES)"
    r = await edge_probe(config.EDGE_PROBE_N)
    ev("edge probe:", r, "hits", len(ctx.white_hits))
    if ctx.captured and mode == "capture":
        return await after_capture(mode)
    if ctx.captured:
        ctx.object_pt = ahead(ctx.odom.x, ctx.odom.y, ctx.odom.heading, config.OBJ_LEAD_MM)
        ctx.captured = False
        ctx.pressed_n = 0
        await straight(-config.BACKOFF_MM)
    face = ctx.boundary_hits[-1][1] if ctx.boundary_hits else ctx.odom.heading
    fit = wall_fit(min_pts=3, min_span=60.0, pts=ctx.white_hits[-config.EDGE_PROBE_N - 1:])
    if fit is not None:
        ctx.axis = orient_axis(fit[0], face)
        ctx.axis_certain = True
        ev("axis from probe: {:.0f} rms={:.1f} pts={}".format(ctx.axis, fit[1], fit[2]))
    else:
        # Near a corner the probe can hit the perpendicular wall, so a line fit
        # fails. Cluster the hits along candidate arena axes instead.
        axis = fit_axis([p for p, _, _ in ctx.boundary_hits[-12:]], face)
        if axis is not None:
            ctx.axis = axis
            ctx.axis_certain = True
            ev("axis from clusters: {:.0f} (probe weak, pts={})".format(
                ctx.axis, len(ctx.white_hits)))
        else:
            ctx.axis = wrap180(face + 90.0)
            ev("axis from heading: {:.0f} (probe weak, pts={})".format(
                ctx.axis, len(ctx.white_hits)))
        f3 = _fit_line(ctx.white_hits[-3:]) if len(ctx.white_hits) >= 3 else None
        for i, p in enumerate(ctx.white_hits[-4:]):
            ev("  hit", i, "({:.0f},{:.0f})".format(p[0], p[1]))
        if f3 is not None:
            ev("  last fit rms={:.1f} span={:.0f}".format(f3[1], f3[2]))
    ctx.boundary = Boundary(ctx.axis, config.ARENA_INTERIOR_W_MM, config.ARENA_INTERIOR_H_MM)
    for point, heading, _kind in ctx.boundary_hits:
        ctx.boundary.observe(point, heading)
    ev("boundary estimates", ctx.boundary.bounds)
    ev("sweep frame: wall={:.0f} hits={}".format(ctx.axis, len(ctx.white_hits)))
    if mode == "sweep":
        n = await lane_sweep(config.SWEEP_PREVIEW_LANES, False, 1.0)
        compute_target()
        ev("sweep:", n, "marker", marker_center(), "axis", ctx.axis)
        return "END sweep {} marker={} lanes={}".format(
            n, marker_center(), len(ctx.lane_log))
    if parked is not None:
        point, heading = parked
        # The normal probe may have passed the parked tyre again.
        if ctx.object_pt is None:
            ctx.object_pt = point
        if not marker_seen():
            await marker_search(turn_away=False)
        if marker_seen():
            if await recover_parked(ctx.object_pt, heading):
                result = await deliver_capture()
                if result != "retry":
                    return result
        else:
            ev("parked tyre: marker not yet found, resume sweep")
    # No perimeter walk before the object search: it would shove an interior
    # object against a wall before we ever try to capture it. The marker gets
    # its own close perimeter scan after a capture.
    empty_sweeps = 0
    initial_axis = ctx.axis
    while empty_sweeps < 3:
        ctx.axis = wrap180(initial_axis + 90 * (empty_sweeps % 2))
        captured = False
        for sign in (1.0, -1.0):
            r = await lane_sweep(config.LANE_MAX_COUNT, False, sign)
            if r == "capture":
                result = await after_capture(mode)
                if result != "retry":
                    return result
                captured = True
                empty_sweeps = 0
                break
            if sign > 0 and ctx.sweep_adv_mm >= config.LANE_SPACING_MM:
                back = wrap180(ctx.sweep_adv_dir + 180)
                await turn_to(back)
                rr = await move_along_edge(ctx.sweep_adv_mm, back)
                if rr == "capture":
                    result = await after_capture(mode)
                    if result != "retry":
                        return result
                    captured = True
                    empty_sweeps = 0
                    break
        if not captured:
            empty_sweeps += 1
            ev("empty sweep", empty_sweeps, "rotate lanes 90 degrees")
    ev("object not found")
    return "END object not found"



# ===================================================================
# Mission v4: grid sweep (config.SEARCH_STRATEGY = "grid")
#   Offline (simulation) only. See docs/sweep-generality.md.
#   Localize by line squaring (first wall + perpendicular wall = start corner),
#   boustrophedon lanes that end at the plow geofence (white under a spot is an
#   emergency brake only), squaring at lane ends for heading/position, lane
#   changes that never swing the plow over a line, capture -> deliver or carry
#   along the walls to find the marker, loss -> local spiral.
# ===================================================================
BASE_MM = config.SENSOR_LATERAL_MM - config.SENSOR_RIGHT_LATERAL_MM


def vec(h):
    """Unit vector of DriveBase heading h in the odometry frame."""
    return ahead(0.0, 0.0, h, 1.0)


def seat_point():
    """Estimated tyre centre when it sits in the plow."""
    o = ctx.odom
    return ahead(o.x, o.y, o.heading, config.OBJ_LEAD_MM)


# ---------------------------------------------------------- event log
def emit(*parts):
    """Queue one telemetry line (bounded; the oldest line is dropped and
    counted when full). Printed by flush_log, never between a sensor sample
    and the decision taken on it."""
    q = ctx.out_q
    if len(q) >= config.GRID_LOG_QUEUE:
        drop = 0
        for i in range(len(q)):
            tag = q[i][0]
            if tag == "POSE" or tag.startswith("  trace"):
                drop = i
                break
        q.pop(drop)
        ctx.log_drops += 1
    q.append(parts)


def flush_log():
    """Print queued telemetry while the robot is stopped."""
    q = ctx.out_q
    for parts in q:
        print(*parts)
    q.clear()


def frame_xy(x, y):
    """Odometry (x, y) -> start-corner frame, integer mm."""
    f = ctx.frame
    dx = x - f[0]
    dy = y - f[1]
    return int(dx * f[2] + dy * f[3]), int(dx * f[4] + dy * f[5])


def frame_heading(h):
    """DriveBase heading -> degrees counter-clockwise from the corner +x axis."""
    return int(wrap180(-h - ctx.frame[6]))


def log_xy(tag, x, y, t=None):
    if not ctx.grid_log:
        return
    if ctx.frame is None:
        ctx.log_buf.append((tag, ctx.now() if t is None else t, x, y))
        if len(ctx.log_buf) > 80:
            ctx.log_buf.pop(0)
        return
    X, Y = frame_xy(x, y)
    emit(tag, ctx.now() if t is None else t, X, Y)


def log_pose():
    o = ctx.odom
    t = ctx.now()
    if ctx.frame is None:
        ctx.pose_buf.append((t, o.x, o.y, o.heading))
        if len(ctx.pose_buf) > 400:
            ctx.pose_buf.pop(0)
        return
    X, Y = frame_xy(o.x, o.y)
    emit("POSE", t, X, Y, frame_heading(o.heading))
    mark_coverage()


def log_arena():
    a = ctx.arena
    if not ctx.grid_log or ctx.frame is None or a is None:
        return
    lo0, hi0 = a.limits(0)
    lo1, hi1 = a.limits(1)
    if lo0 is None or lo1 is None:
        return
    xs = []
    ys = []
    for u in (lo0, hi0):
        for v in (lo1, hi1):
            X, Y = frame_xy(u * a.axes[0][0] + v * a.axes[1][0], u * a.axes[0][1] + v * a.axes[1][1])
            xs.append(X)
            ys.append(Y)
    line = (min(xs), min(ys), max(xs), max(ys))
    if line != ctx.arena_logged:
        ctx.arena_logged = line
        emit("ARENA", line[0], line[1], line[2], line[3])


def log_red(p):
    log_xy("RED", p[0], p[1])
    c = marker_center()
    if c is None:
        return
    m = ctx.marker_logged
    if m is None or abs(c[0] - m[0]) + abs(c[1] - m[1]) > 5.0:
        ctx.marker_logged = c
        if ctx.grid_log and ctx.frame is not None:
            X, Y = frame_xy(c[0], c[1])
            emit("MARKER", X, Y)


def reset_localization():
    """Forget the arena, the frame and the coverage map together: a retry must
    never mix a new arena with an old frame (Codex review #1)."""
    if getattr(ctx, "demo_map", None) is not None:
        ctx.demo_map.lanes.clear()
    ctx.arena = None
    ctx.boundary = None
    ctx.frame = None
    ctx.cover = None
    ctx.arena_logged = None
    ctx.localized = False
    ctx.retreat_used = 0.0
    ctx.last_motion_distance = None


def make_frame():
    """Start-corner frame: origin = corner of W1 and W2, axes along the walls
    pointing into the arena, right-handed. Flush buffered lines."""
    a = ctx.arena
    e0, e1 = a.axes
    w1 = a.bounds[0][1]
    s2 = ctx.corner_side
    w2 = a.bounds[1][s2]
    ox = w1 * e0[0] + w2 * e1[0]
    oy = w1 * e0[1] + w2 * e1[1]
    in1 = (-e0[0], -e0[1])
    in2 = (-e1[0], -e1[1]) if s2 == 1 else (e1[0], e1[1])
    xu, yu = in2, in1
    if xu[0] * yu[1] - xu[1] * yu[0] < 0:
        xu, yu = in1, in2
    ctx.frame = (ox, oy, xu[0], xu[1], yu[0], yu[1], atan2(xu[1], xu[0]) * 180.0 / pi)
    n = int((a.long + 160) / config.GRID_CELL_MM) + 1
    ctx.cover = CoverageGrid(config.GRID_CELL_MM, -50.0, -50.0, n, n)
    if config.SHOW_MINIMAP or config.BEEP_EVENTS:
        demo_checkpoint()
    if not ctx.grid_log:
        return
    log_arena()
    flush_log()                         # robot is stopped after squaring W2
    for t, x, y, h in ctx.pose_buf:
        X, Y = frame_xy(x, y)
        print("POSE", t, X, Y, frame_heading(h))
    ctx.pose_buf = []
    for tag, t, x, y in ctx.log_buf:
        X, Y = frame_xy(x, y)
        print(tag, t, X, Y)
    ctx.log_buf = []
    c = marker_center()
    if c is not None:
        ctx.marker_logged = c
        X, Y = frame_xy(c[0], c[1])
        print("MARKER", X, Y)


def mark_coverage():
    """Plow capture zone (seat line, +-40 mm) into the on-board coverage grid."""
    if ctx.cover is None or ctx.carrying:
        return
    o = ctx.odom
    for lat in (-40.0, 0.0, 40.0):
        p = ahead(o.x, o.y, o.heading, config.OBJ_LEAD_MM, lat)
        X, Y = frame_xy(p[0], p[1])
        ctx.cover.mark(X, Y)


def log_coverage():
    if ctx.cover is None or not ctx.grid_log or ctx.arena_logged is None:
        return
    x0, y0, x1, y1 = ctx.arena_logged
    g = ctx.cover
    done, total = g.count(x0, x1, y0, y1)
    print("COVERAGE", g.cell, done, total)
    rows = g.rows(x0, x1, y0, y1)
    n = len(rows)
    for i in range(n):
        print("GRIDROW", n - 1 - i, rows[i])


# ---------------------------------------------------------- geometry / fences
def geofence_grid(heading=None, carrying=None):
    """Room (mm) before the plow front (empty) or the tyre centre (carrying)
    reaches the estimated inner edge of a line, minus the margin."""
    a = ctx.arena
    if a is None:
        return 1e9
    h = ctx.odom.heading if heading is None else heading
    carrying = ctx.carrying if carrying is None else carrying
    extra = config.GRID_UNKNOWN_WALL_MM
    if carrying:
        # Touch pressed: the plow front never goes over a line (only the final
        # push onto the paper, which runs without a fence, may).
        tyre = a.clearance(ctx.odom.x, ctx.odom.y, h, config.OBJ_LEAD_MM, 0.0,
                           unknown_extra=extra) - config.CARRY_FENCE_MM
        plow = a.clearance(ctx.odom.x, ctx.odom.y, h, config.PLOW_FRONT_MM,
                           config.PLOW_TIP_HALF_MM, unknown_extra=extra)
        return tyre if tyre < plow else plow
    return a.clearance(ctx.odom.x, ctx.odom.y, h, config.PLOW_FRONT_MM,
                       config.PLOW_TIP_HALF_MM, unknown_extra=extra) - config.GEOFENCE_MARGIN_MM


def slow_speed(room, top=None):
    """Full speed far from a line, ramping to GRID_SLOW_SPEED over the last
    GRID_SLOW_ZONE_MM of room."""
    top = config.SWEEP_SPEED if top is None else top
    lo = config.GRID_SLOW_SPEED
    if room >= config.GRID_SLOW_ZONE_MM:
        return top
    if room <= 0:
        return lo
    return lo + (top - lo) * room / config.GRID_SLOW_ZONE_MM


def rear_room():
    a = ctx.arena
    if a is None:
        b = getattr(ctx, "boundary", None)
        if b is None:
            return 1e9
        o = ctx.odom
        return b.clearance(o.x, o.y, wrap180(o.heading + 180.0),
                           config.GRID_BODY_BACK_MM, config.GRID_BODY_HALF_MM,
                           known_only=True) + config.GRID_REAR_OVERHANG_MM
    over = config.GRID_REAR_OVERHANG_MM
    return a.clearance(ctx.odom.x, ctx.odom.y, wrap180(ctx.odom.heading + 180.0),
                       config.GRID_BODY_BACK_MM, config.GRID_BODY_HALF_MM,
                       parallel_min=config.GRID_REAR_PARALLEL_MM) + over


def footprint_ok(lookahead=None):
    """Codex #3: lateral clearance over the next motion. Predict the pose
    GRID_LOOKAHEAD_MM ahead and require: both wheels at most
    GRID_WHEEL_OVER_MM past the inner edge of any line, the plow corners at most
    GRID_PLOW_SIDE_OVER_MM, a carried tyre's centre inside. All four walls,
    near-parallel ones included (the forward fence skips those)."""
    a = ctx.arena
    if a is None:
        return True
    o = ctx.odom
    L = config.GRID_LOOKAHEAD_MM if lookahead is None else lookahead
    x, y = ahead(o.x, o.y, o.heading, L)
    if not grid_wheels_ok(x, y, o.heading):
        return False
    if plow_margin(x, y, o.heading) < -config.GRID_PLOW_SIDE_OVER_MM - max(0.0, -plow_margin(o.x, o.y, o.heading)):
        return False
    if ctx.carrying:
        p = ahead(x, y, o.heading, config.OBJ_LEAD_MM)
        if a.nearest_wall(p[0], p[1])[0] < 0.0:
            return False
    return True


def grid_wheels_ok(x, y, heading):
    a = ctx.arena
    if a is None:
        return True
    for lat in (config.GRID_WHEEL_Y_MM, -config.GRID_WHEEL_Y_MM):
        px, py = ahead(x, y, heading, 0.0, lat)
        for k in (0, 1):
            for side in (0, 1):
                if a.measured[k][side] and a.offset(k, side, px, py) < -config.GRID_WHEEL_OVER_MM:
                    return False
    return True


def grid_reverse_ok(distance):
    """Check the reverse segment endpoint; wall clearances vary linearly."""
    o = ctx.odom
    x, y = ahead(o.x, o.y, o.heading, -distance)
    if ctx.arena is None:
        b = getattr(ctx, "boundary", None)
        if b is None:
            return True
        for lat in (-config.GRID_WHEEL_Y_MM, config.GRID_WHEEL_Y_MM):
            if boundary_point_margin(b, *ahead(x, y, o.heading, 0.0, lat)) < -config.GRID_WHEEL_OVER_MM:
                return False
        for lat in (-config.PLOW_TIP_HALF_MM, config.PLOW_TIP_HALF_MM):
            now = boundary_point_margin(b, *ahead(o.x, o.y, o.heading, config.PLOW_FRONT_MM, lat))
            end = boundary_point_margin(b, *ahead(x, y, o.heading, config.PLOW_FRONT_MM, lat))
            if end < min(-config.GRID_ROT_OVERHANG_MM, now):
                return False
        return True
    return (grid_wheels_ok(x, y, o.heading)
            and plow_ok(x, y, o.heading, max(config.GRID_ROT_OVERHANG_MM,
                                            -plow_margin(o.x, o.y, o.heading))))


def boundary_point_margin(boundary, x, y):
    """Smallest clearance from a point to an observed non-grid wall."""
    margin = 1e9
    for (u, v), (lo, hi) in zip(boundary.axes, boundary.bounds):
        q = u * x + v * y
        if lo is not None:
            margin = min(margin, q - lo)
        if hi is not None:
            margin = min(margin, hi - q)
    return margin


def retreat_from_wall(s):
    """A line under either spot must be behind the predicted reverse motion."""
    a = ctx.arena
    if a is None:
        return True
    o = ctx.odom
    for which, spot in sensor_samples(s):
        if not is_boundary_left(spot):
            continue
        p = ahead(o.x, o.y, o.heading, SPOTS[which][0], SPOTS[which][1])
        d, k, side = a.nearest_wall(p[0], p[1])
        limit = config.GRID_SIDE_TOL_MM if spot.label == FINISH else 55.0
        if abs(d) > limit or abs(wrap180(o.heading - a.heading(k, side))) > 60.0:
            return False
    return True


def plow_margin(x, y, h):
    """Smallest wall clearance of the two plow-front corners (negative = over a line)."""
    a = ctx.arena
    m = 1e9
    for lat in (config.PLOW_TIP_HALF_MM, -config.PLOW_TIP_HALF_MM):
        p = ahead(x, y, h, config.PLOW_FRONT_MM, lat)
        d = a.nearest_wall(p[0], p[1])[0]
        if d < m:
            m = d
    return m


def plow_ok(x, y, h, allow):
    return plow_margin(x, y, h) >= -allow


def turn_ok(h0, d, allow):
    """Rotation by d is clear if no intermediate pose puts a plow corner
    further over a line than `allow` or than it already is (a lane 42 mm from
    a wall starts with the corner 14 mm over that line)."""
    x, y = ctx.odom.x, ctx.odom.y
    now = plow_margin(x, y, h0)
    if -now + 2.0 > allow:
        allow = -now + 2.0
    n = int(abs(d) / 8.0) + 1
    for i in range(n + 1):
        h = h0 + d * i / n
        if not grid_wheels_ok(x, y, h) or not plow_ok(x, y, h, allow):
            return False
    return True


def grid_reverse_room():
    room = rear_room()
    if ctx.localized:
        room = min(room, config.GRID_BLIND_RETREAT_MM - ctx.retreat_used)
    return room


async def grid_straight(mm, speed=None):
    """Straight move holding the heading. Forward stops at the plow geofence,
    on any boundary under a spot, or on a capture; reverse stops at the rear
    fence. Returns the distance travelled."""
    sign = 1 if mm > 0 else -1
    speed = config.SWEEP_SPEED if speed is None else speed
    await odom_update()
    d0 = drive.distance()
    h = ctx.odom.heading
    d = 0.0
    while True:
        s = await tick()
        d = abs(drive.distance() - d0)
        rem = abs(mm) - d
        if rem <= 1.0 or ctx.stall_ms >= config.STALL_MS:
            break
        if sign > 0:
            if (ctx.captured or ctx.pressed_n > 0) and not ctx.carrying or is_boundary(s):
                break
            room = geofence_grid()
            o = ctx.odom
            x, y = ahead(o.x, o.y, o.heading, min(rem, config.GRID_LOOKAHEAD_MM))
            if not grid_wheels_ok(x, y, o.heading):
                break
        else:
            room = grid_reverse_room()
            if not grid_reverse_ok(min(rem, config.GRID_LOOKAHEAD_MM)):
                break
        v = min(slow_speed(room, speed), 25.0 + 2.0 * rem)
        if room <= v * PERIOD / 1000.0 + 1.0:
            break
        hold_heading(sign * v, h)
        await wait(PERIOD)
    drive.brake()
    await odom_update()
    flush_log()
    return d


def turn_failed(target):
    """Review #2: the turn did not reach `target`. Report it like a blocked
    turn so every caller re-plans instead of translating on a wrong heading."""
    drive.brake()
    ev("turn: failed h {:.0f} -> {:.0f} phase {}".format(ctx.odom.heading, target, ctx.phase))
    ctx.turn_blocks += 1
    ctx.turn_block_rule = "turn did not reach the target heading"
    flush_log()
    return "blocked"


def turn_sweeps_remembered_tyre(heading, delta):
    """Check the plow sweep only for an empty lane change in the interior."""
    if (not config.GRID_INTERIOR_TYRE_TURN_GUARD or ctx.phase != "lane_change"
            or not ctx.odom_trusted or ctx.tyre_pt is None):
        return False
    o = ctx.odom
    front = config.PLOW_FRONT_MM
    radius = config.TIRE_RADIUS_MM
    reach = hypot(front, config.PLOW_TIP_HALF_MM) + radius
    if wall_margin(o.x, o.y) <= reach:
        return False
    dx, dy = ctx.tyre_pt[0] - o.x, ctx.tyre_pt[1] - o.y
    if hypot(dx, dy) > reach:
        return False
    steps = int(abs(delta) / 8.0) + 1
    for i in range(steps + 1):
        ux, uy = vec(heading + delta * i / steps)
        f, lat = dx * ux + dy * uy, dy * ux - dx * uy
        if -radius <= f <= front + radius and abs(lat) <= config.PLOW_TIP_HALF_MM + radius:
            return True
    return False


async def grid_turn_to(target):
    """In-place turn that keeps the plow front inside the lines: tries both
    directions, backs off in small steps when neither is clear."""
    if ctx.carrying:
        return await grid_carry_arc(target)
    if ctx.arena is None:
        ctx.white_backoff = None
        try:
            await rotate(wrap180(target - ctx.odom.heading))
        except TurnFailed:
            return turn_failed(target)
        return "ok"
    allow = config.GRID_ROT_OVERHANG_MM
    P = ctx.tyre_pt
    if P is not None and hypot(P[0] - ctx.odom.x, P[1] - ctx.odom.y) > 300.0:
        # The overhang limit protects a tyre we cannot see. With the only tyre
        # parked at a known spot far away, a deeper plow swing harms nothing
        # (an in-place turn does not move the wheels).
        allow = config.GRID_ROT_OVERHANG_KNOWN_MM
    block_rule = "swept footprint rejects rotation"
    retreat = 0.0
    tried_forward = False
    retreat_budget = config.GRID_TURN_RETREAT_MM if ctx.localized else 240.0
    for attempt in range(6):
        h = ctx.odom.heading
        d = wrap180(target - h)
        if abs(d) < 1.0:
            return "ok"
        alt = d - 360.0 if d > 0 else d + 360.0
        tyre_blocks = False
        for cand in (d, alt):
            if turn_ok(h, cand, allow):
                if config.GRID_INTERIOR_TYRE_TURN_GUARD and turn_sweeps_remembered_tyre(h, cand):
                    tyre_blocks = True
                    continue
                ctx.white_backoff = None
                try:
                    await rotate(cand)
                except TurnFailed:
                    return turn_failed(target)
                flush_log()
                if abs(wrap180(target - ctx.odom.heading)) > config.TURN_VERIFY_TOL_DEG:
                    return turn_failed(target)
                return "ok"
        if tyre_blocks:
            block_rule = "interior turn sweeps remembered tyre"
            break
        if (config.GRID_FORWARD_TURN_CLEARANCE and ctx.localized and not tried_forward
                and not ctx.captured):
            tried_forward = True
            o = ctx.odom
            x, y = ahead(o.x, o.y, h, 65.0)
            if (wall_margin(x, y) > wall_margin(o.x, o.y) + 15.0
                    and geofence_grid() >= 65.0 and footprint_ok(65.0)):
                moved = await grid_straight(65.0, config.GRID_LOC_SPEED)
                if ctx.captured:
                    return "blocked"
                if moved >= 20.0:
                    continue
        # No sensor faces rearward. Bound the combined retreat for a turn
        # instead of budgeting each retry from the same odometry-only map.
        back = min(40.0, retreat_budget - retreat, grid_reverse_room())
        if back < 5.0:
            if ctx.localized and config.GRID_BLIND_RETREAT_MM - ctx.retreat_used < 5.0:
                block_rule = "net blind retreat limit"
            elif retreat_budget - retreat < 5.0:
                block_rule = "per-turn retreat limit"
            else:
                block_rule = "rear clearance below 5 mm"
            break
        moved = await grid_straight(-back)
        if moved < 5.0:
            block_rule = "fenced retreat made less than 5 mm progress"
            break
        retreat += moved
    # Codex #2: never turn through the geofence. The caller re-plans.
    ev("turn: blocked (no clear rotation) h {:.0f} -> {:.0f} plow {:.0f} rear {:.0f} phase {}".format(
        ctx.odom.heading, target, plow_margin(ctx.odom.x, ctx.odom.y, ctx.odom.heading), rear_room(), ctx.phase))
    ctx.turn_blocks += 1
    ctx.turn_block_rule = block_rule
    return "blocked"


# ---------------------------------------------------------- line squaring
async def spots_clear(max_back=200.0):
    """Reverse until neither spot sees the boundary (two clean ticks). Fenced:
    a spot that sees a SIDE line never clears by reversing, and an unfenced
    200 mm reverse is how the robot left the arena at odometry scale 0.90."""
    d0 = drive.distance()
    clean = 0
    single_since = None
    while abs(drive.distance() - d0) < max_back:
        s = await tick()
        clean = 0 if is_boundary(s) else clean + 1
        if config.SQUARE_CLEAR_SINGLE_GUARD:
            single = sum(is_boundary_left(spot) for _, spot in sensor_samples(s)) == 1
            if single:
                d = abs(drive.distance() - d0)
                if single_since is None:
                    single_since = d
                if d - single_since >= 30.0:
                    drive.brake()
                    raise Abort("square: persistent single-spot boundary while reversing")
            else:
                single_since = None
        if clean >= 2:
            break
        if (not retreat_from_wall(s) or not grid_reverse_ok(config.GRID_LOOKAHEAD_MM)
                or grid_reverse_room() <= config.SEEK_SPEED * PERIOD / 1000.0 + 1.0):
            break
        drive.drive(-config.SEEK_SPEED, 0)
        await wait(PERIOD)
    drive.brake()
    await odom_update()
    return clean >= 2


async def square_measure(target, limit, speed=None):
    """Creep toward the line holding `target`. Returns a dict with the
    distances (dl, dr) at which each spot first saw the boundary, the pose at
    each onset, and whether any of it was red paper. Starts by reversing until
    both spots are off the line (an onset at d = 0 carries no angle)."""
    speed = config.SQUARE_SPEED if speed is None else speed
    if not await spots_clear():
        return {"dl": None, "dr": None, "pl": None, "pr": None,
                "red": False, "kl": None, "kr": None}
    ar = ctx.arena
    kk = ar.axis_index(target) if ar is not None else 0
    ahead_known = ar is not None and ar.measured[kk][1 if dot(vec(target), ar.axes[kk]) > 0 else 0]
    if ahead_known:
        # Codex #2: the plow footprint limits the creep. Its front corners may
        # pass the estimated line by GRID_SQUARE_OVERHANG_MM at most (the spots
        # sit 76 mm behind the plow tip), whatever the caller asked for. Only
        # for a measured wall: against a prior the cap can be <= 0 although
        # the real line is farther, and the wall would never be measured.
        cap = ctx.arena.clearance(ctx.odom.x, ctx.odom.y, target, config.PLOW_FRONT_MM,
                                  config.PLOW_TIP_HALF_MM) + config.GRID_SQUARE_OVERHANG_MM
        if cap < limit:
            limit = cap if cap > 0.0 else 0.0
    d0 = drive.distance()
    m = {"dl": None, "dr": None, "pl": None, "pr": None, "red": False, "kl": None, "kr": None}
    while True:
        s = await tick()
        o = ctx.odom
        d = abs(drive.distance() - d0)
        if m["dl"] is None and is_boundary_left(s):
            m["dl"] = d
            m["pl"] = (o.x, o.y, o.heading)
            m["kl"] = s.label
            m["red"] = m["red"] or paper_sample(s)
        r = getattr(s, "right", None)
        if m["dr"] is None and r is not None and is_boundary_left(r):
            m["dr"] = d
            m["pr"] = (o.x, o.y, o.heading)
            m["kr"] = r.label
            m["red"] = m["red"] or paper_sample(r)
        if (m["dl"] is not None and m["dr"] is not None) or d >= limit \
                or ctx.captured or ctx.pressed_n > 0 or ctx.stall_ms >= config.STALL_MS:
            break
        first = m["dl"] if m["dl"] is not None else m["dr"]
        wx, wy = ahead(o.x, o.y, o.heading, 20.0)
        if (first is not None and d - first >= 55.0) or not grid_wheels_ok(wx, wy, o.heading):
            break
        hold_heading(speed, target)
        await wait(PERIOD)
    drive.brake()
    await odom_update()
    return m


def stop_square_slide(reason):
    drive.brake()
    invalidate_guard_odometry()
    raise Abort("localize: " + reason)


def square_slide_on_tape(sample):
    # Sensing classifies red as a marker and leaves its white flag clear.
    return any(spot.white for _, spot in sensor_samples(sample))


async def check_square_slide_boundary():
    # A floor reading after a pivot could be from beyond the tape. Watch both
    # spots throughout the rotation while the robot is still over known floor.
    if square_slide_on_tape(await ctx.sense.read()):
        stop_square_slide("boundary during red-paper slide")


async def square_free():
    """Square up on the wall ahead without any axis estimate (localization).
    Returns (normal_heading, line_value) in the odometry frame, or None."""
    ctx.phase = "loc_square"
    limit = config.SQUARE_FREE_BACK_MM + config.SQUARE_FREE_CREEP_MM
    await straight(-config.SQUARE_FREE_BACK_MM)
    passes = config.GRID_SQUARE_PASSES
    result = None
    for attempt in range(8):
        target = ctx.odom.heading
        m = await square_measure(target, limit)
        if ctx.captured:
            return None
        dl, dr = m["dl"], m["dr"]
        if m["red"]:
            # Red paper: its inner edge is not on the line. Slide along and retry.
            ev("square: red paper, slide along")
            guard = config.SQUARE_SLIDE_GUARD
            backed_off = await straight(-120.0)
            if guard and not backed_off:
                # The retreat already braked. Retry localization before pivoting.
                return None
            await rotate(90.0, watch_boundary=guard)
            if guard:
                # Red means the robot is still beside the paper. The distance
                # already traveled counts toward the same 200 mm budget.
                r = await drive_until(config.SWEEP_SPEED, 200.0, square_slide=True)
                if r == "capture":
                    # IRQ-enabled missions already unwind via TouchInterrupt.
                    # A returned capture uses grid_localize's same handoff.
                    return None
                if r == "white":
                    # Confirmed tape on either spot makes further motion unsafe.
                    stop_square_slide("boundary during red-paper slide")
                if r == "stall":
                    # A motor stall or no encoder progress prevents the slide.
                    stop_square_slide("red-paper slide stalled")
                # Completing the distance leads to the return pivot. A finish
                # stop, load suspicion, lost tyre and geofence require modes
                # or options outside this empty-plow slide.
            else:
                # Use the original manoeuvre, including its return handling.
                await drive_until(config.SWEEP_SPEED, 200.0)
            await rotate(-90.0, watch_boundary=guard)
            limit = 400.0
            continue
        if dl is None and dr is None:
            r = await drive_until(config.SWEEP_SPEED, config.ARENA_DIAG_MM)
            if r != "white":
                return None
            await straight(-config.SQUARE_FREE_BACK_MM)
            limit = config.SQUARE_FREE_BACK_MM + config.SQUARE_FREE_CREEP_MM
            continue
        if dl is None or dr is None:
            # Steeper than ~50 deg: turn toward the spot that hit first.
            await straight(-90.0)
            await rotate(-35.0 if dl is not None else 35.0)
            limit = 260.0
            continue
        a = atan2(dl - dr, BASE_MM) * 180.0 / pi
        normal = wrap180(target + a)
        e = vec(normal)
        vals = []
        for which, pose in ((0, m["pl"]), (1, m["pr"])):
            p = ahead(pose[0], pose[1], pose[2], SPOTS[which][0], SPOTS[which][1])
            vals.append(e[0] * p[0] + e[1] * p[1])
        if result is not None and abs(a) > 8.0:
            # A refinement pass after turning square must be small; a big one
            # means the spots met two different walls (a corner): keep pass 1.
            ev("square free: refinement {:.1f} deg rejected".format(a))
            break
        result = (normal, (vals[0] + vals[1]) / 2.0)
        ev("square free: a={:.1f} dL={:.0f} dR={:.0f}".format(a, dl, dr))
        passes -= 1
        if passes <= 0 or abs(a) < 1.0:
            break
        await straight(-80.0)
        await rotate(wrap180(normal - ctx.odom.heading))
        limit = 80.0 + config.SQUARE_FREE_CREEP_MM
    return result


async def turn_scale_cal(normal):
    """No gyro: measure the turn scale once, on W1. Back off, turn 360 deg in
    place, square on W1 again: the angle the robot is off afterwards is the
    turn-scale error x 360 (resolution ~1.3 deg -> ~0.4 %). Applied to the
    odometry (Odometry.set_turn_scale) and to every later rotate()."""
    o = ctx.odom
    await grid_straight(-config.GRID_TURN_CAL_BACK_MM)
    if not turn_ok(o.heading, 360.0, config.GRID_ROT_OVERHANG_MM):
        ev("turn cal: swept footprint blocks full turn")
        return
    raw0 = o.raw
    ctx.white_backoff = None
    await rotate(360.0)
    R = o.raw - raw0
    if await grid_turn_to(normal) != "ok":
        ev("turn cal: return heading blocked")
        return
    m = await square_measure(normal, config.GRID_TURN_CAL_BACK_MM + 80.0)
    if ctx.captured or m["red"] or m["dl"] is None or m["dr"] is None or abs(R) < 300.0:
        ev("turn cal: no measurement")
        return
    pose = m["pl"] if m["dl"] >= m["dr"] else m["pr"]
    delta = square_heading(m["dl"], m["dr"], pose[2], normal)
    k = clamp(o.k + delta / R, 0.85, 1.15)
    o.correct_heading(delta)
    o.set_turn_scale(k)
    ctx.turn_k = k
    ctx.raw_at_fix = o.raw
    ev("turn cal: off {:+.1f} deg after {:.0f} raw -> turn_k {:.4f}".format(delta, R, k))


def learn_turn_scale(delta):
    """No gyro: the encoder heading scale (axle track) is learned from line
    squarings. Between two squarings the raw encoder angle changed by R; the
    squaring says the believed heading is off by delta, so the true scale is
    k + delta / R. Lane changes alternate +-180 deg, which gives a clean R."""
    o = ctx.odom
    if not config.GRID_LEARN_TURN_SCALE:
        return
    if ctx.raw_at_fix is not None:
        R = o.raw - ctx.raw_at_fix
        loc = ctx.phase.startswith("loc")
        # Localization squarings each follow one known 90 / 180 deg turn and
        # nothing else has calibrated the scale yet: learn hard there.
        gain = config.GRID_LOC_TURN_SCALE_GAIN if loc else config.GRID_TURN_SCALE_GAIN
        lim = config.SQUARE_MAX_FIX_DEG if loc else 8.0
        if abs(R) >= 80.0 and abs(delta) < lim:
            k = clamp(o.k + gain * delta / R, 0.85, 1.15)
            o.set_turn_scale(k)
            ctx.turn_k = k
    ctx.raw_at_fix = o.raw


def on_wall_known(k):
    a = ctx.arena
    if a.known[k][0] and a.known[k][1] and a.dim[1 - k] is None:
        mid = (a.long + a.short) / 2.0
        a.set_dim(1 - k, a.short if a.dim[k] > mid else a.long)
        ev("arena dims: k{} {:.0f} -> k{} {:.0f}".format(k, a.dim[k], 1 - k, a.dim[1 - k]))
    log_arena()


async def grid_square_known(k, side, at_line, max_fix=None, strict=False):
    """Square on wall (k, side) with a known axis: heading fix (line squaring)
    and, for a known wall, a position fix along its normal; an unknown wall
    gets set. Empty plow only; a touch stops it. Returns 'ok' / 'red' /
    'none' / 'capture'."""
    a = ctx.arena
    h = a.heading(k, side)
    if at_line:
        if await grid_straight(-config.GRID_SQUARE_BACK_MM) < 5.0:
            return "none"
    o = ctx.odom
    room = 0.0
    for which in (0, 1):
        p = ahead(o.x, o.y, o.heading, SPOTS[which][0], SPOTS[which][1])
        room = max(room, min(a.offset(k, side, p[0], p[1]), 200.0))
    limit = (config.GRID_SQUARE_BACK_MM if at_line else max(room, config.GRID_SQUARE_BACK_MM)) + 60.0
    ctx.square_tries += 1
    m = await square_measure(h, limit)
    if ctx.captured:
        return "capture"
    if m["red"]:
        return "red"
    dl, dr = m["dl"], m["dr"]
    if dl is None or dr is None:
        return "none"
    later = 0 if dl >= dr else 1
    pose = m["pl"] if later == 0 else m["pr"]
    delta = square_heading(dl, dr, pose[2], a.axis)
    # Localization squarings each follow one known turn: with a 10 % turn-scale
    # error that alone is 9-10 deg plus the traverse drift, so allow more there.
    localizing = ctx.phase.startswith("loc")
    heading_limit = config.GRID_LOC_SQUARE_MAX_DEG if localizing else config.SQUARE_MAX_FIX_DEG
    if abs(delta) > heading_limit:
        ev("line square: rejected {:+.1f} deg".format(delta))
        return "none"
    measured = a.measured[k][side]
    reanchor = measured and not getattr(ctx, "odom_trusted", True)
    # Preserve the existing 15 mm (35 mm during localization) position cap
    # for routine squaring. A recovery can use the emergency position limit.
    position_limit = 35.0 if localizing else 15.0
    if reanchor:
        position_limit = config.GRID_EMERGENCY_FIX_MM if max_fix is None else max_fix
    if measured and (strict or reanchor):
        # Verify both spot hits before correcting the pose or resetting the
        # retreat budget. An adjacent line at a corner is rejected.
        wall_tolerance = position_limit if reanchor else config.GRID_POS_FIX_MAX_MM
        for which, hp in ((0, m["pl"]), (1, m["pr"])):
            p = ahead(hp[0], hp[1], hp[2] + delta, SPOTS[which][0], SPOTS[which][1])
            miss = a.bounds[k][side] - a.coord(k, p[0], p[1])
            near = a.nearest_wall(p[0], p[1])
            if abs(miss) > wall_tolerance or (near[1], near[2]) != (k, side):
                ev("line square: spot {} inconsistent with wall k{} s{} ({:.0f} mm, nearest k{} s{}), rejected".format(
                    which, k, side, miss, near[1], near[2]))
                return "none"
    if reanchor:
        ctx.raw_at_fix = None
    else:
        learn_turn_scale(delta)
    if abs(delta) >= config.SQUARE_MIN_FIX_DEG:
        A = ctx.anchor_pt
        if not reanchor and A is not None and config.GRID_REANCHOR_ROTATE:
            # The heading was off by delta over the whole straight run since A
            # (turn error, no gyro): every position integrated since then is
            # rotated by it. Rotate the run back about A (lateral re-anchor).
            nx, ny = rotate_about((ctx.odom.x, ctx.odom.y), A, -delta)
            ctx.odom.x, ctx.odom.y = nx, ny
            px, py = rotate_about((pose[0], pose[1]), A, -delta)
            pose = (px, py, pose[2])
        ctx.odom.correct_heading(delta)
        ctx.square_fixes += 1
        ctx.square_fix_sum += abs(delta)
    ctx.anchor_pt = None
    p = ahead(pose[0], pose[1], pose[2] + delta, SPOTS[later][0], SPOTS[later][1])
    q = a.coord(k, p[0], p[1])
    if measured:
        # A single wall corrects the normal coordinate. Trust in the full
        # pose still requires a fresh frame or evidence along the other axis.
        shift = clamp(a.bounds[k][side] - q, -position_limit, position_limit)
        u, v = a.axes[k]
        ctx.odom.x += shift * u
        ctx.odom.y += shift * v
        ctx.pos_fixes += 1
        ctx.pos_fix_sum += abs(shift)
    else:
        a.set_wall(k, side, q)
        ev("wall k={} side={} at {:.0f}".format(k, side, q))
        on_wall_known(k)
    ctx.retreat_used = 0.0      # verified two-spot white-line anchor
    return "ok"


# ---------------------------------------------------------- localization
async def grid_drive_to_wall(F, side, G, gs, off):
    """Drive toward wall (F, side) holding `off` from wall (G, gs) until a spot
    sees the line, then square on it (sets an unknown wall). Returns 'ok',
    'capture' or 'fail'."""
    a = ctx.arena
    ctx.phase = "loc_drive"
    # Establish the 230 mm sideline clearance before the traverse. The
    # cross-track controller can only maintain it once we are on the lane.
    o = ctx.odom
    cur = a.offset(G, gs, o.x, o.y)
    if cur < off - 8.0:
        if abs(wrap180(o.heading - a.heading(G, gs))) <= 12.0:
            await grid_straight(-(off + 12.0 - cur), config.GRID_LOC_SPEED)
        else:
            if await grid_turn_to(a.heading(G, 1 - gs)) == "blocked":
                return "fail"
            cur = a.offset(G, gs, o.x, o.y)
            await grid_straight(max(0.0, off + 12.0 - cur), config.GRID_LOC_SPEED)
        if a.offset(G, gs, o.x, o.y) < off - 8.0:
            return "capture" if ctx.captured else "fail"
    h = a.heading(F, side)
    if await grid_turn_to(h) == "blocked":
        return "fail"
    if a.offset(G, gs, o.x, o.y) < off - 8.0:
        return "fail"
    ctx.anchor_pt = (ctx.odom.x, ctx.odom.y)
    sgn = lane_sign(h, a.heading(G, 1 - gs))
    d0 = drive.distance()
    while True:
        s = await tick()
        if ctx.captured:
            drive.brake()
            return "capture"
        if is_boundary(s):
            drive.brake()
            break
        if ctx.stall_ms >= config.STALL_MS or abs(drive.distance() - d0) > config.ARENA_DIAG_MM:
            drive.brake()
            return "unsafe"
        wx, wy = ahead(o.x, o.y, o.heading, 25.0)
        if not grid_wheels_ok(wx, wy, o.heading):
            drive.brake()
            return "unsafe"
        cur = a.offset(G, gs, ctx.odom.x, ctx.odom.y)
        corr = clamp(config.GRID_CT_GAIN * (off - cur), -config.GRID_CT_MAX_DEG, config.GRID_CT_MAX_DEG)
        hold_heading(config.GRID_LOC_SPEED, wrap180(h + sgn * corr))
        await wait(PERIOD)
    ctx.phase = "loc_square"
    q = await grid_square_known(F, side, True)
    if q == "capture":
        return "capture"
    if not a.measured[F][side]:
        hit = ctx.boundary_hits[-1] if ctx.boundary_hits else None
        if hit is None:
            return "fail"
        p, _, kind = hit
        if kind == "white":
            x, y = p
            # A hit near the sideline can be that line rather than the far wall.
            if abs(a.offset(G, gs, x, y)) < 60.0:
                return "unsafe"
            a.set_wall(F, side, a.coord(F, x, y))
        else:
            if config.GRID_LOC_WALLS >= 4:
                return "red"
            v = a.coord(F, p[0], p[1])
            a.set_wall(F, side, v + (40.0 if side == 1 else -40.0), measured=False)
        on_wall_known(F)
    return "ok"


async def grid_localize():
    """Seek a wall (W1) and square on it: the arena axis. Then, at
    GRID_LOC_OFFSET_MM from the walls (clear of the 40-100 mm edge band), drive
    to the wall at one end of W1 (W2), to the other end (W4) and along W4 to the
    wall opposite W1 (W3), squaring on each. All four walls are measured before
    any lane, so no lane ever has to discover a wall by running the plow over
    its line. The W1/W2 corner is the start corner of the log frame."""
    ctx.phase = "localize"
    r = await square_free()
    if r is None:
        return "capture" if ctx.captured else "fail"
    normal, w1 = r
    ctx.odom_trusted = True      # a new wall in a new frame
    p1 = (ctx.odom.x, ctx.odom.y)
    a = Arena(normal, config.ARENA_INTERIOR_W_MM, config.ARENA_INTERIOR_H_MM)
    a.set_wall(0, 1, w1)
    ctx.arena = a
    ctx.boundary = a
    ctx.axis = normal
    ctx.axis_certain = True
    ev("arena axis {:.1f} W1 at {:.0f}".format(normal, w1))
    if config.GRID_TURN_CAL:
        await turn_scale_cal(normal)
    side2 = 1
    legs = [(1, side2, 0, 1)]
    if config.GRID_LOC_WALLS >= 4:
        legs += [(1, 1 - side2, 0, 1), (0, 0, 1, 1 - side2)]
    for F, side, G, gs in legs:
        off = config.GRID_LOC_OFFSET_MM
        for attempt in range(3):
            r = await grid_drive_to_wall(F, side, G, gs, off)
            if r == "red":
                off = config.GRID_LOC_OFFSET_MM + (170.0 if attempt == 0 else 0.0)
                if attempt == 2:
                    return "fail"
                continue
            if r != "capture":
                break
            # The tyre is on this traverse: leave it (remember where) and
            # pass beside it.
            p = seat_point()
            ctx.tyre_pt = p
            log_xy("CAPTURE", p[0], p[1])
            ev("localize: tyre met at", p, "-> parked")
            await grid_release()
            off += config.GRID_LOC_SIDESTEP_MM
            # Step sideways (away from wall (G, gs)) before driving on, so the
            # next attempt passes beside the tyre instead of into it.
            if ctx.arena.known[G][gs]:
                await grid_goto_lane(F, G, gs, off, side)
        if r != "ok":
            return r
        if ctx.frame is None:
            ctx.corner_side = side2
            make_frame()
            if config.GRID_LOC_WALLS < 4:
                # Only the start-corner walls are measured. The distance driven
                # along W1 to W2 may already prove that W1 is a long wall;
                # otherwise both sizes stay unknown (fences use the short prior)
                # and the first lane-end squaring that finds no line there
                # switches that axis to the long prior.
                d = abs(a.bounds[1][side2] - a.coord(1, p1[0], p1[1]))
                if d > a.short + 60.0:
                    a.set_dim(1, a.long)
                    a.set_dim(0, a.short)
                    log_arena()
                ev("start corner only: W1 to W2 {:.0f} mm, dims {}".format(d, a.dim))
    if config.GRID_LOC_WALLS >= 4:
        measured = sorted(a.dim)
        if (abs(measured[0] - a.short) > 0.18 * a.short
                or abs(measured[1] - a.long) > 0.18 * a.long):
            ev("localize: implausible measured arena", measured)
            return "fail"
    ev("localized: bounds", a.bounds, "dims", a.dim)
    return "ok"


# ---------------------------------------------------------- lanes
def lane_sign(h, in_h):
    return 1.0 if wrap180(in_h - h) > 0 else -1.0


def log_lane(F, G, gs, off, end_side):
    if not ctx.grid_log or ctx.frame is None:
        return
    a = ctx.arena
    lo, hi = a.limits(F)
    g = a.limits(G)
    gv = g[1] - off if gs == 1 else g[0] + off
    pts = []
    for fv in ((lo, hi) if end_side == 1 else (hi, lo)):
        u = fv if F == 0 else gv
        v = gv if F == 0 else fv
        pts.append(frame_xy(u * a.axes[0][0] + v * a.axes[1][0], u * a.axes[0][1] + v * a.axes[1][1]))
    emit("LANE", ctx.lane_n, pts[0][0], pts[0][1], pts[1][0], pts[1][1])


async def grid_goto_lane(F, G, gs, off, end_side):
    """Move to lane offset `off` (from wall (G, gs)) and face wall (F, end_side).

    Lateral shifts drive forward (plow first, both spots watching for a line)
    and stop GRID_EDGE_ENTRY_MM short of the wall they approach; the lane's
    cross-track control slants the rest of the way in. Only short shifts
    (<= GRID_REV_MAX_MM, e.g. the 80 mm lane step next to a wall) reverse: a
    reverse move has no sensor on the line, so with a drifted estimate a long
    one is how the robot leaves the arena."""
    a = ctx.arena
    ctx.phase = "lane_change"
    cur = a.offset(G, gs, ctx.odom.x, ctx.odom.y)
    delta = off - cur
    ev("goto lane: cur {:.0f} -> {:.0f}".format(cur, off))
    if abs(delta) > 8.0:
        h_move = a.heading(G, 1 - gs) if delta > 0 else a.heading(G, gs)
        dest_room = (a.size(G) - off) if delta > 0 else off
        near = config.GRID_EDGE_ENTRY_MM
        if dest_room >= near:
            if await grid_turn_to(h_move) == "blocked":
                return "blocked"
            moved = await grid_straight(abs(delta))
            if (config.GRID_LANE_SHIFT_GUARD and not ctx.captured
                    and abs(delta) - moved > config.GRID_LOOKAHEAD_MM):
                if is_boundary(await tick()):
                    drive.brake()
                    raise Abort("lane change: boundary before reaching lateral offset")
        else:
            fwd = abs(delta) - (near - dest_room)
            if fwd > config.GRID_REV_MAX_MM or (fwd > 0 and abs(delta) > config.GRID_REV_MAX_MM):
                if await grid_turn_to(h_move) == "blocked":
                    return "blocked"
                await grid_straight(fwd)
            elif fwd > 0:
                # Short step next to a wall (lane change): reverse, rear first,
                # never closer than GRID_EDGE_ENTRY_MM.
                if await grid_turn_to(wrap180(h_move + 180.0)) == "blocked":
                    return "blocked"
                await grid_straight(-fwd)
        if ctx.captured:
            return "capture"
    if await grid_turn_to(a.heading(F, end_side)) == "blocked":
        return "blocked"
    return "ok"


def snap_spot_to_wall(s):
    """A spot reads WHITE where the estimate saw no line: shift the odometry
    along the nearest wall's normal so that spot lies on that wall's line
    (at most GRID_EMERGENCY_FIX_MM). Returns the wall family, or None."""
    a = ctx.arena
    o = ctx.odom
    for which, ss in sensor_samples(s):
        if not ss.white or paper_sample(ss):
            continue
        p = ahead(o.x, o.y, o.heading, SPOTS[which][0], SPOTS[which][1])
        d, k, side = a.nearest_wall(p[0], p[1])
        if abs(d) > config.GRID_SIDE_TOL_MM:
            raise Abort("boundary/map disagreement")
        if not a.measured[k][side]:
            return k
        u, v = a.axes[k]
        shift = clamp(d * (1.0 if side == 1 else -1.0), -config.GRID_EMERGENCY_FIX_MM,
                      config.GRID_EMERGENCY_FIX_MM)
        o.x += shift * u
        o.y += shift * v
        ctx.pos_fixes += 1
        ctx.pos_fix_sum += abs(shift)
        return k
    return None


async def grid_side_touch(s, F, end_side, G):
    """A spot saw the boundary mid-lane. It counts as a side touch (lane drifted
    toward a side wall; fix the lateral position and keep going) only if:
    one spot sees it, it is the spot on that wall's side, the wall ahead is not
    estimated near, and the spot leaves the line again within GRID_SIDE_RUN_MM.
    Anything else is the wall ahead: emergency brake (the position estimate may
    be wrong, the colour sensor is not)."""
    a = ctx.arena
    o = ctx.odom
    samples = sensor_samples(s)
    seen = [(w, ss) for w, ss in samples if is_boundary_left(ss)]
    if not seen or (len(samples) == 2 and len(seen) == 2):
        return "end"
    if ctx.side_on and abs(drive.distance() - ctx.side_d0) > config.GRID_SIDE_RUN_MM:
        return "end"
    which, ss = seen[0]
    p = ahead(o.x, o.y, o.heading, SPOTS[which][0], SPOTS[which][1])
    if a.offset(F, end_side, p[0], p[1]) < 200.0:
        return "end"
    side = 0 if a.offset(G, 0, p[0], p[1]) < a.offset(G, 1, p[0], p[1]) else 1
    d = a.offset(G, side, p[0], p[1])
    if d >= config.GRID_SIDE_TOL_MM or a.offset(G, side, o.x, o.y) <= d:
        return "end"
    if not ctx.side_on:
        if not paper_sample(ss):
            if a.known[G][side]:
                u, v = a.axes[G]
                shift = clamp(d * (1.0 if side == 1 else -1.0), -config.GRID_SIDE_TOL_MM,
                              config.GRID_SIDE_TOL_MM)
                o.x += shift * u
                o.y += shift * v
                ctx.pos_fixes += 1
            else:
                a.set_wall(G, side, a.coord(G, p[0], p[1]))
                on_wall_known(G)
        ctx.side_on = True
        ctx.side_d0 = drive.distance()
        ctx.hug_d0 = drive.distance()
    return "side"


async def grid_discover(F, side, G):
    """Unknown wall ahead (stopped at the prior): creep until a spot sees it."""
    a = ctx.arena
    ctx.phase = "discover"
    limit = (a.long - a.short + 120.0) if a.dim[F] is None else 160.0
    h = a.heading(F, side)
    d0 = drive.distance()
    while True:
        s = await tick()
        if ctx.captured:
            drive.brake()
            return "capture"
        if is_boundary(s):
            if await grid_side_touch(s, F, side, G) == "end":
                drive.brake()
                break
        else:
            ctx.side_on = False
        if abs(drive.distance() - d0) > limit or ctx.stall_ms >= config.STALL_MS:
            drive.brake()
            p = ahead(ctx.odom.x, ctx.odom.y, ctx.odom.heading, config.PLOW_FRONT_MM)
            a.set_wall(F, side, a.coord(F, p[0], p[1]), measured=False)
            on_wall_known(F)
            return "limit"
        hold_heading(config.GRID_DISCOVER_SPEED, h)
        await wait(PERIOD)
    r = await grid_square_known(F, side, True)
    if r == "red" and not a.known[F][side]:
        # Paper over the line: its inner edge is up to ~90 mm inside. Use the
        # prior size nearest to what we saw from the opposite wall.
        p = ctx.boundary_hits[-1][0] if ctx.boundary_hits else seat_point()
        q = a.coord(F, p[0], p[1])
        opp = a.bounds[F][1 - side]
        if opp is not None:
            seen = abs(q - opp) + 40.0
            dim = a.long if abs(seen - a.long) < abs(seen - a.short) else a.short
            a.set_wall(F, side, opp + (dim if side == 1 else -dim), measured=False)
        else:
            a.set_wall(F, side, q + (40.0 if side == 1 else -40.0), measured=False)
        on_wall_known(F)
    return r


async def grid_learn_wall(F, side, G):
    """Lane stopped at the fence of a wall that is only a prior. Outside the
    corner zones: slow touch-aborting squaring there. Line found: the wall is
    measured. No line and the arena size is still a guess: this axis is the
    long one -> 'further' (the fence moves, the lane goes on) and the sweep
    re-plans after this lane. In a corner zone: no creep, the prior stays."""
    a = ctx.arena
    x, y = ctx.odom.x, ctx.odom.y
    if min(a.offset(G, 0, x, y), a.offset(G, 1, x, y)) < config.GRID_SQUARE_SIDE_MM:
        return "end"
    r = await grid_square_known(F, side, False)
    if r == "capture":
        return r
    if a.known[F][side]:
        return "end"
    if r == "red":
        p = ctx.boundary_hits[-1][0] if ctx.boundary_hits else seat_point()
        q = a.coord(F, p[0], p[1])
        opp = a.bounds[F][1 - side]
        if opp is not None:
            seen = abs(q - opp) + 40.0
            dim = a.long if abs(seen - a.long) < abs(seen - a.short) else a.short
            a.set_wall(F, side, opp + (dim if side == 1 else -dim), measured=False)
            on_wall_known(F)
        return "end"
    if a.dim[F] is None and a.dim[1 - F] is None:
        ev("no line at the short prior: axis {} is the long one".format(F))
        a.set_dim(F, a.long)
        a.set_dim(1 - F, a.short)
        log_arena()
        ctx.replan = True
        return "further"
    return "end"


async def grid_run_lane(F, G, gs, off, end_side):
    """One lane toward wall (F, end_side) at offset `off` from wall (G, gs).
    Ends at the plow geofence; an unknown wall is discovered slowly; a known
    one is used for squaring (heading + position). White under a spot ahead
    is an emergency brake."""
    a = ctx.arena
    ctx.phase = "scan" if ctx.scan_marker else "lane"
    h = a.heading(F, end_side)
    ctx.anchor_pt = (ctx.odom.x, ctx.odom.y)
    sgn = lane_sign(h, a.heading(G, 1 - gs))
    ctx.side_on = False
    n_red = len(ctx.marker_pts)
    red_at = None
    # Edge lanes (and the marker scan) hug the wall: the wanted distance to the
    # near wall shrinks with distance since the last side touch until the
    # wall-side spot meets the line, which re-zeroes the lateral position.
    D = a.size(G)
    near = gs if off < D / 2.0 else 1 - gs
    dn = off if near == gs else D - off
    hug = config.GRID_HUG and dn <= config.GRID_EDGE_OFFSET_MM + 1.0
    ctx.hug_d0 = drive.distance()
    while True:
        s = await tick()
        if ctx.captured and not ctx.carrying:
            drive.brake()
            return "capture"
        if ctx.scan_marker or ctx.finding_marker:
            if len(ctx.marker_pts) > n_red:
                n_red = len(ctx.marker_pts)
                red_at = drive.distance()
            if red_at is not None and abs(drive.distance() - red_at) > 80.0 and marker_center() is not None:
                ctx.finding_marker = False
                if ctx.scan_marker or ctx.parked is not None:
                    drive.brake()
                    return "marker"
        if ctx.stall_ms >= config.STALL_MS:
            drive.brake()
            await grid_straight(-60.0)
            ctx.stall_ms = 0
            ctx.stalls += 1
            return "stall"
        unsafe = not footprint_ok()
        if is_boundary(s) or unsafe:
            # Codex #3: brake first, classify afterwards (a side touch resumes
            # on the next tick).
            drive.brake()
            if unsafe or await grid_side_touch(s, F, end_side, G) == "end":
                if unsafe:
                    ev("lane: footprint check (wheels / plow / tyre at a line)")
                ev("lane: emergency brake (line ahead)")
                ctx.emergency += 1
                ctx.phase = "lane_emergency"
                if not is_boundary(s):
                    return "end"       # predicted fence only; no observed wall to square on
                kk = snap_spot_to_wall(s)
                if kk is None or kk != F or not retreat_from_wall(s):
                    return "end"       # no evidence for another approach to the line
                # Use the emergency tolerance if the pose is already untrusted.
                r = await grid_square_known(F, end_side, True, config.GRID_EMERGENCY_FIX_MM)
                return "capture" if r == "capture" else "end"
        else:
            ctx.side_on = False
        # Fence along the LANE direction: while slanting into an edge lane the
        # robot points up to GRID_EDGE_CT_MAX_DEG at the side wall, which must
        # not read as "wall ahead" (the colour guard watches the side).
        room = geofence_grid(h)
        if room <= config.SWEEP_SPEED * PERIOD / 1000.0 + 1.0:
            drive.brake()
            ctx.phase = "lane_square"
            if not a.known[F][end_side]:
                r = await grid_learn_wall(F, end_side, G)
                if r == "further":
                    ctx.phase = "scan" if ctx.scan_marker else "lane"
                    continue
            elif ctx.scan_marker and scan_square_ok():
                r = await grid_square_known(F, end_side, False)
            elif config.GRID_LANE_SQUARE and not ctx.scan_marker and \
                    ctx.lane_n % config.GRID_SQUARE_EVERY == 0 and \
                    min(a.offset(G, 0, ctx.odom.x, ctx.odom.y), a.offset(G, 1, ctx.odom.x, ctx.odom.y)) \
                    >= config.GRID_SQUARE_SIDE_MM:
                # Not in a corner zone: the creep runs the plow ~76 mm over the
                # line, which would push a corner tyre out.
                r = await grid_square_known(F, end_side, False)
            else:
                r = "end"
            return "capture" if r == "capture" else "end"
        cur = a.offset(G, gs, ctx.odom.x, ctx.odom.y)
        want = off
        ct_max = config.GRID_CT_MAX_DEG if abs(off - cur) < 30.0 else config.GRID_EDGE_CT_MAX_DEG
        if hug:
            dw = max(config.GRID_HUG_MIN_MM, dn - config.GRID_HUG_RATE * abs(drive.distance() - ctx.hug_d0))
            want = dw if near == gs else D - dw
        corr = clamp(config.GRID_CT_GAIN * (want - cur), -ct_max, ct_max)
        v = slow_speed(room)
        hold_heading(v, wrap180(h + sgn * corr))
        await wait(PERIOD)


def scan_square_ok():
    """Marker scan (tyre parked at a known point): squaring at the corner is
    safe unless the parked tyre is near."""
    P = ctx.tyre_pt
    return P is None or hypot(P[0] - ctx.odom.x, P[1] - ctx.odom.y) > 350.0


async def grid_inboard_lane_entry(F, G, gs, off, end_side):
    """Retry the lane once from a waypoint inside both measured sidelines."""
    if ctx.captured:
        return "capture"
    a = ctx.arena
    margin = config.GRID_EDGE_ENTRY_MM
    lo, hi = a.limits(F)
    lateral = clamp(off, margin, a.size(G) - margin)
    along = clamp(a.coord(F, ctx.odom.x, ctx.odom.y), lo + margin, hi - margin)
    waypoint = point_at(G, gs, along, lateral)
    r = await grid_goto(waypoint, avoid=ctx.tyre_pt)
    if r == "capture":
        return r
    if r != "ok":
        return "blocked"
    return await grid_turn_to(a.heading(F, end_side))


async def grid_reanchor_after_block():
    """Try a verified white-line fix at a reachable measured wall."""
    a = ctx.arena
    o = ctx.odom
    walls = [(a.offset(k, side, o.x, o.y), k, side)
             for k in (0, 1) for side in (0, 1) if a.measured[k][side]]
    for distance, k, side in sorted(walls):
        if distance < config.SENSOR_OFFSET_MM - 10.0:
            continue
        if await grid_turn_to(a.heading(k, side)) == "blocked":
            continue
        # Re-review #6: request exactly what the forward guard allows (plow
        # clearance minus GEOFENCE_MARGIN_MM), so a reachable wall is not
        # rejected because the guard stopped 20 mm before a further target.
        want = max(0.0, geofence_grid())
        moved = await grid_straight(want, config.GRID_LOC_SPEED)
        if ctx.captured:
            return "capture"
        # Review #4: square only after a completed guarded approach, or with a
        # line under a spot that lies on the intended wall. A fenced 0 mm
        # approach must not square on whatever line is ahead.
        # Re-review #5: a zero or negligible requested approach proves nothing
        # either; it needs line evidence like a short one.
        completed = (want > config.GRID_RETRY_APPROACH_TOL_MM
                     and moved >= want - config.GRID_RETRY_APPROACH_TOL_MM)
        if not completed and not await line_on_wall(k, side):
            ev("reanchor: approach {:.0f} of {:.0f} mm, no line on wall k{} s{} -> skip".format(
                moved, want, k, side))
            continue
        ctx.anchor_pt = None
        r = await grid_square_known(k, side, False, strict=True)
        if r in ("ok", "capture"):
            return r
    return "blocked"


async def line_on_wall(k, side):
    """A spot sees a line now, and every spot on a line maps onto wall (k, side)
    within the applicable retry tolerance (and it is the nearest wall)."""
    a = ctx.arena
    s = await tick()
    o = ctx.odom
    tol = (config.GRID_RETRY_WALL_TOL_MM if getattr(ctx, "odom_trusted", True)
           else config.GRID_EMERGENCY_FIX_MM)
    seen = False
    for which, spot in sensor_samples(s):
        if not is_boundary_left(spot):
            continue
        p = ahead(o.x, o.y, o.heading, SPOTS[which][0], SPOTS[which][1])
        d, kk, ss = a.nearest_wall(p[0], p[1])
        if (kk, ss) != (k, side) or abs(d) > tol:
            return False
        seen = True
    return seen


async def grid_lanes(F, G, gs, end_side):
    """Boustrophedon: lanes travel along family F, offsets from wall (G, gs)."""
    a = ctx.arena
    s = config.GRID_LANE_SPACING_MM
    o0 = config.GRID_EDGE_OFFSET_MM
    k = 0
    last = None
    blocked = 0
    tried_anchor = False
    while True:
        D = a.size(G)
        off = o0 + k * s
        if off > D - o0:
            off = D - o0
        if last is not None and off <= last + 5.0:
            return "done"
        if ctx.demo_map is not None:
            full, tail = divmod(max(0, D - 2 * o0), s)
            n = int(full) + 1 + (tail > 5.0)
            demo_checkpoint("SWEEP lane {}/{}".format(k + 1, n))
        try:
            r = await grid_goto_lane(F, G, gs, off, end_side)
            if r == "blocked" and config.GRID_INBOARD_LANE_ENTRY:
                r = await grid_inboard_lane_entry(F, G, gs, off, end_side)
            if r == "ok":
                blocked = 0
                ctx.sweep_stop_rule = None
                ctx.lane_n += 1        # controller state (squaring cadence)
                log_lane(F, G, gs, off, end_side)
                start = (ctx.odom.x, ctx.odom.y) if ctx.demo_map is not None else None
                try:
                    r = await grid_run_lane(F, G, gs, off, end_side)
                except TouchInterrupt:
                    if config.SHOW_MINIMAP or config.BEEP_EVENTS:
                        demo_checkpoint(lane_start=start)
                    raise
                if config.SHOW_MINIMAP or config.BEEP_EVENTS:
                    demo_checkpoint(lane_start=start)
                flush_log()
                ev("lane {} F{} off {:.0f} -> {}".format(k, F, off, r))
        except TouchInterrupt:
            if not ctx.finding_marker:
                raise
            r = "capture"
        if r == "capture":
            if not ctx.finding_marker or marker_center() is not None:
                return r
            await grid_defer_capture()
        if r == "blocked":
            blocked += 1
            ev("lane {} blocked (no clear turn) -> next lane".format(k))
            if blocked >= 2 and not config.GRID_REPLAN_BLOCKED_LANES:
                ctx.sweep_stop_rule = ctx.turn_block_rule
                return "blocked"
            if config.GRID_REPLAN_BLOCKED_LANES:
                if config.SHOW_MINIMAP or config.BEEP_EVENTS:
                    demo_checkpoint("RECOVER", event="replan")
                if blocked >= 2 and not tried_anchor:
                    tried_anchor = True
                    r = await grid_reanchor_after_block()
                    if r == "capture":
                        return r
                    if r == "ok":
                        blocked = 0
                        continue
                ctx.sweep_stop_rule = ctx.turn_block_rule
        if ctx.parked is not None and marker_center() is not None:
            return "parked"
        if ctx.replan:
            if config.SHOW_MINIMAP or config.BEEP_EVENTS:
                demo_checkpoint(event="replan")
            ctx.replan = False
            return "replan"
        last = off
        k += 1
        end_side = 1 - end_side


async def grid_sweep(pass_no):
    """One full sweep from the nearest corner. LANE_PLAN long_axis: lanes along
    the long axis (fewer lane changes); first_wall: lanes parallel to W1.
    Odd passes turn the lanes 90 degrees (fills lane-end gaps)."""
    a = ctx.arena
    if config.LANE_PLAN == "long_axis":
        F = 0 if a.size(0) >= a.size(1) else 1
    else:
        F = 1
    if pass_no % 2 == 1:
        F = 1 - F
    G = 1 - F
    x, y = ctx.odom.x, ctx.odom.y
    gs = 0 if a.offset(G, 0, x, y) < a.offset(G, 1, x, y) else 1
    end_side = 1 if a.offset(F, 0, x, y) < a.offset(F, 1, x, y) else 0
    return await grid_lanes(F, G, gs, end_side)


# ---------------------------------------------------------- carrying
async def grid_seat():
    """Push the tyre home (GRID_SEAT_MM at GRID_SEAT_SPEED, inside the tyre
    fence) and require the touch to stay pressed."""
    for _ in range(int(config.GRID_SEAT_MM / config.GRID_SEAT_SPEED * 1000 / PERIOD) + 1):
        s = await tick()
        if ctx.pressed_n == 0:
            drive.brake()
            return False
        if geofence_grid(carrying=True) <= 2.0 or is_boundary(s):
            break
        drive.drive(config.GRID_SEAT_SPEED, 0)
        await wait(PERIOD)
    drive.brake()
    return ctx.pressed_n > 0


async def grid_carry_arc(target):
    """Tight forward arc (R ~ 65 mm) to `target` heading while carrying."""
    d = wrap180(target - ctx.odom.heading)
    sgn = 1.0 if d > 0 else -1.0
    while abs(wrap180(target - ctx.odom.heading)) > 2.0:
        await tick()
        if carry_lost():
            drive.brake()
            return "lost"
        if geofence_grid() < -10.0:
            drive.brake()
            return "blocked"
        drive.drive(config.CARRY_ARC_SPEED, sgn * config.CARRY_TURN_RATE)
        await wait(PERIOD)
    drive.brake()
    return "ok"


async def grid_carry_to(pt, lead, tol, fence=True, max_ms=40000):
    """Carry to pt (lead > 0: put the tyre centre on pt). Tight arcs when the
    bearing is off by more than CARRY_ARC_REL_DEG, pure pursuit otherwise. A
    large turn next to a wall goes the long way round (away from the wall)."""
    t0 = ctx.now()
    whites = 0
    best = 1e9
    arc = 0.0
    while ctx.now() - t0 < max_ms:
        s = await tick()
        if carry_lost():
            drive.brake()
            return "lost"
        rel, dist = ctx.odom.bearing_to(pt[0], pt[1])
        rem = dist - lead
        if rem < best:
            best = rem
        if rem < tol:
            drive.brake()
            return "arrived" if abs(rel) < 30 else "missed"
        if abs(rel) > 100 and best < 80 and rem > best + 30:
            drive.brake()
            return "missed"
        if is_boundary(s):
            whites += 1
            if whites >= config.EDGE_CONFIRM_SAMPLES:
                drive.brake()
                return "white"
        else:
            whites = 0
        if ctx.stall_ms >= config.STALL_MS:
            drive.brake()
            return "stall"
        if abs(rel) > config.CARRY_ARC_REL_DEG:
            if arc == 0.0:
                arc = 1.0 if rel > 0 else -1.0
                if abs(rel) > 90.0:
                    side = geofence_grid(wrap180(ctx.odom.heading + 90.0 * arc), True)
                    other = geofence_grid(wrap180(ctx.odom.heading - 90.0 * arc), True)
                    if side < config.NEAR_WALL_MM and other > side:
                        arc = -arc
            v = config.CARRY_ARC_SPEED if geofence_grid() < config.NEAR_WALL_MM else config.CARRY_SPEED
            w = arc * config.CARRY_TURN_RATE
        else:
            arc = 0.0
            v = config.CARRY_SPEED
            if lead:
                v = min(v, 25.0 + rem)
            w = clamp(config.PURSUIT_GAIN * rel, -config.CARRY_TURN_RATE, config.CARRY_TURN_RATE)
        if fence:
            room = geofence_grid()
            if room <= v * PERIOD / 1000.0 + 1.0:
                if arc == 0.0 or room < -10.0:
                    drive.brake()
                    return "blocked"
                v = min(v, 20.0)
        drive.drive(v, w)
        await wait(PERIOD)
    drive.brake()
    return "timeout"


def paper_extent(k, side):
    """(min, max) along-wall coordinate of the red hits on wall (k, side)."""
    a = ctx.arena
    va = a.axes[1 - k]
    al = []
    for p in ctx.marker_pts:
        if -config.MARKER_SIDE_MM <= a.offset(k, side, p[0], p[1]) <= 60.0:
            al.append(va[0] * p[0] + va[1] * p[1])
    if not al:
        return None
    return min(al), max(al)


def interior_marker(c):
    return (ctx.marker_first and c is not None
            and wall_margin(c[0], c[1]) > config.MARKER_SIDE_MM)


def grid_target():
    c = marker_center()
    if c is None or ctx.arena is None:
        return None
    a = ctx.arena
    if ctx.paper is not None:
        k, side, a_c, D = ctx.paper
        w = a.limits(k)[side]
        e = a.axes[k]
        va = a.axes[1 - k]
        sgn = -1.0 if side == 1 else 1.0
        inward = (sgn * e[0], sgn * e[1])
        # Tyre estimate uncertainty is [t - slack, t] (a tyre wedged on an arm
        # sits ahead of OBJ_LEAD): centre it on the inside part [0, D].
        t = min((D + config.GRID_TARGET_SLACK_MM) / 2.0, D - 3.0)
        if t < 4.0:
            t = 4.0
        return ((w * e[0] + a_c * va[0] + t * inward[0], w * e[1] + a_c * va[1] + t * inward[1]),
                inward)
    d, k, side = a.nearest_wall(c[0], c[1])
    if interior_marker(c):
        return c, vec(a.heading(k, 1 - side))
    w = a.limits(k)[side]
    if w is None:
        return None
    return paper_target(ctx.marker_pts, w, a.axes[k], side, a.axes[1 - k], config.MARKER_SIDE_MM,
                        config.MARKER_MIN_HITS, config.MARKER_REJECT_MM)


async def grid_deliver():
    """Shortest safe path: straight at the target when already inside the
    approach cone, else via a waypoint APPROACH_STANDOFF_MM inside it."""
    ctx.phase = "deliver"
    if config.SHOW_MINIMAP or config.BEEP_EVENTS:
        demo_checkpoint("DELIVERING")
    t = grid_target()
    if t is None:
        return "fail"
    pt, inward = t
    ctx.target = pt
    ctx.waypoint = (pt[0] + inward[0] * config.APPROACH_STANDOFF_MM,
                    pt[1] + inward[1] * config.APPROACH_STANDOFF_MM)
    o = ctx.odom
    vx, vy = o.x - pt[0], o.y - pt[1]
    dist = hypot(vx, vy)
    cone = dist > config.OBJ_LEAD_MM + 120.0 and (vx * inward[0] + vy * inward[1]) > 0.87 * dist
    if not cone:
        r = await grid_carry_to(ctx.waypoint, 0.0, 50.0)
        ev("deliver waypoint:", r)
        if r == "lost":
            return "lost"
        if r not in ("arrived", "missed"):
            return "fail"
    r = await grid_carry_to(pt, config.OBJ_LEAD_MM, config.DELIVER_TOL_MM, fence=False)
    left = ctx.odom.bearing_to(pt[0], pt[1])[1] - config.OBJ_LEAD_MM
    ev("deliver target:", r, "left {:.0f}".format(left))
    if r == "lost":
        return "lost"
    if r == "arrived" or (r == "white" and left <= 45.0):
        p = seat_point()
        if not await grid_release_delivered():
            return "release_blocked"
        log_xy("DELIVERED", p[0], p[1])
        return "delivered"
    return "fail"


async def carry_wall_leg(k, side, end_side):
    """Carry along wall (k, side) toward wall (1-k, end_side), centre
    CARRY_WALL_OFFSET_MM from the line (wall-side spot ~23 mm inside it).
    Returns 'marker' (paper passed) / 'corner' / 'lost' / 'blocked'."""
    a = ctx.arena
    h = a.heading(1 - k, end_side)
    sgn = lane_sign(h, a.heading(k, 1 - side))
    want = config.CARRY_WALL_OFFSET_MM
    n0 = len(ctx.marker_pts)
    red_at = None
    ctx.side_on = False
    while True:
        s = await tick()
        if carry_lost():
            drive.brake()
            return "lost"
        if is_boundary(s):
            if await grid_side_touch(s, 1 - k, end_side, k) == "end":
                drive.brake()
                return "corner"
        else:
            ctx.side_on = False
        if len(ctx.marker_pts) > n0:
            n0 = len(ctx.marker_pts)
            red_at = drive.distance()
        if red_at is not None and abs(drive.distance() - red_at) > 60.0 and marker_center() is not None:
            drive.brake()
            return "marker"
        room = geofence_grid()
        if room <= config.CARRY_CORNER_ROOM_MM:
            drive.brake()
            return "corner"
        cur = a.offset(k, side, ctx.odom.x, ctx.odom.y)
        corr = clamp(0.5 * (want - cur), -20.0, 20.0)
        err = wrap180(wrap180(h + sgn * corr) - ctx.odom.heading)
        drive.drive(config.CARRY_SPEED, clamp(config.KP_HEADING * err, -config.CARRY_TURN_RATE,
                                              config.CARRY_TURN_RATE))
        await wait(PERIOD)


async def carry_find_marker():
    """Marker unknown at capture: keep the tyre and run along the walls (one
    lap) until the paper has been passed."""
    ctx.phase = "carry_scan"
    a = ctx.arena
    o = ctx.odom
    d, k, side = a.nearest_wall(o.x, o.y)
    h0 = a.heading(1 - k, 0)
    end_side = 0 if abs(wrap180(h0 - o.heading)) <= 90.0 else 1
    # Turn onto the leg first (tight arc; along the nearest wall).
    r = await grid_carry_arc(a.heading(1 - k, end_side))
    if r != "ok":
        return r
    for leg in range(5):
        r = await carry_wall_leg(k, side, end_side)
        ev("carry scan leg", leg, r)
        if r != "corner":
            return r
        nk, nside = 1 - k, end_side
        end_side = 1 - side
        k, side = nk, nside
        r = await grid_carry_arc(a.heading(1 - k, end_side))
        if r != "ok":
            return r
    return "none"


async def grid_spiral(P):
    """Back up, then a square spiral around P (radius grows SPIRAL_STEP_MM per
    90 deg, i.e. ~100 mm per lap, under the 110 mm capture width)."""
    ctx.phase = "recover"
    if config.SHOW_MINIMAP or config.BEEP_EVENTS:
        demo_checkpoint("LOST-SPIRAL" if ctx.demo_state == "LOST-SPIRAL" else "RECOVER")
    a = ctx.arena
    await grid_straight(-config.BACKOFF_MM)
    rel, _ = ctx.odom.bearing_to(P[0], P[1])
    h = wrap180(ctx.odom.heading + rel)
    m = config.GRID_EDGE_OFFSET_MM + 20.0
    for n in range(config.SPIRAL_LEGS):
        if n == 0:
            q = P
        else:
            r = config.SPIRAL_R0_MM + config.SPIRAL_STEP_MM * n
            q = ahead(P[0], P[1], h + 90.0 * n, r)
        # Keep the waypoint inside the arena (robot centre).
        for kk in (0, 1):
            lo, hi = a.limits(kk)
            u, v = a.axes[kk]
            c = u * q[0] + v * q[1]
            cc = clamp(c, lo + m, hi - m)
            q = (q[0] + (cc - c) * u, q[1] + (cc - c) * v)
        rel, dist = ctx.odom.bearing_to(q[0], q[1])
        if await grid_turn_to(wrap180(ctx.odom.heading + rel)) == "blocked":
            continue
        await grid_straight(dist + (80.0 if n == 0 else 0.0))
        if ctx.captured:
            return True
    return False


def wall_margin(x, y):
    """Smallest distance from (x, y) to any wall (inside positive)."""
    return ctx.arena.nearest_wall(x, y)[0]


async def grid_release(back=None):
    """Leave the tyre where it is (V plow: reversing releases it)."""
    ctx.carrying = False
    ctx.captured = False
    ctx.pressed_n = 0
    moved = await grid_straight(-(config.GRID_RELEASE_BACK_MM if back is None else back))
    ctx.captured = False                # the touch was still pressed while backing off
    ctx.pressed_n = 0
    return moved


def release_clearance():
    """Reverse needed after a push before the plow front is clear of the tyre."""
    return config.PLOW_FRONT_MM - config.OBJ_LEAD_MM + config.TIRE_RADIUS_MM + 10.0


async def grid_release_delivered():
    """Leave a delivered tyre with a guarded reverse and verify plow clearance."""
    drive.brake()
    if not getattr(ctx, "grid", True):
        b = ctx.boundary
        if not ctx.odom_trusted or b is None or not any(
                wall is not None for pair in b.bounds for wall in pair):
            ev("release: no trusted wall map, stop")
            return False
    if getattr(config, "SHOW_MINIMAP", False) or getattr(config, "BEEP_EVENTS", False):
        demo_checkpoint("DELIVERING")
    ev3.light.on(Color.GREEN)
    if not getattr(config, "BEEP_EVENTS", False):
        ev3.speaker.beep(1500, 300)
    moved = await grid_release(config.FINISH_BACK_MM)
    need = release_clearance()
    if moved < need:
        drive.brake()
        ev("release: retreat {:.0f} mm < {:.0f} mm needed, stop".format(moved, need))
        return False
    return True


async def grid_goto(pt, avoid=None):
    """Drive (empty) to pt by in-place turns and fenced straights, with one
    detour waypoint when the straight line passes the tyre at `avoid`.
    Returns 'ok', 'capture' (touched something) or 'short'."""
    o = ctx.odom
    wps = [pt]
    if avoid is not None:
        ax, ay = pt[0] - o.x, pt[1] - o.y
        L = hypot(ax, ay)
        if L > 1.0:
            ux, uy = ax / L, ay / L
            t = clamp((avoid[0] - o.x) * ux + (avoid[1] - o.y) * uy, 0.0, L)
            cx, cy = o.x + ux * t, o.y + uy * t
            if hypot(avoid[0] - cx, avoid[1] - cy) < config.GRID_AVOID_MM:
                best = None
                for sgn in (1.0, -1.0):
                    d = (avoid[0] - sgn * uy * config.GRID_DETOUR_MM, avoid[1] + sgn * ux * config.GRID_DETOUR_MM)
                    m = wall_margin(d[0], d[1])
                    if best is None or m > best[0]:
                        best = (m, d)
                wps = [best[1], pt]
    for q in wps:
        rel, dist = ctx.odom.bearing_to(q[0], q[1])
        if dist < 10.0:
            continue
        if await grid_turn_to(wrap180(ctx.odom.heading + rel)) == "blocked":
            return "short"
        got = await grid_straight(dist)
        if ctx.captured:
            return "capture"
        if got < dist - 25.0:
            return "short"
    return "ok"


def straight_contact_grace(final, sample):
    """Allow a bounded re-contact window only on a fenced interior push."""
    return (config.CARRY_CONFIRM_STRAIGHT and not final
            and ctx.now() - ctx.last_press <= 2 * config.LOST_MS
            and ctx.odom_trusted and not is_boundary(sample)
            and wall_margin(*seat_point()) > config.NEAR_WALL_MM
            and wall_margin(ctx.odom.x, ctx.odom.y) > config.NEAR_WALL_MM
            and geofence_grid() > config.NEAR_WALL_MM and ctx.stall_ms == 0)


async def grid_push_leg(P, X, tol, final):
    """Aligned push: stage behind the tyre at P on the line P -> X, then push
    it straight to X (no turning with the tyre). Returns 'ok' / 'infeasible'
    / 'miss' (never touched it) / 'lost' / 'white' (final leg: a spot reached
    the paper or line first) / 'blocked'."""
    dx, dy = X[0] - P[0], X[1] - P[1]
    L = hypot(dx, dy)
    if L < tol:
        return "ok"
    ux, uy = dx / L, dy / L
    back = config.OBJ_LEAD_MM + config.GRID_STAGE_MM
    S = (P[0] - ux * back, P[1] - uy * back)
    if wall_margin(S[0], S[1]) < config.GRID_STAGE_WALL_MM:
        return "infeasible"
    h = wrap180(heading_of(ux, uy))
    if ctx.carrying:
        rel, _ = ctx.odom.bearing_to(X[0], X[1])
        if abs(rel) < 12.0 and abs(wrap180(ctx.odom.heading - h)) < 12.0:
            S = None                    # already behind it and aimed: keep pushing
        else:
            await grid_release()
    if S is not None:
        r = await grid_goto(S, avoid=P)
        if r == "capture":
            return "lost"               # bumped it while repositioning: re-plan from here
        if r == "short":
            return "blocked"            # staging not reached: never push from a wrong spot
        if await grid_turn_to(h) == "blocked":
            return "blocked"
    ctx.phase = "deliver" if final else "carry"
    if config.SHOW_MINIMAP or config.BEEP_EVENTS:
        demo_checkpoint("DELIVERING" if final else "PUSHING")
    touched = ctx.carrying
    if touched:
        ctx.last_press = ctx.now()
    whites = 0
    d0 = drive.distance()
    ctx.push_ticks = 0                  # ticks since first contact
    ctx.push_pressed = 0                # ... with the touch pressed
    ctx.push_red_d = None               # drive.distance() of the last red reading
    while True:
        s = await tick()
        if ctx.captured and not touched:
            touched = True
            ctx.carrying = True
            ctx.last_press = ctx.now()
        if touched:
            ctx.push_ticks += 1
            if ctx.pressed_n > 0:
                ctx.push_pressed += 1
        for _w, ss in sensor_samples(s):
            if ss.label == FINISH:
                ctx.push_red_d = drive.distance()
        if touched and carry_lost() and not straight_contact_grace(final, s):
            drive.brake()
            return "lost"
        if touched:
            q = seat_point()
            rem = (X[0] - q[0]) * ux + (X[1] - q[1]) * uy
            if rem <= tol:
                drive.brake()
                return "ok"
        elif abs(drive.distance() - d0) > back + config.GRID_MISS_MM:
            drive.brake()
            return "miss"
        if is_boundary(s):
            whites += 1
            if whites >= config.EDGE_CONFIRM_SAMPLES:
                drive.brake()
                return "white"
        else:
            whites = 0
        if ctx.stall_ms >= config.STALL_MS:
            drive.brake()
            return "blocked"
        v = config.CARRY_SPEED if touched else config.SWEEP_SPEED
        if touched and not final:
            room = geofence_grid()
            if room <= v * PERIOD / 1000.0 + 1.0:
                drive.brake()
                return "blocked"
        if touched:
            v = min(v, 25.0 + 2.0 * max(0.0, rem))
        # steer along the line P -> X (cross-track on the robot centre)
        o = ctx.odom
        cross = -(o.x - P[0]) * uy + (o.y - P[1]) * ux
        aim = wrap180(h + clamp(config.GRID_CT_GAIN * cross, -6.0, 6.0))
        err = wrap180(aim - o.heading)
        drive.drive(v, clamp(config.KP_HEADING * err, -12.0, 12.0))
        await wait(PERIOD)


async def grid_measure_paper():
    """Empty plow: measure the paper before delivering. Along the wall: the
    extent of red hits (scan a lane at GRID_SCAN_OFFSET_MM past the paper if
    the hits span less than 100 mm). Across: one perpendicular probe at the
    paper centre; the red onsets of both spots give the depth of the paper's
    inner edge inside the line. Sets ctx.paper = (k, side, along, depth)."""
    a = ctx.arena
    c = marker_center()
    if c is None:
        return
    if ctx.carrying:
        ctx.tyre_pt = seat_point()
        await grid_release()
    ctx.phase = "marker_probe"
    d, k, side = a.nearest_wall(c[0], c[1])
    va = a.axes[1 - k]
    ext = paper_extent(k, side)
    if ext is None or ext[1] - ext[0] < 100.0:
        a_c = (va[0] * c[0] + va[1] * c[1]) if ext is None else (ext[0] + ext[1]) / 2.0
        o = ctx.odom
        dirn = 1.0 if (va[0] * o.x + va[1] * o.y) < a_c else -1.0
        start = a_c - dirn * 200.0
        lo, hi = a.limits(1 - k)
        start = clamp(start, lo + 150.0, hi - 150.0)
        S = point_at(k, side, start, 200.0)
        await grid_goto(S, avoid=ctx.tyre_pt)
        ctx.captured = False
        ctx.pressed_n = 0
        F = 1 - k
        end_side = 1 if dirn > 0 else 0
        ctx.scan_marker = True
        try:
            r = await grid_goto_lane(F, k, side, config.GRID_SCAN_OFFSET_MM, end_side)
            if r != "capture":
                r = await grid_run_lane(F, k, side, config.GRID_SCAN_OFFSET_MM, end_side)
        finally:
            ctx.scan_marker = False
        if r == "capture":
            ctx.tyre_pt = seat_point()
            await grid_release()
        ext = paper_extent(k, side)
        if ext is None:
            return
    a_c = (ext[0] + ext[1]) / 2.0
    S = point_at(k, side, a_c, 220.0)
    await grid_goto(S, avoid=ctx.tyre_pt)
    if ctx.captured:
        ctx.tyre_pt = seat_point()
        await grid_release()
        await grid_goto(S, avoid=ctx.tyre_pt)
    h = a.heading(k, side)
    if await grid_turn_to(h) == "blocked":
        return
    m = await square_measure(h, 220.0 - config.SENSOR_OFFSET_MM + 60.0, config.GRID_DISCOVER_SPEED)
    depths = []
    for which, kind, pose in ((0, m["kl"], m["pl"]), (1, m["kr"], m["pr"])):
        if kind == FINISH and pose is not None:
            p = ahead(pose[0], pose[1], pose[2], SPOTS[which][0], SPOTS[which][1])
            depths.append(a.offset(k, side, p[0], p[1]))
    await grid_straight(-120.0)
    if ctx.captured:
        ctx.tyre_pt = seat_point()
        await grid_release()
    if depths:
        D = clamp(sum(depths) / len(depths), 5.0, config.MARKER_SIDE_MM)
    else:
        e = paper_extent(k, side)
        D = 25.0
    ctx.paper = (k, side, a_c, D)
    ctx.paper_extent = ext[1] - ext[0]
    ev("paper: wall k={} side={} along {:.0f} extent {:.0f} depth {:.0f} ({} probes)".format(
        k, side, a_c, ext[1] - ext[0], D, len(depths)))


def point_at(k, side, along, depth):
    """Odometry point `depth` inside wall (k, side) at along-wall coordinate `along`."""
    a = ctx.arena
    w = a.limits(k)[side]
    e = a.axes[k]
    va = a.axes[1 - k]
    sgn = -1.0 if side == 1 else 1.0
    return (w * e[0] + along * va[0] + sgn * depth * e[0], w * e[1] + along * va[1] + sgn * depth * e[1])


def tyre_estimate():
    return seat_point() if ctx.carrying else ctx.tyre_pt


def stage_ok(P, X):
    """Can the robot stand behind the tyre at P on the line P -> X?"""
    dx, dy = X[0] - P[0], X[1] - P[1]
    L = hypot(dx, dy)
    if L < 1.0:
        return True
    back = config.OBJ_LEAD_MM + config.GRID_STAGE_MM
    S = (P[0] - dx / L * back, P[1] - dy / L * back)
    return wall_margin(S[0], S[1]) >= config.GRID_STAGE_WALL_MM


def slide_point(P, X):
    """P moved along its nearest wall to X's along-wall coordinate (kept
    clear of the perpendicular walls)."""
    a = ctx.arena
    d, k, side = a.nearest_wall(P[0], P[1])
    va = a.axes[1 - k]
    lo, hi = a.limits(1 - k)
    ap = va[0] * P[0] + va[1] * P[1]
    ax = clamp(va[0] * X[0] + va[1] * X[1], lo + config.GRID_SLIDE_END_MM, hi - config.GRID_SLIDE_END_MM)
    return (P[0] + (ax - ap) * va[0], P[1] + (ax - ap) * va[1])


async def grid_aligned_deliver():
    """Deliver by straight pushes (no turning with the tyre):
    tyre -> standoff point in front of the paper -> target. A tyre next to a
    wall cannot be pushed inward from behind; it is first slid along its wall
    (to the standoff's along coordinate), and if the paper still is not
    reachable that way it is carried out with arcs. Returns 'delivered' /
    'lost' / 'miss' / 'fail' / 'infeasible'."""
    if config.SHOW_MINIMAP or config.BEEP_EVENTS:
        demo_checkpoint("DELIVERING")
    if ctx.paper is None and not interior_marker(marker_center()):
        await grid_measure_paper()
    t = grid_target()
    if t is None:
        return "fail"
    pt, inward = t
    ctx.target = pt
    W = (pt[0] + inward[0] * config.APPROACH_STANDOFF_MM, pt[1] + inward[1] * config.APPROACH_STANDOFF_MM)
    P = tyre_estimate()
    vx, vy = P[0] - pt[0], P[1] - pt[1]
    dist = hypot(vx, vy)
    inside = interior_marker(pt)
    via_standoff = (config.GRID_INTERIOR_FINAL_STANDOFF and not inside and ctx.odom_trusted
                    and wall_margin(P[0], P[1]) > config.PLOW_FRONT_MM
                    and hypot(P[0] - W[0], P[1] - W[1]) > 60.0 and stage_ok(P, W))
    if (not via_standoff and (inside or (dist > 120.0 and (vx * inward[0] + vy * inward[1]) > 0.8 * dist))
            and stage_ok(P, pt)):
        legs = [pt]
    elif stage_ok(P, W):
        legs = [W, pt]
    else:
        X1 = slide_point(P, W)
        if stage_ok(P, X1) and stage_ok(X1, W):
            legs = [X1, W, pt]
        elif stage_ok(P, X1) and stage_ok(X1, pt):
            legs = [X1, pt]
        else:
            X2 = slide_point(P, pt)
            if stage_ok(P, X2) and stage_ok(X2, pt):
                legs = [X2, pt]
            else:
                legs = ["arc", pt]
    ev("deliver plan:", len(legs), "legs", "arc" if "arc" in legs else "")
    for X in legs:
        if X == "arc":
            r = await grid_carry_out(P, W)
            if r != "ok":
                return r
            P = seat_point()
            ctx.tyre_pt = P
            continue
        final = X is pt
        r = await grid_push_leg(P, X, config.DELIVER_TOL_MM if final else 30.0, final)
        ev("push leg", "final" if final else "via", r)
        if final and r in ("ok", "white"):
            r = final_push_check(pt, inward)
        if r != "ok":
            ctx.tyre_pt = seat_point() if ctx.carrying else P
            return r
        P = seat_point()
        ctx.tyre_pt = P
    red_late = ctx.push_red_d is not None and abs(drive.distance() - ctx.push_red_d) <= 60.0
    if not await grid_release_delivered():
        return "release_blocked"
    ok = True if red_late else await confirm_tyre(P)
    if ok == "blocked":
        return "release_blocked"
    if not ok:
        ev("delivery not confirmed")
        return "unconfirmed"
    log_xy("DELIVERED", P[0], P[1])
    return "delivered"


def final_push_check(pt, inward):
    """Codex #4: the final push only counts with a sustained, confirmed touch,
    and with the estimated tyre centre on the measured inside part of the paper
    on BOTH axes (along the wall and across it)."""
    if not ctx.carrying or ctx.now() - ctx.last_press > config.LOST_MS:
        ev("final push: touch not held")
        return "unconfirmed"
    if ctx.push_ticks and ctx.push_pressed < config.GRID_PUSH_PRESSED_FRAC * ctx.push_ticks:
        ev("final push: touch held only {}/{}".format(ctx.push_pressed, ctx.push_ticks))
        return "unconfirmed"
    if ctx.paper is None:
        if interior_marker(pt):
            q = seat_point()
            return "ok" if hypot(q[0] - pt[0], q[1] - pt[1]) <= 25.0 else "unconfirmed"
        return "ok"
    a = ctx.arena
    k, side, a_c, D = ctx.paper
    q = seat_point()
    va = a.axes[1 - k]
    along = (q[0] - pt[0]) * va[0] + (q[1] - pt[1]) * va[1]
    depth = a.offset(k, side, q[0], q[1])
    tol = max(config.GRID_ALONG_TOL_MM, ctx.paper_extent / 2.0 - 25.0)
    if abs(along) > tol or depth < -5.0 or depth > D + 5.0:
        ev("final push: off target along {:.0f} depth {:.0f} (D {:.0f})".format(along, depth, D))
        return "unconfirmed"
    return "ok"


async def confirm_tyre(P):
    """After the release: creep back and require the touch to press again
    with the tyre estimate within GRID_CONFIRM_TOL_MM of P (an empty plow or a
    tyre left elsewhere does not)."""
    rel, dist = ctx.odom.bearing_to(P[0], P[1])
    if abs(rel) > 30.0:
        return False
    ctx.captured = False
    ctx.pressed_n = 0
    d0 = drive.distance()
    limit = dist - config.OBJ_LEAD_MM + config.GRID_CONFIRM_TOL_MM
    ok = False
    while abs(drive.distance() - d0) < limit:
        s = await tick()
        if ctx.pressed_n > 0:
            q = seat_point()
            ok = hypot(q[0] - P[0], q[1] - P[1]) <= config.GRID_CONFIRM_TOL_MM + 20.0
            break
        if is_boundary(s):
            break
        drive.drive(config.GRID_SEAT_SPEED, 0)
        await wait(PERIOD)
    drive.brake()
    # Re-review #4: leave with the guarded grid reverse. The plow must clear the
    # tyre again: the full release distance after a touch, else the creep.
    touched = ctx.pressed_n > 0
    creep = abs(drive.distance() - d0)
    need = release_clearance() if touched else min(release_clearance(), creep)
    moved = await grid_release(config.FINISH_BACK_MM)
    if moved < need - config.BACKOFF_TOL_MM:
        drive.brake()
        ev("confirm: retreat {:.0f} mm < {:.0f} mm needed, stop".format(moved, need))
        return "blocked"
    return ok


async def grid_carry_out(P, W):
    """Tyre against a wall with no straight push toward the paper: seat it with
    a short push along the wall (or toward it), then carry it to W with arcs."""
    a = ctx.arena
    if not ctx.carrying:
        d, k, side = a.nearest_wall(P[0], P[1])
        va = a.axes[1 - k]
        best = None
        for sgn in (1.0, -1.0):
            X = (P[0] + sgn * va[0] * 20.0, P[1] + sgn * va[1] * 20.0)
            if stage_ok(P, X):
                m = wall_margin(X[0], X[1])
                if best is None or m > best[0]:
                    best = (m, X)
        if best is None:
            e = a.axes[k]
            sg = 1.0 if side == 1 else -1.0
            best = (0.0, (P[0] + sg * e[0] * 10.0, P[1] + sg * e[1] * 10.0))
        r = await grid_push_leg(P, best[1], 15.0, False)
        ev("carry out: seat", r)
        if r != "ok" or not ctx.carrying:
            return "miss" if r == "ok" else r
    ctx.phase = "carry"
    r = await grid_carry_to(W, 0.0, 80.0)
    ev("carry out:", r)
    if r in ("arrived", "missed"):
        return "ok"
    return "lost" if r == "lost" else "fail"


async def grid_marker_scan(legs=9):
    """Find the marker with an empty plow (tyre parked): lanes along the walls
    at GRID_EDGE_OFFSET_MM (the wall-side spot ~23 mm inside the line); the
    lane ends square on the corners. Stops once the paper has been passed."""
    a = ctx.arena
    o = ctx.odom
    d, k, side = a.nearest_wall(o.x, o.y)
    F = 1 - k
    end_side = 1 if a.offset(F, 0, o.x, o.y) < a.offset(F, 1, o.x, o.y) else 0
    ctx.scan_marker = True
    try:
        for leg in range(legs):
            if leg == 4:
                # Second lap the other way round: each leg starts with a slanted
                # entry, so the start corners of lap 1 are scanned from the
                # other end now.
                end_side = 1 - end_side
            if ctx.demo_map is not None:
                demo_checkpoint("SWEEP lane {}/{}".format(leg + 1, legs))
            # The return lap runs farther from the sideline for wheel clearance
            # when the first lap saw no paper.
            off = config.GRID_SCAN_OFFSET_MM + (15.0 if leg >= 4 else 0.0)
            try:
                r = await grid_goto_lane(F, k, side, off, end_side)
                if r == "ok":
                    ctx.lane_n += 1
                    log_lane(F, k, side, off, end_side)
                    start = (ctx.odom.x, ctx.odom.y) if ctx.demo_map is not None else None
                    try:
                        r = await grid_run_lane(F, k, side, off, end_side)
                    except TouchInterrupt:
                        if config.SHOW_MINIMAP or config.BEEP_EVENTS:
                            demo_checkpoint(lane_start=start)
                        raise
                    if config.SHOW_MINIMAP or config.BEEP_EVENTS:
                        demo_checkpoint(lane_start=start)
                    flush_log()
            except TouchInterrupt:
                r = "capture"
            ev("marker scan leg", leg, r, marker_center())
            if r == "capture":
                if ctx.finding_marker:
                    if marker_center() is not None:
                        return "capture"
                    await grid_defer_capture()
                else:
                    if config.BEEP_EVENTS:
                        demo_event("capture")
                    ctx.tyre_pt = seat_point()
                    await grid_release()
            if marker_center() is not None and r == "marker":
                return "marker"
            nk, nside = F, end_side
            end_side = 1 - side
            F, k, side = k, nk, nside
    finally:
        ctx.scan_marker = False
    return "marker" if marker_center() is not None else "none"


async def grid_defer_capture():
    """Record the touch without a seating push, then resume the marker search."""
    armed = ctx.touch_irq
    ctx.touch_irq = False
    drive.brake()
    p = ctx.touch_point if ctx.touch_point is not None else seat_point()
    ctx.tyre_pt = ctx.parked = p
    log_xy("CAPTURE", p[0], p[1])
    if config.SHOW_MINIMAP or config.BEEP_EVENTS:
        demo_checkpoint("CAPTURE", event="capture")
    await grid_release()
    ctx.touch_irq = armed


async def grid_spiral_recover():
    """Loss/miss: back up and spiral around the last tyre estimate."""
    P = tyre_estimate()
    log_xy("LOSS", P[0], P[1])
    if config.SHOW_MINIMAP or config.BEEP_EVENTS:
        demo_checkpoint("LOST-SPIRAL" if config.LOSS_SPIRAL else "RECOVER", event="loss")
    ctx.lost_objects += 1
    ctx.carrying = False
    ctx.captured = False
    ctx.pressed_n = 0
    if not config.LOSS_SPIRAL:
        await grid_straight(-config.BACKOFF_MM)
        return False
    if await grid_spiral(P) and await grid_seat():
        q = seat_point()
        log_xy("RECOVER", q[0], q[1])
        if config.SHOW_MINIMAP or config.BEEP_EVENTS:
            demo_checkpoint("RECOVER", event="capture")
        ctx.carrying = True
        ctx.last_press = ctx.now()
        ctx.tyre_pt = q
        return True
    return False


async def grid_capture_flow(mode, parked=False):
    """Capture confirmed by touch (or a tyre parked at ctx.tyre_pt when
    parked=True). Returns a final result, or 'resume'."""
    ctx.phase = "capture"
    if config.SHOW_MINIMAP or config.BEEP_EVENTS:
        demo_checkpoint("CAPTURE", event=None if parked else "capture")
    if mode == "capture":
        p = seat_point()
        log_xy("CAPTURE", p[0], p[1])
        return "CAPTURED (touch, unverified)"
    if not parked:
        if not await grid_seat():
            ev("capture did not stay seated")
            ctx.captured = False
            ctx.pressed_n = 0
            return "resume"
        ctx.captures += 1
        ctx.carrying = True
        ctx.last_press = ctx.now()
        p = seat_point()
        ctx.tyre_pt = p
        log_xy("CAPTURE", p[0], p[1])
    tries = 0
    unconfirmed = 0
    while tries < 6:
        if config.SHOW_MINIMAP or config.BEEP_EVENTS:
            demo_checkpoint("PUSHING")
        tries += 1
        if marker_center() is None:
            if config.CAPTURE_STOP_SEARCH and ctx.carrying:
                r = await carry_find_marker()
                ev("carry scan:", r, "marker", marker_center())
                if r == "lost":
                    if not await grid_spiral_recover():
                        await grid_straight(-config.BACKOFF_MM)
                        return "resume"
                    continue
                if marker_center() is None:
                    await grid_release()
                    r = await grid_marker_scan()
            else:
                if ctx.carrying:
                    ctx.tyre_pt = seat_point()
                    await grid_release()
                ev("marker unknown -> tyre parked, scan the walls")
                r = await grid_marker_scan()
            if marker_center() is None:
                if config.GRID_REPLAN_BLOCKED_LANES:
                    ctx.parked = ctx.tyre_pt
                    ctx.finding_marker = True
                    return "resume"
                return "END captured but marker not found"
        if config.GRID_ALIGNED_PUSH:
            r = await grid_aligned_deliver()
        else:
            r = await grid_deliver()
            if r == "lost":
                ctx.tyre_pt = seat_point()
        ev("deliver:", r)
        if r == "delivered":
            return "DELIVERED (touch + position confirmed)"
        if r == "release_blocked":
            # The guarded reverse could not clear the plow from the tyre: stop
            # here rather than confirm / retry next to a line.
            return "DELIVERY_UNCONFIRMED (release blocked)"
        if r == "unconfirmed":
            unconfirmed += 1
            if unconfirmed >= 2:
                return "DELIVERY_UNCONFIRMED"
            ev("delivery unconfirmed: retry once")
            ctx.paper = None            # measure the paper again
            if ctx.carrying:
                await grid_release()
            continue
        if r in ("lost", "miss"):
            if await grid_spiral_recover():
                continue
            return "resume"
        ev("deliver gave up:", r)
        if ctx.carrying:
            await grid_release()
        return "resume"
    return "resume"


async def run_grid(mode):
    """v4 main flow: seek -> localize -> lanes; capture -> deliver.

    With GRID_TOUCH_INTERRUPT a confirmed touch in ANY phase outside the
    capture flow (seek, wall measurement, lanes, lane changes, turns, squaring)
    raises TouchInterrupt: the robot has braked and the flow switches to
    capture / delivery instead of finishing the manoeuvre."""
    if not ctx.sense.marker_enabled:
        ev("WARN: no marker sensing (SENSE_MODE reflection)")
    if mode == "full" and not ctx.sense.marker_enabled:
        return "FAIL full needs markers (SENSE_MODE rgb + SIGNATURES)"
    irq = config.GRID_TOUCH_INTERRUPT
    ctx.marker_first = config.GRID_MARKER_FIRST and mode == "full"
    ctx.phase = "seek"
    ctx.touch_irq = irq
    try:
        await start_check()
    except TouchInterrupt:
        pass
    for attempt in range(6):
        try:
            ctx.touch_irq = irq
            if ctx.captured:
                raise TouchInterrupt()
            while not ctx.localized:
                r = await seek_edge(False)
                if r == "capture":
                    raise TouchInterrupt()
                if r != "edge":
                    ev("seek retry with a new heading")
                    try:
                        await rotate(random.randint(90, 180) * rand_sign())
                    except TurnFailed:
                        # Nothing is planned on this heading yet; the next seek is
                        # sensor-guarded and TURN_FAIL_LIMIT bounds the retries.
                        pass
                    continue
                try:
                    r = await grid_localize()
                except TurnFailed:
                    # Review #2: a localization turn jammed. Re-anchor through the
                    # fenced retreat + fresh localization below, never drive on.
                    r = "fail"
                if r == "capture":
                    raise TouchInterrupt()
                if r == "unsafe":
                    return "FAIL localize unsafe traverse"
                if r != "ok":
                    ev("localize:", r)
                    if ctx.arena is not None:
                        # Keep the measured walls until we have moved a safe
                        # distance back in. Starting a new blind seek here can
                        # square on red or close to the same corner.
                        sample = await tick()
                        if not retreat_from_wall(sample) or await grid_straight(-140.0) < 105.0:
                            return "FAIL localize no safe retry"
                    reset_localization()
                    break
                ctx.localized = True
            ctx.touch_irq = False
            if ctx.localized:
                break
        except TouchInterrupt:
            ctx.touch_irq = False
            drive.brake()
            if mode == "capture":
                if config.SHOW_MINIMAP or config.BEEP_EVENTS:
                    demo_checkpoint("CAPTURE", event="capture")
                p = seat_point()
                log_xy("CAPTURE", p[0], p[1])
                return "CAPTURED (touch, unverified)"
            # Before the start corner is known there is no frame to deliver
            # in: leave the tyre (remembered in odometry) and localize first.
            ctx.carrying = False
            if not ctx.localized:
                # Check the retreat against the partial map before discarding
                # it. A blind 150 mm reverse can cross a just-measured wall.
                if ctx.arena is not None and (rear_room() < 150.0 or not grid_reverse_ok(150.0)):
                    ctx.phase = "early_drop"
                    await grid_defer_capture()
                    return "FAIL localize no safe tyre retreat"
                reset_localization()
            if config.SHOW_MINIMAP or config.BEEP_EVENTS:
                demo_checkpoint("CAPTURE", event="capture")
            await park_early_capture()
        if ctx.localized:
            break
    if not ctx.localized or ctx.arena is None or ctx.frame is None:
        return "FAIL localize"
    delivered_from_scan = False
    if ctx.marker_first and marker_center() is None:
        ctx.finding_marker = True
        ctx.parked = ctx.tyre_pt
        ctx.touch_irq = irq
        r = await grid_marker_scan(legs=4)
        ctx.touch_irq = False
        if r == "capture":
            ctx.parked = None
            delivered_from_scan = True
            res = await grid_capture_flow(mode)
            if res != "resume":
                return res
        ctx.finding_marker = marker_center() is None
    if (mode == "full" and ctx.tyre_pt is not None
            and not ctx.finding_marker and not delivered_from_scan):
        # Met the tyre before the sweep (seek / localization / marker scan).
        ctx.parked = None
        res = await grid_capture_flow(mode, True)
        if res != "resume":
            return res
    passes = 0
    while passes < config.GRID_PASSES:
        try:
            ctx.touch_irq = irq
            ctx.sweep_stop_rule = None
            r = await grid_sweep(passes)
        except TouchInterrupt:
            r = "capture"
        ctx.touch_irq = False
        if mode == "sweep" and r != "capture":
            return "END sweep {} marker={}".format(r, marker_center())
        if r == "replan":
            continue
        if r == "capture":
            ctx.parked = None
            ctx.finding_marker = False
            if mode == "sweep":
                if config.SHOW_MINIMAP or config.BEEP_EVENTS:
                    demo_checkpoint("CAPTURE", event="capture")
                p = seat_point()
                log_xy("CAPTURE", p[0], p[1])
                return "END sweep capture marker={}".format(marker_center())
            res = await grid_capture_flow(mode)
            if res != "resume":
                return res
            ctx.resumes += 1
            if ctx.resumes > 4:
                passes += 1
            continue
        if r == "parked" and ctx.marker_first:
            ctx.parked = None
            ctx.finding_marker = False
            res = await grid_capture_flow(mode, True)
            if res != "resume":
                return res
            ctx.resumes += 1
            continue
        if r == "parked":
            P = ctx.parked
            ctx.parked = None
            if config.GRID_REPLAN_BLOCKED_LANES:
                ctx.finding_marker = False
                ctx.tyre_pt = P
                res = await grid_capture_flow(mode, True)
                if res != "resume":
                    return res
            elif await grid_spiral(P):
                res = await grid_capture_flow(mode)
                if res != "resume":
                    return res
            ctx.resumes += 1
            continue
        passes += 1
        ctx.resumes += 1
        ev("grid pass", passes, "done without capture")
    if ctx.finding_marker:
        return "END marker not found"
    return "END object not found"


# -------------------------------------------------------------------
async def run_mode(mode):
    if mode == "edge_to_finish":
        if not ctx.sense.marker_enabled:
            ev("no marker -> follow only")
        r = await edge_then_follow(config.FOLLOW_MAX_MS, ctx.sense.marker_enabled)
        if r == "finish":
            drive.brake()
            ev3.speaker.beep(1500, 300)
            return "PASS finish"
        return "END " + r

    if mode == "survey":
        r = await edge_then_follow(config.FOLLOW_MAX_MS, False)
        return "END survey " + r

    if mode == "calib":
        # 只验证"找终点 -> 色标定位 -> 场上转角自标定"，不需要物体
        if not ctx.sense.marker_enabled:
            return "FAIL calib needs markers (SENSE_MODE rgb + SIGNATURES)"
        r = await edge_then_follow(config.FOLLOW_MAX_MS, True)
        if r != "finish":
            return "FAIL finish not found: " + r
        await calibrate_and_map()
        return "END calib turn_k={} axis={}".format(ctx.turn_k, ctx.axis)

    if ctx.grid and mode in ("capture", "sweep", "full"):
        return await run_grid(mode)

    if mode == "capture":
        if not config.USE_LOAD_CAPTURE:
            return await run_v3("capture")          # v3：扫到触碰即停
        # 旧路径：搜索 + 负载嫌疑 + tap 确认（不放物体时用来测误报率）
        await start_check()
        r = await bounce()
        return "END capture: " + ("CONFIRMED" if r == "capture" else "none")

    if mode == "sweep":
        return await run_v3("sweep")

    if mode == "full":
        if not (config.USE_LOAD_CAPTURE or config.USE_BOUNCE_SEARCH or config.USE_SELF_CAL):
            return await run_v3("full")             # v3：陀螺航向 + 车道扫描 + 触碰捕获
        if not ctx.sense.marker_enabled:
            return "FAIL full needs markers (SENSE_MODE rgb + SIGNATURES)"
        r = await edge_then_follow(config.FOLLOW_MAX_MS, True)
        if r != "finish":
            return "FAIL finish not found: " + r
        ev("finish recorded")
        await calibrate_and_map()
        drive.brake()
        if not ctx.odom_trusted:
            return "FAIL delivery needs a fresh line anchor"
        await leave_wall()
        await turn_for_next_leg()
        while True:
            r = await bounce()
            if r != "capture":
                return "END search done, no capture"
            how = await deliver()
            ev("deliver:", how)
            if how == "lost":
                # 推送途中物体丢了：多半就在附近 —— 退出推送状态，回到搜索
                ctx.lost_objects += 1
                ctx.carrying = False
                await straight(-config.TAP_BACK_MM)
                await turn_for_next_leg()
                continue
            if how != "fail":
                if not await grid_release_delivered():
                    return "DELIVERY_UNCONFIRMED (release blocked)"
                # 机器人无法看到物体：这是"按计划完成交付"，不是"确认物体在色标上"
                return "DELIVERED via " + how + " (unverified)"
            ctx.carrying = False
            await leave_wall()                 # 交付失败多半停在边上（沿边找过），不能倒车
            await turn_for_next_leg()

    return "FAIL unknown mode " + mode


async def refuse_arming(problems):
    """Print every failed arming check on the EV3 screen and in the log, keep
    the screen up for ARM_REFUSED_HOLD_MS and report True (= do not start)."""
    if not problems:
        return False
    ev3.light.on(Color.RED)
    log(ev3, "ARM REFUSED")
    for p in problems:
        log(ev3, p)
    print("result: ARM REFUSED: " + "; ".join(problems))
    ev3.speaker.beep(300, 600)
    await wait(config.ARM_REFUSED_HOLD_MS)
    return True


async def main(pending=None, show_map=False):
    global ctx
    ev3.screen.clear()
    log(ev3, "=== mission ===")
    log(ev3, config.MISSION_MODE)
    battery_check(ev3, config.LOW_BATTERY_MV)
    try:
        sense = Sensing(color, color_right=color_right)
    except ValueError as e:
        log(ev3, "config error:", repr(e))
        return
    print("sensing:", sense.describe())

    # Review #1: never arm with missing sensors or unverified colour calibration.
    problems = calibration_problems(config)
    problems += await sensor_problems(config, color, color_right, touch)
    if await refuse_arming(problems):
        return
    if show_map:
        from demo_display import MiniMap
        demo_map = MiniMap(ev3.screen)
        demo_map.draw("ARMING", result="RIGHT to start")
    else:
        demo_map = None
    # Review #6: a RIGHT already held at the prompt must be released and pressed again.
    if demo_map is None:
        await wait_for_motion(ev3, "RIGHT to start")
    else:
        await wait_for_motion(ev3, "RIGHT to start", screen_prompt=False)
    # Re-review #3: S1 / S3 / S4 can change while the robot is staged. Same
    # SENSE_MODE reads as before the prompt, so no colour mode switch.
    if await refuse_arming(await sensor_problems(config, color, color_right, touch)):
        return
    ev3.light.on(Color.GREEN)
    ctx = Ctx(sense)
    ctx.demo_map = demo_map
    ctx.demo_events = pending
    # v3 的三个模式用陀螺航向 + 触碰捕获；edge_to_finish / survey / calib 是已实机验证的
    # 老路径，保持 drive.angle()：每个 tick 多读两次传感器在「慢读」场景会把任务拖超时。
    v3_mode = config.MISSION_MODE in ("sweep", "capture", "full")
    ctx.v3 = v3_mode
    ctx.grid = v3_mode and config.SEARCH_STRATEGY == "grid"
    ctx.grid_log = ctx.grid and config.GRID_LOG
    if config.HEADING_SOURCE == "gyro" and gyro is not None and v3_mode:
        ctx.gyro_sign = require_gyro_sign()   # GYRO_POSITIVE_DIRECTION 未实测就报错，不猜
        ctx.use_gyro = True
    if config.USE_TOUCH and touch is not None and v3_mode:
        ctx.use_touch = True
    drive.reset()
    drive.settings(turn_rate=config.TURN_RATE, turn_acceleration=config.TURN_ACCEL)
    if ctx.use_gyro:
        # 起步先静止 GYRO_SETTLE_MS 再归零：刚上电的零漂会直接进航向
        await wait(config.GYRO_SETTLE_MS)
        gyro.reset_angle(0)
        ev("gyro zeroed sign={:+.0f}".format(ctx.gyro_sign))
    else:
        ev("heading source: odometry (drive.angle)")
    await odom_update()

    try:
        result = await run_mode(config.MISSION_MODE)
    except Abort as e:
        result = "ABORT " + repr(e.args)
    except TurnFailed:
        result = "ABORT turn failed"
    finally:
        # Any exception (also unexpected ones): the motors stop first.
        drive.brake()
    if ctx.grid_log and ctx.frame is None and (ctx.pose_buf or ctx.log_buf):
        # Codex #8: the run ended before the start corner was known. Print the
        # buffered lines anyway, in the odometry frame (origin = start pose,
        # +x = start heading, +y = left), announced by "FRAME odometry".
        print("FRAME odometry")
        for t, x, y, h in ctx.pose_buf:
            print("POSE", t, int(x), int(y), int(wrap180(-h)))
        for tag, t, x, y in ctx.log_buf:
            print(tag, t, int(x), int(y))
        ctx.pose_buf = []
        ctx.log_buf = []
    if ctx.grid:
        flush_log()
    if ctx.grid_log:
        if ctx.log_drops:
            print("LOGDROP", ctx.log_drops)
        log_coverage()
    if config.GRID_LOG:
        print("EXIT", ctx.now(), result)

    o = ctx.odom
    print("==== SUMMARY ====")
    print("mode", config.MISSION_MODE, "sense", sense.mode)
    print("result:", result)
    print("time_ms", ctx.now(), "samples", ctx.n,
          "white_frac {:.2f}".format(ctx.white_n / ctx.n if ctx.n else 0),
          "max_white_run_mm", ctx.max_white_run)
    print("twists", ctx.twists, "lost", ctx.lost, "overruns", ctx.overruns,
          "stalls", ctx.stalls, "seek_fail", ctx.seek_fail, "outside_returns", ctx.outs)
    print("suspects", ctx.suspects, "captures", ctx.captures, "lost_in_carry", ctx.lost_objects,
          "heading_fixes", ctx.heading_fixes, "turn_k", ctx.turn_k)
    print("heading_source", "gyro" if ctx.use_gyro else "odometry",
          "boundary_fixes", ctx.boundary_fixes,
          "boundary_fix_sum {:.1f}".format(ctx.boundary_fix_sum),
          "boundary_fix_rejects", ctx.boundary_fix_rejects)
    print("follower", config.FOLLOWER, "right_escapes", ctx.right_escapes)
    print("square_fixes", ctx.square_fixes, "square_fix_sum {:.1f}".format(ctx.square_fix_sum),
          "square_tries", ctx.square_tries)
    if ctx.grid:
        print("grid pos_fixes", ctx.pos_fixes, "pos_fix_sum {:.0f}".format(ctx.pos_fix_sum),
              "emergency", ctx.emergency, "lanes", ctx.lane_n, "marker", marker_center())
    print("markers", ctx.markers_seen, "finish_pose", ctx.finish_pose, "target", ctx.target,
          "axis", ctx.axis)
    print("end pose x={:.0f} y={:.0f} h={:.0f}".format(o.x, o.y, o.heading))
    if ctx.demo_map is None:
        ev3.screen.print(result)
    else:
        ctx.demo_result = result
    if ctx.demo_events is None:
        ev3.speaker.beep(500, 400)
    else:
        demo_event("delivered" if result.startswith("DELIVERED") else None)


async def demo_main():
    from demo_display import play_events
    from pybricks.tools import multitask

    pending = [] if config.BEEP_EVENTS else None
    finished = [False]

    async def control():
        try:
            await main(pending, config.SHOW_MINIMAP)
        finally:
            finished[0] = True

    async def display_done():
        while not finished[0]:
            await wait(20)
        if ctx is not None and ctx.demo_result is not None:
            # Only the final screen waits for the wheels. Control has ended.
            for _ in range(25):
                if demo_checkpoint("DONE", result=ctx.demo_result):
                    return
                await wait(20)

    tasks = [control()]
    if pending is not None:
        tasks.append(play_events(ev3.speaker, pending, lambda: finished[0]))
    if config.SHOW_MINIMAP:
        tasks.append(display_done())
    await multitask(*tasks)


if (config.MISSION_MODE in ("sweep", "capture", "full")
        and config.SEARCH_STRATEGY == "grid"
        and (config.SHOW_MINIMAP or config.BEEP_EVENTS)):
    run_task(demo_main())
else:
    run_task(main())
