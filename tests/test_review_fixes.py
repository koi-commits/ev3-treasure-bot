"""Fault-injection regressions for the 2026-12-02 review of 86b6889.

Each test reproduces the reviewed failure (it fails on 86b6889) and passes
after the fix. Unit tests run the real mission.py functions against fakes;
sim tests inject a jam into tests/sim.py.
"""
import asyncio
import math
from types import SimpleNamespace as NS
import unittest

import evaluate as E
import sweep_report as R
from harness import press_right, run_script
from sim import LAB_GEOMETRY, PRINTED_RED_MARK, Sim, lab_geom
from test_v3_safety import mission_functions


def lab_run(seed=0, placement="centre", jam_turns=None, jam_reverse=None, max_ms=300000,
            start=None, buttons=None, **overrides):
    """One lab1203 full-mode run (as tests/sweep_report.py) with optional jams."""
    st, tyre, mk, odo = R.scenario(seed, placement)
    odo.update(turn_slip_sd=R.TURN_SLIP, lab_turns=True)
    mk = (*mk[:4], PRINTED_RED_MARK)
    s = Sim(W=1100, H=730, start=start or st, seed=seed,
            buttons=press_right() if buttons is None else buttons, markers=[mk],
            objects=[tyre], max_ms=max_ms, geom=lab_geom(), **odo)
    s.jam_turns, s.jam_reverse = jam_turns, jam_reverse
    trace = []
    s.step_hook = lambda sim: trace.append((sim.t, sim.x, sim.y))
    c = E.rgb_cfg(MISSION_MODE="full", MISSION_MAX_MS=900000)
    c.update(LAB_PROFILE="lab1203", SENSE_MODE="rgb", GRID_REPLAN_BLOCKED_LANES=True,
             GRID_PASSES=4, ARENA_DIAG_MM=1452)
    c.update(E.SIM_GEOM, ARENA_INTERIOR_W_MM=1100, ARENA_INTERIOR_H_MM=730)
    c.update(LAB_GEOMETRY)
    c.update(overrides)
    out, s = run_script("mission", s, seed=seed, allow_timeout=True, **c)
    return out, s, trace


def path_after(trace, t0):
    pts = [(x, y) for t, x, y in trace if t >= t0]
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


def event_time(out, text):
    for line in out.splitlines():
        if text in line and line.startswith("["):
            return int(line[1:line.index("]")])
    return None


class FakeClock:
    def __init__(self):
        self.t = 0

    def stopwatch(self):
        t0 = self.t
        return NS(time=lambda: self.t - t0)


class SquareSlideTests(unittest.TestCase):
    def env(self, slide_label="floor", capture=False, progress=50, pivot_tape=False, guard=True):
        clock = FakeClock()
        events = []
        motion = NS(distance=0, pivoting=False)
        ctx = NS(captured=False, carrying=False, v3=True, grid=False, white_backoff=None,
                 odom=NS(raw=0, heading=0), odom_trusted=True, stall_ms=0)
        cfg = NS(SQUARE_SLIDE_GUARD=guard, SQUARE_FREE_BACK_MM=50, SQUARE_FREE_CREEP_MM=150,
                 GRID_SQUARE_PASSES=2, SWEEP_SPEED=100, EDGE_CONFIRM_SAMPLES=2, STALL_MS=600,
                 SETTLE_MIN_PROGRESS=1.0, TURN_RATE=90, TURN_ACCEL=200, TURN_VERIFY_TOL_DEG=4.0)
        abort = type("Abort", (Exception,), {})
        measurements = iter([dict(red=True, dl=5, dr=None), dict(red=False, dl=None, dr=None)])

        async def square_measure(target, limit):
            events.append(("measure", limit))
            if limit == 400:
                ctx.captured = True  # End the fixture after measuring again.
            return next(measurements)

        async def straight(mm):
            events.append(("straight", mm))
            return True

        async def tick():
            motion.distance += progress
            ctx.captured = capture
            return NS(white=False, label=slide_label, marker=slide_label)

        async def read():
            return NS(white=False, label="floor",
                      right=NS(white=pivot_tape and motion.pivoting, label="white"))

        async def wait(ms):
            clock.t += ms
            self.assertLessEqual(clock.t, 1000, "slide must stop within its budget or timeout")

        async def odom_update():
            if motion.pivoting and not pivot_tape:
                ctx.odom.raw += motion.target
                motion.pivoting = False

        def turn(deg, wait):
            motion.target = deg
            motion.pivoting = True
            events.append(("turn", deg))

        ctx.sense = NS(read=read)
        drive = NS(distance=lambda: motion.distance, done=lambda: not motion.pivoting,
                   stalled=lambda: False, settings=lambda **kw: None, turn=turn,
                   drive=lambda speed, rate: events.append(("drive", speed)),
                   brake=lambda: events.append("brake"))
        env = mission_functions(
            "drive_until", "is_boundary", "is_boundary_left", "sensor_samples", "rotate", "_settle",
            "square_free", "square_slide_on_tape", "check_square_slide_boundary", "stop_square_slide",
            "grid_localize", config=cfg, ctx=ctx, drive=drive, tick=tick, wait=wait, PERIOD=50,
            StopWatch=clock.stopwatch, odom_update=odom_update, straight=straight,
            square_measure=square_measure, ev=lambda *args: None, FINISH="finish", Abort=abort,
            invalidate_guard_odometry=lambda: setattr(ctx, "odom_trusted", False))
        return env, ctx, events, motion

    def test_touch_during_slide_hands_off_to_localization_capture(self):
        env, ctx, events, _ = self.env(capture=True)
        self.assertEqual(asyncio.run(env["grid_localize"]()), "capture")
        self.assertTrue(ctx.odom_trusted)
        self.assertEqual(events[-3:], [("turn", 90), ("drive", 100), "brake"])

    def test_red_during_slide_keeps_remaining_distance_budget(self):
        env, ctx, events, motion = self.env(slide_label="finish")
        self.assertIsNone(asyncio.run(env["square_free"]()))
        self.assertEqual(motion.distance, 200)
        self.assertEqual(events.count(("drive", 100)), 1)
        self.assertEqual(events[-2:], [("turn", -90), ("measure", 400)])
        self.assertTrue(ctx.odom_trusted)

    def test_white_on_right_during_pivot_aborts_and_brakes(self):
        env, ctx, events, _ = self.env(pivot_tape=True)
        with self.assertRaisesRegex(env["Abort"], "boundary during red-paper slide"):
            asyncio.run(env["square_free"]())
        self.assertEqual(events[-2:], [("turn", 90), "brake"])
        self.assertFalse(ctx.odom_trusted)

    def test_no_encoder_progress_aborts_and_brakes(self):
        env, ctx, events, _ = self.env(progress=0)
        with self.assertRaisesRegex(env["Abort"], "red-paper slide stalled"):
            asyncio.run(env["square_free"]())
        self.assertEqual(events[-3:], [("drive", 100), "brake", "brake"])
        self.assertFalse(ctx.odom_trusted)

    def test_guard_off_preserves_original_red_stop(self):
        env, _, events, motion = self.env(slide_label="finish", guard=False)
        self.assertIsNone(asyncio.run(env["square_free"]()))
        self.assertEqual(motion.distance, 100)
        self.assertEqual(events[-2:], [("turn", -90), ("measure", 400)])


# ------------------------------------------------------------------ #2
class FailedTurnTests(unittest.TestCase):
    """Review #2: _settle() braked on timeout and returned normally, so
    grid_turn_to() returned "ok" and the caller drove on a wrong heading."""

    def env(self, done, progress, stalled=False):
        clock = FakeClock()
        events = []
        ctx = NS(grid=True, carrying=False, v3=True, white_backoff=None, arena=NS(),
                 odom=NS(raw=0.0, k=1.0, heading=0.0, x=0.0, y=0.0,
                         correct_heading=lambda d: None),
                 turn_fails=0, turn_blocks=0, turn_block_rule=None, tyre_pt=None,
                 localized=True, captured=False, phase="lane_change", pressed_n=0)

        async def wait(ms):
            clock.t += ms

        async def odom_update():
            ctx.odom.raw += progress
            ctx.odom.heading = ctx.odom.raw

        async def read_touch():
            return False

        async def grid_straight(mm, speed=None):
            events.append(("straight", mm))
            return 0.0

        cfg = NS(STALL_MS=600, SETTLE_MIN_PROGRESS=1.0, TURN_VERIFY_TOL_DEG=4.0, TURN_FAIL_LIMIT=3,
                 TURN_RATE=90, TURN_ACCEL=200, GRID_TURN_BIAS_COMPENSATION_DEG=0.0,
                 GRID_ROT_OVERHANG_MM=10.0, GRID_ROT_OVERHANG_KNOWN_MM=80.0,
                 GRID_TURN_RETREAT_MM=120.0, GRID_BLIND_RETREAT_MM=160.0,
                 GRID_FORWARD_TURN_CLEARANCE=False, GRID_INTERIOR_TYRE_TURN_GUARD=False, TOUCH_DEBOUNCE_N=3, AXLE_TRACK_MM=104)
        drive = NS(done=lambda: done, stalled=lambda: stalled, distance=lambda: 0,
                   brake=lambda: events.append("brake"), settings=lambda **kw: None,
                   turn=lambda d, wait: events.append(("turn", d)))
        env = mission_functions("_settle", "rotate", "grid_turn_to", "turn_failed",
                                ctx=ctx, config=cfg, drive=drive, wait=wait, PERIOD=50,
                                StopWatch=clock.stopwatch, odom_update=odom_update,
                                read_touch=read_touch, grid_straight=grid_straight,
                                ev=lambda *a: events.append(("ev",) + a), flush_log=lambda: None,
                                turn_ok=lambda *a: True, wrap180=lambda a: (a + 180.0) % 360.0 - 180.0,
                                hypot=math.hypot, plow_margin=lambda *a: 0.0, rear_room=lambda: 0.0,
                                grid_reverse_room=lambda: 0.0)
        env.update(TurnFailed=type("TurnFailed", (Exception,), {}),
                   Abort=type("Abort", (Exception,), {}))
        return env, ctx, events, clock

    def assert_failed_and_no_translation(self, env, ctx, events):
        r = asyncio.run(env["grid_turn_to"](90.0))
        self.assertEqual(r, "blocked")
        self.assertEqual(ctx.turn_block_rule, "turn did not reach the target heading")
        self.assertEqual(ctx.turn_fails, 1)
        self.assertIn("brake", events)
        self.assertFalse([e for e in events if e[0] == "straight"])

    def test_jammed_turn_without_progress_is_a_failure(self):
        env, ctx, events, clock = self.env(done=False, progress=0.0)
        self.assert_failed_and_no_translation(env, ctx, events)
        self.assertLessEqual(clock.t, 700)        # detected within STALL_MS, not the 4.25 s timeout

    def test_stalled_motors_are_a_failure(self):
        env, ctx, events, clock = self.env(done=False, progress=2.0, stalled=True)
        self.assert_failed_and_no_translation(env, ctx, events)
        self.assertIn(("ev", "move stalled"), events)

    def test_deadline_is_a_failure(self):
        # Slow progress that never finishes: the StopWatch deadline ends it.
        env, ctx, events, clock = self.env(done=False, progress=1.5)
        self.assert_failed_and_no_translation(env, ctx, events)
        self.assertIn(("ev", "move timeout"), events)

    def test_short_turn_that_reports_done_is_a_failure(self):
        # The manoeuvre reports done but the encoders turned only part of it.
        env, ctx, events, clock = self.env(done=True, progress=0.0)
        ctx.odom.raw = 0.0
        r = asyncio.run(env["grid_turn_to"](90.0))
        self.assertEqual(r, "blocked")

    def test_repeated_failures_abort(self):
        env, ctx, events, clock = self.env(done=False, progress=0.0)
        ctx.turn_fails = 2
        with self.assertRaises(env["Abort"]):
            asyncio.run(env["rotate"](90.0))

    def test_sim_jam_after_localization_never_drives_on(self):
        baseline, _, _ = lab_run(0, max_ms=900000)
        localized = event_time(baseline, "localized: bounds")
        self.assertIsNotNone(localized)
        out, s, trace = lab_run(0, jam_turns=(localized + 1, 1e9), max_ms=900000)
        t_fail = event_time(out, "turn FAILED")
        self.assertIsNotNone(t_fail, out[-3000:])
        self.assertIn("result: ABORT ('turn failed 3 times',)", out)
        self.assertFalse(s.robot_out)
        self.assertLess(path_after(trace, t_fail), 60.0)


# ------------------------------------------------------------------ #1
REPO_COLOUR_KEYS = ("LAB_PROFILE", "SENSE_MODE", "COLOR_CONFIRMED", "RGB_EDGE_BRIGHT",
                    "RIGHT_RGB_EDGE_BRIGHT", "SIGNATURES", "RIGHT_SIGNATURES",
                    "HARDWARE_REV", "RGB_CAL_REV", "RIGHT_RGB_CAL_REV")


def repo_colour_config():
    """The colour calibration exactly as committed in src/config.py."""
    import harness
    cfg = harness.fresh_config()
    return {k: getattr(cfg, k) for k in REPO_COLOUR_KEYS}


class ArmingGateTests(unittest.TestCase):
    """Review #1: lab1203 armed with the invalidated left RGB calibration, the
    right side silently defaulted to the left one, and a missing S4 / S1 did
    not prevent arming."""

    def stationary(self, s):
        self.assertAlmostEqual(s.dist_acc, 0, places=3)
        self.assertAlmostEqual(s.ang_acc, 0, places=3)
        self.assertIsNone(s.man)

    def run_mission(self, sim, **overrides):
        c = E.rgb_cfg(MISSION_MODE="full")
        c.update(overrides)
        return run_script("mission", sim, allow_timeout=True, **c)

    def test_unverified_config_is_refused(self):
        import arming
        repo = repo_colour_config()
        cfg = NS(**dict(repo, USE_RIGHT_SENSOR=True, FINISH_LABEL="finish",
                        BLACK_REFLECTION=3.3, WHITE_REFLECTION=33.2,
                        RIGHT_BLACK_REFLECTION=4.3, RIGHT_WHITE_REFLECTION=78.5))
        self.assertEqual(arming.calibration_problems(cfg), [])
        cfg.COLOR_CONFIRMED = False
        cfg.RGB_CAL_REV = cfg.RIGHT_RGB_CAL_REV = None
        cfg.RIGHT_RGB_EDGE_BRIGHT = cfg.RIGHT_SIGNATURES = None
        problems = arming.calibration_problems(cfg)
        self.assertIn("COLOR_CONFIRMED is False", problems)
        self.assertIn("S3 RGB CAL_REV not " + repo["HARDWARE_REV"], problems)
        self.assertIn("S4 RGB threshold missing", problems)
        self.assertIn("S4 signatures missing", problems)

    def test_missing_right_calibration_never_moves_in_sim(self):
        s = Sim(start=(500, 400, 0), buttons=press_right(), max_ms=40000)
        calibration = repo_colour_config()
        calibration["RIGHT_SIGNATURES"] = None
        out, s = self.run_mission(s, **calibration)
        self.assertIn("ARM REFUSED", out)
        self.assertIn("S4 signatures missing", out)
        self.assertNotIn("RIGHT to start", out)
        self.stationary(s)

    def test_right_side_must_be_calibrated_separately(self):
        # Left verified, right left at None: previously sensing.py reused the left one.
        s = Sim(start=(500, 400, 0), buttons=press_right(), max_ms=40000)
        out, s = self.run_mission(s, RIGHT_SIGNATURES=None, RIGHT_RGB_EDGE_BRIGHT=None)
        self.assertIn("S4 RGB threshold missing", out)
        self.stationary(s)

    def test_missing_s4_is_refused(self):
        s = Sim(start=(500, 400, 0), buttons=press_right(), max_ms=40000, right_sensor=False)
        out, s = self.run_mission(s)
        self.assertIn("S4 colour sensor missing", out)
        self.stationary(s)

    def test_touch_pressed_at_start_is_refused(self):
        s = Sim(start=(500, 400, 0), buttons=press_right(), max_ms=40000)
        s.touch_pressed = True
        out, s = self.run_mission(s)
        self.assertIn("S1 pressed at start (stuck/tyre)", out)
        self.stationary(s)

    def test_missing_or_unreadable_touch_is_refused(self):
        import arming

        class Colour:
            async def rgb(self):
                return (5, 5, 5)

        class Broken:
            def pressed(self):
                raise OSError("no device")

        cfg = NS(SENSE_MODE="rgb", USE_TOUCH=True)
        self.assertEqual(asyncio.run(arming.sensor_problems(cfg, Colour(), Colour(), None)),
                         ["S1 touch sensor missing"])
        self.assertEqual(asyncio.run(arming.sensor_problems(cfg, Colour(), Colour(), Broken())),
                         ["S1 touch sensor not readable"])

    def test_verified_two_sided_calibration_arms(self):
        s = Sim(start=(500, 400, 0), buttons=press_right(), max_ms=3000)
        out, s = self.run_mission(s)
        self.assertNotIn("ARM REFUSED", out)
        self.assertIn("RIGHT to start", out)
        self.assertGreater(abs(s.dist_acc) + abs(s.ang_acc), 1.0)


# ------------------------------------------------------------------ #6
class FreshStartPressTests(unittest.TestCase):
    """Review #6: wait_for_button() accepted a RIGHT already held before the
    prompt and armed motion on its release."""

    def run_mission(self, buttons, max_ms):
        from pybricks.parameters import Button
        s = Sim(start=(500, 400, 0), max_ms=max_ms,
                buttons=[(t0, t1, Button.RIGHT) for t0, t1 in buttons])
        return run_script("mission", s, allow_timeout=True, **E.rgb_cfg(MISSION_MODE="full"))

    def test_held_right_does_not_start(self):
        out, s = self.run_mission([(0, 2000)], 6000)
        self.assertIn("(sim timeout)", out)
        self.assertAlmostEqual(s.dist_acc, 0, places=3)
        self.assertAlmostEqual(s.ang_acc, 0, places=3)
        self.assertIsNone(s.man)

    def test_release_then_fresh_press_starts(self):
        out, s = self.run_mission([(0, 2000), (3000, 3200)], 6000)
        self.assertGreater(abs(s.dist_acc) + abs(s.ang_acc), 1.0)


# ------------------------------------------------------------------ #3
class StartupReverseTests(unittest.TestCase):
    """Review #3: start_check() reversed off a start line with no local
    deadline and ignored the stall count: a jammed reverse stayed commanded
    until MISSION_MAX_MS (15 min) or CENTER."""

    START_ON_LINE = (1050.0, 365.0, 0.0)     # left/right spots at x = 1117: on the line

    def test_jammed_startup_reverse_brakes_and_aborts(self):
        out, s, trace = lab_run(0, start=self.START_ON_LINE, jam_reverse=(0.0, 1e9), max_ms=60000)
        self.assertIn("start on white -> back", out)
        self.assertNotIn("(sim timeout)", out)
        self.assertIn("result: ABORT ('startup reverse", out)
        t_abort = event_time(out, "start reverse")
        self.assertLess(t_abort, 5000)
        self.assertLess(path_after(trace, 0.0), 5.0)
        self.assertFalse(s.robot_out)

    def test_clear_startup_reverse_still_runs(self):
        out, s, trace = lab_run(0, start=self.START_ON_LINE, max_ms=20000)
        self.assertIn("start on white -> back", out)
        self.assertNotIn("start reverse", out)


# ------------------------------------------------------------------ #4
class BlockedLaneRetryTests(unittest.TestCase):
    """Review #4: grid_reanchor_after_block() discarded the distance returned
    by grid_straight() and squared even when the approach moved 0 mm, so a
    different line could correct the pose against the wrong wall."""

    def arena(self):
        from boundary import Arena
        a = Arena(0.0, 1100, 730)
        for k, side, v in ((0, 0, 0.0), (0, 1, 1100.0), (1, 0, 0.0), (1, 1, 730.0)):
            a.set_wall(k, side, v)
        return a

    def env(self, moved, line_at=None, start=(500.0, 365.0), trusted=True):
        """Robot at (500, 365) heading 0 (wall k0 s1 at x = 1100 ahead).
        line_at: point the left spot's line maps to, or None (no line seen)."""
        from fsm import wrap180
        from mission_consts import SPOTS
        a = self.arena()
        calls = []
        o = NS(x=start[0], y=start[1], heading=0.0)
        ctx = NS(arena=a, odom=o, odom_trusted=trusted, captured=False, anchor_pt="A")

        async def grid_turn_to(h):
            o.heading = h
            return "ok"

        def geofence_grid():
            # As the real guard for a square-on approach: plow front + margin.
            rooms = [a.offset(k, sd, o.x, o.y) for k in (0, 1) for sd in (0, 1)
                     if abs(wrap180(a.heading(k, sd) - o.heading)) < 1.0]
            return rooms[0] - cfg.PLOW_FRONT_MM - 20.0

        async def grid_straight(mm, speed=None):
            calls.append(("straight", round(mm)))
            if moved == "guard":
                # Guarded move: stops ~3 mm before the fence.
                return max(0.0, min(mm, geofence_grid() - 3.0))
            return moved

        async def grid_square_known(k, side, at_line, max_fix=None, strict=False):
            calls.append(("square", k, side, strict))
            return "ok"

        async def tick():
            left = NS(white=line_at is not None, label="white" if line_at else "floor", right=None)
            return left

        def ahead(x, y, h, d, lat=0.0):
            return line_at if line_at is not None else (x + d, y)

        cfg = NS(SENSOR_OFFSET_MM=67, PLOW_FRONT_MM=150.0, GRID_LOC_SPEED=60.0,
                 GRID_RETRY_APPROACH_TOL_MM=10.0, GRID_RETRY_WALL_TOL_MM=60.0,
                 GRID_EMERGENCY_FIX_MM=150.0)
        env = mission_functions("grid_reanchor_after_block", "line_on_wall", "sensor_samples",
                                ctx=ctx, config=cfg, grid_turn_to=grid_turn_to,
                                grid_straight=grid_straight, grid_square_known=grid_square_known,
                                geofence_grid=geofence_grid,
                                tick=tick, ahead=ahead, SPOTS=SPOTS, wrap180=wrap180,
                                is_boundary_left=lambda s: s.white, ev=lambda *a: calls.append(a))
        return env, calls

    def squares(self, calls):
        return [c for c in calls if c[0] == "square"]

    def test_zero_distance_approach_does_not_square(self):
        env, calls = self.env(moved=0.0)
        r = asyncio.run(env["grid_reanchor_after_block"]())
        self.assertEqual(r, "blocked")
        self.assertEqual(self.squares(calls), [])

    def test_line_on_a_different_wall_is_not_evidence(self):
        # Fenced 0 mm, but the spot sees the k1 s1 line (y = 730), not the target wall.
        env, calls = self.env(moved=0.0, line_at=(560.0, 735.0))
        asyncio.run(env["grid_reanchor_after_block"]())
        self.assertNotIn(("square", 0, 1, True), calls)

    def test_line_on_the_intended_wall_is_evidence(self):
        env, calls = self.env(moved=0.0, line_at=(1095.0, 365.0))
        r = asyncio.run(env["grid_reanchor_after_block"]())
        self.assertEqual(r, "ok")
        self.assertEqual(self.squares(calls), [("square", 0, 1, True)])

    def test_completed_approach_squares_strictly(self):
        env, calls = self.env(moved=450.0)
        r = asyncio.run(env["grid_reanchor_after_block"]())
        self.assertEqual(r, "ok")
        # The nearest measured wall (k1 s0, 365 mm) is tried first.
        self.assertEqual(self.squares(calls), [("square", 1, 0, True)])

    def test_strict_squaring_rejects_inconsistent_line_before_correcting(self):
        from mission_consts import SPOTS
        a = self.arena()
        o = NS(x=900.0, y=365.0, heading=0.0, k=1.0, raw=0.0,
               correct_heading=lambda d: self.fail("heading corrected"))
        ctx = NS(arena=a, odom=o, captured=False, square_tries=0, phase="lane_change",
                 anchor_pt=None)
        learned = []

        async def square_measure(h, limit):
            # Both spots meet a line 120 mm before the measured wall (x = 980).
            pose = (980.0 - 67.0, 365.0, 0.0)
            return {"dl": 10.0, "dr": 10.0, "pl": pose, "pr": pose, "red": False}

        def ahead(x, y, h, d, lat=0.0):
            r = -h * math.pi / 180.0
            return x + d * math.cos(r) - lat * math.sin(r), y + d * math.sin(r) + lat * math.cos(r)

        from fsm import wrap180
        cfg = NS(GRID_SQUARE_BACK_MM=40.0, GRID_LOC_SQUARE_MAX_DEG=35.0, SQUARE_MAX_FIX_DEG=15.0,
                 SQUARE_MIN_FIX_DEG=0.5, GRID_REANCHOR_ROTATE=True, GRID_POS_FIX_MAX_MM=60.0,
                 SENSOR_LATERAL_MM=32, SENSOR_RIGHT_LATERAL_MM=-32)
        env = mission_functions("grid_square_known", "square_heading", ctx=ctx, config=cfg,
                                square_measure=square_measure, ahead=ahead, SPOTS=SPOTS,
                                learn_turn_scale=learned.append, ev=lambda *a: None,
                                wrap180=wrap180, atan2=math.atan2, pi=math.pi, clamp=None,
                                rotate_about=None, on_wall_known=None)
        r = asyncio.run(env["grid_square_known"](0, 1, False, strict=True))
        self.assertEqual(r, "none")
        self.assertEqual((o.x, o.y), (900.0, 365.0))
        self.assertEqual(learned, [])


# ------------------------------------------------------------------ #5
def last_event_time(out, text):
    ts = [int(l[1:l.index("]")]) for l in out.splitlines() if l.startswith("[") and text in l]
    return ts[-1] if ts else None


class GuardedReleaseTests(unittest.TestCase):
    """Review #5: after the final push, release() reversed a fixed 150 mm with
    straight(), skipping the grid rear-clearance, footprint and blind-reverse
    guards, and never checked how far the robot actually retreated."""

    def env(self, moved):
        calls = []
        ctx = NS(carrying=True, captured=True, pressed_n=3)

        async def grid_straight(mm, speed=None):
            calls.append(("grid_straight", mm))
            return moved

        async def straight(mm):
            calls.append(("unguarded straight", mm))

        cfg = NS(FINISH_BACK_MM=150, GRID_RELEASE_BACK_MM=130.0, PLOW_FRONT_MM=150.0,
                 OBJ_LEAD_MM=120.0, TIRE_RADIUS_MM=33.5)
        env = mission_functions("grid_release", "grid_release_delivered", "release_clearance", ctx=ctx, config=cfg,
                                grid_straight=grid_straight, straight=straight,
                                drive=NS(brake=lambda: calls.append("brake")),
                                ev3=NS(light=NS(on=lambda c: None), speaker=NS(beep=lambda *a: None)),
                                Color=NS(GREEN=1), ev=lambda *a: calls.append(("ev",) + a))
        return env, calls

    def test_release_uses_the_guarded_reverse(self):
        env, calls = self.env(moved=150.0)
        self.assertTrue(asyncio.run(env["grid_release_delivered"]()))
        self.assertIn(("grid_straight", -150), calls)
        self.assertFalse([c for c in calls if c[0] == "unguarded straight"])

    def test_short_retreat_is_reported(self):
        env, calls = self.env(moved=20.0)
        self.assertFalse(asyncio.run(env["grid_release_delivered"]()))

    def test_sim_jammed_release_stops_without_confirmation_moves(self):
        out, s, trace = lab_run(46, max_ms=900000)
        self.assertIn("result: DELIVERED", out)
        x0, y0, x1, y1 = E.marker_inside_rect(s.markers[0], s.W, s.H)
        tyre = s.objects[0]
        self.assertFalse(tyre["out"])
        self.assertTrue(x0 <= tyre["x"] <= x1 and y0 <= tyre["y"] <= y1)
        t = last_event_time(out, "push leg final ok")
        self.assertIsNotNone(t, "baseline must reach the final push before injecting the reverse jam")
        out, s, trace = lab_run(46, max_ms=900000, jam_reverse=(t, t + 2500))
        self.assertIn("release: retreat", out)
        self.assertIn("result: DELIVERY_UNCONFIRMED (release blocked)", out)
        self.assertLess(path_after(trace, t + 50), 40.0)
        self.assertFalse(s.robot_out)


# ================================================================== re-review of 6e3c641
# ------------------------------------------------------------------ R1
class BackoffBeforeTurnTests(unittest.TestCase):
    """Re-review #1: straight() credited the full commanded backoff even when it
    stopped short, and rotate() ignored its result, cleared the backoff state
    and turned with the plow still beside the line."""

    def env(self, settle_ok, travel):
        events = []
        state = NS(d=0.0)
        ctx = NS(carrying=False, v3=True, white_backoff=30.0, grid=False,
                 odom=NS(raw=0.0, k=1.0), turn_fails=0)

        async def odom_update():
            pass

        async def _settle(timeout_ms):
            if events and events[-1][0] == "straight":
                state.d -= travel          # reverse: distance decreases
            return settle_ok

        drive = NS(straight=lambda mm, wait: events.append(("straight", mm)),
                   turn=lambda d, wait: events.append(("turn", d)),
                   settings=lambda **kw: None, distance=lambda: state.d,
                   brake=lambda: events.append(("brake",)))
        cfg = NS(AXLE_TRACK_MM=104, TURN_RATE=90, TURN_ACCEL=200, TURN_VERIFY_TOL_DEG=4.0,
                 BACKOFF_TOL_MM=3.0, TURN_FAIL_LIMIT=3, GRID_TURN_BIAS_COMPENSATION_DEG=0.0)
        env = mission_functions("straight", "rotate", ctx=ctx, config=cfg, drive=drive,
                                odom_update=odom_update, _settle=_settle,
                                ev=lambda *a: events.append(("ev",) + a))
        env.update(TurnFailed=type("TurnFailed", (Exception,), {}),
                   Abort=type("Abort", (Exception,), {}))
        return env, ctx, events

    def test_jammed_backoff_refuses_the_turn(self):
        env, ctx, events = self.env(settle_ok=False, travel=10.0)
        with self.assertRaises(env["TurnFailed"]):
            asyncio.run(env["rotate"](90.0))
        self.assertFalse([e for e in events if e[0] == "turn"])
        self.assertAlmostEqual(ctx.white_backoff, 40.0)     # measured, not the 52 mm commanded

    def test_short_backoff_reported_done_refuses_the_turn(self):
        env, ctx, events = self.env(settle_ok=True, travel=12.0)
        with self.assertRaises(env["TurnFailed"]):
            asyncio.run(env["rotate"](90.0))
        self.assertFalse([e for e in events if e[0] == "turn"])
        self.assertIsNotNone(ctx.white_backoff)

    def test_complete_backoff_turns(self):
        env, ctx, events = self.env(settle_ok=True, travel=52.0)
        try:
            asyncio.run(env["rotate"](90.0))
        except env["TurnFailed"]:
            pass                       # the fake turn itself makes no encoder progress
        self.assertIn(("turn", 90.0), events)
        self.assertIsNone(ctx.white_backoff)


# ------------------------------------------------------------------ R2
class SettleRaceTests(unittest.TestCase):
    """Re-review #2: _settle() checked done() only before its wait, so a move
    that finished during the last poll could still be classified as timed out,
    stalled or without progress."""

    def run_settle(self, finish_at, progress, stalled=False, timeout_ms=4000):
        clock = FakeClock()
        events = []
        ctx = NS(grid=False, carrying=False, odom=NS(raw=0.0))

        async def wait(ms):
            clock.t += ms

        async def odom_update():
            ctx.odom.raw += progress

        drive = NS(done=lambda: clock.t >= finish_at, stalled=lambda: stalled,
                   distance=lambda: 0, brake=lambda: events.append("brake"))
        cfg = NS(STALL_MS=600, SETTLE_MIN_PROGRESS=1.0)
        env = mission_functions("_settle", ctx=ctx, config=cfg, drive=drive, wait=wait, PERIOD=50,
                                StopWatch=clock.stopwatch, odom_update=odom_update,
                                ev=lambda *a: events.append(a))
        return asyncio.run(env["_settle"](timeout_ms)), events

    def test_finish_on_the_no_progress_poll_is_success(self):
        ok, events = self.run_settle(finish_at=600, progress=0.0)
        self.assertTrue(ok)
        self.assertNotIn("brake", events)

    def test_finish_on_the_stall_poll_is_success(self):
        ok, events = self.run_settle(finish_at=600, progress=5.0, stalled=True)
        self.assertTrue(ok)

    def test_finish_on_the_deadline_poll_is_success(self):
        ok, events = self.run_settle(finish_at=450, progress=5.0, timeout_ms=400)
        self.assertTrue(ok)

    def test_unfinished_move_still_fails(self):
        ok, events = self.run_settle(finish_at=1e9, progress=0.0)
        self.assertFalse(ok)
        self.assertIn(("move no progress",), events)


# ------------------------------------------------------------------ R3
OLD_FLOOR = (4.8, 5.9, 5.2, 5.3, 29.7, 37.5)     # the 2026-11-10 floor mean (old chassis)


class CalibrationRevisionTests(unittest.TestCase):
    """Re-review #3: a fresh calibration whose rounded floor or white mean
    matched the historical tuple was refused as stale; the sensor check ran
    only before the RIGHT wait, so S1 / S4 could change during staging."""

    def run_mission(self, sim, **overrides):
        c = E.rgb_cfg(MISSION_MODE="full")
        c.update(overrides)
        return run_script("mission", sim, allow_timeout=True, **c)

    def stationary(self, s):
        self.assertAlmostEqual(s.dist_acc, 0, places=3)
        self.assertAlmostEqual(s.ang_acc, 0, places=3)

    def sigs_with_old_floor(self):
        import evaluate
        from sim import FLOOR, WHITE, RED_MARK
        sigs = {"floor": evaluate.sig(FLOOR), "white": evaluate.sig(WHITE),
                "finish": evaluate.sig(RED_MARK)}
        sigs["floor"] = dict(sigs["floor"], mean=OLD_FLOOR)
        return sigs

    def test_fresh_calibration_equal_to_old_values_arms(self):
        import arming
        import harness
        cfg = harness.fresh_config(SENSE_MODE="rgb", COLOR_CONFIRMED=True)
        sigs = self.sigs_with_old_floor()
        cfg.SIGNATURES = cfg.RIGHT_SIGNATURES = sigs
        cfg.RGB_EDGE_BRIGHT = cfg.RIGHT_RGB_EDGE_BRIGHT = 14.0
        cfg.RGB_CAL_REV = cfg.RIGHT_RGB_CAL_REV = cfg.HARDWARE_REV
        self.assertEqual(arming.calibration_problems(cfg), [])

    def test_old_revision_is_refused(self):
        s = Sim(start=(500, 400, 0), buttons=press_right(), max_ms=40000)
        out, s = self.run_mission(s, RIGHT_RGB_CAL_REV="v2-2026-11-10")
        self.assertIn("ARM REFUSED", out)
        self.assertIn("S4 RGB CAL_REV not", out)
        self.stationary(s)

    def test_calibration_scripts_print_the_revision(self):
        import pathlib
        src = pathlib.Path(__file__).resolve().parents[1] / "src"
        for name in ("calibrate.py", "calibrate_marker.py"):
            self.assertIn("HARDWARE_REV", (src / name).read_text(encoding="utf-8"), name)

    def test_touch_pressed_during_staging_is_refused_after_right(self):
        # S1 goes down after the prompt check and stays down through the RIGHT release.
        s = Sim(start=(500, 400, 0), buttons=press_right(), max_ms=40000)
        s.touch_forced = (50, 1e9)
        out, s = self.run_mission(s)
        self.assertIn("RIGHT to start", out)
        self.assertIn("S1 pressed at start (stuck/tyre)", out)
        self.stationary(s)

    def test_s4_unplugged_during_staging_is_refused_after_right(self):
        s = Sim(start=(500, 400, 0), buttons=press_right(), max_ms=40000)
        s.right_unplug_at = 50
        out, s = self.run_mission(s)
        self.assertIn("RIGHT to start", out)
        self.assertIn("S4 colour sensor not readable", out)
        self.stationary(s)

    def test_touch_disabled_is_refused(self):
        s = Sim(start=(500, 400, 0), buttons=press_right(), max_ms=40000)
        out, s = self.run_mission(s, USE_TOUCH=False)
        self.assertIn("USE_TOUCH is False", out)
        self.stationary(s)


# ------------------------------------------------------------------ R4
class ConfirmReverseTests(unittest.TestCase):
    """Re-review #4 (review #5 remainder): confirm_tyre() left the tyre with an
    unguarded 150 mm straight() after its forward creep."""

    def env(self, retreat, touch_after_ticks=2, line=False):
        calls = []
        st = NS(d=0.0, n=0)
        ctx = NS(odom=NS(bearing_to=lambda x, y: (0.0, 300.0)), captured=True, pressed_n=0,
                 carrying=False)

        async def tick():
            st.n += 1
            st.d += 2.0
            if st.n >= touch_after_ticks:
                ctx.pressed_n = 1
            return NS(white=line)

        async def wait(ms):
            pass

        async def grid_release(back=None):
            calls.append(("grid_release", back))
            ctx.pressed_n = 0
            return retreat

        async def straight(mm):
            calls.append(("unguarded straight", mm))
            return True

        cfg = NS(OBJ_LEAD_MM=120.0, GRID_CONFIRM_TOL_MM=25.0, GRID_SEAT_SPEED=30.0,
                 FINISH_BACK_MM=150, PLOW_FRONT_MM=150.0, TIRE_RADIUS_MM=33.5, BACKOFF_TOL_MM=3.0)
        env = mission_functions("confirm_tyre", "release_clearance", ctx=ctx, config=cfg,
                                tick=tick, wait=wait, grid_release=grid_release, straight=straight,
                                seat_point=lambda: (300.0, 0.0), hypot=math.hypot, PERIOD=50,
                                is_boundary=lambda s: s.white,
                                drive=NS(distance=lambda: st.d, drive=lambda v, w: None,
                                         brake=lambda: calls.append(("brake",))),
                                ev=lambda *a: calls.append(("ev",) + a))
        return env, calls

    def test_confirmation_reverse_is_guarded(self):
        env, calls = self.env(retreat=150.0)
        r = asyncio.run(env["confirm_tyre"]((300.0, 0.0)))
        self.assertTrue(r)
        self.assertIn(("grid_release", 150), calls)
        self.assertFalse([c for c in calls if c[0] == "unguarded straight"])

    def test_blocked_confirmation_reverse_stops(self):
        env, calls = self.env(retreat=10.0)
        r = asyncio.run(env["confirm_tyre"]((300.0, 0.0)))
        self.assertEqual(r, "blocked")
        self.assertFalse([c for c in calls if c[0] == "unguarded straight"])

    def test_no_creep_needs_no_retreat(self):
        # The creep stopped on a line at once and never touched: nothing to clear.
        env, calls = self.env(retreat=0.0, touch_after_ticks=99, line=True)
        r = asyncio.run(env["confirm_tyre"]((300.0, 0.0)))
        self.assertIs(r, False)


# ------------------------------------------------------------------ R5
class RetryEvidenceTests(unittest.TestCase):
    """Re-review #5 (review #4 remainder): a zero-length requested approach
    squared without line evidence, and strict squaring checked only the later
    spot's coordinate, so an adjacent-line hit at a corner could correct the
    pose and reset the retreat budget."""

    def retry_env(self, **kw):
        helper = BlockedLaneRetryTests("test_zero_distance_approach_does_not_square")
        return helper.env(**kw)

    def test_zero_length_approach_without_line_does_not_square(self):
        # 145 mm from wall k0 s1 (x = 1100) and 140 mm from k1 s1: every requested
        # approach is <= 10 mm. No line under a spot.
        env, calls = self.retry_env(moved=0.0, start=(955.0, 590.0))
        r = asyncio.run(env["grid_reanchor_after_block"]())
        self.assertEqual(r, "blocked")
        self.assertEqual([c for c in calls if c[0] == "square"], [])

    def strict(self, pl, pr, dl=10.0, dr=10.0, trusted=True, phase="lane_change"):
        from boundary import Arena
        from fsm import wrap180
        from mission_consts import SPOTS
        a = Arena(0.0, 1100, 730)
        for k, side, v in ((0, 0, 0.0), (0, 1, 1100.0), (1, 0, 0.0), (1, 1, 730.0)):
            a.set_wall(k, side, v)
        o = NS(x=pl[0], y=pl[1], heading=0.0, k=1.0, raw=0.0, corrected=[])
        o.correct_heading = o.corrected.append
        ctx = NS(arena=a, odom=o, odom_trusted=trusted, captured=False, square_tries=0, phase=phase,
                 anchor_pt=None, retreat_used=99.0, pos_fixes=0, pos_fix_sum=0.0,
                 square_fixes=0, square_fix_sum=0.0)
        learned = []

        async def square_measure(h, limit):
            return {"dl": dl, "dr": dr, "pl": pl, "pr": pr, "red": False}

        def ahead(x, y, h, d, lat=0.0):
            r = -h * math.pi / 180.0
            return x + d * math.cos(r) - lat * math.sin(r), y + d * math.sin(r) + lat * math.cos(r)

        cfg = NS(GRID_SQUARE_BACK_MM=40.0, GRID_LOC_SQUARE_MAX_DEG=35.0, SQUARE_MAX_FIX_DEG=15.0,
                 SQUARE_MIN_FIX_DEG=0.5, GRID_REANCHOR_ROTATE=True, GRID_POS_FIX_MAX_MM=60.0,
                 GRID_EMERGENCY_FIX_MM=150.0, SENSOR_LATERAL_MM=32, SENSOR_RIGHT_LATERAL_MM=-32)
        env = mission_functions("grid_square_known", "square_heading", ctx=ctx, config=cfg,
                                square_measure=square_measure, ahead=ahead, SPOTS=SPOTS,
                                learn_turn_scale=learned.append, ev=lambda *a: None,
                                wrap180=wrap180, atan2=math.atan2, pi=math.pi, clamp=lambda v, lo, hi: max(lo, min(hi, v)),
                                rotate_about=None, on_wall_known=None)
        r = asyncio.run(env["grid_square_known"](0, 1, False, strict=True))
        return r, ctx, learned

    def test_adjacent_line_hit_at_corner_is_rejected(self):
        # Left spot at (1100, 732): on the k1 s1 line (y = 730), 0 mm from the
        # intended wall's coordinate but nearest to the adjacent wall.
        pose = (1100.0 - 67.0, 700.0, 0.0)
        r, ctx, learned = self.strict(pose, pose)
        self.assertEqual(r, "none")
        self.assertEqual(ctx.retreat_used, 99.0)
        self.assertEqual((ctx.odom.x, ctx.odom.y), (pose[0], pose[1]))
        self.assertEqual(learned, [])

    def test_both_hits_on_the_intended_wall_are_accepted(self):
        pose = (1100.0 - 67.0, 365.0, 0.0)
        r, ctx, learned = self.strict(pose, pose)
        self.assertEqual(r, "ok")
        self.assertEqual(ctx.retreat_used, 0.0)

    def test_large_drift_can_reanchor_only_the_normal_coordinate(self):
        # Both spots map 100 mm short of the actual wall after a guard escape.
        pose = (1100.0 - 67.0 - 100.0, 365.0, 0.0)
        result, ctx, learned = self.strict(pose, pose, trusted=False)
        self.assertEqual(result, "ok")
        self.assertAlmostEqual(ctx.odom.x, 1100.0 - 67.0)
        self.assertEqual(ctx.odom.y, pose[1])
        self.assertFalse(ctx.odom_trusted)
        self.assertEqual(ctx.retreat_used, 0.0)
        self.assertEqual(learned, [])

    def test_untrusted_odometry_still_rejects_a_corner_hit(self):
        pose = (1100.0 - 67.0 - 100.0, 700.0, 0.0)
        result, ctx, learned = self.strict(pose, pose, trusted=False)
        self.assertEqual(result, "none")
        self.assertEqual(ctx.odom.x, pose[0])
        self.assertEqual(ctx.retreat_used, 99.0)

    def test_retry_can_reach_squaring_despite_large_map_disagreement(self):
        for trusted in (True, False):
            with self.subTest(trusted=trusted):
                env, _ = self.retry_env(moved=0.0, line_at=(1000.0, 365.0), trusted=trusted)
                self.assertEqual(asyncio.run(env["line_on_wall"](0, 1)), not trusted)

    def test_trusted_position_correction_keeps_its_caps(self):
        pose = (1100.0 - 67.0 - 50.0, 365.0, 0.0)
        for phase, cap in (("lane_change", 15.0), ("loc_square", 35.0)):
            with self.subTest(phase=phase):
                result, ctx, _ = self.strict(pose, pose, phase=phase)
                self.assertEqual(result, "ok")
                self.assertAlmostEqual(ctx.odom.x - pose[0], cap)


# ------------------------------------------------------------------ R6
class RetryTargetTests(unittest.TestCase):
    """Re-review #6: the retry requested room - PLOW_FRONT_MM while the guard
    stops GEOFENCE_MARGIN_MM earlier, so a completed guarded approach looked
    20 mm short and a reachable wall was skipped."""

    def test_guarded_approach_to_a_reachable_wall_squares(self):
        helper = BlockedLaneRetryTests("test_zero_distance_approach_does_not_square")
        env, calls = helper.env(moved="guard")
        r = asyncio.run(env["grid_reanchor_after_block"]())
        self.assertEqual(r, "ok")
        self.assertEqual([c for c in calls if c[0] == "square"], [("square", 1, 0, True)])


class NonGridReleaseTests(unittest.TestCase):
    def delivery(self, x, mapped=True, trusted=True):
        from boundary import Boundary
        from harness import fresh_config

        b = Boundary(0.0, 1100, 730) if mapped else None
        if b is not None:
            b.bounds[0] = [0.0, 1100.0]
        cfg = fresh_config()
        ctx = NS(grid=False, arena=None, boundary=b, odom_trusted=trusted, localized=False,
                 odom=NS(x=x, y=365.0, heading=0.0), carrying=True, captured=True,
                 target=(900.0, 365.0), pressed_n=3, stall_ms=0)
        origin = x
        speed = 0.0

        async def deliver():
            return "odometry"

        async def noop():
            pass

        async def wait(ms):
            ctx.odom.x += speed * ms / 1000.0

        def hold_heading(v, heading):
            nonlocal speed
            speed = v

        env = mission_functions(
            "deliver_capture", "grid_release_delivered", "release_clearance", "grid_release",
            "grid_straight", "grid_reverse_room", "rear_room", "grid_reverse_ok",
            "boundary_point_margin", "slow_speed", "ahead", ctx=ctx, config=cfg,
            drive=NS(brake=lambda: None, distance=lambda: ctx.odom.x - origin),
            ev3=NS(light=NS(on=lambda c: None), speaker=NS(beep=lambda *a: None)),
            Color=NS(GREEN=1), compute_target=lambda: None, marker_center=lambda: None,
            deliver=deliver, odom_update=noop, tick=noop, flush_log=lambda: None,
            wait=wait, hold_heading=hold_heading, PERIOD=50,
            ev=lambda *a: None, wrap180=lambda h: (h + 180.0) % 360.0 - 180.0,
            pi=math.pi, cos=math.cos, sin=math.sin)
        return asyncio.run(env["deliver_capture"]()), origin - ctx.odom.x

    def test_rear_wall_blocks_non_grid_delivery_release(self):
        result, moved = self.delivery(x=135.0)
        self.assertEqual(result, "DELIVERY_UNCONFIRMED (release blocked)")
        self.assertGreater(moved, 0.0)
        self.assertLessEqual(moved, 20.0)

    def test_clear_non_grid_delivery_completes_release(self):
        result, moved = self.delivery(x=400.0)
        self.assertTrue(result.startswith("DELIVERED"))
        self.assertGreaterEqual(moved, 149.0)

    def test_missing_or_untrusted_map_prevents_release_motion(self):
        for mapped, trusted in ((False, True), (True, False)):
            with self.subTest(mapped=mapped, trusted=trusted):
                result, moved = self.delivery(x=400.0, mapped=mapped, trusted=trusted)
                self.assertEqual(result, "DELIVERY_UNCONFIRMED (release blocked)")
                self.assertEqual(moved, 0.0)


class TurnCalibrationGuardTests(unittest.TestCase):
    def test_blocked_retreat_does_not_start_unsafe_full_turn(self):
        from boundary import Arena

        calls = []
        a = Arena(0.0, 1100, 730)
        a.set_wall(0, 1, 1100.0)
        ctx = NS(arena=a, odom=NS(x=1033.0, y=365.0, heading=0.0, raw=0.0), white_backoff=0.0)

        async def grid_straight(distance):
            calls.append(("guarded reverse", distance))
            return 0.0

        async def rotate(degrees):
            self.fail("calibration commanded a turn after the blocked retreat")

        cfg = NS(GRID_TURN_CAL_BACK_MM=110.0, GRID_ROT_OVERHANG_MM=10.0,
                 PLOW_FRONT_MM=150.0, PLOW_TIP_HALF_MM=80.0,
                 GRID_WHEEL_Y_MM=52.0, GRID_WHEEL_OVER_MM=15.0)
        env = mission_functions("turn_scale_cal", "turn_ok", "grid_wheels_ok", "plow_ok",
                                "plow_margin", "ahead", ctx=ctx, config=cfg,
                                grid_straight=grid_straight, rotate=rotate,
                                pi=math.pi, cos=math.cos, sin=math.sin, ev=lambda *a: None)
        asyncio.run(env["turn_scale_cal"](0.0))
        self.assertEqual(calls, [("guarded reverse", -110.0)])
