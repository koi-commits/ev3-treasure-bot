"""Replay lab1203 failures with read-only probes and optional sim-only ablations.

Run from the repository root after producing sweep_report.py JSON for both
cohorts. Output is newline-delimited JSON on stdout. Logs use sweep_report's
normal format; probe events are stored alongside the run result.
"""
import argparse
import functools
import importlib.abc
import importlib.machinery
import json
import math
from multiprocessing import Pool
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tests"))
import sweep_report as sweep

BUCKETS = {
    "marker never found", "tyre lost and never recaptured", "tyre pushed out",
    "blocked lane change", "boundary / map disagreement", "false delivered",
    "localization failed",
}


def bucket(row):
    name, _ = sweep.outcome(row)
    return sweep.other_outcome(row)[0] if name == "other" else name


def rect_gap(x, y, r):
    return math.hypot(max(r[0] - x, 0, x - r[2]), max(r[1] - y, 0, y - r[3]))


class Probe:
    def __init__(self):
        self.events = []
        self.stack = []
        self.spot_gaps = {}
        self.first_red = None
        self.first_capture = None
        self.spots_in_paper = 0
        self.paper_visits = {}
        self.last_raw_press = None
        self.recovery = None
        self.last_reverse_fence = None

    def install(self, module):
        self.module = module
        async_names = (
            "grid_push_leg", "grid_carry_to", "grid_carry_arc", "carry_wall_leg",
            "grid_spiral", "grid_spiral_recover", "grid_seat", "grid_release",
            "grid_deliver", "grid_aligned_deliver", "confirm_tyre",
            "grid_measure_paper", "grid_turn_to", "grid_straight", "grid_goto",
            "grid_localize", "grid_drive_to_wall", "square_free", "grid_square_known",
            "grid_marker_scan", "grid_capture_flow", "grid_lanes", "retreat_probe",
            "grid_run_lane", "grid_side_touch", "square_measure", "rotate",
            "grid_carry_out", "grid_release_delivered", "park_early_capture", "seek_edge",
        )
        for name in async_names:
            if hasattr(module, name):
                setattr(module, name, self.wrap(getattr(module, name), name))
        for name in ("carry_lost", "snap_spot_to_wall", "final_push_check", "log_xy"):
            setattr(module, name, self.wrap_sync(getattr(module, name), name))

    def note_reverse_fence(self, cause, moved, lookahead, room):
        m, c = self.module, self.module.ctx
        odom = c.odom
        if cause == "reverse footprint" and c.arena is not None:
            px, py = m.ahead(odom.x, odom.y, odom.heading, -lookahead)
            if not m.grid_wheels_ok(px, py, odom.heading):
                cause = "projected wheel clearance"
            else:
                cause = "projected plow clearance"
        self.last_reverse_fence = dict(cause=cause, moved=round(moved, 1),
                                       lookahead=round(lookahead, 1), room=round(room, 1),
                                       ms=c.now())

    def event(self, kind, **details):
        from sim import SIM_HOLDER
        s = SIM_HOLDER.sim
        c = self.module.ctx
        obj = s.objects[0]
        if kind in {"turn_block", "retry_reverse", "forced_turn"} and self.last_reverse_fence:
            if c.now() - self.last_reverse_fence["ms"] < 150:
                details["reverse_fence"] = self.last_reverse_fence
        dx, dy = obj["x"] - s.x, obj["y"] - s.y
        co, si = math.cos(s.th), math.sin(s.th)
        wheels = [s._outside_dist(s.x - sign * s.g["wheel_y"] * si,
                                  s.y + sign * s.g["wheel_y"] * co)
                  for sign in (-1, 1)]
        self.events.append(dict(
            kind=kind, ms=round(c.now()), phase=c.phase, calls=list(self.stack),
            robot=[round(s.x, 1), round(s.y, 1)], tyre=[round(obj[k], 1) for k in ("x", "y")],
            forward=round(dx * co + dy * si, 1), lateral=round(-dx * si + dy * co, 1),
            v=round(s.v, 1), w=round(s.w, 1), tyre_out=obj["out"], touch=s.touch_pressed,
            pocket=s.in_pocket(obj), wheel_out=[round(w, 1) for w in wheels],
            carrying=c.carrying, pressed=c.pressed_n, hits=len(c.marker_pts), **details))

    def wrap(self, func, name):
        @functools.wraps(func)
        async def wrapped(*args, **kw):
            self.stack.append(name)
            if name == "grid_spiral":
                self.recovery = {"blocked_turns": 0, "forward_legs": 0,
                                 "max_raw_press_ms": 0, "raw_start": None}
            try:
                result = await func(*args, **kw)
                c = self.module.ctx
                if name in {"grid_push_leg", "grid_carry_to", "grid_carry_arc", "carry_wall_leg",
                            "grid_spiral", "grid_spiral_recover", "grid_seat", "confirm_tyre",
                            "grid_measure_paper", "grid_localize", "grid_drive_to_wall",
                            "square_free", "grid_marker_scan", "grid_capture_flow", "retreat_probe"}:
                    fields = {"result": result}
                    if name == "grid_push_leg":
                        fields["final"] = args[3]
                        fields["samples"] = [c.push_pressed, c.push_ticks]
                    if name == "grid_spiral":
                        fields["estimate"] = [round(v, 1) for v in args[0]]
                        fields.update({k: v for k, v in self.recovery.items() if k != "raw_start"})
                    self.event(name, **fields)
                elif name == "grid_straight" and self.recovery is not None and args[0] > 0:
                    self.recovery["forward_legs"] += 1
                elif name == "grid_turn_to" and result == "blocked":
                    if self.recovery is not None:
                        self.recovery["blocked_turns"] += 1
                    self.event("turn_block", rule=c.turn_block_rule,
                               rear=round(self.module.rear_room(), 1))
                return result
            finally:
                if name == "grid_spiral":
                    self.recovery = None
                self.stack.pop()
        return wrapped

    def wrap_sync(self, func, name):
        @functools.wraps(func)
        def wrapped(*args):
            c = self.module.ctx
            if name == "snap_spot_to_wall":
                from sim import SIM_HOLDER, WHITE, FLOOR
                s = SIM_HOLDER.sim
                for which, spot in self.module.sensor_samples(args[0]):
                    if not spot.white or self.module.paper_sample(spot):
                        continue
                    p = self.module.ahead(c.odom.x, c.odom.y, c.odom.heading,
                                          *self.module.SPOTS[which])
                    d, family, side = c.arena.nearest_wall(*p)
                    if abs(d) > self.module.config.GRID_SIDE_TOL_MM:
                        self.event("map_disagreement", error=round(d, 1), spot=which,
                                   surface=("paper ink" if rect_gap(*s.sensor_pos(which), s.markers[0][:4]) == 0
                                            else "white tape" if s.surface_at(*s.sensor_pos(which)) is WHITE
                                            else "floor" if s.surface_at(*s.sensor_pos(which)) is FLOOR
                                            else "other"),
                                   truth_spot=[round(v, 1) for v in s.sensor_pos(which)],
                                   mapped_wall=[family, side])
                    break
            result = func(*args)
            if name == "carry_lost" and result:
                caller = sys._getframe(1)
                self.event("touch_timeout", release_ms=round(c.now() - c.last_press),
                           source=caller.f_lineno, raw_release_ms=(None if self.last_raw_press is None
                           else round(c.now() - self.last_raw_press)),
                           arc=bool(caller.f_locals.get("arc", 0)),
                           final=caller.f_locals.get("final"))
            if name == "final_push_check":
                self.event(name, result=result, paper=c.paper,
                           samples=[c.push_pressed, c.push_ticks],
                           release_ms=round(c.now() - c.last_press))
            if name == "log_xy" and args[0] in {"CAPTURE", "LOSS", "RECOVER", "DELIVERED"}:
                self.event(args[0], estimate=[round(v, 1) for v in args[1:3]])
            return result
        return wrapped

    def read_spot(self, sim, which):
        if not hasattr(self, "module") or self.module.ctx is None:
            return
        c = self.module.ctx
        stage = "pre-capture" if self.first_capture is None and not c.captured else "post-capture"
        p = sim.sensor_pos(which)
        gap = rect_gap(*p, sim.markers[0][:4])
        key = stage + (" scan" if c.scan_marker else " other")
        self.spot_gaps[key] = min(gap, self.spot_gaps.get(key, float("inf")))
        if gap == 0:
            self.spots_in_paper += 1
            self.paper_visits[key] = self.paper_visits.get(key, 0) + 1

    def step(self, sim):
        if not hasattr(self, "module") or self.module.ctx is None:
            return
        c = self.module.ctx
        obj = sim.objects[0]
        if sim.touch_pressed:
            self.last_raw_press = c.now()
        if self.recovery is not None:
            if sim.touch_pressed:
                if self.recovery["raw_start"] is None:
                    self.recovery["raw_start"] = sim.t
                duration = sim.t - self.recovery["raw_start"]
                self.recovery["max_raw_press_ms"] = max(self.recovery["max_raw_press_ms"], round(duration))
            else:
                self.recovery["raw_start"] = None
        if self.first_capture is None and c.captured:
            self.first_capture = c.now()
            self.event("first_latch")
        if self.first_red is None and c.marker_pts:
            self.first_red = c.now()
        if obj["out"] and not getattr(self, "out", False):
            self.out = True
            gaps = [-obj["x"], obj["x"] - sim.W, -obj["y"], obj["y"] - sim.H]
            walls = [wall for gap, wall in zip(gaps, ("x-min", "x-max", "y-min", "y-max"))
                     if gap > sim.band]
            self.event("tyre_exit", walls=walls, plow_half=sim.g["v_tip_y"],
                       mouth_front=sim.g["cb"] + sim.g["wall_far"])
        if sim.robot_out and not getattr(self, "robot_out", False):
            self.robot_out = True
            self.event("robot_exit")


class MissionOverlay(importlib.abc.MetaPathFinder):
    """Import an in-memory experiment through the normal mission entry point."""
    def __init__(self, probe, variant):
        self.probe = probe
        self.variant = variant

    def find_spec(self, fullname, path, target=None):
        if fullname != "mission":
            return None
        spec = importlib.machinery.PathFinder.find_spec(fullname, path, target)
        spec.loader = self
        return spec

    def create_module(self, spec):
        return None

    def exec_module(self, module):
        source = Path(module.__file__).read_text()
        def replace(old, new):
            nonlocal source
            if source.count(old) != 1:
                raise ValueError(f"Expected a unique mission anchor: {old!r}")
            source = source.replace(old, new)

        replace("    ok = True if red_late else await confirm_tyre(P)",
                '    anatomy_event("delivery_evidence", late_red=red_late, paper=ctx.paper)\n'
                '    ok = True if red_late else await confirm_tyre(P)')

        replace("if not grid_reverse_ok(min(rem, config.GRID_LOOKAHEAD_MM)):\n                break",
                "if not grid_reverse_ok(min(rem, config.GRID_LOOKAHEAD_MM)):\n"
                '                anatomy_reverse("reverse footprint", d, min(rem, config.GRID_LOOKAHEAD_MM), room)\n'
                "                break")
        replace("if room <= v * PERIOD / 1000.0 + 1.0:\n            break\n        hold_heading(sign * v, h)",
                "if room <= v * PERIOD / 1000.0 + 1.0:\n"
                "            if sign < 0:\n"
                '                anatomy_reverse("rear travel budget", d, min(rem, config.GRID_LOOKAHEAD_MM), room)\n'
                "            break\n        hold_heading(sign * v, h)")
        replace("if abs(d) > limit or abs(wrap180(o.heading - a.heading(k, side))) > 60.0:\n            return False",
                "if abs(d) > limit or abs(wrap180(o.heading - a.heading(k, side))) > 60.0:\n"
                '            anatomy_event("inward_rejected", residual=round(d, 1), limit=limit,\n'
                '                          angle=round(abs(wrap180(o.heading - a.heading(k, side))), 1))\n'
                "            return False")

        # Identify which of the otherwise identical push-leg returns fired.
        start = source.index("async def grid_push_leg(")
        end = source.index("async def grid_measure_paper(", start)
        push_leg = source[start:end]
        for old, new in (
            ('if L < tol:\n        return "ok"',
             'if L < tol:\n        anatomy_event("push_skipped", length=round(L, 1), tolerance=tol)\n        return "ok"'),
            ('if r == "short":',
             'if r == "short":\n            anatomy_event("push_block", cause="staging approach fell short")'),
            ('if await grid_turn_to(h) == "blocked":',
             'if await grid_turn_to(h) == "blocked":\n            anatomy_event("push_block", cause="heading alignment rejected")'),
            ('if ctx.stall_ms >= config.STALL_MS:',
             'if ctx.stall_ms >= config.STALL_MS:\n            anatomy_event("push_block", cause="push stalled")'),
            ('if room <= v * PERIOD / 1000.0 + 1.0:',
             'if room <= v * PERIOD / 1000.0 + 1.0:\n                anatomy_event("push_block", cause="intermediate push geofence")'),
        ):
            if push_leg.count(old) != 1:
                raise ValueError(f"Expected a unique push-leg anchor: {old!r}")
            push_leg = push_leg.replace(old, new)
        source = source[:start] + push_leg + source[end:]

        # Log the actual retry predicate without adding reads or time.
        replace("if not retreat_from_wall(sample) or await grid_straight(-140.0) < 105.0:",
                "if not await retreat_probe(sample):")
        module.__dict__.update(install_probe=self.probe.install, anatomy_event=self.probe.event,
                               anatomy_reverse=self.probe.note_reverse_fence)
        startup = '\nif (config.MISSION_MODE in ("sweep", "capture", "full")'
        definitions = """
async def retreat_probe(sample):
    if not retreat_from_wall(sample):
        anatomy_event("retry_fenced", reason="observed line not consistent with inward retreat")
        return False
    moved = await grid_straight(-140.0)
    anatomy_event("retry_reverse", moved=round(moved, 1))
    return moved >= 105.0
install_probe(__import__(__name__))
"""
        if self.variant == "continue-map":
            replace('raise Abort("boundary/map disagreement")', "return None")
        elif self.variant == "force-blocked-turn":
            replace('block_rule = "fenced retreat made less than 5 mm progress"\n            break',
                    'block_rule = "fenced retreat made less than 5 mm progress"\n'
                    '            if ctx.phase == "lane_change":\n'
                    '                anatomy_event("forced_turn", rear=round(rear_room(), 1))\n'
                    '                try:\n'
                    '                    await rotate(wrap180(target - ctx.odom.heading))\n'
                    '                except TurnFailed:\n'
                    '                    return turn_failed(target)\n'
                    '                return "ok"\n'
                    '            break')
        elif self.variant == "carry-seat":
            replace("grid_push_leg(P, best[1], 15.0, False)", "grid_push_leg(P, best[1], 4.0, False)")
        elif self.variant in VARIANTS:
            if self.variant == "stricter-paper":
                replace('ok = True if red_late else await confirm_tyre(P)',
                        'ok = await confirm_tyre(P)')
        else:
            raise ValueError(self.variant)
        replace(startup, "\n" + definitions + startup)
        exec(compile(source, module.__file__, "exec"), module.__dict__)


VARIANTS = {
    "baseline": {},
    "continue-map": {},
    "force-blocked-turn": {},
    "red-two": {"MARKER_MIN_HITS": 2},
    "long-touch": {"LOST_MS": 650},
    "forward-clearance": {"GRID_FORWARD_TURN_CLEARANCE": True},
    "inset-scan": {"GRID_SCAN_OFFSET_MM": 60},
    "recovery": {"SPIRAL_LEGS": 15},
    "shorter-stage": {"GRID_STAGE_MM": 100},
    "survey-offset": {"GRID_LOC_OFFSET_MM": 270},
    "carry-seat": {},
    "stricter-paper": {},
}


def replay(job):
    row, variant, log_dir = job
    from sim import Sim
    probe = Probe()
    loader = MissionOverlay(probe, variant)

    class InstrumentedSim(Sim):
        def segments_robot_frame(self):
            # Geometry is fixed for a sweep run. Reuse the simulator's own
            # static segments, with identical contact order and arithmetic.
            if not hasattr(self, "_cached_segments"):
                self._cached_segments = super().segments_robot_frame()
            return self._cached_segments

        def _push_objects(self, ox, oy, oth, dt_ms):
            obj = self.objects[0]
            if obj["out"]:
                self.push_load = 0.0
                return
            if not hasattr(self, "_contact_range"):
                self._contact_range = obj["r"] + max(
                    math.hypot(*point) for segment in self.segments_robot_frame() for point in segment)
            # Outside this box there can be no segment contact or pocket entry.
            # An already-outside centre is still passed to the normal model.
            if ((abs(obj["x"] - self.x) > self._contact_range
                 or abs(obj["y"] - self.y) > self._contact_range)
                    and self._outside_dist(obj["x"], obj["y"]) <= self.band):
                self.push_load = 0.0
                return
            super()._push_objects(ox, oy, oth, dt_ms)

        def step(self, dt_ms):
            super().step(dt_ms)
            probe.step(self)

        def read_sensor(self, kind, which=0):
            probe.read_spot(self, which)
            return super().read_sensor(kind, which)

    import sim
    sim.Sim = InstrumentedSim
    sys.meta_path.insert(0, loader)
    try:
        result = sweep.run_one((row["seed"], row["placement"], VARIANTS[variant], log_dir,
                                sweep.TURN_SLIP, None, "lab", "wall", None, True))
    finally:
        sys.meta_path.remove(loader)
        sim.Sim = Sim
    if variant == "baseline" and result != row:
        # JSON reads tuples as lists. Compare after canonicalization.
        keys = [key for key in row if json.loads(json.dumps(result.get(key))) != row[key]]
        if keys:
            raise RuntimeError((row["placement"], row["seed"], keys))
    return dict(run=result, variant=variant, bucket=bucket(row), events=probe.events,
                first_capture=probe.first_capture, first_red=probe.first_red,
                spot_gaps={k: round(v, 1) for k, v in probe.spot_gaps.items()},
                spots_in_paper=probe.spots_in_paper, paper_visits=probe.paper_visits)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline", type=Path, nargs="+")
    parser.add_argument("--variant", choices=VARIANTS, default="baseline")
    parser.add_argument("--bucket", action="append", choices=sorted(BUCKETS))
    parser.add_argument("--seed-parity", choices=("odd", "even"))
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument("--all", action="store_true", help="include all baseline outcomes")
    selection.add_argument("--controls", action="store_true",
                           help="select the baseline strict deliveries as regression controls")
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument("--logs", type=Path)
    args = parser.parse_args()
    if args.logs:
        args.logs.mkdir(parents=True, exist_ok=True)
    groups = set(args.bucket or BUCKETS)
    def selected(row):
        if args.seed_parity is not None and row["seed"] % 2 != (args.seed_parity == "odd"):
            return False
        return row["delivered"] if args.controls else args.all or bucket(row) in groups

    jobs = [(row, args.variant, args.logs)
            for path in args.baseline for row in json.loads(path.read_text())["runs"]
            if selected(row)]
    with Pool(args.jobs) as pool:
        for result in pool.imap_unordered(replay, jobs, chunksize=1):
            print(json.dumps(result, separators=(",", ":")), flush=True)


if __name__ == "__main__":
    main()
