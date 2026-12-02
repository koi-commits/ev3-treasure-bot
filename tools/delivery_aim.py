"""Matched lab1203 delivery-aim replays with sim-only ground-truth observations."""
import argparse
import importlib.abc
import importlib.machinery
import json
import math
from multiprocessing import Pool
from pathlib import Path
import sys
from types import ModuleType

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tests"))
import sweep_report as sweep
from sim import SIM_HOLDER, Sim

# The default in src/config.py is the third value where there are two alternatives.
SETTINGS = (
    ("GRID_TARGET_SLACK_MM", 0.0), ("GRID_TARGET_SLACK_MM", 36.0),
    ("DELIVER_TOL_MM", 4.0), ("DELIVER_TOL_MM", 16.0),
    ("MARKER_MIN_HITS", 2), ("MARKER_MIN_HITS", 4),
    ("MARKER_HIT_DEDUPE_MM", 10), ("MARKER_REJECT_MM", 90),
    ("GRID_ALONG_TOL_MM", 45.0), ("GRID_CONFIRM_TOL_MM", 35.0),
    ("GRID_PUSH_PRESSED_FRAC", 0.95),
)
WATCHED = {key for key, _ in SETTINGS}
NEAR_TAPE_MM = 50.0


class ReplaySim(Sim):
    """Reuse fixed geometry and call the native model for every possible contact."""
    def segments_robot_frame(self):
        if not hasattr(self, "_segments"):
            self._segments = super().segments_robot_frame()
        return self._segments

    def _push_objects(self, ox, oy, oth, dt_ms):
        tyre = self.objects[0]
        if tyre["out"]:
            self.push_load = 0.0
            return
        if not hasattr(self, "_contact_range"):
            self._contact_range = tyre["r"] + max(
                math.hypot(*point) for segment in self.segments_robot_frame() for point in segment)
        if ((abs(tyre["x"] - self.x) > self._contact_range
             or abs(tyre["y"] - self.y) > self._contact_range)
                and self._outside_dist(tyre["x"], tyre["y"]) <= self.band):
            self.push_load = 0.0
            return
        super()._push_objects(ox, oy, oth, dt_ms)


def project(odom_xy, odom_heading, world_xy, world_heading, point):
    """Register a controller point against the current simulator robot pose."""
    angle = world_heading + math.radians(odom_heading)
    co, si = math.cos(angle), math.sin(angle)
    dx, dy = point[0] - odom_xy[0], point[1] - odom_xy[1]
    return world_xy[0] + co * dx - si * dy, world_xy[1] + si * dx + co * dy


class Observation(importlib.abc.MetaPathFinder):
    sim_class = ReplaySim

    def __init__(self, trace_aim=False, watch_config=False):
        self.trace_aim = trace_aim
        self.watch_config = watch_config
        self.read_keys = set()
        self.min_clearance = math.inf
        self.min_footprint = math.inf
        self.boxes = None
        self.near_ms = 0.0
        self.near_travel = 0.0
        self.previous = None
        self.plan = self.start = self.stop = None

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
        if self.watch_config:
            observed = self.read_keys

            class WatchedConfig(ModuleType):
                def __getattribute__(self, key):
                    if key in WATCHED:
                        observed.add(key)
                    return super().__getattribute__(key)

            sys.modules["config"].__class__ = WatchedConfig
        if self.trace_aim:
            self.mission = module
            module.__dict__.update(observe_plan=self.observe_plan,
                                   observe_push_start=self.observe_push_start,
                                   observe_push_stop=self.observe_push_stop)
            edits = (
                ("    pt, inward = t\n    ctx.target = pt\n    W =",
                 "    pt, inward = t\n    ctx.target = pt\n    observe_plan(pt, inward)\n    W ="),
                ("        if touched:\n            ctx.push_ticks += 1",
                 "        if touched:\n            if final and ctx.push_ticks == 0:\n"
                 "                observe_push_start(P, X, ux, uy)\n            ctx.push_ticks += 1"),
                ('        ev("push leg", "final" if final else "via", r)',
                 '        if final:\n            observe_push_stop(r)\n        ev("push leg", "final" if final else "via", r)'),
            )
            for old, new in edits:
                if source.count(old) != 1:
                    raise ValueError(f"Expected a unique mission anchor: {old!r}")
                source = source.replace(old, new)
        exec(compile(source, module.__file__, "exec"), module.__dict__)

    def step(self, sim):
        position = sim.x, sim.y, sim.th, sim.t
        half_track = sim.g["wheel_y"]
        co, si = math.cos(sim.th), math.sin(sim.th)
        abs_co, abs_si = abs(co), abs(si)
        dx = min(sim.x, sim.W - sim.x) - abs_si * half_track
        dy = min(sim.y, sim.H - sim.y) - abs_co * half_track
        wheels = min(dx, dy)
        self.min_clearance = min(wheels, self.min_clearance)
        if self.boxes is None:
            g = sim.g
            self.boxes = (
                (g["body_back"], g["body_front"], g["body_half"]),
                (g["cb"] + g["v_near"], g["cb"] + g["wall_far"], g["v_tip_y"]),
            )
        footprint = wheels
        for rear, front, half_width in self.boxes:
            centre = (front + rear) / 2.0
            half_length = (front - rear) / 2.0
            x = sim.x + centre * co
            y = sim.y + centre * si
            dx = min(x, sim.W - x) - abs_co * half_length - abs_si * half_width
            dy = min(y, sim.H - y) - abs_si * half_length - abs_co * half_width
            footprint = min(footprint, dx, dy)
        self.min_footprint = min(footprint, self.min_footprint)
        previous, self.previous = self.previous, position
        if footprint <= NEAR_TAPE_MM and previous is not None:
            x, y, heading, t = previous
            travel = math.hypot(sim.x - x, sim.y - y) + half_track * abs(sim.th - heading)
            if travel > 1e-8:
                self.near_ms += sim.t - t
                self.near_travel += travel

    def frames(self):
        s, odom = SIM_HOLDER.sim, self.mission.ctx.odom
        return (odom.x, odom.y), odom.heading, (s.x, s.y), s.th

    @staticmethod
    def tyre():
        obj = SIM_HOLDER.sim.objects[0]
        return obj["x"], obj["y"]

    def observe_plan(self, target, inward):
        mission = self.mission
        frames = self.frames()
        raw = mission.marker_center()
        paper = mission.ctx.paper
        full = raw
        if paper is not None:
            k, side, along, depth = paper
            # A full square's centre is half a side out from its inner edge.
            full = mission.point_at(k, side, along, depth - mission.config.MARKER_SIDE_MM / 2)
        self.plan = dict(raw_marker=project(*frames, raw), full_marker=project(*frames, full),
                         plan_target=project(*frames, target), measured=paper is not None,
                         paper_depth=paper[3] if paper is not None else None,
                         inward=inward, hits=len(mission.ctx.marker_pts))
        self.start = self.stop = None

    def observe_push_start(self, P, X, ux, uy):
        frames = self.frames()
        odom, _, world, _ = frames
        unit_tip = project(*frames, (odom[0] + ux, odom[1] + uy))
        self.start = dict(tyre=self.tyre(), aim=project(*frames, X), origin=project(*frames, P),
                          unit=(unit_tip[0] - world[0], unit_tip[1] - world[1]),
                          seat=project(*frames, self.mission.seat_point()))

    def observe_push_stop(self, result):
        self.stop = dict(reason=result, tyre=self.tyre(), seat=project(*self.frames(), self.mission.seat_point()))

    def result(self):
        result = dict(min_wheel_clearance_mm=self.min_clearance,
                      min_footprint_clearance_mm=self.min_footprint,
                      near_tape_motion_ms=self.near_ms, near_tape_travel_mm=self.near_travel)
        if self.watch_config:
            result["aim_config_reads"] = sorted(self.read_keys)
        if self.trace_aim:
            result["final_push"] = dict(plan=self.plan, start=self.start, stop=self.stop, tyre_end=self.tyre())
        return result


def run(job):
    row, override, baseline = job
    seed, placement = row["seed"], row["placement"]
    if override and baseline is not None:
        key = next(iter(override))
        if key not in baseline["aim_config_reads"]:
            return {"override": override, "run": baseline, "reused": True}
    observe = Observation(trace_aim=not override and row["result"].startswith("DELIVERED"),
                          watch_config=not override)
    if observe.trace_aim or observe.watch_config:
        sys.meta_path.insert(0, observe)
    try:
        result = sweep.run_one((seed, placement, override, None, sweep.TURN_SLIP, None,
                                "lab", "wall", None, True), observer=observe, record_trace=not override)
    finally:
        if observe in sys.meta_path:
            sys.meta_path.remove(observe)
    if not override:
        result_json = json.loads(json.dumps(result))
        changed = [key for key in row if row[key] != result_json.get(key)]
        if changed:
            raise ValueError((seed, placement, changed))
    return {"override": override, "run": result, "reused": False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reports", type=Path, nargs="+")
    parser.add_argument("--measurements", type=Path, help="observer baseline NDJSON for config sweeps")
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument("--offset", type=int, choices=(0, 50))
    parser.add_argument("--setting", choices=sorted(WATCHED), action="append",
                        help="replay only the named settings from the fixed experiment")
    args = parser.parse_args()
    rows = [r for report in args.reports for r in json.loads(report.read_text())["runs"]]
    if args.offset is not None:
        rows = [r for r in rows if args.offset <= r["seed"] < args.offset + 50]
    if args.setting and not args.measurements:
        parser.error("--setting requires --measurements")
    if args.measurements:
        baseline = {}
        with args.measurements.open() as source:
            for line in source:
                record = json.loads(line)
                if record["override"]:
                    parser.error("--measurements must contain baseline observations")
                r = record["run"]
                baseline[r["seed"], r["placement"]] = r
        for row in rows:
            key = row["seed"], row["placement"]
            receipt = baseline.get(key)
            if receipt is None or any(receipt.get(k) != v for k, v in row.items()):
                parser.error(f"measurement does not match the benchmark for {key}")
        settings = ((name, value) for name, value in SETTINGS if not args.setting or name in args.setting)
        jobs = ((r, {name: value}, baseline[r["seed"], r["placement"]])
                for name, value in settings for r in rows)
    else:
        jobs = ((r, {}, None) for r in rows)
    with Pool(args.jobs, maxtasksperchild=100) as pool:
        for record in pool.imap_unordered(run, jobs, chunksize=1):
            print(json.dumps(record, separators=(",", ":")), flush=True)


if __name__ == "__main__":
    main()
