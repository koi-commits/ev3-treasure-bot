"""Replay lab1203 and record marker geometry, planning error and safety."""
import argparse
from collections import Counter
import importlib.abc
import importlib.machinery
import json
import math
from multiprocessing import Pool
import os
from pathlib import Path
import sys
import time

ROOT = Path(os.environ.get("MARKER_REPLAY_REPO", Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(ROOT / "tests"))
import sweep_report as sweep
import harness
import sim as sim_module

Sim = sim_module.Sim
NEAR_TAPE_MM = 50.0


def rotate(x, y, th):
    co, si = math.cos(th), math.sin(th)
    return co * x - si * y, si * x + co * y


def project(point, odom, sim):
    dx, dy = rotate(point[0] - odom.x, point[1] - odom.y,
                    sim.th + math.radians(odom.heading))
    return sim.x + dx, sim.y + dy


class Probe(importlib.abc.MetaPathFinder):
    def __init__(self, diagnosis):
        self.diagnosis = diagnosis
        self.reads = {}
        self.hits = []
        self.plans = []
        self.updates = []
        self.pending = []
        self.safety = [math.inf, math.inf, 0.0, 0.0]
        self.last_pose = None

    def find_spec(self, fullname, path, target=None):
        if fullname != "mission":
            return None
        spec = importlib.machinery.PathFinder.find_spec(fullname, path, target)
        spec.loader = self
        return spec

    def create_module(self, spec):
        return None

    def exec_module(self, module):
        self.mission = module
        source = Path(module.__file__).read_text()
        if self.diagnosis:
            old = "                        log_red(p)"
            assert source.count(old) == 1
            source = source.replace(old, "                        replay_hit(which, p)\n" + old)
            module.replay_hit = self.hit
        startup = '\nif (config.MISSION_MODE in ("sweep", "capture", "full")'
        assert source.count(startup) == 1
        module.install_replay = self.install
        exec(compile(source.replace(startup, "\ninstall_replay()\n" + startup),
                     module.__file__, "exec"), module.__dict__)

    def install(self):
        m = self.mission
        if self.diagnosis:
            make_frame = m.make_frame

            def framed():
                make_frame()
                for hit in self.pending:
                    hit["frame"] = m.ctx.frame[:6]
                self.pending.clear()

            m.make_frame = framed
        target = m.grid_target

        def target_probe():
            result = target()
            if result:
                c, s = m.ctx, sim_module.SIM_HOLDER.sim
                x0, y0, x1, y1 = s.markers[0][:4]
                inside = ((max(0, x0) + min(s.W, x1)) / 2, (max(0, y0) + min(s.H, y1)) / 2)
                p = project(result[0], c.odom, s)
                self.plans.append(dict(aim_mm=math.dist(p, inside), target=p, hits=len(c.marker_pts)))
            return result

        m.grid_target = target_probe
        if hasattr(m, "update_marker_interval"):
            update = m.update_marker_interval

            def timed():
                start = time.process_time_ns()
                result = update()
                elapsed = (time.process_time_ns() - start) / 1000
                estimate = m.ctx.marker_interval_result
                self.updates.append(dict(us=elapsed, area=estimate.area if estimate else None,
                                         used=m.ctx.marker_interval_paper is not None,
                                         crossing=self.crossing(estimate) if estimate else None))
                return result

            m.update_marker_interval = timed

    def hit(self, which, p):
        m, s = self.mission, sim_module.SIM_HOLDER.sim
        o = m.ctx.odom
        actual = self.reads[which]
        now_spot = s.sensor_pos(which)
        truth = actual["spot"]
        base = rotate(p[0], p[1], s.start_heading)
        projected = (base[0] + s.start_xy[0], base[1] + s.start_xy[1])
        applied = rotate(p[0] - o.x, p[1] - o.y, math.radians(o.heading))
        actual_lever = rotate(now_spot[0] - s.x, now_spot[1] - s.y, -s.th)
        aligned = project(p, o, s)
        row = dict(which=which, t=m.ctx.now(), read_t=actual["t"], stamp_t=s.t,
                   speed=actual["speed"], theta=actual["heading"], p=p, truth=truth,
                   read_robot=actual["robot"], stamp_robot=(s.x, s.y),
                   projected=projected, aligned=aligned, now_spot=now_spot,
                   geometry=(applied[0] - actual_lever[0], applied[1] - actual_lever[1]),
                   frame=m.ctx.frame[:6] if m.ctx.frame is not None else None)
        self.hits.append(row)
        if row["frame"] is None:
            self.pending.append(row)

    def receipts(self, stdout):
        counts = Counter(tuple(map(int, line.split()[1:])) for line in stdout.splitlines()
                         if line.startswith("RED "))
        for hit in self.hits:
            f = hit.pop("frame") or (0, 0, 1, 0, 0, 1)
            dx, dy = hit["p"][0] - f[0], hit["p"][1] - f[1]
            key = hit["t"], int(dx * f[2] + dy * f[3]), int(dx * f[4] + dy * f[5])
            if counts[key]:
                counts[key] -= 1
                hit["log"] = key
                x, y = key[1:]
                rounded = rotate(f[0] + x*f[2] + y*f[4], f[1] + x*f[3] + y*f[5],
                                 self.sim.start_heading)
                hit["logged_world"] = [rounded[i] + self.sim.start_xy[i] for i in (0, 1)]
        if any(counts.values()):
            raise RuntimeError(f"Unmatched RED lines: {counts}")

    def step(self, s):
        co, si = math.cos(s.th), math.sin(s.th)
        g = s.g
        half = g["wheel_y"]
        ac, asi = abs(co), abs(si)
        wheels = min(s.x - asi*half, s.W-s.x - asi*half, s.y - ac*half, s.H-s.y - ac*half)
        footprint = wheels
        for lo, hi, width in s.clearance_boxes:
            x, y = s.x + co*(lo+hi)/2, s.y + si*(lo+hi)/2
            dx = min(x, s.W-x) - ac*(hi-lo)/2 - asi*width
            dy = min(y, s.H-y) - asi*(hi-lo)/2 - ac*width
            footprint = min(footprint, dx, dy)
        self.safety[0] = min(wheels, self.safety[0])
        self.safety[1] = min(footprint, self.safety[1])
        old, self.last_pose = self.last_pose, (s.x, s.y, s.th, s.t)
        if old is not None and footprint <= NEAR_TAPE_MM:
            travel = math.hypot(s.x-old[0], s.y-old[1]) + half*abs(s.th-old[2])
            if travel > 1e-8:
                self.safety[2] += s.t-old[3]
                self.safety[3] += travel

    def crossing(self, estimate):
        """Offline ideal red/floor lookahead, one 120 mm axis-aligned spot path."""
        if estimate.area < 2500:
            return None
        s, c = self.sim, self.mission.ctx
        true = s.markers[0][:4]
        side = self.mission.config.MARKER_SIDE_MM / 2
        candidates = list(estimate.cells())
        center = project(estimate.center, c.odom, s)
        projected = [project(p, c.odom, s) for p in candidates]
        axes = [rotate(*axis, s.th + math.radians(c.odom.heading)) for axis in c.arena.axes]
        best = 0.0
        for ux, uy in axes:
            samples = [(center[0] + d*ux, center[1] + d*uy) for d in range(-60, 61, 10)]
            samples = [(x, y) for x, y in samples if 0 <= x <= s.W and 0 <= y <= s.H]
            if len(samples) < 7:
                continue
            labels = [true[0] <= x <= true[2] and true[1] <= y <= true[3] for x, y in samples]
            u, v = axes
            keep = sum(all((abs((cx-x)*u[0] + (cy-y)*u[1]) <= side
                            and abs((cx-x)*v[0] + (cy-y)*v[1]) <= side) == red
                           for (x, y), red in zip(samples, labels)) for cx, cy in projected)
            if keep:
                best = max(best, 1-keep/len(projected))
        return best


def replay(job):
    seed, placement, scale, mode = job
    probe = Probe(mode == "diagnosis")
    origin_run = harness.run_script

    class InstrumentedSim(Sim):
        def __init__(self, **kw):
            super().__init__(**kw)
            probe.sim = self
            self.start_xy, self.start_heading = kw["start"][:2], kw["start"][2]
            g = self.g
            self.clearance_boxes = (
                (g["body_back"], g["body_front"], g["body_half"]),
                (g["cb"]+g["v_near"], g["cb"]+g["wall_far"], g["v_tip_y"]),
            )
            self.segments = super().segments_robot_frame()
            self.contact_range = self.objects[0]["r"] + max(
                math.hypot(*p) for segment in self.segments for p in segment)

        def segments_robot_frame(self):
            return self.segments

        def _push_objects(self, ox, oy, oth, dt_ms):
            obj = self.objects[0]
            if obj["out"] or ((abs(obj["x"]-self.x) > self.contact_range
                               or abs(obj["y"]-self.y) > self.contact_range)
                              and self._outside_dist(obj["x"], obj["y"]) <= self.band):
                self.push_load = 0.0
            else:
                super()._push_objects(ox, oy, oth, dt_ms)

        def read_sensor(self, kind, which=0):
            if probe.diagnosis and kind == "rgb":
                probe.reads[which] = dict(spot=self.sensor_pos(which), t=self.t, robot=(self.x, self.y),
                                          speed=self.v, heading=self.th)
            return super().read_sensor(kind, which)

        def step(self, dt):
            super().step(dt)
            probe.step(self)

    compact = mode == "interval" or scale is not None

    def run_script(name, simulator, **kw):
        if compact:
            simulator.step_hook = None  # unneeded benchmark coverage/path diagnostics
        out, sim = origin_run(name, simulator, **kw)
        if probe.diagnosis:
            probe.receipts(out)
        return out, sim

    harness.run_script = run_script
    sim_module.Sim = InstrumentedSim
    sys.meta_path.insert(0, probe)
    try:
        overrides = {"MARKER_ESTIMATOR": "interval"} if mode == "interval" else {}
        row = sweep.run_one((seed, placement, overrides, None, sweep.TURN_SLIP,
                             scale, "lab", "wall", None, True))
    finally:
        harness.run_script = origin_run
        sim_module.Sim = Sim
        sys.meta_path.remove(probe)
    if compact:
        for key in ("coverage", "coverage_grid", "path_sig", "robot_out_phase", "object_out_phase"):
            row.pop(key)
    return dict(mode=mode, scale=scale, run=row, safety=probe.safety, plans=probe.plans,
                hits=probe.hits if probe.diagnosis else None, updates=probe.updates)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("mode", choices=("diagnosis", "mean", "interval"))
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--seeds", type=int, default=100)
    ap.add_argument("--offset", type=int, default=0)
    ap.add_argument("--scale", type=float, action="append")
    args = ap.parse_args()
    jobs = ((seed, placement, scale, args.mode) for scale in (args.scale or [None])
            for placement in sweep.PLACEMENTS for seed in range(args.offset, args.offset + args.seeds))
    with Pool(args.jobs, maxtasksperchild=100) as pool:
        for row in pool.imap_unordered(replay, jobs, chunksize=1):
            print(json.dumps(row, separators=(",", ":")), flush=True)


if __name__ == "__main__":
    main()
