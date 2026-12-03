"""Mission v4 grid sweep: pure helpers, report scenarios, log format, MicroPython hygiene."""
import ast
import math
import os
import pathlib
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "..", "src")
for p in (os.path.join(HERE, "mock"), HERE, SRC):
    if p not in sys.path:
        sys.path.insert(0, p)

from boundary import Arena, CoverageGrid, paper_target  # noqa: E402

import sweep_report as R  # noqa: E402


class ArenaTests(unittest.TestCase):
    def arena(self):
        a = Arena(0.0, 1236, 723)            # axis 0: e0 = +x, e1 = +y (DriveBase heading -90)
        a.set_wall(0, 1, 1000.0)             # W1 at x = 1000
        a.set_wall(1, 0, -300.0)             # W2 at y = -300
        return a

    def test_unknown_opposite_wall_uses_short_prior_then_set_dim(self):
        a = self.arena()
        self.assertEqual(a.limits(0), (1000.0 - 723, 1000.0))
        a.set_dim(0, 1236)
        self.assertEqual(a.limits(0), (1000.0 - 1236, 1000.0))
        a.set_wall(0, 0, 0.0)                # measured wall wins over the prior
        self.assertEqual(a.limits(0), (0.0, 1000.0))
        self.assertAlmostEqual(a.dim[0], 1000.0)

    def test_no_wall_of_a_family_means_no_fence(self):
        a = Arena(0.0, 1236, 723)
        a.set_wall(0, 1, 500.0)
        self.assertEqual(a.limits(1), (None, None))
        self.assertGreater(a.offset(1, 0, 0.0, 0.0), 1e8)
        # heading -90 = +e1 direction: only the unknown family 1 ahead -> no fence
        self.assertGreater(a.clearance(0.0, 0.0, -90.0, 143.0, 56.0), 1e8)

    def test_offsets_headings_and_nearest_wall(self):
        a = self.arena()
        self.assertAlmostEqual(a.offset(0, 1, 900.0, 0.0), 100.0)
        self.assertAlmostEqual(a.offset(1, 0, 0.0, -250.0), 50.0)
        self.assertAlmostEqual(a.heading(0, 1), 0.0)       # faces +x = W1
        self.assertAlmostEqual(a.heading(0, 0), 180.0)
        self.assertAlmostEqual(a.heading(1, 1), -90.0)     # +y in DriveBase degrees
        d, k, side = a.nearest_wall(950.0, 0.0)
        self.assertEqual((k, side), (0, 1))
        self.assertAlmostEqual(d, 50.0)

    def test_clearance_plow_front_and_near_parallel_walls(self):
        a = self.arena()
        a.set_dim(1, 723)
        # Facing W1 from 400 mm: the plow front (143) has 257 mm.
        self.assertAlmostEqual(a.clearance(600.0, 0.0, 0.0, 143.0, 56.0), 257.0, places=6)
        # Lane 55 mm from W2, travelling parallel to it with a 2 deg drift toward it:
        # the plow corner is already on W2's line but that is not "wall ahead".
        r = a.clearance(0.0, -245.0, 2.0, 143.0, 56.0)
        self.assertGreater(r, 500.0)
        # Reverse moves (parallel_min): the centre must stay 40 mm inside.
        r = a.clearance(0.0, -245.0, 180.0 + 10.0, 80.0, 62.0, parallel_min=40.0)
        self.assertLess(r, 100.0)


class CoverageGridTests(unittest.TestCase):
    def test_mark_count_rows(self):
        g = CoverageGrid(50, -50.0, -50.0, 6, 4)
        g.mark(10.0, 10.0)
        g.mark(60.0, 10.0)
        g.mark(1000.0, 1000.0)                # outside: ignored
        self.assertTrue(g.is_marked(20.0, 20.0))
        self.assertEqual(g.count(0.0, 100.0, 0.0, 50.0), (2, 2))
        rows = g.rows(0.0, 100.0, 0.0, 100.0)
        self.assertEqual(rows, ["..", "##"])


class PaperTargetTests(unittest.TestCase):
    def test_target_is_on_the_inside_part_of_the_paper(self):
        # Wall at x = 1000 (side 1 of +x), paper from y = 100 to 250, hits up to 40 mm inside.
        pts = [(1000.0 - d, y) for y in range(100, 251, 25) for d in (5.0, 20.0, 40.0)]
        t = paper_target(pts, 1000.0, (1.0, 0.0), 1, (0.0, 1.0), 150.0)
        (x, y), inward = t
        self.assertAlmostEqual(y, 175.0)
        self.assertAlmostEqual(x, 1000.0 - 20.0)
        self.assertEqual(inward, (-1.0, -0.0))

    def test_too_few_hits(self):
        self.assertIsNone(paper_target([(0.0, 0.0)], 0.0, (1.0, 0.0), 0, (0.0, 1.0), 150.0))


class ReportScenarioTests(unittest.TestCase):
    def test_tyre_is_33_5_and_placements_hold(self):
        import config
        self.assertEqual(R.TIRE_R, 33.5)
        self.assertEqual(float(config.TIRE_RADIUS_MM), 33.5)
        for seed in range(20):
            for pl in R.PLACEMENTS:
                start, tyre, mk, odo = R.scenario(seed, pl)
                self.assertEqual(tyre["r"], 33.5)
                d = sorted((tyre["x"], R.AW - tyre["x"], tyre["y"], R.AH - tyre["y"]))
                if pl == "centre":
                    self.assertGreaterEqual(d[0], 150.0)
                elif pl == "near_edge":
                    self.assertTrue(40.0 <= d[0] <= 100.0 and d[1] >= 150.0)
                else:
                    self.assertTrue(40.0 <= d[0] <= 100.0 and 40.0 <= d[1] <= 100.0)
                self.assertTrue(0.97 <= odo["odo_turn_scale"] <= 1.03)
                self.assertTrue(0.97 <= odo["odo_dist_scale"] <= 1.03)

    def test_scenarios_are_deterministic(self):
        self.assertEqual(R.scenario(7, "corner"), R.scenario(7, "corner"))

    def test_inside_wall_paper_touches_tape_without_covering_it(self):
        from sim import RED_MARK, WHITE, Sim

        walls = set()
        for seed in range(20):
            _, _, marker, _ = R.scenario(seed, "centre", paper="inside-wall")
            x0, y0, x1, y1 = marker[:4]
            self.assertAlmostEqual(x1 - x0, R.MARKER_SIDE)
            self.assertAlmostEqual(y1 - y0, R.MARKER_SIDE)
            margins = (x0, y0, R.AW - x1, R.AH - y1)
            self.assertGreaterEqual(min(margins), 0.0)
            self.assertEqual(margins.count(0.0), 1)
            wall = margins.index(0.0)
            walls.add(wall)
            mid_x, mid_y = (x0 + x1) / 2.0, (y0 + y1) / 2.0
            sim = Sim(W=R.AW, H=R.AH, markers=[marker])
            outside = ((-1, mid_y), (mid_x, -1), (R.AW + 1, mid_y), (mid_x, R.AH + 1))
            self.assertIs(sim.surface_at(mid_x, mid_y), RED_MARK)
            self.assertIs(sim.surface_at(*outside[wall]), WHITE)
        self.assertEqual(walls, {0, 1, 2, 3})


LOG_FIELDS = {"POSE": 5, "ARENA": 5, "LANE": 6, "RED": 4, "MARKER": 3, "CAPTURE": 4,
              "LOSS": 4, "RECOVER": 4, "DELIVERED": 4}


class GridMissionSimTests(unittest.TestCase):
    """Three full v4 runs in the simulator (about 1 s each), one per placement.
    Seeds picked from the 50-seed report at the final defaults (all three deliver);
    if a deliberate strategy change moves them, pick new ones from the report."""

    @classmethod
    def setUpClass(cls):
        import tempfile
        cls.tmp = tempfile.mkdtemp()
        cls.runs = {}
        for pl, seed in (("centre", 1), ("near_edge", 8), ("corner", 8)):
            r = R.run_one((seed, pl, {}, cls.tmp))
            with open(os.path.join(cls.tmp, "%s_%02d.log" % (pl, seed))) as f:
                cls.runs[(pl, seed)] = (r, f.read())

    def test_runs_are_safe(self):
        # Delivery rates are measured by tests/sweep_report.py on a held-out
        # seed set; here only safety and the log contract are pinned.
        for key, (r, _) in self.runs.items():
            self.assertFalse(r["robot_out"], key)

    def test_event_lines_are_integers_in_the_documented_format(self):
        for key, (_, log) in self.runs.items():
            tags = set()
            for line in log.splitlines():
                parts = line.split()
                if not parts or parts[0] not in LOG_FIELDS and parts[0] != "EXIT":
                    continue
                tags.add(parts[0])
                if parts[0] == "EXIT":
                    int(parts[1])
                    self.assertGreater(len(parts), 2)
                    continue
                self.assertEqual(len(parts), LOG_FIELDS[parts[0]], line)
                for v in parts[1:]:
                    int(v)
            for need in ("POSE", "ARENA", "LANE", "EXIT"):
                self.assertIn(need, tags, key)
            r = self.runs[key][0]
            if r["result"].startswith("DELIVERED"):
                self.assertIn("DELIVERED", tags, key)

    def test_poses_are_in_the_start_corner_frame(self):
        for key, (_, log) in self.runs.items():
            arena = [l.split() for l in log.splitlines() if l.startswith("ARENA ")][-1]
            x0, y0, x1, y1 = (int(v) for v in arena[1:])
            self.assertEqual((x0, y0), (0, 0))
            self.assertLess(abs(max(x1, y1) - R.AW), 60, arena)
            self.assertLess(abs(min(x1, y1) - R.AH), 60, arena)
            poses = [l.split() for l in log.splitlines() if l.startswith("POSE ")]
            inside = sum(1 for p in poses if -60 <= int(p[2]) <= x1 + 60 and -60 <= int(p[3]) <= y1 + 60)
            self.assertGreater(inside, 0.97 * len(poses))
            ts = [int(p[1]) for p in poses]
            self.assertEqual(ts, sorted(ts))


class MicroPythonHygieneTests(unittest.TestCase):
    """EV3 runs Pybricks MicroPython: no f-strings, no math names it lacks."""

    def test_no_fstrings_in_src(self):
        for path in pathlib.Path(SRC).glob("*.py"):
            tree = ast.parse(path.read_text(encoding="utf-8-sig"))
            for node in ast.walk(tree):
                if isinstance(node, ast.JoinedStr):
                    self.fail("%s:%d uses an f-string" % (path.name, node.lineno))

    def test_no_hypot_or_tanh_names(self):
        for path in pathlib.Path(SRC).glob("*.py"):
            tree = ast.parse(path.read_text(encoding="utf-8-sig"))
            for node in ast.walk(tree):
                if isinstance(node, ast.Attribute) and node.attr in ("hypot", "tanh", "isclose", "dist"):
                    self.fail("%s:%d uses math.%s" % (path.name, node.lineno, node.attr))


if __name__ == "__main__":
    unittest.main()


class LocalizationRetryTests(unittest.TestCase):
    """Codex #1: a localization that fails after the start-corner frame exists
    must not leave a stale frame with a partial arena (it crashed in LANE logging)."""

    def test_failing_traverses_never_crash(self):
        # A 600 mm diagonal limit makes the later wall traverses fail after the
        # first two walls (and the frame) already exist.
        for seed in range(6):
            # Config plow (its original contract). Under the lab plow seed 3 leaves the
            # arena during the failed localization: open safety case for Group A.
            r = R.run_one((seed, "centre", {"ARENA_DIAG_MM": 600, "GRID_LOC_WALLS": 4}, None,
                           0.01, None, "config"))
            # Localization cannot succeed here: the grid must not run on a partial map.
            self.assertTrue(r["result"].startswith("FAIL localize"), (seed, r["result"]))
            self.assertFalse(r["robot_out"], seed)


class LoggingIsReadOnlyTests(unittest.TestCase):
    """Codex #5: GRID_LOG must not change what the robot does."""

    def test_same_motion_with_logging_on_and_off(self):
        for pl, seed in (("centre", 1), ("near_edge", 3), ("corner", 5)):
            on = R.run_one((seed, pl, {"GRID_LOG": True}, None))
            off = R.run_one((seed, pl, {"GRID_LOG": False}, None))
            self.assertEqual(on["path_sig"], off["path_sig"], (pl, seed))
            self.assertEqual((on["t"], on["tyre_end"], on["result"]),
                             (off["t"], off["tyre_end"], off["result"]), (pl, seed))


class DeliveryCheckTests(unittest.TestCase):
    """Codex #4: no DELIVERED without the touch held during the final push."""

    def test_delivered_runs_held_the_touch(self):
        import tempfile
        tmp = tempfile.mkdtemp()
        for pl, seed in (("centre", 0), ("centre", 4), ("near_edge", 7)):
            r = R.run_one((seed, pl, {}, tmp))
            log = open(os.path.join(tmp, "%s_%02d.log" % (pl, seed))).read()
            if r["result"].startswith("DELIVERED"):
                self.assertNotIn("touch not held", log)
                self.assertIn("CAPTURE", log)
            self.assertNotIn("DELIVERED (unverified", log)


class CaptureEventTests(unittest.TestCase):
    """Codex #8: every confirmed capture prints CAPTURE, in every v4 mode."""

    def capture_lines(self, mode, seed, pl):
        import tempfile
        tmp = tempfile.mkdtemp()
        R.run_one((seed, pl, {"MISSION_MODE": mode}, tmp))
        log = open(os.path.join(tmp, "%s_%02d.log" % (pl, seed))).read().splitlines()
        return log

    def test_capture_mode_prints_capture(self):
        found = 0
        for seed in range(6):
            log = self.capture_lines("capture", seed, "centre")
            if any(l.startswith("EXIT") and "CAPTURED" in l for l in log):
                self.assertTrue(any(l.startswith("CAPTURE ") for l in log), seed)
                found += 1
        self.assertGreater(found, 0)

    def test_sweep_mode_prints_capture(self):
        found = 0
        for seed in range(6):
            log = self.capture_lines("sweep", seed, "centre")
            if any(l.startswith("EXIT") and "capture" in l for l in log):
                self.assertTrue(any(l.startswith("CAPTURE ") for l in log), seed)
                found += 1
        self.assertGreater(found, 0)


class MarkerFirstTests(unittest.TestCase):
    def interior_run(self, placement, seed):
        import tempfile
        with tempfile.TemporaryDirectory() as tmp:
            args = (seed, placement, {"GRID_MARKER_FIRST": True}, tmp,
                    0.01, None, "lab", "interior")
            run = R.run_one(args, lab_calibration=False)
            lines = pathlib.Path(tmp, "%s_%02d.log" % (placement, seed)).read_text().splitlines()
        return run, lines

    def test_deferred_touch_then_interior_delivery(self):
        run, log = self.interior_run("near_edge", 7)
        capture = next(i for i, line in enumerate(log) if line.startswith("CAPTURE "))
        red = next(i for i, line in enumerate(log) if line.startswith("RED "))
        delivery = next(i for i, line in enumerate(log) if line.startswith("DELIVERED "))
        self.assertLess(capture, red)
        self.assertLess(red, delivery)
        self.assertTrue(run["delivered"], run["result"])
        self.assertFalse(run["robot_out"])

    def test_both_spots_contribute_red_hits(self):
        _, log = self.interior_run("centre", 3)
        red_times = [line.split()[1] for line in log if line.startswith("RED ")]
        self.assertLess(len(set(red_times)), len(red_times))
