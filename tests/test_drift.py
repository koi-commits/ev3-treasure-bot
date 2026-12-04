"""Codex #3: fixed odometry-drift regressions (no gyro).

Both odometry scale errors (wheel diameter and axle track) fixed at 0.90, 0.95,
1.05 and 1.10 on 12 fixed scenarios (4 seeds x centre / near edge / corner).
The bounds are the measured values when this test was added (2026-12-01): a
ratchet. Looser bounds require paired 150-run evidence. At these errors the grid sweep still delivers
almost nothing (see docs/sweep-generality.md, drift table); what is pinned here
is that it does not get less safe.
"""
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
for p in (os.path.join(HERE, "mock"), HERE, os.path.join(HERE, "..", "src")):
    if p not in sys.path:
        sys.path.insert(0, p)

import sweep_report as R  # noqa: E402

# Re-measured 2026-12-01 under the round-3 noise (adds a 0.5 deg/sqrt(100 mm) heading walk
# while pushing): only 0.95 changed (tyre out 6 -> 7, robot out 1 -> 0).
# Round 3 (re-anchor fixes + 230 mm localization offset), re-pinned to the measured
# 12-run values: tighter at 0.90 / 0.95 / 1.10, looser at 1.05 for tyre out (2 -> 5).
# 150-run context (docs/sweep-generality.md, round 3): delivered at 0.95 / 1.05 rose
# 4 / 2 -> 19 / 20, but robot out at 0.90 rose 3 -> 24 (not visible in this sample).
# Round 4 item 1 (robot-outs at 0.90: 24 -> 4 over 150 runs): 0.95 tyre out 3 -> 4 here;
# 150 runs at 0.95: tyre out 42 -> 38, robot out 5 -> 3.
# Re-measured after that commit: robot out 0 at every scale (tighter); tyre out at
# 1.10 1 -> 2 (150 runs at 1.10: see docs drift table).
# Group A: at 0.90 tyre exits in the 12 original cases rose 1 -> 2. On the
# matched 150 original-arena/config-plow cases, tyre exits fell 28 -> 17,
# robot exits 4 -> 0 and at least one wheel outside 19 -> 1.
BOUNDS = {0.90: (0, 2), 0.95: (0, 4), 1.05: (0, 2), 1.10: (0, 2)}   # (robot out, tyre out) of 12


class DriftRegressionTests(unittest.TestCase):
    def test_fixed_scale_errors(self):
        for scale, (max_robot, max_tyre) in sorted(BOUNDS.items()):
            # Preserve the exact fixtures that established this smoke ratchet.
            # The measured arena and plow are exercised by the 150-run report.
            runs = [R.run_one((seed, pl, {}, None, 0.01, scale, "config"), arena=(1236, 723),
                              lab_calibration=False)
                    for pl in R.PLACEMENTS for seed in range(4)]
            for r in runs:
                self.assertNotEqual(r["result"], "(no result)", (scale, r["placement"], r["seed"]))
            robot = sum(r["robot_out"] for r in runs)
            tyre = sum(r["pushed_out"] for r in runs)
            self.assertLessEqual(robot, max_robot, "scale %.2f robot out" % scale)
            self.assertLessEqual(tyre, max_tyre, "scale %.2f tyre out" % scale)


    def test_lab1203_red_paper_slide_with_short_odometry(self):
        # The original fault injection reaches the slide using the 12-01 bias.
        # Keep the wheel/robot safety checks on the new calibration as well.
        for bias in ({}, {"TURN_BIAS_DEG": 1.35, "TURN_BIAS_DIR": "cw"}):
            with self.subTest(bias=bias):
                cfg = dict(LAB_PROFILE="lab1203", **bias)
                run = R.run_one((79, "near_edge", cfg, None, 0.01, 0.90,
                                 "lab", "wall", None, True))
                self.assertFalse(run["robot_out"], run["robot_out_phase"])
                self.assertFalse(run["wheel_beyond"])
                if bias:
                    self.assertEqual(run["result"], "ABORT ('localize: boundary during red-paper slide',)")

    def test_square_clear_stops_when_the_side_spot_stays_on_tape(self):
        # 12-03: under-reading odometry associates the right spot with the
        # wrong wall. A continuous reverse on the sideline reaches the corner.
        for lab_rgb in (False, True):
            with self.subTest(lab_rgb=lab_rgb):
                opts = {"SQUARE_CLEAR_SINGLE_GUARD": True}
                run = R.run_one((23, "centre", opts, None, 0.01, 0.90, "lab", "wall",
                                 None, True, None, False, lab_rgb))
                self.assertFalse(run["robot_out"], run["robot_out_phase"])
                self.assertEqual(run["result"],
                                 "ABORT ('square: persistent single-spot boundary while reversing',)")

    def test_lane_shift_stops_when_tape_blocks_the_expected_offset(self):
        cfg = {"SQUARE_CLEAR_SINGLE_GUARD": True, "GRID_LANE_SHIFT_GUARD": True}
        run = R.run_one((44, "corner", cfg, None, 0.01, None, "lab", "wall",
                         None, True, None, True, True))
        self.assertFalse(run["robot_out"], run["robot_out_phase"])
        self.assertEqual(run["result"],
                         "ABORT ('lane change: boundary before reaching lateral offset',)")

    def test_pinned_robot_exits_with_lab_plow(self):
        # Original handoff fixtures (including the historical near-edge case),
        # followed by the robot exits in the resized arena at 0.90 and held-out.
        original = (1236, 723)
        cases = (
            (original, "centre", 3, None, {"ARENA_DIAG_MM": 600}),
            (original, "centre", 2, 0.95, {}),
            (original, "near_edge", 4, 0.90, {}),
            ((R.AW, R.AH), "centre", 23, 0.90, {}),
            ((R.AW, R.AH), "centre", 36, 0.90, {}),
            ((R.AW, R.AH), "corner", 46, 0.90, {}),
            ((R.AW, R.AH), "corner", 49, 0.90, {}),
            ((R.AW, R.AH), "corner", 66, None, {}),
        )
        for arena, placement, seed, scale, config in cases:
            with self.subTest(arena=arena, placement=placement, seed=seed, scale=scale):
                run = R.run_one((seed, placement, config, None, 0.01, scale, "lab"), arena=arena)
                self.assertNotEqual(run["result"], "(no result)")
                self.assertFalse(run["robot_out"], run["robot_out_phase"])
                if "ARENA_DIAG_MM" in config:
                    self.assertTrue(run["result"].startswith("FAIL localize"), run["result"])


if __name__ == "__main__":
    unittest.main()
