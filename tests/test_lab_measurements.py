import asyncio
import math
import unittest

import harness
from fsm import build_signature
from sim import FLOOR, RED_MARK, Sim, effective_turn_axle


class LabMeasurementsTests(unittest.TestCase):
    def test_thresholds_are_applied_per_spot_in_reflection_and_dual(self):
        cfg = harness.fresh_config()
        from sensing import Sensing

        class Spot:
            async def reflection(self):
                return 30.0

            async def rgb(self):
                return self.values

        left, right = Spot(), Spot()
        left.values = right.values = FLOOR["rgb"]
        for mode in ("reflection", "dual"):
            samples = asyncio.run(Sensing(left, mode, right).read())
            self.assertTrue(samples.white)
            self.assertFalse(samples.right.white)

        sig = build_signature("finish", [RED_MARK["rgb"]] * 10)
        cfg.SIGNATURES = {"finish": {"mean": sig.mean, "tol": sig.tol}}
        left.values = right.values = RED_MARK["rgb"]
        samples = asyncio.run(Sensing(left, "dual", right).read())
        self.assertEqual((samples.label, samples.right.label), ("finish", "finish"))
        self.assertFalse(samples.white)
        self.assertFalse(samples.right.white)

    def test_sim_reflection_ranges(self):
        sim = Sim(start=(500, 350, 0), noise=0)
        self.assertEqual([sim.read_sensor("reflection", i) for i in (0, 1)], [3.3, 4.3])
        sim.x = sim.W + 20 - sim.sensor_offset
        self.assertEqual([sim.read_sensor("reflection", i) for i in (0, 1)], [33.2, 78.5])

    def test_lab_turn_bias_does_not_cancel(self):
        self.assertAlmostEqual(effective_turn_axle(90), 103.7)
        self.assertAlmostEqual(effective_turn_axle(140), 95.7)
        sim = Sim(lab_turns=True, odo_angle_noise=0)
        for deg in (90, -90):
            sim.cmd_turn(deg, 90, 200)
            while not sim.maneuver_done():
                sim.advance(5)
        self.assertAlmostEqual(-math.degrees(sim.th), 2.7, delta=0.05)

    def test_printed_paper_has_white_ink_surrounded_by_red(self):
        from sim import PRINTED_RED_MARK, RED_MARK, WHITE

        marker = (300.0, 300.0, 450.0, 450.0, PRINTED_RED_MARK)
        sim = Sim(markers=[marker])
        self.assertIs(sim.surface_at(375, 375), WHITE)
        self.assertEqual([sim.surface_at(x, 375)["rgb"] for x in (363, 387)],
                         [RED_MARK["rgb"], RED_MARK["rgb"]])

    def test_brief_white_after_red_is_not_used_to_anchor(self):
        from types import SimpleNamespace as NS
        from test_v3_safety import mission_functions

        pose = NS(x=0, y=0, heading=0)
        ctx = NS(odom_trusted=True, odom=pose, sense=NS(marker_enabled=True),
                 recent_red_spot=[None, None])
        env = mission_functions(
            "mark_paper_white", "paper_sample", ctx=ctx, FINISH="finish",
            config=NS(MARKER_WHITE_BRIDGE_MM=25.0),
            SPOTS=((67, 32), (67, -32)), hypot=math.hypot,
            sensor_samples=lambda s: [(0, s)],
            ahead=lambda x, y, heading, f, side: (x + f, y + side),
        )
        red = NS(label="finish", white=False)
        ink = NS(label="white", white=True)
        env["mark_paper_white"](red)
        pose.x = 5
        env["mark_paper_white"](ink)
        self.assertTrue(env["paper_sample"](ink))
        self.assertTrue(ink.white)
        self.assertEqual(ink.label, "white")
        pose.x = 10
        env["mark_paper_white"](red)
        pose.x = 45
        tape = NS(label="white", white=True)
        env["mark_paper_white"](tape)
        self.assertFalse(env["paper_sample"](tape))
