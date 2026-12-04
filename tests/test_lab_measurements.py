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

    def test_lab_touch_static_and_straight_release(self):
        from sim import lab_geom
        sim = Sim(W=3000, start=(500, 350, 0), geom=lab_geom(), lab_touch=True,
                  objects=[dict(x=620, y=350, r=33.5, load=20)])
        tyre = sim.objects[0]
        for offset in (-20, 20, 0):
            tyre["y"] = 350 + offset
            sim._touch_update()
            self.assertEqual(sim.touch_pressed, offset == 0)
        sim.cmd_drive(70, 0)
        for advance, expected in ((415, True), (5, False), (55, False), (5, True),
                                  (525, True), (5, False), (13400, False)):
            sim.advance(advance)
            self.assertEqual(sim.touch_pressed, expected)
        self.assertAlmostEqual(tyre["x"] - sim.x, 120, delta=2)
        self.assertGreater(tyre["x"] - 620, 990)

    def test_lab_touch_turn_and_oblique_contact(self):
        from sim import lab_geom
        for seed in (0, 1):
            sim = Sim(start=(500, 350, 0), geom=lab_geom(), lab_touch=True, seed=seed,
                      objects=[dict(x=620, y=350, r=33.5, load=20)])
            sim.cmd_turn(90, 90, 200)
            sim.advance(465)
            self.assertTrue(sim.touch_pressed)
            sim.advance(5)
            self.assertEqual(sim.touch_pressed, seed == 0)
            if seed == 1:
                sim.advance(990)
                self.assertFalse(sim.touch_pressed)
                self.assertFalse(sim.in_pocket(sim.objects[0]))

        sim = Sim(start=(500, 350, 0), geom=lab_geom(), lab_touch=True,
                  objects=[dict(x=620, y=350 + 120 * math.tan(math.radians(30)),
                                r=33.5, load=20)])
        sim.cmd_straight(251, 90)
        while not sim.maneuver_done():
            sim.advance(5)
            self.assertFalse(sim.touch_pressed)
        self.assertGreater(sim.objects[0]["pushed_ms"], 0)

    def test_arm_switch_reports_a_thirty_degree_hit_without_seating(self):
        from sim import lab_geom
        sim = Sim(start=(500, 350, 0), geom=lab_geom(), lab_touch=True,
                  touch_half_mm=10, touch_oblique=True,
                  objects=[dict(x=620, y=350 + 120 * math.tan(math.radians(30)),
                                r=33.5, load=20)])
        sim.cmd_straight(251, 90)
        sim.advance(150)
        self.assertTrue(sim.touch_pressed)
        self.assertFalse(sim.in_pocket(sim.objects[0]))
        sim.advance(100)
        self.assertFalse(sim.touch_pressed)

    def test_december_turn_bias_is_fixed_per_seed_and_counterclockwise(self):
        a = Sim(lab_turns=True, turn_model="lab1203", seed=23)
        b = Sim(lab_turns=True, turn_model="lab1203", seed=23)
        c = Sim(lab_turns=True, turn_model="lab1203", seed=24)
        self.assertEqual(a.turn_bias, b.turn_bias)
        self.assertNotEqual(a.turn_bias, c.turn_bias)
        self.assertGreaterEqual(a.turn_bias, -.75)
        self.assertLess(a.turn_bias, 0)

    def test_straight_contact_grace_is_bounded_and_interior_only(self):
        from types import SimpleNamespace as NS
        from test_v3_safety import mission_functions
        cfg = harness.fresh_config()
        ctx = NS(now=lambda: 800, last_press=0, odom_trusted=True, stall_ms=0,
                 odom=NS(x=300, y=300))
        env = mission_functions("straight_contact_grace", config=cfg, ctx=ctx,
                                is_boundary=lambda white: white, seat_point=lambda: (420, 300),
                                wall_margin=min, geofence_grid=lambda: 300)
        grace = env["straight_contact_grace"]
        self.assertFalse(grace(False, False))
        cfg.CARRY_CONFIRM_STRAIGHT = True
        self.assertTrue(grace(False, False))
        self.assertFalse(grace(True, False))
        self.assertFalse(grace(False, True))
        ctx.odom.y = cfg.NEAR_WALL_MM
        self.assertFalse(grace(False, False))
        ctx.odom.y = 300
        ctx.now = lambda: 801
        self.assertFalse(grace(False, False))

    def test_lab_rgb_tape_floor_and_outside_at_measured_thresholds(self):
        cfg = harness.fresh_config()
        from sensing import Sensing

        class Spot:
            def __init__(self, sim, which):
                self.sim, self.which = sim, which

            async def rgb(self):
                return self.sim.read_sensor("rgb", self.which)

        for enabled in (False, True):
            sim = Sim(noise=0, sensor_offset=0, sensor_lat=0, right_sensor=(0, 0),
                      lab_rgb=enabled)
            sense = Sensing(Spot(sim, 0), "rgb", Spot(sim, 1))
            for x, expected in ((10, False), (-20, enabled), (-50, enabled)):
                sim.x = x
                sample = asyncio.run(sense.read())
                self.assertEqual((sample.white, sample.right.white), (expected, expected))
            self.assertEqual(sense.rgb_thr, cfg.RGB_EDGE_BRIGHT)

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
