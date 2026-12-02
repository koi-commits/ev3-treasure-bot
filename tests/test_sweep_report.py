"""Geometry diagnostics use the measured square and preserve strict scoring."""
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace

from evaluate import marker_inside_rect
from sweep_report import outcome, paper_geometry

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from delivery_aim import Observation, project  # noqa: E402


class SweepReportGeometryTests(unittest.TestCase):
    def test_full_square_offset_and_paper_overhang(self):
        marker = (-85.0, 100.0, 65.0, 250.0, None)
        self.assertEqual(paper_geometry(marker, -10.0, 175.0), (True, (0.0, 0.0, 0.0)))
        self.assertEqual(paper_geometry(marker, -13.0, 179.0), (True, (-3.0, 4.0, 5.0)))

        inside = marker_inside_rect(marker, 1100.0, 730.0)
        self.assertEqual(inside, (0.0, 100.0, 65.0, 250.0))
        self.assertLess(-13.0, inside[0])
        case = dict(result="DELIVERED", pushed_out=False, robot_out=False,
                    delivered=False, on_paper=paper_geometry(marker, -13.0, 179.0)[0])
        self.assertEqual(outcome(case)[0], "delivered (within MARKER_SIDE_MM)")
        case.update(delivered=True)
        self.assertEqual(outcome(case)[0], "delivered (strict)")
        case.update(pushed_out=True)
        self.assertEqual(outcome(case)[0], "tyre pushed out")

    def test_paper_edges_are_inclusive_and_offsets_have_world_signs(self):
        marker = (100.0, 200.0, 250.0, 350.0)
        self.assertTrue(paper_geometry(marker, 100.0, 350.0)[0])
        self.assertFalse(paper_geometry(marker, 100.0, 350.001)[0])
        self.assertEqual(paper_geometry(marker, 178.0, 271.0), (True, (3.0, -4.0, 5.0)))


class DeliveryObservationGeometryTests(unittest.TestCase):
    def test_projection_accounts_for_clockwise_drivebase_heading(self):
        x, y = project((0.0, 0.0), 90.0, (500.0, 200.0), 0.0, (0.0, -10.0))
        self.assertAlmostEqual(x, 510.0)
        self.assertAlmostEqual(y, 200.0)

    def test_signed_clearance_accounts_for_the_rear_and_the_plow(self):
        g = dict(wheel_y=52.0, body_back=-80.0, body_front=45.0, body_half=62.0,
                 cb=27.0, v_near=16.0, wall_far=123.0, v_tip_y=56.0)
        sim = SimpleNamespace(W=1100.0, H=730.0, x=200.0, y=250.0, th=0.0, t=5.0, g=g)
        observation = Observation()
        observation.step(sim)
        self.assertEqual(observation.min_clearance, 198.0)
        self.assertEqual(observation.min_footprint, 120.0)

        sim.x, sim.t = 60.0, 10.0
        observation.step(sim)
        self.assertEqual(observation.min_clearance, 60.0)
        self.assertEqual(observation.min_footprint, -20.0)
        self.assertEqual(observation.near_ms, 5.0)
        self.assertEqual(observation.near_travel, 140.0)

        sim.x, sim.t = 960.0, 15.0
        at_front_wall = Observation()
        at_front_wall.step(sim)
        self.assertEqual(at_front_wall.min_clearance, 140.0)
        self.assertEqual(at_front_wall.min_footprint, -10.0)
