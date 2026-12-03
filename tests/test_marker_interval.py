"""Square constraints, arena-frame geometry and bounded evidence."""
import unittest

import harness  # noqa: F401 - makes src modules available
from boundary import Arena
from marker_interval import Evidence, NEGATIVE_LIMIT, POSITIVE_LIMIT, fit

AXES = ((1, 0), (0, 1))


class MarkerIntervalTests(unittest.TestCase):
    def test_positive_strength_is_explicit_area(self):
        estimate = fit([(-10, 0), (10, 0)], [], 100, AXES)
        self.assertEqual(estimate.center, (0, 0))
        self.assertEqual(estimate.area, 8000)
        self.assertEqual(len(list(estimate.cells())), 80)

    def test_floor_excludes_centres_on_and_inside_its_square(self):
        estimate = fit([(0, 0)], [(45, 0)], 100, AXES)
        self.assertEqual(estimate.center, (-30, 0))
        self.assertEqual(estimate.area, 4000)
        self.assertTrue(all(x <= -15 for x, _ in estimate.cells()))

    def test_overlapping_floor_squares_match_direct_filter(self):
        floor = [(56, 36), (-62, 48), (0, -124), (143, -90)]
        expected = {(x, y) for x in range(-70, 71, 10) for y in range(-70, 71, 10)
                    if not any(abs(x - a) <= 75 and abs(y - b) <= 75 for a, b in floor)}
        region = fit([(0, 0)], floor, 150, AXES)
        self.assertEqual(set(region.cells()), expected)
        self.assertEqual(region.area, 100 * len(expected))

    def test_axes_rotate_centres_back_to_odometry(self):
        region = fit([(0, 0)], [(45, 0)], 100, ((0, 1), (-1, 0)))
        self.assertEqual(region.center, (0, -30))

    def test_contradictory_positives_or_floor_return_no_fit(self):
        self.assertIsNone(fit([(0, 0), (101, 0)], [], 100, AXES))
        self.assertIsNone(fit([(0, 0)], [(0, 0)], 100, AXES))
        self.assertIsNone(fit([], [(0, 0)], 100, AXES))

    def test_points_are_bounded_and_need_minimum_support(self):
        evidence = Evidence()
        arena = Arena(0, 1100, 730)
        evidence.add((0, 0), arena, True)
        evidence.add((0.1, 0.1), arena, True)
        self.assertIsNone(evidence.estimate(150, arena.axes, 2))
        for i in range(1, 150):
            p = (i * 25, 0)
            evidence.add(p, arena, True)
            evidence.add(p, arena, False)
        self.assertEqual(len(evidence.red.points), POSITIVE_LIMIT)
        self.assertEqual(len(evidence.floor.points), NEGATIVE_LIMIT)
        self.assertNotIn((0, 0), evidence.red.points)
        evidence.clear()
        self.assertIsNone(evidence.estimate(150, arena.axes, 1))
