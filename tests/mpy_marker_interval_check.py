"""Run with MICROPYPATH=src micropython tests/mpy_marker_interval_check.py."""
from time import ticks_diff, ticks_us

from marker_interval import NEGATIVE_LIMIT, POSITIVE_LIMIT, fit

axes = ((1, 0), (0, 1))
region = fit([(0, 0)], [(45, 0)], 100, axes)
assert region.center == (-30, 0) and region.area == 4000
assert fit([(0, 0)], [(0, 0)], 100, axes) is None

# Saturate both input budgets while keeping the full grid to scan.
red = [(0.0, 0.0)] * POSITIVE_LIMIT
floor = [(95.0, i - NEGATIVE_LIMIT / 2) for i in range(NEGATIVE_LIMIT)]
elapsed = []
for _ in range(200):
    start = ticks_us()
    region = fit(red, floor, 150, axes)
    elapsed.append(ticks_diff(ticks_us(), start))
    assert region.count == 135 and region.area == 13500
elapsed.sort()
print("interval fit us: median", elapsed[len(elapsed) // 2], "max", elapsed[-1])
