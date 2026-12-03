"""Read mission events and estimate the union of their swept path."""

import re
from codecs import BOM_UTF16_LE, BOM_UTF8
from dataclasses import dataclass, field
from math import ceil, floor, isfinite
from typing import Dict, List, Optional, Tuple

DEFAULT_PLOW_WIDTH_MM = 120
POINT_EVENTS = ("RED", "CAPTURE", "LOSS", "RECOVER", "DELIVERED")
Point = Tuple[float, float]
Bounds = Tuple[float, float, float, float]
TimedPoint = Tuple[int, float, float]
LOCALIZATION_EVENT = re.compile(
    r"^\[\s*(\d+)\]\s+(localized: bounds\b|line square: re-anchored in a fresh frame\b|arena axis\b)"
)


@dataclass
class Run:
    arena: Optional[Bounds] = None
    lanes: List[Bounds] = field(default_factory=list)
    poses: List[TimedPoint] = field(default_factory=list)
    marker: Optional[Point] = None
    events: Dict[str, List[TimedPoint]] = field(
        default_factory=lambda: {kind: [] for kind in POINT_EVENTS}
    )
    exit_reason: Optional[str] = None
    end_ms: Optional[int] = None
    exit_ms: Optional[int] = None
    alignment_ms: Optional[int] = None
    localization_attempted: bool = False

    @property
    def outcome(self):
        if self.events["DELIVERED"]:
            return "delivered"
        return self.exit_reason or "incomplete"

    def first_time(self, kind):
        return min((time for time, _, _ in self.events[kind]), default=None)

    def record_time(self, time):
        if self.end_ms is None or time > self.end_ms:
            self.end_ms = time


def decode_log(raw):
    if raw.startswith(BOM_UTF16_LE):
        return raw.decode("utf-16", errors="replace")
    if raw.startswith(BOM_UTF8):
        return raw.decode("utf-8-sig", errors="replace")

    # Event names, separators and timestamps are ASCII, even in a UTF-16LE log.
    sample = raw[:4096]
    odd_bytes = sample[1::2]
    odd_zeros = odd_bytes.count(0)
    if b"\n\0" in raw or (odd_zeros > sample[::2].count(0) and 4 * odd_zeros >= len(odd_bytes)):
        return raw.decode("utf-16-le", errors="replace")
    return raw.decode("utf-8", errors="replace")


def coordinates(fields, count):
    if len(fields) != count:
        raise ValueError("unexpected field count")
    values = tuple(map(float, fields))
    if not all(map(isfinite, values)):
        raise ValueError("non-finite coordinate")
    return values


def elapsed_ms(field):
    time = int(field)
    if time < 0:
        raise ValueError("negative elapsed time")
    return time


def read_run(path):
    return parse_run(decode_log(path.read_bytes()))


def parse_run(text):
    run = Run()
    for line in text.splitlines():
        fields = line.split()
        if not fields:
            continue
        kind, *values = fields
        try:
            if kind == "POSE":
                x, y, _heading = coordinates(values[1:], 3)
                time = elapsed_ms(values[0])
                run.poses.append((time, x, y))
                run.record_time(time)
            elif kind in run.events:
                x, y = coordinates(values[1:], 2)
                time = elapsed_ms(values[0])
                run.events[kind].append((time, x, y))
                run.record_time(time)
            elif kind == "ARENA":
                xmin, ymin, xmax, ymax = coordinates(values, 4)
                if xmin < xmax and ymin < ymax:
                    run.arena = (xmin, ymin, xmax, ymax)
            elif kind == "LANE":
                lane = coordinates(values[1:], 4)
                int(values[0])
                run.lanes.append(lane)
            elif kind == "MARKER":
                run.marker = coordinates(values, 2)
            elif kind == "FRAME" and values == ["odometry"]:
                run.localization_attempted = True
            elif kind.startswith("["):
                match = LOCALIZATION_EVENT.match(line.lstrip())
                if match:
                    run.localization_attempted = True
                    if match[2] != "arena axis":
                        time = elapsed_ms(match[1])
                        if run.alignment_ms is None or time < run.alignment_ms:
                            run.alignment_ms = time
            elif kind == "EXIT" and len(values) >= 2:
                time = elapsed_ms(values[0])
                run.exit_reason = " ".join(values[1:])
                run.exit_ms = time
                run.record_time(time)
        except (IndexError, ValueError):
            # A partial final line or malformed event does not invalidate the run.
            continue
    run.poses.sort(key=lambda pose: pose[0])
    return run


def plow_width(value):
    width = float(value)
    if not isfinite(width) or width <= 0:
        raise ValueError("plow width must be finite and positive")
    return width


def swept_grid(poses, bounds, width_mm):
    """Mark grid cells whose centres are within half a plow width of the path.

    The longest side has 400 cells. The supplied bounds clip the sweep and a
    cell counts once even if the robot crosses it several times.
    """
    xmin, ymin, xmax, ymax = bounds
    width, height = xmax - xmin, ymax - ymin
    longest = max(width, height)
    columns = max(1, ceil(400 * (width / longest)))
    rows = max(1, ceil(400 * (height / longest)))
    dx, dy = width / columns, height / rows
    xs = [xmin + (column + 0.5) * dx for column in range(columns)]
    ys = [ymin + (row + 0.5) * dy for row in range(rows)]
    grid = [bytearray(columns) for _ in ys]
    radius = width_mm / 2
    radius_squared = radius * radius

    points = [(x, y) for _, x, y in poses]
    segments = zip(points, points[1:]) if len(points) > 1 else zip(points, points)
    for (ax, ay), (bx, by) in segments:
        vx, vy = bx - ax, by - ay
        length_squared = vx * vx + vy * vy
        y_start = max(0, floor((min(ay, by) - radius - ymin) / dy))
        y_stop = min(rows, ceil((max(ay, by) + radius - ymin) / dy))
        for row in range(y_start, y_stop):
            y = ys[row] - ay
            # Only part of the segment can be within radius of this row.
            left, right = sorted((ax, bx))
            if vy:
                low, high = sorted(((y - radius) / vy, (y + radius) / vy))
                low, high = max(0, low), min(1, high)
                if low > high:
                    continue
                left, right = sorted((ax + low * vx, ax + high * vx))
            start = max(0, floor((left - radius - xmin) / dx))
            stop = min(columns, ceil((right + radius - xmin) / dx))
            cells = grid[row]
            for column in range(start, stop):
                if cells[column]:
                    continue
                x = xs[column] - ax
                fraction = (x * vx + y * vy) / length_squared if length_squared else 0
                fraction = max(0, min(1, fraction))
                if (x - fraction * vx) ** 2 + (y - fraction * vy) ** 2 <= radius_squared:
                    cells[column] = 1
    return grid


def coverage_percent(run, width_mm):
    if run.arena is None or not run.poses:
        return None
    grid = swept_grid(run.poses, run.arena, width_mm)
    return 100 * sum(map(sum, grid)) / (len(grid) * len(grid[0]))
