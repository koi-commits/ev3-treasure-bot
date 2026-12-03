"""Bounded square-paper evidence in arena coordinates (MicroPython)."""

CELL_MM = 10
POSITIVE_LIMIT = 32
NEGATIVE_LIMIT = 96
FLOOR_BIN_MM = 20
MAX_CELLS_PER_AXIS = 15


class Samples:
    """Keep one observation per cell, with a bounded FIFO per label."""

    def __init__(self, bin_mm, limit):
        self.bin_mm = bin_mm
        self.limit = limit
        self.points = []
        self.keys = set()
        self.order = []

    def add(self, x, y):
        key = int(x // self.bin_mm), int(y // self.bin_mm)
        if key in self.keys:
            return
        if len(self.points) == self.limit:
            self.points.pop(0)
            self.keys.remove(self.order.pop(0))
        self.order.append(key)
        self.keys.add(key)
        self.points.append((x, y))


class Evidence:
    """A red label is positive. Only a confident floor label is negative."""

    def __init__(self):
        self.clear()

    def clear(self):
        self.red = Samples(CELL_MM, POSITIVE_LIMIT)
        self.floor = Samples(FLOOR_BIN_MM, NEGATIVE_LIMIT)

    def add(self, point, arena, red):
        samples = self.red if red else self.floor
        samples.add(arena.coord(0, *point), arena.coord(1, *point))

    def estimate(self, side, axes, min_hits):
        if len(self.red.points) < min_hits:
            return None
        return fit(self.red.points, self.floor.points, side, axes)


def _ceil(value):
    integer = int(value)
    return integer + (integer < value)


def _axis(lo, hi):
    count = min(MAX_CELLS_PER_AXIS, max(1, _ceil((hi - lo) / CELL_MM)))
    step = (hi - lo) / count
    return lo + step / 2, step, count


def _indexes(lo, hi, first, step, count):
    if step == 0:
        return (0, 1) if lo <= first <= hi else (0, 0)
    # The tolerance only protects inclusive boundaries against roundoff.
    start = max(0, _ceil((lo - first) / step - 1e-9))
    end = min(count, int((hi - first) / step + 1e-9) + 1) if hi >= first else 0
    return start, end


def _to_odom(axes, x, y):
    u, v = axes
    return (x * u[0] + y * v[0], x * u[1] + y * v[1])


class Region:
    """A set of feasible cell centres and its approximate area in mm²."""

    def __init__(self, axes, x_grid, y_grid, mask, count, sum_i, sum_j):
        self.axes = axes
        self.x_grid = x_grid
        self.y_grid = y_grid
        self.mask = mask
        self.count = count
        x0, dx, _ = x_grid
        y0, dy, _ = y_grid
        self.area = count * dx * dy
        self.center = _to_odom(axes, x0 + sum_i * dx / count, y0 + sum_j * dy / count)

    def cells(self):
        x0, dx, nx = self.x_grid
        y0, dy, ny = self.y_grid
        for j in range(ny):
            for i in range(nx):
                if self.mask[j * nx + i]:
                    yield _to_odom(self.axes, x0 + i * dx, y0 + j * dy)


def fit(red, floor, side, axes):
    """Intersect red squares, then subtract floor squares with a difference grid."""
    if not red:
        return None
    h = side / 2
    xs, ys = zip(*red)
    xlo, xhi = max(xs) - h, min(xs) + h
    ylo, yhi = max(ys) - h, min(ys) + h
    if xlo > xhi or ylo > yhi:
        return None
    x0, dx, nx = _axis(xlo, xhi)
    y0, dy, ny = _axis(ylo, yhi)
    stride = nx + 1
    changes = [0] * (stride * (ny + 1))
    for x, y in floor:
        i, j = _indexes(x - h, x + h, x0, dx, nx)
        k, l = _indexes(y - h, y + h, y0, dy, ny)
        if i < j and k < l:
            changes[k * stride + i] += 1
            changes[k * stride + j] -= 1
            changes[l * stride + i] -= 1
            changes[l * stride + j] += 1

    mask = bytearray(nx * ny)
    count = sum_i = sum_j = 0
    for j in range(ny):
        row = j * stride
        excluded = 0
        for i in range(nx):
            at = row + i
            if j:
                changes[at] += changes[at - stride]
            excluded += changes[at]
            if excluded == 0:
                mask[j * nx + i] = 1
                count += 1
                sum_i += i
                sum_j += j
    if not count:
        return None
    return Region(axes, (x0, dx, nx), (y0, dy, ny), mask, count, sum_i, sum_j)
