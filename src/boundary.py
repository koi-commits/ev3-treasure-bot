"""Odometry-frame rectangular boundary estimates; no simulator dependencies."""
try:
    from umath import cos, sin, pi
except ImportError:
    from math import cos, sin, pi


def wrap180(a):
    while a > 180.0:
        a -= 360.0
    while a <= -180.0:
        a += 360.0
    return a


def orient_axis(h, face):
    """Pick the axis variant that runs along the wall the robot just faced."""
    h = wrap180(h)
    target = wrap180(face + 90.0)
    if abs(wrap180(h - target)) <= abs(wrap180(h + 90.0 - target)):
        return h
    return wrap180(h + 90.0)


def _axis_score(points, heading, tol):
    """How many point pairs share a wall at this heading. Returns (matches, residual).

    A point on a wall has a fixed coordinate along the wall normal, so two hits on
    the same wall agree in exactly one of (u, v). Wrong headings match only by
    accident; the true arena axis makes all same-wall pairs match.
    """
    a = -heading * pi / 180.0
    c, s = cos(a), sin(a)
    us = [-s*x + c*y for (x, y) in points]
    vs = [c*x + s*y for (x, y) in points]
    matches = 0
    residual = 0.0
    for i in range(len(points)):
        for j in range(i):
            du = us[i] - us[j]
            dv = vs[i] - vs[j]
            if -tol <= du <= tol:
                matches += 1
                residual += du*du
            if -tol <= dv <= tol:
                matches += 1
                residual += dv*dv
    return matches, residual


def fit_axis(points, face=None, tol=12.0):
    """Arena axis (DriveBase heading) from white hits, even across two walls.

    Near a corner the probe hits two perpendicular walls, so a straight line fit
    fails. Any rectangle axis is valid; when `face` (a heading roughly toward a
    wall) is given, pick the axis along that wall rather than its normal.
    """
    if len(points) < 3:
        return None
    # Repeated hits at the same spot match at every heading; drop duplicates.
    unique = []
    for p in points:
        if all((p[0]-q[0])**2 + (p[1]-q[1])**2 > 64.0 for q in unique):
            unique.append(p)
    points = unique
    if len(points) < 3:
        return None
    best = None
    k = 0
    while k < 180:
        matches, residual = _axis_score(points, float(k), tol)
        if matches and (best is None or matches > best[0]
                        or (matches == best[0] and residual < best[1])):
            best = (matches, residual, float(k))
        k += 1
    if best is None:
        return None
    h = best[2]
    return orient_axis(h, face) if face is not None else h


class Boundary:
    def __init__(self, axis, width, height):
        self.axis = axis
        a = -axis * pi / 180
        self.axes = ((cos(a), sin(a)), (-sin(a), cos(a)))
        self.bounds = [[None, None], [None, None]]
        # Unknown opposing wall: use the shorter prior, never the longer one.
        self.prior = min(width, height)

    def axis_index(self, heading):
        """Which axis family a travel heading is most aligned with."""
        a = -heading * pi / 180
        fx, fy = cos(a), sin(a)
        c0 = self.axes[0][0]*fx + self.axes[0][1]*fy
        c1 = self.axes[1][0]*fx + self.axes[1][1]*fy
        return 0 if abs(c0) >= abs(c1) else 1

    def observe(self, point, heading):
        # A white hit lies on the wall the robot ran into. The wall normal is the
        # travel direction, so the more aligned arena axis identifies the wall
        # family; the other coordinate is just where along that wall we hit.
        # Recording both coordinates as extents would invent walls at the ends
        # of every observed wall and stop the plow in open floor.
        k = self.axis_index(heading)
        u, v = self.axes[k]
        value = u*point[0]+v*point[1]
        lo, hi = self.bounds[k]
        if value < 0 and (lo is None or value < lo):
            self.bounds[k][0] = value
        if value > 0 and (hi is None or value > hi):
            self.bounds[k][1] = value

    def limits(self, k, known_only=False):
        lo,hi = self.bounds[k]
        if known_only:
            return lo,hi
        if lo is None and hi is None:
            return -self.prior/2, self.prior/2
        if lo is None:
            lo = hi-self.prior
        if hi is None:
            hi = lo+self.prior
        return lo,hi

    def clearance(self, x, y, heading, front, half_width, known_only=False):
        """Forward distance until either plow-front corner reaches a wall.

        front / half_width: the plow-front corners in the robot frame (callers
        pass config.PLOW_FRONT_MM and config.PLOW_TIP_HALF_MM).

        known_only=True ignores the prior-filled opposite wall: an unobserved
        wall is discovered by the color sensor instead of guessed, otherwise a
        conservative prior would end every lane inside the arena.
        """
        a = -heading*pi/180
        fx,fy = cos(a),sin(a)
        remaining = 1e9
        for k,(u,v) in enumerate(self.axes):
            speed = u*fx+v*fy
            if abs(speed) < 1e-6:
                continue
            lo,hi = self.limits(k, known_only)
            wall = hi if speed > 0 else lo
            if wall is None:
                continue
            for lateral in (-half_width, half_width):
                p = u*(x+front*fx-lateral*fy)+v*(y+front*fy+lateral*fx)
                remaining = min(remaining, (wall-p)/speed)
        return remaining


class Arena(Boundary):
    """Rectangle in the odometry frame for the grid sweep (mission v4).

    Unlike Boundary, walls are set explicitly from line squaring (never grown
    from every white onset: a side hit while driving parallel would otherwise
    be mistaken for the wall ahead). An unknown wall is filled from the known
    opposite wall and the interior size along that axis: measured once both
    walls are known, else the prior chosen with set_dim(), else the shorter
    prior (conservative for the plow geofence).
    """

    def __init__(self, axis, width, height):
        Boundary.__init__(self, axis, width, height)
        self.long = max(width, height)
        self.short = min(width, height)
        self.dim = [None, None]
        self.known = [[False, False], [False, False]]
        self.measured = [[False, False], [False, False]]

    def observe(self, point, heading):
        """No-op: grid walls only come from explicit squaring (set_wall)."""
        return

    def set_wall(self, k, side, value, measured=True):
        self.bounds[k][side] = value
        self.known[k][side] = True
        self.measured[k][side] = measured
        lo, hi = self.bounds[k]
        if lo is not None and hi is not None:
            self.dim[k] = hi - lo

    def set_dim(self, k, d):
        if not (self.known[k][0] and self.known[k][1]):
            self.dim[k] = d

    def size(self, k):
        if self.dim[k] is not None:
            return self.dim[k]
        return self.short

    def limits(self, k, known_only=False):
        lo, hi = self.bounds[k]
        d = self.size(k)
        if lo is None and hi is None:
            return None, None           # no wall of this family seen yet: no fence
        if lo is None:
            lo = hi - d
        if hi is None:
            hi = lo + d
        return lo, hi

    def clearance(self, x, y, heading, front, half_width, known_only=False, parallel_min=None,
                  unknown_extra=0.0):
        """Like Boundary.clearance, for the corner points (front, +-half_width).

        A wall within ~20 deg of parallel to the travel direction is skipped
        (parallel_min None): a lane 55 mm from a side wall has its plow corner
        on that line and a 1 deg drift must not read as 'wall ahead'; side
        contact is the colour guard's job. With parallel_min set (reverse moves:
        no sensor watches the line) such a wall still fences the robot centre:
        it stays at least parallel_min inside it. A wall that is still only a
        prior (not measured) is treated as unknown_extra mm closer.
        """
        a = -heading * pi / 180
        fx, fy = cos(a), sin(a)
        remaining = 1e9
        for k in (0, 1):
            u, v = self.axes[k]
            speed = u * fx + v * fy
            if -1e-6 < speed < 1e-6:
                continue
            lo, hi = self.limits(k)
            wall = hi if speed > 0 else lo
            if wall is None:
                continue
            if -0.34 < speed < 0.34:
                if parallel_min is None:
                    continue
                pts = ((0.0, 0.0),)
                margin = parallel_min
            else:
                pts = ((front, -half_width), (front, half_width))
                margin = 0.0
            if not self.known[k][1 if speed > 0 else 0]:
                margin += unknown_extra
            for f, lateral in pts:
                p = u * (x + f * fx - lateral * fy) + v * (y + f * fy + lateral * fx)
                r = ((wall - p) / speed) - margin / abs(speed)
                if r < remaining:
                    remaining = r
        return remaining

    def coord(self, k, x, y):
        u, v = self.axes[k]
        return u * x + v * y

    def offset(self, k, side, x, y):
        """Distance from wall (k, side) to (x, y), positive inside."""
        w = self.limits(k)[side]
        if w is None:
            return 1e9
        q = self.coord(k, x, y)
        return w - q if side == 1 else q - w

    def heading(self, k, side):
        """DriveBase heading that points at wall (k, side) (side 1 = +axes[k])."""
        h = self.axis - 90.0 * k
        if side == 0:
            h += 180.0
        return wrap180(h)

    def nearest_wall(self, x, y):
        """(distance, k, side) of the wall closest to (x, y)."""
        best = None
        for k in (0, 1):
            for side in (0, 1):
                d = self.offset(k, side, x, y)
                if best is None or d < best[0]:
                    best = (d, k, side)
        return best


class CoverageGrid:
    """On-board coverage map: GRID_CELL_MM cells in arena axes (bytearray)."""

    def __init__(self, cell, u0, v0, nu, nv):
        self.cell = cell
        self.u0 = u0
        self.v0 = v0
        self.nu = nu
        self.nv = nv
        self.cells = bytearray(nu * nv)

    def index(self, u, v):
        i = int((u - self.u0) // self.cell)
        j = int((v - self.v0) // self.cell)
        if 0 <= i < self.nu and 0 <= j < self.nv:
            return j * self.nu + i
        return -1

    def mark(self, u, v):
        n = self.index(u, v)
        if n >= 0:
            self.cells[n] = 1

    def is_marked(self, u, v):
        n = self.index(u, v)
        return n >= 0 and self.cells[n] == 1

    def count(self, u_lo, u_hi, v_lo, v_hi):
        """(covered, total) cells whose centres lie inside [u_lo,u_hi] x [v_lo,v_hi]."""
        done = 0
        total = 0
        for j in range(self.nv):
            v = self.v0 + (j + 0.5) * self.cell
            if v < v_lo or v > v_hi:
                continue
            for i in range(self.nu):
                u = self.u0 + (i + 0.5) * self.cell
                if u < u_lo or u > u_hi:
                    continue
                total += 1
                done += self.cells[j * self.nu + i]
        return done, total

    def rows(self, u_lo, u_hi, v_lo, v_hi):
        """Text rows ('#' covered, '.' not), highest v first, for the given window."""
        out = []
        for j in range(self.nv - 1, -1, -1):
            v = self.v0 + (j + 0.5) * self.cell
            if v < v_lo or v > v_hi:
                continue
            row = ""
            for i in range(self.nu):
                u = self.u0 + (i + 0.5) * self.cell
                if u < u_lo or u > u_hi:
                    continue
                row += "#" if self.cells[j * self.nu + i] else "."
            out.append(row)
        return out


def paper_target(pts, wall_value, e, side, along_vec, side_mm, min_hits=3, reject_mm=150.0):
    """Delivery target from red hits on one wall (all in the odometry frame).

    pts: red hit points; wall_value: line coordinate along e (unit axis vector);
    side: 1 if the wall is at the +e end. Along the wall: middle of the hit
    extent when the paper was crossed more than once (else the mean); across:
    half of the deepest inside red hit (the paper's inner edge is at least
    that deep), clamped to [8, 40] mm. Returns (target_xy, inward_unit) or None.
    """
    if len(pts) < min_hits:
        return None
    sgn = -1.0 if side == 1 else 1.0
    depth = []
    along = []
    for p in pts:
        q = e[0] * p[0] + e[1] * p[1]
        d = (q - wall_value) * sgn
        if -side_mm <= d <= reject_mm:
            depth.append(d)
            along.append(along_vec[0] * p[0] + along_vec[1] * p[1])
    if len(depth) < min_hits:
        return None
    a_mid = sum(along) / len(along)
    lo = min(along)
    hi = max(along)
    if hi - lo > 40.0:
        a_mid = (lo + hi) / 2.0
    deep = max(depth)
    t = deep / 2.0
    if t < 8.0:
        t = 8.0
    if t > 40.0:
        t = 40.0
    inward = (sgn * e[0], sgn * e[1])
    x = wall_value * e[0] + a_mid * along_vec[0] + t * inward[0]
    y = wall_value * e[1] + a_mid * along_vec[1] + t * inward[1]
    return (x, y), inward
