"""Scalar 2-D geometry primitives.

Everything here is written with plain floats and explicit operation order so that the
JavaScript engine (docs/engine.js) can reproduce the same IEEE-754 doubles.
"""
import math

__all__ = [
    "cross", "seg_len", "point_seg_dist2", "polyline_point_dist2", "polyline_length",
    "signed_area", "point_in_polygon", "ConvexPiece", "ArcPiece", "segment_disc_exit",
    "polygon_point_dist", "closest_point_on_segment",
]


def cross(ax, ay, bx, by):
    return ax * by - ay * bx


def seg_len(ax, ay, bx, by):
    dx = bx - ax
    dy = by - ay
    return math.sqrt(dx * dx + dy * dy)


def closest_point_on_segment(px, py, ax, ay, bx, by):
    dx = bx - ax
    dy = by - ay
    l2 = dx * dx + dy * dy
    if l2 == 0.0:
        return ax, ay
    t = ((px - ax) * dx + (py - ay) * dy) / l2
    if t < 0.0:
        t = 0.0
    elif t > 1.0:
        t = 1.0
    return ax + t * dx, ay + t * dy


def point_seg_dist2(px, py, ax, ay, bx, by):
    cx, cy = closest_point_on_segment(px, py, ax, ay, bx, by)
    ex = px - cx
    ey = py - cy
    return ex * ex + ey * ey


def polyline_point_dist2(path, px, py):
    """Squared distance from (px,py) to a polyline given as a list of (x, y)."""
    if len(path) == 1:
        ex = px - path[0][0]
        ey = py - path[0][1]
        return ex * ex + ey * ey
    best = math.inf
    for i in range(len(path) - 1):
        d = point_seg_dist2(px, py, path[i][0], path[i][1], path[i + 1][0], path[i + 1][1])
        if d < best:
            best = d
    return best


def polyline_length(path):
    total = 0.0
    for i in range(len(path) - 1):
        total = total + seg_len(path[i][0], path[i][1], path[i + 1][0], path[i + 1][1])
    return total


def signed_area(poly):
    a = 0.0
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        a = a + (x1 * y2 - x2 * y1)
    return 0.5 * a


def point_in_polygon(px, py, poly):
    """Even-odd ray casting. Points on the boundary may go either way."""
    inside = False
    n = len(poly)
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if (yi > py) != (yj > py):
            xint = xj + (py - yj) * (xi - xj) / (yi - yj)
            if px < xint:
                inside = not inside
        j = i
    return inside


def polygon_point_dist(px, py, poly):
    """Distance from a point to the boundary of a polygon (0 if on it)."""
    best = math.inf
    n = len(poly)
    for i in range(n):
        ax, ay = poly[i]
        bx, by = poly[(i + 1) % n]
        d = point_seg_dist2(px, py, ax, ay, bx, by)
        if d < best:
            best = d
    return math.sqrt(best)


class ConvexPiece:
    """A convex polygon stored as half-planes n.x <= d (n outward unit normal).

    Built from a counter-clockwise vertex list. Tests are 'strict interior shrunk by eps',
    so boundary contact (touching) never counts as entering.
    """

    __slots__ = ("nx", "ny", "d", "xmin", "xmax", "ymin", "ymax", "verts")

    def __init__(self, verts):
        self.verts = list(verts)
        n = len(verts)
        self.nx = []
        self.ny = []
        self.d = []
        for i in range(n):
            ax, ay = verts[i]
            bx, by = verts[(i + 1) % n]
            ex = bx - ax
            ey = by - ay
            length = math.sqrt(ex * ex + ey * ey)
            if length == 0.0:
                continue
            nx = ey / length
            ny = -ex / length
            self.nx.append(nx)
            self.ny.append(ny)
            self.d.append(nx * ax + ny * ay)
        xs = [v[0] for v in verts]
        ys = [v[1] for v in verts]
        self.xmin = min(xs)
        self.xmax = max(xs)
        self.ymin = min(ys)
        self.ymax = max(ys)

    def contains_strict(self, px, py, eps):
        for i in range(len(self.nx)):
            if self.nx[i] * px + self.ny[i] * py >= self.d[i] - eps:
                return False
        return True

    def segment_enters(self, ax, ay, bx, by, eps):
        """True iff the open segment (a,b) has a point strictly inside the eps-shrunk piece."""
        t0 = 0.0
        t1 = 1.0
        for i in range(len(self.nx)):
            fa = self.nx[i] * ax + self.ny[i] * ay - (self.d[i] - eps)
            fb = self.nx[i] * bx + self.ny[i] * by - (self.d[i] - eps)
            if fa >= 0.0 and fb >= 0.0:
                return False
            if fa < 0.0 and fb < 0.0:
                continue
            t = fa / (fa - fb)
            if fa >= 0.0:
                if t > t0:
                    t0 = t
            else:
                if t < t1:
                    t1 = t
            if t0 >= t1:
                return False
        return t0 < t1


def segment_disc_exit(ax, ay, bx, by, cx, cy, R):
    """Largest t in [0,1] with |a + t(b-a) - c| < R, or None if the open disc misses the segment.

    Returns (t, clipped) where clipped is True if the segment ends inside the disc (t = 1).
    """
    dx = bx - ax
    dy = by - ay
    fx = ax - cx
    fy = ay - cy
    A = dx * dx + dy * dy
    B = 2.0 * (fx * dx + fy * dy)
    C = fx * fx + fy * fy - R * R
    if A == 0.0:
        if C < 0.0:
            return 1.0, True
        return None
    disc = B * B - 4.0 * A * C
    if disc <= 0.0:
        return None
    s = math.sqrt(disc)
    tlo = (-B - s) / (2.0 * A)
    thi = (-B + s) / (2.0 * A)
    if thi <= 0.0 or tlo >= 1.0:
        return None
    if thi >= 1.0:
        return 1.0, True
    return thi, False


class ArcPiece:
    """An exact disc sector (or full disc): the half-planes of the two wedge rays plus |p - c| < R.

    Used for the grown region around a convex obstacle vertex (sweeping ccw from angle a_in by
    theta < pi) and for the disc of radius 2r around a parked robot (full=True). `verts` holds the
    circumscribed polygon for drawing and for the bounding box; tests are exact, shrunk by eps.
    """

    __slots__ = ("cx", "cy", "R", "nx", "ny", "d", "xmin", "xmax", "ymin", "ymax", "verts")

    def __init__(self, cx, cy, R, u_in, u_out, verts, full):
        self.cx = cx
        self.cy = cy
        self.R = R
        self.verts = list(verts)
        self.nx = []
        self.ny = []
        self.d = []
        if not full:
            # inside the wedge: cross(u_in, p - c) >= 0 and cross(u_out, p - c) <= 0
            for nx, ny in ((u_in[1], -u_in[0]), (-u_out[1], u_out[0])):
                self.nx.append(nx)
                self.ny.append(ny)
                self.d.append(nx * cx + ny * cy)
        xs = [v[0] for v in verts]
        ys = [v[1] for v in verts]
        self.xmin = min(xs)
        self.xmax = max(xs)
        self.ymin = min(ys)
        self.ymax = max(ys)

    def contains_strict(self, px, py, eps):
        for i in range(len(self.nx)):
            if self.nx[i] * px + self.ny[i] * py >= self.d[i] - eps:
                return False
        ex = px - self.cx
        ey = py - self.cy
        rr = self.R - eps
        return ex * ex + ey * ey < rr * rr

    def segment_enters(self, ax, ay, bx, by, eps):
        t0 = 0.0
        t1 = 1.0
        for i in range(len(self.nx)):
            fa = self.nx[i] * ax + self.ny[i] * ay - (self.d[i] - eps)
            fb = self.nx[i] * bx + self.ny[i] * by - (self.d[i] - eps)
            if fa >= 0.0 and fb >= 0.0:
                return False
            if fa < 0.0 and fb < 0.0:
                continue
            t = fa / (fa - fb)
            if fa >= 0.0:
                if t > t0:
                    t0 = t
            else:
                if t < t1:
                    t1 = t
            if t0 >= t1:
                return False
        dx = bx - ax
        dy = by - ay
        fx = ax - self.cx
        fy = ay - self.cy
        rr = self.R - eps
        A = dx * dx + dy * dy
        B = 2.0 * (fx * dx + fy * dy)
        C = fx * fx + fy * fy - rr * rr
        if A == 0.0:
            return C < 0.0 and t0 < t1
        disc = B * B - 4.0 * A * C
        if disc <= 0.0:
            return False
        sq = math.sqrt(disc)
        tlo = (-B - sq) / (2.0 * A)
        thi = (-B + sq) / (2.0 * A)
        if tlo > t0:
            t0 = tlo
        if thi < t1:
            t1 = thi
        return t0 < t1
