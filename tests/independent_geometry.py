"""Geometry written independently of the package, for the oracle tests.

Different algorithms on purpose: winding-number point-in-polygon, parametric segment
intersection, and a point-segment distance via projection with explicit clamping.
"""
import math


def wn_point_in_polygon(px, py, poly):
    """Non-zero winding number test (the package uses even-odd ray casting)."""
    wn = 0
    n = len(poly)
    for i in range(n):
        x0, y0 = poly[i]
        x1, y1 = poly[(i + 1) % n]
        if y0 <= py:
            if y1 > py and (x1 - x0) * (py - y0) - (px - x0) * (y1 - y0) > 0:
                wn += 1
        elif y1 <= py and (x1 - x0) * (py - y0) - (px - x0) * (y1 - y0) < 0:
            wn -= 1
    return wn != 0


def dist_point_segment(px, py, ax, ay, bx, by):
    vx, vy = bx - ax, by - ay
    wx, wy = px - ax, py - ay
    vv = vx * vx + vy * vy
    if vv == 0.0:
        return math.hypot(wx, wy)
    t = max(0.0, min(1.0, (wx * vx + wy * vy) / vv))
    return math.hypot(px - (ax + t * vx), py - (ay + t * vy))


def segments_cross(p, q, a, b):
    """Proper crossing of segments pq and ab via the parametric solution."""
    rx, ry = q[0] - p[0], q[1] - p[1]
    sx, sy = b[0] - a[0], b[1] - a[1]
    den = rx * sy - ry * sx
    if abs(den) <= 1e-12 * math.hypot(rx, ry) * math.hypot(sx, sy):
        return False   # parallel or (nearly) collinear: no proper crossing
    t = ((a[0] - p[0]) * sy - (a[1] - p[1]) * sx) / den
    u = ((a[0] - p[0]) * ry - (a[1] - p[1]) * rx) / den
    return 0.0 < t < 1.0 and 0.0 < u < 1.0


def dist_segment_polygon(ax, ay, bx, by, poly):
    best = math.inf
    n = len(poly)
    for i in range(n):
        c, d = poly[i], poly[(i + 1) % n]
        if segments_cross((ax, ay), (bx, by), c, d):
            return 0.0
        best = min(best, dist_point_segment(ax, ay, c[0], c[1], d[0], d[1]), dist_point_segment(bx, by, c[0], c[1], d[0], d[1]),
                   dist_point_segment(c[0], c[1], ax, ay, bx, by), dist_point_segment(d[0], d[1], ax, ay, bx, by))
    return best


def sequential_collision_check(inst, sol, samples=40, tol=1e-7):
    """Sample-based check of the sequential execution (independent of validate.py)."""
    r = inst.radius
    problems = []
    at_start = set(range(inst.m))
    at_goal = []
    for n, mv in enumerate(sol.moves):
        others = [inst.starts[i] for i in at_start if i != mv.start] + [inst.goals[j] for j in at_goal]
        path = mv.path
        for sidx in range(len(path) - 1):
            a, b = path[sidx], path[sidx + 1]
            for k in range(samples + 1):
                t = k / samples
                x, y = a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])
                if not wn_point_in_polygon(x, y, inst.workspace):
                    problems.append("move %d: outside workspace" % n)
                for o in inst.obstacles:
                    if wn_point_in_polygon(x, y, o) or min(dist_point_segment(x, y, o[i][0], o[i][1], o[(i + 1) % len(o)][0], o[(i + 1) % len(o)][1]) for i in range(len(o))) < r - tol:
                        problems.append("move %d: obstacle" % n)
                        break
                if min(dist_point_segment(x, y, inst.workspace[i][0], inst.workspace[i][1], inst.workspace[(i + 1) % len(inst.workspace)][0], inst.workspace[(i + 1) % len(inst.workspace)][1]) for i in range(len(inst.workspace))) < r - tol:
                    problems.append("move %d: wall" % n)
                for q in others:
                    if math.hypot(x - q[0], y - q[1]) < 2 * r - tol:
                        problems.append("move %d: robot" % n)
                        break
        at_start.discard(mv.start)
        at_goal.append(mv.goal)
    return problems
