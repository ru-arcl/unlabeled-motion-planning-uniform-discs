"""Independent checks of instances and solutions (no reuse of the planner's free space)."""
import math

from .geometry import point_seg_dist2, polygon_point_dist, point_in_polygon, closest_point_on_segment

__all__ = ["check_instance", "check_solution"]

SQRT5 = math.sqrt(5.0)


def _is_simple_polygon(poly):
    n = len(poly)
    if n < 3:
        return False
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        for j in range(i + 1, n):
            if j == i + 1 or (i == 0 and j == n - 1):
                continue
            c, d = poly[j], poly[(j + 1) % n]
            if _segments_intersect(a[0], a[1], b[0], b[1], c[0], c[1], d[0], d[1]):
                return False
    return True


def check_instance(inst, strict=True):
    """Return a list of violation strings (empty if the input is valid).

    Checks the two separation assumptions of the paper and that every polygon is simple
    (no self-intersections); the planner's free space is only defined for simple polygons.
    """
    r = inst.radius
    pts = [("s", i, p) for i, p in enumerate(inst.starts)] + [("t", j, p) for j, p in enumerate(inst.goals)]
    out = []
    for a in range(len(pts)):
        for b in range(a + 1, len(pts)):
            d = math.dist(pts[a][2], pts[b][2])
            if d < 4.0 * r - 1e-12:
                out.append("%s%d-%s%d separation %.4f < 4r = %.4f" % (pts[a][0], pts[a][1], pts[b][0], pts[b][1], d, 4 * r))
    if not _is_simple_polygon(inst.workspace):
        out.append("workspace polygon is not simple")
    for oi, o in enumerate(inst.obstacles):
        if not _is_simple_polygon(o):
            out.append("obstacle %d is not a simple polygon" % oi)
    for kind, i, p in pts:
        if not point_in_polygon(p[0], p[1], inst.workspace):
            out.append("%s%d outside workspace" % (kind, i))
            continue
        c = polygon_point_dist(p[0], p[1], inst.workspace)
        for o in inst.obstacles:
            if point_in_polygon(p[0], p[1], o):
                c = 0.0
            c = min(c, polygon_point_dist(p[0], p[1], o))
        if c < SQRT5 * r - 1e-12:
            out.append("%s%d obstacle clearance %.4f < sqrt(5) r = %.4f" % (kind, i, c, SQRT5 * r))
    return out


def _seg_polygon_min_dist(ax, ay, bx, by, poly, samples=64):
    """Min distance between a segment and a polygon boundary (exact for segment-segment)."""
    best = math.inf
    n = len(poly)
    for i in range(n):
        cx, cy = poly[i]
        dx, dy = poly[(i + 1) % n]
        d = _seg_seg_dist2(ax, ay, bx, by, cx, cy, dx, dy)
        if d < best:
            best = d
    return math.sqrt(best)


def _seg_seg_dist2(ax, ay, bx, by, cx, cy, dx, dy):
    if _segments_intersect(ax, ay, bx, by, cx, cy, dx, dy):
        return 0.0
    return min(point_seg_dist2(ax, ay, cx, cy, dx, dy), point_seg_dist2(bx, by, cx, cy, dx, dy),
               point_seg_dist2(cx, cy, ax, ay, bx, by), point_seg_dist2(dx, dy, ax, ay, bx, by))


def _orient(ax, ay, bx, by, cx, cy):
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)


def _segments_intersect(ax, ay, bx, by, cx, cy, dx, dy):
    """Proper crossing of two segments; collinear or touching configurations do not count.

    Orientations within 1e-12 of the product of the lengths are treated as zero, so nearly
    collinear edges (e.g. a rotated polygon with collinear vertices) are not mistaken for crossings.
    """
    tol = 1e-12 * math.sqrt(((bx - ax) ** 2 + (by - ay) ** 2) * ((dx - cx) ** 2 + (dy - cy) ** 2))
    o1 = _orient(ax, ay, bx, by, cx, cy)
    o2 = _orient(ax, ay, bx, by, dx, dy)
    o3 = _orient(cx, cy, dx, dy, ax, ay)
    o4 = _orient(cx, cy, dx, dy, bx, by)
    if abs(o1) <= tol or abs(o2) <= tol or abs(o3) <= tol or abs(o4) <= tol:
        return False
    return ((o1 > 0) != (o2 > 0)) and ((o3 > 0) != (o4 > 0))


def check_solution(inst, sol, tol=1e-7):
    """Return a list of problems with the sequential execution of `sol` (empty = valid).

    Checks: every move starts at an unmoved start and ends at an unfilled goal, every goal is
    filled at the end, paths stay >= r from obstacles and the workspace boundary and >= 2r
    from every other robot (parked at a start or already at a goal), and the cost bound.
    """
    r = inst.radius
    problems = []
    if not sol.feasible:
        return ["solution reports infeasible"]
    at_start = set(range(inst.m))
    at_goal = set()
    for n, mv in enumerate(sol.moves):
        if mv.start not in at_start:
            problems.append("move %d: start %d already moved" % (n, mv.start))
        if mv.goal in at_goal:
            problems.append("move %d: goal %d already filled" % (n, mv.goal))
        path = mv.path
        if tuple(path[0]) != tuple(inst.starts[mv.start]):
            problems.append("move %d: path does not begin at its start" % n)
        if tuple(path[-1]) != tuple(inst.goals[mv.goal]):
            problems.append("move %d: path does not end at its goal" % n)
        others = [inst.starts[i] for i in at_start if i != mv.start] + [inst.goals[j] for j in at_goal]
        for sidx in range(len(path) - 1):
            ax, ay = path[sidx]
            bx, by = path[sidx + 1]
            # obstacles and walls
            c = _seg_polygon_min_dist(ax, ay, bx, by, inst.workspace)
            for o in inst.obstacles:
                c = min(c, _seg_polygon_min_dist(ax, ay, bx, by, o))
                mx, my = 0.5 * (ax + bx), 0.5 * (ay + by)
                if point_in_polygon(mx, my, o):
                    c = 0.0
            if not point_in_polygon(0.5 * (ax + bx), 0.5 * (ay + by), inst.workspace):
                c = 0.0
            if c < r - tol:
                problems.append("move %d segment %d: obstacle clearance %.6f < r" % (n, sidx, c))
            for q in others:
                d = math.sqrt(point_seg_dist2(q[0], q[1], ax, ay, bx, by))
                if d < 2.0 * r - tol:
                    problems.append("move %d segment %d: robot clearance %.6f < 2r (robot at %s)" % (n, sidx, d, q))
        at_start.discard(mv.start)
        at_goal.add(mv.goal)
    if at_start or len(at_goal) != inst.m:
        problems.append("not all robots reached goals")
    if sol.lower_bound is not None and sol.cost > sol.bound + tol:
        problems.append("cost %.6f exceeds bound %.6f" % (sol.cost, sol.bound))
    return problems
