"""Test scenarios: the four of Fig. 4 (RSS 2015), the Fig. 3 example, and a random generator.

Only the grid is an exact reconstruction (see docs/notes/PAPER_FACTS.md). Maze and cross
follow the figure geometry; triangles is regenerated with the same counts.
"""
import math
import random

from .planner import Instance

__all__ = ["BOX", "grid", "cross", "maze", "triangles", "fig3", "random_instance", "by_name", "NAMES"]

BOX = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]


def _rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def _bar(ax, ay, bx, by, width):
    """Rectangle of the given width around the segment a-b."""
    dx, dy = bx - ax, by - ay
    L = math.sqrt(dx * dx + dy * dy)
    nx, ny = -dy / L * width / 2.0, dx / L * width / 2.0
    return [(ax + nx, ay + ny), (bx + nx, by + ny), (bx - nx, by - ny), (ax - nx, ay - ny)]


def grid():
    """Fig. 4a: 40 robots on a 9x9 lattice (spacing 0.2 = 4r), r = 0.05, no obstacles."""
    xs = [round(-0.8 + 0.2 * i, 10) for i in range(9)]
    ys = [round(0.8 - 0.2 * j, 10) for j in range(9)]
    starts, goals = [], []
    for row in range(9):
        for col in range(9):
            p = (xs[col], ys[row])
            if row < 4 or (row == 4 and col < 4):
                starts.append(p)
            elif row == 4 and col == 4:
                continue
            else:
                goals.append(p)
    return Instance(BOX, [], 0.05, starts, goals, "grid")


def cross():
    """Fig. 4d: 8 robots, r = 0.09, an X of two bars and four wall stubs."""
    w = 0.03
    obstacles = [
        _bar(-0.6, 0.6, 0.6, -0.6, w),
        _bar(-0.6, -0.6, 0.6, 0.6, w),
        _rect(-w / 2, 0.68, w / 2, 1.0),
        _rect(-w / 2, -1.0, w / 2, -0.68),
        _rect(-1.0, -w / 2, -0.68, w / 2),
        _rect(0.68, -w / 2, 1.0, w / 2),
    ]
    a, b = 0.78, 0.36
    starts = [(-a, a), (-b, a), (b, a), (-a, b), (0.0, b), (-b, 0.0), (-a, -b), (-a, -a)]
    goals = [(-x, -y) for (x, y) in starts]
    return Instance(BOX, obstacles, 0.09, starts, goals, "cross")


def maze():
    """Fig. 4c: 26 robots, r = 0.035, seven horizontal bars with alternating openings."""
    r = 0.035
    t = 0.04   # half thickness of a bar
    ys = [0.495, 0.33, 0.165, 0.0, -0.165, -0.33, -0.495]
    obstacles = []
    for i, y in enumerate(ys):
        if i % 2 == 0:
            obstacles.append(_rect(-0.92, y - t, 0.92, y + t))
        else:
            obstacles.append(_rect(-1.0, y - t, -0.06, y + t))
            obstacles.append(_rect(0.03, y - t, 1.0, y + t))
    cols = [round(-0.84 + 0.14 * i, 10) for i in range(13)]
    starts = [(x, -0.71) for x in cols] + [(x, -0.85) for x in cols]
    goals = [(x, 0.85) for x in cols] + [(x, 0.71) for x in cols]
    return Instance(BOX, obstacles, r, starts, goals, "maze")


def triangles(seed=2015, m=32, n_tri=38, r=0.034):
    """Fig. 4b, regenerated: m robots and n_tri random triangles, r = 0.034."""
    rng = random.Random(seed)
    pts = _sample_points(rng, 2 * m, r, [], BOX)
    obstacles = []
    tries = 0
    while len(obstacles) < n_tri and tries < 20000:
        tries += 1
        size = rng.uniform(0.04, 0.22)
        cx, cy = rng.uniform(-0.95, 0.95), rng.uniform(-0.95, 0.95)
        tri = []
        for _ in range(3):
            ang = rng.uniform(0, 2 * math.pi)
            rad = rng.uniform(0.4, 1.0) * size
            tri.append((cx + rad * math.cos(ang), cy + rad * math.sin(ang)))
        if abs(_area(tri)) < 0.0015:
            continue
        if any(not (-1 <= x <= 1 and -1 <= y <= 1) for x, y in tri):
            continue
        if _clearance_ok(tri, pts, r) and all(not _tri_overlap(tri, o) for o in obstacles):
            obstacles.append(tri)
    return Instance(BOX, obstacles, r, pts[:m], pts[m:], "triangles")


def fig3():
    """The 1-hop example of Fig. 3, r = 1: gamma_k from s_k=(0,0) to t_k=(10,0) is blocked by s_i."""
    ws = [(-5.0, -10.0), (15.0, -10.0), (15.0, 5.0), (-5.0, 5.0)]
    return Instance(ws, [], 1.0, [(0.0, 0.0), (5.0, -1.9)], [(10.0, 0.0), (10.5, -4.0)], "fig3")


def random_instance(seed, m=6, r=0.06, n_obs=4, box=None, obstacle_kind="poly", name=None):
    """Random instance satisfying both separation assumptions (rejection sampling)."""
    rng = random.Random(seed)
    box = box or BOX
    obstacles = []
    for _ in range(n_obs):
        for _try in range(200):
            cx, cy = rng.uniform(-0.8, 0.8), rng.uniform(-0.8, 0.8)
            k = rng.choice([3, 4, 5, 6]) if obstacle_kind == "poly" else 4
            size = rng.uniform(0.05, 0.25)
            # jittered, evenly spaced angles: the polygon is star-shaped around (cx, cy), hence simple
            angs = [2 * math.pi * (i + rng.uniform(0.25, 0.75)) / k for i in range(k)]
            poly = []
            for a in angs:
                rad = size * rng.uniform(0.5, 1.0)
                poly.append((cx + rad * math.cos(a), cy + rad * math.sin(a)))
            if abs(_area(poly)) < 0.002:
                continue
            if any(not (-0.98 <= x <= 0.98 and -0.98 <= y <= 0.98) for x, y in poly):
                continue
            if all(not _tri_overlap(poly, o) for o in obstacles):
                obstacles.append(poly)
                break
    pts = _sample_points(rng, 2 * m, r, obstacles, box)
    return Instance(box, obstacles, r, pts[:m], pts[m:], name or "random-%d" % seed)


def _area(poly):
    a = 0.0
    for i in range(len(poly)):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % len(poly)]
        a += x1 * y2 - x2 * y1
    return 0.5 * a


def _poly_dist(px, py, poly):
    from .geometry import polygon_point_dist, point_in_polygon
    if point_in_polygon(px, py, poly):
        return 0.0
    return polygon_point_dist(px, py, poly)


def _clearance_ok(poly, pts, r):
    need = math.sqrt(5.0) * r + 1e-6
    return all(_poly_dist(x, y, poly) >= need for x, y in pts)


def _tri_overlap(a, b):
    from .geometry import point_in_polygon
    from .validate import _segments_intersect
    for p in a:
        if point_in_polygon(p[0], p[1], b):
            return True
    for p in b:
        if point_in_polygon(p[0], p[1], a):
            return True
    for i in range(len(a)):
        for j in range(len(b)):
            if _segments_intersect(a[i][0], a[i][1], a[(i + 1) % len(a)][0], a[(i + 1) % len(a)][1],
                                   b[j][0], b[j][1], b[(j + 1) % len(b)][0], b[(j + 1) % len(b)][1]):
                return True
    return False


def _sample_points(rng, count, r, obstacles, box):
    xs = [p[0] for p in box]
    ys = [p[1] for p in box]
    need_wall = math.sqrt(5.0) * r + 1e-6
    pts = []
    tries = 0
    while len(pts) < count and tries < 200000:
        tries += 1
        x = rng.uniform(min(xs) + need_wall, max(xs) - need_wall)
        y = rng.uniform(min(ys) + need_wall, max(ys) - need_wall)
        if any(math.dist((x, y), q) < 4.0 * r + 1e-6 for q in pts):
            continue
        if any(_poly_dist(x, y, o) < need_wall for o in obstacles):
            continue
        pts.append((round(x, 6), round(y, 6)))
    if len(pts) < count:
        raise RuntimeError("could not place %d points" % count)
    return pts


NAMES = ["grid", "triangles", "maze", "cross", "fig3"]


def by_name(name, **kw):
    if name == "grid":
        return grid()
    if name == "triangles":
        return triangles(**kw)
    if name == "maze":
        return maze()
    if name == "cross":
        return cross()
    if name == "fig3":
        return fig3()
    if name.startswith("random"):
        seed = int(name.split("-")[1]) if "-" in name else 0
        return random_instance(seed, **kw)
    raise KeyError(name)
