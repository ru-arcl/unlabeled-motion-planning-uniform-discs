"""Independent oracles on randomized inputs: brute force, LP, point-robot visibility graphs,
unpruned visibility graphs, straight-segment roadmaps and from-scratch recomputation."""
import heapq
import itertools
import math
import random

import pytest

from unlabeled_discs import plan, scenarios, check_instance, check_solution
from unlabeled_discs.freespace import FreeSpace
from unlabeled_discs.visibility import VisibilityGraph
from unlabeled_discs.hungarian import hungarian
from unlabeled_discs.geometry import seg_len
from independent_geometry import (wn_point_in_polygon as point_in_polygon, segments_cross, dist_segment_polygon,
                                  sequential_collision_check)


# ----------------------------------------------------------------------------- assignment
@pytest.mark.parametrize("seed", range(20))
def test_hungarian_vs_brute_force(seed):
    rng = random.Random(seed)
    n = rng.randint(1, 7)
    cost = [[rng.uniform(0, 10) for _ in range(n)] for _ in range(n)]
    assign, total = hungarian(cost)
    assert sorted(assign) == list(range(n))
    best = min(sum(cost[i][p[i]] for i in range(n)) for p in itertools.permutations(range(n)))
    assert abs(total - best) < 1e-9


@pytest.mark.parametrize("seed", range(10))
def test_hungarian_vs_scipy_and_lp(seed):
    np = pytest.importorskip("numpy")
    scipy_opt = pytest.importorskip("scipy.optimize")
    rng = np.random.default_rng(seed)
    n = int(rng.integers(2, 25))
    C = rng.uniform(0, 100, size=(n, n))
    assign, total = hungarian(C.tolist())
    r, c = scipy_opt.linear_sum_assignment(C)
    assert abs(total - C[r, c].sum()) < 1e-7
    # LP relaxation of the assignment polytope is integral (Birkhoff): same optimum
    A_eq = np.zeros((2 * n, n * n))
    for i in range(n):
        A_eq[i, i * n:(i + 1) * n] = 1
        A_eq[n + i, i::n] = 1
    res = scipy_opt.linprog(C.ravel(), A_eq=A_eq, b_eq=np.ones(2 * n), bounds=(0, 1), method="highs")
    assert res.success and abs(res.fun - total) < 1e-6


def test_hungarian_ties_pick_identity_on_equal_costs():
    assert hungarian([[1.0, 1.0], [1.0, 1.0]])[0] == [0, 1]
    assert hungarian([[2.0, 2.0, 2.0], [2.0, 2.0, 2.0], [2.0, 2.0, 2.0]])[0] == [0, 1, 2]


# ----------------------------------------------------------------------------- shortest paths
def _point_robot_visibility_shortest(ws, obstacles, s, t):
    """Classic point-robot visibility graph on polygon vertices (independent implementation)."""
    verts = [s, t]
    for o in obstacles:
        verts.extend(o)
    polys = [ws] + obstacles

    def visible(a, b):
        for poly in polys:
            n = len(poly)
            for i in range(n):
                c, d = poly[i], poly[(i + 1) % n]
                if (a == c or a == d or b == c or b == d):
                    continue
                if segments_cross(a, b, c, d):
                    return False
        mx, my = 0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])
        if not point_in_polygon(mx, my, ws):
            return False
        for o in obstacles:
            if point_in_polygon(mx, my, o):
                return False
        return True

    n = len(verts)
    dist = [math.inf] * n
    dist[0] = 0.0
    heap = [(0.0, 0)]
    done = [False] * n
    while heap:
        d, u = heapq.heappop(heap)
        if done[u]:
            continue
        done[u] = True
        if u == 1:
            break
        for v in range(n):
            if v != u and not done[v] and visible(verts[u], verts[v]):
                nd = d + math.dist(verts[u], verts[v])
                if nd < dist[v]:
                    dist[v] = nd
                    heapq.heappush(heap, (nd, v))
    return dist[1]


@pytest.mark.parametrize("seed", range(12))
def test_shortest_path_vs_point_robot_visibility_graph(seed):
    """With a vanishing radius our free space is the classic one; lengths must agree."""
    inst = scenarios.random_instance(seed, m=3, r=0.03, n_obs=5)
    tiny = 1e-5
    fs = FreeSpace(inst.workspace, inst.obstacles, tiny, 10.0)
    vg = VisibilityGraph(fs)
    for s, t in zip(inst.starts, inst.goals):
        su = vg.add_point(s[0], s[1], "start", 0)
        tu = vg.add_point(t[0], t[1], "goal", 0)
        ours = vg.shortest_paths(su, [tu])[tu][0]
        ref = _point_robot_visibility_shortest(inst.workspace, inst.obstacles, s, t)
        assert abs(ours - ref) < 1e-4, (ours, ref)
        vg.remove_node(su)
        vg.remove_node(tu)


def _unpruned_shortest(fs, s, t):
    """Dijkstra over ALL valid node pairs using only segment_free (no tangent pruning)."""
    nodes = fs.nodes
    ids = [i for i, n in enumerate(nodes) if n.valid]
    pts = [(nodes[i].x, nodes[i].y) for i in ids] + [s, t]
    n = len(pts)
    S, T = n - 2, n - 1
    dist = [math.inf] * n
    dist[S] = 0.0
    heap = [(0.0, S)]
    done = [False] * n
    while heap:
        d, u = heapq.heappop(heap)
        if done[u]:
            continue
        done[u] = True
        if u == T:
            break
        for v in range(n):
            if v == u or done[v]:
                continue
            if fs.segment_free(pts[u][0], pts[u][1], pts[v][0], pts[v][1]):
                nd = d + seg_len(pts[u][0], pts[u][1], pts[v][0], pts[v][1])
                if nd < dist[v]:
                    dist[v] = nd
                    heapq.heappush(heap, (nd, v))
    return dist[T]


@pytest.mark.parametrize("seed", range(8))
def test_tangent_pruning_loses_nothing(seed):
    inst = scenarios.random_instance(100 + seed, m=2, r=0.06, n_obs=3)
    fs = FreeSpace(inst.workspace, inst.obstacles, inst.radius, 20.0)
    # also a parked robot, to exercise disc obstacles
    fs.add_disc(inst.goals[1][0], inst.goals[1][1], 2 * inst.radius, 1)
    vg = VisibilityGraph(fs)
    s, t = inst.starts[0], inst.goals[0]
    su = vg.add_point(s[0], s[1], "start", 0)
    tu = vg.add_point(t[0], t[1], "goal", 0)
    ours = vg.shortest_paths(su, [tu])[tu][0]
    ref = _unpruned_shortest(fs, s, t)
    assert abs(ours - ref) < 1e-9, (ours, ref)


def _roadmap_upper_bound(inst, s, t, rng, n_samples=300):
    """Straight-segment roadmap validated with exact segment-polygon distances (true free space)."""
    r = inst.radius
    pts = [s, t]
    while len(pts) < n_samples:
        p = (rng.uniform(-1, 1), rng.uniform(-1, 1))
        if min(dist_segment_polygon(p[0], p[1], p[0], p[1], poly) for poly in [inst.workspace] + inst.obstacles) >= r \
                and point_in_polygon(p[0], p[1], inst.workspace) and not any(point_in_polygon(p[0], p[1], o) for o in inst.obstacles):
            pts.append(p)

    def free(a, b):
        for poly in [inst.workspace] + inst.obstacles:
            if dist_segment_polygon(a[0], a[1], b[0], b[1], poly) < r:
                return False
        return True

    n = len(pts)
    dist = [math.inf] * n
    dist[0] = 0.0
    heap = [(0.0, 0)]
    done = [False] * n
    while heap:
        d, u = heapq.heappop(heap)
        if done[u]:
            continue
        done[u] = True
        if u == 1:
            break
        for v in range(n):
            if v != u and not done[v] and free(pts[u], pts[v]):
                nd = d + math.dist(pts[u], pts[v])
                if nd < dist[v]:
                    dist[v] = nd
                    heapq.heappush(heap, (nd, v))
    return dist[1]


@pytest.mark.parametrize("seed", range(6))
def test_shortest_path_within_arc_factor_of_roadmap(seed):
    inst = scenarios.random_instance(200 + seed, m=2, r=0.06, n_obs=4)
    fs = FreeSpace(inst.workspace, inst.obstacles, inst.radius, 10.0)
    vg = VisibilityGraph(fs)
    s, t = inst.starts[0], inst.goals[0]
    su = vg.add_point(s[0], s[1], "start", 0)
    tu = vg.add_point(t[0], t[1], "goal", 0)
    ours = vg.shortest_paths(su, [tu])[tu][0]
    ref = _roadmap_upper_bound(inst, s, t, random.Random(seed))
    assert ours >= math.dist(s, t) - 1e-12
    # the roadmap is a valid path in the true free space, so it bounds the true optimum from above;
    # ours exceeds the true optimum by at most the circumscription factor on the curved parts.
    assert ours <= ref / math.cos(math.radians(5)) + 1e-9, (ours, ref)


# ----------------------------------------------------------------------------- the planner
@pytest.mark.parametrize("seed", range(25))
def test_random_instances_are_solved_validly(seed):
    rng = random.Random(seed)
    m = rng.randint(2, 8)
    inst = scenarios.random_instance(300 + seed, m=m, r=rng.choice([0.04, 0.06, 0.08]), n_obs=rng.randint(0, 5))
    assert check_instance(inst) == []
    sol = plan(inst)
    assert sol.feasible
    assert check_solution(inst, sol) == []
    assert sequential_collision_check(inst, sol) == []
    assert sol.cost <= sol.bound + 1e-9
    assert sol.stats["fallbacks"] == 0
    assert plan(inst, mode="paper").to_dict() == sol.to_dict()


def _lattice_instance(seed, m_side=4, r=0.05, angle=0.0):
    """Starts on one half of a rotated 4r lattice, goals on the other: provokes many 1-hop moves."""
    import math as _m
    pts = []
    spacing = 4.0 * r
    for i in range(m_side):
        for j in range(2 * m_side):
            x = (i - (m_side - 1) / 2.0) * spacing
            y = (j - (2 * m_side - 1) / 2.0) * spacing
            pts.append((x * _m.cos(angle) - y * _m.sin(angle) + 0.03 * r * seed, x * _m.sin(angle) + y * _m.cos(angle)))
    half = len(pts) // 2
    return scenarios.Instance(scenarios.BOX, [], r, pts[:half], pts[half:], "lattice-%d" % seed)


@pytest.mark.parametrize("seed", range(6))
def test_lattice_instances_exercise_one_hop_moves(seed):
    inst = _lattice_instance(seed, angle=0.37 * seed)
    assert check_instance(inst) == []
    sol = plan(inst)
    assert sol.feasible and sol.stats["fallbacks"] == 0
    assert check_solution(inst, sol) == []
    assert sequential_collision_check(inst, sol) == []
    assert sol.cost <= sol.bound + 1e-9
    assert sol.stats["one_hop"] >= 1, "this family is meant to exercise the 1-hop branch"
    assert plan(inst, mode="paper").to_dict() == sol.to_dict()


@pytest.mark.parametrize("seed", range(5))
def test_incremental_paths_equal_from_scratch(seed):
    """Every (start, goal) length the planner sees each iteration must equal a fresh computation.

    The planner records the full cost matrix per iteration in `cost_matrices`; a stale path
    cache (one that keeps a path through a newly parked robot) would show up here.
    """
    inst = scenarios.random_instance(400 + seed, m=5, r=0.06, n_obs=3)
    sol = plan(inst)
    assert sol.feasible
    filled = []
    for it, (active_s, active_t, matrix) in enumerate(sol.cost_matrices):
        fs = FreeSpace(inst.workspace, inst.obstacles, inst.radius, 10.0)
        for j in filled:
            fs.add_disc(inst.goals[j][0], inst.goals[j][1], 2 * inst.radius, j)
        vg = VisibilityGraph(fs)
        sn = {i: vg.add_point(inst.starts[i][0], inst.starts[i][1], "start", i) for i in active_s}
        tn = {j: vg.add_point(inst.goals[j][0], inst.goals[j][1], "goal", j) for j in active_t}
        for a, i in enumerate(active_s):
            for b, j in enumerate(active_t):
                fresh = vg.shortest_paths(sn[i], [tn[j]])[tn[j]][0]
                assert abs(fresh - matrix[a][b]) < 1e-9, (it, i, j)
        mv = sol.moves[it]
        filled.append(mv.goal)


def test_dijkstra_breaks_ties_by_lowest_node_index():
    """Two equal-length routes: the predecessor chain must go through the lower node index."""
    fs = FreeSpace(scenarios.BOX, [], 0.05, 10.0)
    vg = VisibilityGraph(fs)
    a = vg.add_point(-0.5, 0.0, "start", 0)
    b = vg.add_point(0.0, 0.3, "goal", 0)      # two symmetric midpoints, b has the lower index
    c = vg.add_point(0.0, -0.3, "goal", 1)
    d = vg.add_point(0.5, 0.0, "goal", 2)
    for u in (a, b, c, d):
        vg.adj[u] = []
    L = seg_len(-0.5, 0.0, 0.0, 0.3)
    vg.adj[a] = [(b, L), (c, L)]
    vg.adj[b] = [(a, L), (d, L)]
    vg.adj[c] = [(a, L), (d, L)]
    vg.adj[d] = [(b, L), (c, L)]
    length, ids = vg.shortest_paths(a, [d])[d]
    assert abs(length - 2 * L) < 1e-15
    assert ids == [a, b, d]


def test_infeasible_instance_is_reported():
    # a wall splits the box; one start on the left, its goal on the right
    wall = [(-0.02, -1.0), (0.02, -1.0), (0.02, 1.0), (-0.02, 1.0)]
    inst = scenarios.Instance(scenarios.BOX, [wall], 0.05, [(-0.5, 0.0)], [(0.5, 0.0)])
    sol = plan(inst)
    assert not sol.feasible
    assert check_solution(inst, sol) == ["solution reports infeasible"]
