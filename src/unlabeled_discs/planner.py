"""The near-optimal unlabeled disc planner of Solovey, Yu, Zamir and Halperin (RSS 2015)."""
import math

from .freespace import FreeSpace
from .visibility import VisibilityGraph
from .hungarian import hungarian, INF_COST
from .geometry import polyline_point_dist2, polyline_length, segment_disc_exit, seg_len

__all__ = ["Instance", "Move", "Solution", "plan"]


class Instance:
    """A planning instance. Polygons are lists of (x, y); the workspace is a simple polygon."""

    def __init__(self, workspace, obstacles, radius, starts, goals, name=""):
        self.workspace = [tuple(map(float, p)) for p in workspace]
        self.obstacles = [[tuple(map(float, p)) for p in o] for o in obstacles]
        self.radius = float(radius)
        self.starts = [tuple(map(float, p)) for p in starts]
        self.goals = [tuple(map(float, p)) for p in goals]
        self.name = name
        if len(self.starts) != len(self.goals):
            raise ValueError("need the same number of starts and goals")

    @property
    def m(self):
        return len(self.starts)

    def to_dict(self):
        return {
            "name": self.name,
            "radius": self.radius,
            "workspace": [list(p) for p in self.workspace],
            "obstacles": [[list(p) for p in o] for o in self.obstacles],
            "starts": [list(p) for p in self.starts],
            "goals": [list(p) for p in self.goals],
        }

    @classmethod
    def from_dict(cls, d):
        return cls(d["workspace"], d.get("obstacles", []), d["radius"], d["starts"], d["goals"], d.get("name", ""))


class Move:
    """One robot motion: from start index `start` to goal index `goal` along `path`.

    kind is "0-hop" or "1-hop". For a 1-hop move, `owner` is the start whose assigned path
    gamma_k was borrowed and `hop` is the point x where the hopping robot joins it.
    """

    def __init__(self, start, goal, path, kind, owner=None, hop=None, gamma=None):
        self.start = start
        self.goal = goal
        self.path = path
        self.kind = kind
        self.owner = owner
        self.hop = hop
        self.gamma = gamma
        self.length = polyline_length(path)

    def to_dict(self):
        return {
            "start": self.start, "goal": self.goal, "kind": self.kind,
            "owner": self.owner, "hop": list(self.hop) if self.hop is not None else None,
            "path": [list(p) for p in self.path], "length": self.length,
        }


class Solution:
    def __init__(self, instance, moves, feasible, lower_bound, stats, assignments, cost_matrices=None):
        self.instance = instance
        self.moves = moves
        self.feasible = feasible
        self.lower_bound = lower_bound
        self.stats = stats
        self.assignments = assignments   # per iteration: list of (start, goal, length)
        self.cost_matrices = cost_matrices or []   # per iteration: (active starts, active goals, matrix)

    @property
    def cost(self):
        total = 0.0
        for mv in self.moves:
            total = total + mv.length
        return total

    @property
    def bound(self):
        """The guaranteed upper bound OPT + 4 r m, with OPT replaced by its lower bound."""
        if self.lower_bound is None:
            return None
        return self.lower_bound + 4.0 * self.instance.radius * self.instance.m

    def to_dict(self):
        return {
            "feasible": self.feasible,
            "lower_bound": self.lower_bound,
            "cost": self.cost,
            "moves": [mv.to_dict() for mv in self.moves],
            "stats": self.stats,
        }


def plan(instance, arc_step_deg=10.0, mode="corrected", eps_rel=1e-9, on_iteration=None):
    """Run the algorithm. Returns a Solution.

    mode: "corrected" (default) or "paper" (literal Definition 6; see docs/DESIGN.md).
    on_iteration: optional callback(iteration, info) for live viewers.
    """
    if mode not in ("corrected", "paper"):
        raise ValueError("mode must be 'corrected' or 'paper'")
    r = instance.radius
    for p in instance.starts + instance.goals + [q for o in instance.obstacles for q in o] + instance.workspace:
        if not (math.isfinite(p[0]) and math.isfinite(p[1])):
            raise ValueError("coordinates must be finite")
    if not (math.isfinite(r) and r > 0.0):
        raise ValueError("radius must be a positive finite number")
    fs = FreeSpace(instance.workspace, instance.obstacles, r, arc_step_deg, eps_rel)
    vg = VisibilityGraph(fs)
    # "within 2r" is tested as dist < 2r - tol everywhere (standalone goals, blocking starts), so a
    # path exactly tangent to a robot counts as not interfering, as with the paper's open discs.
    R2 = 2.0 * r - fs.eps
    R2sq = R2 * R2
    m = instance.m
    snode = [vg.add_point(p[0], p[1], "start", i) for i, p in enumerate(instance.starts)]
    tnode = [vg.add_point(p[0], p[1], "goal", j) for j, p in enumerate(instance.goals)]
    active_s = list(range(m))
    active_t = list(range(m))
    moves = []
    assignments = []
    cost_matrices = []
    stats = {"zero_hop": 0, "one_hop": 0, "fallbacks": 0, "iterations": 0,
             "static_nodes": len(fs.nodes) - 2 * m}
    lower_bound = None

    for it in range(m):
        stats["iterations"] = it + 1
        # 1. all-pairs shortest paths and the optimal assignment
        n = len(active_s)
        cost = []
        paths = []
        for i in active_s:
            res = vg.shortest_paths(snode[i], [tnode[j] for j in active_t])
            row = []
            prow = []
            for j in active_t:
                length, ids = res[tnode[j]]
                if length == math.inf:
                    row.append(INF_COST)
                    prow.append(None)
                else:
                    row.append(length)
                    prow.append(ids)
            cost.append(row)
            paths.append(prow)
        cost_matrices.append((list(active_s), list(active_t), [list(row) for row in cost]))
        assign, total = hungarian(cost)
        if total >= INF_COST / 2.0:
            stats.update(vg.stats)
            return Solution(instance, moves, False, lower_bound, stats, assignments, cost_matrices)
        gamma = {}          # start index -> (goal index, coords)
        for a in range(n):
            i = active_s[a]
            j = active_t[assign[a]]
            gamma[i] = (j, vg.coords(paths[a][assign[a]]))
        assignments.append([(i, gamma[i][0], cost[a][assign[a]]) for a, i in enumerate(active_s)])
        if lower_bound is None:
            lower_bound = total

        # 2. standalone goal: lowest start index k whose goal is >= 2r from all other paths
        interference = []
        for i in active_s:
            tj = instance.goals[gamma[i][0]]
            count = 0
            for i2 in active_s:
                if i2 != i and polyline_point_dist2(gamma[i2][1], tj[0], tj[1]) < R2sq:
                    count += 1
            interference.append((count, i))
        k = None
        for count, i in interference:
            if count == 0:
                k = i
                break
        if k is None:
            # Theorem 4 says this cannot happen; keep going with the least-interfered goal.
            stats["fallbacks"] += 1
            k = min(interference)[1]
        goal_k, gamma_k = gamma[k]

        # 3. zero-hop or one-hop (Definitions 5 and 6)
        def farthest_blocked_point(candidates):
            far = None      # ((segment index, t), start index, point)
            for i in candidates:
                px, py = instance.starts[i]
                for sidx in range(len(gamma_k) - 1):
                    ax, ay = gamma_k[sidx]
                    bx, by = gamma_k[sidx + 1]
                    hit = segment_disc_exit(ax, ay, bx, by, px, py, R2)
                    if hit is None:
                        continue
                    t, _clipped = hit
                    key = (sidx, t)
                    if far is None or key > far[0]:
                        far = (key, i, (ax + t * (bx - ax), ay + t * (by - ay)))
            return far

        others = [i for i in active_s if i != k]
        far = farthest_blocked_point(others)
        if far is not None and mode == "paper":
            far = farthest_blocked_point(active_s)   # literal Definition 6: all of S
        if far is None:
            mv = Move(k, goal_k, list(gamma_k), "0-hop", gamma=list(gamma_k))
            moved = k
            stats["zero_hop"] += 1
        else:
            (sidx, t), i, x = far
            path = [instance.starts[i], x] + list(gamma_k[sidx + 1:])
            mv = Move(i, goal_k, path, "1-hop", owner=k, hop=x, gamma=list(gamma_k))
            moved = i
            stats["one_hop"] += 1
        moves.append(mv)
        if on_iteration is not None:
            on_iteration(it, {"gamma": gamma, "k": k, "move": mv, "active_s": list(active_s), "active_t": list(active_t)})

        # 4. retire the moved start and the goal; the parked robot becomes an obstacle
        active_s.remove(moved)
        active_t.remove(goal_k)
        vg.remove_node(snode[moved])
        vg.remove_node(tnode[goal_k])
        gx, gy = instance.goals[goal_k]
        vg.add_disc(gx, gy, 2.0 * r, goal_k)

    stats.update(vg.stats)
    return Solution(instance, moves, True, lower_bound, stats, assignments, cost_matrices)
