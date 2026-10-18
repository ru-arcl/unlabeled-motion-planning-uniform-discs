"""Kuhn-Munkres (Hungarian) assignment, O(n^3), deterministic."""
import math

__all__ = ["hungarian", "INF_COST"]

INF_COST = 1e18


def hungarian(cost):
    """Minimum-cost perfect assignment of a square matrix (list of lists).

    Returns (assignment, total) with assignment[i] = column assigned to row i.
    Unreachable pairs should be given INF_COST; `total` then exceeds INF_COST / 2.
    """
    n = len(cost)
    if n == 0:
        return [], 0.0
    INF = math.inf
    u = [0.0] * (n + 1)
    v = [0.0] * (n + 1)
    p = [0] * (n + 1)      # p[j] = row matched to column j (1-based), 0 if none
    way = [0] * (n + 1)
    for i in range(1, n + 1):
        p[0] = i
        j0 = 0
        minv = [INF] * (n + 1)
        used = [False] * (n + 1)
        while True:
            used[j0] = True
            i0 = p[j0]
            delta = INF
            j1 = 0
            row = cost[i0 - 1]
            for j in range(1, n + 1):
                if not used[j]:
                    cur = row[j - 1] - u[i0] - v[j]
                    if cur < minv[j]:
                        minv[j] = cur
                        way[j] = j0
                    if minv[j] < delta:
                        delta = minv[j]
                        j1 = j
            for j in range(n + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while True:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
            if j0 == 0:
                break
    assignment = [0] * n
    for j in range(1, n + 1):
        if p[j] != 0:
            assignment[p[j] - 1] = j - 1
    total = 0.0
    for i in range(n):
        total = total + cost[i][assignment[i]]
    return assignment, total
