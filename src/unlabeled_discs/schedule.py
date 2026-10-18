"""Departure times that run the plan with all robots moving at once.

The algorithm produces the moves in an order; every path keeps 2r away from every robot that
is not moving, so the moves run concurrently: move k starts
at the earliest time (not before move k-1 starts) such that (a) while it travels, its robot
never comes within 2r of an earlier robot that is still in motion, and (b) once it is parked,
no earlier robot still in motion comes within 2r of it (an earlier move may legitimately pass
through a goal that was still empty in the sequential order). Robots waiting at their starts
and robots parked by earlier moves need no check: the plan keeps every path 2r away from them.
Positions are sampled every `dt` with a margin of 2 dt for two movers and dt for one mover (unit
speed), so the schedule is collision-free in continuous time as well.
"""
import math

__all__ = ["parallel_schedule", "move_position", "check_parallel_schedule"]


def _cumulative(path):
    cum = [0.0]
    for i in range(len(path) - 1):
        dx = path[i + 1][0] - path[i][0]
        dy = path[i + 1][1] - path[i][1]
        cum.append(cum[-1] + math.sqrt(dx * dx + dy * dy))
    return cum


def _point_along(path, cum, d):
    if d <= 0.0:
        return path[0]
    if d >= cum[-1]:
        return path[-1]
    i = 0
    while i < len(cum) - 2 and cum[i + 1] < d:
        i += 1
    seg = cum[i + 1] - cum[i]
    u = (d - cum[i]) / seg if seg > 0.0 else 0.0
    return (path[i][0] + u * (path[i + 1][0] - path[i][0]), path[i][1] + u * (path[i + 1][1] - path[i][1]))


def move_position(move, start_time, t, cum=None):
    """Position of the robot of `move` at time t (unit speed, starting at start_time)."""
    if cum is None:
        cum = _cumulative(move.path)
    return _point_along(move.path, cum, t - start_time)


def parallel_schedule(instance, solution, dt=None):
    """Start times for the moves of `solution` (one per move, non-decreasing)."""
    if not solution.feasible:
        return []
    r = instance.radius
    if dt is None:
        dt = r / 4.0
    need_moving = 2.0 * r + 2.0 * dt
    need_moving2 = need_moving * need_moving
    need_parked = 2.0 * r + dt
    need_parked2 = need_parked * need_parked
    moves = solution.moves
    cums = [_cumulative(mv.path) for mv in moves]
    starts = []
    prev = 0.0
    for k, mv in enumerate(moves):
        L = cums[k][-1]
        n = int(math.ceil(L / dt))
        gx, gy = mv.path[-1]
        t0 = prev
        while True:
            ok = True
            # (a) in motion against earlier movers
            for s in range(n + 1):
                d = s * dt
                if d > L:
                    d = L
                t = t0 + d
                px, py = _point_along(mv.path, cums[k], d)
                for i in range(k):
                    if t <= starts[i] or t >= starts[i] + cums[i][-1]:
                        continue  # waiting or parked: cleared by the plan itself
                    qx, qy = _point_along(moves[i].path, cums[i], t - starts[i])
                    ex = px - qx
                    ey = py - qy
                    if ex * ex + ey * ey < need_moving2:
                        ok = False
                        break
                if not ok:
                    break
            # (b) parked at the goal against earlier movers that are still travelling
            if ok:
                t_park = t0 + L
                for i in range(k):
                    fin = starts[i] + cums[i][-1]
                    if fin <= t_park:
                        continue
                    m = int(math.ceil((fin - t_park) / dt))
                    for s in range(m + 1):
                        t = t_park + s * dt
                        if t > fin:
                            t = fin
                        qx, qy = _point_along(moves[i].path, cums[i], t - starts[i])
                        ex = gx - qx
                        ey = gy - qy
                        if ex * ex + ey * ey < need_parked2:
                            ok = False
                            break
                    if not ok:
                        break
            if ok:
                break
            t0 = t0 + dt
        starts.append(t0)
        prev = t0
    return starts


def check_parallel_schedule(instance, solution, starts, samples_per_r=20, tol=1e-9):
    """Independent fine-grained check: every pair of robots stays >= 2r apart at all times."""
    r = instance.radius
    moves = solution.moves
    cums = [_cumulative(mv.path) for mv in moves]
    problems = []
    if len(starts) != len(moves):
        return ["schedule length mismatch"]
    for k in range(1, len(starts)):
        if starts[k] < starts[k - 1]:
            problems.append("start times not monotone at move %d" % k)
    horizon = max(starts[k] + cums[k][-1] for k in range(len(moves))) if moves else 0.0
    step = r / samples_per_r
    nsteps = int(math.ceil(horizon / step)) + 1
    for s in range(nsteps):
        t = min(horizon, s * step)
        pos = [_point_along(mv.path, cums[k], t - starts[k]) for k, mv in enumerate(moves)]
        for a in range(len(pos)):
            for b in range(a + 1, len(pos)):
                ex = pos[a][0] - pos[b][0]
                ey = pos[a][1] - pos[b][1]
                if ex * ex + ey * ey < (2.0 * r - tol) ** 2:
                    problems.append("robots of moves %d and %d collide at t=%.4f" % (a, b, t))
                    if len(problems) > 20:
                        return problems
    return problems
