"""Known limitation of the visibility graph, pinned so that a change is noticed.

See docs/notes/LIMITATIONS.md. Obstacle pieces are exact (discs and sectors), so passages with
any positive slack are open. A passage of exactly zero slack, two grown obstacles touching at a
single point, can only be crossed along the common tangent; a path that has to *bend* at the
contact point needs a graph node there, which the circumscribed-polygon node set lacks.
"""
import math

import pytest

from unlabeled_discs import plan, scenarios, check_instance, check_solution


def corridor(rot_deg, slack=0.003):
    """r = 1. Robot A parks at (0, 0) first; robot B then passes it under the top wall, where the
    slack is `slack` (wall at 3 + slack, so B's centre can be at 2 + slack from the parked robot).
    A block below closes the other side; wide corridor ends keep every clearance >= sqrt(5) r.
    """
    h = 3.0 + slack
    ws = [(-30.0, -10.0), (30.0, -10.0), (30.0, 10.0), (8.0, 10.0), (8.0, h), (-8.0, h), (-8.0, 10.0), (-30.0, 10.0)]
    block = [(-8.0, -10.0), (8.0, -10.0), (8.0, -2.3), (-8.0, -2.3)]
    starts = [(-10.0, 0.0), (-20.0, 2.0 + slack)]
    goals = [(0.0, 0.0), (20.0, 2.0 + slack)]
    c, s = math.cos(math.radians(rot_deg)), math.sin(math.radians(rot_deg))
    rot = lambda p: (p[0] * c - p[1] * s, p[0] * s + p[1] * c)
    return scenarios.Instance([rot(p) for p in ws], [[rot(p) for p in block]], 1.0, [rot(p) for p in starts], [rot(p) for p in goals])


@pytest.mark.parametrize("rot", [0.0, 5.0, 17.0, 45.0])
@pytest.mark.parametrize("slack", [0.003, 1e-6])
def test_thin_passages_stay_open_at_any_orientation(rot, slack):
    inst = corridor(rot, slack)
    assert check_instance(inst) == []
    sol = plan(inst)
    assert sol.feasible and sol.moves[0].goal == 0 and sol.moves[0].kind == "0-hop"
    assert check_solution(inst, sol) == []
    assert abs(sol.cost - sol.lower_bound) < 1e-9          # B's path is straight along the wall


def touching_corners(goal):
    """r = 1. Two squares whose nearest corners are exactly 2r apart: the grown obstacles touch
    at the midpoint m. The only way from the top-left region to the bottom-right one is through m,
    along the common tangent (the anti-diagonal direction).
    """
    a = math.sqrt(2.0)
    ws = [(-10.0, -10.0), (10.0, -10.0), (10.0, 10.0), (-10.0, 10.0)]
    sqA = [(-10.0, -10.0), (0.0, -10.0), (0.0, 0.0), (-10.0, 0.0)]
    sqB = [(a, a), (10.0, a), (10.0, 10.0), (a, 10.0)]
    m = (a / 2.0, a / 2.0)
    start = (m[0] - 6.0 / a, m[1] + 6.0 / a)
    return scenarios.Instance(ws, [sqA, sqB], 1.0, [start], [goal])


def test_zero_slack_gap_is_crossed_only_along_the_tangent():
    a = math.sqrt(2.0)
    m = (a / 2.0, a / 2.0)
    straight = touching_corners((m[0] + 6.0 / a, m[1] - 6.0 / a))     # goal on the tangent line
    assert check_instance(straight) == []
    sol = plan(straight)
    assert sol.feasible and check_solution(straight, sol) == []
    assert abs(sol.cost - 12.0) < 1e-9
    bend = touching_corners((6.0, -2.0))                               # path would have to bend at m
    assert check_instance(bend) == []
    assert not plan(bend).feasible          # documented limitation (LIMITATIONS.md L1)
