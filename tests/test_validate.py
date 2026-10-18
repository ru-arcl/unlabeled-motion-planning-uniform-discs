from unlabeled_discs import scenarios, plan, check_instance, check_solution
from unlabeled_discs.planner import Instance, Move, Solution


def test_check_instance_flags_violations():
    inst = Instance(scenarios.BOX, [[(0, 0), (0.2, 0), (0.2, 0.2), (0, 0.2)]], 0.1,
                    [(-0.5, -0.5), (-0.5, -0.2)], [(0.5, 0.5), (0.35, 0.1)])
    v = check_instance(inst)
    assert any("separation" in x for x in v)          # starts 0.3 apart < 0.4
    assert any("clearance" in x for x in v)           # goal 1 is 0.15 from the obstacle < 0.2236


def test_check_solution_catches_collisions_and_unfilled_goals():
    inst = scenarios.fig3()
    good = plan(inst)
    assert check_solution(inst, good) == []
    # straight path for robot 0 through the robot parked at s_i
    bad = Solution(inst, [Move(0, 0, [inst.starts[0], inst.goals[0]], "0-hop"), good.moves[0]], True,
                   good.lower_bound, {}, [])
    probs = check_solution(inst, bad)
    assert any("robot clearance" in p for p in probs)
    assert any("already" in p or "not all" in p for p in probs)
    # path through an obstacle
    wall = [(4.0, -3.0), (6.0, -3.0), (6.0, 3.0), (4.0, 3.0)]
    inst2 = Instance(inst.workspace, [wall], 1.0, [(0.0, 0.0)], [(10.0, 0.0)])
    bad2 = Solution(inst2, [Move(0, 0, [(0.0, 0.0), (10.0, 0.0)], "0-hop")], True, 10.0, {}, [])
    assert any("obstacle clearance" in p for p in check_solution(inst2, bad2))


def test_check_instance_rejects_self_intersecting_polygons():
    bowtie = [(0.0, 0.0), (0.3, 0.3), (0.3, 0.0), (0.0, 0.3)]
    inst = Instance(scenarios.BOX, [bowtie], 0.05, [(-0.7, -0.7)], [(0.7, 0.7)])
    assert any("not a simple polygon" in v for v in check_instance(inst))
    assert check_instance(Instance(scenarios.BOX, [[(0.0, 0.0), (0.3, 0.0), (0.3, 0.3), (0.0, 0.3)]], 0.05, [(-0.7, -0.7)], [(0.7, 0.7)])) == []
