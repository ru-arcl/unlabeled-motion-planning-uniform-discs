"""The greedy parallel schedule must be collision-free, monotone and never slower than sequential."""
import random

import pytest

from unlabeled_discs import plan, scenarios, parallel_schedule, check_parallel_schedule
from unlabeled_discs.schedule import move_position


@pytest.mark.parametrize("name", ["fig3", "cross", "grid", "triangles"])
def test_paper_scenarios_schedule_is_valid(name):
    inst = scenarios.by_name(name)
    sol = plan(inst)
    starts = parallel_schedule(inst, sol)
    assert len(starts) == len(sol.moves)
    assert all(b >= a for a, b in zip(starts, starts[1:]))
    assert check_parallel_schedule(inst, sol, starts) == []
    makespan = max(starts[k] + sol.moves[k].length for k in range(len(starts)))
    assert makespan <= sol.cost + 1e-9                      # never slower than one robot at a time
    if name != "fig3":
        assert makespan < 0.5 * sol.cost                     # and clearly faster on the real scenes


@pytest.mark.parametrize("seed", range(12))
def test_random_schedules_are_valid(seed):
    rng = random.Random(seed)
    inst = scenarios.random_instance(700 + seed, m=rng.randint(2, 9), r=rng.choice([0.04, 0.06]), n_obs=rng.randint(0, 5))
    sol = plan(inst)
    starts = parallel_schedule(inst, sol)
    assert check_parallel_schedule(inst, sol, starts) == []


def test_move_position_endpoints():
    inst = scenarios.fig3()
    sol = plan(inst)
    mv = sol.moves[1]
    assert move_position(mv, 3.0, 2.0) == mv.path[0]
    assert move_position(mv, 3.0, 3.0 + mv.length + 1.0) == mv.path[-1]
    mid = move_position(mv, 3.0, 3.0 + 0.5 * mv.length)
    assert abs(mid[0] - 0.5 * (mv.path[0][0] + mv.path[-1][0])) < 1e-12


def test_schedule_catches_a_bad_schedule():
    # On the cross map all robots can even start at t = 0; on the grid a short move parks on a
    # goal that a longer, earlier-ordered path still has to cross, so start times matter there.
    cross = scenarios.cross()
    sol = plan(cross)
    assert check_parallel_schedule(cross, sol, [0.0] * len(sol.moves)) == []
    starts = parallel_schedule(cross, sol)                 # sampled margins may delay a move slightly
    assert max(starts) < 0.2 and starts.count(0.0) >= len(starts) // 2
    grid = scenarios.grid()
    sol = plan(grid)
    assert check_parallel_schedule(grid, sol, [0.0] * len(sol.moves)) != []
    assert check_parallel_schedule(grid, sol, [0.0]) == ["schedule length mismatch"]
