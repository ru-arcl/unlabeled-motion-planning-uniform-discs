"""Regression tests against the worked examples and numbers of the RSS 2015 paper."""
import math

import pytest

from unlabeled_discs import plan, scenarios, check_instance, check_solution
from unlabeled_discs.geometry import polyline_length


def test_fig3_one_hop_and_switch_path():
    inst = scenarios.fig3()
    assert check_instance(inst) == []
    sol = plan(inst)
    assert sol.feasible and check_solution(inst, sol) == []
    first, second = sol.moves
    # gamma_k = s_k -> t_k (length 10) is blocked by s_i; t_k is standalone and chosen first
    assert first.kind == "1-hop" and first.start == 1 and first.goal == 0 and first.owner == 0
    # "within 2r" is dist < 2r - eps (eps = 1e-9 x scene size), so x sits eps inside the tangency
    x = (5 + math.sqrt(4 - 1.9 ** 2), 0.0)
    assert abs(first.hop[0] - x[0]) < 1e-6 and abs(first.hop[1]) < 1e-12
    assert abs(first.length - (2 + 10 - x[0])) < 1e-6
    assert second.kind == "0-hop" and second.start == 0 and second.goal == 1
    # Corollary 10: |H| + |switch path| = |gamma_i| + |gamma_k| + 4r
    gamma_i = math.dist(inst.starts[1], inst.goals[1])
    gamma_k = 10.0
    switch = polyline_length([inst.starts[0], x, inst.starts[1], inst.goals[1]])
    assert abs(first.length + switch - (gamma_i + gamma_k + 4 * inst.radius)) < 1e-6
    assert abs(sol.lower_bound - (gamma_i + gamma_k)) < 1e-12
    # Theorem 12
    assert sol.cost <= sol.lower_bound + 4 * inst.radius * inst.m


def test_grid_lower_bound_matches_table_1():
    inst = scenarios.grid()
    assert inst.m == 40 and check_instance(inst) == []
    sol = plan(inst)
    assert sol.feasible
    assert abs(sol.lower_bound - 36.3395) < 5e-4          # Table I reports 36.33
    assert sol.cost <= 37.16 + 1e-9                          # we do no worse than the reported 37.16
    assert abs(sol.cost - 36.807096796406) < 1e-6            # our own result, pinned against regressions
    assert sol.cost <= sol.bound
    assert check_solution(inst, sol) == []
    assert len(sol.moves) == 40                              # Table I says 25 + 1 (see PAPER_ERRATA E1)


@pytest.mark.parametrize("name", ["cross", "maze", "triangles"])
def test_other_scenarios_are_valid(name):
    inst = scenarios.by_name(name)
    assert check_instance(inst) == []
    sol = plan(inst)
    assert sol.feasible
    assert check_solution(inst, sol) == []
    assert sol.cost <= sol.bound
    assert sol.stats["zero_hop"] + sol.stats["one_hop"] == inst.m
    assert sol.stats["fallbacks"] == 0


def test_cross_is_close_to_table_1():
    sol = plan(scenarios.cross())
    # reconstructed from the figure, so only loosely comparable to 12.11 / 12.4
    assert abs(sol.lower_bound - 12.11) < 0.3
    assert abs(sol.cost - 12.4) < 0.4


@pytest.mark.parametrize("name", ["fig3", "cross", "grid", "maze"])
def test_paper_mode_equals_corrected_mode(name):
    # The literal Definition 6 (search over all of S) can only differ when gamma_k re-enters
    # B_2r(s_k), which a shortest path never does (PAPER_ERRATA.md E3); so this must hold.
    inst = scenarios.by_name(name)
    a = plan(inst, mode="corrected").to_dict()
    b = plan(inst, mode="paper").to_dict()
    assert a == b


def test_bound_is_none_when_infeasible():
    wall = [(-0.02, -1.0), (0.02, -1.0), (0.02, 1.0), (-0.02, 1.0)]
    inst = scenarios.Instance(scenarios.BOX, [wall], 0.05, [(-0.5, 0.0)], [(0.5, 0.0)])
    sol = plan(inst)
    assert not sol.feasible and sol.lower_bound is None and sol.bound is None


def test_non_finite_input_is_rejected():
    inst = scenarios.Instance(scenarios.BOX, [], 0.05, [(float("nan"), 0.0)], [(0.5, 0.0)])
    with pytest.raises(ValueError):
        plan(inst)
