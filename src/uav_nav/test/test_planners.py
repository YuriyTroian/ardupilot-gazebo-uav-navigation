import math

import numpy as np
import pytest

from uav_nav.core.grid import PlanningGrid
from uav_nav.core.heuristics import diagonal, euclidean, get_heuristic, manhattan, zero
from uav_nav.core.planners import (
    PLANNERS, AStarPlanner, DijkstraPlanner, GridPlanner, create_planner,
    create_planner_from_variant, register_planner)


def empty_grid(size=12):
    return PlanningGrid(1.0, 0.0, 0.0, np.zeros((size, size), dtype=bool))


def grid_with(blocked_cells, size=12):
    blocked = np.zeros((size, size), dtype=bool)
    for col, row in blocked_cells:
        blocked[row, col] = True
    return PlanningGrid(1.0, 0.0, 0.0, blocked)


# ---- евристики -------------------------------------------------------------
def test_heuristic_values():
    assert manhattan(3, -4) == 7
    assert euclidean(3, 4) == 5
    assert zero(5, 5) == 0
    assert diagonal(3, 3) == pytest.approx(3 * math.sqrt(2))
    assert diagonal(5, 2) == pytest.approx(3 + 2 * math.sqrt(2))


def test_unknown_heuristic_rejected():
    with pytest.raises(ValueError):
        get_heuristic("magic")


# ---- A* на відкритій сітці ---------------------------------------------------
def test_astar_diagonal_straight_line_cost():
    result = AStarPlanner(8, "diagonal", 1.0).plan(empty_grid(), (0, 0), (5, 0))
    assert result.found and result.cost == pytest.approx(5.0)
    assert result.hv_moves == 5 and result.diag_moves == 0


def test_astar_diagonal_uses_diagonals():
    result = AStarPlanner(8, "diagonal", 1.0).plan(empty_grid(), (0, 0), (4, 4))
    assert result.cost == pytest.approx(4 * math.sqrt(2))
    assert result.diag_moves == 4 and result.hv_moves == 0


def test_astar_four_neighbors_has_no_diagonals():
    result = AStarPlanner(4, "manhattan", 1.0).plan(empty_grid(), (0, 0), (4, 4))
    assert result.cost == pytest.approx(8.0)
    assert result.diag_moves == 0 and result.hv_moves == 8


def test_start_equals_goal_is_single_cell_path():
    result = AStarPlanner().plan(empty_grid(), (3, 3), (3, 3))
    assert result.found and result.path == [(3, 3)] and result.cost == 0


# ---- перешкоди ----------------------------------------------------------------
def test_astar_goes_around_wall():
    wall = [(5, r) for r in range(0, 10)]
    result = AStarPlanner().plan(grid_with(wall), (0, 5), (10, 5))
    assert result.found
    assert all(c not in wall for c in result.path)
    assert max(r for _, r in result.path) >= 10


def test_no_path_when_goal_enclosed():
    ring = [(c, r) for c in range(4, 7) for r in range(4, 7) if (c, r) != (5, 5)]
    result = AStarPlanner().plan(grid_with(ring), (0, 0), (5, 5))
    assert not result.found and result.path == []


def test_blocked_goal_or_start_returns_not_found():
    grid = grid_with([(3, 3)])
    assert not AStarPlanner().plan(grid, (0, 0), (3, 3)).found
    assert not AStarPlanner().plan(grid, (3, 3), (0, 0)).found


def test_diagonal_corner_cutting_forbidden():
    # діагональ (0,0)->(1,1) між зайнятими (1,0) та (0,1) заборонена
    grid = grid_with([(1, 0), (0, 1)], size=4)
    assert not AStarPlanner().plan(grid, (0, 0), (1, 1)).found


def test_diagonal_forbidden_with_single_blocked_side():
    grid = grid_with([(1, 0)], size=4)
    result = AStarPlanner().plan(grid, (0, 0), (1, 1))
    assert result.found and result.diag_moves == 0   # шлях через (0,1)


def test_unknown_penalty_makes_planner_avoid_cells():
    penalty = np.zeros((7, 7))
    penalty[3, :6] = 100.0
    grid = PlanningGrid(1.0, 0.0, 0.0, np.zeros((7, 7), dtype=bool), penalty)
    result = AStarPlanner(4, "manhattan").plan(grid, (0, 0), (0, 6))
    assert result.found and (6, 3) in result.path


# ---- порівняння алгоритмів --------------------------------------------------
def test_dijkstra_cost_equals_astar_cost():
    wall = [(5, r) for r in range(0, 9)]
    grid = grid_with(wall)
    a = AStarPlanner(8, "diagonal", 1.0).plan(grid, (0, 0), (10, 0))
    d = DijkstraPlanner().plan(grid, (0, 0), (10, 0))
    assert d.cost == pytest.approx(a.cost)
    assert d.expanded >= a.expanded


def test_weighted_astar_expands_not_more_and_not_cheaper():
    wall = [(5, r) for r in range(0, 9)]
    grid = grid_with(wall)
    a = AStarPlanner(8, "diagonal", 1.0).plan(grid, (0, 0), (10, 0))
    w = AStarPlanner(8, "diagonal", 1.5).plan(grid, (0, 0), (10, 0))
    assert w.expanded <= a.expanded
    assert w.cost >= a.cost - 1e-9


def test_path_is_continuous():
    result = AStarPlanner().plan(grid_with([(5, r) for r in range(9)]), (0, 0), (10, 0))
    for (x0, y0), (x1, y1) in zip(result.path, result.path[1:]):
        assert max(abs(x1 - x0), abs(y1 - y0)) == 1


def test_expanded_and_time_are_reported():
    result = AStarPlanner().plan(empty_grid(), (0, 0), (9, 9))
    assert result.expanded > 0 and result.time_ms >= 0


# ---- реєстр і фабрика ---------------------------------------------------------
def test_variant_presets_match_table_10():
    a = create_planner_from_variant("A")
    assert (a.neighbors, a.heuristic_name, a.weight) == (4, "manhattan", 1.0)
    b = create_planner_from_variant("b")
    assert (b.neighbors, b.heuristic_name, b.weight) == (8, "diagonal", 1.0)
    c = create_planner_from_variant("C")
    assert (c.neighbors, c.weight) == (8, 1.5)
    assert isinstance(create_planner_from_variant("D"), DijkstraPlanner)


def test_unknown_variant_and_planner_rejected():
    with pytest.raises(ValueError):
        create_planner_from_variant("Z")
    with pytest.raises(ValueError):
        create_planner("nope")


def test_invalid_astar_options_rejected():
    with pytest.raises(ValueError):
        AStarPlanner(neighbors=6)
    with pytest.raises(ValueError):
        AStarPlanner(weight=-1)


def test_new_planner_can_be_registered_without_changing_clients():
    @register_planner("straight_line_test")
    class StraightPlanner(GridPlanner):
        def plan(self, grid, start, goal):
            from uav_nav.core.planners import PlanResult
            return PlanResult(True, [start, goal], 1.0, 0)

    try:
        planner = create_planner("straight_line_test")
        assert planner.plan(empty_grid(), (0, 0), (1, 1)).found
    finally:
        PLANNERS.pop("straight_line_test")
