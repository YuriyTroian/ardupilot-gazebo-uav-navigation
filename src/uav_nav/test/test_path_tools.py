
import numpy as np
import pytest

from uav_nav.core.grid import PlanningGrid
from uav_nav.core.path_tools import (
    bresenham, count_turns, line_of_sight, path_length, polyline_blocked,
    remove_collinear, smooth_path)
from uav_nav.core.planners import AStarPlanner


def make_grid(blocked_cells=(), size=20):
    blocked = np.zeros((size, size), dtype=bool)
    for col, row in blocked_cells:
        blocked[row, col] = True
    return PlanningGrid(1.0, 0.0, 0.0, blocked)


def test_bresenham_includes_both_ends_and_is_connected():
    cells = bresenham((0, 0), (5, 2))
    assert cells[0] == (0, 0) and cells[-1] == (5, 2)
    assert all(max(abs(a[0] - b[0]), abs(a[1] - b[1])) == 1
               for a, b in zip(cells, cells[1:]))


def test_bresenham_single_cell():
    assert bresenham((2, 2), (2, 2)) == [(2, 2)]


def test_line_of_sight_free_and_blocked():
    grid = make_grid([(5, 5)])
    assert line_of_sight(grid, (0, 0), (10, 0))
    assert not line_of_sight(grid, (0, 5), (10, 5))


def test_line_of_sight_rejects_corner_cut():
    grid = make_grid([(1, 0), (0, 1)])
    assert not line_of_sight(grid, (0, 0), (1, 1))


def test_line_of_sight_rejects_out_of_bounds():
    assert not line_of_sight(make_grid(), (0, 0), (30, 0))


def test_remove_collinear_keeps_only_corners():
    cells = [(0, 0), (1, 0), (2, 0), (3, 0), (3, 1), (3, 2)]
    assert remove_collinear(cells) == [(0, 0), (3, 0), (3, 2)]


def test_remove_collinear_short_inputs_unchanged():
    assert remove_collinear([(0, 0), (1, 1)]) == [(0, 0), (1, 1)]
    assert remove_collinear([]) == []


def staircase():
    cells = [(0, 0)]
    for i in range(6):
        cells += [(i + 1, i), (i + 1, i + 1)]
    return cells


def test_smoothing_off_only_removes_collinear():
    grid = make_grid()
    assert smooth_path(grid, staircase(), "off") == remove_collinear(staircase())


def test_smoothing_converged_collapses_staircase_on_free_map():
    grid = make_grid()
    result = smooth_path(grid, staircase(), "until_converged")
    assert result[0] == (0, 0) and result[-1] == (6, 6)
    assert len(result) == 2


def test_one_iteration_not_longer_than_off_and_not_shorter_than_converged():
    grid = make_grid()
    off = smooth_path(grid, staircase(), "off")
    one = smooth_path(grid, staircase(), "one_iteration")
    full = smooth_path(grid, staircase(), "until_converged")
    assert len(full) <= len(one) <= len(off)


def test_smoothing_never_crosses_obstacles():
    wall = [(5, r) for r in range(0, 12)]
    grid = make_grid(wall)
    raw = AStarPlanner().plan(grid, (0, 5), (10, 5)).path
    smoothed = smooth_path(grid, raw, "until_converged")
    for a, b in zip(smoothed, smoothed[1:]):
        assert line_of_sight(grid, a, b)
    assert smoothed[0] == raw[0] and smoothed[-1] == raw[-1]


def test_smoothing_does_not_lengthen_path():
    wall = [(5, r) for r in range(0, 12)]
    grid = make_grid(wall)
    raw = AStarPlanner().plan(grid, (0, 5), (10, 5)).path
    smoothed = smooth_path(grid, raw, "until_converged")
    assert path_length(smoothed) <= path_length(raw) + 1e-9


def test_unknown_smoothing_mode_rejected():
    with pytest.raises(ValueError):
        smooth_path(make_grid(), [(0, 0), (1, 1), (2, 2)], "fancy")


def test_path_length():
    assert path_length([(0, 0), (3, 4), (3, 10)]) == pytest.approx(11.0)
    assert path_length([(1, 1)]) == 0


def test_count_turns():
    assert count_turns([(0, 0), (1, 0), (2, 0)]) == 0
    assert count_turns([(0, 0), (1, 0), (1, 1), (2, 1)]) == 2
    assert count_turns([(0, 0)]) == 0


def test_polyline_blocked_detects_new_obstacle():
    grid = make_grid()
    points = [(1.5, 1.5), (10.5, 1.5)]
    assert not polyline_blocked(grid, points)
    assert polyline_blocked(make_grid([(6, 1)]), points)


def test_polyline_outside_map_is_blocked():
    assert polyline_blocked(make_grid(), [(1.5, 1.5), (50.0, 1.5)])


def test_polyline_single_point():
    assert not polyline_blocked(make_grid(), [(1.5, 1.5)])
    assert polyline_blocked(make_grid([(1, 1)]), [(1.5, 1.5)])
