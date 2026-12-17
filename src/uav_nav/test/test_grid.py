import numpy as np
import pytest

from uav_nav.core.grid import GridMap, PlanningGrid, inflate_mask


def make_map(rows=10, cols=10, res=0.5, ox=-2.0, oy=-1.0):
    return GridMap(res, ox, oy, np.zeros((rows, cols), dtype=np.int8))


def test_world_to_cell_uses_floor_and_origin():
    grid = make_map()
    assert grid.world_to_cell(-2.0, -1.0) == (0, 0)
    assert grid.world_to_cell(-1.51, -0.51) == (0, 0)
    assert grid.world_to_cell(-1.5, -0.5) == (1, 1)
    assert grid.world_to_cell(1.0, 2.0) == (6, 6)


def test_negative_coordinates_below_origin_give_negative_cells():
    grid = make_map()
    assert grid.world_to_cell(-2.1, -1.1) == (-1, -1)
    assert not grid.in_bounds(-1, -1)


def test_cell_center_roundtrip():
    grid = make_map()
    x, y = grid.cell_to_world(3, 4)
    assert (x, y) == pytest.approx((-2.0 + 3.5 * 0.5, -1.0 + 4.5 * 0.5))
    assert grid.world_to_cell(x, y) == (3, 4)


def test_from_flat_matches_row_major_layout():
    flat = list(range(6))
    grid = GridMap.from_flat(3, 2, 1.0, 0.0, 0.0, flat)
    assert grid.data[0, 2] == 2 and grid.data[1, 0] == 3


def test_from_flat_rejects_wrong_size():
    with pytest.raises(ValueError):
        GridMap.from_flat(3, 3, 1.0, 0.0, 0.0, [0, 0, 0])


def test_invalid_resolution_rejected():
    with pytest.raises(ValueError):
        GridMap(0.0, 0, 0, np.zeros((2, 2)))


def test_inflate_zero_radius_returns_copy():
    mask = np.zeros((5, 5), dtype=bool)
    mask[2, 2] = True
    out = inflate_mask(mask, 0)
    assert out.sum() == 1 and out is not mask


def test_inflate_radius_two_makes_disc():
    mask = np.zeros((9, 9), dtype=bool)
    mask[4, 4] = True
    out = inflate_mask(mask, 2.0)
    assert out[4, 6] and out[2, 4] and out[4, 2]
    assert not out[2, 2]            # (2,2) на відстані 2*sqrt(2) > 2
    assert out.sum() == 13          # дискретний круг радіуса 2


def test_inflate_clips_at_borders():
    mask = np.zeros((4, 4), dtype=bool)
    mask[0, 0] = True
    out = inflate_mask(mask, 1.0)
    assert out[0, 1] and out[1, 0] and out.sum() == 3


def test_planning_grid_blocks_inflated_obstacle():
    data = np.zeros((20, 20), dtype=np.int8)
    data[10, 10] = 100
    grid = GridMap(0.1, 0.0, 0.0, data).to_planning_grid(safety_margin=0.3)
    assert not grid.is_free(10, 10)
    assert not grid.is_free(13, 10)
    assert grid.is_free(14, 10)


def test_unknown_policy_block_and_penalty():
    data = np.zeros((5, 5), dtype=np.int8)
    data[2, 2] = -1
    gmap = GridMap(1.0, 0.0, 0.0, data)
    assert not gmap.to_planning_grid(0.0, unknown_blocked=True).is_free(2, 2)
    soft = gmap.to_planning_grid(0.0, unknown_blocked=False, unknown_penalty=2.0)
    assert soft.is_free(2, 2) and soft.penalty[2, 2] == 2.0


def test_nearest_free_finds_cell_outside_blocked_area():
    blocked = np.zeros((9, 9), dtype=bool)
    blocked[3:6, 3:6] = True
    grid = PlanningGrid(1.0, 0.0, 0.0, blocked)
    cell = grid.nearest_free(4, 4, 5)
    assert cell is not None and grid.is_free(*cell)
    assert grid.nearest_free(4, 4, 1) is None


def test_is_free_out_of_bounds_is_false():
    grid = PlanningGrid(1.0, 0.0, 0.0, np.zeros((3, 3), dtype=bool))
    assert not grid.is_free(-1, 0) and not grid.is_free(3, 0)
