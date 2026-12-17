import math

import pytest
import yaml

from uav_nav.core.following import (
    PathTracker, min_valid_range, sector_min_range, speed_profile,
    turn_angle_at, velocity_towards)
from uav_nav.core.route import (
    MissionPlan, Route, absolute_targets, is_reached, load_route, parse_route,
    reach_error)

R08 = [[5.8, 1.4], [8.2, 0.5], [7.0, -0.4], [5.2, -1.1], [4.0, -0.1]]


# ---- маршрут -------------------------------------------------------------------
def test_absolute_targets_follow_formulas_3_and_4():
    targets = absolute_targets((1.0, 2.0), [(5.8, 1.4), (8.2, 0.5)])
    assert targets[0] == pytest.approx((1.0 - 5.8, 2.0 - 1.4))
    assert targets[1] == pytest.approx((1.0 - 8.2, 2.0 - 0.5))


def test_absolute_targets_with_positive_sign():
    assert absolute_targets((0, 0), [(1, 2)], sign=1.0) == [(1.0, 2.0)]


def test_parse_route_reads_points():
    route = parse_route({"route": {"id": "R08", "points": R08}})
    assert route.route_id == "R08" and len(route.offsets) == 5
    assert route.offsets[1] == (8.2, 0.5)


def test_route_requires_at_least_four_points():
    with pytest.raises(ValueError):
        Route("x", ((1.0, 1.0), (2.0, 2.0)))


@pytest.mark.parametrize("bad", [{}, {"route": {}}, {"route": {"points": [[1]]}},
                                 {"route": {"points": "abc"}}, None])
def test_parse_route_rejects_bad_data(bad):
    with pytest.raises(ValueError):
        parse_route(bad)


def test_load_route_from_file(tmp_path):
    path = tmp_path / "route.yaml"
    path.write_text(yaml.safe_dump({"route": {"id": "T", "points": R08}}))
    assert load_route(path).route_id == "T"


def test_reach_error_and_tolerance_boundary():
    assert reach_error((0, 0), (3, 4)) == pytest.approx(5.0)
    assert is_reached((0.2, 0.0), (0.0, 0.0), 0.2)
    assert not is_reached((0.2001, 0.0), (0.0, 0.0), 0.2)


def test_mission_plan_advances_and_finishes():
    plan = MissionPlan([(0, 0), (1, 1)])
    assert plan.current == (0, 0) and not plan.finished
    assert plan.advance() is True
    assert plan.advance() is False and plan.finished
    with pytest.raises(IndexError):
        plan.current


# ---- швидкість -----------------------------------------------------------------
def test_speed_never_exceeds_limit():
    assert speed_profile(100.0, 0.7) == pytest.approx(0.7)


def test_speed_decreases_near_target_but_keeps_minimum():
    far = speed_profile(2.0, 0.7)
    near = speed_profile(0.3, 0.7)
    assert near < far
    assert speed_profile(0.01, 0.7) == pytest.approx(0.12)


def test_speed_zero_at_zero_distance():
    assert speed_profile(0.0, 0.7) == 0.0


def test_speed_limit_below_minimum_is_respected():
    assert speed_profile(0.05, 0.1, v_min=0.12) <= 0.1


def test_sharp_turn_reduces_speed():
    assert speed_profile(5.0, 0.8, turn_angle=math.pi) < speed_profile(5.0, 0.8)


def test_turn_angle_at():
    assert turn_angle_at((0, 0), (1, 0), (2, 0)) == pytest.approx(0)
    assert turn_angle_at((0, 0), (1, 0), (1, 1)) == pytest.approx(math.pi / 2)
    assert turn_angle_at((0, 0), (1, 0), (0, 0)) == pytest.approx(math.pi)


def test_velocity_towards_has_requested_magnitude():
    vx, vy = velocity_towards((0, 0), (3, 4), 1.0)
    assert (vx, vy) == pytest.approx((0.6, 0.8))
    assert velocity_towards((1, 1), (1, 1), 1.0) == (0.0, 0.0)
    assert velocity_towards((0, 0), (1, 0), 0.0) == (0.0, 0.0)


# ---- PathTracker -----------------------------------------------------------------
def test_tracker_starts_from_second_point():
    tracker = PathTracker([(0, 0), (2, 0), (2, 2)], switch_radius=0.3)
    assert tracker.target == (2, 0) and not tracker.on_last


def test_tracker_switches_to_next_point_inside_radius():
    tracker = PathTracker([(0, 0), (2, 0), (2, 2)], switch_radius=0.3)
    assert tracker.update((1.0, 0.0)) == (2, 0)
    assert tracker.update((1.8, 0.0)) == (2, 2)
    assert tracker.on_last


def test_tracker_never_leaves_last_point():
    tracker = PathTracker([(0, 0), (1, 0)], switch_radius=5.0)
    assert tracker.update((1.0, 0.0)) == (1, 0)
    assert tracker.final == (1, 0)


def test_tracker_single_point_path():
    tracker = PathTracker([(0, 0)], 0.3)
    assert tracker.target == (0, 0) and tracker.on_last


def test_tracker_empty_flag():
    assert PathTracker([], 0.3).empty


def test_upcoming_turn_for_corner_and_last_point():
    tracker = PathTracker([(0, 0), (2, 0), (2, 2)], 0.3)
    assert tracker.upcoming_turn() == pytest.approx(math.pi / 2)
    tracker.update((2, 0))
    assert tracker.upcoming_turn() == 0.0


# ---- LiDAR -------------------------------------------------------------------------
def test_sector_min_range_selects_only_sector():
    ranges = [5.0, 1.0, 5.0, 0.5]           # кути -pi, -pi/2, 0, pi/2
    inc = math.pi / 2
    front = sector_min_range(ranges, -math.pi, inc, 0.0, 0.3, 0.1, 10)
    assert front == 5.0
    left = sector_min_range(ranges, -math.pi, inc, math.pi / 2, 0.3, 0.1, 10)
    assert left == 0.5


def test_sector_min_range_ignores_invalid_values():
    ranges = [float("inf"), float("nan"), 0.01, 20.0]
    assert sector_min_range(ranges, 0.0, 0.1, 0.1, 1.0, 0.08, 10.0) is None


def test_sector_wraps_around_pi():
    ranges = [2.0, 9.0]                      # кути pi та 0
    result = sector_min_range(ranges, math.pi, -math.pi, -math.pi + 0.1, 0.3, 0.1, 10)
    assert result == 2.0


def test_min_valid_range():
    assert min_valid_range([float("inf"), 3.0, 0.5, float("nan")], 0.08, 10) == 0.5
    assert min_valid_range([float("inf")], 0.08, 10) is None
