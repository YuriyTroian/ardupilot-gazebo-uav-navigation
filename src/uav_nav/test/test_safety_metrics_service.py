import json

import numpy as np
import pytest

from uav_nav.core.grid import GridMap
from uav_nav.core.metrics import MissionMetrics, PlanRecord
from uav_nav.core.planning_service import PathPlanningService, PlannerSettings
from uav_nav.core.safety import SafetyLimits, Watchdog, evaluate_safety

LIMITS = SafetyLimits(critical_distance=0.3, scan_timeout=2.0, odometry_timeout=2.0)


# ---- безпека -----------------------------------------------------------------------
def test_normal_state_gives_no_event():
    assert evaluate_safety(LIMITS, 1.0, 0.1, 0.1, True) is None


def test_unexpected_disarm_detected_first():
    event = evaluate_safety(LIMITS, 1.0, 0.1, 0.1, False)
    assert event.reason == "unexpected_disarm"


def test_missing_or_stale_lidar():
    assert evaluate_safety(LIMITS, None, None, 0.1, True).reason == "lidar_lost"
    assert evaluate_safety(LIMITS, 1.0, 2.5, 0.1, True).reason == "lidar_lost"


def test_missing_or_stale_odometry():
    assert evaluate_safety(LIMITS, 1.0, 0.1, None, True).reason == "odometry_lost"
    assert evaluate_safety(LIMITS, 1.0, 0.1, 5.0, True).reason == "odometry_lost"


def test_slam_pose_lost_or_stale():
    assert evaluate_safety(LIMITS, 1.0, 0.1, 0.1, True, None).reason == "pose_lost"
    assert evaluate_safety(LIMITS, 1.0, 0.1, 0.1, True, 10.5).reason == "pose_lost"
    assert evaluate_safety(LIMITS, 1.0, 0.1, 0.1, True, 3.0) is None


def test_obstacle_too_close_boundary():
    assert evaluate_safety(LIMITS, 0.29, 0.1, 0.1, True).reason == "obstacle_too_close"
    assert evaluate_safety(LIMITS, 0.30, 0.1, 0.1, True) is None


def test_unknown_armed_state_is_not_an_alarm():
    assert evaluate_safety(LIMITS, 1.0, 0.1, 0.1, None) is None


def test_watchdog_lifecycle():
    dog = Watchdog(10.0)
    assert not dog.expired(100.0) and not dog.running
    dog.start(5.0)
    assert dog.running and dog.elapsed(8.0) == pytest.approx(3.0)
    assert not dog.expired(15.0)
    assert dog.expired(15.1)
    dog.stop()
    assert not dog.expired(1000.0)


# ---- метрики ------------------------------------------------------------------------
def test_odometry_distance_accumulates():
    m = MissionMetrics()
    for x, y in [(0, 0), (3, 4), (3, 5)]:
        m.add_odometry(x, y)
    assert m.odometry_distance == pytest.approx(6.0)


def test_min_obstacle_distance_tracks_minimum_and_ignores_none():
    m = MissionMetrics()
    for value in (2.0, None, 0.7, 1.5):
        m.add_lidar_min(value)
    assert m.min_obstacle_distance == 0.7


def test_mission_duration_requires_both_marks():
    m = MissionMetrics()
    assert m.mission_duration is None
    m.mark_takeoff(10.0)
    m.mark_takeoff(99.0)             # повторна позначка ігнорується
    m.finish(70.0, True)
    assert m.mission_duration == pytest.approx(60.0)


def make_plan(kind, length, goal=0):
    return PlanRecord(kind, goal, length, 12.0, 100, 10, 5, 2)


def test_summary_separates_plans_and_replans():
    m = MissionMetrics(parameter_name="safety_margin", parameter_value=0.5)
    m.add_plan(make_plan("plan", 5.0))
    m.add_plan(make_plan("plan", 3.0, 1))
    m.add_plan(make_plan("replan", 4.0))
    m.add_waypoint_error(0.1)
    m.add_waypoint_error(0.2)
    m.mark_takeoff(0.0)
    m.finish(50.0, True, "ok")
    s = m.summary()
    assert s["planned_length_m"] == pytest.approx(8.0)
    assert s["replanned_length_m"] == pytest.approx(4.0)
    assert s["replans"] == 1 and s["expanded_cells"] == 300
    assert s["waypoint_error_max_m"] == 0.2 and s["waypoints_reached"] == 2
    assert s["mission_duration_s"] == 50.0 and s["success"] is True
    json.dumps(s)                    # підсумок серіалізується в JSON


def test_empty_summary_does_not_crash():
    s = MissionMetrics().summary()
    assert s["planning_time_mean_ms"] is None and s["waypoint_error_mean_m"] is None


# ---- сервіс планування ----------------------------------------------------------------
def open_map(size=100, res=0.1):
    data = np.zeros((size, size), dtype=np.int8)
    data[0, :] = data[-1, :] = data[:, 0] = data[:, -1] = 100
    return GridMap(res, -5.0, -5.0, data)


def test_service_plans_straight_path_on_open_map():
    service = PathPlanningService(PlannerSettings(safety_margin=0.3))
    path = service.plan(open_map(), (0.0, 0.0), (-3.0, 1.0))
    assert path is not None
    assert path.waypoints[0] == (0.0, 0.0) and path.waypoints[-1] == (-3.0, 1.0)
    assert path.length_m == pytest.approx(np.hypot(3.0, 1.0), abs=0.2)
    assert path.expanded > 0 and path.time_ms >= 0


def test_service_goes_around_obstacle_keeping_margin():
    gmap = open_map()
    gmap.data[40:60, 25:30] = 100             # стіна між стартом і ціллю
    service = PathPlanningService(PlannerSettings(safety_margin=0.4))
    path = service.plan(gmap, (0.0, 0.0), (-3.0, 0.0))
    assert path is not None and len(path.waypoints) > 2
    assert not service.is_path_blocked(gmap, path.waypoints)


def test_service_returns_none_when_goal_unreachable():
    gmap = open_map()
    gmap.data[:, 40:45] = 100                 # суцільна стіна
    service = PathPlanningService(PlannerSettings(safety_margin=0.2))
    assert service.plan(gmap, (0.0, 0.0), (-3.0, 0.0)) is None


def test_service_detects_blocked_path_after_map_change():
    gmap = open_map()
    service = PathPlanningService(PlannerSettings(safety_margin=0.3))
    path = service.plan(gmap, (0.0, 0.0), (-3.0, 0.0))
    assert not service.is_path_blocked(gmap, path.waypoints)
    gmap.data[48:52, 30:34] = 100             # нова перешкода на шляху (x ≈ -2 м)
    assert service.is_path_blocked(gmap, path.waypoints)
    assert service.plan(gmap, (0.0, 0.0), (-3.0, 0.0)) is not None


def test_larger_margin_keeps_path_further_from_obstacle():
    def clearance(margin):
        gmap = open_map()
        gmap.data[45:55, 25:30] = 100
        service = PathPlanningService(PlannerSettings(safety_margin=margin))
        path = service.plan(gmap, (0.0, 0.0), (-3.0, 0.0))
        obstacle = (-5.0 + 27.5 * 0.1, -5.0 + 50 * 0.1)
        return min(np.hypot(x - obstacle[0], y - obstacle[1]) for x, y in path.waypoints)
    assert clearance(0.6) >= clearance(0.3)


def test_service_variant_selection():
    assert PathPlanningService(PlannerSettings(variant="A")).planner.neighbors == 4
    custom = PathPlanningService(PlannerSettings(algorithm="astar", neighbors=4,
                                                 heuristic="manhattan"))
    assert custom.planner.neighbors == 4


def test_service_unknown_cells_blocked_policy():
    data = -np.ones((40, 40), dtype=np.int8)
    data[15:25, 15:25] = 0
    gmap = GridMap(0.1, 0.0, 0.0, data)
    blocked = PathPlanningService(PlannerSettings(
        safety_margin=0.0, unknown_blocked=True))
    assert blocked.plan(gmap, (1.6, 1.6), (3.5, 3.5)) is None
    soft = PathPlanningService(PlannerSettings(
        safety_margin=0.0, unknown_blocked=False, unknown_penalty=0.5))
    assert soft.plan(gmap, (1.6, 1.6), (3.5, 3.5)) is not None
