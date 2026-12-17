import numpy as np
import pytest

from uav_nav.core.grid import GridMap
from uav_nav.core.path_tools import remaining_path
from uav_nav.core.planning_service import PathPlanningService, PlannerSettings
from uav_nav.core.sdf_models import box_obstacle_sdf, gz_create_command


def test_remaining_path_drops_passed_points():
    points = [(0, 0), (2, 0), (2, 2), (4, 2)]
    assert remaining_path(points, (1.0, 0.1)) == [(1.0, 0.1), (2, 0), (2, 2), (4, 2)]
    assert remaining_path(points, (2.0, 1.0)) == [(2.0, 1.0), (2, 2), (4, 2)]


def test_remaining_path_near_end_keeps_last_point():
    points = [(0, 0), (2, 0), (2, 2)]
    assert remaining_path(points, (2.0, 1.9))[-1] == (2, 2)


def test_remaining_path_short_inputs():
    assert remaining_path([(1, 1)], (0, 0)) == [(0, 0), (1, 1)]
    assert remaining_path([], (0, 0)) == [(0, 0)]


def test_remaining_path_degenerate_segment():
    assert remaining_path([(1, 1), (1, 1)], (0, 0)) == [(0, 0), (1, 1)]


def test_blocked_start_zone_ignored_with_grace():
    data = np.zeros((60, 60), dtype=np.int8)
    data[30, 12:14] = 100                     # перешкода поруч зі стартом
    gmap = GridMap(0.1, 0.0, 0.0, data)
    service = PathPlanningService(PlannerSettings(safety_margin=0.4))
    path = [(1.0, 3.05), (5.0, 3.05)]
    assert service.is_path_blocked(gmap, path)
    near_start = [(1.2, 3.05), (1.6, 3.05)]
    assert service.is_path_blocked(gmap, near_start)
    assert not service.is_path_blocked(gmap, near_start, grace_m=0.5)


def test_box_obstacle_sdf_contains_pose_and_size():
    sdf = box_obstacle_sdf("obs", -4.0, -1.0, 0.6, 0.8, 3.0)
    assert "name='obs'" in sdf and "-4.0 -1.0 1.5" in sdf
    assert "<size>0.6 0.8 3.0</size>" in sdf and "<static>true</static>" in sdf


@pytest.mark.parametrize("size", [(0, 1, 1), (1, -1, 1), (1, 1, 0)])
def test_box_obstacle_rejects_bad_size(size):
    with pytest.raises(ValueError):
        box_obstacle_sdf("obs", 0, 0, *size)


def test_gz_create_command_targets_world():
    cmd = gz_create_command("arena", "<sdf/>")
    assert cmd[:4] == ["gz", "service", "-s", "/world/arena/create"]
    assert cmd[-1] == 'sdf: "<sdf/>"' and "gz.msgs.EntityFactory" in cmd
