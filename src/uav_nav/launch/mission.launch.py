"""Місія: SLAM + вузли керування. Завершується разом із менеджером місії.

Приклади:
  ros2 launch uav_nav mission.launch.py scenario:=t4_dynamic
  ros2 launch uav_nav mission.launch.py extra_params:=/tmp/override.yaml run_name:=margin_0.4
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _build(context):
    share = get_package_share_directory("uav_nav")
    scenario = LaunchConfiguration("scenario").perform(context)
    extra = LaunchConfiguration("extra_params").perform(context)
    run_name = LaunchConfiguration("run_name").perform(context)
    output_dir = LaunchConfiguration("output_dir").perform(context)

    # Порядок важливий: пізніші файли перекривають значення попередніх (NFR-2)
    files = [os.path.join(share, "config", "params.yaml"),
             os.path.join(share, "config", "scenarios", f"{scenario}.yaml")]
    if extra:
        files.append(extra)

    logger_overrides = {"run_name": run_name or scenario}
    if output_dir:
        logger_overrides["output_dir"] = output_dir

    def node(executable, name=None, **extra_args):
        return Node(package="uav_nav", executable=executable,
                    name=name or executable, output="screen", **extra_args)

    manager = node("mission_manager", parameters=files)
    actions = [
        Node(package="slam_toolbox", executable="async_slam_toolbox_node",
             name="slam_toolbox", output="screen",
             parameters=[os.path.join(share, "config", "slam.yaml")]),
        node("pose_publisher", parameters=files),
        node("planner_node", parameters=files),
        node("path_follower", parameters=files),
        node("safety_monitor", parameters=files),
        node("metrics_logger", parameters=files + [logger_overrides]),
        node("obstacle_injector", parameters=files + _obstacle_overrides(context)),
        manager,
    ]
    actions += [
        RegisterEventHandler(OnProcessExit(
            target_action=manager, on_exit=[EmitEvent(event=Shutdown())])),
    ]
    return actions


def _obstacle_overrides(context):
    """Координати перешкоди з аргументів launch (перекривають значення сценарію)."""
    overrides = {}
    for key in ("x", "y"):
        value = LaunchConfiguration(f"obstacle_{key}").perform(context)
        if value:
            overrides[key] = float(value)
    return [overrides] if overrides else []


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="t2_baseline",
                              description="t2_baseline | t3_static | t4_dynamic"),
        DeclareLaunchArgument("extra_params", default_value="",
                              description="Додатковий yaml із перекриттям параметрів"),
        DeclareLaunchArgument("run_name", default_value="",
                              description="Назва запуску для каталогу результатів"),
        DeclareLaunchArgument("output_dir", default_value="",
                              description="Каталог результатів (за замовч. ~/uav_nav_runs)"),
        DeclareLaunchArgument("obstacle_x", default_value="",
                              description="X перешкоди, м (перекриває сценарій)"),
        DeclareLaunchArgument("obstacle_y", default_value="",
                              description="Y перешкоди, м (перекриває сценарій)"),
        OpaqueFunction(function=lambda context: _build(context)),
    ])
