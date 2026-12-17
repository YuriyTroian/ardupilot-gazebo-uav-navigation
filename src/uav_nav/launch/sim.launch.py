"""Інфраструктура: Gazebo (світ arena) + ArduPilot SITL + micro-ROS agent + дрон із 2D LiDAR."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    own = get_package_share_directory("uav_nav")
    bringup = get_package_share_directory("ardupilot_gz_bringup")
    ros_gz_sim = get_package_share_directory("ros_gz_sim")
    world = os.path.join(own, "worlds", "arena.sdf")

    gz_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": f"-v2 -s -r {world}"}.items())

    gz_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": "-v2 -g"}.items(),
        condition=IfCondition(LaunchConfiguration("gui")))

    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup, "launch", "robots", "iris_lidar.launch.py")),
        launch_arguments={"lidar_dim": "2", "world_name": "arena"}.items())

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false",
                              description="Відкрити вікно Gazebo (потрібен WSLg)"),
        gz_server, gz_gui, robot,
    ])
