from glob import glob

from setuptools import find_packages, setup

package_name = "uav_nav"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/config/scenarios", glob("config/scenarios/*.yaml")),
        ("share/" + package_name + "/worlds", glob("worlds/*.sdf")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="student",
    maintainer_email="student@example.com",
    description="Автономна навігація БпЛА в Gazebo + ArduPilot SITL",
    license="MIT",
    entry_points={
        "console_scripts": [
            "mission_manager = uav_nav.nodes.mission_manager:main",
            "planner_node = uav_nav.nodes.planner_node:main",
            "path_follower = uav_nav.nodes.path_follower:main",
            "safety_monitor = uav_nav.nodes.safety_monitor:main",
            "metrics_logger = uav_nav.nodes.metrics_logger:main",
            "pose_publisher = uav_nav.nodes.pose_publisher:main",
            "obstacle_injector = uav_nav.nodes.obstacle_injector:main",
        ],
    },
)
