#!/usr/bin/env bash
# Зупиняє симуляцію та всі вузли системи, зокрема допоміжні процеси launch-файлів
# (мости ros_gz, relay TF, robot_state_publisher): їхні копії, що лишилися від
# попередніх запусків, дублюють /clock і /tf та руйнують роботу SLAM.
PATTERNS=("ros2 launch uav_nav" "gz sim" "arducopter" "micro_ros_agent" "mavproxy"
          "async_slam_toolbox_node" "parameter_bridge" "topic_tools" "robot_state_publisher"
          "ros_gz_sim" "lib/uav_nav/" "rviz2")

pkill -INT -f "ros2 launch uav_nav" 2>/dev/null || true
sleep 2
for pattern in "${PATTERNS[@]}"; do pkill -f "$pattern" 2>/dev/null || true; done
sleep 2
for pattern in "${PATTERNS[@]}"; do pkill -9 -f "$pattern" 2>/dev/null || true; done
sleep 1
echo "Симуляцію зупинено."
