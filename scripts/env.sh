#!/usr/bin/env bash
# Спільне середовище для скриптів проєкту (підключається через `source`).
# Змінні, які можна перевизначити перед запуском:
#   UAV_WS        - робочий простір colcon (build/install/log), за замовч. ~/uav_nav_ws
#   ARDU_WS       - робочий простір ardupilot_gz (Gazebo + SITL), за замовч. ~/ardu_ws
export UAV_WS="${UAV_WS:-$HOME/uav_nav_ws}"
export ARDU_WS="${ARDU_WS:-$HOME/ardu_ws}"
export UAV_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

source /opt/ros/humble/setup.bash
source "$ARDU_WS/install/setup.bash"
[ -f "$UAV_WS/install/setup.bash" ] && source "$UAV_WS/install/setup.bash"

export GZ_VERSION=harmonic
export SDF_PATH="$ARDU_WS/install/ardupilot_gazebo/share:$ARDU_WS/install/ardupilot_gz_description/share:$SDF_PATH"
# Вікно Gazebo шукає 3D-моделі дрона (package://ardupilot_gazebo/...) за цим шляхом.
export GZ_SIM_RESOURCE_PATH="$ARDU_WS/install/ardupilot_gazebo/share:$GZ_SIM_RESOURCE_PATH"
export PATH="$PATH:$HOME/.local/bin:$ARDU_WS/src/ardupilot/Tools/autotest"
mkdir -p "$UAV_WS/logs"
