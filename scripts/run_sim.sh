#!/usr/bin/env bash
# Запуск інфраструктури: Gazebo (світ arena) + ArduPilot SITL + DDS-агент + дрон із 2D LiDAR.
# Використання: bash scripts/run_sim.sh [gui:=true]
# Працює на передньому плані, доки не буде зупинений (Ctrl+C або scripts/stop_sim.sh).
source "$(dirname "$0")/env.sh"
bash "$UAV_REPO/scripts/stop_sim.sh" >/dev/null
cd "$UAV_WS"   # SITL пише eeprom.bin, журнали та tlog у поточний каталог - не в репозиторій
echo "Запуск симуляції, журнал: $UAV_WS/logs/sim.log"
ros2 launch uav_nav sim.launch.py "$@" 2>&1 | tee "$UAV_WS/logs/sim.log"
