#!/usr/bin/env bash
# Запуск місії (SLAM + вузли керування). Симуляція має вже працювати (run_sim.sh).
# Використання:
#   bash scripts/run_mission.sh                       # Т2: без додаткової перешкоди
#   bash scripts/run_mission.sh scenario:=t3_static    # Т3
#   bash scripts/run_mission.sh scenario:=t4_dynamic   # Т4
#   bash scripts/run_mission.sh scenario:=t4_dynamic obstacle_x:=-4.5 obstacle_y:=-1.2
source "$(dirname "$0")/env.sh"
ros2 launch uav_nav mission.launch.py "$@" 2>&1 | tee "$UAV_WS/logs/mission.log"
