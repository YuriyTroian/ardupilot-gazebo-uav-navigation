#!/usr/bin/env bash
# Складання пакета uav_nav. Каталоги build/install/log створюються поза репозиторієм ($UAV_WS).
# Використання: bash scripts/build.sh
set -e
source "$(dirname "$0")/env.sh"
cd "$UAV_REPO"
colcon --log-base "$UAV_WS/log" build --base-paths src --packages-select uav_nav \
  --build-base "$UAV_WS/build" --install-base "$UAV_WS/install"
echo "Готово. Далі: bash scripts/run_sim.sh"
