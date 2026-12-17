#!/usr/bin/env bash
# Один повний експеримент: чистий перезапуск симуляції -> місія -> зупинка.
# Використання:
#   bash scripts/run_experiment.sh <сценарій> <назва_запуску> [значення_відступу] [каталог_результатів]
# Приклад:
#   bash scripts/run_experiment.sh t4_dynamic margin_0.4 0.4 experiments/results
source "$(dirname "$0")/env.sh"
SCENARIO="${1:-t2_baseline}"
RUN_NAME="${2:-$SCENARIO}"
MARGIN="${3:-}"
OUT_DIR="${4:-$UAV_REPO/experiments/results}"
mkdir -p "$OUT_DIR"

EXTRA=""
if [ -n "$MARGIN" ]; then
  EXTRA="$(mktemp /tmp/uav_override_XXXX.yaml)"
  cat > "$EXTRA" <<EOF
planner_node:
  ros__parameters:
    safety_margin: $MARGIN
metrics_logger:
  ros__parameters:
    parameter_name: safety_margin
    parameter_value: $MARGIN
EOF
fi

bash "$UAV_REPO/scripts/stop_sim.sh" > /dev/null
cd "$UAV_WS"   # файли SITL (eeprom.bin, logs/, tlog) не повинні потрапляти в репозиторій
setsid nohup bash -c "source '$UAV_REPO/scripts/env.sh'; ros2 launch uav_nav sim.launch.py" \
  > "$UAV_WS/logs/sim.log" 2>&1 &
bash "$UAV_REPO/scripts/wait_ready.sh" 240 || { bash "$UAV_REPO/scripts/stop_sim.sh"; exit 1; }
sleep 5

ARGS=(scenario:="$SCENARIO" run_name:="$RUN_NAME" output_dir:="$OUT_DIR")
[ -n "$EXTRA" ] && ARGS+=(extra_params:="$EXTRA")
timeout 900 ros2 launch uav_nav mission.launch.py "${ARGS[@]}" 2>&1 | tee "$UAV_WS/logs/mission_$RUN_NAME.log"

bash "$UAV_REPO/scripts/stop_sim.sh" > /dev/null
[ -n "$EXTRA" ] && rm -f "$EXTRA"
echo "Результати: $OUT_DIR"
