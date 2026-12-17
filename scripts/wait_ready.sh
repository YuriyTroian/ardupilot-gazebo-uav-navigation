#!/usr/bin/env bash
# Очікує готовності симуляції: з'явилися теми /scan, /odometry та /ap/v1/status.
# Використання: bash scripts/wait_ready.sh [тайм-аут, с]
source "$(dirname "$0")/env.sh"
TIMEOUT="${1:-240}"
for ((i = 0; i < TIMEOUT; i += 3)); do
  if ros2 topic list 2>/dev/null | grep -q "/ap/v1/status" \
     && ros2 topic list 2>/dev/null | grep -q "^/scan$" \
     && ros2 service list 2>/dev/null | grep -q "/ap/v1/arm_motors"; then
    echo "Симуляція готова (${i} с)."
    exit 0
  fi
  sleep 3
done
echo "Тайм-аут очікування симуляції." >&2
exit 1
