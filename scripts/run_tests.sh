#!/usr/bin/env bash
# Запуск модульних тестів із показником покриття (ROS 2 і симулятор не потрібні).
# Використання: bash scripts/run_tests.sh
set -e
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT/src/uav_nav"
export PYTHONPATH="$PWD:$PYTHONPATH"
python3 -m pytest test -q -p no:cacheprovider \
  --cov=uav_nav.core --cov-report=term-missing "$@"
