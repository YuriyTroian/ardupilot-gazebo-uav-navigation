#!/usr/bin/env bash
# Серія експериментів за таблицею 5 методички (Т2, Т3, Т4 та Т5 = дослідження параметра).
# Варіант 50: досліджуваний параметр - безпечний відступ, значення 0,4 / 0,5 / 0,6 м.
# Використання: bash scripts/run_experiments.sh [кількість_повторів]   (за замовч. 2)
# Один запуск ~3-4 хв; результати: experiments/results/<запуск>_<час>/summary.json
source "$(dirname "$0")/env.sh"
REPEATS="${1:-2}"
OUT="$UAV_REPO/experiments/results"
RUN="bash $UAV_REPO/scripts/run_experiment.sh"

$RUN t2_baseline t2_baseline 0.5 "$OUT"
$RUN t3_static t3_static 0.5 "$OUT"
for r in $(seq 1 "$REPEATS"); do
  for margin in 0.4 0.5 0.6; do
    $RUN t4_dynamic "t4_margin_${margin}_r${r}" "$margin" "$OUT"
  done
done
echo "Серію завершено: $OUT"
