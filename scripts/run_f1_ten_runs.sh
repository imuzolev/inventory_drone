#!/usr/bin/env bash
# run_f1_ten_runs.sh — Запускает multi_level_mission.py 10 раз подряд.
# Каждый прогон: миссия → копирование артефактов в results/run_NNN/
#
# Требует: launch_sim.sh уже запущен в другом терминале.
# Запуск: bash scripts/run_f1_ten_runs.sh

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
MISSION_SCRIPT="$SCRIPT_DIR/multi_level_mission.py"
RESULTS_DIR="$PROJECT_ROOT/results"
MISSION_OUT="/tmp/Drone_new_method/mission_results"
TOTAL_RUNS=10

source /opt/ros/humble/setup.bash
source "$PROJECT_ROOT/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

mkdir -p "$RESULTS_DIR"

echo "============================================"
echo "F.1: $TOTAL_RUNS прогонов multi_level_mission"
echo "============================================"

for run_num in $(seq 1 $TOTAL_RUNS); do
    RUN_ID=$(printf "run_%03d" "$run_num")
    RUN_DIR="$RESULTS_DIR/$RUN_ID"
    mkdir -p "$RUN_DIR"

    echo ""
    echo "--- [$run_num/$TOTAL_RUNS] $RUN_ID ---"
    echo "Старт: $(date '+%H:%M:%S')"

    # Очистить предыдущие артефакты
    rm -f "$MISSION_OUT"/*.json "$MISSION_OUT"/*.txt "$MISSION_OUT"/*.ply "$MISSION_OUT"/*.pgm "$MISSION_OUT"/*.yaml 2>/dev/null || true

    # Запуск миссии (таймаут 15 минут на прогон)
    MISSION_EXIT=0
    timeout 900 python3 "$MISSION_SCRIPT" || MISSION_EXIT=$?

    if [ $MISSION_EXIT -eq 124 ]; then
        echo "  WARN: Прогон $RUN_ID превысил таймаут 900с — продолжаем"
    elif [ $MISSION_EXIT -ne 0 ] && [ $MISSION_EXIT -ne 130 ]; then
        echo "  WARN: Прогон $RUN_ID завершился с кодом $MISSION_EXIT"
    fi

    # Копировать артефакты
    cp -f "$MISSION_OUT/scan_report.json"    "$RUN_DIR/" 2>/dev/null || echo "  WARN: scan_report.json не найден"
    cp -f "$MISSION_OUT/mission_summary.txt" "$RUN_DIR/" 2>/dev/null || echo "  WARN: mission_summary.txt не найден"
    cp -f "$MISSION_OUT/map_3d.ply"          "$RUN_DIR/" 2>/dev/null || true
    cp -f "$MISSION_OUT/map_2d.pgm"          "$RUN_DIR/" 2>/dev/null || true
    cp -f "$MISSION_OUT/map_2d.yaml"         "$RUN_DIR/" 2>/dev/null || true

    # Извлечь success_rate из JSON
    if [ -f "$RUN_DIR/scan_report.json" ]; then
        DETECTIONS=$(python3 -c "import json; d=json.load(open('$RUN_DIR/scan_report.json')); print(d.get('total_detections',0))")
        RATE=$(python3 -c "import json; d=json.load(open('$RUN_DIR/scan_report.json')); print(f\"{d.get('success_rate',0)*100:.1f}%\")")
        echo "  Результат: $DETECTIONS/48 штрихкодов ($RATE)"
    fi

    echo "  Конец: $(date '+%H:%M:%S')"

    # Пауза 5с между прогонами для стабилизации PX4
    if [ "$run_num" -lt "$TOTAL_RUNS" ]; then
        echo "  Пауза 5с перед следующим прогоном..."
        sleep 5
    fi
done

echo ""
echo "============================================"
echo "Все $TOTAL_RUNS прогонов завершены."
echo "Артефакты: $RESULTS_DIR/"
echo "Далее: python3 scripts/analysis/compute_kpi.py"
echo "============================================"
