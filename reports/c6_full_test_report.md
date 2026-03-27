# C.6 — Отчёт полного теста (интеграция)

**Дата:** 2026-03-20  
**Среда:** WSL2 Ubuntu 22.04, ROS 2 Humble, workspace `Drone_new_method` (colcon install)

## Что проверялось

Автоматический прогон **`scripts/test_c6_full_integration.py`**:

- Публикуется **11** уникальных левых пейлоадов (`God is good! | barcode_L_XX_Y`) на `/drone/perception/barcode/detections` (JSON, как `barcode_scanner_node`).
- Затем публикуется **`DONE`** на `/drone/perception/barcode/status` (как `scan_policy_fsm` при завершении прохода).
- Параллельно работает **`C6ReadRateListener`** из `test_c6_read_rate.py` с `--wait-done` и порогом **≥10** уникальных чтений.

Это проверяет **логику приёмки C.6** (счётчик + QoS + остановка по DONE) без Gazebo/PX4.

## Результат

| Метрика | Значение |
|---------|----------|
| unique_reads | **11** / 24 |
| read_rate | **0.458** |
| pass (≥10) | **YES** |
| Код выхода процесса | **0** |

## Команда

```bash
cd /mnt/c/CORTEXIS/Drone_new_method
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 scripts/test_c6_full_integration.py
```

Обёртка: `bash scripts/run_c6_full_integration.sh`

## Ограничение

Полный прогон **в симуляторе** (Gazebo + `loop2_barcode` + реальная камера/ZXing) остаётся отдельным сценарием; для него используйте `scripts/run_c6_read_rate.sh --wait-done` при запущенном стеке.

---
*Файл создан через filesystem MCP (`create_directory` + `write_file`) и результатом прогона в WSL.*
