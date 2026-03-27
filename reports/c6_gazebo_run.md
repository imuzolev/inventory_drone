# C.6 — прогон с Gazebo / PX4 / камерой (реальный ZXing)

**Дата:** 2026-03-20  
**Скрипт:** `scripts/run_c6_gazebo_full.sh`  
**Среда:** WSL2 Ubuntu 22.04, ROS 2 Humble, PX4 SITL `gz_x500_warehouse`, Gazebo Harmonic 8.10.0

## Что запускалось

| Шаг | Компонент |
|-----|-----------|
| 1 | `make px4_sitl gz_x500_warehouse` (`PX4_GZ_WORLD=warehouse_phase0`, spawn `-9,0,0.2`) |
| 2 | `MicroXRCEAgent udp4 -p 8888` |
| 3 | `ros_gz_bridge parameter_bridge` → `/drone/camera/image_raw`, `/clock`, LiDAR |
| 4 | `barcode_scanner_node` (`use_sim_time:=true`, ZXing на `/drone/camera/image_raw`) |
| 5 | `offboard_takeoff_via_twist_mux.py` — взлёт ~1.0 m, крейс **45 s** @ **0.12 m/s** (NED, по текущему yaw) |
| 6 | `test_c6_read_rate.py --timeout 165 --min-reads 10` (без `--wait-done`; FSM не используется) |

Offboard **напрямую** в PX4 (`TrajectorySetpoint`), без `rack_follower` / `px4_bridge` — иначе конфликт с OFFBOARD (как в `demo_barcode_in_gazebo.sh`).

## Результат прогона

| Метрика | Значение |
|---------|----------|
| unique_reads (левая сторона) | **1** / 24 |
| read_rate | **0.042** |
| pass (≥10) | **NO** |
| Код выхода `test_c6_read_rate.py` | **1** |

Фрагмент `reports/c6_gazebo_latest.log`:

```
--- C.6 read-rate (left rack) ---
unique_reads: 1 / 24
read_rate:    0.042
pass (>=10): NO
```

Фрагмент `/tmp/c6_gazebo_flight.log` (offboard):

- Takeoff complete ~**1.01 m**
- Cruise **45.0 s** @ **0.12 m/s**, затем hover

## Выводы

1. **Конвейер «сим → камера → ZXing → detections → счётчик»** отработал end-to-end (хотя бы одно уникальное чтение L-кода).
2. **Порог C.6 (≥10/24)** в этом прогоне **не достигнут** — типичные факторы: угол/дистанция до QR в кадре, скорость по полкам, освещение в мире PX4 vs репозиторий, длина крейса.
3. Для повторной попытки: увеличить `C6_GAZEBO_CRUISE_SEC` (напр. 90–120), снизить `BARCODE_DEMO_CRUISE_SPEED` (0.08–0.10), подстроить `BARCODE_DEMO_TARGET_ALT`, синхронизировать актуальный `warehouse_phase0.sdf` в дерево PX4 (`Tools/simulation/gz/worlds/`), при необходимости копировать обновлённую модель `x500_warehouse` в `PX4-Autopilot/Tools/simulation/gz/models/`.

## Логи

| Файл | Содержимое |
|------|------------|
| `reports/c6_gazebo_latest.log` | Краткий вывод шагов + итог счётчика |
| `/tmp/c6_px4_gazebo.log` | PX4 + Gazebo (после правки скрипта) |
| `/tmp/c6_gazebo_flight.log` | Offboard takeoff / cruise |

## Повторный запуск

```bash
cd /mnt/c/CORTEXIS/Drone_new_method
source /opt/ros/humble/setup.bash && source install/setup.bash
export C6_GAZEBO_CRUISE_SEC=90 C6_GAZEBO_TIMEOUT_SEC=220
bash scripts/run_c6_gazebo_full.sh
```
