# inventory_drone — CLAUDE.md

> Репозиторий: `github.com/imuzolev/inventory_drone` (до 12.10.2026 — `Drone_new_method`).
> Локальная папка: `C:\CORTEXIS\inventory_drone` (до 12.10.2026 — `Drone_new_method`).

> **С 12.10.2026 симуляции не используются — всё на реальном железе.** Текущая работа:
> `ACTIVE_TASK.md` → `real/BARCODE_FIELD.md`, `real/HARDWARE.md`. Всё ниже про Gazebo,
> PX4 SITL и ROS-стек — архив, для новых задач не применять.

Автономный дрон для инвентаризации склада. Gazebo Harmonic + PX4 SITL + ROS 2 Humble + CycloneDDS.
WSL2 Ubuntu 22.04. Корень проекта в WSL: `/mnt/c/CORTEXIS/inventory_drone`.

**MVP-цель (Phase 0 — НОВАЯ):** дрон исследует неизвестное пространство, строит 2D карту, пользователь указывает точку — дрон туда летит.
**Текущий статус:** реализация плана EXPLORE → MAP → NAVIGATE. Подробный план: `PLAN_EXPLORE_AND_NAV.md`

---

## WSL2 доступ

```bash
wsl -d Ubuntu-22.04 -u imuzolev   # вход
echo "$WSL_PASSWORD" | sudo -S <команда>   # пароль из переменной окружения, НИКОГДА не хардкодить
```

---

## Команды

```bash
# Сборка (в WSL, корень проекта)
colcon build --symlink-install

# === Основной запуск (для демо и разработки) ===
# Один fullscreen RViz2 (Gazebo Scene + Camera Down + Camera Forward + SLAM 3D).
# Никакого Gazebo GUI / triptych_viz / camera_viz / дефолтного RViz2.
bash scripts/run_explore.sh [world]   # исследование + карта (Yamauchi frontier)
bash scripts/run_goto.sh    [world]   # ручной goto (клик в RViz2) + RTH-кнопка
# world: simple_room (default) | warehouse_phase0

# === Низкоуровневый запуск (если нужно руками) ===
bash scripts/present.sh [world]                           # только sim + slam + presentation RViz2
python3 scripts/goto_mission.py --use-sim-time            # миссия в другом терминале
python3 scripts/explore_mission.py --use-sim-time

# === Старый путь (не использовать для демо) ===
bash scripts/start_all_explore.sh
ros2 launch drone_bringup explore.launch.py

# Диагностика PX4/EKF
python3 scripts/check_px4.py
python3 scripts/check_ekf.py
```

**ВАЖНО:** всегда `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` перед запуском ROS-нод.

---

## Три контура — НИКОГДА не смешивать

| Контур | Назначение | Ключевые компоненты |
|--------|------------|---------------------|
| Loop 1 Survival | Дрон не падает | PX4, TOF (в PX4, не в ROS) |
| Loop 2 Inspection | Считывание штрихкодов | rack_follower, barcode_scanner, scan_policy_fsm |
| Loop 3 Relocalization | Оценка позиции | fast_lio2_wrapper, nav2_config |

---

## Правила безопасности (NEVER VIOLATE)

1. Collision avoidance — TOF abort в PX4, **не** через ROS-топики
2. Все velocity-команды: watchdog 200мс → при истечении автоховер
3. Движение только при валидной локализации — проверять covariance перед стартом
4. Battery threshold — динамический `f(distance_to_dock, speed, power)`, никогда статический %
5. Barcode противоречит SLAM и оба уверены → СТОП, ждать оператора
6. Любое необработанное исключение в mission logic → hover + alert, не продолжать

---

## Стиль кода

- **C++:** Google style, clang-format
- **Python:** ruff, type hints обязательны
- Все параметры через YAML — никаких magic numbers в коде
- Каждая нода публикует `/node_name/status` (`std_msgs/String`: OK/DEGRADED/FAILED)
- Бизнес-логика **никогда** в ROS callbacks — только dispatch

---

## Архитектура

```
src/
  control/      # px4_bridge (C++), rack_follower (C++)
  perception/   # lidar_preprocessor (C++), barcode_scanner (C++)
  slam/         # fast_lio2_wrapper
  navigation/   # mission_manager, nav2_config
  telemetry/    # kpi_recorder, trajectory_recorder
simulation/
  worlds/       # warehouse_phase0.sdf — проход 18×2.8м, 48 штрихкодов
  models/       # x500_warehouse (LiDAR + камера)
```

Паттерн нод: см. `src/control/rack_follower/` — эталонная реализация C++-ноды.

---

## Задачи и логи

- **Текущий план:** `tasks.md` — бери первую незачёркнутую `[ ]` задачу, выполняй по порядку
- **Перед решением ошибки:** сначала проверь `errors.md` (формат ERR-NNN)
- **После завершения задачи:** записать итог в `result.md`, ошибки — в `errors.md`

---

## Отладка

- Логи ROS: `ros2 topic echo <topic>`
- Состояние модулей: `/node_name/status` (OK / DEGRADED / FAILED)
- PX4 статус: `python3 scripts/check_px4.py`
- EKF статус: `python3 scripts/check_ekf.py`
- Длинные логи — делегировать субагенту

---

## Phase 0: НЕ реализовывать

UWB docking, GTSAM factor graph, aisle graph extraction, NvDLA оптимизация — это Phase 1+.

Полный контекст: @CONTEXT.md
