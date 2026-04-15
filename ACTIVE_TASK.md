# ACTIVE TASK: Exploration mission — Phase 0 MVP

## Статус: DONE — Collision-free exploration (2026-04-15)

## Результат последнего теста (2026-04-15, simple_room)
- **Мир:** simple_room (Gazebo Harmonic)
- **Goals:** 4 обработано (3 reached, 1 stuck→blacklisted)
- **Столкновения:** **0** — ни одного emergency collision event
- **Мин. дистанция к стенам:** 0.74м (выше `_safety_near=0.7м`, далеко от `_collision_range=0.4м`)
- **Exploration:** завершён корректно — `exploration finished — no frontiers`
- **RTH:** `home reached, dist=0.50`
- **Карта:** `maps/explored_20260414_161317/map.pgm` (238×238 @ 0.05m/pix)
- **Полный цикл:** takeoff → explore (4 goals) → RTH → map save

## Фикс столкновений (2026-04-15)

| Параметр / баг | Было | Стало |
|----------------|------|-------|
| `_collision_range` (стоп-реакция) | 0.25м | **0.40м** |
| `_safety_near` (начало сильного торможения) | 0.5м | **0.7м** |
| `_safety_far` (начало замедления) | 1.5м | **2.0м** |
| Сила отталкивания от стен | 0.15 | **0.25** |
| `_inflate_cells` (A* safety margin) | 2 (10см) | **3 (15см)** |
| `_collision_duration` (отскок) | 1.0с | **1.5с** |
| Escape в другую стену | не проверялось | **hover если esc_sector<collision_range** |
| Emergency → heartbeat | 1 цикл со старой скоростью | **мгновенный `_set_cmd(0,0,...)`** |
| RTH A* у стены | fail → прямая линия через стены | **`clear_around` для старта и дома** |
| Debug grid-dump в логах | мусорил логи | **убран** |
| Debug scan-debug (`[scan-debug] 5 closest`) | мусорил логи | **убран** |

## Следующие шаги
1. ~~Убрать debug grid-dump и scan-debug~~ ✅ DONE (2026-04-15)
2. Тест в warehouse_phase0 (18м проход, стеллажи) — **следующая задача**
3. Навигация к указанной точке на построенной карте (Phase 0 MVP goal)

## Порядок запуска

```bash
# Единый скрипт:
wsl -d Ubuntu-22.04 -u imuzolev -- bash -c "cd /mnt/c/CORTEXIS/Drone_new_method && bash scripts/run_explore_full.sh simple_room"

# Или по частям:
# Терминал 1: bash scripts/start_all_explore.sh simple_room
# Терминал 2: ros2 launch drone_bringup explore.launch.py
# Терминал 3: python3 -u scripts/explore_mission.py --use-sim-time
```

## Ключевые файлы
- `scripts/run_explore_full.sh` — единый запуск (kill all → PX4 → Gazebo → launch → mission)
- `scripts/start_all_explore.sh` — PX4 + Gazebo + бриджи
- `src/bringup/drone_bringup/launch/explore.launch.py` — SLAM + TF + triptych
- `scripts/explore_mission.py` — **ОСНОВНОЙ ФАЙЛ** (frontier planner + A* + collision-safe follower)
- `scripts/gt_to_tf.py` — GT → TF odom→base_link
- `scripts/gt_to_px4_vio.py` — GT → PX4 EKF
- `scripts/triptych_viz.py` — 3D триптих

## Текущие параметры (explore_mission.py) — ОБНОВЛЕНО 2026-04-15
```python
# SPEED
_max_speed = 0.25
_min_speed = 0.05
_return_speed = 0.20

# PURE PURSUIT
_lookahead = 1.5
_reach_tol = 0.5

# OBSTACLE AVOIDANCE (proportional)
_safety_far = 2.0            # beyond: full speed
_safety_near = 0.7           # below: min_speed
_safety_half = 90°           # ±90° scan sector

# COLLISION EMERGENCY
_collision_range = 0.40      # hard stop threshold
_collision_speed = 0.15
_collision_duration = 1.5

# PLANNER
_inflate_cells = 3           # 15cm at 0.05 res
_min_cluster_cells = 12
_unknown_penalty = 2.0

# BLACKLIST
_blacklist_radius = 0.5
_blacklist_ttl = 45.0
_min_path_dist = 0.15

# LiDAR noise / chassis
rmin_valid = 0.12
# Chassis angle filter: ±46°, ±134° (±8° window), r < 0.35m
```

## Исправленные баги — справка

### Новые (2026-04-15)
| # | Проблема | Фикс |
|---|---------|------|
| 10 | Collision range слишком близко (0.25м, нет времени тормозить) | 0.25 → 0.40м |
| 11 | Safety thresholds слишком поздние | near 0.5→0.7, far 1.5→2.0 |
| 12 | Repulsive force слишком слабая у стен | 0.15 → 0.25 |
| 13 | Inflate маленькая — пути впритирку к стенам | 2 → 3 ячейки |
| 14 | Escape vector мог толкнуть в другую стену | проверка esc_sector, hover если блокирован |
| 15 | Heartbeat шёл со старой скоростью на 1 цикл после emergency | мгновенный `_set_cmd(0,0,...)` |
| 16 | RTH A* не чистил inflation у дрона/дома → fail → прямая через стены | `clear_around` для обеих точек |
| 17 | Debug grid-dump + scan-debug засоряли логи | убраны |

### Старые (2026-04-14)
| # | Проблема | Фикс | Файл |
|---|---------|------|------|
| 1 | Неправильное имя модели дрона | default `--model x500_warehouse_0` | gt_to_tf.py, gt_to_px4_vio.py |
| 2 | Нет LaserScan бриджа + TF lidar_link | Бридж + static TF | start_all_explore.sh, explore.launch.py |
| 3 | A* start в inflated зоне | `clear_around()`, inflate 10→4 | explore_mission.py |
| 4 | Frontier planner завершается рано | blacklist tuning, rate limiting | explore_mission.py |
| 5 | A* не находит путь (inflation перекрывает) | inflate 4→2, unknown_penalty 5→2, fallback A* | explore_mission.py |
| 6 | LiDAR видит шасси → ложные collision | rmin_valid 0.05→0.25 | explore_mission.py |
| 7 | Бесконечный skip frontier loop | bresenham blocks unknown, path_dist fallback, skip_count→blacklist, 75th pctl goal | explore_mission.py |
| 8-9 | Chassis 0.25м → throttle + Y drift | Angle-based chassis filter (±46°, ±134°) | explore_mission.py |

## Известные нюансы
- PX4 не принимает ARM после предыдущего полёта → нужен полный перезапуск — `run_explore_full.sh` делает это
- WSL `bash -c` ломает `$(seq ...)` — писать скрипты на диск
- Триптих записывает MP4 в `recordings/triptych_<ts>.mp4`
- `colcon build --symlink-install --packages-select drone_bringup` после изменений launch
- Gazebo загрузка ~10-15с, PX4 DDS ~20-30с, SLAM /map ~5-10с после launch
- `tf2_echo map base_link` зависает в WSL2 — НЕ использовать
- Mission stdout → `/tmp/explore_mission_stdout.log`, planner → `/tmp/explore_mission.log`
- LiDAR x500 видит шасси на ~0.22м (±46°, ±134°) — отфильтровано angle-based filter
- При `_inflate_cells=3` узкие проходы (< 40см) могут блокироваться → работает fallback A* без инфляции
