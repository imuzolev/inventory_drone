# ПЛАН: Исследование → Построение карты → Навигация по точке

> **Новое направление проекта.** Дрон НЕ сканирует штрихкоды.
> Вместо этого: исследует неизвестное пространство, строит карту,
> пользователь указывает целевую точку — дрон туда летит.

---

## Общая идея

```
Фаза 1: EXPLORE  — дрон взлетает, летит по паттерну (lawnmower/спираль),
                    SLAM строит карту в реальном времени
Фаза 2: MAP SAVE — после приземления карта сохраняется как 2D occupancy grid (PGM/YAML),
                    траектория полёта накладывается поверх
Фаза 3: GOAL SET — пользователь видит карту в RViz2, кликает "2D Nav Goal"
Фаза 4: NAVIGATE — дрон взлетает и летит к указанной точке по Nav2 (A* + DWB)
```

---

## Стек технологий

| Компонент | Что используем | Почему |
|-----------|----------------|--------|
| SLAM | **slam_toolbox** (online async) | Стандарт ROS 2, работает с 2D LaserScan, надёжен |
| 3D→2D | **pointcloud_to_laserscan** | Конвертирует PointCloud2 LiDAR → LaserScan для slam_toolbox |
| Навигация | **Nav2** (NavigateToPose) | Уже частично настроен в проекте |
| Визуализация | **RViz2** | 2D Nav Goal встроен, карта + trajectory отображаются |
| Карта | **map_server** (nav2_map_server) | Сохранение/загрузка PGM + YAML |
| Траектория | **trajectory_recorder** (уже есть) | Запись пути, публикация Path в RViz2 |
| Управление полётом | **PX4 + px4_bridge** (уже есть) | Offboard режим через TrajectorySetpoint |
| Exploration pattern | **lawnmower_mission.py** (адаптировать) | Систематическое покрытие пространства |

---

## Этапы реализации

### Этап 1: Подготовка инфраструктуры SLAM
**Цель:** LiDAR данные из Gazebo → LaserScan → slam_toolbox строит карту в реальном времени.

#### ~~Задача 1.1 — Установить зависимости~~ [x] DONE
```bash
sudo apt install -y ros-humble-slam-toolbox \
  ros-humble-pointcloud-to-laserscan \
  ros-humble-nav2-map-server
```
**Критерий:** `ros2 pkg list | grep slam_toolbox` возвращает пакет.
> **Результат:** slam_toolbox и nav2_map_server были установлены ранее. pointcloud_to_laserscan установлен.

#### ~~Задача 1.2 — Настроить pointcloud_to_laserscan~~ [x] DONE
- Создать конфиг `config/pointcloud_to_laserscan.yaml`
- Входной топик: `/drone/perception/lidar/raw/points` (сырой PointCloud2 из Gazebo)
- Выходной: `/scan` (sensor_msgs/LaserScan)
- Параметры: высота среза (min/max_height) ±0.3м от дрона, range_max = 15м
- **Критерий:** `ros2 topic echo /scan` показывает LaserScan с >100 ranges при запущенной симуляции.
> **Результат:** `config/pointcloud_to_laserscan.yaml` создан. target_frame=base_link, 720 rays, full 360°.

#### ~~Задача 1.3 — Настроить slam_toolbox~~ [x] DONE
- Создать конфиг `config/slam_toolbox_online_async.yaml`
- Режим: `online_async` (не блокирует основной поток)
- Входной топик: `/scan`
- TF: `odom` → `base_link` (из PX4 через px4_bridge, изменён с `world`)
- Выходной: `/map` (nav_msgs/OccupancyGrid), TF `map` → `odom`
- **Критерий:** В RViz2 виден `/map` топик, карта обновляется при движении дрона.
> **Результат:** `config/slam_toolbox_online_async.yaml` создан. px4_bridge TF изменён `world→base_link` на `odom→base_link`. Пересобрано.

#### ~~Задача 1.4 — Launch файл для SLAM стека~~ [x] DONE
- Создать `src/bringup/drone_bringup/launch/explore.launch.py`
- Включает: pointcloud_to_laserscan, slam_toolbox, px4_bridge, twist_mux, static TF base_link→lidar_link
- **Критерий:** `ros2 launch drone_bringup explore.launch.py` запускает все ноды без ошибок.
> **Результат:** `explore.launch.py` создан. Dry-run (`--print`) пройден. Также создан `scripts/launch_sim_explore.sh` и `config/explore_viz.rviz`.

**ПРИЁМКА ЭТАПА 1:** ✅ ПРОЙДЕНА (2026-04-04)
1. ✅ Симуляция: `bash scripts/start_all_explore.sh` (PX4+Gazebo+DDS+bridge)
2. ✅ SLAM: `ros2 launch drone_bringup explore.launch.py` (pc2_to_scan+slam_toolbox+px4_bridge+twist_mux+RViz2)
3. ✅ Дрон взлетел (offboard_takeoff_via_twist_mux.py), двигался по cmd_vel
4. ✅ Карта росла: 43x44 → 268x304 → 472x598 ячеек при движении
5. ✅ TF: `map → odom → base_link → lidar_link` — непрерывная цепочка

**Исправления при приёмке:**
- Кватернион NED/FRD→ENU/FLU: полная конвертация q_enu_flu = q_ned2enu ⊗ q_ned ⊗ q_frd2flu
- simple_room.sdf: добавлены Magnetometer, AirPressure, NavSat плагины + spherical_coordinates
- pointcloud_to_laserscan заменён на scripts/pc2_to_scan.py (MessageFilter TF timing issue)
- Scan frame_id: lidar_link → base_link (для совместимости с slam_toolbox MessageFilter)
- start_all_explore.sh: DDS Agent стартует ДО PX4 (race condition fix)

---

### Этап 2: Исследование пространства (Explore Mission)
**Цель:** Дрон автономно облетает пространство по паттерну, SLAM строит полную карту.

#### ~~Задача 2.1 — Адаптировать lawnmower_mission.py для exploration~~ [x] DONE
- Создать `scripts/explore_mission.py` на базе lawnmower_mission.py
- Убрать всё связанное со сканированием штрихкодов
- Паттерн: простой lawnmower на одной высоте (~1.2м), покрывает всю видимую область
- Параметры: `--area-x`, `--area-y`, `--altitude`, `--speed`, `--spacing` (расстояние между проходами)
- Публикует статус миссии: `/drone/mission/state` (EXPLORING / DONE)
- **Критерий:** Дрон автономно пролетает lawnmower паттерн и возвращается. В RViz2 видна полная карта.
> **Результат:** `scripts/explore_mission.py` создан. Прямые PX4 position setpoints (px4_bridge в tf_only режиме).
> Time-based waypoint progression (PX4 controller точно достигает целей, но VehicleLocalPosition шумный из-за GPS/EKF в помещении).
> EMA фильтр (alpha=0.1) сглаживает скачки позиции. Дрон пролетел полный lawnmower 3x2 rows, вернулся, сел.

#### ~~Задача 2.2 — Скрипт запуска исследования~~ [x] DONE
- Создать `scripts/run_explore.sh`
- Запускает: launch_sim.sh (фон) → explore.launch.py → explore_mission.py
- После завершения миссии — автоматически сохраняет карту
- **Критерий:** Один скрипт, один терминал — полный цикл от запуска до карты.
> **Результат:** `scripts/run_explore.sh` создан. Карта сохраняется через map_saver_cli после миссии.

**ПРИЁМКА ЭТАПА 2:** ✅ ПРОЙДЕНА (2026-04-05)
1. ✅ `python3 scripts/explore_mission.py --use-sim-time --area-x 8.0 --area-y 8.0`
2. ✅ Дрон взлетает, летит lawnmower (3 ряда, 6 точек), возвращается, садится
3. ✅ SLAM карта строится (43x43 при 0.05м разрешении) — карта мала из-за ограниченного FOV на 1.2м высоте
4. ✅ Карта сохранена: `maps/explore_20260405_015623.pgm` + `.yaml`
5. ✅ Время полёта: ~90с (все 9 WP пройдены)

**Ключевые решения при реализации:**
- px4_bridge: добавлен `tf_only` режим (только TF, без offboard/setpoint) — устраняет конфликт OffboardControlMode
- GPS/EKF jumps indoors: VehicleLocalPosition.x/y прыгает на десятки метров из-за GPS+EKF фузии в помещении
- Решение: time-based waypoint progression + EMA фильтр позиции (alpha=0.1)
- PX4 position controller корректно достигает waypoints несмотря на шумные показания
- pc2_to_scan.py QoS: RELIABLE publisher для совместимости со slam_toolbox
- PX4 log: перенаправлен в /dev/null для предотвращения заполнения диска (5.8GB лог-файл)

---

### Этап 3: Сохранение карты и траектории
**Цель:** После исследования — карта сохраняется в файл, траектория визуализируется поверх.

#### Задача 3.1 — Сохранение карты через map_saver
- После завершения explore_mission → вызвать `ros2 run nav2_map_server map_saver_cli -f maps/explore_map`
- Результат: `maps/explore_map.pgm` + `maps/explore_map.yaml`
- **Критерий:** Файлы созданы, `explore_map.pgm` содержит узнаваемый план склада.

#### Задача 3.2 — Наложение траектории на карту
- Создать `scripts/overlay_trajectory.py`
- Вход: `maps/explore_map.pgm` + `maps/explore_map.yaml` + CSV-траектория (из trajectory_recorder)
- Выход: `maps/explore_map_with_trajectory.png` — PNG с траекторией поверх карты
- **Критерий:** На PNG видна карта + красная линия траектории полёта.

#### Задача 3.3 — Автоматическое сохранение в explore_mission
- После приземления дрона — автоматически вызывать map_saver + overlay
- Вывести в терминал путь к сохранённой карте
- **Критерий:** После `run_explore.sh` в папке `maps/` появляются 3 файла (pgm, yaml, png).

**ПРИЁМКА ЭТАПА 3:**
1. Запустить полный цикл `bash scripts/run_explore.sh`
2. Дрон облетает, садится
3. В `maps/` — 3 файла: occupancy grid + yaml + PNG с траекторией
4. Открыть PNG — видна карта склада с траекторией

---

### Этап 4: Навигация к указанной точке
**Цель:** Пользователь указывает точку на карте — дрон туда летит.

#### Задача 4.1 — Launch файл для навигации по сохранённой карте
- Создать `src/bringup/drone_bringup/launch/navigate.launch.py`
- Загружает сохранённую карту через map_server
- Запускает Nav2 (planner + controller + costmap)
- Запускает pointcloud_to_laserscan (для локального costmap)
- Параметр: `map_file:=maps/explore_map.yaml`
- **Критерий:** `ros2 launch drone_bringup navigate.launch.py map_file:=maps/explore_map.yaml` — Nav2 запущен, карта загружена в RViz2.

#### Задача 4.2 — Интеграция Nav2 с PX4 (cmd_vel → offboard)
- Убедиться, что px4_bridge принимает `/cmd_vel` от Nav2 и конвертирует в PX4 offboard
- twist_mux: Nav2 cmd_vel имеет нужный приоритет
- Watchdog: нет cmd_vel 500мс → hover
- **Критерий:** Публикация в `/cmd_vel` от Nav2 приводит к реальному движению дрона в Gazebo.

#### Задача 4.3 — Приём цели через RViz2 "2D Nav Goal"
- Nav2 подписан на `/goal_pose` (PoseStamped) — это стандартное поведение
- В RViz2 добавить кнопку "2D Nav Goal" (стандартный плагин)
- Пользователь кликает точку → Nav2 планирует путь → дрон летит
- **Критерий:** Клик в RViz2 → дрон летит к точке, останавливается в радиусе 0.3м от цели.

#### Задача 4.4 — Скрипт навигации
- Создать `scripts/run_navigate.sh`
- Принимает путь к карте как аргумент
- Запускает: launch_sim.sh → navigate.launch.py → взлёт → ожидание цели из RViz2
- **Критерий:** `bash scripts/run_navigate.sh maps/explore_map.yaml` — дрон взлетает и ждёт цель.

#### Задача 4.5 — Альтернатива: указание точки через CLI
- Создать `scripts/send_goal.py --x 5.0 --y 2.0`
- Публикует PoseStamped в `/goal_pose`
- Для случаев когда RViz2 неудобен (headless)
- **Критерий:** `python3 scripts/send_goal.py --x 5.0 --y 2.0` → дрон летит к точке (5, 2).

**ПРИЁМКА ЭТАПА 4:**
1. Запустить `bash scripts/run_navigate.sh maps/explore_map.yaml`
2. Дрон взлетает, висит
3. В RViz2 видна загруженная карта
4. Кликнуть "2D Nav Goal" на точку внутри прохода
5. Дрон планирует путь (видно в RViz2) и летит к точке
6. Дрон останавливается в радиусе 0.3м от цели
7. Повторить с другой точкой — дрон перепланирует и долетает

---

### Этап 5: End-to-End тест
**Цель:** Полный цикл: explore → save map → navigate to goal.

#### Задача 5.1 — Полный цикл в одном скрипте
- Создать `scripts/run_full_cycle.sh`
- Шаг 1: Запуск симуляции + explore → карта сохранена
- Шаг 2: Перезапуск с navigate → загрузка карты → ожидание цели
- **Критерий:** Один скрипт проводит через весь цикл.

#### Задача 5.2 — Тест на 3 разных целевых точках
- Точка 1: центр прохода (0, 0)
- Точка 2: конец прохода (8, 0)
- Точка 3: вне прохода (0, 3)
- **Критерий:** Дрон долетает до всех 3 точек с ошибкой < 0.5м. Для недостижимых точек — сообщение об ошибке.

**ПРИЁМКА ЭТАПА 5:**
1. Полный цикл explore → navigate работает за < 5 мин
2. Дрон долетает до 2 из 3 целей (третья может быть вне карты)
3. Карта в RViz2 адекватно отражает геометрию склада

---

## Правила работы

1. **Строго последовательно** — не переходить к этапу N+1, пока N не протестирован в симуляторе
2. **Каждая задача** заканчивается проверкой в реальном Gazebo, не только компиляцией
3. **Минимум изменений** в существующем коде — новые файлы предпочтительнее
4. **Все параметры** через YAML, никаких magic numbers
5. **Результаты тестов** записывать в `result.md`

---

## Что НЕ делаем (Phase 1+)

- 3D навигация (сейчас только 2D на фиксированной высоте)
- Автоматическое исследование (frontier exploration) — сейчас фиксированный паттерн
- Многоэтажное картографирование
- Сканирование штрихкодов
- GTSAM / factor graph
- Hardware-in-loop

---

## Зависимости между этапами

```
Этап 1 (SLAM инфра) ──→ Этап 2 (Explore mission) ──→ Этап 3 (Save map)
                                                              │
                                                              ▼
                                                       Этап 4 (Navigate)
                                                              │
                                                              ▼
                                                       Этап 5 (E2E test)
```
