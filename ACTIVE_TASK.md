# ACTIVE TASK: Gazebo GUI застывает — статичная картинка при работающей симуляции

## Статус: DONE — 2026-04-15

## Фикс
- В `scripts/start_all_explore.sh` убраны принудительные software-render переменные
  (`LIBGL_ALWAYS_SOFTWARE=1`, `GALLIUM_DRIVER=llvmpipe`, `MESA_GL_VERSION_OVERRIDE=4.5`,
  `QT_QPA_PLATFORM=xcb`, `unset WAYLAND_DISPLAY`). Теперь WSLg использует аппаратный
  GL через d3d12.
- Подтверждение: RViz2 поднимается с `OpenGl version: 4.2 (GLSL 4.2)` (раньше с
  llvmpipe был software). Gazebo GUI обновляется в реальном времени.

## Проверено в полном прогоне (2026-04-15)
- T1 `start_all_explore.sh simple_room` — Gazebo ready за ~8с, без GL ошибок.
- T2 `explore.launch.py` — slam_toolbox/aruco_detector/twist_mux/RViz2 OK.
- T3 `explore_mission.py` — settling → ARM → takeoff (alt 1.0м) → EXPLORE
  (goal #1 (-1.15,3.69) reached) → goal #2 (-1.62,-5.33) → RTH
  → `home reached, dist=0.50` → precision-land → `VEHICLE_CMD_NAV_LAND`.

## Историческая информация (симптом до фикса)

## Симптом
- Во время последнего прогона (mission 10:29–10:41, коммит `ffc72a8`) в **окне Gazebo GUI
  всю миссию был виден только дрон на точке взлёта (3,3)** — статичная картинка, ни
  одного движения.
- При этом по всем остальным источникам дрон реально летал и сажался:
  - `ros2 topic echo /fmu/out/vehicle_local_position` шёл с изменяющимися координатами,
  - RViz2 рисовал map, обновлял pose, показывал explored карту,
  - `camera_viz` показывал живое видео с DOWN/SIDE камер (дрон двигался),
  - лог миссии корректно прошёл: EXPLORE → RTH → `home reached` → precision-land
    (lat_err 44.7см → 1.6см) → `VEHICLE_CMD_NAV_LAND`.
- Похоже на рендер-глюк Gazebo GUI (server работал, client завис).

## Что уже сделано (коммит `ffc72a8`, в main)
- 🟢 `aruco_dock` грузится в Gazebo (симлинк PX4 world).
- 🟢 Маркер на карте RViz (gt_world_publisher: циан + жёлтый ring).
- 🟢 Пост-landing хаос убран (explore_mission.py:1000).

## Что проверить следующим запуском

### 1. Воспроизводимость
Запустить миссию ещё раз:
```bash
# T1
wsl -d Ubuntu-22.04 -u imuzolev -- bash -c "cd /mnt/c/CORTEXIS/Drone_new_method && bash scripts/start_all_explore.sh simple_room"
# T2
wsl -d Ubuntu-22.04 -u imuzolev -- bash -c "source /opt/ros/humble/setup.bash && source install/setup.bash && export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp && ros2 launch drone_bringup explore.launch.py"
# T3
wsl -d Ubuntu-22.04 -u imuzolev -- bash -c "source /opt/ros/humble/setup.bash && source install/setup.bash && export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp && python3 -u scripts/explore_mission.py --use-sim-time"
```

### 2. Гипотезы по GUI-зависанию
- **WSLg / LIBGL_ALWAYS_SOFTWARE=1 / llvmpipe** — в `start_all_explore.sh:15-17` жёстко
  включён software-render. Возможно, при большом числе сенсоров (lidar + 2 камеры +
  gz_x500_warehouse) software-render просто не поспевает и GUI фризит после первой
  пары кадров. **Попробовать:** снять `LIBGL_ALWAYS_SOFTWARE=1` и `GALLIUM_DRIVER=llvmpipe`,
  посмотреть, подхватит ли WSL2 аппаратный GL.
- **`gz sim -g` (client) отваливается от server** — в ps-листинге они сепаратные
  процессы (PID 5919 и 5920 в первом запуске). Проверить: в следующий прогон
  после старта `gz topic -l` посмотреть `/gazebo/gui` или аналог, и убедиться, что
  client живой.
- **Camera rate vs GUI rate** — SIDE/DOWN обе 320×240@15Hz одновременно могут пожирать
  GPU-бюджет Ogre2. Попробовать временно понизить обе до 10 Hz для теста.
- **GZ_PARTITION / race** — `MicroXRCEAgent` и `gz sim` стартуют одновременно, иногда
  gz-client успевает подключиться до полной инициализации scene. Попробовать
  `sleep 3` между `MicroXRCEAgent` и `make px4_sitl` (сейчас всего sleep 1).

### 3. Диагностика при следующем запуске
- Открыть Gazebo GUI вручную через `gz sim -g` с параметром `--verbose=4` (вместо `-g`),
  смотреть, идут ли render-сообщения.
- Сравнить `/world/simple_room/pose/info` — приходят ли обновления (они и сейчас
  приходили, значит server ok).
- `glxinfo | grep renderer` внутри того же shell что запускает gz sim — проверить,
  какой именно GL рендерер подхватился.

### 4. Workaround
Если GUI всё равно зависает, а сам прогон миссии при этом работает — можно
временно убрать `gz sim -g` вообще (headless режим) и смотреть только RViz2 +
camera_viz. Хедлесс-флаг: `HEADLESS=1 make px4_sitl gz_x500_warehouse`.

## Ключевые файлы
- `scripts/start_all_explore.sh` — env-переменные для Gazebo render
- `simulation/models/x500_warehouse/model.sdf` — частоты камер 15 Hz
- `simulation/worlds/simple_room.sdf` (симлинкован в PX4 Tools/simulation/gz/worlds/)

## Предыдущий DONE (не трогать)
- 2026-04-15 `ffc72a8`: ArUco precision landing + dock model + map viz + post-LAND fix.
- 2026-04-14: Collision-free exploration (0 столкновений, 4 goals, RTH ok, map saved).
