# UE5 Migration — Progress Tracker

> Обновляется после каждого gate. Формат статусов: `[ ]` — не начата, `[~]` — в работе, `[x]` — DONE (gate пройден), `[!]` — заблокировано (ждёт пользователя или upstream).
>
> См. `PLAN_UE5_MIGRATION.md` — детальные критерии приёмки по каждой задаче.

---

## Статусы

- [x] **Task 0** — Подготовка ветки и бэкап
  - Ветка `ue5-migration` создана, `ue5/` инициализирован
  - Commit `50f2158`, tag `ue5-task00-done`

- [x] **Task 1** — Выбор фреймворка UE5 ↔ PX4/ROS 2
  - Выбран **Cosys-AirSim**, tag `5.2-v3.3` (ветка `5.2.1`)
  - Альтернативы (Project AirSim, Colosseum, MS AirSim, Pegasus) отклонены
  - Детали: `ue5/FRAMEWORK_DECISION.md`
  - Commit `5590f26`, tag `ue5-task01-done`

- [x] **Task 2** — Инвентаризация карты склада (частично — скриншоты на Task 3 gate)
  - Целевая карта: `Content/warehouse/maps/factory.umap` в UE 5.2 проекте
  - Детали: `ue5/MAP_INVENTORY.md`
  - Commit `9eac52c`, tag `ue5-task02-done`

- [x] **Task 3** — Установка UE 5.2 + Cosys-AirSim, сборка тестового Blocks
  - ✅ Legacy Microsoft AirSim + ProjectAirSim удалены; .uplugin манифесты в `ue5/legacy_backup/`
  - ✅ Blocks перемещён в `ue5/Blocks/` (с 6.9 GB до 1.8 GB, LFS tracking через `.gitattributes`)
  - ✅ Cosys-AirSim 5.2.1 склонирован в `ue5/Cosys-AirSim/` (gitignored; нужен для ROS 2 wrapper источников на Task 5)
  - ✅ Precompiled plugin `AirSim_plugin_Windows_52_33` (295 MB zip) распакован в `ue5/Blocks/Plugins/AirSim/` (969 MB без .pdb)
  - ✅ `settings.json` переписан под PX4Multirotor + 32ch LiDAR + 2 камеры (соответствует x500_warehouse контракту). Notes: `ue5/Blocks/SETTINGS_NOTES.md`
  - ✅ `BlocksEditor` успешно пересобран с Cosys-AirSim за 51 сек (`UnrealEditor-AirSim.dll` готов)
  - ✅ **Sanity-gate пройден** через Python API (`ue5/scripts/ue5_simpleflight_smoke.py`): takeoff → z=2.26m, forward 1 m/s × 3s → x=2.12m, land, disarm. SimpleFlight + Cosys-AirSim API (TCP 41451) работают.
  - ⚠️ Gotcha: старый `settings.json` был в `C:/Program Files/Epic Games/UE_5.2/Engine/Binaries/Win64/` (SettingsVersion 1.2) — AirSim подхватывал его раньше нашего. Забэкаплен и убран. `Documents/AirSim/settings.json` синхронизирован с `ue5/Blocks/settings.json` (PX4Multirotor).
  - Commits `bb5db0e` (setup) + `2c15a1f` (progress) + финальный task03-done commit, tag `ue5-task03-done`
- [x] **Task 4** — PX4 SITL + AirSim bridge (WSL ↔ Windows)
  - ✅ WSL2 mirrored networking активирован (`C:/Users/Иван/.wslconfig` → `networkingMode=mirrored`, `hostAddressLoopback=true`). Bidirectional 127.0.0.1 проверен в обе стороны (Windows→WSL и WSL→Windows).
  - ✅ `ue5/scripts/ue5_px4_sitl.sh` — запускает PX4 SITL (`make px4_sitl_default none_iris`) c `PX4_SIM_HOSTNAME=localhost`. Убивает предыдущие SITL перед стартом.
  - ✅ `ue5/scripts/ue5_task04_gate.py` — 60s watchdog через AirSim Python API (z drift / velocity / NaN / disconnect).
  - ✅ **Gate пройден:** UE (game mode) + PX4 SITL через tmux → `Simulator connected on TCP port 4560` → `commander takeoff` → дрон поднялся на 2.55 m (NED z=-2.55). `listener vehicle_local_position`: `xy_valid/z_valid/v_xy_valid/v_z_valid=True`, `dist_bottom=2.59m`. 60s hover: z drift 0.140m (бюджет 1.5), |v|max 0.083 m/s (бюджет 1.0).
  - ⚠️ Gotcha: PX4 `make ... none_iris` создаёт интерактивный `pxh>` shell → запускать через tmux, команды отправлять `tmux send-keys -t px4 'commander takeoff' Enter`. FIFO stdin не работает (EOF закрывает make).
  - ⚠️ Gotcha: параметр `COM_OBL_ACT` удалён из `settings.json` и `Documents/AirSim/settings.json` — PX4 не знает о нём, в логах был `ERROR [mavlink] Unknown param name: COM_OBL_ACT`. Функционально не влиял, но шумел.
  - Tag: `ue5-task04-done`
- [x] **Task 5** — AirSim ROS 2 wrapper (топики + TF)
  - ✅ `airsim_ros_pkgs` + `airsim_interfaces` собраны в `ue5/Cosys-AirSim/ros2/` (colcon, `-DCMAKE_BUILD_TYPE=Release`). Зависимости: rpclib 2.3.0 в `external/rpclib/`, Eigen 3.4.0 в `AirLib/deps/eigen3/`, apt: `ros-humble-mavros-msgs`, `ros-humble-geographic-msgs`.
  - ✅ CycloneDDS unicast-only конфиг: `ue5/config/cyclonedds_loopback.xml` (`AllowMulticast=false`, peer=localhost, interface=lo). Без него `ros2 topic list` висит на WSL2 mirrored net.
  - ✅ Launcher: `ue5/scripts/ue5_airsim_node.sh` — экспортирует `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` + `CYCLONEDDS_URI`, source workspace, запускает `airsim_node` с консервативными таймерами.
  - ✅ **Gate пройден (20.04.26 12:25):**
    - `ros2 topic list` → 20 айрсим-топиков (`/airsim_node/PX4/odom_local`, `/imu/Imu`, `/lidar/points/Lidar1`, `/forward_Scene/image`, `/down_Scene/image`, …) + `/tf`, `/tf_static`
    - Частоты 20s сэмплирование: odom=100.15 Hz, imu=100.05 Hz, tf=100 Hz, lidar=1.30 Hz, forward cam=2.00 Hz, down cam=2.00 Hz. odom внутри gate-диапазона 30–100 Hz.
    - `ros2 run tf2_ros tf2_echo world PX4/odom_local` — при `commander takeoff` показывает z≈2.5m, обновляется каждый тик. TF дерево: `world → PX4 (static) → PX4/odom_local → {Lidar1, forward_body, down_body, …}`.
  - ⚠️ Gotcha: `airsim_ros_wrapper.cpp` создавал таймеры img/lidar/gpulidar/echo на sub-nodes (`nh_img_`, `nh_lidar_`, …), но `airsim_node.cpp` добавляет в MultiThreadedExecutor только `nh_` → таймеры не срабатывали, lidar/cameras публиковали 0 Hz. Патч (4 строки) → `ue5/patches/cosys_airsim_timer_fix.patch`. Исходники в `.gitignore`, при переклоне Cosys-AirSim применять патч заново.
  - ⚠️ Gotcha: slow RPC (`simGetImages` ~500ms, `getLidarData` ~750ms) + Reentrant callback group → concurrent-saturation при высоких частотах. Безопасные значения: `update_airsim_img_response=0.5` (2 Hz), `update_lidar=0.1` (эффективно ~1-2 Hz), `update_airsim_control=0.01` (100 Hz odom/IMU).
  - ⚠️ Gotcha: Vehicle называется `PX4` (из settings.json), а не `Drone1` как в плане → топики `/airsim_node/PX4/...`, TF `world → PX4`.
  - Tag: `ue5-task05-done`
- [x] **Task 6** — Topic & frame remapping (КРИТИЧНО)
  - ✅ `ue5/nodes/ue5_frame_adapter.py` — Python relay (subscribe airsim → republish Gazebo names, rewrite frame_id, filter TF).
  - ✅ `ue5/launch/ue5_bringup.launch.py` — airsim_node + adapter + 5 Gazebo static TFs + map→odom identity. Launch-smoke pass (15 entities).
  - ✅ `ue5/scripts/ue5_bringup.sh` — shell wrapper (env + sources + kill prev + `ros2 launch`).
  - ✅ **Корневая причина `lidar=0` найдена:** WSL2 mirrored networking шлёт 127.0.0.1 через `loopback0` (MTU 1500), не `lo` (MTU 65536). PointCloud2 (~24 KB) → IP-фрагментация → Hyper-V virt switch дропает 83% фрагментов (`/proc/net/snmp` ReasmFails=91650 / 110108). **Fix:** `ue5/config/cyclonedds_loopback.xml` → `MaxMessageSize=1400 B` + `FragmentSize=1344 B` (RTPS сам фрагментирует под MTU с NACK-recovery, IP-фрагментация больше не нужна).
  - ✅ Cameras `sensor_qos` (BE) — RELIABLE 230 KB/frame на том же loopback'е захлёбывался в fragment-retry loops (10 Hz → 1-2 Hz). BE это ROS 2 convention для `sensor_msgs/Image` в любом случае.
  - ✅ Bringup default `img_every_n_sec=0.5` (2Hz) → `0.1` (10Hz) в `ue5_bringup.launch.py` — matches Gazebo-контракт.
  - ✅ `UnrealLidarSensor.cpp` DrawPoint lifetime `1/(freq*2)` → `1.05/freq` (50ms → 105ms, как у GPULidar) — `DrawDebugPoints: true` перестал мигать между скан-циклами при 10Hz.
  - ✅ `SubWindows` в `settings.json` — два окна камер `forward`/`down` поверх UE viewport (визуализация внутри UE).
  - ✅ **Gate пройден (21.04.26):** `ros2 topic hz`:
    - `/drone/perception/lidar/raw/points` → **10.911 Hz** (32ch, ~200 KB/msg)
    - `/drone/camera/forward/image_raw` → **10.914 Hz**
    - `/drone/camera/down/image_raw` → **10.905 Hz**
    - TF tree полный: `map → odom → base_link → {lidar_link, camera_forward_link, camera_down_link, camera_down_optical_frame}`
  - ⚠️ Gotcha: vendored patch в `ue5/Blocks/Plugins/AirSim/Source/UnrealSensors/UnrealLidarSensor.cpp:223` (и зеркальный в `ue5/Cosys-AirSim/...`). При апдейте Cosys-AirSim помнить — применять заново (либо форкнуть upstream).
  - ⚠️ Gotcha: GPULidar пробовал как решение flicker'а — Cosys-AirSim не поддерживает его для Multirotor: «GPULiDAR sensor from MultiRotor vehicle as this combination is not supported».
  - Tag: `ue5-task06-done`
- [x] **Task 7** — Импорт купленной карты в AirSim-проект
  - ✅ `factory.umap` уже лежал в `ue5/Blocks/Content/warehouse/maps/` с Task 3 (перенесён вместе с Blocks-проектом). `DefaultEngine.ini` → `GameDefaultMap=/Game/warehouse/maps/factory.factory`. «Миграция» свелась к переключить launcher + починить спавн + починить UE crash.
  - ✅ `ue5/scripts/ue5_launch_game.sh` default `BlocksMap → factory` (для задач 7+).
  - ✅ **UE crash fix:** первый запуск factory падал на `Assertion !bPostTickComponentUpdate [LevelTick.cpp:887]`. Callstack в крэш-репортере указал на **`UAirBlueprintLib::DrawPoint()` из `UnrealLidarSensor::getPointCloud`**. При большой геометрии (factory ~280 мешей) дебаг-точки `DrawDebugPoints: true` создают UE-компоненты во время PostTick → assertion. Fix: `DrawDebugPoints: false` в settings.json для Lidar1 (визуализация теперь через RViz2, а не UE viewport).
  - ✅ **Spawn inside warehouse:** PlayerStart в factory.umap в (0,0,0) world, там static-меш (упирается). Нашёл свободную точку через Python-scan `simSetVehiclePose` + `simGetCollisionInfo`. Бейкнул в `settings.json` `Vehicles.PX4.X/Y/Z = (0.0, -3.0, -1.0)` → дрон спавнится в центральном проходе склада.
  - ✅ **Gate пройден (22.04.26):**
    - **UE:** factory грузится за 2.5с, AirSim API ready 2с, дрон в (0.00,-3.00,0.26) world NED, forward-камера показывает кирпичные стены, два вилочных погрузчика, стеллажи, столбы, бетонный пол с разметкой (см. `ue5/logs/factory_takeoff_forward.png`).
    - **PX4:** `commander takeoff` → drone hover на **z=-2.24м** (2.24м вверх), |v|≈0, NAV_TAKEOFF_ALTITUDE=2.5m default применился.
    - **ROS 2:** `/drone/perception/lidar/raw/points` **10.008 Hz**, `/drone/camera/forward/image_raw` **10.066 Hz**, `/drone/camera/down/image_raw` **10.104 Hz** — все в Gazebo-контракте ±20%.
    - **LiDAR geometry:** 16384 pts/scan (32ch full), X∈[-24.9,+18.7]м, Y∈[-39,+10]м, Z∈[-7.4,+2.7]м → видит потолок 7.4м, пол, стены 25-40м в горизонте, 360° coverage равномерное (~4096 pts/quadrant).
    - **TF:** `base_link → {lidar_link (0,0,0.06), camera_forward_link (pitch -5.73°), camera_down_link (pitch -90°), camera_down_optical_frame (REP-103 quat)}` — Gazebo-совместимо.
  - ⚠️ Gotcha: `simGetVehiclePose()` без имени возвращает pose относительно spawn'а дрона (его локальный NED origin), НЕ world NED. Для world pose — `simGetObjectPose("PX4")`.
  - ⚠️ Gotcha: `DrawDebugPoints: true` в factory масштабе → UE crash на PostTick. Держать **false** на полных картах. На пустых (BlocksMap) безопасно.
  - ⚠️ Gotcha: в factory использован World Partition (log: `UWorldPartitionStreamingPolicy: CellsToActivate(4)`). Annotation и WP работают нормально с нашим pipeline-ом — крэш был НЕ от этого (красный след).
  - Tag: `ue5-task07-done`
- [x] **Task 8** — SLAM (slam_toolbox) поверх UE5
  - ✅ `ue5/launch/ue5_slam.launch.py` — включает `ue5_bringup.launch.py` (с `publish_map_odom_identity:=false`, slam владеет `map→odom`) + `pc2_to_scan` + `scan_level_filter` + `slam_toolbox` (async, wall-clock).
  - ✅ `ue5/scripts/ue5_slam.sh` — shell wrapper (env + source + kill prev stack + `ros2 launch`). Симметричен `ue5_bringup.sh` + cross-project guard (ArduCopter/open_field.sdf).
  - ✅ `ue5/scripts/probe_map.py` + `save_map.py` — WSL2-friendly gate probes (обходят hang `ros2 topic list` по daemon timeout).
  - ✅ **Fix: `MaxAutoParticipantIndex` default=9 слишком мало.** Стек UE5 SLAM поднимает 10+ участников (airsim_node, frame_adapter, 5 static TFs, pc2_to_scan, scan_level_filter, slam_toolbox, + ad-hoc ros2 CLI) — 9-й процесс падал с `Failed to find a free participant index for domain 17`. Поднял до 60 в `ue5/config/cyclonedds_loopback.xml`.
  - ✅ **Gate пройден (22.04.26):**
    - Старт: дрон в спауне (0, -3, 0.26) NED, `/map` 40×14 (2×0.7 м) — только ближний пол/стена.
    - Takeoff на z=-2.28, forward 3.5 м → yaw 90° → back ~3 м → yaw 0°. Финальная поза (11.10, -4.64, -2.42).
    - После движения `/map` 594×311 @ 5 cm = **29.7 × 15.55 м**, origin=(-14.74, -6.94), free=19236, occupied=1164, unknown=164334.
    - TF дерево целое: `map → odom → base_link → lidar_link` (все три lookup'а из нового участника с 8-sec discovery wait).
    - pc2_to_scan: stable 10 Hz, 511/720 hits/scan (LiDAR видит стены/потолок в 2D-срезе ±0.3 м вокруг лидара).
    - scan_level_filter: passed=2851 dropped=0 (roll/pitch в пределах ±5°).
    - `slam_toolbox: Registering sensor: [Custom Described Lidar]` + активно публикует `/map`, `/slam_toolbox/feedback`, `/slam_toolbox/graph_visualization`.
    - Артефакт: `ue5/logs/task08_map.{pgm,yaml}` (184 KB).
  - ⚠️ Gotcha: AirSim-lidar `msg.header.stamp` отстаёт от wall-clock на UE uptime при старте (~10-20 сек). Не ломает SLAM: TF odom→base_link от airsim_node имеет тот же timebase, что и scan, а static TFs stamp-independent для lookup.
  - ⚠️ Gotcha: `ros2 topic list` с daemon хэнгается (60s XML-RPC timeout) на WSL2 mirrored. Использовать `--no-daemon` или rclpy-скрипты (`probe_map.py`). См. `project_wsl2_loopback_mtu.md`.
  - ⚠️ Gotcha: `moveByVelocityBodyFrameAsync` в AirSim Python API **работает** в PX4 mode (в отличие от `simSetVehiclePose` — тот конфликтует с PX4 lockstep). Используется для быстрых sanity-движений в UE5-тестах.
  - ⚠️ Gotcha: SLAM запускается с `use_sim_time:=false` — AirSim не публикует `/clock` (в отличие от Gazebo). YAML `slam_toolbox_online_async.yaml` имеет `use_sim_time: true` для Gazebo-кейса; launch перекрывает параметром.
  - Tag: `ue5-task08-done`
- [ ] **Task 9** — `scripts/ue5_run_explore.sh` + `ue5_run_goto.sh` + `ue5_present.sh`
- [ ] **Task 10** — End-to-end EXPLORE миссия в UE5
- [ ] **Task 11** — End-to-end GOTO миссия в UE5
- [ ] **Task 12** — Бенчмарк UE5 vs Gazebo + решение пользователя
- [ ] **Task 13** — Документация и хэндовер

---

## Открытые gate-вопросы пользователю

| # | Задача | Вопрос | Статус |
|---|---|---|---|
| G1 | Task 1 | UE 5.2.1 — совместима ли купленная карта? | Пользователь попросил проверить при Task 2 |
| G2 | Task 1 | Путь к карте | `C:\Users\Иван\Documents\Unreal Projects\Blocks` |
| G3 | Task 1 | Готов ли к ресайзу LiDAR если тормозит? | «По факту будем смотреть» |

---

## Риски в активном отслеживании

1. ~~**ROS 2 Humble vs Iron**~~ — снят на Task 5: собрался и работает на Humble после патча таймеров.
2. **CPU LiDAR** — GPU LiDAR не поддерживается для Multirotor. Нагрузка CPU на Task 6.
3. ~~**PX4 Lockstep / TCP bind**~~ — снят на Task 4: lockstep стабилен, `Simulator connected on TCP port 4560`.
4. **Низкая частота LiDAR/камер** — Task 5 показал ~1-2 Hz вместо 10 Hz из-за медленных RPC. На Task 6 проверить хватает ли это для SLAM / навигации, иначе профилировать.
