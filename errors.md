# DRONE NEW METHOD — Журнал ошибок и решений

> База знаний проекта: каждая встреченная ошибка, причина, решение.
> **Перед поиском нового решения — сначала проверь этот файл.**
> Формат: ERR-NNN → симптом → причина → решение → файлы затронуты.

---

## ERR-001 — Airframe 4030: PX4_SIM_MODEL пустой → спавнится не та модель

**Дата:** 2026-03-09
**Фаза:** A.8
**Критичность:** CRITICAL

**Симптом:**
При запуске `make px4_sitl gz_x500_warehouse` PX4 спавнил стандартный x500 (без LiDAR и камеры) вместо x500_warehouse. Топики `/drone/perception/lidar/raw` и `/drone/camera/image_raw` не появлялись.

**Причина:**
В файле airframe 4030 была строка:
```sh
PX4_SIM_MODEL=
```
Это обнуляло переменную. Затем при sourcing базового airframe 4001_gz_x500 срабатывало:
```sh
PX4_SIM_MODEL=${PX4_SIM_MODEL:=x500}
```
Конструкция `:=` устанавливает значение только если переменная пуста — и т.к. она была обнулена, ставился `x500`.

Дополнительно путь sourcing был `\etc/...` вместо `${R}etc/...` — без переменной `${R}` (PX4 ROMFS root).

**Решение:**
Исправлен файл `ROMFS/px4fmu_common/init.d-posix/airframes/4030_gz_x500_warehouse`:
```sh
#!/bin/sh
#
# @name Gazebo x500 warehouse
#
# @type Quadrotor
#

PX4_SIM_MODEL=${PX4_SIM_MODEL:=x500_warehouse}

. ${R}etc/init.d-posix/airframes/4001_gz_x500
```

После исправления — `make px4_sitl_default` для пересборки ROMFS.

**Файлы:**
- `~/PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes/4030_gz_x500_warehouse`
- `~/PX4-Autopilot/build/px4_sitl_default/etc/init.d-posix/airframes/4030_gz_x500_warehouse` (генерируется)

**Урок:**
При создании нового PX4 airframe всегда использовать `${PX4_SIM_MODEL:=имя_модели}` (не пустое присвоение) и `${R}` для путей ROMFS. Проверять содержимое build-артефакта после сборки.

---

## ERR-002 — Модель x500_warehouse: двойная вложенность директории

**Дата:** 2026-03-09
**Фаза:** A.8
**Критичность:** CRITICAL

**Симптом:**
Gazebo не находит model.sdf для x500_warehouse. Модель не загружается даже при правильном `PX4_SIM_MODEL`.

**Причина:**
Файлы модели были скопированы в `models/x500_warehouse/x500_warehouse/model.sdf` (двойная вложенность), тогда как PX4/Gazebo ожидают `models/x500_warehouse/model.sdf`.

Справочная структура (рабочая модель x500):
```
models/x500/
├── model.config
├── model.sdf
└── thumbnails/
```

Фактическая (сломанная):
```
models/x500_warehouse/
└── x500_warehouse/
    ├── model.config
    └── model.sdf
```

**Решение:**
```bash
cd ~/PX4-Autopilot/Tools/simulation/gz/models/x500_warehouse
mv x500_warehouse/model.config .
mv x500_warehouse/model.sdf .
rmdir x500_warehouse
```

**Файлы:**
- `~/PX4-Autopilot/Tools/simulation/gz/models/x500_warehouse/model.config`
- `~/PX4-Autopilot/Tools/simulation/gz/models/x500_warehouse/model.sdf`

**Урок:**
При копировании моделей в PX4 всегда проверять структуру через `ls -laR` и сравнивать с эталонной моделью (например, x500). Формат: `models/<model_name>/model.sdf` — ровно один уровень.

---

## ERR-003 — WSL2 clock skew: предупреждения при colcon build

**Дата:** 2026-03-09
**Фаза:** A.7
**Критичность:** LOW (cosmetic)

**Симптом:**
```
gmake[2]: Warning: File '...compiler_depend.make' has modification time X.XXX s in the future
gmake[2]: warning: Clock skew detected. Your build may be incomplete.
```

**Причина:**
Рассинхронизация часов между Windows хостом и WSL2. Файловая система NTFS (через `/mnt/c/`) имеет timestamps от Windows, а WSL2 kernel может отставать.

**Решение:**
Безвредно для сборки — результат идентичен. Если мешает:
```bash
# Синхронизировать время WSL2 с хостом:
sudo hwclock -s
# Или:
sudo ntpdate time.windows.com
```

**Файлы:** Нет конкретных — затрагивает любую сборку через `/mnt/c/`.

**Урок:**
Игнорировать clock skew warnings при сборке на WSL2 + NTFS. Если нужна чистая сборка — можно перенести workspace в нативную ext4 файловую систему WSL (`~/workspace/` вместо `/mnt/c/`).

---

## ERR-004 — PX4 SITL гибнет от SIGHUP + отсутствует ros_gz_bridge

**Дата:** 2026-03-10
**Фаза:** A.9 (runtime-проверка)
**Критичность:** CRITICAL

**Симптом:**
1. `launch_sim.sh` запускает PX4 и Gazebo, но через ~20с PX4 умирает с "ninja: build stopped: interrupted by user" / "make: *** Hangup". Gazebo GUI остаётся, но дрон не управляется.
2. `/drone/perception/lidar/raw` не виден в ROS 2 (`ros2 topic echo` — "does not appear to be published yet"), хотя LiDAR работает на стороне Gazebo Transport.

**Причина:**
Две раздельных проблемы:

**4a) SIGHUP для PX4:** `make px4_sitl gz_x500_warehouse &` запускается в фоне в bash-скрипте. При запуске через `wsl -- bash script.sh` PX4 наследует группу процессов скрипта. Когда скрипт продолжает выполнение (sleep/source/wait), `make` получает SIGHUP и убивает PX4. Gazebo выживает, т.к. является отдельным процессом.

**4b) Отсутствие ros_gz_bridge:** Сенсоры x500_warehouse (LiDAR, камера) публикуют на **Gazebo Transport** (собственный протокол), а не на ROS 2 DDS. Пакет `ros-humble-ros-gzharmonic-bridge` не был установлен. Без него ROS 2 не видит данные сенсоров.

**Решение:**

1. **SIGHUP:** Обернуть фоновые процессы в `setsid`, чтобы создать новую сессию:
```sh
setsid make px4_sitl gz_x500_warehouse &
setsid MicroXRCEAgent udp4 -p 8888 &
```

2. **ros_gz_bridge:** Установить и запустить:
```sh
sudo apt install ros-humble-ros-gzharmonic-bridge
ros2 run ros_gz_bridge parameter_bridge \
    /drone/perception/lidar/raw/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked \
    /drone/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image \
    /drone/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo \
    /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock &
```

3. **set -u:** ROS 2 setup.bash использует неинициализированные переменные — `set -u` вызывает crash. Заменить `set -euo pipefail` на `set -eo pipefail` и точечно `set +u` / `set -u` вокруг `source`.

**Файлы:**
- `scripts/launch_sim.sh` (переписан)

**Урок:**
- Фоновые процессы в bash-скриптах через WSL обязательно оборачивать в `setsid`.
- Gazebo Harmonic использует собственный Transport — для ROS 2 **всегда** нужен `ros_gz_bridge`.
- `set -u` несовместим с `source /opt/ros/*/setup.bash` — отключать через `set +u` перед source.

---

## ERR-005 — PX4 server already running for instance 0

**Дата:** 2026-03-10
**Фаза:** A.9 (runtime)
**Критичность:** HIGH

**Симптом:**
При запуске `launch_sim.sh` PX4 падает с:
```
INFO  [px4] PX4 server already running for instance 0
FAILED: src/modules/simulation/gz_bridge/CMakeFiles/gz_x500_warehouse
ninja: build stopped: subcommand failed.
```
Остальные процессы (DDS Agent, ros_gz_bridge) стартуют, но бесполезны без PX4.

**Причина:**
Cleanup-паттерн `pkill -f "px4.*warehouse"` не матчит основной процесс PX4, т.к. его cmdline — `/home/.../build/px4_sitl_default/bin/px4` без слова "warehouse". Стейлый PX4 с предыдущего запуска занимает instance 0, новый экземпляр отказывается стартовать.

**Решение:**
Расширить cleanup в `launch_sim.sh`:
```sh
pkill -9 -f "px4_sitl_default/bin/px4" 2>/dev/null || true
pkill -9 -f "PX4_SIM_MODEL=" 2>/dev/null || true
pkill -9 -f "gz sim" 2>/dev/null || true
pkill -9 -f "ruby.*gz" 2>/dev/null || true
pkill -9 -f MicroXRCEAgent 2>/dev/null || true
pkill -9 -f parameter_bridge 2>/dev/null || true
rm -f /tmp/px4_sitl* /tmp/px4-* 2>/dev/null || true
sleep 3
```

**Файлы:**
- `scripts/launch_sim.sh`

**Урок:**
Cleanup в launch-скриптах должен использовать максимально точные паттерны для каждого типа процесса. SIGKILL (-9) надёжнее SIGTERM для зависших SITL-процессов. Удалять lockfiles PX4 из `/tmp`.

---

## ERR-006 — `rclpy` теряет context при запуске через `wsl -d ... bash -c`

**Дата:** 2026-03-10
**Фаза:** B.1–B.2 (runtime-проверка)
**Критичность:** MEDIUM

**Симптом:**
CLI-команды и Python-скрипты на `rclpy`, запущенные через агентский вызов `wsl -d Ubuntu-22.04 -u imuzolev bash -c "..."`, вели себя нестабильно:
```text
Failed to create subscription: rcl node's context is invalid, at ./src/rcl/node.c:428
```
или
```text
publisher's context is invalid
!rclpy.ok()
```
Из-за этого `ros2 topic hz` и тестовые Python-subscriber'ы могли показывать ложное отсутствие данных, хотя симуляция и DDS уже работали.

**Причина:**
При запуске через неинтерактивный `bash -c` процессы `rclpy` получают внешние сигналы/завершение родительского контекста. Стандартные signal handlers `rclpy` интерпретируют это как shutdown и рано инвалидируют ROS context. Дополнительно использование `timeout` усиливает эффект, т.к. процесс получает SIGTERM во время spin/shutdown.

**Решение:**
1. Для тестовых Python-нод отключать стандартные обработчики сигналов:
```python
rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)
```
2. Вместо `rclpy.shutdown()` использовать `rclpy.try_shutdown()` в короткоживущих диагностических скриптах.
3. Для "залипших" состояний после неудачных запусков делать полный `wsl --shutdown`.
4. Для длительных runtime-проверок предпочитать живой интерактивный WSL-терминал.

**Файлы:**
- `scripts/test_px4_sub.py`

**Урок:**
В WSL-автоматизации нельзя слепо доверять поведению `rclpy` под `bash -c` и `timeout`. Если CLI/скрипт говорит "context is invalid", это не доказывает отсутствие данных в ROS graph.

---

## ERR-007 — `ros2 topic echo` без явного QoS даёт ложное впечатление, что данных нет

**Дата:** 2026-03-10
**Фаза:** B.1–B.2 (runtime-проверка)
**Критичность:** MEDIUM

**Симптом:**
После успешного старта симуляции следующие команды выглядели как "пустые":
```bash
ros2 topic echo /clock --once
ros2 topic echo /drone/perception/lidar/raw/points --once
```
При этом `ros2 topic list` и `ros2 topic info -v` показывали активных publisher'ов. Аналогично проверка PX4-топиков через стандартный CLI была ненадёжной.

**Причина:**
QoS профили publisher'ов не совпадали с тем, что неявно использует `ros2 topic echo`:
- `ros_gz_bridge` публикует `/clock` и `/drone/perception/lidar/raw/points` как `RELIABLE`.
- PX4 uXRCE-DDS публикует многие `/fmu/out/*` топики как `BEST_EFFORT` c особыми QoS-настройками.
Без совпадающего QoS подписчик создаётся, но сообщений не получает, что выглядит как "топик пустой".

**Решение:**
Проверять QoS перед диагностикой:
```bash
ros2 topic info /clock -v
ros2 topic info /drone/perception/lidar/raw/points -v
```
Затем вызывать `echo` с явным QoS:
```bash
ros2 topic echo /clock --qos-reliability reliable --once
ros2 topic echo /drone/perception/lidar/raw/points --qos-reliability reliable --once
```
Для PX4-топиков надёжнее использовать короткий `rclpy` subscriber с явно заданным `QoSProfile`, чем полагаться на `ros2 topic echo`.

**Файлы:**
- `scripts/test_px4_sub.py`

**Урок:**
Для Gazebo bridge и PX4 DDS пустой вывод `ros2 topic echo` ещё не означает отсутствие данных. Сначала смотреть `ros2 topic info -v`, потом подбирать совместимый QoS.

---

## ERR-008 — PX4 DDS публикует часть критичных топиков с версионными суффиксами

**Дата:** 2026-03-10
**Фаза:** B.3
**Критичность:** HIGH

**Симптом:**
`px4_bridge_node` и диагностический helper видели сенсорные PX4-топики (`/fmu/out/sensor_combined`,
`/fmu/out/vehicle_attitude`), но не получали статус арминга и локальную позицию по ожидаемым именам:
```bash
ros2 topic info /fmu/out/vehicle_status -v
ros2 topic info /fmu/out/vehicle_local_position -v
```
показывали либо `Publisher count: 0`, либо `Unknown topic`.

Из-за этого `px4_bridge` оставался в `FAILED/DEGRADED`, а helper для `B.3` не мог дождаться
валидного состояния PX4.

**Причина:**
Текущая связка PX4 SITL + `px4_msgs` публикует часть uXRCE-DDS топиков в граф под именами:
- `/fmu/out/vehicle_status_v2`
- `/fmu/out/vehicle_local_position_v1`

но код был написан под старые имена без версионных суффиксов.

**Решение:**
Переподписать runtime-код на фактические имена топиков:
- `px4_bridge_node`: `/fmu/out/vehicle_status_v2`
- `scripts/offboard_takeoff_via_twist_mux.py`: `/fmu/out/vehicle_status_v2`,
  `/fmu/out/vehicle_local_position_v1`

Проверка после фикса:
```bash
ros2 topic info /fmu/out/vehicle_status_v2 -v
ros2 topic info /fmu/out/vehicle_local_position_v1 -v
```
показывает `Publisher count: 1`.

**Файлы:**
- `src/control/px4_bridge/src/px4_bridge_node.cpp`
- `scripts/offboard_takeoff_via_twist_mux.py`

**Урок:**
Для PX4 uXRCE-DDS нельзя предполагать стабильные имена `/fmu/out/*` "на память". Перед интеграцией
нужно сверять фактический graph через `ros2 topic list` и `ros2 topic info -v`.

---

## ERR-009 — PX4 не проходит preflight в `x500_warehouse`, поэтому `B.3` нельзя довести до полёта

**Дата:** 2026-03-10
**Фаза:** B.3
**Критичность:** CRITICAL → **RESOLVED**

**Симптом:**
После исправления DDS-подписок и успешного получения `VehicleStatus`/`VehicleLocalPosition`
safe-takeoff helper всё равно не может перейти к ARM/OFFBOARD:
```text
pre_flight_checks_pass=False
xy_valid=False z_valid=False v_xy_valid=False v_z_valid=False
heading_good_for_control=False
```

Дополнительно логи PX4 содержат:
```text
Preflight Fail: barometer 0 missing
Preflight Fail: ekf2 missing data
Preflight Fail: Found 0 compass (required: 1)
Preflight Fail: No connection to the GCS
```

**Причина:**
Три раздельных проблемы в `warehouse_phase0.sdf`:

**9a) Отсутствие Gazebo system-плагинов для сенсоров:**
Мир `warehouse_phase0.sdf` объявлял `<plugin>` теги явно (Physics, UserCommands,
SceneBroadcaster, Sensors, Imu), что **переопределяло** набор плагинов по умолчанию.
В стандартном PX4-мире `default.sdf` нет ни одного `<plugin>` тега, поэтому Gazebo загружает
все дефолтные системы. В warehouse отсутствовали:
- `gz-sim-magnetometer-system` → магнетометр не публикует данные → "Found 0 compass"
- `gz-sim-air-pressure-system` → барометр не публикует данные → "barometer 0 missing"
- `gz-sim-navsat-system` → GPS не публикует данные → EKF2 не может инициализироваться

**9b) Отсутствие `<magnetic_field>`, `<atmosphere>`, `<spherical_coordinates>`:**
Даже если бы плагины были загружены, без `<magnetic_field>` магнетометр возвращает нули,
без `<atmosphere>` барометр не генерирует корректное давление,
без `<spherical_coordinates>` GPS (navsat) не может вычислить координаты.

**9c) Отсутствие GCS-параметров в airframe:**
`NAV_DLL_ACT=2` (из базового 4001_gz_x500) вызывает failsafe при отсутствии GCS,
а `COM_RCL_EXCEPT` не включал режим OFFBOARD в исключения.

**Решение:**

1. Добавлены в `warehouse_phase0.sdf`:
```xml
<gravity>0 0 -9.8</gravity>
<magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
<atmosphere type="adiabatic"/>
<spherical_coordinates>
  <surface_model>EARTH_WGS84</surface_model>
  <world_frame_orientation>ENU</world_frame_orientation>
  <latitude_deg>47.397971057728974</latitude_deg>
  <longitude_deg>8.546163739800146</longitude_deg>
  <elevation>0</elevation>
</spherical_coordinates>
```

2. Добавлены недостающие system-плагины:
```xml
<plugin filename="gz-sim-magnetometer-system" name="gz::sim::systems::Magnetometer"/>
<plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure"/>
<plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
```

3. Обновлён airframe `4030_gz_x500_warehouse`:
```sh
param set-default NAV_DLL_ACT 0
param set-default COM_RCL_EXCEPT 4
```

4. Мир скопирован в PX4: `~/PX4-Autopilot/Tools/simulation/gz/worlds/warehouse_phase0.sdf`
5. PX4 ROMFS пересобран: `make px4_sitl_default`

**Верификация:**
```text
pre_flight_checks_pass=True
xy_valid=True z_valid=True v_xy_valid=True v_z_valid=True
xy_global=True z_global=True
PX4 log: "home set" → "Ready for takeoff!"
```

**Файлы:**
- `simulation/worlds/warehouse_phase0.sdf`
- `~/PX4-Autopilot/Tools/simulation/gz/worlds/warehouse_phase0.sdf`
- `~/PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes/4030_gz_x500_warehouse`

**Урок:**
При создании кастомного Gazebo-мира для PX4 SITL с явным набором `<plugin>` тегов нужно включать
**все** system-плагины, которые требуются сенсорам модели. Если стандартный мир PX4 не объявляет
плагины явно — это значит, что Gazebo загружает все дефолтные. Явное объявление переопределяет
этот набор. Также обязательны `<magnetic_field>`, `<atmosphere>`, `<spherical_coordinates>` —
без них соответствующие сенсоры возвращают нули, и EKF2 не может пройти инициализацию.

---

## ERR-010 — twist_mux требует Twist, а не TwistStamped

**Дата:** 2026-03-10
**Фаза:** B.3
**Критичность:** HIGH

**Симптом:**
Выход `twist_mux` на `/cmd_vel_out` имел тип `geometry_msgs/msg/Twist`, но `rack_follower` и takeoff-скрипт публиковали сообщения с типом `geometry_msgs/msg/TwistStamped`.
Команда `ros2 topic echo /cmd_vel_out` падала с ошибкой `Cannot echo topic '/cmd_vel_out', as it contains more than one type`.

**Причина:**
По умолчанию ROS 2 `twist_mux` настроен на использование `Twist`. Попытка включить `use_stamped: true` в `twist_mux.yaml` привела к ошибке конфигурации, т.к. этот параметр работает только в новых версиях twist_mux или требует другой структуры словаря (в Humble он не поддерживался без пересборки).

**Решение:**
`px4_bridge`, `rack_follower` и `offboard_takeoff_via_twist_mux.py` переведены на использование обычного `geometry_msgs/msg/Twist` вместо `TwistStamped`. Параметр `use_stamped: true` удалён из конфига `twist_mux`.

**Файлы:**
- `src/control/px4_bridge/src/px4_bridge_node.cpp`
- `src/control/rack_follower/src/rack_follower_node.cpp`
- `scripts/offboard_takeoff_via_twist_mux.py`

---

## ERR-011 — LiDAR фильтрует все точки (No valid wall points)

**Дата:** 2026-03-10
**Фаза:** B.3
**Критичность:** HIGH

**Симптом:**
`rack_follower_node` выдавал `[WARN]: No valid wall points — publishing zero velocity`.

**Причина:**
1. Преобразование `TF transform to 'world' failed`. Так как frame `world` не транслировался, фильтрация происходила в frame `sensor`.
2. В `sensor` фрейме Z = 0 означает уровень самого лидара. Пороги Z были: `z_ground_threshold = 0.05` в `lidar_preprocessor` и `filter_z_min = 0.3` в `rack_follower`. Это обрезало все точки ниже лидара и чуть выше его, удаляя вообще все точки стеллажа перед дроном.

**Решение:**
*(Временное)*: Значения порогов Z адаптированы под `sensor` frame (-1.5 и 2.5 м).
*(Финальное, Итерация 2)*: В `px4_bridge_node.cpp` добавлен `tf2_ros::TransformBroadcaster`, публикующий `world` -> `base_link` на основе `/fmu/out/vehicle_odometry`. В `lidar_preprocessor_node.cpp` фрейм облака точек принудительно устанавливается в `base_link` перед трансформацией. Пороги Z в конфигурациях возвращены к значениям для `world` фрейма (0.05 и 0.3 м).

**Файлы:**
- `src/perception/lidar_preprocessor/config/lidar_preprocessor_params.yaml`
- `src/control/rack_follower/config/rack_follower_params.yaml`
- `src/control/px4_bridge/src/px4_bridge_node.cpp`
- `src/perception/lidar_preprocessor/src/lidar_preprocessor_node.cpp`

---

## ERR-012 — Дрон улетает в сторону (ошибка СК в px4_bridge)

**Дата:** 2026-03-10
**Фаза:** B.3
**Критичность:** CRITICAL

**Симптом:**
При запуске `rack_follower` после взлёта дрон бесконтрольно улетал по диагонали или врезался в стену (RMS error > 0.75m), не следуя вдоль стеллажа.

**Причина:**
Неправильный маппинг скоростей из ROS Body (FLU) в PX4 Local (NED) в `px4_bridge`.
Изначально было:
```cpp
msg.velocity[0] = static_cast<float>(vx);     // forward  → north
msg.velocity[1] = static_cast<float>(-vy);    // left     → −east
```
Но в Gazebo дрон стартует, смотря на Восток (+X в мире). Соответственно, его Body Forward (+X) соответствует East (+Y в NED), а Body Left (+Y) соответствует North (+X в NED).

**Решение:**
*(Временное)*: Маппинг осей в `px4_bridge` изменён на `vel_x = vy (North)`, `vel_y = vx (East)`.
*(Финальное, Итерация 2)*: В `px4_bridge_node.cpp` внедрён динамический пересчёт (rotation matrix) скоростей из Body FLU в Local NED с учётом текущего Yaw, полученного из `/fmu/out/vehicle_odometry`. Это позволяет дрону корректно отрабатывать Body velocities независимо от текущего курса.

**Файлы:**
- `src/control/px4_bridge/src/px4_bridge_node.cpp`

---

## ERR-013 — ARM не принимается без OffboardControlMode heartbeat

**Дата:** 2026-03-16
**Фаза:** B.3
**Критичность:** HIGH → **RESOLVED**

**Симптом:**
`offboard_takeoff_via_twist_mux.py` получал OFFBOARD mode, но ARM отклонялся в течение 20с таймаута.

**Причина:**
Скрипт не публиковал `OffboardControlMode` сообщения. PX4 требует непрерывный поток
`OffboardControlMode` + `TrajectorySetpoint` на частоте ~2Hz+ **до** принятия ARM в OFFBOARD.

**Решение:**
В `offboard_takeoff_via_twist_mux.py` добавлен метод `publish_offboard_heartbeat()`,
публикующий `OffboardControlMode` (velocity mode) + `TrajectorySetpoint` (hover/climb).
Heartbeat стартует за 2с до запроса OFFBOARD и поддерживается непрерывно.

**Файлы:**
- `scripts/offboard_takeoff_via_twist_mux.py`

**Урок:**
PX4 OFFBOARD = 3 условия: (1) OffboardControlMode stream 2+ Hz, (2) SetMode OFFBOARD, (3) ARM.
Без (1) нельзя ни (2) ни (3).

---

## ERR-014 — Дрон падает после завершения takeoff-скрипта (потеря heartbeat)

**Дата:** 2026-03-16
**Фаза:** B.3
**Критичность:** CRITICAL → **RESOLVED**

**Симптом:**
Взлёт на 1.59м проходит успешно. Затем скрипт завершается, запускается `loop2.launch.py`
(включая `px4_bridge`). Но при проверке PX4 odometry показывает z≈0 — дрон на земле.

**Причина:**
Между завершением takeoff-скрипта и стартом px4_bridge (~10с) PX4 не получает
`OffboardControlMode` сообщений. PX4 выходит из OFFBOARD через ~0.5с без heartbeat,
включает failsafe (LAND), дрон садится.

**Решение:**
Изменена последовательность запуска:
1. Сначала `ros2 launch drone_bringup loop2.launch.py` (px4_bridge публикует
   OffboardControlMode 50Hz с первой секунды, даже до арминга)
2. Затем `offboard_takeoff_via_twist_mux.py --use-bridge` (только VehicleCommand
   для OFFBOARD+ARM, climb через `/drone/safety/cmd_vel` → twist_mux → px4_bridge → PX4)
3. После взлёта скрипт завершается — px4_bridge бесшовно продолжает heartbeat.

Флаг `--use-bridge`: скрипт НЕ публикует OffboardControlMode/TrajectorySetpoint напрямую,
полагаясь на px4_bridge. Climb идёт через twist_mux safety channel (приоритет 100).

**Файлы:**
- `scripts/offboard_takeoff_via_twist_mux.py` (добавлен `--use-bridge`)

**Урок:**
Offboard heartbeat должен быть непрерывным от первого запроса OFFBOARD до конца миссии.
Никаких разрывов при смене скриптов. Порядок: Loop2 FIRST → ARM script → fly.

---

## ERR-015 — Ложные ближние точки в LiDAR: wall_distance=0.03м вместо 0.8м

**Дата:** 2026-03-16
**Фаза:** B.3 (PD tuning)
**Критичность:** HIGH

**Симптом:**
rack_follower показывает wall_distance 0.03–0.10м, тогда как реальное расстояние до стеллажа ~0.8м.
PD-контроллер осциллирует (wall_distance прыгает 0.1↔1.3м при Kp=0.5) или зависает у стены.
Дрон не движется вперёд (error > max_error → vx=0).

**Причина:**
`extract_wall_distance()` брал МИНИМАЛЬНОЕ Y>0 из отфильтрованного облака.
В облаке присутствуют точки с Y=0.02–0.10м (рёбра полок, стойки стеллажей,
артефакты LiDAR) при X до 6м. Минимум всегда попадал на эти шумовые точки.

**Решение:**
1. Добавлена фильтрация по минимальному латеральному расстоянию: `kMinLateralDist=0.15м`
   (точки с Y<0.15 отбрасываются как шум/рёбра/артефакты)
2. Вместо `min()` используется **10-й перцентиль** отсортированного массива Y-координат —
   это отсекает до 10% крайних значений, давая робастную оценку расстояния до стены.
3. Добавлен parameter callback (`add_on_set_parameters_callback`) для тюнинга Kp/Kd/base_speed
   через `ros2 param set` без перезапуска ноды.

**Файлы:**
- `src/control/rack_follower/src/rack_follower_node.cpp` (extract_wall_distance, on_param_change)
- `src/control/rack_follower/include/rack_follower/rack_follower_node.hpp` (param_cb_handle_)
- `src/control/rack_follower/config/rack_follower_params.yaml` (Kp 0.5→0.3, Kd 0.1→0.15, max_error 0.4→0.5)

**Урок:**
Для LiDAR wall-following НИКОГДА не использовать `min()` на сырых координатах.
Перцентили или медиана устойчивы к шумовым точкам от рёбер, стоек, ground return.

---

## ERR-016 — PX4 SITL battery failsafe срабатывает при длительном полёте

**Дата:** 2026-03-16
**Фаза:** B.3 (PD tuning)
**Критичность:** MEDIUM

**Симптом:**
После нескольких минут полёта PX4 выдаёт "battery warning (fast)" → Failsafe → RTL → Landing.
Дрон автоматически возвращается на точку взлёта, сбивая тюнинг.

**Причина:**
PX4 SITL симулирует расход батареи. Параметр `COM_LOW_BAT_ACT` по умолчанию = 2 (Return).
При длительных сессиях тюнинга батарея "садится".

**Решение:**
Добавлены параметры в airframe `4030_gz_x500_warehouse`:
- `param set-default COM_LOW_BAT_ACT 0` — отключить действие при низком заряде
- `param set-default COM_DISARM_PRFLT 60` — увеличить таймаут дизарма
В `launch_sim.sh` добавлено удаление `parameters.bson` перед стартом PX4
(чтобы `param set-default` применялись чисто).

**Файлы:**
- `PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes/4030_gz_x500_warehouse`
- `scripts/launch_sim.sh` (добавлено `rm -f parameters.bson`)

**Урок:**
Для SITL-тюнинга всегда отключать battery failsafe. `param set-default` не перезаписывает
сохранённые параметры — нужно удалять `parameters.bson` при каждом clean restart.

---

## ERR-017 — Wall-distance spike вызывает violent lateral jerk (vy ≈ 2.67 m/s)

**Дата:** 2026-03-17
**Фаза:** B.3 (PD tuning)
**Критичность:** HIGH → **RESOLVED**

**Симптом:**
При 30-секундном пролёте вдоль стеллажа дрон стабильно следовал до точки Y≈7м, после чего
`wall_distance` скачком менялся с ~0.86м на ~2.16м. PD-контроллер генерировал vy≈2.67 м/с,
дрон уходил на 1.3м в сторону, RMS вырастал до 0.33м (FAIL).

**Причина:**
В точке Y≈7м левый стеллаж имеет геометрический разрыв (конец секции). LiDAR начинает видеть
дальнюю структуру (противоположную стену или следующую секцию) на расстоянии ~2.16м.
Это валидное измерение (не infinity), поэтому wall-loss hold не срабатывал.

PD-контроллер получал error = 0.8 - 2.16 = -1.36м. С Kd=0.15 и dt≈0.1с производная
достигала ~13. Суммарная коррекция: kp*error + kd*derror_dt ≈ 2.4 м/с — без какого-либо
ограничения на выход.

**Решение:**
Два защитных механизма:

1. **Spike detection (`wall_jump_threshold: 0.5`):**
   Если |wall_distance_new - wall_distance_prev| > 0.5м за один тик, измерение отклоняется
   и заменяется на infinity. Это активирует существующую wall-loss hold логику (удержание
   последнего валидного error, tapering speed, DEGRADED status).

2. **Lateral velocity clamp (`max_lateral_vel: 0.30`):**
   Жёсткий лимит на |vy| в `publish_cmd_vel()`. Даже если spike detection не сработает,
   дрон не может сделать боковой рывок больше 0.30 м/с.

Оба параметра добавлены в YAML и в `on_param_change` callback для on-the-fly tuning.

**Верификация:**
```
45-second run:  RMS = 0.0368m  PASS  (was 0.3263m FAIL)
Rosbag analysis: RMS = 0.0326m  Max = 0.0663m  PASS
At Y≈7m: spike detected, error held at 0.024m, vy = 0.01 m/s (clamped)
```

**Файлы:**
- `src/control/rack_follower/src/rack_follower_node.cpp` (spike detection + clamp)
- `src/control/rack_follower/include/rack_follower/rack_follower_node.hpp` (new params + state)
- `src/control/rack_follower/config/rack_follower_params.yaml` (max_lateral_vel, wall_jump_threshold)

**Урок:**
PD-контроллеры для wall-following ОБЯЗАТЕЛЬНО нуждаются в:
1. Rate limiter на входе (spike detection на wall_distance)
2. Clamp на выходе (max_lateral_vel)
Одного PD-тюнинга недостаточно — геометрия реального мира создаёт скачки измерений,
которые линейный контроллер не может обработать без ограничителей.

---

## ERR-018 — Дрон останавливается за ~5 секций до конца прохода

**Дата:** 2026-03-17
**Фаза:** B.3 (PD tuning)
**Критичность:** MEDIUM (известное ограничение)

**Симптом:**
rack_follower стабильно ведёт дрон вдоль стеллажа с RMS < 0.10м, но дрон останавливается,
когда до конца 18-метрового прохода остаётся примерно 5 секций (~7–8 м). Дрон зависает
на месте (zero velocity), статус FAILED.

**Причина:**
В зоне перед концом прохода геометрия стеллажей меняется — LiDAR перестаёт видеть
валидные точки стены с обеих сторон. `min_lateral_dist=0.40` отсекает оставшиеся точки,
primary wall теряется, fallback (противоположная стена) тоже не видна. После истечения
`wall_loss_hold_sec` статус переходит в FAILED, публикуется zero velocity.

**Решение (Phase 1):**
- Вариант A: dead-reckoning — при потере стены продолжать движение вперёд с `base_speed` на N секунд
- Вариант B: forward-only mode — параметр `forward_on_wall_loss_sec`, ограниченный vy=0
- Вариант C: доработка SDF — продлить геометрию стеллажей до конца прохода

**Файлы:**
- `src/control/rack_follower/` (логика wall loss)
- `simulation/worlds/warehouse_phase0.sdf` (геометрия)

**Урок:**
Wall-follower без fallback на одометрию/ dead-reckoning не может пройти зоны, где стена
физически отсутствует. Для MVP Phase 0 ограничение задокументировано; для полного 18м
пролёта требуется доработка.

**Решение (2026-03-20, Phase 0):**
Реализован Вариант B (forward-only dead-reckoning):
- Параметр `forward_on_wall_loss_sec: 45.0` в `rack_follower_params.yaml`
- Добавлен `both_walls_lost_time_` — таймер стартует ТОЛЬКО при полной потере всех стен
  (не от `last_valid_wall_time_`, который накапливался во время fallback-режима)
- Runtime: дрон прошёл 21.76м > 18м в прогоне b3_full_pass_run2

**Остаточная проблема (Phase 1):** см. ERR-019 — закрыто LiDAR exit-детектором.

---

## ERR-019 — Врезание в торцевую стену после выхода из коридора (нет exit-детектора)

**Дата:** 2026-03-20
**Фаза:** B.3 / Phase 1
**Критичность:** HIGH (краш при dead-reckoning к торцу)

**Симптом:**
После `forward_on_wall_loss` дрон едет вперёд без боковых стен и врезается в торцевую стену — нет остановки по препятствию впереди.

**Причина:**
Dead-reckoning только по `vx` не проверяет LiDAR в секторе +X (`base_link`).

**Решение:**
- В `rack_follower_node`: `min_forward_obstacle_range()` — минимальная дистанция в узком переднем секторе (+X, `|y| ≤ exit_front_sector_half_width`, Z-фильтры как у стен).
- Если `range < exit_front_stop_distance` → `publish_zero_velocity()`, статус `DEGRADED`, throttle log.
- Параметры: `exit_detector_enabled`, `exit_front_stop_distance`, `exit_front_sector_half_width`, `exit_front_x_min`, `exit_front_x_max` в `rack_follower_params.yaml`.

**Файлы:**
- `src/control/rack_follower/src/rack_follower_node.cpp`
- `src/control/rack_follower/include/rack_follower/rack_follower_node.hpp`
- `src/control/rack_follower/config/rack_follower_params.yaml`

**Урок:**
Wall-follow + forward-only dead-reckoning обязан иметь независимую проверку «препятствие впереди» (LiDAR или одометрия/карта).

---

## ERR-020 — scan_policy_fsm: TwistStamped vs Twist, QoS detections, пропуск SCANNING в статусе

**Дата:** 2026-03-20
**Фаза:** C.5
**Критичность:** HIGH (интеграция FSM с rack_follower / barcode_scanner не работала как задумано)

**Симптом:**
1. FSM не интегрировал пройденное расстояние по `/drone/control/rack_follower/cmd_vel` (подписка на `TwistStamped` при публикации `Twist`).
2. Предупреждение DDS о несовместимом QoS на `/drone/perception/barcode/detections` (FSM: BEST_EFFORT, `barcode_scanner_node`: RELIABLE).
3. В `/drone/perception/barcode/status` не появлялось состояние `SCANNING` при быстром переходе в `HOVER_SCAN` (публикация статуса только раз в 0.5 с).

**Причина:**
Несогласованность с ERR-010 (единый тип `Twist` на cmd_vel-цепочке); подписка FSM на detections не совпадала с издателем C++; статус FSM не обновлялся при смене состояния.

**Решение:**
- В `scan_policy_fsm.py`: `Twist` для подписки на rack `cmd_vel` и для публикации barcode hover; подписка на detections с тем же RELIABLE-профилем, что и у `barcode_scanner_node`.
- Метод `_set_state()` + немедленный `_publish_status()` при каждой смене состояния (таймер 0.5 с оставлен как heartbeat).

**Файлы:**
- `src/perception/barcode_scanner/scripts/scan_policy_fsm.py`

**Урок:**
Любой новый подписчик на существующий топик — сверять тип сообщения и QoS с фактическим publisher’ом; для диагностики FSM публиковать состояние при переходе, а не только по таймеру.

---

## ERR-021 — C.6: фиксированный NED cruise (vn/ve) без проверки осей → дрон за пределами карты

**Дата:** 2026-03-20
**Фаза:** C.6
**Критичность:** HIGH (потеря контроля в симе, вылет из мира)

**Симптом:** После включения `--cruise-ned-vn` / `--cruise-ned-ve` в `offboard_takeoff_via_twist_mux.py` дрон уходит с прохода и улетает за границы `warehouse_phase0`.

**Причина:** `TrajectorySetpoint.velocity` в локальном NED не обязан совпадать с осью прохода в Gazebo; фиксированные vn/ve задают инерциальную скорость по северу/востоку PX4, а не «вдоль полки», если ориентация локального NED ≠ геометрии мира.

**Решение:** По умолчанию в `scripts/run_c6_gazebo_full.sh` крейс снова **по текущему yaw** (`--cruise-speed` + проекция по psi), как в `demo_barcode_in_gazebo.sh`. Фиксированный NED — только при `C6_USE_FIXED_NED=1` и осознанной калибровке осей. Остановка стека: `scripts/stop_drone_sim.sh`.

**Файлы:** `scripts/run_c6_gazebo_full.sh`, `scripts/offboard_takeoff_via_twist_mux.py`, `scripts/stop_drone_sim.sh`

**Урок:** Не подставлять «север = +X склада» без проверки; для приёмки C.6 предпочтительнее `loop2_barcode` + rack_follower или крейс вдоль heading после выравнивания рыскания.

---

## ERR-022 — C.6 Gazebo: 0 декодов при PASS на C4 (PNG); exit-детектор и копия модели PX4

**Дата:** 2026-03-20
**Фаза:** C.6
**Критичность:** HIGH (приёмка read-rate не выполняется)

**Симптом:** `test_c6_read_rate.py` показывает `unique_reads: 0 / 24` при полном прогоне Gazebo+PX4; `scan_policy_fsm` везде `conf=0.00`. Тот же `barcode_scanner_node` с `scripts/run_c4_barcode_pipeline_test.sh` декодирует PNG с диска (C4 PASS).

**Причина (несколько факторов):**
1. **LiDAR exit-детектор** в узком проходе видит близкие точки (противоположный стеллаж / шум) как «препятствие впереди &lt; 1.5 m» → `rack_follower` удерживает нулевую скорость, нет стабильного проезда вдоль стены.
2. **Две копии** `x500_warehouse/model.sdf`: в репозитории и в `~/PX4-Autopilot/Tools/simulation/gz/models/`. Сим мог подхватывать **не** обновлённую камеру, если не синхронизировать файлы после правок.
3. **`run_c6_gazebo_full.sh`** раньше запускал `barcode_scanner_node` **без** `--params-file` → не применялись `decode_scale` / CLAHE из YAML.
4. Даже при исправлениях **кадр Gazebo** может не содержать читаемого QR (масштаб в 1280×720, освещение PBR, угол камеры) — требуется визуальная проверка сохранённого кадра.

**Решение:**
- В `rack_follower_params_c6.yaml`: `exit_detector_enabled: false` для прохода C.6 (узкий коридор; торцевой стоп — в основном профиле B.3 / Phase 1 с привязкой к позе).
- После правок камеры: `cp simulation/models/x500_warehouse/model.sdf` (и `model.config`) в `~/PX4-Autopilot/Tools/simulation/gz/models/x500_warehouse/`.
- В `scripts/run_c6_gazebo_full.sh`: запуск с `--params-file $(ros2 pkg prefix barcode_scanner)/share/barcode_scanner/config/barcode_scanner_params.yaml`.
- В `barcode_scanner_node`: CLAHE + `decode_scale`, `ReaderOptions` QR-only; параметры в `barcode_scanner_params.yaml`.
- Отладка: `python3 scripts/save_drone_camera_frame.py -o /tmp/c6_cam.png --use-sim-time` при работающем симе — убедиться, что в PNG виден QR (не чёрный кадр / не небо).

**Файлы:** `rack_follower_params_c6.yaml`, `barcode_scanner_node.cpp`, `barcode_scanner_params.yaml`, `model.sdf`, `run_c6_gazebo_full.sh`, `scripts/save_drone_camera_frame.py`

**Урок:** Симулятор ≠ синтетический publisher: сверять копии моделей в PX4, не полагаться на exit-LiDAR «вперёд» в узком зале без карты; для read-rate проверять **реальный** кадр камеры.

---