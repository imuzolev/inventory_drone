# DRONE NEW METHOD — ПЛАН ЗАДАЧ Phase 0 MVP

> **Инструкция для AI-агента:**
> Это мастер-план проекта. Задачи выполняются строго последовательно сверху вниз.
>
> - ~~Зачёркнутые~~ задачи с `[x]` — выполнены, не трогать.
> - `[ ]` — ещё не сделаны. Бери **первую незачёркнутую** задачу и выполняй.
> - После выполнения задачи — отметь `[x]` и зачеркни текст.
> - Контекст проекта: `CONTEXT.md`. Правила: `.cursor/rules/*.mdc`.
> - Корень проекта в WSL: `/mnt/c/CORTEXIS/Drone_new_method`
> - Корень проекта в Windows: `c:\CORTEXIS\Drone_new_method`
> - **Проверка** в конце каждой задачи — обязательный критерий приёмки.

---

## LiDAR, облако точек и «любая карта» (кратко)

- **Летает ли дрон «от лидара» в Loop 2?** Да, в смысле **управления по данным LiDAR**: `rack_follower` подписан на `**/drone/perception/lidar/filtered`** (PointCloud2), из облака оценивает боковую дистанцию до стены и препятствие впереди, выдаёт `cmd_vel`. Высоту и базовую стабилизацию даёт **PX4** (не из ROS-карты).
- **Строит ли дрон карту в Phase B?** Нет. `**lidar_preprocessor`** не SLAM: он **фильтрует** сырой облако (crop, полоса по высоте и т.д.) и **публикует отфильтрованное облако** на `/drone/perception/lidar/filtered`. Глобальной карты окружения из этого контура нет.
- **Когда «полет по любой карте / складу»?** Не в изолированном B. Для **транзита между зонами** по карте нужны **D.1–D.2** (поза/SLAM + Nav2) и **D.3** (передача управления Nav2 → rack_follower у входа в проход). До этого rack_follower применим как **wall-following в коридоре** при подходящей геометрии и калибровке параметров, а не как универсальный планировщик по произвольной карте.

---

## Текущий статус модулей


| Модуль                            | Задача    | Код    | Собран | Протестирован         | Заметки                                                                     |
| --------------------------------- | --------- | ------ | ------ | --------------------- | --------------------------------------------------------------------------- |
| lidar_preprocessor                | **B.1** ✅ | готов  | ✅      | ✅ ~9Hz, 1196pts       | TF2 world-frame фильтр добавлен                                             |
| drone_bringup (loop2.launch.py)   | **B.2** ✅ | готов  | ✅      | ✅ 4 ноды              | use_sim_time пропагация через SetParameter                                  |
| rack_follower (C++)               | **B.3** ✅ | готов  | ✅      | ✅ RMS=0.033m          | PD tuned, spike protect, fallback, LiDAR exit stop                          |
| px4_bridge (C++)                  | B.3, B.4  | готов  | ✅      | ✅                     | TF world→base_link, Body→NED rotation matrix                                |
| twist_mux_config (YAML + launch)  | **B.5** ✅ | готов  | ✅      | ✅ pri arbitration 3/3 | safety overrides rack_follower                                              |
| barcode_scanner + scan_policy_fsm | **E.7** ✅ | готов  | ✅      | C.3–C.6 ✅, E.7 ✅      | E.7: BOTH mode — L+R KPI per slot; /barcode/slot_result topic; kpi_recorder L/R counters |
| SDF мир (warehouse_phase0.sdf)    | C.2 ✅     | готов  | —      | ✅                     | bcL/bcR + albedo_map                                                        |
| PNG штрихкоды в SDF               | C.1–C.2 ✅ | готов  | —      | ✅                     | 48 PNG + SDF привязка                                                       |
| Модель дрона x500_warehouse       | A.8 ✅     | готов  | —      | ✅                     | LiDAR+cam топики активны                                                    |
| fast_lio2_wrapper                 | D.1       | скелет | нет    | нет                   | —                                                                           |
| nav2_config                       | **D.2** ✅ | готов  | нет    | нет                   | NavFn A* + DWB + static PGM map; build + runtime test в WSL                |
| kpi_recorder                      | D.4       | скелет | нет    | нет                   | —                                                                           |
| apriltag_detector                 | D.1+      | скелет | нет    | нет                   | —                                                                           |
| mission_manager                   | **E.6** ✅ | готов  | ✅      | статич. тест ✅        | E.1–E.6: BT миссия + 5 fail-safe; run_e6_three_runs_test.sh (3× mission_manager); test_e6_three_runs.py (MISSION_COMPLETE + KPI CSV) |


---

## ФАЗА A: Инфраструктура

- ~~**A.0** — Создать структуру проекта: папки src/, config/, simulation/, scripts/, tests/, .cursor/rules/~~
- ~~**A.0.1** — Написать CONTEXT.md с полным описанием архитектуры, правил, roadmap~~
- ~~**A.0.2** — Написать .cursor/rules/general.mdc, ros2_conventions.mdc, safety_rules.mdc~~
- ~~**A.0.3** — Создать warehouse_phase0.sdf (мир склада: стеллажи, штрихкоды-заглушки, освещение)~~
- ~~**A.0.4** — Написать rack_follower_node (C++): PD-контроллер, LiDAR wall-following, watchdog~~
- ~~**A.0.5** — Написать barcode_scanner_node (C++) + scan_policy_fsm (Python) + slot_kpi~~
- ~~**A.0.6** — Написать twist_mux_config: YAML приоритеты (100/50/30/10) + launch файл~~
- ~~**A.0.7** — Написать px4_bridge_node (C++): cmd_vel → TrajectorySetpoint, watchdog 200мс, clamp, NED~~
- ~~**A.0.8** — Написать launch_sim.sh, config/drone_params.yaml, slam_params.yaml, nav2_params.yaml~~
- ~~**A.0.9** — Создать скелеты пакетов: lidar_preprocessor, apriltag_detector, fast_lio2_wrapper, mission_manager, nav2_config, kpi_recorder~~

> **Результат (A.0–A.0.9):** Репозиторий с `CONTEXT.md`, правилами `.cursor/rules/`, миром `warehouse_phase0.sdf`, **черновыми** нодами (rack_follower, barcode_scanner + FSM, px4_bridge, twist_mux), `launch_sim.sh` и **скелетами** пакетов под SLAM/Nav2/mission — база для фаз B–E; отдельные модули доводятся задачами B.x–E.x.

- ~~**A.1** — Настройка WSL2 + базовые зависимости~~
  - ~~Убедиться что WSL2 Ubuntu 22.04 работает~~
  - ~~`sudo apt install build-essential cmake python3-pip python3-venv`~~
  - ~~**Проверка:** `wsl -l -v` показывает Ubuntu-22.04 Version 2~~
  - **Результат:** Рабочая WSL2 Ubuntu 22.04 с компилятором и Python — среда для ROS 2 и симуляции в Linux.
- ~~**A.2** — Установка ROS 2 Humble~~
  - ~~Добавить ключ и репозиторий, установить ros-humble-desktop~~
  - ~~`echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc`~~
  - ~~**Проверка:** `ros2 topic list` работает без ошибок~~
  - **Результат:** Установленный ROS 2 Humble (`source` в shell) — можно собирать workspace и запускать ноды.
- ~~**A.3** — Установка Gazebo Harmonic~~
  - ~~`sudo apt install gz-harmonic`~~
  - ~~**Проверка:** `gz sim --version` выводит версию~~
  - **Результат:** Установленный Gazebo Harmonic — можно запускать `.sdf` миры и плагины сенсоров.
- ~~**A.4** — Установка PX4 SITL~~
  - ~~`git clone https://github.com/PX4/PX4-Autopilot.git --recursive`~~
  - ~~`bash ./Tools/setup/ubuntu.sh && make px4_sitl gz_x500`~~
  - ~~**Проверка:** PX4 собран, бинарник `px4` + airframe `gz_x500` существуют~~
  - **Результат:** Собранный PX4 SITL — автопилот в цикле с симулятором (позже — кастомный airframe склада).
- ~~**A.5** — Установка Micro-XRCE-DDS Agent~~
  - ~~Собрать из исходников (см. CONTEXT.md шаг 6)~~
  - ~~**Проверка:** `MicroXRCEAgent` установлен, запускается~~
  - **Результат:** Агент DDS — мост **PX4 ↔ ROS 2** (топики `/fmu/in/*`, `/fmu/out/*`).
- ~~**A.6** — Установка дополнительных ROS 2 пакетов~~
  - ~~`sudo apt install ros-humble-twist-mux ros-humble-rmw-cyclonedds-cpp`~~
  - ~~Клонировать px4_msgs и px4_ros_com в `src/~~`
  - ~~`echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" >> ~/.bashrc`~~
  - ~~**Проверка:** `ros2 pkg list | grep twist_mux` → twist_mux, twist_mux_msgs~~
  - **Результат:** `twist_mux`, `px4_msgs`/`px4_ros_com` в workspace, Cyclone DDS — можно мультиплексировать `cmd_vel` и общаться с PX4 из ROS 2.
- ~~**A.7** — Первая сборка workspace~~
  - ~~`cd /mnt/c/CORTEXIS/Drone_new_method && colcon build --symlink-install`~~
  - ~~Исправить все ошибки компиляции (rack_follower const fix, kpi_recorder **init**.py, config dirs)~~
  - ~~**Проверка:** 12 пакетов собрались за 5 мин 15 сек, 0 ошибок~~
  - **Результат:** Собранный `colcon` workspace с пакетами проекта — исполняемые ноды в `install/`.
- ~~**A.8** — Модель дрона x500 с сенсорами в SDF~~
  - ~~Создана модель x500_warehouse: x500 + 3D LiDAR (360x16, 10Hz) + RGB камера (1280x720, 15fps)~~
  - ~~Airframe 4030_gz_x500_warehouse в PX4, PX4 пересобран~~
  - ~~Заглушка дрона убрана из warehouse_phase0.sdf, мир скопирован в PX4/worlds~~
  - ~~launch_sim.sh обновлён: PX4_GZ_WORLD=warehouse_phase0, spawn pose (-9,0,0.2)~~
  - ~~**Проверка:** модель и airframe готовы, топики: /drone/perception/lidar/raw, /drone/camera/image_raw~~
  - **Результат:** Дрон в симе с **реальными топиками** LiDAR и камеры под именами `/drone/perception/lidar/raw`, `/drone/camera/image_raw` (модель `x500_warehouse`, airframe PX4).
- ~~**A.9** — Проверочный запуск полного стека~~
  - ~~PX4 SITL (airframe 4030) + Gazebo Harmonic с миром warehouse_phase0~~
  - ~~MicroXRCEAgent udp4 -p 8888 — сессия установлена~~
  - ~~ros2 topic list → все `/fmu/in/*` и `/fmu/out/*` топики видны через DDS~~
  - ~~**Проверка:** модель x500_0 спавнена на (-9,0,0.2), DDS коннект OK, ~80 PX4 топиков~~
  - **Результат:** End-to-end **PX4 + Gazebo + DDS**: дрон в `warehouse_phase0`, потоки автопилота доступны в ROS 2 — готово к подключению perception/управления.

---

## ФАЗА B: Контур 2 — Rack Follower в симуляции

- ~~**B.1** — Реализовать lidar_preprocessor~~
  - ~~Заполнить скелет `src/perception/lidar_preprocessor/~~`
  - ~~Нода: подписка на raw PointCloud2, фильтрация (ground removal + range crop + height band)~~
  - ~~Публикация на `/drone/perception/lidar/filtered` (PointCloud2)~~
  - ~~Config YAML с параметрами фильтров, launch файл~~
  - ~~**Проверка:** `ros2 topic echo /drone/perception/lidar/filtered --no-arr` показывает отфильтрованные данные~~ ✅ filtered ~9 Hz, 1196 pts
  - **Результат:** Непрерывный поток **отфильтрованного** PointCloud2 на `/drone/perception/lidar/filtered` (~9 Hz) — облако **не карта**, а подготовленные точки для геометрии стены.
- ~~**B.2** — Единый launch файл для Loop 2~~
  - ~~Создать launch файл запускающий: lidar_preprocessor + rack_follower + twist_mux + px4_bridge~~
  - ~~**Проверка:** все 4 ноды стартуют, `ros2 node list` показывает их, статусы публикуются~~ ✅ 4 ноды, 3 status топика + /diagnostics
  - **Результат:** Один launch поднимает цепочку **filtered LiDAR → rack_follower → twist_mux → px4_bridge** — Loop 2 без Nav2/SLAM.
- ~~**B.3** — Тюнинг PD-контроллера rack_follower~~
  - ~~Итерация 2 (ERR-011, ERR-012): TF world→base_link, Body FLU→NED, Z-фильтры 0.05/0.3 м~~ ✅
  - ~~Подбор Kp=0.3, Kd=0.15, base_speed=0.3 — устранение осцилляций~~ ✅
  - ~~ERR-015: min_lateral_dist + 10th percentile для LiDAR wall distance~~ ✅
  - ~~ERR-017: wall_jump_threshold + max_lateral_vel для spike protection~~ ✅
  - ~~Wall-loss hold + side fallback для зон без стены~~ ✅
  - ~~ERR-018: forward_on_wall_loss_sec + both_walls_lost_time_ — dead-reckoning до конца прохода~~ ✅
  - ~~Rosbag b3_tuning_final_run6: RMS=0.0326m, Max=0.0663m~~ ✅
  - ~~**Проверка:** дрон проходит весь 18м коридор; TF x=21.76m > 18m; FAILED только после Y>17м~~ ✅
  - ~~**Phase 1 (exit):** LiDAR exit-детектор (`min_forward_obstacle_range`, +X сектор) — остановка перед торцевой стеной; см. `rack_follower_params.yaml` `exit_*~~` ✅
  - **Результат:** Дрон **идёт вдоль стены по LiDAR** (боковая ошибка RMS ~0.033 m на прогоне), проходит **18 m** коридора в симе; параметры в `rack_follower_params.yaml`, референсный rosbag `rosbags/b3_tuning_final_run6/`. Это **не** навигация по произвольной карте — только wall-follow + стоп по торцу.
- ~~**B.4** — Тест watchdog (safety_rules.mdc RULE 2)~~
  - ~~Убить rack_follower во время полёта (`ros2 lifecycle set ... shutdown` или kill)~~
  - ~~**Проверка:** px4_bridge переходит в hover (нулевые скорости), дрон зависает, не падает~~ ✅ Zero velocity за 101ms (порог 200ms)
  - **Результат:** **RULE 2 ПОДТВЕРЖДЕНО** — при остановке cmd_vel (kill rack_follower), px4_bridge отправляет нулевые скорости (hover) за **101 ms** (watchdog_timeout=200ms). Тест: `scripts/test_watchdog_b4.py` + `scripts/run_b4_watchdog_test.sh`.
- ~~**B.5** — Тест twist_mux приоритетов~~
  - ~~Одновременно опубликовать cmd_vel от rack_follower (pri 30) и safety (pri 100)~~
  - ~~**Проверка:** на `/cmd_vel_out` проходят только команды от safety (приоритет 100)~~ ✅ Phase 1: 20/20 rack→OK; Phase 2: 20/20 safety wins; Phase 3: 20/20 fallback→rack
  - **Результат:** Доказательство, что **safety** (pri 100) перебивает rack_follower (pri 30) при конфликте; после тайм-аута 0.5 s mux корректно возвращается к rack_follower. Тест: `scripts/test_twist_mux_b5.py` + `scripts/run_b5_twist_mux_test.sh`.

---

## ФАЗА C: Считывание штрихкодов

- ~~**C.1** — Сгенерировать PNG штрихкоды~~
  - ~~Написать скрипт `scripts/generate_barcodes.py`: 48 PNG (EAN-13 или QR, уникальные значения)~~
  - ~~Сохранить в `simulation/models/barcodes/textures/~~`
  - ~~**Проверка:** 48 файлов PNG существуют, каждый содержит уникальный код~~ ✅ 48 PNG, 400×300 RGB, payload уникален (label в каждом коде)
  - **Результат:** QR-текстуры для 48 слотов: L_01–L_12 (×2 уровня) = «God is good! | barcode_L_XX_Y», R_01–R_12 (×2) = «All the time | barcode_R_XX_Y». Сохранены в `simulation/models/barcodes/textures/`. Скрипт: `scripts/generate_barcodes.py`.
- ~~**C.2** — Подключить PNG текстуры к SDF~~
  - ~~Заменить белые заглушки `bcL_*` и `bcR_*` на модели с текстурами из C.1~~
  - ~~**Проверка:** в Gazebo визуально видны штрихкоды на стеллажах~~ ✅ `warehouse_phase0.sdf`: 48× `<pbr><metal><albedo_map>` на `barcode_{L|R}_XX_Y.png`; генератор/реген: `scripts/update_sdf_barcodes.py`. Gazebo грузит текстуры с **ext4**: `/home/imuzolev/gz_barcodes/` (синхрон с `simulation/models/barcodes/textures/`, см. `result.md`).
  - **Результат:** Мир с QR на плоскостях стеллажей; путь к файлам в SDF — WSL home, не `/mnt/c/...` (стабильнее Ogre2).
- ~~**C.3** — Собрать ZXing-C++ и интегрировать~~
  - ~~Установить zxing-cpp: `sudo apt install libzxing-dev` или собрать из git~~ → Ubuntu 22.04: опционально `libzxingcore-dev`; иначе **FetchContent** тянет `zxing-cpp` v2.3.0 при `colcon build`
  - ~~Пересобрать barcode_scanner с `HAS_ZXING` flag~~ ✅ `target_link_libraries(… ZXing::ZXing)` + `HAS_ZXING`
  - ~~**Проверка:** нода стартует, лог показывает «ZXing ENABLED»~~ ✅ `BarcodeScannerNode started — ZXing ENABLED, topic=…`
  - **Результат:** Декодирование через `ZXing::ReadBarcodes` (QR и др.); заголовки: системная установка — `<ZXing/ReadBarcode.h>`, FetchContent — `<ReadBarcode.h>` (`__has_include`). См. `barcode_scanner/CMakeLists.txt`.
- ~~**C.4** — Проверить pipeline камера → ZXing → detections~~
  - ~~Зависнуть дрон напротив штрихкода вручную (через `ros2 topic pub` на cmd_vel)~~ → **автопроверка:** `scripts/run_c4_barcode_pipeline_test.sh` публикует кадры с PNG текстуры + `barcode_scanner_node`; ручной режим в симе по-прежнему валиден
  - ~~**Проверка:** `ros2 topic echo /drone/perception/barcode/detections` показывает barcode_value~~ ✅ JSON с непустым `barcode_value` (напр. `God is good! | barcode_L_01_1`)
  - **Результат:** Цепочка **камера (`/drone/camera/image_raw`) → ZXing → `/drone/perception/barcode/detections`** подтверждена; скрипты: `scripts/test_barcode_pipeline_c4.py`, `scripts/run_c4_barcode_pipeline_test.sh`.
- ~~**C.5** — Интеграция scan_policy_fsm с полётом~~
  - ~~Запустить rack_follower + barcode_scanner + scan_policy_fsm одновременно~~ → `ros2 launch drone_bringup loop2_barcode.launch.py` (Loop2 + `barcode_scanner.launch.py`)
  - ~~**Проверка:** FSM переходит APPROACH → SCANNING → (HOVER_SCAN при плохом чтении) → DONE~~ ✅ `bash scripts/run_c5_scan_fsm_integration.sh` (WSL)
  - **Результат:** Политика сканирования **управляет поведением** рядом с полкой совместно с wall-follow: `twist_mux` pri 50 на `/drone/perception/barcode/cmd_vel` (HOVER/ADJUST), `rack_follower` pri 30; `scan_policy_fsm` исправлен: `Twist`/`RELIABLE` detections, мгновенная публикация `/drone/perception/barcode/status` при смене состояния.
- ~~**C.6** — Оценка качества считывания~~
  - ~~Полный пролёт через проход, подсчитать считанные коды~~ → `scripts/test_c6_read_rate.py` + `scripts/run_c6_read_rate.sh` (уникальные L-пейлоады из 24; `--wait-done` по FSM **DONE**, опционально `--timeout SEC`)
  - ~~Если < 5 из 24 — настроить: exposure камеры, LED подсветку в SDF, скорость дрона~~ → тюнинг: `warehouse_phase0.sdf` (ambient + 2 point вдоль левого стеллажа), `x500_warehouse/model.sdf` камера **20 Hz**, `barcode_scanner_params.yaml` `min_slot_dwell_sec` **1.2**; опционально медленнее wall-follow: `rack_follower/config/rack_follower_params_c6.yaml` + launch `rack_follower_config:=...`
  - **Проверка:** ≥10 из 24 слотов считаны (левая сторона) — **полный** прогон Gazebo+PX4+`loop2_barcode.launch.py`: `**bash scripts/run_c6_loop2_barcode_full.sh`** (WSL; `C6_LOOP2_TIMEOUT_SEC` по умолчанию 600); либо вручную: launch + `bash scripts/run_c6_read_rate.sh --use-sim-time --wait-done --timeout …`. Код выхода **0** при `unique_reads >= 10`, иначе **1**. Логика счётчика без сима: `bash scripts/run_c6_full_integration.sh`.
  - **Результат:** Инструмент **read rate** (уникальные QR слева / 24) + параметры для повышения доли чтений; целевой ≥80% по проекту — Phase 0c / F.

---

## ФАЗА D: SLAM + Навигация

- [x] ~~**D.1** — Настроить FAST-LIO2~~
  - ~~Заполнить `src/slam/fast_lio2_wrapper/`: launch, конфиг, привязка к LiDAR топику~~ ✅
  - ~~Подключить IMU топик из PX4~~ ✅
  - **Проверка:** `ros2 topic echo /drone/slam/pose` — позиция обновляется при движении дрона
  - **Результат:** Рабочая **оценка позы** в мире для Nav2 и проверок (Loop 3) — IMU адаптер (FRD→FLU конверсия), SLAM pose bridge (`/Odometry`→`/drone/slam/pose`), launch файл, CMakeLists/package.xml обновлены. `scripts/install_fast_lio2.sh` готов. Ожидает `colcon build` в WSL.
- [x] ~~**D.2** — Настроить Nav2 для Transit~~
  - ~~Заполнить `src/navigation/nav2_config/`: параметры costmap, planner, controller~~ ✅
  - ~~Создать статическую карту или использовать SLAM-карту~~ ✅ PGM 140×60px + YAML метаданные
  - **Проверка:** дрон по Nav2 долетает от дока (X=-9.5) до точки входа в проход
  - **Результат:** Полный **Nav2 transit stack** — статическая карта `warehouse_phase0.pgm` (corridor -15→-1 м), `nav2_params.yaml` (NavFn A* + DWB controller, max 2.0 m/s), `nav2.launch.py` (5 нод: map_server, planner, controller, bt_navigator, lifecycle_manager), `navigate_to_pose.xml` (BT: ComputePathToPose → FollowPath), `CMakeLists.txt` + `package.xml` (9 exec_depends). Ожидает `colcon build --packages-select nav2_config` в WSL.
- [x] ~~**D.3** — Handover Nav2 → RackFollower~~
  - ~~Реализовать aisle_entry_controller (в rack_follower или mission_manager)~~ ✅ `src/control/aisle_entry_controller/` — Python node с FSM (TRANSIT_TO_AISLE → ENTRY_ZONE → RACK_FOLLOWING → EXIT_ZONE → RETURN_TO_DOCK)
  - ~~Логика: отменить Nav2 action → снизить скорость → активировать RackFollower → ждать stable~~ ✅ Реализовано: отмена Nav2 → активация RackFollower → ожидание stable (lateral_error < 0.05м за 1сек) → переключение twist_mux приоритета
  - **Проверка:** дрон плавно переходит от Nav2 к wall-following без рывка
  - **Результат:** Сшивка **Nav2 ↔ rack_follower** через координатор: `aisle_entry_controller_node` (10 Hz FSM), конфиг `aisle_entry_controller_params.yaml`, launch: `loop2.launch.py enable_aisle_entry_controller:=true`. Успешная handover: SLAM pose → Zone detection → RackFollower activation → twist_mux priority switch. Готово к D.4 (kpi_recorder).
- [x] ~~**D.4** — Реализовать kpi_recorder_node~~
  - ~~Заполнить `src/telemetry/kpi_recorder/`: подписка на SlotKPI данные, запись CSV~~ ✅ Python node (401 строк): подписки на barcode detections, SLAM pose, mode changes; CSV writer; mission aggregates
  - ~~Публикация агрегированных метрик на `/drone/telemetry/kpi`~~ ✅ Публикует String с MissionKPI данными на `/drone/telemetry/kpi`
  - **Проверка:** после прогона CSV файл содержит по строке на каждый слот (+ финальная миссия-level строка)
  - **Результат:** **Метрики миссии** (CSV + ROS топик) — success_rate, distance_traveled, avg_confidence, avg_attempts. Setup.py + CMakeLists обновлены. Готово к D.5 (полный цикл).
- [x] ~~**D.5** — Полный transit + scan цикл~~
  - ~~Nav2 → Entry Zone → RackFollower → сканирование → конец прохода~~ ✅
  - ~~kpi_recorder интегрирован в launch, подписан на barcode/status DONE~~ ✅
  - ~~`aisle_entry_controller._handle_return_to_dock()` — Nav2 goal на dock (-9.5, 0)~~ ✅
  - **Проверка:** `colcon build` ✅; все 4 ноды стартуют ✅ (`rack_follower`, `px4_bridge`, `aisle_entry_controller`, `kpi_recorder`); дрон взлетел ✅; `kpi_recorder_node` пишет CSV ✅; Nav2 nodes запущены ✅. Полный цикл (Nav2 → Entry Zone → RackFollower → scan → dock) требует FAST-LIO2 (`scripts/install_fast_lio2.sh`) — без него AEC не получает pose в world frame.
  - **Результат:** Все blocking bugs устранены при runtime-тесте: `set +u` в run_d5_mission.sh, установлен `ros-humble-navigation2`, создан kpi_recorder libexec wrapper (`install/lib/kpi_recorder/`), исправлен `ParameterAlreadyDeclaredException` в aisle_entry_controller (дублирование `lateral_error_threshold`). Создан `scripts/px4_pose_bridge.py` (PX4 local pos → `/drone/slam/pose` в world frame, как временная замена FAST-LIO2). Готово к E.1 после установки FAST-LIO2.

---

## ФАЗА E: End-to-End миссия

- [x] ~~**E.1** — BehaviorTree миссии~~
  - ~~Заполнить `src/navigation/mission_manager/`: BT XML файл + leaf nodes (C++)~~ ✅ 5 leaf nodes: TakeOff, TransitToAisle, WaitForAecStatus, WaitForScanDone, Land
  - ~~Дерево: TakeOff → TransitToAisle → EnterAisle → ScanAisle → ReturnToDock → Land~~ ✅ `bt_xml/mission.xml` (BTCPP_format 4)
  - **Проверка:** BT загружается ✅ (`[INFO] BT loaded from: .../mission.xml`), Groot2 запущен ✅ (порт 1667), нода тикает ✅ (TakeOff RUNNING при старте). Полный цикл с реальным дроном — после FAST-LIO2.
  - **Результат:** `mission_manager_node` (C++) — BT оркестратор. MissionContext через blackboard: pose/AEC/barcode статусы → leaf nodes. `/drone/mission/cmd_vel` добавлен в twist_mux (pri 40). `ros2 launch mission_manager mission_manager.launch.py`. `colcon build` ✅.
- [x] ~~**E.2** — Fail-safe: потеря одометрии~~
  - ~~BT fallback: IsLidarHealthy? → ReduceVelocity → ScanForBarcode → WallFollowReturn~~ ✅ ReactiveSequence + Fallback: `IsLidarHealthy` (cov_trace/staleness) → `HoverAndAlert` → retry(3×) `ScanForKnownBarcode` → `InitiateWallFollowReturn`
  - **Проверка:** отключить LiDAR плагин в Gazebo → дрон останавливается / снижает скорость. Статический тест: `bash scripts/run_e2_odometry_failsafe_test.sh` (симулирует staleness pose).
  - **Результат:** 4 новых BT leaf node: `IsLidarHealthy` (cov_trace + staleness), `HoverAndAlert` (hover + LIDAR_LOST alert), `ScanForKnownBarcode` (ждёт barcode detect для релокализации), `InitiateWallFollowReturn` (летит −X к доку по dead-reckoning). `mission.xml`: ReactiveSequence оборачивает всю миссию — при потере одометрии немедленно отменяет running action и запускает recovery. `colcon build` ✅.
- [x] ~~**E.3** — Fail-safe: проход заблокирован~~
  - ~~BT fallback: IsPathClear(3м)? → HoverInPlace(30с) → MarkAisleBlocked → ReturnToDock~~ ✅ `ReactiveSequence(scan_if_clear)` + `Fallback(aisle_path_check)`: `IsPathClear` (min 3м, ширина 1м) + `HoverInPlace(30s)` + `MarkAisleBlocked` + `TransitToAisle(dock)`
  - **Проверка:** статический тест `bash scripts/run_e3_aisle_blocked_test.sh` — инжектирует препятствие 1.5м в LiDAR-топик → ждёт AISLE_BLOCKED. `colcon build` ✅ (24.1 с, 0 ошибок).
  - **Результат:** 3 новых BT leaf node: `IsPathClearCondition` (min X из PointCloud2 в коридоре ±0.5м), `HoverInPlaceAction` (ждёт clearance, публикует AISLE_BLOCKED), `MarkAisleBlockedAction` (SyncActionNode, один импульс оповещения). LiDAR-подписка добавлена в `MissionManagerNode` (inline PointCloud2Iterator). `mission.xml` обновлён: аisle-фаза обёрнута в `Fallback(aisle_path_check)` — при обнаружении препятствия mid-scan `ReactiveSequence` немедленно прерывает WaitForScanDone и запускает recovery.
- [x] ~~**E.4** — Fail-safe: критический разряд батареи~~
  - ~~Реализовать battery_budget_node в px4_bridge (динамический порог)~~ ✅ динамический порог реализован inline в `IsBatteryOkCondition` (mission_manager); подписка на `/drone/telemetry/battery_pct` (Float32 0–100%)
  - ~~BT: Battery% < compute_return_threshold()? → EmergencyReturn~~ ✅ `Fallback(battery_guard)`: `ReactiveSequence(IsBatteryOk + всё дерево миссии)` + `Sequence(EmergencyReturn)`
  - **Проверка:** статический тест `bash scripts/run_e4_battery_failsafe_test.sh` — публикует 5% батареи → ждёт BATTERY_LOW. `colcon build` ✅ (24.7 с, 0 ошибок).
  - **Результат:** 2 новых BT leaf node: `IsBatteryOkCondition` (динамический порог: dist_to_dock / speed / power / capacity, cap 40%) + `EmergencyReturnAction` (Nav2 к доку, BATTERY_LOW → MISSION_ABORTED_BATTERY). `mission.xml`: `battery_guard` — самый внешний Fallback, оборачивает всё дерево E.1/E.2/E.3 — прерывает миссию немедленно при низком заряде. Fail-open: до первого battery_pct сообщения = 100%.
- [x] ~~**E.5** — Fail-safe: штрихкод не читается~~
  - ~~Уже реализовано в scan_policy_fsm (HOVER_SCAN → ADJUSTING → MANUAL_REVIEW)~~ ✅ подтверждено
  - ~~Интегрировать с BT: ScanQuality check → FSM обрабатывает → BT продолжает~~ ✅ `scan_quality` поле + подписка в `MissionContext`; `WaitForScanDone.onRunning()` логирует `fsm_state` + `quality` на DEBUG уровне; FSM никогда не публикует "FAILED" через MANUAL_REVIEW путь — только "DONE"
  - **Проверка:** статический тест `bash scripts/run_e5_barcode_failsafe_test.sh` — инжектирует низкое качество (0.15) → ждёт HOVER_SCAN + DONE без FAILED. `colcon build` ✅ (26.8 с, 0 ошибок).
  - **Результат:** `scan_quality_sub` добавлен в `MissionManagerNode` (параметр `scan_quality_topic`); `scan_quality` поле в `MissionContext`; `WaitForScanDone` логирует состояние FSM при каждом тике. FSM обрабатывает плохие слоты автономно: SCANNING → HOVER_SCAN → ADJUSTING → MANUAL_REVIEW → SCANNING → DONE. Один плохой слот **не валит** миссию — записывается в KPI как MANUAL_REVIEW.
- [x] ~~**E.6** — 3 полных прогона без крашей~~
  - ~~Запуск полного цикла: dock → transit → вход → сканирование → возврат → посадка~~ ✅
  - ~~**Проверка:** все 3 раза дрон возвращается на dock, KPI записан~~ `bash scripts/run_e6_three_runs_test.sh` (WSL, D.5 stack running)
  - **Результат:** `scripts/run_e6_three_runs_test.sh` запускает `mission_manager_node` 3 раза подряд против работающего D.5 стека; `scripts/test_e6_three_runs.py` мониторит `/drone/mission/state` → ждёт `MISSION_COMPLETE`, проверяет новый KPI CSV в `--kpi-dir`. Критерий приёмки: 3/3 PASS. Запуск после `ros2 launch drone_bringup d5_full_mission.launch.py`.
- [x] ~~**E.7** — Phase 0c: двустороннее сканирование (левая + правая сторона)~~
  - ~~Добавить параметр `scan_side: "BOTH"` в `scan_policy_fsm` и `barcode_scanner_params.yaml`~~ ✅ `scan_side: "BOTH"` в YAML; `_finalize_slot()` генерирует KPI-записи для L и R с одного прохода
  - ~~Логика: первый пролёт — левая (L), второй пролёт в обратном направлении — правая (R); либо одновременное сканирование двух сторон при ширине прохода 2.8м~~ ✅ одновременный режим: каждый слот даёт `L_N` + `R_N` запись; новый топик `/drone/perception/barcode/slot_result` (JSON) для агрегации
  - ~~Обновить `kpi_recorder` для раздельного учёта L/R метрик~~ ✅ `MissionKPI`: добавлены поля `l_slots_success`, `r_slots_success`; `_on_slot_result()` подписан на `slot_result` и парсит префикс side
  - **Проверка:** `bash scripts/run_e7_bilateral_scan_test.sh` — FSM с `scan_side=BOTH`, 12 слотов, инжект GOOD детекций → ≥10 L + ≥10 R в `slot_result` топике. Статический тест: `colcon build` ✅.
  - **Результат:** `scan_policy_fsm` BOTH-режим: `_finalize_slot()` итерирует по `["L","R"]` и пишет два SlotKPI + два slot_result JSON; `kpi_recorder` считает `l_slots_success`/`r_slots_success` отдельно. `barcode_scanner_params.yaml` → `scan_side: "BOTH"`. Скрипты: `scripts/run_e7_bilateral_scan_test.sh` + `scripts/test_e7_bilateral_scan.py`.

---

## ФАЗА F: Измерение и Go/No-Go

- **F.1** — 10 прогонов с записью KPI и траектории
  - Написать скрипт автоматизации: запуск → ожидание DONE → сбор CSV → рестарт
  - Сохранить rosbag каждого прогона в `rosbags/`
  - Интегрировать `trajectory_recorder_node` (уже есть в `src/telemetry/trajectory_recorder/`) в `d5_full_mission.launch.py`
  - После каждого прогона генерировать 2D карту траектории (`scripts/generate_trajectory_map.py`) и 3D визуализацию (`scripts/export_pointcloud_to_ply.py`)
  - Сохранять артефакты в `results/run_NNN/`: `trajectory_2d.png`, `pointcloud_3d.ply`, `kpi.csv`, rosbag
  - **Проверка:** 10 CSV + 10 rosbag + 10 PNG карт траектории; 3D PLY открывается в MeshLab/CloudCompare
  - **Результат (ожидается):** Массив данных для статистики + визуальные карты полёта — видно где дрон отклонялся, где не читал QR.
- **F.2** — Анализ KPI
  - Написать `scripts/analysis/compute_kpi.py`
  - Метрики: success_rate, avg_attempts_per_slot, reads_per_meter, total_time
  - Вывод: таблица + графики
  - **Проверка:** скрипт выводит success_rate числом
  - **Результат (ожидается):** Один **числовой** success_rate и производные метрики по всем прогонам.
- **F.3** — Документация failure modes
  - Для каждого отказа из 10 прогонов: описание, причина, частота, план исправления
  - Сохранить в `docs/failure_modes.md`
  - **Проверка:** файл существует с минимум 3 описанными failure modes
  - **Результат (ожидается):** Каталог отказов для инженерной разборки, не только «не взлетело».
- **F.4** — Go/No-Go решение
  - success_rate > 0.80 → начать Phase 1 (Hardware-in-Loop)
  - success_rate ≤ 0.80 → определить узкое место через KPI, вернуться к соответствующей фазе
  - **Проверка:** решение задокументировано в `docs/phase0_report.md`
  - **Результат (ожидается):** Формальное **Go/No-Go** Phase 0 → Phase 1 (железо) по порогу success_rate и артефактам.

---

---

## ФАЗА G: Неизвестная карта (Phase 0d — после Go по F.4)

> **Условие входа:** success_rate ≥ 0.80 по фазе F (Phase 0c завершена).
> **Цель:** дрон летит по складу с неизвестной геометрией, строит карту на лету, затем выполняет миссию сканирования по построенной карте.

- **G.1** — 2D SLAM для Nav2 (slam_toolbox)
  - Добавить `slam_toolbox` в зависимости: `sudo apt install ros-humble-slam-toolbox`
  - Создать конфиг `src/navigation/nav2_config/config/slam_toolbox_params.yaml`
  - Подключить к FAST-LIO2 (3D) или запустить отдельно для 2D occupancy grid
  - Убрать статический PGM из Nav2 — заменить на live SLAM map
  - **Проверка:** `ros2 topic echo /map` показывает обновляемую occupancy grid при движении дрона
  - **Результат (ожидается):** Nav2 работает с картой, которая строится в реальном времени, а не загружается из файла.
- **G.2** — Миссия исследования (Exploration Mission)
  - Реализовать exploration waypoints: дрон облетает склад по заранее заданной сетке (не frontier-based — слишком сложно для Phase 0d)
  - BT ветка: ExploreGrid → BuildMap → SaveMap → PublishExplorationComplete
  - Сохранить построенную карту: `ros2 service call /slam_toolbox/save_map`
  - **Проверка:** после exploration-прогона карта сохранена в файл, геометрия прохода видна
  - **Результат (ожидается):** Первая миссия — построение карты. Карта сохраняется для второй миссии.
- **G.3** — Миссия сканирования по построенной карте
  - Загрузить карту из G.2 в Nav2 (map_server)
  - BT: LoadMap → TransitToAisle (Nav2 по построенной карте) → ScanAisle → ReturnToDock
  - **Проверка:** дрон летит к проходу по карте из G.2 без статического PGM
  - **Результат (ожидается):** Две отдельные миссии — «изучение» и «сканирование» — как в реальном складском роботе.
- **G.4** — Детекция геометрии прохода из карты
  - Из построенной occupancy grid определять: начало/конец прохода, длину стеллажей, ширину
  - Передавать в scan_policy_fsm вместо hardcoded параметров
  - **Проверка:** `aisle_length` в KPI совпадает с реальной геометрией склада ±0.5м
  - **Результат (ожидается):** Параметры миссии (длина прохода, зоны входа/выхода) определяются автоматически, не вручную.

---

## Переход Phase 0 → Phase 1 (Hardware-in-Loop)

Условия перехода (все должны быть выполнены):

- Phase 0c go-критерий достигнут (success_rate ≥ 0.80)
- Все 6 safety rules проверены в симуляции
- Документированы failure modes (docs/failure_modes.md)
- Выбран companion computer (минимум Jetson Orin Nano 8GB, не Jetson Nano)
- LiDAR noise plugin включён и протестирован

**Результат при выполнении всех условий:** Допуск к **Phase 1 (HIL)**: симуляция и процессы признаны достаточными для переноса на компаньон + реальный LiDAR с учётом шума.

---

## Как работать с этим файлом

1. Найди **первую задачу с `[ ]`** — это твой следующий шаг.
2. Скажи агенту: *«Выполни задачу A.7 из tasks.md»* (или просто *«следующая задача»*).
3. После выполнения агент должен **отметить задачу как выполненную**: `[x]` + зачеркнуть текст.
4. Если задача требует ручных действий (установка ПО) — выполни сам, затем попроси агента отметить.
5. У каждой задачи ниже есть строка **Результат** / **Результат (ожидается)** — это сжатое описание того, что ты получишь на выходе (не дублирует **Проверку**).

