# ACTIVE TASK: Миграция симуляции Gazebo → Unreal Engine 5.2 + Cosys-AirSim

> **Читай этот файл первым.** Он — точка входа для нового агента. Обновляется после каждого gate / значимого изменения статуса.
>
> **Язык общения с пользователем:** всегда русский.

---

## НОВЫЙ ТРЕК 11.10.26 — реальный аппарат, штрихкоды на улице (планирование)

Пользователь строит стеллаж и печатает штрихкоды; цель — реальный дрон (общий с `interceptor_sling`) взлетает, читает коды полка за полкой и пишет таблицу.
- Железо: **`real/HARDWARE.md`**. План и этапы Э0–Э4: **`real/BARCODE_FIELD.md`**.
- Решения 11.10: улица; полуавтомат по высоте (пилот держит положение, Pi — только газ); CSV на борту → `.xlsx` после полёта; QR + Code128 на сравнение.
- 🔴 Полёты заблокированы до починки аппарата в SLING (ERR-H-010 полётник, ERR-H-008 сваливания). Без полётника можно делать Э0 (печать, читалка на Orange Pi, отчёт).
- Следующий шаг: Э0.1 — генератор листов для печати + `expected_codes.csv`.
- UE5-трек ниже — на паузе, как был.
- 12.10: подключён ECC (`ecc@ecc` v2.2.3, project scope, хуки `standard`) + правила `.claude/rules/ecc/`; приоритет проекта над ECC — `.claude/rules/00-project-priority.md`.

---

## Где мы находимся прямо сейчас — одной фразой

**ПИВОТ 05.07.26: UE5-контур переводится с PX4 на ArduPilot** (решение пользователя — «как в interceptor», под будущий общий CV-стек). Новый план: **`PLAN_UE5_SIMPLE_LAUNCH.md`** — «одна кнопка» `launch_explore.ps1` + E2E explore со SLAM + Windows-viewer (4 панели, ноль GUI из WSL); задачи S1–S8.

**ПАУЗА 06.07.26 (по команде пользователя). Статус и точка продолжения: `ue5/ARDUPILOT_PIVOT_STATUS.md`** — читать его первым при возобновлении. Кратко: S1 DONE (`d80e2f4`), S2 DONE (`e54d7e9`), **S3 — полётный gate ПРОЙДЕН: ArduCopter летает в UE5/factory (ARM 1 с, takeoff 2.33 м/4.8 с, hover drift 0.45 м)**, остался замер частот сенсоров через ROS; S4/S6 — код написан, не гонялся; S5/S7/S8 — не начаты. Все находки сессии (порядок SITL→UE против отравления UDP-сокета, vendored-патч #3 ArduCopterApi, -S замораживает планировщик, SCHED_LOOP_RATE/SIM_GPS_HZ, pymavlink recv_match gotcha) — в статус-файле. PX4-артефакты UE5-контура (Task 4/8.5/8.6, MicroXRCEAgent, `ue5_px4_sitl.sh`) становятся legacy. Gazebo-стек на `main` заморожен как страховка до прохождения S5-gate (E2E explore в UE5), после — решение пользователя об архивации (§6 плана). Контекст: прогон v6 (05.07 13:14) прошёл конвейер целиком (`mission complete`, rc=0), но исследование выродилось — «запечатанный старт» (A* не выходит из ~1 м² вокруг спавна), чинится в S5 уже на ArduPilot-стеке.

(Предыдущий статус, PX4-эпоха:) **Task 8.5 + 8.6 DONE → фокус Task 9 gate (миссии летят в UE5).** 8.5: UE5-стек на Fast DDS (defaults, без кастомного профиля); реальные корни — v3.0.1 агент с libfastdds.so.3.5 (несовместим с ROS Humble libfastrtps.so.2.6) → пересобран v2.4.3, и hand-tuned `fastdds_ue5.xml` с `useBuiltinTransports=false` → удалён, дефолты SHM+UDP работают. **8.6: закрыта как N/A** — ревизия 23.04.26 показала, что `_v1` контракт уже выровнен: `px4_msgs/msg/VehicleLocalPosition.msg` идентичен `~/PX4-Autopilot/msg/versioned/VehicleLocalPosition.msg`; PX4 main публикует `vehicle_status_v2` (MESSAGE_VERSION=2), `vehicle_local_position_v1` (=1), `vehicle_odometry` (=0), `trajectory_setpoint` (=0), `vehicle_command` (=0), `offboard_control_mode` (unversioned); все критические подписки в коде (`px4_bridge_node.cpp`, `offboard_takeoff_via_twist_mux.py` — базовый класс миссий) уже используют именно эти имена. Файл `dds_topics.yaml` в PX4 не содержит `_v1` — суффиксы генерирует uxrce_dds_client из `MESSAGE_VERSION` per-message; патчить нечего, и так работает. Gazebo-стек на `main` остаётся на CycloneDDS — не трогается.

Дата последнего обновления: **06.07.26 17:55**.
Ветка: **`ue5-migration`** (НЕ main).
HEAD commit: **`d80e2f4`** — `ue5: task09 wip — PX4-era freeze: one-button scripts, scan_altitude_gate, lidar self-hit+GC patch` (S1 плана `PLAN_UE5_SIMPLE_LAUNCH.md`). Предыдущие gate: Task 8.6 (`99fa514`), Task 8.5 (`be00797`), Task 8 (`7c20565`).

> **Железное правило пользователя:** «Я всегда даю задачи только по `ACTIVE_TASK.md` — он всегда должен быть актуальным». Значит: после **любого** коммита / gate / смены фокуса агент **обязан** обновить этот файл (HEAD commit, текущая задача, прогресс-таблица). Нет свежего `ACTIVE_TASK.md` → пользователь не может дать следующую задачу → вся система ломается.

---

## Первое, что делает новый агент

1. Прочесть полностью этот файл (ACTIVE_TASK.md).
2. Прочесть `ue5/PROGRESS.md` — текущий чеклист по 14 задачам плана.
3. Прочесть `PLAN_UE5_MIGRATION.md` — детальные критерии приёмки по каждой задаче.
4. Проверить git state:
   ```bash
   git branch --show-current    # должно быть ue5-migration
   git log --oneline -8         # последние коммиты с префиксом ue5:
   git tag -l 'ue5-*'           # теги выполненных задач (ожидается task00..task04 done)
   ```
5. **Task 6 уже начат** — см. секцию «Task 6 in-flight: где остановились» ниже. НЕ начинать с нуля. Продолжить с диагностики `lidar=0`.

---

## Что это за миграция — контекст

Gazebo-стек работает (PX4 + ROS 2 + SLAM + миссии `explore_mission.py`, `goto_mission.py`). Но картинка простая, для презентаций (LinkedIn, инвесторы) нужна реалистичная визуализация. У пользователя есть **UE 5.2 проект `Blocks` с картой склада `factory.umap`** — legacy прошлого UE-подхода, куда сейчас ставим **Cosys-AirSim 5.2-v3.3** как bridge между UE5 и нашим PX4+ROS 2 стеком.

**Принцип миграции:** Gazebo-стек НЕ ТРОГАТЬ. UE-стек разворачивается в ветке `ue5-migration`, с новыми скриптами с префиксом `ue5_`. Топики и TF-фреймы делаются **1:1 идентичными** Gazebo-контракту — чтобы `explore_mission.py`, `goto_mission.py`, SLAM и RViz2 не отличали один симулятор от другого.

**Детали по всем решениям:** `PLAN_UE5_MIGRATION.md` (14 задач с gate-ами).

---

## Правила выполнения — НЕ НАРУШАТЬ

1. **Gate-контроль: не переходить к следующей задаче пока не пройден критерий приёмки текущей.** Gate = реальный вывод (живой топик, взлетающий дрон, видео, метрики), не «код написан». Формулировки gate'ов — в `PLAN_UE5_MIGRATION.md`.
2. **Один коммит на задачу.** Формат: `ue5: taskNN <короткое описание>`. Тег: `ue5-taskNN-done`. Если задача большая — можно делить на суб-коммиты с суффиксом (`task03-setup`, `task03-verified`).
3. **Gazebo-стек неприкосновенен.** Никаких правок в `simulation/`, `scripts/run_*.sh` без префикса `ue5_`, в существующих launch-файлах. Всё UE-новое живёт в `ue5/` или в `scripts/ue5_*.sh`.
4. **Топики/TF — 1:1 Gazebo контракт.** LiDAR на `/drone/perception/lidar/raw`, камеры на `/drone/camera/{forward,down}/image_raw`, фреймы `base_link`, `lidar_link`, `camera_forward_link`, `camera_down_link`, `odom`, `map`. Любое расхождение — блокер.
5. **Язык с пользователем — русский.** Никаких «проверим», «сейчас сделаем» — только по факту что сделано.
6. **Перезапуск без спроса разрешён** в активной разработке (memory: `feedback_restart_autonomy`). Destructive-actions (`git reset --hard`, `--no-verify`, удаление веток) — всегда с подтверждением.
7. **Не маскировать ошибки.** `|| true`, пустые catch, `--ignore-errors` — только если явно оправдано и описано в коммите.
8. **Спрашивать пользователя в трёх случаях:** (a) фреймворк/карта не подходит, (b) перед любым деструктивным действием вне репо, (c) перед merge в `main` на Task 12.
9. **`ACTIVE_TASK.md` обновлять всегда.** После любого коммита — править «HEAD commit», таблицу прогресса, раздел «Что уже сделано». После gate — менять «Где мы находимся». Это не рутина, это контракт с пользователем (он смотрит только сюда). **Формат «Дата последнего обновления»: `DD.MM.YY HH:MM`** (например `20.04.26 11:26`) — брать из `date '+%d.%m.%y %H:%M'` в момент правки.
10. **Изоляция от Drone_Interceptor (соседний проект в той же WSL).** Наш UE5-стек живёт на **`ROS_DOMAIN_ID=17`**, интерцептор на `42`, домен `0` — scratch. Все `ue5_*.sh` скрипты экспортируют `ROS_DOMAIN_ID=17` сами и имеют pre-flight guard: отказ если `arducopter` SITL или Gazebo `open_field.sdf` уже бегут (конфликт MAVLink UDP 14550). **Для ad-hoc `ros2 topic list / hz / echo` в новом shell** — **обязательно** `export ROS_DOMAIN_ID=17` + `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` + `export CYCLONEDDS_URI=file:///mnt/c/CORTEXIS/Drone_new_method/ue5/config/cyclonedds_loopback.xml`, иначе свежий shell не увидит нашего графа.

---

## Прогресс по задачам (выжимка из `ue5/PROGRESS.md`)

| # | Задача | Статус |
|---|---|---|
| 0 | Подготовка ветки и бэкап | ✅ DONE (`ue5-task00-done`) |
| 1 | Выбор фреймворка — Cosys-AirSim 5.2-v3.3 | ✅ DONE (`ue5-task01-done`) |
| 2 | Инвентаризация карты `factory.umap` | ✅ DONE (частично — скриншоты перенесены в T3 gate) |
| 3 | Установка UE + Cosys-AirSim, Blocks rebuild | ✅ DONE (`ue5-task03-done`, Python API sanity) |
| 4 | PX4 SITL + AirSim bridge (WSL ↔ Windows) | ✅ DONE (`ue5-task04-done`, mirrored net + commander takeoff) |
| 5 | AirSim ROS 2 wrapper (топики + TF) | ✅ DONE (`ue5-task05-done`, odom 100 Hz + TF + 20 топиков) |
| 6 | Topic & frame remapping (**критично для совместимости**) | ✅ DONE (`ue5-task06-done`, все 3 топика 10.9 Hz, TF полный) |
| 7 | Импорт/использование `factory.umap` в AirSim-проекте | ✅ DONE (`ue5-task07-done`, takeoff inside warehouse + 10 Hz ROS + 16384 pts LiDAR scan) |
| 8 | Запуск SLAM поверх UE5 | ✅ DONE (`ue5-task08-done`, /map 594×311, free=19236, TF chain OK) |
| **8.5** | **Переход UE5-стека на Fast DDS (defaults) + rebuild MicroXRCEAgent v2.4.3** | ✅ DONE (gate 22.04.26 21:18: lidar/cam 10 Hz, `/map` 583×613, 65 `/fmu/` топиков) |
| **8.6** | **Выровнять `px4_msgs` под PX4 SITL `_v1` contract** | ✅ DONE (23.04.26, закрыта как N/A — контракт уже выровнен, см. секцию ниже) |
| 9 | `scripts/ue5_run_{explore,goto,present}.sh` | 🟡 WIP (`9164fd5`: код готов + pre-flight OK; осталось прогнать E2E gate) |
| 10 | E2E миссия EXPLORE в UE5 | ⬜ |
| 11 | E2E миссия GOTO в UE5 | ⬜ |
| 12 | Бенчмарк UE5 vs Gazebo, решение merge | ⬜ |
| 13 | Документация и хэндовер | ⬜ |

---

## План развязки Task 9 — Task 8.6 + Task 9 (8.5 закрыта 22.04.26)

> Task 8.5 закрыта — см. секцию «Task 8.5 — DONE» ниже. Остаются Task 8.6 + Task 9. Раздел ниже — исходная формулировка плана развязки, оставлена как историческая документация обоснования (почему не CycloneDDS, почему не форк MicroXRCEAgent, почему не MAVROS).

## (исторический) План развязки Task 9 — Task 8.5 + Task 8.6 (принято 22.04.26)

> **Терминологическая памятка для следующего агента.** В этом файле «UE5-стек» = всё что живёт в `ue5/` (launch/, scripts/, config/, nodes/) — это **ROS 2-слой** миграции в WSL. **Unreal Engine остаётся 5.2**, `factory.umap` остаётся, Cosys-AirSim плагин остаётся, PX4 SITL остаётся, миссии `explore_mission.py`/`goto_mission.py` остаются без правок. Меняется только **DDS middleware** между ROS-нодами (CycloneDDS → Fast DDS + SHM). Это внутренний транспорт ROS 2, которого пользователь на экране не видит.

### Корень блокера
Сегодняшний smoke-тест `ue5_run_explore.sh` выявил два независимых root-cause'а, которые не решаются «по месту» в рамках скриптовой задачи:

1. **DDS interop.** `MicroXRCEAgent` (apt-пакет `ros-humble-micro-xrce-dds-agent`) линкован с **Fast DDS**. PX4 подключился, агент создал 27 datawriters (включая `rt/fmu/out/vehicle_local_position_v1`), подтверждено в `uxrce.log`. Но наш стек — **CycloneDDS** с unicast-only конфигом на `lo` (Task 6 fix для MTU 1500 на WSL2 `loopback0`). Через `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` клиент видит `/fmu/*` нормально; через `rmw_cyclonedds_cpp` на том же domain=17 — пустой список. Пробовал: FastDDS XML с `initialPeersList=127.0.0.1` + `metatrafficUnicastLocatorList=127.0.0.1` + `userTransports` с `interfaceWhiteList=127.0.0.1` — не пересекает.
2. **PX4 `_v1` topic contract.** Эта сборка PX4 публикует `rt/fmu/out/vehicle_local_position_v1` (с суффиксом). `px4_msgs` в репо соответствует старому PX4 без суффиксов. Миссия `explore_mission.py` подписана на `/fmu/out/vehicle_local_position` — даже после DDS-фикса миссия всё ещё не получит данные, пока имена не сойдутся.

### Почему лучший путь — перевести UE5-стек на Fast DDS + SHM

**Цель миграции не нарушается.** UE5 изначально задуман как **параллельный** стек (ветка `ue5-migration`, всё живёт в `ue5/`, никаких правок в `simulation/`, `src/`, `scripts/run_*.sh` без префикса `ue5_`). Gazebo-стек остаётся на CycloneDDS ровно как сейчас. Переключение RMW **только внутри UE5-стека** — ровно такое же разветвление как всё остальное в `ue5/` (свой launch, свой bringup, свой env-экспорт в скриптах). Миссии `explore_mission.py`, `goto_mission.py` **RMW-нейтральны** (используют rclpy / std ROS 2 API) — переключение RMW им прозрачно.

**Преимущества Fast DDS + SHM для UE5-стека:**
- **SHM (Shared Memory) transport** — same-host общение через `/dev/shm`, не через UDP. Большие сообщения (`PointCloud2` ~200 KB, камеры ~230 KB/кадр) идут без фрагментации — **Task 6 MTU-fix становится не нужен на UE5-стеке**. Workaround удаляется, cleanup.
- **MicroXRCEAgent homogeneous** — агент на Fast DDS, все остальные ноды на Fast DDS — нет interop-границы, discovery работает из коробки.
- **SHM отказоустойчив** — если `/dev/shm` недоступен, Fast DDS fallback'ится на UDP unicast (который мы дополнительно ограничим localhost'ом через XML).
- **Нет disruption для Gazebo-стека** — он на `main`, на CycloneDDS, его config никто не трогает.

**Альтернативы и почему они хуже:**
- Собрать `MicroXRCEAgent` с CycloneDDS: upstream не поддерживает Cyclone vendor, только Fast DDS. Нужен форк / патч — долго и несопровождаемо.
- Interop fix между Cyclone и Fast DDS: хрупкий, часами debug'а без гарантии, зависит от WSL2 kernel/routing. Технический долг.
- MAVROS вместо uXRCE-DDS: переписать миссии на MAVROS-топики — нарушает «миссии без изменений», большой scope.

### Task 8.5 — конкретные шаги

**Цель:** UE5-стек устойчиво работает на Fast DDS. SLAM, `/fmu/*` видны из одного графа.

1. Создать `ue5/config/fastdds_ue5.xml` — production-профиль UE5-стека:
   - SHM transport (primary, for same-host).
   - UDP unicast transport с `interfaceWhiteList=127.0.0.1` (fallback).
   - `initialPeersList=127.0.0.1` (discovery на localhost).
   - `is_default_profile="true"`.
2. Обновить все `ue5/scripts/*.sh` (`ue5_bringup.sh`, `ue5_slam.sh`, `ue5_present.sh`, `ue5_px4_sitl.sh`):
   - `export RMW_IMPLEMENTATION=rmw_fastrtps_cpp`.
   - `export FASTRTPS_DEFAULT_PROFILES_FILE=${UE5_ROOT}/config/fastdds_ue5.xml`.
   - `unset CYCLONEDDS_URI` (или удалить export).
   - Cross-project guard сохраняется (ROS_DOMAIN_ID=17, refuse if ArduCopter/open_field.sdf).
3. Пересобрать `airsim_ros_pkgs` если нужно: `rclcpp` RMW-нейтрален, скорее всего `--force-cmake-configure` достаточно (проверить).
4. Memory: обновить `project_wsl2_loopback_mtu.md` — «actual на Gazebo-стеке (Cyclone unicast на lo). На UE5-стеке не применимо — Fast DDS SHM обходит UDP полностью». Новая запись `project_ue5_dds.md` — «UE5 stack on Fast DDS + SHM; домен 17; конфиг в ue5/config/fastdds_ue5.xml».
5. Gate:
   - `/drone/perception/lidar/raw/points` ≥ 9 Hz.
   - `/drone/camera/{forward,down}/image_raw` ≥ 9 Hz.
   - `/map` растёт при движении (как в Task 8 gate).
   - `/fmu/out/vehicle_local_position_v1` виден через `ros2 topic echo` из нового shell'а с fastdds env.
   - TF дерево `map → odom → base_link → lidar_link` OK.
6. Commit `ue5: task08.5 done — UE5 stack on Fast DDS + SHM`, tag `ue5-task08.5-done`.

### Task 8.6 — конкретные шаги

**Цель:** миссии `explore_mission.py`, `goto_mission.py` читают `/fmu/out/*` без изменений своего кода.

Два пути — выбираем тот, что безопаснее для Gazebo:

**Вариант A (preferred):** обновить PX4 `dds_topics.yaml`, убрав `_v1` суффиксы, чтобы PX4 публиковал те же имена что и `px4_msgs` в репо.
- Редактировать `~/PX4-Autopilot/src/modules/uxrce_dds_client/dds_topics.yaml`.
- Заменить `topic: /fmu/out/vehicle_local_position_v1` → `topic: /fmu/out/vehicle_local_position` (и остальные `_v1`).
- Пересобрать PX4 SITL (`make px4_sitl_default`).
- Плюс: Gazebo-стек тоже начинает использовать эту PX4-сборку → consistency между стендами.
- Минус: нужна одна пересборка PX4 (~5 мин).

**Вариант B:** обновить `src/px4_msgs/` в репо до версии совместимой с PX4 SITL (и добавить `_v1`-имена в миссии).
- Больше правок в коде, затрагивает миссии.
- Гарантирует, что PX4 SITL остаётся upstream.

Рекомендация: **Вариант A** — меньше хирургии, один точечный YAML-патч, миссии и `px4_msgs` не трогаются.

Gate:
- `ros2 topic echo /fmu/out/vehicle_local_position` выдаёт данные (не timeout).
- `explore_mission.py` проходит «Waiting for PX4 status and local position» без ERROR.
- Commit `ue5: task08.6 done — PX4 dds_topics.yaml aligned with px4_msgs`, tag `ue5-task08.6-done`.

### Task 9 — что останется после 8.5 + 8.6

Скрипты уже написаны (`9164fd5`). Остаётся только прогнать end-to-end:

1. `bash ue5/scripts/ue5_run_explore.sh --record` → дрон взлетает → автономно исследует склад → строит карту → возвращается.
2. `bash ue5/scripts/ue5_run_goto.sh --record` → клик по Known Map → дрон летит туда → [DOC] → RTH.
3. Обе миссии завершаются штатно (`rc=0`). Видео сохранены.
4. Commit `ue5: task09 done — explore + goto missions fly in UE5`, tag `ue5-task09-done`.

### Риски и как с ними будем справляться

- **Fast DDS SHM на WSL2 может споткнуться о `/dev/shm` permissions.** Mitigation: UDP unicast fallback прописан в XML, деградация graceful. Проверим в Gate шаге Task 8.5.
- **`ROS_DOMAIN_ID=17` isolation не тестирован на Fast DDS.** Mitigation: тот же cross-project guard (`pgrep arducopter`, `pgrep open_field`) симметричен, плюс проверим `ros2 topic list` видит только наш граф.
- **Скрытые CycloneDDS-specific настройки в миссиях.** Mitigation: миссии RMW-нейтральны (rclpy/std API), никаких cyclone-only фичей не использовано; если что — откат одним commit'ом.
- **PX4 пересборка сломает что-то в Gazebo-стеке.** Mitigation: изменение только в `dds_topics.yaml`, никаких модулей. Gazebo прогон проведём опционально, но падения маловероятны.

### Эстимейт

- Task 8.5: 1.5–2 часа (XML + env в скриптах + пересборка airsim_ros_pkgs + gate).
- Task 8.6: 30–45 минут (YAML патч + PX4 rebuild + проверка echo).
- Task 9 gate: 30–45 минут (прогон двух миссий с записью).

Итого: **3 часа до `ue5-task09-done`** при отсутствии сюрпризов.

---

## Task 8.6 — DONE (23.04.26, N/A — контракт уже выровнен)

### Кратко
План 8.6 (Вариант A: патч `~/PX4-Autopilot/src/modules/uxrce_dds_client/dds_topics.yaml` + PX4 rebuild) предполагал, что в репо `px4_msgs` без `_v1`/`_v2`, а PX4 публикует с суффиксами — и миссии не получают данные. Реальная ревизия 23.04.26 показала, что **это предположение было ошибочным** (plan был написан на этапе Task 9 wip2 до фикса 8.5, когда агент видел 0 `/fmu/*` топиков — настоящая причина оказалась v3.0.1 агент, закрыта в 8.5).

### Что проверено
- `src/px4_msgs/msg/VehicleLocalPosition.msg` vs `~/PX4-Autopilot/msg/versioned/VehicleLocalPosition.msg` — **diff пусто** (идентичны).
- То же для `VehicleStatus.msg` — идентичны.
- `MESSAGE_VERSION` в PX4 main для ключевых сообщений: VehicleStatus=2, VehicleLocalPosition=1, VehicleOdometry=0, TrajectorySetpoint=0, VehicleCommand=0. `OffboardControlMode` не versioned (лежит в `msg/`, а не `msg/versioned/`).
- `dds_topics.yaml` **не содержит** `_v1` суффиксов — они добавляются автоматически `generate_topic_name()` в `src/modules/uxrce_dds_client/utilities.hpp` из `MESSAGE_VERSION` per-message.
- Подписки/публикации в коде репо (grep по `/fmu/(in|out)/*`):
  - `src/control/px4_bridge/src/px4_bridge_node.cpp`: `/fmu/out/vehicle_status_v2`, `/fmu/out/vehicle_odometry`, publish `/fmu/in/trajectory_setpoint`, `/fmu/in/offboard_control_mode` — **всё соответствует MESSAGE_VERSION**.
  - `scripts/offboard_takeoff_via_twist_mux.py` (базовый класс `OffboardTakeoff`, от которого наследуются `explore_mission.py` и `goto_mission.py`): `/fmu/out/vehicle_status_v2`, `/fmu/out/vehicle_local_position_v1`, publish `/fmu/in/vehicle_command`, `/fmu/in/offboard_control_mode`, `/fmu/in/trajectory_setpoint` — **всё соответствует**.
  - Неактуальные unversioned упоминания (`scripts/arm_and_takeoff.py`: `/fmu/out/vehicle_local_position`; `src/slam/fast_lio2_wrapper/.../imu_adapter_node.py`: `/fmu/out/sensor_combined`) — в UE5 критическом пути explore/goto не участвуют.
- Task 8.5 gate (22.04.26 21:18) уже наблюдал 65 `/fmu/*` топиков через `rmw_fastrtps_cpp` — доказательство, что контракт работает.

### Решение
Закрыть 8.6 без изменений кода и без пересборки PX4. Переход сразу к Task 9 gate — прогон миссий.

### Gotchas для будущих агентов
- Если в будущем PX4 main обновит `MESSAGE_VERSION` какого-то сообщения, суффикс в топике сменится (`_v1` → `_v2`) — тогда нужно обновить строковые константы в соответствующих файлах репо. Проверка — `grep -rE '/fmu/(in|out)/[a-z_0-9]+' src scripts` + `grep MESSAGE_VERSION ~/PX4-Autopilot/msg/versioned/*.msg`.
- Суффикс добавляет **PX4-клиент** в `utilities.hpp:35-36`: `snprintf(version, sizeof(version), "_v%u", ...)`. Отключить глобально нельзя без патча PX4 → не путь.

---

## Task 8.5 — DONE (22.04.26 21:18)

### Что сделано
- Удалён hand-tuned `ue5/config/fastdds_ue5.xml` (и старый `fastdds_loopback.xml`). Fast DDS с дефолтами (SHM + UDP multicast/unicast) работает из коробки; наш профиль с `<useBuiltinTransports>false</useBuiltinTransports>` ломал discovery между Fast DDS 2.6 (rmw) и 2.14 (агент).
- Все `ue5/scripts/*.sh`: RMW переключён на `rmw_fastrtps_cpp`, убраны все ссылки на `FASTRTPS_DEFAULT_PROFILES_FILE` и `CYCLONEDDS_URI`. В `ue5_present.sh` добавлена переменная `AGENT_BIN` с дефолтом `~/Micro-XRCE-DDS-Agent/build_v243/MicroXRCEAgent` (можно переопределить `MICRO_XRCE_AGENT=<path>`).
- Убрана проверка `[ ! -f "$CYCLONE_CFG" ]` — больше не нужна.
- Поправлен launch doc в `ue5/launch/ue5_bringup.launch.py` — описывает актуальный env.

### Корневая причина Task 9 WIP2 (реально — не как в плане)
Plan говорил «Cyclone не видит FastDDS-агента — переведём всё на Fast DDS». Реальная причина оказалась ДРУГОЙ:
- `/usr/local/bin/MicroXRCEAgent` пользователь собрал из source как **v3.0.1** → линкован с **libfastdds.so.3.5.0.0** (Fast DDS 3.x API, wire-incompatible с 2.x).
- ROS Humble `rmw_fastrtps_cpp` линкован с **libfastrtps.so.2.6** (Fast DDS 2.x).
- Версии 2.x ↔ 3.x несовместимы на уровне RTPS/SHM даже в одном домене, независимо от RMW или кастомного профиля.
- Fix: собран MicroXRCEAgent **v2.4.3** (vendored Fast DDS 2.14) в `~/Micro-XRCE-DDS-Agent/build_v243/`, ldd → `libfastrtps.so.2.14.6`. Binary самодостаточен через RPATH на `temp_install/`. Старый v3.0.1 в `/usr/local/bin/` не трогался (не смогли без sudo, и не нужно — скрипт идёт по абсолютному пути через `AGENT_BIN`).

### Пройденный gate (22.04.26 21:18)
| Проверка | Результат |
|---|---|
| rclpy на rmw_fastrtps_cpp видит `/fmu/*` | **65 топиков** (было 0) |
| `/drone/perception/lidar/raw/points` | **10.00 Hz** |
| `/drone/camera/forward/image_raw` | **10.00 Hz** |
| `/drone/camera/down/image_raw` | **10.00 Hz** |
| `/map` pre-move (drone на земле) | 41×11 @ 5 cm (2.05×0.55 m, free=107, occ=57) |
| `/map` post-move (траектория ~20 м horizontal + вертикаль) | **583×613 @ 5 cm = 29.2×30.7 m, free=30169, occ=2458** |
| TF chain `map→odom→base_link→lidar_link` | OK (SLAM owns map→odom, bringup статиками — base→lidar и камеры) |
| Артефакт | `ue5/logs/task085_map.{pgm,yaml}` (349 KB) |

Движение дрона: AirSim Python API `c.enableApiControl(True)` + `c.armDisarm(True)` + `moveByVelocityBodyFrameAsync` → MAVLink SET_POSITION_TARGET в PX4. Без `enableApiControl(True)` PX4 держит takeoff-позицию (lockstep mode).

### Gotchas для будущих агентов
- **Fast DDS 2.x и 3.x wire-incompatible.** Любой bin linked с libfastdds.so.3.* не взаимодействует с ROS Humble. Проверять через `ldd $(which MicroXRCEAgent) | grep fast`.
- **Fast DDS SHM segment layout менялся между 2.6 и 2.14** (скорее всего). Therefore кастомный профиль с `useBuiltinTransports=false` + custom SHM descriptor ломал discovery. Дефолты работают — не переконфигурировать без reason.
- **PX4 SITL в PX4Multirotor mode игнорирует AirSim velocity команды без `enableApiControl(True)`** — это не sanity в SimpleFlight style. Для AirSim-управления в PX4 mode — сначала `enableApiControl(True) + armDisarm(True)`.
- **msgpack-rpc-python + tornado compat для cosysairsim**: `pip install 'msgpack<1' 'tornado<6' msgpack-rpc-python`. Пакет `rpc-msgpack` не работает с устаревшим FastDDS Python API.
- **WSL2 exit code 9** в sandbox tool wrappers часто ложное — команды на самом деле прошли. Проверять через `ps aux` / `pgrep`.

---

## Task 8 — DONE (22.04.26)

### Что сделано
- `ue5/launch/ue5_slam.launch.py` — включает `ue5_bringup.launch.py` с `publish_map_odom_identity:=false` (SLAM owns `map→odom`) + `pc2_to_scan` (3D PC2→2D LaserScan) + `scan_level_filter` (drop tilted scans > 5°) + `slam_toolbox` async (wall-clock, перекрывая `use_sim_time=true` из YAML — AirSim не публикует `/clock`).
- `ue5/scripts/ue5_slam.sh` — shell wrapper, симметричный `ue5_bringup.sh` (env + source + kill prev + `ros2 launch` + cross-project guard ArduCopter/open_field.sdf).
- `ue5/scripts/probe_map.py` + `save_map.py` — rclpy-скрипты для проверки `/map` и TF без `ros2 topic` CLI (daemon timeout на WSL2).

### Корневой фикс: `MaxAutoParticipantIndex`
CycloneDDS default=9 слишком мал для UE5 SLAM-стека. Участников: `airsim_node` + `ue5_frame_adapter` + 5× `static_transform_publisher` + `pc2_to_scan` + `scan_level_filter` + `slam_toolbox` + ad-hoc ros2 CLI = 10+. 9-й падал с `Failed to find a free participant index for domain 17`. В `ue5/config/cyclonedds_loopback.xml` добавил `<MaxAutoParticipantIndex>60</MaxAutoParticipantIndex>`.

### Пройденный gate (22.04.26 12:24)
| Проверка | Результат |
|---|---|
| `/scan` (pc2_to_scan → slam_toolbox) | stable 10 Hz, 511/720 hits/scan |
| `/scan_filtered` (после scan_level_filter) | passed=2851 dropped=0 (roll=+0.1 pitch=+0.2) |
| `slam_toolbox` | `Registering sensor: [Custom Described Lidar]` + публикует `/map`, `/slam_toolbox/{feedback,graph_visualization,scan_visualization}` |
| Старт-карта (drone spawn) | `/map` 40×14 @ 5 cm = 2×0.7 м |
| После движения (~10 м forward, yaw 90°, back) | `/map` **594×311** @ 5 cm = 29.7×15.55 м, origin=(-14.74, -6.94), free=19236, occupied=1164, unknown=164334 |
| TF chain | `map → odom`, `odom → base_link`, `base_link → lidar_link` — все три lookup OK из нового участника (с 8-sec discovery spin) |
| Артефакт | `ue5/logs/task08_map.{pgm,yaml}` (184 KB, ROS map_server format) |

### Gotchas для будущих агентов
- **`ros2 topic list` хэнгается на WSL2 mirrored сетях** через daemon (XML-RPC socket timeout ~60 сек). Use `--no-daemon` или rclpy-скрипт. См. memory `project_wsl2_loopback_mtu.md`.
- **AirSim lidar `msg.header.stamp` не равен wall clock** — отстаёт на UE uptime от старта (~10–20 сек). Не ломает SLAM: airsim_node TF odom→base_link в том же timebase что и scan; static TFs stamp-independent.
- **`moveByVelocityBodyFrameAsync` в AirSim Python API работает в PX4 mode** — отправляет через MAVLink, PX4 исполняет. В отличие от `simSetVehiclePose` (конфликт с lockstep) — годится для быстрых sanity-движений.
- **SLAM — wall-clock (`use_sim_time:=false`).** AirSim не публикует `/clock` (в отличие от Gazebo). YAML `slam_toolbox_online_async.yaml` имеет `use_sim_time: true` для Gazebo; launch перекрывает параметром.

---

## Task 6 — DONE (21.04.26)

### Что сделано
- `ue5/nodes/ue5_frame_adapter.py` — Python relay airsim → Gazebo-контракт (топики + frame_ids + фильтрация TF).
- `ue5/launch/ue5_bringup.launch.py` — airsim_node + adapter + 5 статик-TF + map→odom identity.
- `ue5/scripts/ue5_bringup.sh` — shell-обёртка (env + source + kill prev + launch).
- Диагностические скрипты: `ue5/scripts/probe_lidar.py`, `probe_camera_qos.py`.

### Корневая причина `lidar=0` и фикс
WSL2 mirrored networking шлёт `127.0.0.1` через `loopback0` (MTU 1500), не через `lo` (MTU 65536). RTPS паковал PointCloud2 (~24 KB) в UDP ≥ MTU → ядро IP-фрагментировало → Hyper-V virt switch дропал 83% (`cat /proc/net/snmp | grep ^Ip:` → ReasmFails=91650 / ReasmReqds=110108). Fix в `ue5/config/cyclonedds_loopback.xml`: `<MaxMessageSize>1400 B</MaxMessageSize>` + `<FragmentSize>1344 B</FragmentSize>` — теперь RTPS сам фрагментирует под MTU с NACK-recovery. Память: `project_wsl2_loopback_mtu.md`.

### Сопутствующие фиксы
- `ue5_frame_adapter.py`: lidar sub RELIABLE/depth=10, cameras sub+pub BE (`sensor_qos`, ROS 2 convention для `sensor_msgs/Image`).
- `ue5_bringup.launch.py`: default `img_every_n_sec` 0.5 → 0.1 (10 Hz, Gazebo-контракт).
- `ue5/Blocks/Plugins/AirSim/Source/UnrealSensors/UnrealLidarSensor.cpp:223` — vendored patch, DrawPoint lifetime `1/(freq*2)` → `1.05/freq` (50 ms → 105 ms, перекрывает scan period 100 ms). Устраняет мигание LiDAR-точек в UE viewport при `DrawDebugPoints: true`. Плагин пересобран (`BlocksEditor Win64 Development`, 20 с).
- `ue5/Blocks/settings.json`: `DrawDebugPoints: true` + блок `SubWindows` (два окна камер `forward`/`down` поверх UE viewport). Синхронизировано в `~/Documents/AirSim/settings.json`.

### Пройденный gate (21.04.26 14:10)
| Проверка | Результат |
|---|---|
| `ros2 topic hz /drone/perception/lidar/raw/points` | **10.911 Hz**, std 0.7 ms, 32ch PC2 ~200 KB/msg |
| `ros2 topic hz /drone/camera/forward/image_raw` | **10.914 Hz** |
| `ros2 topic hz /drone/camera/down/image_raw` | **10.905 Hz** |
| TF tree | `map → odom → base_link → {lidar_link, camera_forward_link, camera_down_link → camera_down_optical_frame, link}` |
| UE viewport | LiDAR-точки видны без мигания + 2 sub-окна камер |
| Python API sanity | `vehicles: ['PX4']`, `lidar pts/scan: 16384` (32ch подтверждён) |

### Gotchas для будущих агентов
- **GPULidar НЕ работает на Multirotor** в этой версии Cosys-AirSim: при `SensorType: 8` UE падает с «GPULiDAR sensor from MultiRotor vehicle as this combination is not supported». Отсюда необходимость vendored patch CPU-лидара.
- Vendored patch в `ue5/Blocks/Plugins/AirSim/Source/UnrealSensors/UnrealLidarSensor.cpp` (трекается в git) и зеркальный в `ue5/Cosys-AirSim/...` (gitignored). При апдейте Cosys-AirSim — применять заново.
- `cosysairsim` Python API требует `msgpack-rpc-python` (не установлен по умолчанию в WSL) — `pip3 install --user msgpack-rpc-python`.
- Launch-скрипт `ue5_launch_game.sh` требует git-bash на Windows с конверсией `/c/...` в `C:/...` — проще звать UE через PowerShell `Start-Process` с Windows-путями.

---

## Что уже сделано автоматически в Task 5 (не пересоздавать!)

- ❗ **`airsim_ros_pkgs` + `airsim_interfaces` собраны** — colcon в `ue5/Cosys-AirSim/ros2/` (не в отдельном `~/airsim_ros_ws` — `CMakeLists.txt` ожидает in-tree layout `<root>/ros2/src/airsim_ros_pkgs` с `AIRSIM_ROOT=../../../`). `colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release`.
- ❗ Зависимости: `ros-humble-mavros-msgs`, `ros-humble-geographic-msgs` (apt), rpclib 2.3.0 в `ue5/Cosys-AirSim/external/rpclib/`, Eigen 3.4.0 в `ue5/Cosys-AirSim/AirLib/deps/eigen3/`.
- ❗ **Патч Cosys-AirSim wrapper**: `ue5/patches/cosys_airsim_timer_fix.patch` — 4 строки в `ros2/src/airsim_ros_pkgs/src/airsim_ros_wrapper.cpp`. Без него lidar/cameras не публикуют (таймеры на sub-nodes, executor только main node). Применять после переклона: `cd ue5/Cosys-AirSim && git apply ../patches/cosys_airsim_timer_fix.patch`.
- ❗ **CycloneDDS unicast config**: `ue5/config/cyclonedds_loopback.xml`. Обязательно на WSL2 mirrored networking — иначе `ros2 topic list` висит бесконечно (multicast discovery не работает).
- ❗ **Launcher**: `ue5/scripts/ue5_airsim_node.sh`. Экспортирует RMW=cyclonedds + CYCLONEDDS_URI, source `/opt/ros/humble` + workspace, `ros2 run airsim_ros_pkgs airsim_node` с консервативными таймерами (img 2 Hz, lidar 10 Hz нагрузка, control 100 Hz).
- ❗ **Gate пройден (20.04.26 12:25)**:
  - `ros2 topic list` → 20 `/airsim_node/PX4/...` топиков + `/tf` + `/tf_static`.
  - Частоты: odom=100.15 Hz, imu=100.05 Hz, tf=100 Hz, lidar=1.30 Hz, forward=2.00 Hz, down=2.00 Hz.
  - `ros2 run tf2_ros tf2_echo world PX4/odom_local` при takeoff → z≈2.5m, обновляется.

**Запуск Task 5 стека (для справки):**
```bash
# 1. UE (должен быть в Play)
bash ue5/scripts/ue5_launch_game.sh

# 2. PX4 SITL в tmux
wsl -d Ubuntu-22.04 -u imuzolev bash -lc "\
  tmux new-session -d -s px4 'bash /mnt/c/CORTEXIS/Drone_new_method/ue5/scripts/ue5_px4_sitl.sh > /tmp/px4.log 2>&1'"

# 3. airsim_node в отдельном tmux
wsl -d Ubuntu-22.04 -u imuzolev bash -lc "\
  tmux new-session -d -s ros 'bash /mnt/c/CORTEXIS/Drone_new_method/ue5/scripts/ue5_airsim_node.sh > /tmp/airsim_node.log 2>&1'"

# 4. Проверка
wsl -d Ubuntu-22.04 -u imuzolev bash -lc "\
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; \
  export CYCLONEDDS_URI=file:///mnt/c/CORTEXIS/Drone_new_method/ue5/config/cyclonedds_loopback.xml; \
  export ROS_DOMAIN_ID=17; \
  source /opt/ros/humble/setup.bash; \
  source /mnt/c/CORTEXIS/Drone_new_method/ue5/Cosys-AirSim/ros2/install/setup.bash; \
  ros2 topic list --no-daemon | grep airsim"

# 5. Стоп
wsl -d Ubuntu-22.04 -u imuzolev bash -lc "tmux kill-session -t ros; tmux kill-session -t px4"
```

---

## Что уже сделано автоматически в Task 4 (не пересоздавать!)

- ❗ **WSL2 mirrored networking** включён через `C:/Users/Иван/.wslconfig` (добавлены `networkingMode=mirrored` и секция `[experimental] hostAddressLoopback=true`). После `wsl --shutdown` bidirectional `127.0.0.1` работает: Windows→WSL и WSL→Windows.
- ❗ `ue5/scripts/ue5_px4_sitl.sh` — запуск PX4 SITL (`make px4_sitl_default none_iris`) с `PX4_SIM_HOSTNAME=localhost`.
- ❗ `ue5/scripts/ue5_task04_gate.py` — автоматический 60s watchdog (z drift, |v|, NaN).
- ❗ `settings.json` (в `ue5/Blocks/` и `Documents/AirSim/`): удалён неверный `COM_OBL_ACT` (PX4 не знает такого параметра → лог-шум).
- ❗ **Gate пройден реальным полётом** (2026-04-20): UE -game + PX4 через tmux → `commander takeoff` → z=-2.55m, `vehicle_local_position` все valid=True, 60s hover z-drift 0.14m.

**Запуск Task 4 стека (для справки):**
```bash
# 1. UE
bash ue5/scripts/ue5_launch_game.sh            # ждёт пока 127.0.0.1:41451 не готов

# 2. PX4 в tmux (интерактивный pxh>)
wsl -d Ubuntu-22.04 -u imuzolev bash -lc "\
  tmux new-session -d -s px4 'bash /mnt/c/CORTEXIS/Drone_new_method/ue5/scripts/ue5_px4_sitl.sh 2>&1 | tee /mnt/c/CORTEXIS/Drone_new_method/ue5/logs/px4.log'"

# 3. Команды в PX4
wsl -d Ubuntu-22.04 -u imuzolev bash -lc "tmux send-keys -t px4 'commander takeoff' Enter"

# 4. Проверка полёта
py -3 ue5/scripts/ue5_task04_gate.py           # 60s watchdog

# 5. Стоп
wsl -d Ubuntu-22.04 -u imuzolev bash -lc "tmux send-keys -t px4 'commander land' Enter; sleep 8; tmux kill-session -t px4"
bash ue5/scripts/ue5_stop.sh                   # UE
```

---

## Что уже сделано автоматически в Task 3 (не пересоздавать!)

- ❗ Legacy плагины удалены: Microsoft AirSim v1.8.1 (685 MB), ProjectAirSim_BACKUP (4.2 GB), build artifacts
- ❗ Проект Blocks перемещён из `C:\Users\Иван\Documents\Unreal Projects\Blocks\` **в репо** `ue5/Blocks/`
- ❗ Git LFS активирован; `.gitattributes` в `ue5/Blocks/` маршрутизирует `.uasset`/`.umap`/`.dll` и др. через LFS
- ❗ Cosys-AirSim source склонирован в `ue5/Cosys-AirSim/` (в `.gitignore`, нужен для ROS 2 wrapper на Task 5)
- ❗ Precompiled plugin распакован в `ue5/Blocks/Plugins/AirSim/` (969 MB, `.pdb` выброшены)
- ❗ `ue5/Blocks/settings.json` переписан под **PX4Multirotor + 32ch LiDAR (720×32×10Hz) + 2 камеры (forward -5.73°, down -90°, 320×240)**, соответствует `simulation/models/x500_warehouse/model.sdf`
- ❗ `BlocksEditor` успешно пересобран с Cosys-AirSim (51 сек, exit 0)
- ❗ `.uplugin` манифесты legacy плагинов сохранены в `ue5/legacy_backup/` с инструкциями по восстановлению

**Все артефакты зафиксированы в коммитах `bb5db0e` и `2c15a1f`.**

### Инфраструктура (не связана с Task 3, коммит `7313218`)
- ❗ Obsidian auto-update pipeline собран: `SessionStart` + `Stop` хуки (`.claude/hooks/obsidian_*.py`), `.claude/settings.json` их регистрирует
- ❗ Windows Task Scheduler: `DroneObsidianDailyRollup` (23:30 daily) и `DroneObsidianWeeklyRollup` (Sun 22:45) — независимые от Claude-сессии
- ❗ 2 Decision records за 2026-04: Cosys-AirSim selection, Blocks в git через LFS
- ❗ Memory обновлена: `project_windows_python`, `project_obsidian_pipeline`
- Подробности — в `docs/knowledge/Daily/2026-04-20.md`

---

## Task 3 — как был закрыт (справочно)

**Первоначальный gate был WASD в Play** — это ОШИБКА в формулировке: AirSim SimpleFlight не управляется WASD, keymap другой (`Page Up/Down` для thrust, стрелки для pitch/roll). На ноуте пользователя нет PgUp/PgDn → переформулировали gate на **Python API smoke-test** (что заодно подтверждает канал AirSim↔Python, нужный на Task 5).

**Итоговый gate (пройден 2026-04-20):**
- `ue5/scripts/ue5_simpleflight_smoke.py` запущен при активном Play → всё 7 шагов:
  - Connect to 127.0.0.1:41451 ✓
  - takeoff → z=2.26m ✓
  - moveByVelocity(1 м/с forward, 3s) → x=2.12m ✓
  - land + disarm + releaseApiControl ✓
- Пакет: `py -3 -m pip install cosysairsim` (игнорировать warning про tornado — косметический).

**Обнаруженные gotchas (полезно на Task 4+):**
1. AirSim на старте создаёт дефолтный `settings.json` в `C:/Program Files/Epic Games/UE_5.2/Engine/Binaries/Win64/` если его нет ни в одной из стандартных locations. Этот дефолт — SettingsVersion 1.2, несовместим с Cosys-AirSim 2.0 → overlay warning "newer version / older settings".
2. Приоритет загрузки (эмпирически): `Documents/AirSim/settings.json` → `Engine/Binaries/Win64/settings.json` → project dir. Для надёжности положили идентичные копии в **Documents** и **project dir** (`ue5/Blocks/`).
3. Sanity test через AirSim Python API — стандарт для всех последующих gate'ов. Не тратить время на клавиатурный контроль.

---

## Ключевые файлы — карта репозитория

### Корневые документы
- `ACTIVE_TASK.md` — **этот файл**, точка входа
- `PLAN_UE5_MIGRATION.md` — полный план (14 задач + gate-критерии)
- `CLAUDE.md`, `CONTEXT.md` — правила проекта, архитектура, safety rules (Gazebo-часть)
- `PLAN_EXPLORE_AND_NAV.md` — старый план (Gazebo), **не трогать**

### Артефакты UE5 миграции (`ue5/`)
- `ue5/PROGRESS.md` — чеклист по всем 14 задачам с commit hashes
- `ue5/FRAMEWORK_DECISION.md` — обоснование выбора Cosys-AirSim (Task 1)
- `ue5/MAP_INVENTORY.md` — что в `factory.umap` и legacy-эксперименты (Task 2)
- `ue5/Blocks/` — UE проект **В РЕПО** (через LFS)
  - `ue5/Blocks/Blocks.uproject`
  - `ue5/Blocks/settings.json` + `SETTINGS_NOTES.md` (PX4Multirotor + 32ch LiDAR)
  - `ue5/Blocks/Content/warehouse/maps/factory.umap` — целевая карта (Task 7)
  - `ue5/Blocks/Plugins/AirSim/` — Cosys-AirSim плагин (in repo, LFS)
- `ue5/Cosys-AirSim/` — исходники (gitignored, 1.3 GB)
- `ue5/legacy_backup/` — `.uplugin` манифесты удалённых плагинов + инструкции

### Gazebo-стек (НЕ ТРОГАТЬ в UE-миграции)
- `simulation/` — Gazebo миры, x500_warehouse модель
- `src/` — ROS 2 пакеты (этих изменять нельзя)
- `scripts/run_explore.sh`, `scripts/run_goto.sh`, `scripts/present.sh` — Gazebo workflow
- `scripts/explore_mission.py`, `scripts/goto_mission.py` — **миссии, которые должны работать поверх UE5 без изменений** (обеспечивается Task 6)

---

## Правила коммуникации с пользователем

- Русский, без emoji (если не запрошено).
- Короткие конкретные сообщения. Если gate — явно пиши «🛑 GATE — жду от тебя X».
- При вопросе пользователю формулируй **конкретные варианты**, не «что думаешь».
- После каждого коммита — 1-2 строки: что сделано, commit hash, tag. Не пересказывать что было видно в diff'е.
- Memory `feedback_real_results.md`: пользователь хочет **работающие скрипты с реальным выводом**, а не теоретические рассуждения.
- Memory `feedback_simulator_testing.md`: задача **не DONE** без проверки в симуляторе.

---

## Если новый агент попал сюда после длинного перерыва

1. `git status` — посмотреть незакоммиченное.
2. `git log --oneline -10` — последние действия.
3. Прочесть `PROGRESS.md` — конкретно какая задача в `[~]` (in progress).
4. Если видно что статус в этом файле устарел (`HEAD commit` не совпадает с фактическим `git log -1`) — обновить этот файл в первую очередь.
5. Спросить пользователя, продолжаем ли UE-миграцию или есть приоритетный переключатель.

---

## Архив — предыдущие ACTIVE_TASK

- `2026-04-19`: [turn-escape в узких пространствах + RTH collision fix] — работа над iter7-11 `explore_mission.py` и `goto_mission.py`. Перекрыто UE-миграцией, изменения уже в `main` (коммиты `f68635a`, `1f8ff5d`, `1d6e996`, `e6cbc8d`).
- Прошлые ACTIVE_TASK целиком можно восстановить из git: `git show f68635a^:ACTIVE_TASK.md`.
