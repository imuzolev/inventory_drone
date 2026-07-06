# UE5 → ArduPilot: статус паузы (06.07.26 17:51)

> Файл-продолжение для следующей сессии (запрошен пользователем при паузе).
> Контекст: `PLAN_UE5_SIMPLE_LAUNCH.md` (задачи S1–S8), `ACTIVE_TASK.md`.

---

## Сводка одной строкой

**S1, S2 — DONE (закоммичены). S3 — gate ПРОЙДЕН по полёту** (ARM за 1 с,
takeoff 2.33 м за 4.8 с, hover 15 с, дрейф 0.45 м < 1.0) — **ArduCopter реально
летает в UE5/factory**; осталась только проверка частот сенсоров через ROS
(lidar/камеры ≥ 9 Гц) — она была прервана паузой. S4 — код написан, не гонялся
с миссией. S6 — обе заготовки написаны и компилируются. S5/S7/S8 — не начаты.

---

## Прогресс по задачам плана

| Задача | Статус | Детали |
|---|---|---|
| S1 коммит WIP | ✅ DONE | `d80e2f4` + pointer `74da938` |
| S2 ue5_kill_all.sh | ✅ DONE | `e54d7e9`, gate пройден (грязная сессия → чисто) |
| S3 ArduCopter ↔ UE5 | 🟡 ~90% | Полётный gate PASS; остался ROS-замер частот сенсоров при живом стеке |
| S4 guided_takeoff | 🟡 код готов | `scripts/guided_takeoff_mavlink.py` + switch в `explore_mission.py`; py_compile OK; с миссией не гонялся |
| S5 E2E explore | ⬜ | самопопадания лидара уже вылечены патчем (см. ниже) — шансы хорошие |
| S6 viewer+pusher | 🟡 код готов | `ue5/nodes/viz_pusher.py`, `ue5/scripts/ue5_viewer.py`; py_compile OK; вживую не гонялись |
| S7 launch_explore.ps1 | ⬜ | |
| S8 документация | ⬜ | |

---

## Ключевые находки сессии 06.07 (без них стенд не взлетает!)

1. **Порядок запуска = анти-отравление UDP.** Если UE шлёт сенсорные пакеты
   на несуществующий приёмник 9013 → ICMP unreachable → сокет AirSim ловит
   WSAECONNRESET (10054) и его recv ломается НАВСЕГДА (сокет не пересоздаётся).
   **Правило: SITL стартует ДО UE** (он биндит 9013 до блокировки на accept).
   Следствие: **рестарт SITL под живым UE = мёртвый линк → рестартовать UE
   после**. Зашито в `ue5_present.sh` (start_sitl перед check_ue).
2. **Пустая lidar-секция FDM-JSON фатальна для ArduPilot.** При
   `ExternalController: false` AirSim всё равно писал `"lidar":{"point_cloud":[]}`,
   а парсер SIM_AirSim на пустом массиве отбрасывает ВЕСЬ сенсорный пакет
   (сим не тикает). **Vendored-патч #3** в `ArduCopterApi.hpp` (обе копии:
   `ue5/Blocks/Plugins/AirSim/Source/AirLib/...` и `ue5/Cosys-AirSim/AirLib/...`):
   секция пишется только при наличии external-лидара. **Плагин пересобран**
   (Build.bat BlocksEditor, 15 с). В `settings.json` у Lidar1 —
   `"ExternalController": false` (наш 32ch идёт в ROS через RPC, в FDM не нужен).
3. **`--synthetic-clock` (-S) замораживает планировщик ArduPilot** с моделью
   airsim: сенсоры идут (FPS тикает), но MAVLink молчит (0 байт на serial0).
   Убран из `ue5_arducopter_sitl.sh` (interceptor так же гоняет JSON-модель без -S).
4. **Prearm-параметры** (`ue5/config/ardu_ue5.parm`, грузится через --defaults):
   `SCHED_LOOP_RATE 200` (цикл привязан к темпу пакетов AirSim ~222-333 Гц —
   дефолтные 400 дают вечный "Main loop slow"); `SIM_GPS_HZ 10` (при 5 Гц
   джиттер пробивает health-порог AP_GPS 245 мс → вечный "GPS 1: not healthy").
5. **pymavlink gotcha:** `recv_match(type="X")` ВЫБРАСЫВАЕТ сообщения других
   типов → параллельные выборки теряют heartbeat. Правильный паттерн — один
   читающий цикл с диспетчеризацией (уже в `ue5_s3_gate.py` и `guided_takeoff_mavlink.py`).
6. **Порты instance 1:** `-I1` сдвигает ВСЁ на +10: MAVLink tcp **5770**
   (не 5760 interceptor'а), SIM-порты **9012/9013** (в settings.json:
   `ControlPort: 9012`, `UdpPort: 9013`). Одновременно с interceptor не летаем
   (guard'ы), но порты не пересекаются.
7. **Vehicle переименован PX4 → Copter** (settings.json + SubWindows).
   `ue5_frame_adapter.py`: `VEHICLE = env UE5_VEHICLE_NAME, default "Copter"`.
8. **AirSim API для ArduCopter:** `getMultirotorState().kinematics_estimated`
   пустой (нули) — использовать `simGetVehiclePose()` / `simGetGroundTruthKinematics()`.
9. **Guard'ы инвертированы** (`ue5_slam.sh`, `ue5_bringup.sh`): отказ только на
   ЧУЖОЙ arducopter (pid ≠ наш pidfile `ue5/logs/sitl_session/arducopter.pid`).
10. **Патч самопопаданий лидара работает** (закоммичен в S1): probe показал
    0 точек в кольце 0.05–0.94 м (было 511/720 лучей в раму), ближайшая
    точка 1.35 м. Главная гипотеза «запечатанного старта» S5 снята патчем.

## Незакрытый баг (исправлен в скрипте, НЕ провалидирован перезапуском)

- **pidfile содержал pid `tee`, а не arducopter** (`$!` пайплайна). Исправлено
  в `ue5_arducopter_sitl.sh` (process substitution `> >(tee ...)`), но
  запуска после фикса не было. Из-за этого guard ue5_slam.sh на паузе
  отказал («чужой ArduCopter pid 5064»). При следующем чистом запуске
  должно работать; руками ничего править не надо.

## Открытые вопросы (для S5)

- **EKF-высота vs физика:** MAVLink `relative_alt` 2.5–2.9 м при физической
  высоте ~1.1 м над спавном (сим-баро дрейф? нужна проверка на длинном полёте).
  Влияет на `scan_altitude_gate` (порог 0.6 м по TF) и точность миссии.
  Разобрать при первом E2E-прогоне: сравнить TF-высоту (от airsim odom),
  LOCAL_POSITION_NED и simGetVehiclePose.
- Częстоты сенсоров через ROS при живом ArduCopter-стеке — не измерены
  (это последний пункт gate S3).

---

## Состояние стенда на момент паузы

Все процессы погашены (`ue5_kill_all.sh`): UE, SITL, tmux, ноды. eeprom
SITL-сессии лежит в `ue5/logs/sitl_session/` (пересоздаётся при wipe).

## Как перезапустить стенд (строгий порядок!)

```bash
# 0. Зачистка (обе стороны)
bash ue5/scripts/ue5_kill_all.sh

# 1. SITL ПЕРВЫМ (биндит 9013 до UE — анти-отравление)
wsl -d Ubuntu-22.04 -u imuzolev -- bash -c \
  "tmux new-session -d -s ue5_sitl 'bash /mnt/c/CORTEXIS/Drone_new_method/ue5/scripts/ue5_arducopter_sitl.sh'"

# 2. UE (ждёт API 41451; loop launcher'а на этой машине медленный — до ~5-8 мин)
bash ue5/scripts/ue5_launch_game.sh factory

# 3. Gate S3 (подключение разблокирует SITL; prearm/EKF ~45-60 c при холодном старте)
wsl -d Ubuntu-22.04 -u imuzolev -- bash -c \
  "python3 /mnt/c/CORTEXIS/Drone_new_method/ue5/scripts/ue5_s3_gate.py --alt 2.5 --hover-sec 15"

# (или всё сразу через present: bash ue5/scripts/ue5_present.sh — он сам
#  соблюдает порядок SITL→UE→SLAM→viewer)
```

## Следующие шаги (ровно отсюда продолжать)

1. **Добить gate S3:** чистый перезапуск по порядку выше (заодно валидирует
   pidfile-фикс) → поднять SLAM-стек (`tmux ue5_slam` c `ue5_slam.sh`) →
   замерить `/drone/perception/lidar/raw/points` и обе камеры (rclpy-probe,
   НЕ `ros2 topic hz` — daemon виснет на WSL2) → ≥9 Гц = S3 DONE.
2. **Коммит S3+S4** (всё уже в этом wip-коммите — переоформить теги/ACTIVE_TASK
   после прохождения полного gate).
3. **S4 gate:** `bash ue5/scripts/ue5_run_explore.sh` (env уже выставляет
   `DRONE_AUTOPILOT=ardupilot`) — взлёт миссии + первая velocity-команда.
4. **S5:** первый полный E2E; при «запечатанном старте» — probe карты
   (`probe_map.py`) сразу после набора высоты; кандидаты фиксов в плане §S5.
   Помнить про вопрос EKF-высоты (выше).
5. **S6:** воткнуть `viz_pusher.py` в `ue5_slam.launch.py` (или отдельным
   процессом в present.sh), viewer на Windows: `py -3 ue5/scripts/ue5_viewer.py`;
   выпилить presentation_viewer.py из UE5-пути (present.sh, run_explore teardown).
6. **S7/S8** по плану.

## Карта изменений этой сессии (все в wip-коммите)

- `ue5/Blocks/settings.json` — ArduCopter (vehicle "Copter", порты 9012/9013,
  ExternalController:false); `settings.arducopter.json` (источник),
  `settings.px4.json` (бэкап PX4-эпохи); синхронизировано в Documents/AirSim.
- `ue5/scripts/ue5_arducopter_sitl.sh` — NEW (headless, -I1, pidfile, preflight).
- `ue5/scripts/ue5_s3_gate.py` — NEW (MAVLink gate, single-reader).
- `ue5/config/ardu_ue5.parm` — NEW (SCHED_LOOP_RATE, SIM_GPS_HZ).
- `ue5/scripts/ue5_present.sh` — PX4/XRCE-блок → SITL-блок, порядок SITL→UE,
  env DRONE_AUTOPILOT/UE5_MAVLINK_URL, cleanup под SITL.
- `ue5/scripts/ue5_run_explore.sh` — env DRONE_AUTOPILOT=ardupilot.
- `ue5/scripts/ue5_slam.sh`, `ue5_bringup.sh` — guard на чужой arducopter.
- `ue5/nodes/ue5_frame_adapter.py` — VEHICLE из env (default Copter).
- `scripts/guided_takeoff_mavlink.py` — NEW (MAVLink-база миссий).
- `scripts/explore_mission.py` — условный импорт базы по DRONE_AUTOPILOT.
- `ue5/Blocks/Plugins/AirSim/.../ArduCopterApi.hpp` — vendored-патч #3
  (+ зеркало в ue5/Cosys-AirSim, gitignored). Плагин пересобран.
- `ue5/nodes/viz_pusher.py`, `ue5/scripts/ue5_viewer.py` — NEW (S6, не гонялись).
