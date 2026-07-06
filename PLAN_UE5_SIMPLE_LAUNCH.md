# PLAN: UE5 «одна кнопка» на ArduPilot — простой запуск + explore-миссия со SLAM

> Создан: 05.07.26 (одобрен пользователем в сессии; сохранён по явной команде).
> Эталон UX — `C:\CORTEXIS\interceptor\launch.ps1`: один скрипт, который сам
> убивает старое, поднимает всё по порядку и не требует ручных шагов.
>
> **Решение пользователя 05.07.26: автопилот UE5-контура — ArduPilot, не PX4**
> («подобно как в interceptor; в будущем там будет компьютерное зрение»).
> План замещает PX4-формулировку Task 9/10 из `PLAN_UE5_MIGRATION.md`.

---

## 0. Цель — формулировка результата

Одна команда из Windows:

```powershell
powershell ue5\launch_explore.ps1
```

→ зачистка обеих сторон → UE5 `factory.umap` в `-game` (без редактора) →
**ArduCopter SITL** + MAVLink-мост + SLAM в WSL (**headless — ни одного
GUI-окна из WSL**) → **4-панельный viewer на Windows** (`ue5_viewer.py`,
паттерн `interceptor/ue5_camera_viewer.py`) → `explore_mission.py` сама
взлетает и исследует склад → карта растёт в viewer → по завершении: дрон сел,
disarm, всё погашено, на диске
`maps/explored_*/map.{pgm,yaml}` и `recordings/explore_ue5_*.mp4`.

Ноль терминалов, ноль tmux-команд руками; повторный запуск поверх живого
стека корректно передёргивает.

---

## 1. Почему ArduPilot — и что уже проверено фактами (05.07.26)

Мотивация: единая база с interceptor (ArduPilot + MAVLink + ROS 2) — будущий
CV-конвейер (YOLO/ByteTrack/VIO) переносится оттуда как есть; минус целый слой
PX4-специфики (MicroXRCEAgent + px4_msgs versioned-контракт — источник двух
самых болезненных задач миграции, 8.5 и 8.6).

Проверено локально:

| Факт | Где |
|---|---|
| Cosys-AirSim 5.2-v3.3 поддерживает ArduCopter | `ue5/Cosys-AirSim/AirLib/include/vehicles/multirotor/firmwares/arducopter/ArduCopterApi.hpp`, `MultiRotorParamsFactory`, `AirSimSettings` |
| ArduCopter SITL уже собран в этой WSL | `~/ardupilot/build/sitl/bin/arducopter` (сборка interceptor, 21.04) |
| Модель AirSim в ArduPilot есть | `~/ardupilot/libraries/SITL/SIM_AirSim.cpp`, фрейм `airsim-copter` в `vehicleinfo.py` |
| PX4-зависимость миссий изолирована | один базовый класс `scripts/offboard_takeoff_via_twist_mux.py`: pub `/fmu/in/{vehicle_command,offboard_control_mode,trajectory_setpoint}`, sub `/fmu/out/{vehicle_status_v2,vehicle_local_position_v1,vehicle_odometry}` |
| Готовый образец моста | `Drone_Interceptor/src/control/mavlink_bridge/` (pymavlink: heartbeat GCS, GUIDED/LOITER, `SET_POSITION_TARGET_LOCAL_NED`, watchdog 200 мс → hover); хелперы `_mavlink.py`, `_mode.py` переиспользуемы |
| Паттерн запуска SITL | `Drone_Interceptor/scripts/run_sim.sh`: headless raw binary (без xterm — WSLg), MAVProxy tcp:5760→udp:14550, preflight-guard'ы, workdir для eeprom |

---

## 2. Что сохраняется / что списывается

**Сохраняется без изменений** (автопилот-независимое):
- сенсорный контракт UE5→ROS: airsim_node + `ue5_frame_adapter.py` + статик-TF (Task 5–6);
- SLAM-конвейер: `pc2_to_scan` → `scan_level_filter` → `scan_altitude_gate` → slam_toolbox (Task 8);
- odom/TF источник — airsim_node (как сейчас);
- алгоритмическое ядро миссий: фронтиры Yamauchi, A*, scoring, RTH, ArUco precision-land, сохранение карты;
- `ue5_launch_game.sh`, `ue5_present.sh`-каркас (без viewer-части), `ue5_run_explore.sh`-оркестрация.

**Меняется (решение пользователя 05.07.26, вторая итерация):** визуализация
переезжает из WSL на Windows. Сейчас в UE5-контуре не RViz, а
`scripts/presentation_viewer.py` — 5-панельный OpenCV-viewer, но он бежит
внутри WSL (rclpy) с окном через WSLg и записью через ffmpeg (каскад SIGINT
ради moov atom). В UE5-контуре он заменяется Windows-нативным `ue5_viewer.py`
+ лёгким пушером из WSL (задача S6); в Gazebo-стеке `presentation_viewer.py`
остаётся как был. Запись mp4 переезжает внутрь Windows-viewer
(`cv2.VideoWriter`) — ffmpeg-обвязка больше не нужна.

**Списывается из UE5-контура** (остаётся только для Gazebo/main):
- PX4 SITL (`ue5_px4_sitl.sh`, tmux `ue5_px4`), MicroXRCEAgent v2.4.3, px4_msgs-зависимость;
- Task 4 / 8.5 / 8.6 помечаются legacy в `PROGRESS.md` (исторически выполнены, в новом контуре не используются);
- cross-project guard «refuse if arducopter running» — инвертируется (теперь arducopter наш).

---

## 3. Текущий блокер E2E (статус 05.07.26, PX4-прогон v6 — переносится в S5)

Прогон v6 (13:11–13:14, `/tmp/ue5_run_explore_20260705_131106.log`) прошёл
конвейер до `mission complete: drone disarmed`, rc=0, карта сохранена
(`maps/explored_20260705_131340/`). Но исследование выродилось:

- дрон не сдвинулся: `pos=(-0.04,0.05)` все 48 с;
- A* не дошёл ни до одного из 711 фронтиров (`open=0` после ~500–600 итераций —
  свободная компонента вокруг старта ~1 м², запечатана);
- карта 15.4×3.1 м (один проход) вместо склада.

Гипотезы: инфляция 0.5 м запечатывает узкий проход; остаточное кольцо у спавна
(щель между порогом `scan_altitude_gate` 0.6 м и набором высоты; self-hits
лидара — ради этого правился `UnrealLidarSensor.cpp`, итог не провалидирован);
рассинхрон поз UE↔ROS (probe сессии 05.07 не завершился).

⚠️ Последний запуск UE с пересобранным плагином не поднял API за 180 с
(«AirSim API not ready in 180s») — проверяется первым шагом S3.

Проблема автопилот-независимая (SLAM/инфляция/карта) — чинится в S5 уже на
ArduPilot-стеке.

---

## 4. Задачи

### S1. Зафиксировать WIP — коммит текущего состояния (~30–45 мин)

Ревизия и коммит diff +503/−150 (`ue5_present.sh`, `ue5_run_explore.sh`,
`ue5_run_goto.sh`, `ue5_slam.launch.py`, `ue5_launch_game.sh`,
`UnrealLidarSensor.cpp`, …) + untracked (`scan_altitude_gate.py`,
`ue5_known_map_view.py`, `scripts/_run_explore_fastdds.sh`). Коммит
`ue5: task09 wip — one-button scripts + scan_altitude_gate (PX4-era freeze)`,
обновить `ACTIVE_TASK.md`.

**Gate:** `git status` чистый (кроме obsidian-шума); вся PX4-эпоха
зафиксирована в истории до хирургии.

### S2. `ue5/scripts/ue5_kill_all.sh` — полная симметричная зачистка (~30 мин)

Windows: `UnrealEditor`, `Blocks*`, `CrashReportClient*`, `UnrealTraceServer`.
WSL: tmux `ue5_*`, наш `arducopter` (по workdir/портам, НЕ интерцепторовский),
`mavproxy`, мост, `airsim_node`, `ue5_frame_adapter`, `scan_altitude_gate`,
`pc2_to_scan`, `slam_toolbox`, `rviz2`, `presentation_viewer`, `ffmpeg`,
`explore/goto_mission`, `static_transform_publisher`.

Осторожно: не убить сам себя (05.07 `pkill -f slam` убил собственный bash) и
не задеть Drone_Interceptor — паттерны по нашим именам/workdir, не по «ros».

**Gate:** после намеренно брошенной грязной сессии одна команда → `ps` /
`Get-Process` чистые с обеих сторон.

### S3. ArduCopter SITL ↔ UE5/AirSim link (~1.5–2.5 ч)

1. Чистый старт UE после ребилда плагина; если API 41451 не встаёт — откат
   правки `UnrealLidarSensor.cpp` + пересборка (20 с), зафиксировать вердикт.
2. `settings.json`: `PX4Multirotor` → `ArduCopter` + UDP-пара сенсоры/моторы
   (деф. 9002/9003; сдвиг при instance≠0 — синхронизировать с ArduPilot).
   Сенсоры (32ch LiDAR, 2 камеры) без изменений. Обе копии (`ue5/Blocks/` и
   `Documents/AirSim/`) синхронно.
3. `ue5/scripts/ue5_arducopter_sitl.sh`: headless raw binary по образу
   interceptor'овского `run_sim.sh`, **отдельный instance** (`-I 1` → tcp:5770),
   MAVProxy → udp:14560 (интерцепторовский 14550 не занимаем), workdir
   `ue5/logs/sitl_session/`. Preflight: refuse если наши порты заняты или бежит
   Gazebo `open_field.sdf`.
4. Параметры: старт с GPS-симуляцией (как interceptor default); no-GPS/VIO —
   вместе с CV-фазой, не сейчас.

**Gate:** GUIDED arm + takeoff по MAVLink → дрон в UE взлетает и держит hover;
`/drone/perception/lidar/raw/points` и обе камеры ≥ 9 Hz; TF цел.

### S4. Командный слой миссий — `guided_takeoff.py` (~2–3 ч)

Новый базовый класс (pymavlink), тот же публичный интерфейс, что у
`OffboardTakeoff`: heartbeat GCS 1 Гц, GUIDED, arm, takeoff, velocity-setpoint
`SET_POSITION_TARGET_LOCAL_NED` 20 Гц, watchdog → zero-vel hover, LAND,
disarm; телеметрия из `LOCAL_POSITION_NED` / `HEARTBEAT` вместо `/fmu/out/*`.
Заимствовать `_mavlink.py` / `_mode.py` из interceptor. Миссии выбирают базу
флагом/env — PX4-путь остаётся рабочим для Gazebo/main **временно**, до
архивации Gazebo-стека (см. §6). Odom/TF для SLAM — от airsim_node, без правок.

**Gate:** `explore_mission.py` на ArduPilot-базе в UE5: взлёт, первая
velocity-команда исполняется, watchdog-hover срабатывает при заморозке команд.

### S5. Добить E2E explore — «запечатанный старт» (~2–4 ч, критический путь)

1. Вскрыть карту старта: probe (`probe_map.py`/`save_map.py`) сразу после
   набора высоты — кольцо? инфляция? мусор ниже gate-порога? self-hits?
2. Фиксы по одному, с прогоном после каждого: порог `scan_altitude_gate` от
   взлётной высоты (не константа 0.6); min-range фильтр лидара; цепочка
   `collision_range ≤ inflation_min ≤ safety_near` под ширину прохода factory;
   clear-around-start — крайний вариант.
3. Полный прогон `--record`.

**Gate (= Task 10):** дрон покидает стартовую зону, обходит ≥ 2 прохода, карта
в масштабе склада (не 15×3 м), `mission complete` rc=0, карта + mp4 на диске.
Это видео — материал для LinkedIn-демо.

### S6. `ue5_viewer.py` (Windows) + `viz_pusher.py` (WSL) — 4 панели, ноль GUI из WSL (~1.5–2.5 ч)

Паттерн interceptor (`frame_pusher.py` → `ue5_camera_viewer.py`), перенесённый
на наш стек:

- **WSL:** `ue5/nodes/viz_pusher.py` — rclpy-нода, подписки на уже существующие
  топики (`/drone/camera/{forward,down}/image_raw`, `/map`, поза из TF, цель и
  фаза миссии) → JPEG/JSON по TCP `127.0.0.1:9017` (mirrored networking уже
  двунаправленный). Единственным потребителем RPC у UE остаётся airsim_node —
  без второго дорогого `simGetImages` с Windows-стороны (~500 мс/кадр, Task 5).
- **Windows:** `ue5/scripts/ue5_viewer.py` — только `cv2` + `numpy`
  (`py -3`, без ROS), одно окно 2×2, 4 панели:
  1. Camera Forward; 2. Camera Down;
  3. SLAM Map (occupancy + траектория + текущая цель + фронтиры);
  4. Lidar bird's-eye + статус миссии (фаза, t, поза, #фронтиров, событие).
  Панель «Scene» не нужна — сцену показывает само нативное окно UE5.
- **Запись:** viewer пишет mp4 сам (`cv2.VideoWriter`) на Windows — ffmpeg и
  SIGINT-каскад ради moov atom уходят.
- **Обратный канал** (клик по карте → `/clicked_point`) закладывается в пушер
  сразу — понадобится для goto (Task 11), в explore не используется.

**Gate:** при летящей миссии на Windows одно окно 2×2, все 4 панели живые
(камеры ≥ 5 Гц, карта обновляется, статус меняется), mp4 пишется и играется;
из WSL не открыто ни одного окна.

### S7. `ue5/launch_explore.ps1` — одна Windows-команда (~1–1.5 ч)

По образу `interceptor/launch.ps1`:

```
1. bash ue5_kill_all.sh                       # зачистка обеих сторон
2. bash ue5_launch_game.sh                    # UE5 -game, ждёт 41451
3. start py -3 ue5\scripts\ue5_viewer.py --record ...   # viewer на Windows, ждёт TCP-пушер
4. wsl ... ue5_run_explore.sh                 # SITL+мост+SLAM+pusher+миссия (headless)
5. по rc: статус + пути к карте/видео; kill_all в любом исходе
```

`--record` по умолчанию (memory `feedback_always_record`), теперь это флаг
viewer'а на Windows-стороне.

**Gate:** из свежего PowerShell одна команда → через ~2–3 мин дрон летит;
после завершения — ноль процессов, mp4 и карта на месте; повторный запуск
поверх живого стека корректен.

### S8. Документация и закрытие (~45 мин)

- Decision record `docs/knowledge/Decisions/2026-07 ArduPilot вместо PX4 в UE5-контуре.md`
  (частично пересматривает решения 2026-04 по Cosys/PX4);
- `ACTIVE_TASK.md`, `ue5/PROGRESS.md` (Task 9/10 переформулированы под
  ArduPilot; Task 4/8.5/8.6 → legacy), README «UE5: быстрый старт»;
- memory: `project_ue5_px4_bridge` → legacy-пометка, новая запись про
  ArduPilot-контур; `project_cross_project_isolation` — новые порты;
- коммиты + теги `ue5-task09-done`, `ue5-task10-done`.

---

## 5. Порядок и оценка

```
S1 (коммит WIP) → S2 (kill_all) → S3 (ArduPilot link) → S4 (командный слой)
→ S5 (E2E fix — критический путь) → S6 (Windows-viewer) → S7 (launch.ps1)
→ S8 (docs)
```

Итого **~10–14 ч** (к исходным 5–7 ч: +3–5 ч свап автопилота, +1.5–2.5 ч
Windows-viewer; окупается упрощением стека, отвязкой GUI от WSL и общей базой
с interceptor под CV).

S5 раньше S6/S7 сознательно: одна кнопка и красивый viewer вокруг миссии,
которая никуда не летит, — пустышка. Отладка S3–S5 идёт headless по
probe-скриптам и логам — новый viewer ей не нужен, WSLg в контуре вообще
перестаёт участвовать.

---

## 6. Судьба Gazebo-стека

Правило «Gazebo не трогать» родилось в апреле, когда UE5 был экспериментом:
Gazebo был единственным работающим E2E (explore/goto/RTH/ArUco) и источником
всех демо; Task 12 предполагал benchmark и решение о merge.

С решением «уходим в UE5 + ArduPilot» роль Gazebo сужается до **страховки на
переходный период**:

- **до прохождения S5-gate** — Gazebo+PX4 остаётся замороженным (он на `main`,
  пивот на ветке; заморозка бесплатна, удаление ни одну задачу не ускоряет).
  Это единственное живое доказательство работоспособности миссионного ядра;
- **после S5-gate** — решение пользователя об архивации: тег
  `gazebo-px4-final`, после чего можно освободить WSL (PX4-Autopilot,
  MicroXRCEAgent — несколько GB), удалить PX4-базу из миссий (флаг из S4 —
  временный) и снять правило «не трогать» вместе с memory
  `feedback_verify_both_pipelines`;
- если когда-нибудь понадобится headless-регрессия миссий без GPU/Windows —
  правильный путь будет **Gazebo + ArduPilot** (как у interceptor), а не
  воскрешение PX4-варианта.

Task 12 (benchmark UE5 vs Gazebo) в старой формулировке теряет смысл —
заменяется этим пунктом (решение об архивации после S5).

---

## 7. Риски

| Риск | Митигация |
|---|---|
| Тайминг/лаг AirSim↔ArduPilot (свои quirks вместо PX4 lockstep) | Опыт interceptor в этой же WSL; та же пара UDP-портов, что у ardupilot_gazebo; gate S3 ловит рано |
| Ребилд плагина 05.07 сломал старт UE (API-таймаут 180 с) | S3.1 первым шагом; откат `UnrealLidarSensor.cpp` — 1 коммит + пересборка 20 с |
| Конфликт портов с interceptor (9002/9003, 14550) | Наш instance `-I 1` (tcp:5770, mavlink 14560); preflight-guard по портам; одновременно два стенда не летают (как и при PX4) |
| «Запечатанный старт» глубже параметров (рассинхрон поз UE↔ROS) | Probe из сессии 05.07 доводится до вердикта в S5.1 до кручения параметров |
| pkill-паттерны заденут interceptor или сам скрипт | S2: паттерны по workdir/именам наших процессов; ревью перед коммитом |
| TCP-пушер (камеры+карта ~1–2 МБ/с) отстаёт или рвётся | Тривиально для localhost mirrored; JPEG q≈80, карта ≤ 2 Гц; при затыке — понижение fps панелей, миссию не трогает; reconnect-петля в viewer |

---

## 8. Вне скоупа

- Task 11 (E2E goto + `ue5_known_map_view.py`) — следующим планом, уже на
  ArduPilot-базе;
- CV-фаза (YOLO/VIO/no-GPS) — после explore-gate, переносом из interceptor;
- починка Gazebo DDS-регрессии (`scripts/_run_explore_fastdds.sh`,
  `project_gazebo_dds_regression`) — теряет актуальность при архивации §6;
- Task 13 (handover) — после.

---

## 9. Путь на железо: Orange Pi 5 (вопрос пользователя 06.07.26)

Ответ: да — **бортовая** часть стека переносится; переносится не «всё», а
ровно та половина, которая и должна жить на борту. Разделение:

| Компонент (сим-стенд) | На реальном дроне |
|---|---|
| UE5 + Cosys-AirSim (физика/сенсоры) | Не переносится — это тренажёр. Его место занимают реальные сенсоры |
| ArduCopter SITL (WSL) | **Полётный контроллер** (Pixhawk-класс) с тем же ArduPilot — НЕ на Orange Pi |
| `guided_takeoff.py` / MAVLink-мост (S4) | Orange Pi 5, без изменений логики: endpoint `udp:14560` → serial `/dev/ttyS*` к FC |
| ROS 2 Humble + slam_toolbox + `pc2_to_scan` + gate | Orange Pi 5 (Ubuntu 22.04 ARM64 + ROS 2 Humble — штатно). 2D SLAM для RK3588S лёгкий |
| `explore_mission.py` (фронтиры, A*) | Orange Pi 5, чистый rclpy — как есть |
| AirSim-лидар 32ch | Реальный лидар: 2D (LD19/RPLidar — дёшево) конвейер тот же; 3D (Livox Mid-360) — `pc2_to_scan` уже есть |
| `viz_pusher.py` → `ue5_viewer.py` (S6) | Та же пара: пушер на борту, viewer на ноутбуке, TCP через WiFi — архитектура S6 уже сетевая |
| CV-фаза (YOLO из interceptor) | NPU RK3588S (6 TOPS, RKNN): YOLOv8n/s int8 — десятки FPS |

Почему пивоты 05.07 этому помогают: (1) ArduPilot+MAVLink — мост одинаково
говорит с SITL и с реальным FC (PX4+uXRCE-DDS потребовал бы агента и
px4_msgs-контракт на борту); (2) split viewer/pusher по TCP — готовая
наземная станция, меняется только IP.

Узкие места для честности: FAST-LIO2 (3D SLAM из Phase-1 планов) на RK3588S —
впритык, наш текущий 2D-контур — без проблем; indoor без GPS потребует
optical flow / VIO — у interceptor уже есть EKF3+optflow no-GPS конфиг
(`config/ardu_noGPS_optflow.parm`), переиспользуем; Jetson Orin NX из
`CONTEXT.md` §11 остаётся вариантом, Orange Pi 5 — бюджетная альтернатива,
решение — на Phase 1, на задачи S1–S8 не влияет.
