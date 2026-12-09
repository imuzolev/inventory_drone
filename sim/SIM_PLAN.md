# SIM_PLAN.md — План разработки 3D-симуляции (`inventory_drone`)

**Дата фиксации:** `09.12.2026`  
**Статус:** Этапы S1 (`14/16 = 88%`), S2 (`16/16 = 100%`, GPS-denied, 7/7 PASS) и S3 (двухсторонний коридор L + R: 4 яруса с разворотами 180°, одновременное сканирование левой и правой камерами `96/96 QR = 100%`, `48/48` пар `OK` в `.xlsx`, посадка на ArUco `0.036 м`, 12/12 PASS) полностью выполнены и подтверждены (`09.12.2026`)  
**Инженерные правила:** [`../AGENTS.md`](../AGENTS.md)

---

## 1. Цель и ключевые принципы

Создать реалистичную 3D-симуляцию на базе реального **ArduCopter SITL + Gazebo Harmonic (WSL Ubuntu 22.04)** со складскими стеллажами, калибровочным стендом и настоящими этикетками из `real/print/sheets.yaml` (`shelf.pdf` / `ladder.pdf`) для отработки **реальных модулей борта**:
- [`real/flight/ardupilot/fpv_handoff.py`](../real/flight/ardupilot/fpv_handoff.py) (`--do shelf`, `CH5`/`CH6`/`CH7`, `--go-ch 0`, `/dev/shm/inventory-barcode-pause`);
- [`real/onboard/barcode_reader.py`](../real/onboard/barcode_reader.py) (`zxing-cpp`, CSV, кадры-доказательства, `PauseMarker`);
- [`real/flight/ardupilot/fpv_report.py`](../real/flight/ardupilot/fpv_report.py) и [`real/report/make_report.py`](../real/report/make_report.py) (`--flight-log`).

**Ограничения:**
- Всё симуляционное окружение изолировано в `sim/`.
- Правки в `real/` — строго минимальные, точечные, без поломки работы реального железа (OP5B + SoloGood F405) и 186+ существующих автотестов.
- Посторонние untracked-файлы (`real/COMMERCIAL_PROPOSAL*`, PDF, `scripts/`) не трогать.
- Поддержка как GUI (WSLg `DISPLAY=:0`), так и воспроизводимого `--headless` (`gz sim -s -r`).

---

## 2. Целевая структура `sim/`

```text
sim/
├── SIM_PLAN.md                        # этот план (актуализируется по шагам)
├── README.md                          # инструкция запуска GUI / --headless и сценариев
├── assets/
│   └── generate_textures.py           # рендер shelf.pdf & ladder.pdf (через real/print) + плитка пола
├── configs/
│   ├── sitl_s1_base.parm              # параметры SITL, близкие к copter-gold.param
│   ├── sitl_s2_sensors.parm           # доп. параметры S2: GPS1_TYPE=0, FLOW_TYPE=5, RNGFND1/2=10, PRX1_TYPE=4, EKF3
│   ├── barcode_reader_sim_dv20.yaml   # профиль читалки под DV20 (1920×1080, rotate 180°/0°, cam_lag_s)
│   └── barcode_reader_sim_decxin.yaml # опциональный профиль DECXIN
├── models/
│   ├── iris_inventory/                # модель дрона (iris_with_ardupilot + DV20/DECXIN + MTF-01 + TF-Luna)
│   ├── warehouse_rack/                # стеллажи (колонка 1 на 0.5/1.0/1.5/2.0 м + соседние колонки) с физ. точными этикетками
│   └── calibration_stand/             # стенд с ladder.pdf (Э0.4)
├── worlds/
│   └── warehouse_inventory.sdf        # автономный складской мир (без внешних зависимостей Fuel)
├── bridges/
│   ├── gz_cam_bridge.py               # gz.transport13 (gz.msgs.Image) -> локальный TCP-поток сырых BGR-кадров
│   ├── gz_sensors_bridge.py           # (S2) Gazebo down-lidar + odometry/down-cam + front-lidar -> MAVLink OPTICAL_FLOW & DISTANCE_SENSOR
│   └── virtual_rc.py                  # виртуальный пульт ELRS -> SITL UDP --rc-in-port (сценарий + интерактивный CLI)
├── scenarios/
│   ├── run_s1_shelf.py                # автопрогон S1: взлёт -> ALT_HOLD -> CH6 вверх -> --do shelf + читалка -> отчёты
│   └── run_s2_gps_denied.py           # автопрогон S2: GPS-denied MTF-01 + TF-Luna 1.5 м + ветер + защита < 1.0 м
├── launch_sim.sh                      # единый лаунчер WSL (GUI и --headless)
└── out/                               # логи и отчёты прогонов (в .gitignore)
```

---

## 3. Этап S1 — Базовый сквозной контур реального борта

- [x] **S1.0:** Зафиксировать план в `sim/SIM_PLAN.md` и добавить `sim/out/` в `.gitignore`.
- [x] **S1.1:** Написать `sim/assets/generate_textures.py` (вызывает `real/print/make_sheets.py` / `sheets.yaml`, рендерит все страницы `shelf.pdf` и `ladder.pdf` через `pypdfium2` в PNG высокого разрешения ~12 px/мм с сохранением точных размеров в метрах, генерирует `floor_tiles.png`, копирует `expected_codes.csv`).
- [x] **S1.2:** Собрать модели и мир Gazebo Harmonic:
  - `sim/models/iris_inventory/` (на базе `iris_with_ardupilot`, фронтальная камера DV20 `1920×1080`, `HFOV=52°`, крепления под сенсоры S2, `OdometryPublisher`);
  - `sim/models/warehouse_rack/` (колонка 1 с 4 ярусами `0.5 / 1.0 / 1.5 / 2.0 м`, 2 позиции на ярус = 16 реальных кодов QR 120 мм + Code128 1.5 мм в физическом масштабе 1:1; + соседние колонки в проходе);
  - `sim/models/calibration_stand/` (стенд с `ladder.pdf`);
  - `sim/worlds/warehouse_inventory.sdf` (автономный склад: контрастная плитка пола, ровное освещение без бликов на этикетках, стены/потолок 5 м, опциональный плагин ветра).
- [x] **S1.3:** Точечно добавить `--source stream --input tcp://host:port` в `real/onboard/frame_source.py` и `real/onboard/barcode_reader.py` (чистый stdlib + numpy, политика *latest-frame*, без импортов Gazebo в `real/`) + unit-тесты; написать `sim/bridges/gz_cam_bridge.py` (`gz.transport13` / `gz.msgs10` → TCP-поток сырых BGR-кадров с опциями `rotate`, `cam_lag_s`, превью).
- [x] **S1.4:** Создать `sim/configs/sitl_s1_base.parm` (на базе `gazebo-iris.parm` + параметры реального борта: `RC_OVERRIDE_TIME=0.2`, `RC_OPTIONS=32`, `FLTMODE_CH=7`, `FLTMODE1..6`, `RC5_OPTION=153`, `RC6_OPTION=0`, `RC8_OPTION=0`, `THR_DZ=100`, `PILOT_SPEED_UP/DN`), `sim/configs/barcode_reader_sim_dv20.yaml`, `sim/bridges/virtual_rc.py` (UDP `--rc-in-port 5501`, сценарный и ручной режимы) и `sim/launch_sim.sh` (GUI и `--headless`).
- [x] **S1.5:** Написать `sim/scenarios/run_s1_shelf.py` и выполнить сквозной прогон в WSL (`--headless`):
  - реальный `fpv_handoff.py --do shelf --go-ch 0 --shelf-pause-file /dev/shm/inventory-barcode-pause`;
  - реальный `barcode_reader.py --source stream ... --pause-marker /dev/shm/inventory-barcode-pause`;
  - собрать `fpv_*.csv`, `scan_*.csv`, кадры-доказательства, прогнать `fpv_report.py` и `make_report.py --flight-log`;
  - **Критерий приёмки S1 выполнен (`09.12.2026`, `sim/out/s1_20261209_192706`):** распознано **14/16 (88%)** (QR 7/8 = 88%, Code128 7/8 = 88%; полки 1–3 по 100%, полка 4 — 50%), **0** срывов `echo`, **0** потерь `rc_ok`, `2907/2907` строк полного 4-канального перехвата (включая проверку шевеления стиков пилота), `5` срабатываний паузы по штрихкоду (`0.4 с`).
  - *Замечание:* в `sitl_s1_base.parm` после прогона уточнён трим горизонта `AHRS_TRIM_X 0.0022`, `AHRS_TRIM_Y 0.0020` (линейная интерполяция между `0.0000` и `0.0035/0.0032`). Также на модели `iris_inventory` уже смонтированы лидары/камера S2 (`mtf01_lidar`, `mtf01_flow_camera`, `tf_luna_front`, `OdometryPublisher`) — пункт **S2.1** по SDF-сенсорам фактически уже готов.

---

## 4. Этап S2 — Перспективный борт (MTF-01 + TF-Luna, GPS-denied и дистанция 1.5 м)

- [x] **S2.1:** Добавить в модель `iris_inventory` виртуальные датчики (уже встроены и проверены в `sim/models/iris_inventory/model.sdf`):
  - **MTF-01 вниз:** однолучевой `gpu_lidar` (`0.02–8.0 м`, `/iris_inventory/mtf01/scan`) + нижняя камера `64×64` (`/iris_inventory/mtf01/image`) + `OdometryPublisher` (`/iris_inventory/odometry`);
  - **TF-Luna вперёд:** однолучевой `gpu_lidar` (`0.2–8.0 м`, узкий луч вдоль `+X`, `/iris_inventory/tf_luna/scan`).
- [x] **S2.2:** Написать `sim/bridges/gz_sensors_bridge.py` (инжекция в SITL по MAVLink: `DISTANCE_SENSOR` `orient=25` и `OPTICAL_FLOW` для MTF-01, `DISTANCE_SENSOR` `orient=0` для TF-Luna; базовый режим по odometry+down-lidar и опциональный `--visual-flow` по нижней камере) и `sim/configs/sitl_s2_sensors.parm` (`GPS_TYPE=0`, `SIM_GPS_DISABLE=1`, `FLOW_TYPE=5`, `RNGFND1_TYPE=10`, `RNGFND1_ORIENT=25`, `RNGFND2_TYPE=10`, `RNGFND2_ORIENT=0`, `PRX1_TYPE=4`, `EK3_SRC1_*`; в `warehouse_inventory.sdf` добавлен плагин `ApplyLinkWrench`).
- [x] **S2.3:** Точечно расширить реальный бортовой контур (`real/flight/ardupilot/fpv_handoff.py`, `fpv_report.py`, `real/report/make_report.py`) с сохранением 100% обратной совместимости:
  - приём `DISTANCE_SENSOR` (ориентация `0` — вперёд) и логирование `dist_front_m` в `fpv_*.csv`, сводку `fpv_report.py` и отчёт `make_report.py`;
  - опциональный допуск `LOITER` в `--do shelf` (`--take-mode loiter` / `alt_or_loiter`) для GPS-denied удержания точки на MTF-01;
  - опциональный контур удержания дистанции по TF-Luna (`--dist-target 1.5`, `--dist-min 1.0`, `--dist-gap-m`, `RC2_DZ` через `through_dz`, стоп набора и мягкий отход при сближении `< 1.0 м`, опциональный безопасный шаг `--shelf-shift-sec`/`--shelf-shift-us`);
  - полные unit- и closed-loop-тесты в `real/flight/tests/test_shelf_distance_and_loiter.py`.
- [x] **S2.4:** Написать `sim/scenarios/run_s2_gps_denied.py` и верифицировать в Gazebo + SITL (`--headless`), оформить `sim/README.md` и выполнить полную регрессию репозитория:
  - **Критерии приёмки S2 выполнены (`09.12.2026`, `sim/out/s2_20261209_195454`, `./sim/launch_sim.sh --s2 --headless`, exit 0 — 7/7 PASS):**
    - честный GPS-denied: `GPS_TYPE=0`, `gps_fix_max = 0`;
    - удержание точки в `LOITER` под порывом (`ApplyLinkWrench`): `dx = 0.20 м`, `dy = 0.18 м`, `tilt = 5.4°`;
    - контур TF-Luna и защита `< 1.0 м`: `1` срабатывание защиты (`184` строк в защите, `121` строк `< 1.0 м`), дистанция `min = 0.91 м` / медиана `1.43 м` / `max = 2.34 м` (`5863` строк);
    - проход `--do shelf` завершён (`0.31 → 2.01 → 0.46 м`, `8` пауз по штрихкоду суммарно `0.9 с`);
    - распознано **16/16 (100%)** кодов (QR `8/8`, Code128 `8/8`; все 4 полки по `100%`);
    - **0** срывов `echo`, **0** потерь `rc_ok`, **0** нарушений 4-осевого перехвата (`5863/5863` строк Pi);
  - написана документация `sim/README.md` и пройдена полная локальная верификация репозитория.

---

## 5. Этап S3 — Полный складской проход 3 секций «змейкой» (QR-only) + посадка ArUco + Excel (`.xlsx`)

- [x] **S3.1 (QR-only разметка 3 секций + ArUco-площадка):**
  - В `sim/assets/generate_textures.py` и `sim/assets/build_models.py` убраны все Code128 со стеллажа `warehouse_rack` и оформлены все **3 секции × 4 яруса × 2 паллетоместа = 24 паллетоместа (48 QR-кодов)**:
    - сетка 6 вертикальных линий `A..F` слева (`+Y`) направо (`-Y`) × 4 яруса `1..4` (`0.5 / 1.0 / 1.5 / 2.0 м`): `A1` — левая нижняя ячейка, `F4` — правая верхняя;
    - на каждом паллетоместе два QR-кода: **QR ячейки** (`^[A-Z]\d+$`, `105 мм`) на передней балке и **QR коробки** (`^[A-Z]$`, 24 уникальные буквы `A..X`, `120 мм`) прямо на коробке строго над ячейкой;
    - обновлены `sim/assets/labels_manifest.json`, `sim/assets/print_out/expected_codes.csv` и `sim/configs/barcode_reader_sim_dv20.yaml` (`formats: [QR]`, `value_pattern: '^[A-Z](?:\d+)?$'`);
    - добавлена физическая стартово-посадочная площадка `sim/models/aruco_pad/` (`DICT_4X4_50`, ID `0`, маркер `0.40×0.40 м` на белом поле `0.64×0.64 м`, строго в точке взлёта `(0.00, +1.60, 0.0)`).
- [x] **S3.2 (Привязка «ячейка ↔ коробка» и экспорт Excel `.xlsx`):**
  - Создан модуль [`real/report/excel_export.py`](../real/report/excel_export.py) и расширен [`real/report/make_report.py`](../real/report/make_report.py) (`--xlsx <path>`, `--mission-meta <json>`) с полной обратной совместимостью;
  - Привязка коробок к ячейкам выполняется по взаимному расположению `bbox_px` в кадре (с запасным временным/колоночным фоллбеком) и сверяется с эталоном (`OK` / `не найдено` / `несовпадение`);
  - Лист 1 `Инвентаризация` (24 паллетоместа, секция, ярус, план/факт высота, статус, кадры) + Лист 2 `Сводка` (общие итоги, разбивка по 3 секциям и 4 ярусам, метрики полёта, TF-Luna, GPS-denied и ошибка посадки ArUco).
- [x] **S3.3 (Многосекционный маршрут «змейкой» + визуальная посадка ArUco):**
  - Созданы [`real/flight/ardupilot/aruco_landing.py`](../real/flight/ardupilot/aruco_landing.py) (`ArucoDetector`, `ArucoLandingController`, `draw_aruco_overlay`) и [`real/flight/ardupilot/warehouse_mission.py`](../real/flight/ardupilot/warehouse_mission.py) (`SnakeShelfController`, подключаемый в `fpv_handoff.py` при `--shelf-sections > 1` или `--aruco-file` без изменения односекционного `ShelfController`);
  - В `sim/models/iris_inventory/model.sdf` добавлена нижняя камера `down_aruco_camera` (`800×450 @ 12 Гц`, `HFOV 86°`, `/iris_inventory/down_camera/image`) без изменения `mtf01_flow_camera`; создан `sim/bridges/gz_aruco_bridge.py`;
  - В `sim/bridges/gz_video_recorder.py` и `sim/bridges/live_viewer.py` слот 1 (`ONBOARD (DV20)`) оснащён live-выделением bbox и мгновенным распознаванием каждого QR-кода (`zxing-cpp`), слот 3 сетки 2×2 переведён на `DOWNWARD (ARUCO)` с оверлеем рамки/смещения ArUco; скорректированы `cam_third_person` и `cam_top` в `warehouse_inventory.sdf`; обновлены `sim/launch_sim.sh` (`--s3`) и `sim/watch_s2.ps1`.
- [x] **S3.4 (Сквозная верификация в WSL, `09.12.2026`, `sim/out/s3_20261209_212135`, `./sim/launch_sim.sh --s3 --headless --record-video`, exit 0 — 10/10 PASS):**
  - GPS-denied: `GPS_TYPE=0`, `gps_fix_max=0`;
  - Маршрут «змейкой» с возвратом в старт: взлёт с ArUco `(0.00, +1.60)` → Секция 1 (подъём) → переход наверху 1→2 → Секция 2 (спуск) → переход внизу 2→3 → Секция 3 (подъём) → возврат в стартовую точку `(0.00, +1.60)` и визуальная посадка на ArUco;
  - Распознано **48 / 48 QR (100.0%)**: **24/24 ячеек**, **24/24 коробок**, **24/24 подтверждённых пар `OK`** в `inventory_report.xlsx` (все 3 секции и все 4 яруса — по `100%`);
  - Точность возврата и посадки на ArUco ID=0 в точке взлёта: **`0.039 м` (3.9 см)** (`(+0.022, +1.632)` против `(0.00, +1.60)`, критерий `< 0.20 м`);
  - Безопасность: `0` срывов `echo`, `0` потерь `rc_ok`, `18758/18758` строк полного 4-осевого перехвата (`0` нарушений), медиана TF-Luna `1.50 м` (`min 1.43 м`), `17` пауз по штрихкоду (`2.7 с`);
  - Видео: все 5 MP4 (`cam_onboard.mp4`, `cam_3rd_person.mp4`, `cam_downward.mp4`, `cam_top.mp4`, `overview_quad.mp4`) валидны по `ffprobe` и проверены визуально (каждый QR выделен bbox на `ONBOARD (DV20)`, ArUco в точке взлёта).
