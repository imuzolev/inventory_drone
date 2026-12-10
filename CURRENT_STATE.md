# CURRENT_STATE.md — Текущее состояние проекта (`inventory_drone`)

**Обновлено:** `10.12.2026`  
Обзор системы — [`PROJECT_SUMMARY.md`](PROJECT_SUMMARY.md) · Железо — [`HARDWARE_SPEC.md`](HARDWARE_SPEC.md) · План работ — [`TASKS.md`](TASKS.md) · Журнал ошибок — [`ERROR_LOG.md`](ERROR_LOG.md).

---

## 1. Главная веха (`09.12.2026`): интеграция полётной базы и сквозная программная доводка

- **Полётная база (`real/flight/`):** перенесена и адаптирована из проверенного эталона Коптера (`v1.0-copter-gold`, вылеты `fpv_0080`/`fpv_0081`/`fpv_0083` с `100.00% LOCK` и нулём отказов):
  - `fc.py`, `fc_ardupilot.py`, `fpv_handoff.py` (`--do shelf`), `fpv_params.py` (замок `motor_guard` ERR-H-005), `fpv_report.py`, стендовые утилиты, эталонные дампы `copter-gold.param` (`1097/1097`) / `copter-forward.param`, прошивка `arducopter.apj` (`FlyFishRCF405`, `board_id=1226`, ArduCopter V4.8.0-dev), модель пульта `edgetx/sling.yml`, операторская инструкция [`OPERATOR_HANDOFF_GUIDE.md`](real/flight/docs/OPERATOR_HANDOFF_GUIDE.md).
  - Блокер полётов (`ERR-H-008`/`ERR-H-010`) **снят**: реальный борт переведён на **Orange Pi 5B** (`/dev/ttyS0`, `192.168.0.59`) + **SoloGood F405**, стабильно летает.
- **Связка `--do shelf` ↔ читалка (`PauseMarker`, Э3.3 / Э4):**
  - В `real/onboard/` (`reader_config.py`, `scan_log.py`, `barcode_reader.py`) реализован атомарный `PauseMarker` (`/dev/shm/inventory-barcode-pause`, запись через `os.replace`, обновление `mtime`, снятие при `reads >= confirm_reads` / пустом кадре / в `finally`, rate-limited warning без падения при недоступном `/dev/shm`, CLI `--pause-marker`). Базовый `barcode_reader.yaml` — `enabled: false`, `barcode_reader_op5b_decxin.yaml` — `enabled: true`.
  - Политика `Conflicts=` в `inventory-handoff.service` (только `/dev/ttyS0`) и `barcode-reader.service` (только USB-камера) приведена в соответствие с Э4: службы совместимы между собой и конфликтуют только со `sling-handoff.service`.
- **1D-физика `ALT_HOLD`, багфиксы (`SCALED_PRESSURE`, `CH5` DISARM) и автономный 4-канальный `--do shelf` (`test_shelf_closed_loop.py`):**
  - В `fpv_handoff.py` режим `--do shelf` переведён на **полный 4-канальный перехват `(1500, 1500, thr, 1500)`** в `ALT_HOLD` (пока управляет Pi, стики пилота полностью игнорируются; возврат пилоту — `CH6` вниз, мгновенный стоп моторов — `CH5` вниз).
  - Исправлен баг `ERR-S-003` (таймаут свежести `SCALED_PRESSURE` `t_baro` по `tel_timeout` и сброс `t_send = 0.0` при `RELEASE`) и баг `ERR-S-004` (дизарм по `CH5` `armed: True → False` во время владения Pi теперь немедленно снимает подмену и блокирует повторный вход до осознанного `CH6` вниз).
  - Замкнутый контур проверен на параметрах `copter-gold.param` (`RC3 988..2011`, `THR_DZ=100`, `RC_OVERRIDE_TIME=0.2`): плавный проход без осцилляций, две колонки подряд с `--go-ch 0`, дребезг `CH6` / смена режима `CH7` / дизарм `CH5`, отрицательный `alt0` и пропадание барометра на спуске, порыв вверх → жёсткий потолок, и сквозной E2E-проход `fpv_handoff --do shelf` ↔ `barcode_reader` ↔ `make_report.py --flight-log` (**16/16 кодов = 100%**).
- **Разбор полётов и отчёты (`fpv_report.py` + `make_report.py`):**
  - В `fpv_report.py` добавлены `is_shelf_episode()` и `shelf_summary()` (высоты, паузы по штрихкоду, потолок, потеря барометра, проверка полного перехвата 4 осей RPY с красной подсветкой при пробросе `0` на стики пилота).
  - В `make_report.py` добавлены многопроходная сводка Э2/Э4 (`## По проходам`, критерий «3 прохода подряд ≥ 80%: ДА/НЕТ», полная обратная совместимость при 1 файле) и привязка телеметрии `--flight-log` / `--cam-lag-s` (линейная интерполяция высоты по `t_unix`, учёт `cam_lag_s` из `scan_*_meta.json` без двойного вычитания при `source == "camera"`, колонки `Факт. высота, м` / `Δ высоты, м` с `⚠️` при `|Δ| ≥ 0.35 м`, секция `## Телеметрия прохода`).
- **Печать этикеток (`real/print/`):**
  - Починен вывод под Windows `cp1251` (`ERR-P-001`) в `make_sheets.py` и `check_sheets.py`, добавлено явное закрытие `PdfDocument` и созданы автотесты `real/print/tests/test_print_sheets.py` (кириллица в `tmp_path`, 100% декодирование всех страниц `ladder.pdf` и `shelf.pdf`, сверка `expected_codes.csv` с `sheets.yaml` и `make_report.py`).
- **Аудит оптики DECXIN vs DV20 (`test_optics_audit.py`, записано в [`real/HARDWARE.md`](real/HARDWARE.md)):**
  - `DECXIN 640×480` (`HFOV 85°`, `0.23 px/мм` на `1.5 м`): на `1.5–2.0 м` **0%** чтений QR 120/150 мм и Code128 (QR только с `≤ 1.0 м`).
  - `DECXIN 1280×720` (`0.47 px/мм` на `1.5 м`): читает QR 120/150 мм на `1.0–2.0 м`, но Code128 1.5 мм не читает.
  - **DV20 `1920×1080` (`HFOV 52°`, `1.31 px/мм` на `1.5 м`):** уверенно читает и QR 120 мм, и Code128 1.5 мм на `1.0–1.5 м` при `0.2–0.5 м/с` — **основная камера для стеллажа**.
- **Аудит конфигов, CLI и деплоя (`test_config_consistency.py`, `install_flight.sh`, `probe_onboard.sh`):**
  - Обновлён `probe_onboard.sh` под Orange Pi 5B (`/dev/ttyS0`, `inventory-handoff.service`, `usbcore.autosuspend=-1`, `commit=`, `v4l2-ctl --list-formats-ext`); в `barcode-reader.service` добавлен `EnvironmentFile=-/home/orangepi/barcode/reader.conf` + `$READER_ARGS` и создан `reader.conf.example` с 3 пресетами (Э2 DV20, Э4 DV20 + `--pause-marker`, OP5B + DECXIN).
  - Починен `--help` под `cp1251` без `pymavlink` (`fc_ardupilot.py`, `fpv_handoff.py`).
  - В `fpv_params.py` согласована проверка `ARMING_SKIPCHK` с живым дампом `copter-gold.param` (`64` = бит 6 `RC Channels`; дамп не изменялся, оператор видит фактическое значение при `check` и проверяет на борту).
  - В `real/onboard/deploy/deploy.yaml` обновлён IP OP5B `192.168.0.59`; в `install_onboard.sh` добавлен `sync` (ERR-S-001); создан и проверен (`bash -n`, `--dry-run`) `real/flight/deploy/install_flight.sh`.
- **Изолированная 3D-симуляция `sim/` (Gazebo Harmonic + ArduCopter SITL, этапы S1–S2, [`sim/SIM_PLAN.md`](sim/SIM_PLAN.md), [`sim/README.md`](sim/README.md)):**
  - Построена с нуля отдельно от архивного стека Phase 0 (`archive/pre-cleanup-2026-12-09`): в складском мире с физическими этикетками 1:1 из `real/print/` запускает реальные бортовые модули `fpv_handoff.py`, `barcode_reader.py`, `fpv_report.py` и `make_report.py` через видеомост `gz_cam_bridge.py`, виртуальный пульт `virtual_rc.py` и мост датчиков `gz_sensors_bridge.py` (MTF-01 + TF-Luna, опция `--visual-flow`).
  - **S1 (`sim/out/s1_20261209_192706`, `ALT_HOLD`, DV20 1080p):** распознано **14/16 (88%)** (QR 7/8, Code128 7/8; полки 1–3 по 100%, полка 4 — 50%), `0` срывов `echo`/`rc_ok`, `2907/2907` строк полного 4-канального перехвата (вкл. шевеление стиков пилота), `5` пауз по штрихкоду (`0.4 с`).
  - **S2 (`sim/out/s2_20261209_195454`, честный GPS-denied `GPS_TYPE=0`, `gps_fix=0`, MTF-01 + TF-Luna, `LOITER`, 7/7 PASS):** распознано **16/16 (100%)** (QR 8/8, Code128 8/8; все 4 полки по 100%), удержание точки под порывом (`dx=0.20 м`, `dy=0.18 м`, `tilt=5.4°`), `1` срабатывание защиты `< 1.0 м` (`min=0.91 м`, медиана `1.43 м`, `max=2.34 м`), `8` пауз (`0.9 с`), `0` срывов `echo`/`rc_ok`, `5863/5863` строк 4-осевого перехвата (`0` нарушений).
  - **S3 (`sim/out/s3_20261209_215714`, двухсторонний коридор L + R, 4 яруса с разворотами 180° + одновременное сканирование обеих сторон + посадка на ArUco + Excel `.xlsx`, 12/12 PASS):** распознано **96/96 QR (100%)** (**48/48 ячеек `LA1..LF4` и `RA1..RF4`**, **48/48 коробок `LA..LX` и `RA..RX`**, **48/48 пар `OK`** — Левый `24/24 = 100%`, Правый `24/24 = 100%`), проход вдоль обоих стеллажей на 4 высотах (`0.5 / 1.0 / 1.5 / 2.0 м`) с 3 разворотами на 180° (`CorridorShelfController`), одновременный запуск двух `barcode_reader.py` (`cam_left` + `cam_right`), посадка по нижней камере на ArUco ID=0 в точке взлёта `(-2.60, 0.00)` с ошибкой **`0.036 м` (3.6 см)**, `42` паузы (`12.4 с`), `0` срывов `echo`/`rc_ok`, `37043/37043` строк 4-осевого перехвата (`0` нарушений), 6 валидных MP4 (сетка 2×2: `LEFT CAM (QR)` | `RIGHT CAM (QR)` / `DOWNWARD (ARUCO)` | `3RD PERSON (AISLE)` + `cam_top.mp4`).
  - **UE 5.2 (`sim/ue5/`, `sim/out/ue5_20261210_093621`, `10.12.2026` — фотореалистичный склад `factory.umap` + Cosys-AirSim + ArduCopter SITL на реальных модулях `real/`):** подтверждён полный 4-ярусный сквозной проход по двухстороннему коридору 3.5 м (`0.65 / 1.70 / 3.12 / 4.57 м`, длина `10.6 м`, честный GPS-denied `GPS_TYPE=0`/`gps_fix=0`): распознано **96/96 QR (100%)**, подтверждено **48/48 пар `OK` (100%)** в `inventory_report.xlsx` (Левый `24/24`, Правый `24/24`, все 4 яруса по `12/12`), точная посадка на ArUco ID=0 с ошибкой **`0.042 м` (4.2 см)** (с предварительным снижением `transit_to_pad` с `4.57 м` до `~1.8 м` и компенсацией наклона камеры в `ue5_bridge.py`), `33` паузы (`13.4 с`), `0` срывов `echo`/`rc_ok`, `61322/61322` строк полного 4-осевого перехвата (`0` нарушений, включая тест стиков пилота), 5 валидных H.264 MP4 (`ffprobe` OK). Подробности — в [`sim/ue5/README.md`](sim/ue5/README.md).
- **Точечные добавления S1–S3 в `real/` (100% обратная совместимость с реальным бортом):**
  - `real/onboard/` (`frame_source.py`, `barcode_reader.py`): источник `--source stream --input tcp://host:port` (stdlib + numpy, политика *latest-frame*, без импортов Gazebo; тесты `test_stream_source.py`).
  - `real/flight/ardupilot/`: приём `DISTANCE_SENSOR` (`orient=0/25`) и `LOCAL_POSITION_NED`, колонка `dist_front_m`, опциональный допуск `LOITER`, контур дистанции TF-Luna, многосекционный контроллер `warehouse_mission.py` (`SnakeShelfController`, `--shelf-sections 3`) и визуальная посадка на ArUco `aruco_landing.py` (`ArucoDetector`, `ArucoLandingController`, `--aruco-file`; тесты `test_shelf_distance_and_loiter.py`, `test_aruco_and_snake.py`).
  - `fpv_report.py` и `real/report/` (`make_report.py`, `excel_export.py`): сводка дистанции TF-Luna, привязка пар «ячейка ↔ коробка» по `bbox_px` и экспорт Excel `--xlsx` (листы `Инвентаризация` и `Сводка`) + `--mission-meta` (тесты `test_excel_export.py`).

---

## 2. Статус подсистем по этапам Э0–Э4

| Этап | Что | Статус на `09.12.2026` |
|---|---|---|
| **Э0.1** | Генератор PDF-листов (`real/print/`: `ladder.pdf`, `shelf.pdf`, `expected_codes.csv`) | ✅ Готово (печать за оператором) |
| **Э0.2** | Стеллаж собран, листы наклеены | ⏳ Требует физического доступа |
| **Э0.3** | Читалка `real/onboard/barcode_reader.py` + `PauseMarker` + профиль OP5B + `install_onboard.sh`/`deploy.yaml` (`192.168.0.59`) | ✅ Код + тесты PASS; готово к выкладке на OP5B |
| **Э0.4–0.5** | Замер дистанций на стенде (проверка `v4l2-ctl` на DECXIN + выбор DV20 1080p) и проход руками | ⏳ Требует физического доступа |
| **Э0.6** | Генератор отчёта `real/report/make_report.py` (включая `--flight-log` и `--cam-lag-s`) + `fpv_report.py` (`--do shelf`) | ✅ Код + тесты PASS |
| **Э1** | Исправный летающий борт (OP5B + SoloGood F405 + ArduCopter + ELRS) | ✅ **Выполнено** (`v1.0-copter-gold`, `fpv_0080`/`0081`/`0083`) |
| **Э2** | Ручной облёт стеллажа пилотом с записью читалки | ⏳ После Э0.4–0.5 |
| **Э3** | `--do shelf` + `PauseMarker` (Э3.3) + `install_flight.sh` + 1D-физика/E2E | ✅ Программная часть готова на 100%; ⏳ стенд без винтов на OP5B (Э3.1–Э3.2) |
| **Э4** | Автономный проход вдоль стеллажа в воздухе (`--do shelf`, 4 канала + читалка) | ⏳ После Э2 и Э3.2 |
| **S1–S3** | Изолированная 3D-симуляция [`sim/`](sim/) (Gazebo Harmonic + ArduCopter SITL на реальных модулях `real/`) | ✅ **Выполнено** (S1 `14/16 = 88%`, S2 GPS-denied `16/16 = 100%`, S3 двухсторонний коридор L+R: 4 яруса с разворотами 180°, `96/96 QR = 100%`, `48/48` пар `OK` в `.xlsx`, посадка на ArUco `0.036 м`, 12/12 PASS) |
| **UE 5.2** | Фотореалистичная 3D-симуляция [`sim/ue5/`](sim/ue5/) (`factory.umap` + Cosys-AirSim + ArduCopter SITL на реальных модулях `real/`) | ✅ **Выполнено (`10.12.2026`)** (`sim/out/ue5_20261210_093621`: 4 яруса `0.65..4.57 м`, GPS-denied, `96/96 QR = 100%`, `48/48` пар `OK` в `.xlsx`, посадка ArUco **`0.042 м`**, `61322/61322` RPY OK, 5 MP4 OK) |

---

## 3. Текущие проверки (локально на ПК, без железа)

- `py -3 -m py_compile` по всем `.py` в `real/flight/`, `real/onboard/`, `real/report/`, `real/print/` (51 файл) и `sim/` (7 файлов) — **58 файлов, 100% PASS**.
- `py -3 -m pytest sim/ue5/tests real/flight/tests real/onboard/tests real/report real/print/tests -q` — **217 passed, 2 skipped**:
  - `sim/ue5/tests`: **7 passed** (`test_ue5_bridge.py`: конфиг `LocalHostIp`, `FRM1`, `RGB→BGR`, 3D-дальномеры, компенсация наклона ArUco, 178 объектов `factory.umap`, `expected_codes_ue5.csv`);
  - `real/flight/tests`: **51 passed** (вкл. `test_aruco_and_snake` + `CorridorShelfController`);
  - `real/onboard/tests`: **130 passed, 2 skipped** (вкл. `test_pause_marker`, `test_stream_source`, `test_optics_audit`);
  - `real/report`: **20 passed** (вкл. `test_excel_export` и одновременные L+R камеры);
  - `real/print/tests`: **9 passed** (вкл. `test_sim_qr_labels` 96 QR).
- `ruff check real/onboard real/report real/print real/flight/ardupilot/aruco_landing.py real/flight/ardupilot/warehouse_mission.py real/flight/tests/test_aruco_and_snake.py real/flight/tests/test_config_consistency.py real/flight/tests/test_shelf_closed_loop.py` — **0 ошибок** (`All checks passed!`).
- `bash -n` на `install_flight.sh`, `install_onboard.sh` и `probe_onboard.sh`, а также `install_flight.sh --dry-run --preset level|shelf` — **PASS (exit 0)**.

---

## 4. Что физически требует присутствия рядом с дроном

1. Собрать тестовую колонку стеллажа (3–4 яруса) и наклеить распечатанные `ladder.pdf` и `shelf.pdf` (Э0.2).
2. Выложить `real/flight/` (`install_flight.sh --preset shelf`) и `real/onboard/` (`deploy.py` → `192.168.0.59`) на Orange Pi 5B, выполнить `sync && sudo sync`; механически зафиксировать USB-кабель и добавить `usbcore.autosuspend=-1` в `/boot/orangepiEnv.txt` (ERR-H-011).
3. Проверить живые режимы камер (`v4l2-ctl --list-formats-ext`): для стеллажа QR + Code128 с `1.5 м` поставить **DV20 1080p** (или проверить наличие `1280×720` у DECXIN для QR-only), выполнить Э0.4–Э0.5 руками (цель **≥ 90%**).
4. На стенде **без винтов** прогнать `fpv_params.py check` (осознанно проверить `ARMING_SKIPCHK=64` — бит 6 `RC Channels`, и фактическое `RC5_OPTION` под `CH5` = арм), `fpv_handoff.py --scan`, и стендовую проверку `--do shelf` (`--go-ch 0`, старт по `CH6`, `CH8` не используется) + `/dev/shm/inventory-barcode-pause` (Э3.1–Э3.2).
5. Выполнить 3 ручных пролёта (Э2) и 3 автономных прохода `--do shelf` + читалка (Э4) с отчётами `fpv_report.py` и `make_report.py --flight-log` (цель **≥ 80%** трижды подряд).
