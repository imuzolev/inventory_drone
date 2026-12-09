# PROJECT_SUMMARY.md — Обзор проекта `inventory_drone`

**Обновлено:** `09.12.2026`  
**Репозиторий:** `github.com/imuzolev/inventory_drone` (`C:\CORTEXIS\inventory_drone`)  
**Главные правила:** [`AGENTS.md`](AGENTS.md)

---

## 1. Цель проекта

Автоматизированная инвентаризация складских стеллажей с помощью реального квадрокоптера: дрон проходит вдоль колонки стеллажа, считывает штрихкоды (QR / Code128) с ярусов, привязывает чтения к высоте и кадрам-доказательствам, пишет CSV на борт и формирует Markdown-отчёт со сверкой против ожидаемых кодов (`expected_codes.csv`).

**Целевой критерий автономного прохода (Э3–Э4):** колонка из 3–4 ярусов прочитана на **≥ 80%** за один проход, 3 прохода подряд; после перевода `CH6` вверх Orange Pi полностью перехватывает все 4 канала (стики пилота не слушаются) и автономно ведёт вертикальный профиль в `ALT_HOLD`.

---

## 2. Актуальная архитектура (реальный борт + изолированная 3D-симуляция `sim/`)

Прежний симуляционный стек Phase 0 (Gazebo / PX4 SITL / ROS 2 / UE5) выведен из `main` в архив (`archive/pre-cleanup-2026-12-09`); вся активная разработка ведётся вокруг реального борта `real/`.  
С `09.12.2026` в `inventory_drone` интегрирована самодостаточная полётная база реального дрона (эталон Коптера `v1.0-copter-gold`, подтверждённый вылетами `fpv_0080`/`fpv_0081`/`fpv_0083`), а также добавлена **изолированная 3D-симуляция [`sim/`](sim/)** (Gazebo Harmonic + ArduCopter SITL в WSL), которая запускает **те же реальные модули из `real/`** без подмены алгоритмов.

```text
Пульт EdgeTX (ELRS)                 Orange Pi 5B (/dev/ttyS0)                SoloGood F405 (ArduCopter)
  CH5 (SE): Арм / стоп моторов ────────────────────────────────────────────► ARM / DISARM (мгновенный стоп)
  CH7 (SB): STABILIZE/ALT_HOLD/LAND ───────────────────────────────────────► Режим полёта (FLTMODE_CH=7)
  CH6 (SF): Передача пилот ↔ Pi ────► real/flight/ardupilot/fpv_handoff.py
            (--go-ch 0, CH8 не исп.)►   --do shelf (ALT_HOLD / опц. LOITER)► RC_CHANNELS_OVERRIDE (1500,1500,thr,1500)
  Стики пилота под Pi отключены ────────── полный 4-канальный перехват ────► Автономный проход (CH6 вниз → пилот)
                                         ▲ /dev/shm/inventory-barcode-pause
  Камера DECXIN / DV20 ─────────────► real/onboard/barcode_reader.py (zxing-cpp)
                                         └─► CSV + кадры-доказательства ──► real/report/make_report.py (.md)
```

---

## 3. Структура активных подсистем (`real/` и `sim/`)

| Каталог | Назначение | Статус на `09.12.2026` |
|---|---|---|
| [`real/flight/ardupilot/`](real/flight/ardupilot/) | Самодостаточное управление ArduCopter по MAVLink: `fpv_handoff.py` (`--do shelf` с полным 4-канальным перехватом в `ALT_HOLD` и опциональным `--take-mode loiter\|alt_or_loiter`, `--go-ch 0`, приём `DISTANCE_SENSOR orient=0` / `dist_front_m`, удержание и защита дистанции `--dist-target`/`--dist-min`/`--dist-gap-m`, опциональный шаг `--shelf-shift-*`, таймаут свежести `SCALED_PRESSURE`, мгновенный сброс при `CH5` DISARM), `warehouse_mission.py` (3-секционная змейка + возврат в точку взлёта), `aruco_landing.py` (посадка по нижней камере), `fc.py`, `fc_ardupilot.py`, `fpv_params.py` (замок `motor_guard` ERR-H-005), `fpv_report.py` и стендовые утилиты | ✅ Интегрировано, 49 тестов PASS (вкл. 1D-физику, S2 дистанцию/`LOITER`, S3 змейку/ArUco, E2E и аудит конфигов) |
| [`real/flight/config/`](real/flight/config/) | Проверенные параметры FC (`copter-forward.param`, `copter-gold.param` 1097/1097, `board_info.json`) и модель пульта EdgeTX (`edgetx/sling.yml`) | ✅ Готово |
| [`real/flight/firmware/copter/`](real/flight/firmware/copter/) | Эталонная прошивка `arducopter.apj` (`FlyFishRCF405`, `board_id=1226`, ArduCopter V4.8.0-dev) | ✅ Готово |
| [`real/flight/deploy/`](real/flight/deploy/) | `install_flight.sh` (`--dry-run`, `--preset level\|shelf`, `sync`), `inventory-handoff.service` (совместим с `barcode-reader.service`), `handoff.conf.example`, `hold_cpu_governor.sh`, `requirements-flight.txt`, справочные `orangepiEnv.txt`/`fstab` | ✅ Готово и проверено |
| [`real/flight/docs/`](real/flight/docs/) | [`OPERATOR_HANDOFF_GUIDE.md`](real/flight/docs/OPERATOR_HANDOFF_GUIDE.md) — операторская инструкция по пульту, порядку включения и `--do shelf` | ✅ Готово |
| [`real/onboard/`](real/onboard/) | Бортовая читалка штрихкодов (`barcode_reader.py`, `zxing-cpp`, атомарный `PauseMarker` для `--do shelf`, источник `--source stream` для TCP-потока без зависимостей Gazebo), профили для DV20 (основная для 1.5 м) и OP5B+DECXIN (`barcode_reader_op5b_decxin.yaml`), `barcode-reader.service`, офлайн-деплой `deploy/deploy.py` (`192.168.0.59`, `sync`) | ✅ Код + 130 тестов PASS (2 skipped), аудит оптики выполнен |
| [`real/print/`](real/print/) | Генератор эталонных PDF-листов (`ladder.pdf`, `shelf.pdf`, `expected_codes.csv`) и декодер-валидатор `check_sheets.py` | ✅ Код + 9 тестов PASS |
| [`real/report/`](real/report/) | Конвертер CSV-логов сканирования в Markdown-отчёт (`make_report.py` с многопроходной сводкой Э2/Э4, `--flight-log`, `--cam-lag-s`, сводкой дистанции TF-Luna) и экспорт Excel `.xlsx` (`excel_export.py`, `--xlsx`, привязка «ячейка ↔ коробка» по `bbox_px`, листы `Инвентаризация` и `Сводка`) | ✅ Код + 19 тестов PASS |
| [`sim/`](sim/) | Изолированная 3D-симуляция на реальных модулях `real/` (Gazebo Harmonic + ArduCopter SITL в WSL, двухсторонний коридор L+R 96 QR: 48 ячеек + 48 коробок, 4 яруса с разворотами 180°, 3 бортовые камеры `cam_left` + `cam_right` + `down_aruco_camera`, стартово-посадочный ArUco ID=0 в `(-2.60, 0.00)`, 2 параллельных `barcode_reader.py` -> `.xlsx`, запись `overview_quad.mp4` + `live_viewer.py`, сценарии S1/S2/S3; см. [`sim/SIM_PLAN.md`](sim/SIM_PLAN.md) и [`sim/README.md`](sim/README.md)) | ✅ S1 (`88%`), S2 (`100%`, 7/7 PASS) и S3 (двухсторонний коридор L+R, 4 яруса с разворотами 180°, `96/96 = 100%` + `.xlsx` + посадка на ArUco `0.036 м`, 12/12 PASS) подтверждены |

---

## 4. Ключевые принципы безопасности

- Две независимые линии возврата управления пилоту: мгновенный явный `rc_release` при `CH6` вниз + аппаратный таймаут `RC_OVERRIDE_TIME=0.2 с` на FC.
- В режиме `--do shelf` Pi выполняет **полный 4-канальный перехват `(1500, 1500, thr, 1500)`** в `ALT_HOLD` (стики пилота отключены; `EchoWatch` контролирует эхо по всем 4 каналам); `CH6` вниз мгновенно возвращает все каналы пилоту, `CH5` вниз всегда мгновенно останавливает моторы.
- Аппаратный замок `motor_guard` в `fpv_params.py` запрещает запись силовых параметров (`MOT_*`, `FRAME_*`, `SERVO*_FUNCTION`) при подключённой батарее (урок `ERR-H-005`).
- Подробные инженерные и складские правила — в [`AGENTS.md`](AGENTS.md) (§5).

---

## 5. Архивные материалы (git-тег `archive/pre-cleanup-2026-12-09`)

- Прежний симуляционный стек Phase 0 (Gazebo / PX4 SITL / ROS 2 / UE5: `src/`, `simulation/`, `config/`, `scripts/`, `CONTEXT.md`, `PLAN_EXPLORE_AND_NAV.md`, `errors.md`) удалён из `main` `09.12.2026` и при необходимости доступен через `git checkout archive/pre-cleanup-2026-12-09`. Новая симуляция [`sim/`](sim/) (Gazebo Harmonic + ArduCopter SITL) создана с нуля и не связана с архивным стеком Phase 0.
