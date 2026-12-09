# PROJECT_SUMMARY.md — Обзор проекта `inventory_drone`

**Обновлено:** `09.12.2026`  
**Репозиторий:** `github.com/imuzolev/inventory_drone` (`C:\CORTEXIS\inventory_drone`)  
**Главные правила:** [`AGENTS.md`](AGENTS.md)

---

## 1. Цель проекта

Автоматизированная инвентаризация складских стеллажей с помощью реального квадрокоптера: дрон проходит вдоль колонки стеллажа, считывает штрихкоды (QR / Code128) с ярусов, привязывает чтения к высоте и кадрам-доказательствам, пишет CSV на борт и формирует Markdown-отчёт со сверкой против ожидаемых кодов (`expected_codes.csv`).

**Целевой критерий полуавтомата (Э3–Э4):** колонка из 3–4 ярусов прочитана на **≥ 80%** за один проход, 3 прохода подряд; пилот удерживает горизонтальную позицию, Orange Pi ведёт вертикальный профиль.

---

## 2. Актуальная архитектура (реальный борт, без симуляции)

С `12.10.2026` симуляционный стек (Gazebo / PX4 SITL / ROS 2 / UE5) переведён в архив; вся активная разработка ведётся на реальном железе.  
С `09.12.2026` в `inventory_drone` интегрирована самодостаточная полётная база реального дрона (эталон Коптера `v1.0-copter-gold`, подтверждённый вылетами `fpv_0080`/`fpv_0081`/`fpv_0083`).

```text
Пульт EdgeTX (ELRS)                 Orange Pi 5B (/dev/ttyS0)                SoloGood F405 (ArduCopter)
  CH5 (SE): Арм / дизарм ──────────────────────────────────────────────────► ARM / DISARM моторов
  CH7 (SB): STABILIZE/ALT_HOLD/LAND ───────────────────────────────────────► Режим полёта (FLTMODE_CH=7)
  CH6 (SF): Передача пилот ↔ Pi ────► real/flight/ardupilot/fpv_handoff.py
            (--go-ch 0, CH8 не исп.)►   --do shelf (только ALT_HOLD)  ───► RC_CHANNELS_OVERRIDE (ch3=газ)
  Стики roll/pitch/yaw ─────────────────── 0 (остаются пилоту) ────────────► Пилот держит позицию/дистанцию
                                         ▲ /dev/shm/inventory-barcode-pause
  Камера DECXIN / DV20 ─────────────► real/onboard/barcode_reader.py (zxing-cpp)
                                         └─► CSV + кадры-доказательства ──► real/report/make_report.py (.md)
```

---

## 3. Структура активных подсистем (`real/`)

| Каталог | Назначение | Статус на `09.12.2026` |
|---|---|---|
| [`real/flight/ardupilot/`](real/flight/ardupilot/) | Самодостаточное управление ArduCopter по MAVLink: `fpv_handoff.py` (`--do shelf`, `--go-ch 0`, таймаут свежести `SCALED_PRESSURE`), `fc.py`, `fc_ardupilot.py`, `fpv_params.py` (замок `motor_guard` ERR-H-005), `fpv_report.py` (сводка `--do shelf`) и стендовые утилиты | ✅ Интегрировано, 34 теста PASS (вкл. 1D-физику, E2E и аудит конфигов) |
| [`real/flight/config/`](real/flight/config/) | Проверенные параметры FC (`copter-forward.param`, `copter-gold.param` 1097/1097, `board_info.json`) и модель пульта EdgeTX (`edgetx/sling.yml`) | ✅ Готово |
| [`real/flight/firmware/copter/`](real/flight/firmware/copter/) | Эталонная прошивка `arducopter.apj` (`FlyFishRCF405`, `board_id=1226`, ArduCopter V4.8.0-dev) | ✅ Готово |
| [`real/flight/deploy/`](real/flight/deploy/) | `install_flight.sh` (`--dry-run`, `--preset level\|shelf`, `sync`), `inventory-handoff.service` (совместим с `barcode-reader.service`), `handoff.conf.example`, `hold_cpu_governor.sh`, `requirements-flight.txt`, справочные `orangepiEnv.txt`/`fstab` | ✅ Готово и проверено |
| [`real/flight/docs/`](real/flight/docs/) | [`OPERATOR_HANDOFF_GUIDE.md`](real/flight/docs/OPERATOR_HANDOFF_GUIDE.md) — операторская инструкция по пульту, порядку включения и `--do shelf` | ✅ Готово |
| [`real/onboard/`](real/onboard/) | Бортовая читалка штрихкодов (`barcode_reader.py`, `zxing-cpp`, атомарный `PauseMarker` для `--do shelf`), профили для DV20 (основная для 1.5 м) и OP5B+DECXIN (`barcode_reader_op5b_decxin.yaml`), `barcode-reader.service`, офлайн-деплой `deploy/deploy.py` (`192.168.0.59`, `sync`) | ✅ Код + 127 тестов PASS (2 skipped), аудит оптики выполнен |
| [`real/print/`](real/print/) | Генератор эталонных PDF-листов (`ladder.pdf`, `shelf.pdf`, `expected_codes.csv`) и декодер-валидатор `check_sheets.py` | ✅ Готово |
| [`real/report/`](real/report/) | Конвертер CSV-логов сканирования в Markdown-отчёт (`make_report.py` с `--flight-log` и `--cam-lag-s`) со сверкой по полкам, типам кодов и высотам | ✅ Код + 12 тестов PASS |

---

## 4. Ключевые принципы безопасности

- Две независимые линии возврата управления пилоту: мгновенный явный `rc_release` при `CH6` вниз + аппаратный таймаут `RC_OVERRIDE_TIME=0.2 с` на FC.
- В режиме `--do shelf` Pi подменяет **только `ch3` (газ)**, всегда отправляя `roll=0, pitch=0, yaw=0`; `EchoWatch` контролирует эхо по активным каналам.
- Аппаратный замок `motor_guard` в `fpv_params.py` запрещает запись силовых параметров (`MOT_*`, `FRAME_*`, `SERVO*_FUNCTION`) при подключённой батарее (урок `ERR-H-005`).
- Подробные инженерные и складские правила — в [`AGENTS.md`](AGENTS.md) (§5).

---

## 5. Архивные материалы (git-тег `archive/pre-cleanup-2026-12-09`)

- Прежний симуляционный стек Phase 0 (Gazebo / PX4 SITL / ROS 2 / UE5: `src/`, `simulation/`, `config/`, `scripts/`, `CONTEXT.md`, `PLAN_EXPLORE_AND_NAV.md`, `errors.md`) удалён из `main` `09.12.2026` и при необходимости доступен через `git checkout archive/pre-cleanup-2026-12-09`.
