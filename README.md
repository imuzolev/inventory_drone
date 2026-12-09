# inventory_drone

Автономный дрон для инвентаризации складских стеллажей на реальном железе (**Orange Pi 5B + SoloGood F405 / ArduCopter V4.8.0-dev + ELRS + DECXIN / DV20**).

> **Стандарт документации (Gemini):** начинать работу с [`AGENTS.md`](AGENTS.md) → [`PROJECT_SUMMARY.md`](PROJECT_SUMMARY.md) → [`HARDWARE_SPEC.md`](HARDWARE_SPEC.md) → [`CURRENT_STATE.md`](CURRENT_STATE.md) → [`TASKS.md`](TASKS.md) → [`ERROR_LOG.md`](ERROR_LOG.md).

---

## Активная архитектура (реальный борт, `09.12.2026`)

С `12.10.2026` разработка переведена на реальное железо без симуляции; с `09.12.2026` интегрирована самодостаточная полётная база реального дрона (`real/flight/`):

| Каталог | Назначение |
|---|---|
| [`real/flight/ardupilot/`](real/flight/ardupilot/) | Управление ArduCopter по MAVLink: `fpv_handoff.py` (передача Пульт ↔ OP5B + автономный режим **`--do shelf`** с полным 4-канальным перехватом в `ALT_HOLD`), `fc.py`, `fc_ardupilot.py`, `fpv_params.py` (замок `motor_guard`), `fpv_report.py` и стендовые утилиты |
| [`real/flight/config/`](real/flight/config/) | Проверенные параметры FC (`copter-forward.param`, `copter-gold.param`, `board_info.json`) и модель пульта EdgeTX (`edgetx/sling.yml`) |
| [`real/flight/firmware/copter/`](real/flight/firmware/copter/) | Эталонная прошивка `arducopter.apj` (`FlyFishRCF405`, `board_id=1226`, ArduCopter V4.8.0-dev) |
| [`real/flight/deploy/`](real/flight/deploy/) | `inventory-handoff.service`, `handoff.conf.example`, `install_flight.sh`, `hold_cpu_governor.sh`, `requirements-flight.txt`, справочные конфиги OP5B |
| [`real/flight/docs/`](real/flight/docs/) | [`OPERATOR_HANDOFF_GUIDE.md`](real/flight/docs/OPERATOR_HANDOFF_GUIDE.md) — инструкция пилоту по пульту, порядку включения и `--do shelf` |
| [`real/onboard/`](real/onboard/) | Читалка штрихкодов (`barcode_reader.py`, `zxing-cpp`, `PauseMarker` для `--do shelf`), профили для DV20 (основная для 1.5 м) и OP5B+DECXIN (`barcode_reader_op5b_decxin.yaml`), `barcode-reader.service`, офлайн-деплой (`deploy.yaml` → `192.168.0.59`, `install_onboard.sh`) |
| [`real/print/`](real/print/) | Генератор эталонных PDF-листов QR/Code128 (`make_sheets.py`, `check_sheets.py`, `expected_codes.csv`) |
| [`real/report/`](real/report/) | Конвертер CSV-логов в Markdown-отчёт (`make_report.py` с многопроходной сводкой Э2/Э4, `--flight-log` и `--cam-lag-s`) |

---

## Проверка на ПК (Windows PowerShell 5.1)

```powershell
# Полный прогон unit/E2E/аудит/print-тестов (работает без pymavlink и pyserial; 186 passed, 2 skipped)
py -3 -m pytest real\flight\tests real\onboard\tests real\report real\print\tests -q

# Линтер читалки, отчётов, печати и полётных тестов (0 ошибок)
ruff check real\onboard real\report real\print real\flight\tests\test_config_consistency.py real\flight\tests\test_shelf_closed_loop.py

# Dry-run проверки деплоя полётной части (при наличии bash)
bash real/flight/deploy/install_flight.sh --dry-run --preset shelf
```

---

## Ключевые документы

| Файл | Назначение |
|---|---|
| [`AGENTS.md`](AGENTS.md) | Правила поведения, инженерный стандарт, безопасность железа (§5 ERR-H-005) и склада |
| [`PROJECT_SUMMARY.md`](PROJECT_SUMMARY.md) | Обзор архитектуры реального борта |
| [`HARDWARE_SPEC.md`](HARDWARE_SPEC.md) | Спецификация актуального железа (OP5B, SoloGood F405, ELRS, DECXIN/DV20) |
| [`CURRENT_STATE.md`](CURRENT_STATE.md) | Текущее состояние проекта |
| [`TASKS.md`](TASKS.md) | Актуальный план работ (Э0–Э4) |
| [`ERROR_LOG.md`](ERROR_LOG.md) | Критические уроки и решения по реальному борту |
| [`real/BARCODE_FIELD.md`](real/BARCODE_FIELD.md) | Методика испытаний инвентаризации стеллажа |
| [`real/HARDWARE.md`](real/HARDWARE.md) | Карточка железа, расчёты оптики QR/Code128 и план датчиков (MTF-01 / TF-Luna / Mid-360) |

---

## Архив симуляции (до `12.10.2026`)

Прежний симуляционный стек Phase 0 (Gazebo Harmonic / PX4 SITL / ROS 2 Humble / UE5) выведен из ветки `main` `09.12.2026` и при необходимости доступен в git-теге **`archive/pre-cleanup-2026-12-09`**.
