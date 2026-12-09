# inventory_drone

Автономный и полуавтоматический дрон для инвентаризации складских стеллажей на реальном железе (**Orange Pi 5B + SoloGood F405 / ArduCopter V4.8.0-dev + ELRS + DECXIN / DV20**).

> **Стандарт документации (Gemini):** начинать работу с [`AGENTS.md`](AGENTS.md) → [`PROJECT_SUMMARY.md`](PROJECT_SUMMARY.md) → [`HARDWARE_SPEC.md`](HARDWARE_SPEC.md) → [`CURRENT_STATE.md`](CURRENT_STATE.md) → [`TASKS.md`](TASKS.md) → [`ERROR_LOG.md`](ERROR_LOG.md).

---

## Активная архитектура (реальный борт, `09.12.2026`)

С `12.10.2026` разработка переведена на реальное железо без симуляции; с `09.12.2026` интегрирована самодостаточная полётная база реального дрона (`real/flight/`):

| Каталог | Назначение |
|---|---|
| [`real/flight/ardupilot/`](real/flight/ardupilot/) | Управление ArduCopter по MAVLink: `fpv_handoff.py` (передача Пульт ↔ OP5B + режим **`--do shelf`** только по газу `ch3`), `fc.py`, `fc_ardupilot.py`, `fpv_params.py` (замок `motor_guard`), `fpv_report.py` и стендовые утилиты |
| [`real/flight/config/`](real/flight/config/) | Проверенные параметры FC (`copter-forward.param`, `copter-gold.param`, `board_info.json`) и модель пульта EdgeTX (`edgetx/sling.yml`) |
| [`real/flight/firmware/copter/`](real/flight/firmware/copter/) | Эталонная прошивка `arducopter.apj` (`FlyFishRCF405`, `board_id=1226`, ArduCopter V4.8.0-dev) |
| [`real/flight/deploy/`](real/flight/deploy/) | `inventory-handoff.service`, `handoff.conf.example`, `hold_cpu_governor.sh`, `requirements-flight.txt`, справочные конфиги OP5B |
| [`real/flight/docs/`](real/flight/docs/) | [`OPERATOR_HANDOFF_GUIDE.md`](real/flight/docs/OPERATOR_HANDOFF_GUIDE.md) — инструкция пилоту по пульту, порядку включения и `--do shelf` |
| [`real/onboard/`](real/onboard/) | Читалка штрихкодов (`barcode_reader.py`, `zxing-cpp`), профили для DV20 и OP5B+DECXIN (`barcode_reader_op5b_decxin.yaml`), `barcode-reader.service`, офлайн-деплой |
| [`real/print/`](real/print/) | Генератор эталонных PDF-листов QR/Code128 (`make_sheets.py`, `expected_codes.csv`) |
| [`real/report/`](real/report/) | Конвертер CSV-логов в Markdown-отчёт (`make_report.py`) |

---

## Проверка на ПК (Windows PowerShell 5.1)

```powershell
# Компиляция полётных скриптов
py -3 -m py_compile real\flight\ardupilot\fc.py real\flight\ardupilot\fc_ardupilot.py real\flight\ardupilot\fpv_handoff.py real\flight\ardupilot\fpv_params.py real\flight\ardupilot\fpv_report.py

# Полный прогон unit-тестов (работает без pymavlink и pyserial)
py -3 -m pytest real\flight\tests real\onboard\tests real\report -q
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

## Архив симуляции (до 12.10.2026)

Каталоги `src/`, `simulation/`, `ue5/`, `config/`, `scripts/` и файлы `CONTEXT.md`, `PLAN_EXPLORE_AND_NAV.md`, `docs/archive/tasks_sim_phase0.md`, `errors.md` относятся к прежнему симуляционному стеку Phase 0 (Gazebo Harmonic / PX4 SITL / ROS 2 Humble / UE5) и сохранены для справки.
