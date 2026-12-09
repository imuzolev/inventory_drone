# CURRENT_STATE.md — Текущее состояние проекта (`inventory_drone`)

**Обновлено:** `09.12.2026`  
Обзор системы — [`PROJECT_SUMMARY.md`](PROJECT_SUMMARY.md) · Железо — [`HARDWARE_SPEC.md`](HARDWARE_SPEC.md) · План работ — [`TASKS.md`](TASKS.md) · Журнал ошибок — [`ERROR_LOG.md`](ERROR_LOG.md).

---

## 1. Главная веха (`09.12.2026`): интеграция полётной базы и сквозная программная доводка

- **Полётная база (`real/flight/`):** перенесена и адаптирована из проверенного эталона Коптера (`v1.0-copter-gold`, вылеты `fpv_0080`/`fpv_0081`/`fpv_0083` с `100.00% LOCK` и нулём отказов):
  - `fc.py`, `fc_ardupilot.py`, `fpv_handoff.py` (`--do shelf`), `fpv_params.py` (замок `motor_guard` ERR-H-005), `fpv_report.py`, стендовые утилиты, эталонные дампы `copter-gold.param` (`1097/1097`) / `copter-forward.param`, прошивка `arducopter.apj` (`FlyFishRCF405`, `board_id=1226`, ArduCopter V4.8.0-dev), модель пульта `edgetx/sling.yml`, операторская инструкция [`OPERATOR_HANDOFF_GUIDE.md`](real/flight/docs/OPERATOR_HANDOFF_GUIDE.md).
  - Блокер полётов (`ERR-H-008`/`ERR-H-010`) **снят**: реальный борт переведён на **Orange Pi 5B** (`/dev/ttyS0`, `192.168.0.59`) + **SoloGood F405**, стабильно летает.
- **Связка `--do shelf` ↔ читалка (`PauseMarker`, Э3.3 / Э4):**
  - В `real/onboard/` (`reader_config.py`, `scan_log.py`, `barcode_reader.py`) реализован атомарный `PauseMarker` (`/dev/shm/inventory-barcode-pause`, запись через `os.replace`, обновление `mtime`, снятие при `reads >= confirm_reads` / пустом кадре / в `finally`, rate-limited warning без падения при недоступном `/dev/shm`, CLI `--pause-marker`). Базовый `barcode_reader.yaml` — `enabled: false`, `barcode_reader_op5b_decxin.yaml` — `enabled: true`.
  - Политика `Conflicts=` в `inventory-handoff.service` (только `/dev/ttyS0`) и `barcode-reader.service` (только USB-камера) приведена в соответствие с Э4: службы совместимы между собой и конфликтуют только со `sling-handoff.service`.
- **1D-физика `ALT_HOLD`, багфикс барометра и сквозной E2E (`test_shelf_closed_loop.py`):**
  - В `fpv_handoff.py` исправлен критический баг: `SCALED_PRESSURE` не имел таймаута свежести (`t_baro`), из-за чего при пропадании барометра высота замораживалась и `ShelfController` продолжал набор в потолок. Добавлено отслеживание `t_baro` по `tel_timeout` и сброс `t_send = 0.0` при `RELEASE`.
  - Замкнутый контур проверен на параметрах `copter-gold.param` (`RC3 988..2011`, `THR_DZ=100`, `RC_OVERRIDE_TIME=0.2`): плавный проход без осцилляций, порыв вверх → жёсткий потолок, потеря барометра → безопасный вис, и сквозной E2E-проход `fpv_handoff --do shelf` ↔ `barcode_reader` ↔ `make_report.py --flight-log` (**16/16 кодов = 100%**).
- **Разбор полётов и отчёты (`fpv_report.py` + `make_report.py`):**
  - В `fpv_report.py` добавлены `is_shelf_episode()` и `shelf_summary()` (высоты, паузы по штрихкоду, потолок, потеря барометра, проверка инварианта `ovr_roll=ovr_pitch=ovr_yaw=0` с красной подсветкой при нарушении).
  - В `make_report.py` добавлены `--flight-log` и `--cam-lag-s` (привязка высоты по `t_unix` с линейной интерполяцией, умный учёт `cam_lag_s` из `scan_*_meta.json` без двойного вычитания при `source == "camera"`, колонки `Факт. высота, м` / `Δ высоты, м` с `⚠️` при `|Δ| ≥ 0.35 м`, секция `## Телеметрия прохода`).
- **Аудит оптики DECXIN vs DV20 (`test_optics_audit.py`, записано в [`real/HARDWARE.md`](real/HARDWARE.md)):**
  - `DECXIN 640×480` (`HFOV 85°`, `0.23 px/мм` на `1.5 м`): на `1.5–2.0 м` **0%** чтений QR 120/150 мм и Code128 (QR только с `≤ 1.0 м`).
  - `DECXIN 1280×720` (`0.47 px/мм` на `1.5 м`): читает QR 120/150 мм на `1.0–2.0 м`, но Code128 1.5 мм не читает.
  - **DV20 `1920×1080` (`HFOV 52°`, `1.31 px/мм` на `1.5 м`):** уверенно читает и QR 120 мм, и Code128 1.5 мм на `1.0–1.5 м` при `0.2–0.5 м/с` — **основная камера для стеллажа**.
- **Аудит конфигов, CLI и деплоя (`test_config_consistency.py`, `install_flight.sh`):**
  - Починен `--help` под `cp1251` без `pymavlink` (`fc_ardupilot.py`, `fpv_handoff.py`).
  - В `fpv_params.py` согласована проверка `ARMING_SKIPCHK` с живым дампом `copter-gold.param` (`64` = бит 6 `RC Channels`; дамп не изменялся, оператор видит фактическое значение при `check` и проверяет на борту).
  - В `real/onboard/deploy/deploy.yaml` обновлён IP OP5B `192.168.0.59`; в `install_onboard.sh` добавлен `sync` (ERR-S-001); создан и проверен (`bash -n`, `--dry-run`) `real/flight/deploy/install_flight.sh`.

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
| **Э4** | Полуавтоматический проход вдоль стеллажа в воздухе (`--do shelf` + читалка) | ⏳ После Э2 и Э3.2 |

---

## 3. Текущие проверки (локально на ПК, без железа)

- `py -3 -m py_compile` по всем `.py` в `real/flight/`, `real/onboard/`, `real/report/`, `real/print/` — **48 файлов, 100% PASS**.
- `py -3 -m pytest real/flight/tests real/onboard/tests real/report -q` — **173 passed, 2 skipped**:
  - `real/flight/tests`: **34 passed** (`test_shelf_mode`, `test_shelf_closed_loop`, `test_config_consistency`, `test_fpv_handoff`, `test_fpv_loop`, `test_fpv_params`, `test_fpv_report`, `test_fc_ardupilot`);
  - `real/onboard/tests`: **127 passed, 2 skipped** (включая `test_pause_marker` и `test_optics_audit`);
  - `real/report`: **12 passed** (включая `--flight-log` и `--cam-lag-s`).
- `ruff check real/onboard real/report` — **0 ошибок** (`All checks passed!`).
- `bash -n` на `install_flight.sh` и `install_onboard.sh`, а также `install_flight.sh --dry-run --preset level|shelf` — **PASS (exit 0)**.

---

## 4. Что физически требует присутствия рядом с дроном

1. Собрать тестовую колонку стеллажа (3–4 яруса) и наклеить распечатанные `ladder.pdf` и `shelf.pdf` (Э0.2).
2. Выложить `real/flight/` (`install_flight.sh --preset shelf`) и `real/onboard/` (`deploy.py` → `192.168.0.59`) на Orange Pi 5B, выполнить `sync && sudo sync`; механически зафиксировать USB-кабель и добавить `usbcore.autosuspend=-1` в `/boot/orangepiEnv.txt` (ERR-H-011).
3. Проверить живые режимы камер (`v4l2-ctl --list-formats-ext`): для стеллажа QR + Code128 с `1.5 м` поставить **DV20 1080p** (или проверить наличие `1280×720` у DECXIN для QR-only), выполнить Э0.4–Э0.5 руками (цель **≥ 90%**).
4. На стенде **без винтов** прогнать `fpv_params.py check` (осознанно проверить `ARMING_SKIPCHK=64` — бит 6 `RC Channels`, и фактическое `RC5_OPTION` под `CH5` = арм), `fpv_handoff.py --scan`, и стендовую проверку `--do shelf` (`--go-ch 0`, старт по `CH6`, `CH8` не используется) + `/dev/shm/inventory-barcode-pause` (Э3.1–Э3.2).
5. Выполнить 3 ручных пролёта (Э2) и 3 полуавтоматических прохода `--do shelf` + читалка (Э4) с отчётами `fpv_report.py` и `make_report.py --flight-log` (цель **≥ 80%** трижды подряд).
