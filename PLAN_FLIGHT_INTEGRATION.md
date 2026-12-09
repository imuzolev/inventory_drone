# План интеграции полётной базы `interceptor_sling` и стандарта Gemini (`AGENTS.md`) в `inventory_drone`

**Дата создания:** 09.12.2026  
**Источник (строго READ-ONLY):** `C:\CORTEXIS\interceptor_sling` (эталон Коптера `v1.0-copter-gold`, коммит `5875b82`, подтверждённый вылетами `fpv_0080`/`fpv_0081`/`fpv_0083`).  
**Цель:** перенести в `C:\CORTEXIS\inventory_drone` всю проверенную базу управления реальным дроном, пульта, MAVLink-протоколов, защит, стендовых утилит и лучших инженерных практик, а также перевести правила и проектную документацию на стандарт Gemini (`AGENTS.md` + `PROJECT_SUMMARY.md` + `HARDWARE_SPEC.md` + `CURRENT_STATE.md` + `TASKS.md` + `ERROR_LOG.md`).

> 🔴 **Жёсткое ограничение:** `C:\CORTEXIS\interceptor_sling` **ни при каких обстоятельствах не изменяется** — допускается только чтение и копирование в `inventory_drone`. В конце выполнения проверяется `git -C C:\CORTEXIS\interceptor_sling status`.

---

## Этапы выполнения

### Шаг 1. План и фиксация архитектуры
- [x] Провести аудит `inventory_drone` и `interceptor_sling` (read-only).
- [x] Создать `PLAN_FLIGHT_INTEGRATION.md` с точным составом переноса и критериями приёмки.

### Шаг 2. Ядро управления реальным дроном и MAVLink-протоколами (`real/flight/ardupilot/`)
Перенести и адаптировать под самодостаточную работу в `inventory_drone` (без шариковой NPU-логики перехватчика, с сохранением всех защит и добавлением режима `--do shelf` для сканирования стеллажа):
- [x] `real/flight/ardupilot/fc.py` — MAVLink-хелпер (`connect` по `DRONE_FC` / `SLING_FC` или USB VID:PID `1209:5741`, `get_param`, `set_param`, `reboot`, `request_stream`, `set_mode`, `is_armed`, `arm`, `disarm_hard` `21196`, `rc_override`, `rc_release`, `throttle_pwm`, `next_log`, `body_axes_ned`, `TESTSEQ_TO_OUTPUT`, lazy-импорт `pymavlink`/`pyserial` для автономного запуска unit-тестов). *(Создано 09.12.2026)*
- [x] `real/flight/ardupilot/fc_ardupilot.py` — подтверждённый `ARM` / аварийный `DISARM` / режимы `STABILIZE` / `ALT_HOLD` / `LAND` / `--listen` по `HEARTBEAT`. *(Создано 09.12.2026)*
- [x] `real/flight/ardupilot/fpv_handoff.py` — боевой контур передачи управления **Пульт ↔ Orange Pi** по MAVLink `RC_CHANNELS_OVERRIDE`:
  - `Supervisor`, `EchoWatch`, `OperatorCommands`, `preflight`, `angle_limit`, `deadline`, `hover_throttle`, `through_dz`, `release_now`, `durable_flush`, `sync_parent`, `scan`, `play_tune`.
  - Все базовые упражнения программы испытаний: `level`, `pitch`, `roll`, `doublet`, `sine`, `climb`, `motors`.
  - Инвентаризационное упражнение **`--do shelf`** (Э3–Э4): работает только в `ALT_HOLD`, подменяет **только газ (`ch3`)** (крен/тангаж/рыскание `0` = остаются у пилота), набор до `--shelf-top` по барометру, пауза по сигналу читалки штрихкодов (с лимитом `--shelf-pause-max`), жёсткий потолок `--shelf-top + --shelf-ceiling-margin`, плавный спуск к `alt0`, безопасный вис при потере барометра. *(Создано 09.12.2026)*
- [x] `real/flight/ardupilot/fpv_params.py` — сверка (`check`) и запись (`apply --write`) параметров FC с аппаратным замком `motor_guard` (урок ERR-H-005). *(Создано 09.12.2026)*
- [x] `real/flight/ardupilot/fpv_report.py` — разбор полётных CSV-логов `fpv_*.csv`. *(Создано 09.12.2026)*
- [x] Стендовые и диагностические утилиты: `params.py`, `arm.py`, `motor_test.py`, `ahrs_check.py`, `batt_cal.py`, `gyro_cal.py`, `dl_log.py`, `tilt_signs.py`, `rawread.py`, `holdlow.py`, `README.md`. *(Создано 09.12.2026)*

### Шаг 3. Конфиги FC, пульта EdgeTX, прошивка и деплой на Orange Pi 5B (`real/flight/`)
- [x] `real/flight/config/copter-forward.param` — проверенные параметры ArduCopter для SoloGood F405 (`FlyFishRCF405`).
- [x] `real/flight/config/copter-gold.param` и `board_info.json` — полный эталонный дамп (`1097/1097`) живого борта (`04.12.2026`, `board_id=1226`).
- [x] `real/flight/config/edgetx/sling.yml` и `README.md` — проверенная модель пульта TX12 Mk II / EdgeTX (ELRS, раскладка `CH5/CH7/CH8/CH6`, намеренная инверсия `CH5`).
- [x] `real/flight/firmware/copter/` — эталонная прошивка `arducopter.apj`, `board_info.json`, `README.md`.
- [x] `real/flight/deploy/` — `inventory-handoff.service` (под OP5B `/dev/ttyS0`, `Conflicts=sling-handoff.service`), `handoff.conf.example` (пресеты `level`/`climb`/`motors`/`shelf`), `hold_cpu_governor.sh`, `requirements-flight.txt`, справочные конфиги OP5B (`orangepiEnv.txt`, `fstab`).
- [x] `real/flight/docs/OPERATOR_HANDOFF_GUIDE.md` — актуальная операторская инструкция по пульту, порядку включения, передаче управления и проходу вдоль стеллажа.

### Шаг 4. Правила Gemini (`AGENTS.md`) и корневая документация проекта
- [x] Создать `AGENTS.md` — главные правила для Gemini / Antigravity: порядок восстановления контекста, актуальная архитектура реального борта (OP5B + SoloGood F405 + ArduCopter + ELRS + DECXIN/DV20), правила PowerShell 5.1 / OpenCV кириллицы / дат `dd.mm.yyyy` / `sync && sudo sync`, инженерные принципы и §5 безопасности железа (ERR-H-005) + складские правила безопасности.
- [x] Обновить `CLAUDE.md` — пометить как устаревший редирект на `AGENTS.md`.
- [x] Создать `PROJECT_SUMMARY.md`, `HARDWARE_SPEC.md`, `CURRENT_STATE.md`, `TASKS.md`, `ERROR_LOG.md` в стиле `interceptor_sling`, отражающие реальное состояние `inventory_drone` на `09.12.2026`.
- [x] Синхронизировать `ACTIVE_TASK.md`, `README.md`, `real/HARDWARE.md`, `real/BARCODE_FIELD.md` (убрать устаревшие ссылки на сломанный FC октября 2026 и `CLAUDE.md`, сохранить расчёты оптики и датчиков).

### Шаг 5. Совместимость `real/onboard/` с Orange Pi 5B и DECXIN
- [x] Обновить `real/onboard/deploy/barcode-reader.service` (`Conflicts=sling-handoff.service inventory-handoff.service`).
- [x] Добавить профиль конфига `real/onboard/barcode_reader_op5b_decxin.yaml` (под DECXIN USB 3.0 `/dev/v4l/by-id/usb-Generic_USB_Camera_20000001-video-index0`, `cam_lag_s: 0.10`, `rotate.deg: 0`), не ломая базовый `barcode_reader.yaml` и существующие 130 тестов.

### Шаг 6. Тестирование и верификация
- [x] Перенести и адаптировать тесты в `real/flight/tests/`:
  - `test_fpv_handoff.py`
  - `test_fpv_loop.py`
  - `test_fpv_params.py`
  - `test_fpv_report.py`
  - `test_fc_ardupilot.py`
  - `test_shelf_mode.py` (новый набор тестов режима `--do shelf` и частичного override только по газу).
- [x] Прогнать `py -3 -m pytest real/flight/tests real/onboard/tests real/report -q` — 100% PASS (`151 passed, 2 skipped`: `21` в `real/flight/tests`, `120` в `real/onboard/tests`, `10` в `real/report`).
- [x] Прогнать `py -3 -m py_compile` на все файлы `real/flight/ardupilot/*.py` (и `real/flight/tests/*.py` — 21 файл, код 0).
- [x] Проверить `git -C C:\CORTEXIS\interceptor_sling status` — 0 изменений со стороны интеграции (в рабочем дереве только прежние незакоммиченные правки пользователя от `05.12.2026`).
- [x] Отметить все выполненные пункты в этом плане.

---

## Критерии приёмки
1. `C:\CORTEXIS\interceptor_sling` не изменён ни в одном байте.
2. Весь контур управления реальным дроном (`real/flight/`) самодостаточен, не импортирует ничего из `interceptor_sling` и проходит полный набор тестов.
3. Режим `--do shelf` покрыт детерминированными тестами: работает только в `ALT_HOLD`, передаёт `roll/pitch/yaw = 0` пилоту, держит жёсткий потолок и корректно обрабатывает паузу читалки и возврат по `CH6`.
4. Существующие 130 тестов `real/onboard/` + `real/report/` продолжают проходить без регрессий.
5. `AGENTS.md` и все корневые документы (`PROJECT_SUMMARY.md`, `HARDWARE_SPEC.md`, `CURRENT_STATE.md`, `TASKS.md`, `ERROR_LOG.md`) актуальны на `09.12.2026` и соответствуют стандарту Gemini.
