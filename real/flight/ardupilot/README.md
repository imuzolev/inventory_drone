# Инструменты ArduCopter (`real/flight/ardupilot/`)

Полётный и стендовый контур управления реальным квадрокоптером `inventory_drone`
(SoloGood F405 `FlyFishRCF405`, `board_id=1226`, ArduCopter V4.8.0-dev + Orange Pi 5B `/dev/ttyS0` + ELRS 2.4 ГГц).

Перенесено из эталона Коптера `v1.0-copter-gold` (`04.12.2026`) и адаптировано под задачи
инвентаризации склада (добавлен режим `--do shelf`).

## Подключение

* На Orange Pi 5B (UART0 → FC `SERIAL4`, 115200 бод):
  ```bash
  DRONE_FC=/dev/ttyS0 python3 fpv_handoff.py --do level
  ```
* С ноутбука по USB (автопоиск по VID:PID `1209:5741`):
  ```powershell
  py -3 real\flight\ardupilot\fpv_params.py check
  ```
  > ⚠️ Если подключён Mission Planner, он держит COM-порт — `pymavlink` упадёт с `PermissionError`. Нажмите **DISCONNECT** в Mission Planner.

## Состав утилит

| Скрипт | Назначение |
|---|---|
| `fc.py` | общий MAVLink-хелпер: `connect` (`DRONE_FC`/`SLING_FC`/USB `1209:5741`), параметры, режимы ArduCopter, `arm`/`disarm_hard`, `rc_override`/`rc_release`, `next_log`, `body_axes_ned` |
| `fc_ardupilot.py` | подтверждённый `ARM` / аварийный `DISARM` / режимы `STABILIZE`/`ALT_HOLD`/`LAND` / `--listen` по `HEARTBEAT` |
| `fpv_handoff.py` | боевой контур передачи управления **Пульт ↔ Orange Pi 5B** (`CH6` кто рулит и старт упражнения, `--go-ch 0` — `CH8` не используется; упражнения `level`, `pitch`, `roll`, `doublet`, `sine`, `climb`, `motors`, **`shelf`**) |
| `fpv_params.py` | сверка (`check`) и запись (`apply --write`) параметров FC с аппаратным замком `motor_guard` (урок `ERR-H-005`) |
| `fpv_report.py` | разбор полётных CSV-логов `fpv_*.csv` (задержка тумблера, t90, перерегулирование, дрожь, баланс моторов + автоматическая сводка `--do shelf`: высоты, паузы, потолок, потеря барометра, проверка полного перехвата 4 осей RPY) |
| `params.py` | чтение (`get`), точечная запись (`set`) и полный дамп (`dump`) параметров FC |
| `arm.py` | `check` (замечания PreArm в `STABILIZE`), `test` (взвод на стенде), `disarm` |
| `motor_test.py` | прокрутка моторов по одному ⚠️ **ВИНТЫ СНЯТЫ** (`seq`, `pwm`, `round`) |
| `ahrs_check.py` | проверка знаков крена и тангажа (`AHRS_ORIENTATION=14` на живом борту) |
| `batt_cal.py` | калибровка делителя напряжения `BATT_VOLT_MULT` по вольтметру на силовом разъёме 6S |
| `gyro_cal.py` | калибровка гироскопа + замер дрейфа курса (°/мин) по кватерниону |
| `tilt_signs.py` | пассивный замер знака стабилизации по наклонам руками ⚠️ **ВИНТЫ СНЯТЫ** |
| `dl_log.py` | скачивание (`list`/`get`/`erase`) `.BIN` логов DataFlash с FC по MAVLink |
| `rawread.py` | (на Orange Pi 5B) пассивное чтение `/dev/ttyS0` — проверка байтов и сигнатур MAVLink2 `0xfd` |
| `holdlow.py` | (на Orange Pi 5B) прижим TX `/dev/ttyS0` к нулю для поиска пада на обесточенном FC мультиметром |

## Режим инвентаризации стеллажа (`--do shelf`)

```bash
DRONE_FC=/dev/ttyS0 python3 fpv_handoff.py --do shelf \
  --shelf-top 2.5 --shelf-ceiling-margin 0.5 --shelf-climb-us 80 --shelf-pause-max 5.0
```

* Работает **только в `ALT_HOLD`** (где `ch3` задаёт вертикальную скорость: `1500` — вис, выше `1500 + THR_DZ` — подъём, ниже `1500 - THR_DZ` — спуск).
* **Полный 4-канальный перехват `(1500, 1500, thr, 1500)`:** пока управление у Pi, стики пилота полностью игнорируются; возврат пилоту — `CH6` вниз, мгновенный стоп моторов — `CH5` вниз.
* Читалка штрихкодов может ставить проход на паузу (вис на `hover_thr`), обновляя файл `/dev/shm/inventory-barcode-pause` (не дольше `--shelf-pause-max`).
* Жёсткий потолок `alt0 + --shelf-top + --shelf-ceiling-margin` принудительно переводит дрон в спуск.
* Потеря барометра (`SCALED_PRESSURE` не приходил дольше `--tel-timeout` → `alt is None`) немедленно переводит газ в безопасный вис (`hover_thr`).
* Установка службы на Orange Pi 5B: `bash real/flight/deploy/install_flight.sh --preset shelf` (предварительная проверка без правки системы: `--dry-run`).

## Порядок предполётной проверки

```bash
python3 fpv_params.py check       # сверить ключевые параметры FC (проверить живое значение ARMING_SKIPCHK=64)
python3 ahrs_check.py             # знаки наклона (нос вниз = -, крен вправо = +)
python3 arm.py check              # PreArm должен молчать
python3 fpv_handoff.py --scan     # проверить каналы пульта (CH5/CH6/CH7; CH8 не используется)
```
