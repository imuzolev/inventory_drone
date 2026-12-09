# Прошивка и эталонные параметры FC (`v1.0-copter-gold`)

**Дата снятия эталонного слепка:** `04.12.2026` (read-only с живого борта, `DISARM`)  
**Дата переноса в `inventory_drone`:** `09.12.2026`

## Содержимое каталога

- **`arducopter.apj`** (`777 358` байт) — эталонная прошивка **ArduCopter V4.8.0-dev** под цель **`FlyFishRCF405`** (`board_id = 1226`, для штатной прошивки по USB без DFU через Mission Planner или `uploader.py`).
- **`board_info.json`** — метаданные платы и баннера (`board_id = 1226`, `ArduCopter V4.8.0-dev (e21b732a)`, `ChibiOS: 9aebaf4a`, `Frame: QUAD/BF_X`, `RCOut: DS300:1-5 PWM:6-8 NeoP:9`, порт компаньона `/dev/ttyS0`).

Эталонные файлы параметров находятся в [`../../config/`](../../config/):
- [`copter-gold.param`](../../config/copter-gold.param) — полный дамп (`1 097 / 1 097`) живого борта.
- [`copter-forward.param`](../../config/copter-forward.param) — целевые параметры квадрокоптера для сверки/применения через [`fpv_params.py`](../../ardupilot/fpv_params.py).

## Ключевые аппаратные параметры

- Плата: **SoloGood F405** → цель ArduPilot **`FlyFishRCF405`** (`board_id = 1226`).
- Рама и моторы: `FRAME_CLASS=1`, `FRAME_TYPE=12` (`BF_X`), `MOT_PWM_TYPE=5` (`DShot300`), `SERVO1..4_FUNCTION=33,34,35,36`, `AHRS_ORIENTATION=14` (`ROLL_180_YAW_270`).
- Порты: `SERIAL1=23` (ELRS RCIN), `SERIAL3=44` / `opt=4` (VTX Tramp), `SERIAL4=2` / `115` (MAVLink2 к Orange Pi 5B `/dev/ttyS0`, 115200 бод).
- Управление и питание: `RC2_REVERSED=1`, `RC5_OPTION=31` (E-Stop), `FLTMODE_CH=7` (`STABILIZE`/`ALT_HOLD`/`LAND`), `RC_OVERRIDE_TIME=0.2`, `BATT_VOLT_MULT=11.076768`.

> 🔴 Перед любой прошивкой FC или заливкой параметров обязательно **снять пропеллеры**, отключить силовую батарею (USB-питания достаточно, урок `ERR-H-005`) и сверить `board_id == 1226`.
