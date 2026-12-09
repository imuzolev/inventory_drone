# HARDWARE_SPEC.md — Актуальная спецификация железа (`inventory_drone`)

**Обновлено:** `09.12.2026` (эталонная база реального борта `v1.0-copter-gold`, подтверждено вылетами `fpv_0080`/`fpv_0081`/`fpv_0083`)  
> Дополнительные расчёты оптики DV20 для QR/Code128 и таблица перспективных датчиков (MTF-01 / TF-Luna / Livox Mid-360) также хранятся в [`real/HARDWARE.md`](real/HARDWARE.md).

---

## 1. Общая платформа

Квадрокоптер X на 9" винтах, общий физический носитель с эталонным коптером (`v1.0-copter-gold`):
- **Полётный контроллер (FC):** **SoloGood F405** (`FlyFishRCF405`, `board_id=1226`, **ArduCopter V4.8.0-dev**). Стабилизация (`STABILIZE`/`ALT_HOLD`/`LAND`), барометр, приём ELRS и `RC_CHANNELS_OVERRIDE` от компаньона по MAVLink2.
- **Бортовой компьютер:** **Orange Pi 5B** (Rockchip RK3588, eMMC, Ubuntu Jammy arm64) — полётный контур `fpv_handoff.py` (`--do shelf`) и читалка штрихкодов `barcode_reader.py`.
- **Управление:** пульт EdgeTX (TX12 Mk II / RadioMaster Pocket, ELRS 2.4 ГГц) имеет абсолютный приоритет; `CH5` — арм/дизарм, `CH6` мгновенно передаёт/забирает управление (пилот ↔ Pi), `CH7` — режимы (`STABILIZE` / `ALT_HOLD` / `LAND`), `CH8` не используется.

---

## 2. Бортовой компьютер — Orange Pi 5B

| Параметр | Актуальное значение |
|---|---|
| Плата | **Orange Pi 5B** (Rockchip RK3588, eMMC) |
| ОС | Ubuntu Jammy (arm64, ядро `6.1.99-rockchip`) |
| Сеть / SSH | `orangepi@192.168.0.59`, время `MSK (+0300)` |
| UART к FC | **`/dev/ttyS0`** (`overlays=uart0-m2` в `/boot/orangepiEnv.txt`, `115200` бод, `DRONE_FC=/dev/ttyS0`) |
| Справочные конфиги ОС | [`real/flight/deploy/op5b-reference/orangepiEnv.txt`](real/flight/deploy/op5b-reference/orangepiEnv.txt), [`fstab`](real/flight/deploy/op5b-reference/fstab) |
| Службы systemd | `inventory-handoff.service` (только `/dev/ttyS0`, `Conflicts=sling-handoff.service`) и `barcode-reader.service` (только USB-камера, `Conflicts=sling-handoff.service`) — совместимы в режиме Э4 (`--do shelf` + читалка); обе конфликтуют со `sling-handoff.service` |
| Особенность ФС | Корень `/` смонтирован с **`commit=600`** → после любой записи файлов обязательно выполнять `sync && sudo sync`. `/var/log` в zram → логи писать в `/home/orangepi/...` |
| Тепловой режим | В полёте `SoC ~69°C`, троттлинга нет |

---

## 3. Полётный контроллер (FC) и радиоуправление

| Компонент | Актуальное значение (эталон `04.12.2026`, `copter-gold.param`) |
|---|---|
| Плата FC и цель ArduPilot | **SoloGood F405** → цель **`FlyFishRCF405`**, **`board_id = 1226`** |
| Прошивка FC | **`ArduCopter V4.8.0-dev (e21b732a)`** (`ChibiOS: 9aebaf4a`, `Frame: QUAD/BF_X`, `RCOut: DS300:1-5 PWM:6-8 NeoP:9`, `IMU0: 1.0 kHz`) |
| Эталонные файлы | [`real/flight/firmware/copter/arducopter.apj`](real/flight/firmware/copter/arducopter.apj), [`real/flight/config/copter-gold.param`](real/flight/config/copter-gold.param) (`1097/1097`), [`copter-forward.param`](real/flight/config/copter-forward.param), [`board_info.json`](real/flight/config/board_info.json) |
| Рама, ориентация, ESC | `FRAME_CLASS=1`, `FRAME_TYPE=12` (`BF_X`), `AHRS_ORIENTATION=14` (`ROLL_180_YAW_270`), `MOT_PWM_TYPE=5` (`DShot300`), `SERVO1..4_FUNCTION=33,34,35,36` |
| Раскладка моторов (`motor_test`) | Тест `1→выход 2` (передний-правый CCW), `2→выход 1` (задний-правый CW), `3→выход 3` (задний-левый CCW), `4→выход 4` (передний-левый CW) |
| Порты UART на FC | `SERIAL1=23` (ELRS RX), `SERIAL3=44` / `opt=4` (VTX Tramp), `SERIAL4=2` / `115` (MAVLink2 к Orange Pi 5B `/dev/ttyS0`) |
| Логирование FC | Встроенный флеш W25Q128 16 МБ (`LOG_BACKEND_TYPE=4`), скачивание через `dl_log.py` |
| Навигация | **GPS-denied** (IMU + барометр с поролоном; GPS/компаса нет) |
| Приёмник и пульт | SpeedyBee Nano 2.4G **ExpressLRS** (CRSF) ↔ **TX12 Mk II / RadioMaster Pocket** (модель [`real/flight/config/edgetx/sling.yml`](real/flight/config/edgetx/sling.yml)) |
| Каналы тумблеров | `CH5`: арм / дизарм *(в дампе `copter-gold.param` от `04.12.2026` стояло `RC5_OPTION=31` — сверить фактическое `RC5_OPTION` на живом FC: `153` ArmDisarm / `31` E-Stop)*; `CH6`: передача управления пилот ↔ Orange Pi (`--sw-ch 6`, `>1700` Pi / `<1600` пилот); `CH7`: режимы полёта (`FLTMODE_CH=7`: `STABILIZE` / `ALT_HOLD` / `LAND`); `CH8`: **не используется** (`--go-ch 0`) |
| Ключевые параметры RC и батареи | `RC2_REVERSED=1`, `RC_OVERRIDE_TIME=0.2`, `ATC_ANGLE_MAX=30°`, `RC3 988..2011` (`hover_thr ≈ 1499`), `THR_DZ ≈ 102 мкс`, `FS_THR_ENABLE=3` (`LAND`), `BATT_VOLT_MULT=11.076768`, `BATT_LOW_VOLT=21.0`, `BATT_CRT_VOLT=19.8`; в живом `copter-gold.param` стоит `ARMING_SKIPCHK=64` (бит 6 `RC Channels` — проверить на борту) |

---

## 4. Камеры (DECXIN и DV20)

| Параметр | DECXIN USB 3.0 (штатная на OP5B) | Jieli DV20 (ZH1035H, альтернатива 1080p) |
|---|---|---|
| Идентификатор / путь | `/dev/v4l/by-id/usb-Generic_USB_Camera_20000001-video-index0` (`0bda:5883`, USB 3.0) | `/dev/video1` (USB 2.0) |
| Разрешение / FPS | MJPG `640×480` (`60 / 120 / 200 / 400 fps`; на `400 fps` фиксировались USB-отвалы — для инвентаризации использовать `60–120 fps` или `1280×720`/`1920×1080` если доступно) | `1920×1080` @ `29.7 fps` |
| Поле зрения / поворот | `HFOV 85°`, `rotate.deg: 0` (стоит прямо) | `HFOV ~52°` (1080p) / `44°` (480p), `rotate.deg: 180` (вверх ногами) |
| Задержка кадра (`cam_lag_s`) | **`0.10 с`** (измерено в полётах на OP5B) | **`0.32 с`** (измерено на OP4A) |
| Профиль читалки | [`real/onboard/barcode_reader_op5b_decxin.yaml`](real/onboard/barcode_reader_op5b_decxin.yaml) (`pause_marker.enabled: true`) | [`real/onboard/barcode_reader.yaml`](real/onboard/barcode_reader.yaml) (`pause_marker.enabled: false`; для Э4 передавать `--pause-marker`) |

> **Выбор камеры для стеллажа (аудит оптики `09.12.2026`, `real/onboard/tests/test_optics_audit.py`):** **DV20 `1920×1080`** (`1.31 px/мм` на `1.5 м`) — **основная камера для стеллажа** (уверенно читает и QR 120 мм, и Code128 1.5 мм на `1.0–1.5 м` при `0.2–0.5 м/с`). **DECXIN `640×480`** (`0.23 px/мм` на `1.5 м`) даёт **0%** чтений на `1.5–2.0 м` (QR только `≤ 1.0 м`); режим `DECXIN 1280×720` (если поддерживается в `v4l2-ctl --list-formats-ext`) годится только для **QR-only**, без Code128 1.5 мм. Подробная таблица — в [`real/HARDWARE.md`](real/HARDWARE.md) §2.

---

## 5. Силовая установка и питание

- **Моторы / винты:** 3115 650 KV (14 полюсов), пропеллеры **9"** (в помещении — обязательно с защитой винтов).
- **ESC:** Bluejay 0.21.0, 24 кГц, DShot300.
- **Батарея:** **LiPo 6S 4000 мАч** (`25.2 В` полный заряд; вылет при `≥ 24.8 В`; фейлсейф FC `LAND` на `21.0 / 19.8 В`).

---

## 6. Планируемые датчики (к покупке для автономной работы на складе)

| Очередь | Датчик | Направление | Назначение | Интеграция |
|---|---|---|---|---|
| **1** | **MicoAir MTF-01** (оптический поток + дальномер) | вниз | Удержание горизонтальной точки без GPS + точная высота у пола вместо барометра | Напрямую в ArduCopter (`FLOW_TYPE=5`, `RNGFND1_TYPE=10`, `RNGFND1_ORIENT=25`) |
| **2** | **Benewake TF-Luna** (или TFmini-S) | вперёд, на стеллаж | Логирование и удержание точной дистанции до стеллажа (`1.0–1.5 м`) | Свободный UART FC (`PRX1_TYPE=4`) или отдельный UART OP5B |
| **3** | **Livox Mid-360** (3D-лидар 360°) | круговой | Полная автономная навигация и SLAM-карта склада (Phase 1+) | Ethernet к OP5B |
