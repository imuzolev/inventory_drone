# 3D-симуляция `inventory_drone` (Gazebo Harmonic + ArduCopter SITL)

**Обновлено:** `09.12.2026` · План и критерии: [`SIM_PLAN.md`](SIM_PLAN.md)

Симуляция в WSL Ubuntu 22.04 запускает **реальные бортовые модули** без подмены алгоритмов:
- [`real/flight/ardupilot/fpv_handoff.py`](../real/flight/ardupilot/fpv_handoff.py) (`--do shelf`, `CH5`/`CH6`/`CH7`, `--go-ch 0`, `/dev/shm/inventory-barcode-pause`);
- [`real/onboard/barcode_reader.py`](../real/onboard/barcode_reader.py) (`--source stream --input tcp://127.0.0.1:5600`, `zxing-cpp`, `PauseMarker`);
- [`real/flight/ardupilot/fpv_report.py`](../real/flight/ardupilot/fpv_report.py) и [`real/report/make_report.py`](../real/report/make_report.py) (`--flight-log`).

---

## 1. Требования среды

- **WSL2 Ubuntu 22.04** (для GUI — WSLg с `DISPLAY=:0`; для `--headless` дисплей не нужен).
- **Gazebo Harmonic** (`gz sim`) + Python-биндинги `gz.transport13` / `gz.msgs10` (в лаунчере выставляется `PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python`).
- **ArduCopter SITL** и плагин **ardupilot_gazebo** (пути по умолчанию, переопределяются переменными среды):
  - `ARDUPILOT_DIR=/home/imuzolev/ardupilot` (`build/sitl/bin/arducopter`);
  - `ARDUPILOT_GZ_DIR=/home/imuzolev/ardupilot_gazebo` (`build/`).
- **Python 3 в WSL:** `pymavlink`, `numpy`, `opencv-python`, `pyyaml`, `zxing-cpp`.
- **Генерация текстур этикеток (Windows или WSL):** `reportlab`, `segno`, `pypdfium2`, `pyyaml`, `opencv-python`, `numpy`.

---

## 2. Генерация текстур этикеток и пола

Текстуры для стеллажа, калибровочного стенда и пола уже сгенерированы в репозитории. Перегенерировать их после правок [`real/print/sheets.yaml`](../real/print/sheets.yaml) можно из корня репозитория:

```powershell
# Windows (PowerShell 5.1)
py -3 sim/assets/generate_textures.py
```

Скрипт вызывает [`real/print/make_sheets.py`](../real/print/make_sheets.py), создаёт `sim/assets/print_out/{shelf.pdf,ladder.pdf,expected_codes.csv}`, рендерит этикетки в масштабе 1:1 (~12 px/мм) в `sim/models/warehouse_rack/textures/` и `sim/models/calibration_stand/textures/`, генерирует контрастный пол `sim/worlds/textures/floor_tiles.png` и обновляет `sim/assets/labels_manifest.json`.

---

## 3. Запуск симуляции (`./sim/launch_sim.sh`)

Все команды ниже выполняются из корня репозитория внутри WSL (например, `/mnt/c/CORTEXIS/inventory_drone`):

### Автоматические headless-прогоны (воспроизводимые, без GUI)

```bash
# Этап S1: базовый борт (ALT_HOLD, --do shelf, 4-осевой перехват, читалка + отчёты)
./sim/launch_sim.sh --headless

# Этап S2: GPS-denied (MTF-01 + TF-Luna, LOITER под порывом, защита < 1.0 м, удержание 1.5 м)
./sim/launch_sim.sh --s2 --headless
```

Дополнительные аргументы после флагов лаунчера пробрасываются в сценарий (`run_s1_shelf.py` / `run_s2_gps_denied.py`), например `--shelf-top 1.75` или `--out-dir sim/out/my_run`.

### Интерактивный GUI-режим (WSLg)

```bash
# Этап S1 (Gazebo GUI + SITL + gz_cam_bridge + интерактивный пульт virtual_rc.py)
./sim/launch_sim.sh

# Этап S2 (дополнительно запускает gz_sensors_bridge.py для MTF-01 и TF-Luna)
./sim/launch_sim.sh --s2
```

В GUI-режиме лаунчер поднимает SITL (`tcp:127.0.0.1:5760` / `5762` / `5763`), видеомост (`tcp://127.0.0.1:5600`) и передаёт консоль в `virtual_rc.py`. В отдельных терминалах WSL можно запустить реальный бортовой стек:

```bash
# Терминал 1 — полётный контроллер компаньона (S1: ALT_HOLD)
DRONE_FC=tcp:127.0.0.1:5762 python3 real/flight/ardupilot/fpv_handoff.py \
  --do shelf --go-ch 0 --shelf-top 1.85 --log sim/out/fpv_manual.csv

# Для S2 (LOITER + TF-Luna 1.5 м, защита < 1.0 м):
DRONE_FC=tcp:127.0.0.1:5762 python3 real/flight/ardupilot/fpv_handoff.py \
  --do shelf --go-ch 0 --take-mode loiter --dist-target 1.5 --dist-min 1.0 \
  --shelf-top 1.75 --log sim/out/fpv_s2_manual.csv

# Терминал 2 — читалка штрихкодов
python3 real/onboard/barcode_reader.py \
  --config sim/configs/barcode_reader_sim_dv20.yaml \
  --source stream --input tcp://127.0.0.1:5600 \
  --log-dir sim/out/scan_manual \
  --pause-marker /dev/shm/inventory-barcode-pause
```

> При желании прогнать автосценарий S1/S2 с видимым окном Gazebo можно запустить `python3 sim/scenarios/run_s1_shelf.py` или `python3 sim/scenarios/run_s2_gps_denied.py` напрямую без `--headless` (выставив `GZ_SIM_SYSTEM_PLUGIN_PATH` и `GZ_SIM_RESOURCE_PATH`, как в `launch_sim.sh`).

---

## 4. Интерактивный пульт `virtual_rc.py`

[`sim/bridges/virtual_rc.py`](bridges/virtual_rc.py) шлёт 8-канальный поток RC (50 Гц) в SITL по UDP `--rc-in-port 5501` с раскладкой реального пульта EdgeTX (`CH1..4` roll/pitch/thr/yaw, `CH5` ARM/DISARM, `CH6` пилот ↔ Pi, `CH7` режимы полёта, `CH8` не используется).

Команды в интерактивной консоли (`--interactive`):

| Команда | Действие |
|---|---|
| `arm` / `disarm` | `CH5` вверх (`1900`) / вниз (`1100`, со сбросом `CH3=1000`) |
| `pi` / `pilot` | `CH6` вверх (`1900`, передача Pi) / вниз (`1100`, возврат пилоту) |
| `stab` / `alt` / `loit` / `land` | `CH7` режим `STABILIZE` / `ALT_HOLD` / `LOITER` / `LAND` |
| `thr <1000..2000>` | Стик газа `CH3` (вис в `ALT_HOLD`/`LOITER` — `1500`) |
| `sticks <r> <p> <t> <y>` | Задать все 4 стика одновременно (`1000..2000`) |
| `s` / `q` | Показать текущие PWM-каналы / выход |

---

## 5. Опция `--visual-flow` (визуальный оптический поток MTF-01)

По умолчанию [`sim/bridges/gz_sensors_bridge.py`](bridges/gz_sensors_bridge.py) рассчитывает `OPTICAL_FLOW` из одометрии `/iris_inventory/odometry` и нижнего лидара `/iris_inventory/mtf01/scan`.

Флаг `--visual-flow` переключает мост на расчёт оптического потока методом фазовой корреляции (`cv2.phaseCorrelate`) по кадрам нижней камеры `/iris_inventory/mtf01/image` (`64×64`, HFOV `42°`) и контрастной плитке пола:

```bash
# В headless-прогоне S2:
./sim/launch_sim.sh --s2 --headless --visual-flow

# Или при отдельном запуске моста датчиков:
python3 sim/bridges/gz_sensors_bridge.py --mavlink tcp:127.0.0.1:5763 --visual-flow
```

---

## 6. Логи и отчёты (`sim/out/`)

Каталог `sim/out/` добавлен в `.gitignore`. Каждый запуск создаёт подкаталог `s1_<YYYYMMDD_HHMMSS>/`, `s2_<YYYYMMDD_HHMMSS>/` или `gui_<stage>_<YYYYMMDD_HHMMSS>/`:

- `fpv_0001.csv` — телеметрия `fpv_handoff.py` (в S2 включает колонку `dist_front_m`);
- `scan_logs/` — `scan_*.csv`, `scan_*_meta.json`, `scan_*_perf.csv` и кадры-доказательства `f*.jpg`;
- `inventory_report.md` — итоговая сверка `make_report.py --flight-log` против `sim/assets/print_out/expected_codes.csv`;
- `gazebo.log`, `sitl.log`, `cam_bridge.log`, `sensors_bridge.log` (в S2), `fpv_handoff.log`, `barcode_reader_stdout.log` — журналы процессов.

---

## 7. Сводка подтверждённых результатов (`09.12.2026`)

| Этап | Прогон (`sim/out/...`) | Навигация / режим | Распознано кодов | Безопасность и телеметрия |
|---|---|---|---|---|
| **S1** | `s1_20261209_192706` | `ALT_HOLD`, `--do shelf`, DV20 1080p | **14 / 16 (88%)** (QR 7/8, Code128 7/8; полки 1–3 по 100%, полка 4 — 50%) | `echo=0` срывов, `rc_ok=0` потерь, `2907/2907` строк 4-осевого перехвата (вкл. шевеление стиков пилота), `5` пауз по штрихкоду (`0.4 с`) |
| **S2** | `s2_20261209_195454` | **GPS-denied** (`GPS_TYPE=0`, `gps_fix=0`), MTF-01 + TF-Luna, `LOITER` | **16 / 16 (100%)** (QR 8/8, Code128 8/8; все 4 полки по 100%) | Все 7 критериев **PASS** (exit 0): удержание под порывом (`dx=0.20 м`, `dy=0.18 м`, `tilt=5.4°`), `1` срабатывание защиты `< 1.0 м` (`min=0.91 м`, медиана `1.43 м`, `max=2.34 м`), `8` пауз (`0.9 с`), `0` срывов `echo`/`rc_ok`, `5863/5863` строк 4-осевого перехвата (`0` нарушений) |
