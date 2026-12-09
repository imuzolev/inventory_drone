# 3D-симуляция `inventory_drone` (Gazebo Harmonic + ArduCopter SITL)

**Обновлено:** `09.12.2026` · План и критерии: [`SIM_PLAN.md`](SIM_PLAN.md)

Симуляция в WSL Ubuntu 22.04 запускает **реальные бортовые модули** без подмены алгоритмов:
- [`real/flight/ardupilot/fpv_handoff.py`](../real/flight/ardupilot/fpv_handoff.py) (`--do shelf`, `--shelf-mode corridor`, `--corridor-length`, `--corridor-tiers`, `--aruco-file`, `CH5`/`CH6`/`CH7`, `--go-ch 0`, маркеры паузы обеих камер);
- [`real/flight/ardupilot/aruco_landing.py`](../real/flight/ardupilot/aruco_landing.py) и [`real/flight/ardupilot/warehouse_mission.py`](../real/flight/ardupilot/warehouse_mission.py) (`CorridorShelfController` — проход вдоль двух стеллажей по 4 ярусам с разворотами 180°, `SnakeShelfController` и визуальная посадка на ArUco);
- два параллельных экземпляра [`real/onboard/barcode_reader.py`](../real/onboard/barcode_reader.py) (`--source stream --input tcp://127.0.0.1:5601` и `:5602`, `zxing-cpp`, QR-only, `PauseMarker` для левой и правой камер одновременно);
- [`real/flight/ardupilot/fpv_report.py`](../real/flight/ardupilot/fpv_report.py) и [`real/report/make_report.py`](../real/report/make_report.py) (`--flight-log`, `--xlsx`, `--mission-meta`).

---

## 1. Требования среды

- **WSL2 Ubuntu 22.04** (для GUI — WSLg с `DISPLAY=:0`; для `--headless` дисплей не нужен).
- **Gazebo Harmonic** (`gz sim`) + Python-биндинги `gz.transport13` / `gz.msgs10` (в лаунчере выставляется `PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python`).
- **ArduCopter SITL** и плагин **ardupilot_gazebo** (пути по умолчанию, переопределяются переменными среды):
  - `ARDUPILOT_DIR=/home/imuzolev/ardupilot` (`build/sitl/bin/arducopter`);
  - `ARDUPILOT_GZ_DIR=/home/imuzolev/ardupilot_gazebo` (`build/`).
- **Python 3 в WSL:** `pymavlink`, `numpy`, `opencv-python`, `pyyaml`, `zxing-cpp`, `openpyxl`.
- **Генерация текстур этикеток и ArUco (Windows или WSL):** `segno`, `opencv-python`, `numpy`, `pyyaml`, `zxing-cpp` (и `reportlab`/`pypdfium2` для `ladder.pdf`).

---

## 2. Генерация текстур QR-этикеток (двухсторонний коридор L + R), ArUco-площадки и пола

Складской коридор оформлен **с двух сторон** (только QR-коды, 0 Code128): **Левый стеллаж** (`warehouse_rack_left`, `y = +1.58 м`, нормаль `-Y`) и **Правый стеллаж** (`warehouse_rack_right`, `y = -1.58 м`, нормаль `+Y`). На каждой стороне 3 секции (`x = -1.60 / 0.00 / +1.60 м`) × 4 яруса (`0.5 / 1.0 / 1.5 / 2.0 м`) × 2 паллетоместа = **24 паллетоместа на сторону (всего 48 паллетомест = 96 QR-кодов)**:
- **Левый стеллаж (`L`):** 24 ячейки `LA1`..`LF4` (`105 мм`) на передней балке + 24 коробки `LA`..`LX` (`120 мм`) строго над своими ячейками (`LA1↔LA`, ..., `LF4↔LX`);
- **Правый стеллаж (`R`):** 24 ячейки `RA1`..`RF4` (`105 мм`) на передней балке + 24 коробки `RA`..`RX` (`120 мм`) строго над своими ячейками (`RA1↔RA`, ..., `RF4↔RX`);
- **Стартово-посадочный маркер ArUco:** `DICT_4X4_50`, ID `0`, `0.40×0.40 м` на белом поле `0.64×0.64 м` на входе в коридор строго в точке взлёта `(-2.60, 0.00, 0.0)`; дрон летит на ярусе 1 туда → разворот 180° + подъём на ярус 2 обратно → разворот 180° + подъём на ярус 3 туда → разворот 180° + подъём на ярус 4 обратно прямо над ArUco и точно садится.

Перегенерировать текстуры, `labels_manifest.json`, `expected_codes.csv` и SDF-модели:

```powershell
# Windows (PowerShell 5.1)
py -3 sim/assets/generate_textures.py ; py -3 sim/assets/build_models.py
```

---

## 3. Запуск симуляции (`./sim/launch_sim.sh`)

Все команды ниже выполняются из корня репозитория внутри WSL (например, `/mnt/c/CORTEXIS/inventory_drone`):

### Автоматические headless-прогоны (воспроизводимые, без GUI)

```bash
# Этап S1: базовый борт (ALT_HOLD, --do shelf, 4-осевой перехват, читалка + отчёты)
./sim/launch_sim.sh --headless

# Этап S2: GPS-denied (1 секция, MTF-01 + TF-Luna, LOITER под порывом, защита < 1.0 м)
./sim/launch_sim.sh --s2 --headless

# Этап S3: полный проход 3 секций «змейкой» (QR-only) + посадка по ArUco + Excel (.xlsx) + 4-камерное видео
./sim/launch_sim.sh --s3 --headless --record-video

# С записью видео + live-трансляцией для нативного окна Windows (py -3 sim/bridges/live_viewer.py --port 5610):
./sim/launch_sim.sh --s3 --headless --record-video --preview-port 5610
```

Из Windows PowerShell (живое 4-камерное окно + запись MP4 + `.xlsx`):

```powershell
.\sim\watch_s2.ps1            # полный проход 3 секций «змейкой» + посадка ArUco + Excel
.\sim\watch_s2.ps1 -S2Single  # односекционный тест S2 с порывом ветра и защитой < 1.0 м
.\sim\watch_s2.ps1 -S1        # базовый проход S1 в ALT_HOLD
```

Сетка 2×2 в `overview_quad.mp4` (`1280×720`, H.264 `yuv420p`) и `live_viewer.py` (режим `corridor`):
- верх-лево (клавиша `1`): **`LEFT CAM (QR)`** — левая бортовая камера (`/iris_inventory/cam_left/image`) с live-выделением bbox и распознаванием каждого QR (`cam_left.mp4`);
- верх-право (клавиша `2`): **`RIGHT CAM (QR)`** — правая бортовая камера (`/iris_inventory/cam_right/image`) с live-выделением bbox и распознаванием каждого QR (`cam_right.mp4`);
- низ-лево (клавиша `3`): **`DOWNWARD (ARUCO)`** — нижняя камера дрона (`/iris_inventory/down_camera/image`) с оверлеем найденного ArUco (`cam_downward.mp4`);
- низ-право (клавиша `4`): **`3RD PERSON (AISLE)`** — обзор двухстороннего коридора, разворотов на 180° и площадки ArUco (`cam_3rd_person.mp4`); отдельно пишется `cam_top.mp4`.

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
- `inventory_report.md` и `inventory_report.xlsx` — Markdown-отчёт и Excel-книга (`Инвентаризация` + `Сводка`) из `make_report.py --flight-log --xlsx`;
- `videos/` — `cam_onboard.mp4`, `cam_3rd_person.mp4`, `cam_downward.mp4`, `cam_top.mp4` и `overview_quad.mp4`;
- `gazebo.log`, `sitl.log`, `cam_bridge.log`, `sensors_bridge.log`, `aruco_bridge.log`, `fpv_handoff.log`, `barcode_reader_stdout.log` — журналы процессов.

---

## 7. Сводка подтверждённых результатов (`09.12.2026`)

| Этап | Прогон (`sim/out/...`) | Навигация / режим | Распознано кодов | Безопасность, посадка и отчётность |
|---|---|---|---|---|
| **S1** | `s1_20261209_192706` | `ALT_HOLD`, `--do shelf`, DV20 1080p | **14 / 16 (88%)** (QR 7/8, Code128 7/8; полки 1–3 по 100%, полка 4 — 50%) | `echo=0`, `rc_ok=0`, `2907/2907` строк 4-осевого перехвата, `5` пауз (`0.4 с`) |
| **S2** | `s2_20261209_195454` | **GPS-denied** (`GPS_TYPE=0`, `gps_fix=0`), MTF-01 + TF-Luna, `LOITER` | **16 / 16 (100%)** (QR 8/8, Code128 8/8; все 4 полки по 100%) | 7/7 PASS: порыв (`dx=0.20 м`, `dy=0.18 м`, `tilt=5.4°`), защита `< 1.0 м` (`min=0.91 м`, медиана `1.43 м`), `0` срывов `echo`/`rc_ok`, `5863/5863` строк 4-осевого перехвата |
| **S3** | `s3_20261209_215714` | **GPS-denied** (`GPS_TYPE=0`, `gps_fix=0`), **двухсторонний коридор L + R**, 4 яруса с разворотами 180° + ArUco, 3 камеры (`left` + `right` + `downward`), MTF-01 + TF-Luna | **96 / 96 QR (100%)**: **48/48 ячеек**, **48/48 коробок**, **48/48 пар `OK`** (Левый `24/24 = 100%`, Правый `24/24 = 100%`, все 3 секции и 4 яруса — `100%`) | 12/12 PASS: проход 4 ярусов с 3 разворотами 180°, возврат на ArUco ID=0 в точке взлёта `(-2.60, 0.00)` с ошибкой **`0.036 м` (3.6 см)**, `42` паузы (`12.4 с`), `0` срывов `echo`/`rc_ok`, `37043/37043` строк 4-осевого перехвата, валидный `.xlsx` (48 строк + разбивка L/R) и 6 валидных MP4 |
