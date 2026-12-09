# 3D-симуляция `inventory_drone` (Gazebo Harmonic + ArduCopter SITL)

**Обновлено:** `09.12.2026` · План и критерии: [`SIM_PLAN.md`](SIM_PLAN.md)

Симуляция в WSL Ubuntu 22.04 запускает **реальные бортовые модули** без подмены алгоритмов:
- [`real/flight/ardupilot/fpv_handoff.py`](../real/flight/ardupilot/fpv_handoff.py) (`--do shelf`, `--shelf-sections 3`, `--aruco-file`, `CH5`/`CH6`/`CH7`, `--go-ch 0`, `/dev/shm/inventory-barcode-pause`);
- [`real/flight/ardupilot/aruco_landing.py`](../real/flight/ardupilot/aruco_landing.py) и [`real/flight/ardupilot/warehouse_mission.py`](../real/flight/ardupilot/warehouse_mission.py) (многосекционный маршрут «змейкой» и визуальная посадка на ArUco);
- [`real/onboard/barcode_reader.py`](../real/onboard/barcode_reader.py) (`--source stream --input tcp://127.0.0.1:5600`, `zxing-cpp`, QR-only, `PauseMarker`);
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

## 2. Генерация текстур QR-этикеток (3 секции), ArUco-площадки и пола

Тестовый стеллаж `warehouse_rack` оформлен **только QR-кодами** (0 Code128) на всех **3 секциях × 4 ярусах × 2 паллетоместах = 24 паллетоместа (48 QR-кодов)**:
- **Схема сетки** (вид со стороны прохода `+X` на стеллаж):
  - 6 вертикальных линий `A..F` слева (`+Y`) направо (`-Y`): Секция 1 (левая) `A, B`; Секция 2 (центр) `C, D`; Секция 3 (правая) `E, F`;
  - 4 яруса `1..4` снизу вверх (`0.5 / 1.0 / 1.5 / 2.0 м`): **`A1`** — левая нижняя ячейка, **`F4`** — правая верхняя;
  - на каждом паллетоместе два QR-кода: **QR ячейки** (`^[A-Z]\d+$`, `105 мм`) на передней балке и **QR коробки** (`^[A-Z]$`, 24 уникальные буквы `A..X`, `120 мм`) на коробке строго над ячейкой (`A1↔A`, `A2↔B`, ..., `F4↔X`).
- **Стартово-посадочный маркер ArUco:** `DICT_4X4_50`, ID `0`, `0.40×0.40 м` на белом поле `0.64×0.64 м` строго в точке взлёта `(0.00, +1.60, 0.0)` напротив Секции 1; после прохода 3-й секции дрон возвращается в стартовую точку и точно садится на маркер.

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

Сетка 2×2 в `overview_quad.mp4` (`1280×720`, H.264 `yuv420p`) и `live_viewer.py`:
- верх-лево (клавиша `1`): **`ONBOARD (DV20)`** — фронтальная камера дрона с live-выделением bbox и мгновенным распознаванием каждого QR-кода (`cam_onboard.mp4`);
- верх-право (клавиша `2`): **`3RD PERSON`** — обзор всех 3 секций и зоны ArUco (`cam_3rd_person.mp4`);
- низ-лево (клавиша `3`): **`DOWNWARD (ARUCO)`** — нижняя камера дрона (`/iris_inventory/down_camera/image`) с оверлеем найденного ArUco (`cam_downward.mp4`);
- низ-право (клавиша `4`): **`TOP VIEW`** — вид сверху на весь проход и точку посадки (`cam_top.mp4`).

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
| **S3** | `s3_20261209_212135` | **GPS-denied** (`GPS_TYPE=0`, `gps_fix=0`), 3 секции «змейкой» + возврат в точку взлёта, MTF-01 + TF-Luna + ArUco | **48 / 48 QR (100%)**: **24/24 ячеек**, **24/24 коробок**, **24/24 пар `OK`** (все 3 секции и 4 яруса — `100%`) | 10/10 PASS: возврат в точку взлёта `(0.00, +1.60)` и посадка на ArUco ID=0 с ошибкой **`0.039 м` (3.9 см)**, TF-Luna медиана `1.50 м` (`min 1.43 м`), `17` пауз (`2.7 с`), `0` срывов `echo`/`rc_ok`, `18758/18758` строк 4-осевого перехвата, валидный `.xlsx` и 5 валидных MP4 (включая live QR bbox на FPV) |
