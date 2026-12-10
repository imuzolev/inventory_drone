# 3D-симуляция инвентаризации в Unreal Engine 5.2 (`factory.umap`)

**Обновлено:** `10.12.2026`

Фотореалистичная складская симуляция на базе восстановленной карты **`ue5/Blocks/Content/warehouse/maps/factory.umap`** (кирпичный склад, жёлтые стеллажи, паллеты, коробки) + плагина **Cosys-AirSim** + **ArduCopter SITL (`--model airsim`)**, запускающая **те же реальные бортовые модули `real/`**, что и Gazebo-стенд S3:
- [`real/flight/ardupilot/fpv_handoff.py`](../../real/flight/ardupilot/fpv_handoff.py) (`--do shelf --shelf-mode corridor --take-mode loiter`);
- [`real/flight/ardupilot/aruco_landing.py`](../../real/flight/ardupilot/aruco_landing.py) и [`warehouse_mission.py`](../../real/flight/ardupilot/warehouse_mission.py);
- 2× [`real/onboard/barcode_reader.py`](../../real/onboard/barcode_reader.py) (`--source stream`, `:5601` + `:5602`);
- [`real/report/make_report.py`](../../real/report/make_report.py) (`--flight-log --xlsx`) и [`sim/bridges/live_viewer.py`](../bridges/live_viewer.py).

## 1. Требования

- **Unreal Engine 5.2** (установить через Epic Games Launcher → *Unreal Engine → Library → `+` → 5.2.1* в `C:\Program Files\Epic Games\UE_5.2`).
- Восстановленный проект `ue5/Blocks/` (`Blocks.uproject` + `factory.umap` + `Content/__ExternalActors__/warehouse/` + скомпилированные `Plugins/AirSim/Binaries/Win64/UnrealEditor-AirSim.dll`).
- **WSL2 Ubuntu 22.04** с уже собранным `/home/imuzolev/ardupilot/build/sitl/bin/arducopter` и `cosysairsim`, `pymavlink`, `zxingcpp`, `openpyxl`.

## 2. Запуск (Windows PowerShell)

1. Первый прогон — замер точных координат стеллажей в `factory.umap`:
   ```powershell
   .\sim\ue5\watch_ue5.ps1 -ProbeOnly
   ```
   Сохраняет `sim/out/ue5_<stamp>/factory_layout.json` с координатами всех стеллажей и центром прохода.

2. Полный прогон инвентаризации (4 яруса, 96 QR + ArUco, 4-камерное окно Windows + запись MP4 + Excel `.xlsx`):
   ```powershell
   .\sim\ue5\watch_ue5.ps1
   ```
   Без живого окна предпросмотра (headless-запись всех 5 MP4 и отчётов):
   ```powershell
   .\sim\ue5\watch_ue5.ps1 -NoViewer
   ```
   При необходимости указать путь к UE 5.2 или смещение коридора:
   ```powershell
   .\sim\ue5\watch_ue5.ps1 -UeDir "D:\Epic Games\UE_5.2" -OriginNed "0.0,0.0,0.0" -YawOffsetDeg 0
   ```

## 3. Архитектура и подтверждённый сквозной прогон (`10.12.2026`)

- **Сцена `factory.umap` (`ue5_scene_setup.py`):** рядом со штатным восточным рядом жёлтых стеллажей (`X = 3.75`) спавнится симметричный 4-секционный западный стеллаж (`X = 0.25`, коридор шириной `3.50 м`, центр `X = 2.00`) из нативных материалов `factory.umap` (`M_yellow_metal`, `M_black_metals`, `M_old_wood`, `M_boxes/M_a1..b3`), 96 QR-этикеток (`EditorCube`, 4 физических яруса `0.65 / 1.70 / 3.12 / 4.57 м`) и площадка **ArUco ID=0** в `(2.00, -26.00)`.
- **Порядок запуска (`run_ue5_warehouse.py`):** `servo_udp2tcp.py` + `arducopter --model airsim -I1` запускаются **до** `ue5_scene_setup.py`, так как `ArduCopterApi::recvRotorControl()` в Cosys-AirSim удерживает игровой тик UE5 в lockstep до прихода servo-пакетов по UDP `9012`.
- **Мост `ue5_bridge.py`:** транслирует `OPTICAL_FLOW` + точный 3D-рейкаст 4 лазерных дальномеров по геометрии коридора (в обход самопересечения и зашитого `σ = 0.20 м` в `UnrealDistanceSensor`), компенсирует наклон нижней камеры (`compensate_aruco_tilt`) для ArUco, отдаёт `FRM1`-потоки (`<4sIIQd` с `nbytes`) двум реальным `barcode_reader.py` и пишет 5 H.264 MP4 (`overview_quad.mp4`, `cam_left.mp4`, `cam_right.mp4`, `cam_downward.mp4`, `cam_3rd_person.mp4`).
- **Эталонный прогон (`sim/out/ue5_20261210_093621`):**
  - **QR:** `96 / 96 = 100%` (ячейки `48 / 48`, коробки `48 / 48`, пары `OK` **`48 / 48 = 100%`** — Левый `24/24`, Правый `24/24`, все 4 яруса по `12/12`);
  - **Навигация:** честный GPS-denied (`GPS_TYPE=0`, `gps_fix_max=0`), 4 яруса с 3 разворотами на 180° (`239.4 с`), `33` паузы читалки (`13.4 с`);
  - **Точная посадка на ArUco ID=0:** ошибка **`0.042 м` (4.2 см)** (спуск с `4.57 м` до `~1.8 м`, визуальный захват и касание);
  - **Безопасность перехвата:** `0` срывов `echo`, `0` потерь `rc_ok`, **`61322 / 61322`** строк полного 4-осевого перехвата RPY (`0` нарушений, включая тест шевеления стиков пилота);
  - **Видео и отчёты:** 5 валидных MP4 (`ffprobe` OK), `fpv_report.txt`, `inventory_report.md` и `inventory_report.xlsx`.
