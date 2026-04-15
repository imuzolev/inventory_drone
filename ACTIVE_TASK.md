# ACTIVE TASK: ArUco precision landing + map visualization

## Статус: DONE — 2026-04-15

## Что сделано

### 🟢 Блокер решён: `aruco_dock` теперь появляется в мире Gazebo
- **Корневая причина:** `PX4_GZ_WORLD=simple_room` заставлял PX4 грузить собственный
  `/home/imuzolev/PX4-Autopilot/Tools/simulation/gz/worlds/simple_room.sdf`, а не
  наш проектный файл с `<include aruco_dock>`.
- **Фикс:** симлинк
  `~/PX4-Autopilot/Tools/simulation/gz/worlds/simple_room.sdf →
  /mnt/c/CORTEXIS/Drone_new_method/simulation/worlds/simple_room.sdf`
  (оригинал PX4 сохранён как `simple_room.sdf.bak`).
- Теперь в `gz topic /world/simple_room/pose/info` entity `aruco_dock` присутствует.

### 🟢 Маркер на карте RViz
- `scripts/gt_world_publisher.py`: в `build_simple_room()` добавлены
  циановый квадрат 0.5×0.5 м и жёлтый ring на (3, 3) в namespace `aruco_dock`.
- Виден на RViz/map всегда, независимо от того, смотрит ли камера вниз.

### 🟢 Пост-landing "хаотичный полёт"
- **Корневая причина:** `scripts/explore_mission.py:1000` после `_precision_land()`
  делал `self._set_cmd(0.0, 0.0, self._alt_vd())` — это команда
  набрать `self._altitude` (=1.0 м), что боролось с уже отправленным `NAV_LAND`.
- **Фикс:** заменено на `self._set_cmd(0.0, 0.0, 0.0)` + коммент-предупреждение.

## Проверено в Gazebo (2026-04-15, mission 10:29–10:41)
- RTH: `home reached, dist=0.50`, карта сохранена в `maps/explored_20260415_104004/`.
- Precision landing: `aruco_detector` сразу увидел маркер, lat_err 44.7 см → 1.6 см,
  спуск до agl≈0.4 м, затем `VEHICLE_CMD_NAV_LAND` отправлен, PX4 принял LAND.
- Никаких "хаотичных" движений после этого — поведение чистое.

## Артефакты
- Симлинк: `~/PX4-Autopilot/Tools/simulation/gz/worlds/simple_room.sdf`
- Backup: `...simple_room.sdf.bak`
- Карта: `maps/explored_20260415_104004/map.{pgm,yaml}`

## Следующие задачи (не в этом таске)
- Проверить precision landing на несколько прогонов подряд (regression).
- Добавить счётчик успешных landings в KPI recorder.
