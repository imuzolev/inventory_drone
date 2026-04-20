# AirSim settings.json — notes

Текущий `settings.json` в папке проекта — заготовка для **Task 4** (PX4 SITL + AirSim bridge). AirSim ищет настройки в порядке:

1. `-settings="<path>"` аргумент командной строки
2. `settings.json` рядом с .uproject (текущее место)
3. `%USERPROFILE%/Documents/AirSim/settings.json`

## Что уже соответствует нашему Gazebo x500 контракту

- **LiDAR:** 32 канала × 720 points/rev × 10 Hz = 230400 pt/s, range 40 м, вертикальный FOV ±15° — **соответствует** `simulation/models/x500_warehouse/model.sdf`.
- **LiDAR позиция:** `Z=-0.06` (AirSim NED = 0.06 м над base в ENU) — совпадает с Gazebo `<pose>0 0 0.06</pose>`.
- **Camera forward:** 320×240, pitch -5.73° (≈ -0.1 rad) — совпадает с Gazebo.
- **Camera down:** 320×240, pitch -90° — совпадает.

## Что НУЖНО подправить в Task 4 (PX4 bridge)

- `ControlIp: "remote"` — при WSL2 mirrored networking обычно работает, иначе подставить IP WSL (`wsl hostname -I` в Windows).
- `LocalHostIp: "127.0.0.1"` — IP Windows-хоста для AirSim, оставить если WSL mirrored.
- `TcpPort: 4560` — стандартный порт MAVLink для PX4 SITL в AirSim. Уточнить по `docs/px4_sitl_wsl2.md` Cosys-AirSim.
- `OriginGeopoint` + `Parameters.LPE_LAT/LON` — home point Redmond по умолчанию; если нужно переопределить под карту `factory` — поменять.

## Что НУЖНО подправить в Task 6 (topic/frame remap)

- Имена сенсоров (`Lidar1`, `forward`, `down`) определят имена ROS 2 топиков от `airsim_node`. Например, LiDAR будет `/airsim_node/PX4/Lidar1/points`, камера `/airsim_node/PX4/forward/Scene`. Task 6 добавит remap на `/drone/perception/lidar/raw`, `/drone/camera/forward/image_raw`, `/drone/camera/down/image_raw`.
- Оси AirSim NED ↔ ROS ENU — разница будет учтена в airsim_node конфиге (опция `world_frame_id`/`odom_frame_id` в CycloneDDS + static_tf).

## Legacy

- Старые Microsoft AirSim settings для SimpleFlight + 16-канальный LiDAR сохранены в `settings.json.legacy` (рядом в этой же папке). Можно удалить после первого успешного полёта в Task 4.
