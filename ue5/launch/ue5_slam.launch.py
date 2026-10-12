"""UE5 SLAM launch — bringup + pc2_to_scan + scan_filter + slam_toolbox.

Это полный SLAM-стек поверх UE5 (Task 8). Топология потока данных:

    UE5 (Cosys-AirSim)
      └─ /airsim_node/PX4/lidar/points/Lidar1   (3D PC2, 32ch×720h, 10 Hz)
           │  (ue5_frame_adapter.py, rewrites frame_id=lidar_link)
           ▼
         /drone/perception/lidar/raw/points
           │  (pc2_to_scan.py, height filter ±0.3m, 720 rays, range 0.15-15 m)
           ▼
         /scan  (sensor_msgs/LaserScan, frame=base_link)
           │  (scan_level_filter.py, drops scans when |roll|>5° or |pitch|>5°)
           ▼
         /scan_filtered
           │  (scan_altitude_gate.py, UE5-only: drops scans below z=0.6 m —
           │   ground-level slice in the cluttered factory poisons the map)
           ▼
         /scan_gated
           │  (slam_toolbox async)
           ▼
         /map  (nav_msgs/OccupancyGrid) + map→odom TF

NB: /map появляется только после взлёта (первый скан проходит gate на 0.6 м).

Prereqs (стартует пользователь отдельно):
  - UE5 с Cosys-AirSim в Play (factory.umap): bash ue5/scripts/ue5_launch_game.sh
  - PX4 SITL: bash ue5/scripts/ue5_px4_sitl.sh (в tmux)

Wall-clock (use_sim_time=false) — AirSim не публикует /clock, как Gazebo.
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory  # noqa: F401
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


PROJECT_ROOT = "/mnt/c/CORTEXIS/Drone_new_method"
UE5_LAUNCH_DIR = os.path.join(PROJECT_ROOT, "ue5", "launch")
BRINGUP_LAUNCH = os.path.join(UE5_LAUNCH_DIR, "ue5_bringup.launch.py")
PC2_TO_SCAN = os.path.join(PROJECT_ROOT, "scripts", "pc2_to_scan.py")
SCAN_LEVEL_FILTER = os.path.join(PROJECT_ROOT, "scripts", "scan_level_filter.py")
SCAN_ALT_GATE = os.path.join(PROJECT_ROOT, "ue5", "nodes", "scan_altitude_gate.py")
SLAM_CONFIG = os.path.join(PROJECT_ROOT, "config", "slam_toolbox_online_async.yaml")
WALL_CLOCK_PUB = os.path.join(PROJECT_ROOT, "ue5", "nodes", "wall_clock_publisher.py")
VIZ_PUSHER = os.path.join(PROJECT_ROOT, "ue5", "nodes", "viz_pusher.py")


def generate_launch_description() -> LaunchDescription:
    host_ip_arg = DeclareLaunchArgument("host_ip", default_value="localhost")
    host_port_arg = DeclareLaunchArgument("host_port", default_value="41451")
    img_rate_arg = DeclareLaunchArgument("img_every_n_sec", default_value="0.1")
    lidar_rate_arg = DeclareLaunchArgument("lidar_every_n_sec", default_value="0.1")
    ctrl_rate_arg = DeclareLaunchArgument("control_every_n_sec", default_value="0.01")

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(BRINGUP_LAUNCH),
        launch_arguments={
            "host_ip": LaunchConfiguration("host_ip"),
            "host_port": LaunchConfiguration("host_port"),
            "img_every_n_sec": LaunchConfiguration("img_every_n_sec"),
            "lidar_every_n_sec": LaunchConfiguration("lidar_every_n_sec"),
            "control_every_n_sec": LaunchConfiguration("control_every_n_sec"),
            # SLAM будет владельцем map->odom — отключаем identity из bringup.
            "publish_map_odom_identity": "false",
        }.items(),
    )

    # /clock = wall clock @ 100 Hz. Needed because UE5 + Cosys-AirSim has no
    # /clock (Gazebo does). Downstream missions run with --use-sim-time and
    # block on missing /clock — this publishes one for them.
    wall_clock = ExecuteProcess(
        cmd=["python3", WALL_CLOCK_PUB],
        name="wall_clock_publisher",
        output="screen",
    )

    # range_max 30 (Gazebo-дефолт 15): зал factory ~35×20 м, стены с точки
    # спавна на 15-35 м — с капом 15 м срез почти пуст и карта не строится.
    pc2_to_scan = ExecuteProcess(
        cmd=["python3", PC2_TO_SCAN, "--ros-args", "-p", "range_max:=30.0"],
        name="pc2_to_scan",
        output="screen",
    )

    scan_level_filter = ExecuteProcess(
        cmd=["python3", SCAN_LEVEL_FILTER],
        name="scan_level_filter",
        output="screen",
    )

    # Altitude gate (UE5-only, Task 9): slam_toolbox получает сканы только с
    # рабочей высоты. Первый скан с пола в заставленном складе давал карту-блоб
    # без свободных клеток → explore завершался без движения.
    # 07.07.26: порог теперь в метрах НАД ЗАЩЁЛКНУТОЙ стартовой высотой
    # (ground-latch в самой ноде) — ноль odom-высоты это точка спавна AirSim
    # (Z=-1 в settings → пол на z≈-0.85), абсолютный порог ловил рассинхрон.
    # Старая калибровка «1.2 абс.» делалась до патча самопопаданий лидара
    # (511/720 лучей в раму) — «кольцо диванов» было в основном им.
    # 1.0 м AGL: ниже среза крейсерской высоты миссии (~1.3-1.4 физ. при
    # EKF-цели 2.0), выше пола/мебели.
    scan_alt_gate = ExecuteProcess(
        cmd=["python3", SCAN_ALT_GATE, "--ros-args", "-p", "min_altitude_m:=1.0"],
        name="scan_altitude_gate",
        output="screen",
    )

    # slam_toolbox в async-режиме. YAML имеет use_sim_time=true зашитый для
    # Gazebo — перекрываем wall-clock, так как AirSim не публикует /clock.
    # scan_topic перекрыт на /scan_gated (выход altitude gate).
    # UE5-override вставки сканов: по времени (2 Гц), не по travel — дрон
    # ждёт первые фронтиры в hover, а Gazebo-дефолт minimum_travel_distance
    # 0.15 замораживал карту на единственном скане.
    slam_toolbox = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        parameters=[
            SLAM_CONFIG,
            {
                "use_sim_time": False,
                "scan_topic": "/scan_gated",
                "minimum_travel_distance": 0.0,
                "minimum_travel_heading": 0.0,
                "minimum_time_interval": 0.5,
                # соответствует range_max=30 у pc2_to_scan (стены зала 15-35 м)
                "max_laser_range": 30.0,
            },
        ],
        output="screen",
    )

    # Бортовой TCP-пушер визуализации (S6): камеры/карта/скан/статус →
    # ue5_viewer.py на Windows (одно окно 2×2). Без подключённого viewer'а
    # просто слушает 0.0.0.0:9017 — безвреден.
    viz_pusher = ExecuteProcess(
        cmd=["python3", VIZ_PUSHER],
        name="viz_pusher",
        output="screen",
    )

    return LaunchDescription([
        host_ip_arg,
        host_port_arg,
        img_rate_arg,
        lidar_rate_arg,
        ctrl_rate_arg,
        LogInfo(msg="=== UE5 SLAM stack: wall-clock + bringup + pc2_to_scan + scan_filter + alt_gate + slam_toolbox + viz_pusher ==="),
        wall_clock,
        bringup,
        pc2_to_scan,
        scan_level_filter,
        scan_alt_gate,
        slam_toolbox,
        viz_pusher,
    ])
