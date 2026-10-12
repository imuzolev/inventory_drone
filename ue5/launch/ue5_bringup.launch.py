"""UE5 bringup — Cosys-AirSim wrapper + frame adapter + Gazebo-style static TFs.

Prereqs (start these yourself before launching):
  - Unreal Engine with Cosys-AirSim plugin in Play mode (RPC on 127.0.0.1:41451).
  - PX4 SITL running in WSL (ue5/scripts/ue5_px4_sitl.sh).
  - Python workspace sourced:
      source /opt/ros/humble/setup.bash
      source <project>/ue5/Cosys-AirSim/ros2/install/setup.bash
  - Environment (ue5/scripts/ue5_bringup.sh sets these for you):
      RMW_IMPLEMENTATION=rmw_fastrtps_cpp  (default Fast DDS profile —
          SHM for same-host + UDP discovery; no FASTRTPS_DEFAULT_PROFILES_FILE)

Outputs (Gazebo-compatible contract):
  Topics
    /drone/perception/lidar/raw/points  sensor_msgs/PointCloud2
    /drone/camera/forward/image_raw     sensor_msgs/Image
    /drone/camera/down/image_raw        sensor_msgs/Image
  TF tree
    map -> odom -> base_link -> {lidar_link, camera_forward_link,
                                 camera_down_link, camera_down_optical_frame}

Airsim_node is remapped so its /tf /tf_static traffic lands on /tf_airsim
/tf_static_airsim; the adapter selectively forwards edges to /tf with
renamed frame_ids, and the bringup publishes Gazebo-matching static
transforms directly.
"""

from __future__ import annotations

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


PROJECT_ROOT = "/mnt/c/CORTEXIS/Drone_new_method"
ADAPTER_PY = os.path.join(PROJECT_ROOT, "ue5", "nodes", "ue5_frame_adapter.py")


def _static_tf(name: str, parent: str, child: str, xyz, rpy) -> Node:
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=name,
        arguments=[
            "--x", str(xyz[0]),
            "--y", str(xyz[1]),
            "--z", str(xyz[2]),
            "--roll", str(rpy[0]),
            "--pitch", str(rpy[1]),
            "--yaw", str(rpy[2]),
            "--frame-id", parent,
            "--child-frame-id", child,
        ],
        output="log",
    )


def generate_launch_description() -> LaunchDescription:
    host_ip_arg = DeclareLaunchArgument(
        "host_ip", default_value="localhost",
        description="AirSim RPC host (usually localhost with WSL2 mirrored networking).",
    )
    host_port_arg = DeclareLaunchArgument(
        "host_port", default_value="41451",
        description="AirSim RPC port.",
    )
    img_rate_arg = DeclareLaunchArgument(
        "img_every_n_sec", default_value="0.1",
        description="Camera update period in seconds. 0.1 = 10 Hz (Gazebo contract).",
    )
    lidar_rate_arg = DeclareLaunchArgument(
        "lidar_every_n_sec", default_value="0.1",
        description="LiDAR update period in seconds. 0.1 = 10 Hz (Gazebo contract).",
    )
    ctrl_rate_arg = DeclareLaunchArgument(
        "control_every_n_sec", default_value="0.01",
        description="Odom/IMU update period in seconds. 0.01 = 100 Hz.",
    )
    publish_map_odom_arg = DeclareLaunchArgument(
        "publish_map_odom_identity", default_value="true",
        description=(
            "Publish static map->odom identity. Disable (false) once SLAM "
            "is running so slam_toolbox owns map->odom."
        ),
    )

    host_ip = LaunchConfiguration("host_ip")
    host_port = LaunchConfiguration("host_port")
    img_rate = LaunchConfiguration("img_every_n_sec")
    lidar_rate = LaunchConfiguration("lidar_every_n_sec")
    ctrl_rate = LaunchConfiguration("control_every_n_sec")
    publish_map_odom_identity = LaunchConfiguration("publish_map_odom_identity")

    airsim_node = Node(
        package="airsim_ros_pkgs",
        executable="airsim_node",
        name="airsim_node",
        output="screen",
        # Свежезагруженный UE (особенно после ребилда плагина — шейдеры,
        # World Partition) минутами держит game thread занятым: первые RPC
        # (simGetCameraInfo) ловят 60s-timeout и нода умирает (rpc::timeout →
        # abort). Respawn самолечится: после прогрева UE рестарт проходит.
        respawn=True,
        respawn_delay=5.0,
        parameters=[{
            "host_ip": host_ip,
            "host_port": host_port,
            "update_airsim_img_response_every_n_sec": img_rate,
            "update_lidar_every_n_sec": lidar_rate,
            "update_airsim_control_every_n_sec": ctrl_rate,
        }],
        remappings=[
            ("/tf", "/tf_airsim"),
            ("/tf_static", "/tf_static_airsim"),
        ],
    )

    frame_adapter = ExecuteProcess(
        cmd=["python3", ADAPTER_PY],
        name="ue5_frame_adapter",
        output="screen",
    )

    # --- Static transforms (match src/bringup/drone_bringup/launch/presentation.launch.py) ---
    # base_link -> lidar_link (LiDAR 6cm above body)
    static_lidar = _static_tf(
        "ue5_static_tf_base_to_lidar",
        "base_link", "lidar_link",
        xyz=(0.0, 0.0, 0.06), rpy=(0.0, 0.0, 0.0),
    )
    # base_link -> link (legacy alias used by some nodes)
    static_link_alias = _static_tf(
        "ue5_static_tf_base_to_link",
        "base_link", "link",
        xyz=(0.0, 0.0, 0.06), rpy=(0.0, 0.0, 0.0),
    )
    # base_link -> camera_forward_link (6cm Y, -4cm Z, -0.1 rad pitch)
    static_cam_forward = _static_tf(
        "ue5_static_tf_base_to_camera_forward",
        "base_link", "camera_forward_link",
        xyz=(0.0, 0.06, -0.04), rpy=(0.0, -0.1, 0.0),
    )
    # base_link -> camera_down_link (5cm below, pitched straight down)
    static_cam_down = _static_tf(
        "ue5_static_tf_base_to_camera_down",
        "base_link", "camera_down_link",
        xyz=(0.0, 0.0, -0.05), rpy=(0.0, 1.5708, 0.0),
    )
    # camera_down_link -> camera_down_optical_frame (ROS optical convention)
    static_cam_down_optical = _static_tf(
        "ue5_static_tf_camera_down_optical",
        "camera_down_link", "camera_down_optical_frame",
        xyz=(0.0, 0.0, 0.0), rpy=(-1.5708, 0.0, -1.5708),
    )

    # map -> odom identity (pre-SLAM). Disable once slam_toolbox is up.
    static_map_odom = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="ue5_static_tf_map_to_odom",
        arguments=[
            "--x", "0", "--y", "0", "--z", "0",
            "--roll", "0", "--pitch", "0", "--yaw", "0",
            "--frame-id", "map", "--child-frame-id", "odom",
        ],
        output="log",
        condition=IfCondition(publish_map_odom_identity),
    )

    return LaunchDescription([
        host_ip_arg,
        host_port_arg,
        img_rate_arg,
        lidar_rate_arg,
        ctrl_rate_arg,
        publish_map_odom_arg,
        LogInfo(msg="=== UE5 bringup: airsim_node + frame_adapter + Gazebo statics ==="),
        airsim_node,
        frame_adapter,
        static_lidar,
        static_link_alias,
        static_cam_forward,
        static_cam_down,
        static_cam_down_optical,
        static_map_odom,
    ])
