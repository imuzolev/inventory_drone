"""
Presentation launch — SLAM-стек без визуализационных окон.

Клон explore.launch.py, но БЕЗ:
  • rviz2 (запускается отдельно через scripts/present.sh с presentation.rviz)
  • triptych_viz (лишнее matplotlib-окно)
  • camera_viz (лишнее OpenCV-окно)
  • gt_world_publisher (нужен только для triptych)

Остальное — идентично explore.launch.py: SLAM, TF-цепочка, twist_mux,
px4-VIO, aruco-детектор, scan-filter.

Usage:
  # T1: bash scripts/start_all_explore.sh simple_room
  # T2: ros2 launch /mnt/c/CORTEXIS/Drone_new_method/src/bringup/drone_bringup/launch/presentation.launch.py
  # T3: ros2 run rviz2 rviz2 -d config/presentation.rviz
Либо всё разом: bash scripts/present.sh
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time", default_value="true",
        description="Use /clock from Gazebo simulation",
    )
    use_sim_time = LaunchConfiguration("use_sim_time")
    set_sim_time = SetParameter(name="use_sim_time", value=use_sim_time)

    project_root = "/mnt/c/CORTEXIS/Drone_new_method"
    project_config = os.path.join(project_root, "config")

    slam_config = os.path.join(project_config, "slam_toolbox_online_async.yaml")
    aruco_config = os.path.join(
        get_package_share_directory("aruco_detector"),
        "config", "aruco_detector.yaml",
    )

    scan_filter_node = ExecuteProcess(
        cmd=["python3", os.path.join(project_root, "scripts", "scan_level_filter.py")],
        output="screen",
    )

    slam_toolbox_node = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        parameters=[slam_config],
        output="screen",
    )

    gt_tf_node = ExecuteProcess(
        cmd=["python3", os.path.join(project_root, "scripts", "gt_to_tf.py")],
        output="screen",
    )
    gt_vio_node = ExecuteProcess(
        cmd=["python3", os.path.join(project_root, "scripts", "gt_to_px4_vio.py")],
        output="screen",
    )
    # Drone icon is rendered directly in RViz2 by the
    # drone_icon_rviz_plugin/DroneIconDisplay (configured in presentation.rviz).
    # No publisher node is required — the plugin reads the PNG from disk and
    # follows base_link via TF.

    mux_dir = get_package_share_directory("twist_mux_config")
    twist_mux_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(mux_dir, "launch", "twist_mux.launch.py")
        ),
    )

    static_tf_lidar = Node(
        package="tf2_ros", executable="static_transform_publisher",
        name="static_tf_base_to_link",
        arguments=["--x", "0", "--y", "0", "--z", "0.06",
                   "--roll", "0", "--pitch", "0", "--yaw", "0",
                   "--frame-id", "base_link", "--child-frame-id", "link"],
    )
    static_tf_lidar_link = Node(
        package="tf2_ros", executable="static_transform_publisher",
        name="static_tf_base_to_lidar_link",
        arguments=["--x", "0", "--y", "0", "--z", "0.06",
                   "--roll", "0", "--pitch", "0", "--yaw", "0",
                   "--frame-id", "base_link", "--child-frame-id", "lidar_link"],
    )
    static_tf_camera_down = Node(
        package="tf2_ros", executable="static_transform_publisher",
        name="static_tf_base_to_camera_down",
        arguments=["--x", "0", "--y", "0", "--z", "-0.05",
                   "--roll", "0", "--pitch", "1.5708", "--yaw", "0",
                   "--frame-id", "base_link", "--child-frame-id", "camera_down_link"],
    )
    static_tf_camera_down_optical = Node(
        package="tf2_ros", executable="static_transform_publisher",
        name="static_tf_camera_down_optical",
        arguments=["--x", "0", "--y", "0", "--z", "0",
                   "--roll", "-1.5708", "--pitch", "0", "--yaw", "-1.5708",
                   "--frame-id", "camera_down_link",
                   "--child-frame-id", "camera_down_optical_frame"],
    )
    static_tf_camera_forward = Node(
        package="tf2_ros", executable="static_transform_publisher",
        name="static_tf_base_to_camera_forward",
        arguments=["--x", "0", "--y", "0.06", "--z", "-0.04",
                   "--roll", "0", "--pitch", "-0.1", "--yaw", "0",
                   "--frame-id", "base_link", "--child-frame-id", "camera_forward_link"],
    )

    aruco_node = Node(
        package="aruco_detector", executable="aruco_detector_node",
        name="aruco_detector_node", parameters=[aruco_config],
        output="screen",
    )

    known_map_view_node = ExecuteProcess(
        cmd=["python3", os.path.join(project_root, "scripts", "known_map_view.py")],
        output="screen",
    )

    slam_map_view_node = ExecuteProcess(
        cmd=["python3", os.path.join(project_root, "scripts", "slam_map_view.py")],
        output="screen",
    )

    return LaunchDescription([
        use_sim_time_arg,
        set_sim_time,
        LogInfo(msg="=== Presentation stack: SLAM only, no visualisation windows ==="),
        static_tf_lidar,
        static_tf_lidar_link,
        static_tf_camera_down,
        static_tf_camera_down_optical,
        static_tf_camera_forward,
        aruco_node,
        scan_filter_node,
        slam_toolbox_node,
        gt_tf_node,
        gt_vio_node,
        twist_mux_launch,
        known_map_view_node,
        slam_map_view_node,
    ])
