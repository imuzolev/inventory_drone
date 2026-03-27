"""
FAST-LIO2 SLAM launch file — Loop 3 (Relocalization).

Starts three nodes:
  1. imu_adapter_node    — PX4 SensorCombined (FRD) → sensor_msgs/Imu (FLU)
  2. fast_lio (optional) — FAST-LIO2 algorithm (requires FAST_LIO package)
  3. slam_pose_bridge_node — FAST-LIO2 Odometry → /drone/slam/pose + health

Topics:
  /fmu/out/sensor_combined   →  imu_adapter_node  →  /drone/slam/imu
  /drone/perception/lidar/filtered  ─────────────────→  fast_lio
  fast_lio  →  /Odometry  →  slam_pose_bridge_node  →  /drone/slam/pose
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, SetParameter


def generate_launch_description() -> LaunchDescription:
    # ── arguments ──────────────────────────────────────────────────────────
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use /clock from Gazebo simulation",
    )

    launch_fast_lio_arg = DeclareLaunchArgument(
        "launch_fast_lio",
        default_value="false",
        description=(
            "Set to 'true' to launch the fast_lio node (requires FAST_LIO "
            "package built in the workspace; run install_fast_lio2.sh first)"
        ),
    )

    use_sim_time = LaunchConfiguration("use_sim_time")
    launch_fast_lio = LaunchConfiguration("launch_fast_lio")

    # ── package config ─────────────────────────────────────────────────────
    pkg_dir = get_package_share_directory("fast_lio2_wrapper")
    params_file = os.path.join(pkg_dir, "config", "fast_lio2_params.yaml")

    # ── global use_sim_time ────────────────────────────────────────────────
    set_sim_time = SetParameter(name="use_sim_time", value=use_sim_time)

    # ── Node 1: IMU adapter ────────────────────────────────────────────────
    imu_adapter = Node(
        package="fast_lio2_wrapper",
        executable="imu_adapter_node",
        name="imu_adapter_node",
        output="screen",
        parameters=[
            params_file,
            {"use_sim_time": use_sim_time},
        ],
    )

    # ── Node 2: FAST-LIO2 (conditional — only when launch_fast_lio=true) ──
    fast_lio_node = Node(
        package="fast_lio",
        executable="fastlio_mapping",
        name="fast_lio_node",
        output="screen",
        parameters=[params_file, {"use_sim_time": use_sim_time}],
        condition=IfCondition(
            PythonExpression(["'", launch_fast_lio, "' == 'true'"])
        ),
    )

    # ── Node 3: SLAM pose bridge ───────────────────────────────────────────
    pose_bridge = Node(
        package="fast_lio2_wrapper",
        executable="slam_pose_bridge_node",
        name="slam_pose_bridge_node",
        output="screen",
        parameters=[
            params_file,
            {"use_sim_time": use_sim_time},
        ],
    )

    return LaunchDescription([
        use_sim_time_arg,
        launch_fast_lio_arg,
        set_sim_time,
        LogInfo(msg="[SLAM] Starting FAST-LIO2 wrapper pipeline..."),
        imu_adapter,
        fast_lio_node,
        pose_bridge,
        LogInfo(msg="[SLAM] FAST-LIO2 wrapper nodes launched."),
    ])
