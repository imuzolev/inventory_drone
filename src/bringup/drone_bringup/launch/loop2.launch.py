"""
Loop 2 — Rack Follower bringup launch file.

Starts all five nodes required for autonomous aisle traversal:
  1. lidar_preprocessor      — raw PointCloud2 → filtered PointCloud2
  2. rack_follower           — filtered cloud → cmd_vel (PD wall-follower)
  3. twist_mux               — cmd_vel arbitration by priority
  4. px4_bridge              — /cmd_vel_out → PX4 TrajectorySetpoint (XRCE-DDS)
  5. aisle_entry_controller  — (optional D.3) handover Nav2 ↔ RackFollower
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter


def generate_launch_description():
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use /clock from Gazebo simulation",
    )
    use_sim_time = LaunchConfiguration("use_sim_time")

    aisle_entry_enabled_arg = DeclareLaunchArgument(
        "enable_aisle_entry_controller",
        default_value="true",
        description="Enable aisle_entry_controller (D.3) for Nav2 ↔ RackFollower handover",
    )
    aisle_entry_enabled = LaunchConfiguration("enable_aisle_entry_controller")

    rack_dir = get_package_share_directory("rack_follower")
    default_rack_cfg = os.path.join(rack_dir, "config", "rack_follower_params.yaml")
    rack_follower_config_arg = DeclareLaunchArgument(
        "rack_follower_config",
        default_value=default_rack_cfg,
        description="YAML for rack_follower_node (optional C6: rack_follower_params_c6.yaml)",
    )

    set_sim_time = SetParameter(name="use_sim_time", value=use_sim_time)

    lidar_dir = get_package_share_directory("lidar_preprocessor")
    mux_dir = get_package_share_directory("twist_mux_config")
    bridge_dir = get_package_share_directory("px4_bridge")
    aisle_dir = get_package_share_directory("aisle_entry_controller")

    lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(lidar_dir, "launch", "lidar_preprocessor.launch.py")
        ),
    )

    rack_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(rack_dir, "launch", "rack_follower.launch.py")
        ),
        launch_arguments={
            "config_file": LaunchConfiguration("rack_follower_config"),
        }.items(),
    )

    mux_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(mux_dir, "launch", "twist_mux.launch.py")
        ),
    )

    bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bridge_dir, "launch", "px4_bridge.launch.py")
        ),
    )

    aisle_entry_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(aisle_dir, "launch", "aisle_entry_controller.launch.py")
        ),
        condition=IfCondition(aisle_entry_enabled),
    )

    return LaunchDescription([
        use_sim_time_arg,
        rack_follower_config_arg,
        aisle_entry_enabled_arg,
        set_sim_time,
        LogInfo(msg="[Loop2] Starting Rack Follower pipeline (5 nodes)..."),
        lidar_launch,
        rack_launch,
        mux_launch,
        bridge_launch,
        aisle_entry_launch,
        LogInfo(msg="[Loop2] All nodes launched."),
    ])
