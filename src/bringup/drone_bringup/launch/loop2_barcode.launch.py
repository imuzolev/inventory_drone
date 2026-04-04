"""
Loop 2 + perception — Rack follower pipeline + barcode scanner + scan_policy_fsm.

Includes loop2 (lidar_preprocessor, rack_follower, twist_mux, px4_bridge) and
barcode_scanner.launch.py (barcode_scanner_node + scan_policy_fsm_node).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
)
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

    set_sim_time = SetParameter(name="use_sim_time", value=use_sim_time)

    bringup_dir = get_package_share_directory("drone_bringup")
    barcode_dir = get_package_share_directory("barcode_scanner")
    rack_dir = get_package_share_directory("rack_follower")
    default_rack_cfg = os.path.join(rack_dir, "config", "rack_follower_params.yaml")

    rack_follower_config_arg = DeclareLaunchArgument(
        "rack_follower_config",
        default_value=default_rack_cfg,
        description="YAML for rack_follower_node (C6: rack_follower_params_c6.yaml)",
    )
    rack_follower_config = LaunchConfiguration("rack_follower_config")

    aisle_entry_enabled_arg = DeclareLaunchArgument(
        "enable_aisle_entry_controller",
        default_value="true",
        description="Enable aisle_entry_controller (D.3) for Nav2 ↔ RackFollower handover",
    )
    aisle_entry_enabled = LaunchConfiguration("enable_aisle_entry_controller")

    loop2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, "launch", "loop2.launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "rack_follower_config": rack_follower_config,
            "enable_aisle_entry_controller": aisle_entry_enabled,
        }.items(),
    )

    scan_side_arg = DeclareLaunchArgument(
        "scan_side",
        default_value="BOTH",
        description="Scan side: L, R, or BOTH",
    )
    scan_side = LaunchConfiguration("scan_side")

    barcode_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(barcode_dir, "launch", "barcode_scanner.launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "scan_side": scan_side,
        }.items(),
    )

    return LaunchDescription([
        use_sim_time_arg,
        scan_side_arg,
        rack_follower_config_arg,
        aisle_entry_enabled_arg,
        set_sim_time,
        LogInfo(msg="[Loop2+Barcode] Rack follower + barcode_scanner + scan_policy_fsm…"),
        loop2_launch,
        barcode_launch,
        LogInfo(msg="[Loop2+Barcode] All nodes launched."),
    ])
