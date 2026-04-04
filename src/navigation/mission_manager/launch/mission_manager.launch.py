"""
mission_manager.launch.py — Phase 0 BT Mission Manager

Launches mission_manager_node with the mission.xml BT file.
Requires full D.5 stack to be up first (SLAM + Nav2 + loop2_barcode).

Usage:
  ros2 launch mission_manager mission_manager.launch.py
  ros2 launch mission_manager mission_manager.launch.py use_sim_time:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use /clock from Gazebo simulation",
    )
    use_sim_time = LaunchConfiguration("use_sim_time")

    pkg_dir = get_package_share_directory("mission_manager")
    bt_xml = os.path.join(pkg_dir, "bt_xml", "mission.xml")
    params_file = os.path.join(pkg_dir, "config", "mission_manager_params.yaml")

    set_sim_time = SetParameter(name="use_sim_time", value=use_sim_time)

    mission_manager_node = Node(
        package="mission_manager",
        executable="mission_manager_node",
        name="mission_manager_node",
        output="screen",
        parameters=[
            params_file,
            {"bt_xml_file": bt_xml},
            {"use_sim_time": use_sim_time},
        ],
    )

    return LaunchDescription([
        use_sim_time_arg,
        set_sim_time,
        LogInfo(msg="[MissionManager] Starting BT mission orchestrator"),
        LogInfo(msg=f"[MissionManager] BT XML: {bt_xml}"),
        mission_manager_node,
    ])
