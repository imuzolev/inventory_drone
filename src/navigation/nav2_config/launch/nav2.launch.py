"""
Nav2 Transit launch file — Phase 0 MVP (Task D.2)

Starts the following Nav2 nodes for global transit:
  1. map_server      — loads static warehouse_phase0.pgm
  2. planner_server  — NavFn A* global planner
  3. controller_server — DWB local controller
  4. bt_navigator    — Behavior Tree executor
  5. lifecycle_manager — manages node lifecycles

Goal: drone flies from dock (-9.5, 0) to aisle entry (-1, 0).

Usage:
  ros2 launch nav2_config nav2.launch.py
  ros2 launch nav2_config nav2.launch.py use_sim_time:=true map:=<custom_map.yaml>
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
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # ------------------------------------------------------------------
    # Package directories
    # ------------------------------------------------------------------
    nav2_config_dir = get_package_share_directory("nav2_config")
    nav2_bringup_dir = get_package_share_directory("nav2_bringup")

    # ------------------------------------------------------------------
    # Launch arguments
    # ------------------------------------------------------------------
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use /clock from Gazebo simulation",
    )

    map_arg = DeclareLaunchArgument(
        "map",
        default_value=os.path.join(
            nav2_config_dir, "maps", "warehouse_phase0.yaml"
        ),
        description="Full path to the map YAML file",
    )

    params_file_arg = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(
            nav2_config_dir, "config", "nav2_params.yaml"
        ),
        description="Full path to the Nav2 parameters YAML file",
    )

    bt_xml_arg = DeclareLaunchArgument(
        "default_bt_xml_filename",
        default_value=os.path.join(
            nav2_config_dir, "bt_xml", "navigate_to_pose.xml"
        ),
        description="Full path to the BehaviorTree XML for NavigateToPose",
    )

    autostart_arg = DeclareLaunchArgument(
        "autostart",
        default_value="true",
        description="Automatically start lifecycle nodes",
    )

    # ------------------------------------------------------------------
    # Propagate use_sim_time to ALL nodes in this launch context
    # ------------------------------------------------------------------
    set_sim_time = SetParameter(
        name="use_sim_time",
        value=LaunchConfiguration("use_sim_time"),
    )

    # ------------------------------------------------------------------
    # map_server — loads static occupancy map
    # ------------------------------------------------------------------
    map_server_node = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[
            LaunchConfiguration("params_file"),
            {
                "yaml_filename": LaunchConfiguration("map"),
                "use_sim_time": LaunchConfiguration("use_sim_time"),
            },
        ],
    )

    # ------------------------------------------------------------------
    # planner_server — NavFn A* global planner
    # ------------------------------------------------------------------
    planner_server_node = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        output="screen",
        parameters=[
            LaunchConfiguration("params_file"),
            {"use_sim_time": LaunchConfiguration("use_sim_time")},
        ],
    )

    # ------------------------------------------------------------------
    # controller_server — DWB local controller
    # ------------------------------------------------------------------
    controller_server_node = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        output="screen",
        parameters=[
            LaunchConfiguration("params_file"),
            {"use_sim_time": LaunchConfiguration("use_sim_time")},
        ],
    )

    # ------------------------------------------------------------------
    # bt_navigator — BT executor, drives NavigateToPose action
    # ------------------------------------------------------------------
    bt_navigator_node = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        name="bt_navigator",
        output="screen",
        parameters=[
            LaunchConfiguration("params_file"),
            {
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "default_bt_xml_filename": LaunchConfiguration(
                    "default_bt_xml_filename"
                ),
            },
        ],
    )

    # ------------------------------------------------------------------
    # lifecycle_manager — manages all Nav2 lifecycle nodes
    # ------------------------------------------------------------------
    lifecycle_manager_node = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        output="screen",
        parameters=[
            {
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "autostart": LaunchConfiguration("autostart"),
                "node_names": [
                    "map_server",
                    "planner_server",
                    "controller_server",
                    "bt_navigator",
                ],
            }
        ],
    )

    # ------------------------------------------------------------------
    # Assembly
    # ------------------------------------------------------------------
    return LaunchDescription(
        [
            use_sim_time_arg,
            map_arg,
            params_file_arg,
            bt_xml_arg,
            autostart_arg,
            set_sim_time,
            LogInfo(msg="[Nav2] Starting transit navigation stack..."),
            LogInfo(
                msg=[
                    "[Nav2] Map: ",
                    LaunchConfiguration("map"),
                ]
            ),
            LogInfo(
                msg=[
                    "[Nav2] BT XML: ",
                    LaunchConfiguration("default_bt_xml_filename"),
                ]
            ),
            map_server_node,
            planner_server_node,
            controller_server_node,
            bt_navigator_node,
            lifecycle_manager_node,
            LogInfo(msg="[Nav2] All 5 nodes launched — transit stack ready."),
        ]
    )
