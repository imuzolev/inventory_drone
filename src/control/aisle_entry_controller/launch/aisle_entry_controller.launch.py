"""Launch aisle_entry_controller_node with YAML parameters."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory("aisle_entry_controller")
    default_config = os.path.join(pkg_dir, "config", "aisle_entry_controller_params.yaml")

    return LaunchDescription([
        DeclareLaunchArgument(
            "config_file",
            default_value=default_config,
            description="Path to aisle_entry_controller YAML parameters",
        ),
        Node(
            package="aisle_entry_controller",
            executable="aisle_entry_controller_node",
            name="aisle_entry_controller_node",
            parameters=[LaunchConfiguration("config_file")],
            output="screen",
        ),
    ])
