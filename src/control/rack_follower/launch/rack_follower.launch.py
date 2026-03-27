"""Launch rack_follower_node with YAML parameters."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory("rack_follower")
    default_config = os.path.join(pkg_dir, "config", "rack_follower_params.yaml")

    return LaunchDescription([
        DeclareLaunchArgument(
            "config_file",
            default_value=default_config,
            description="Path to rack_follower YAML (e.g. rack_follower_params_c6.yaml)",
        ),
        Node(
            package="rack_follower",
            executable="rack_follower_node",
            name="rack_follower_node",
            parameters=[LaunchConfiguration("config_file")],
            output="screen",
        ),
    ])
