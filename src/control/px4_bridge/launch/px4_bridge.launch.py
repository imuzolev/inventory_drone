"""Launch px4_bridge_node with YAML parameters."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('px4_bridge')
    config_path = os.path.join(pkg_dir, 'config', 'px4_bridge_params.yaml')

    return LaunchDescription([
        Node(
            package='px4_bridge',
            executable='px4_bridge_node',
            name='px4_bridge_node',
            parameters=[config_path],
            output='screen',
        ),
    ])
