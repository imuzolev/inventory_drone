"""Launch trajectory_recorder_node."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    output_dir = LaunchConfiguration("output_dir")

    return LaunchDescription([
        DeclareLaunchArgument(
            "output_dir",
            default_value="/tmp/drone_trajectory",
            description="Directory for trajectory CSV and PLY output",
        ),

        Node(
            package="trajectory_recorder",
            executable="trajectory_recorder_node",
            name="trajectory_recorder_node",
            parameters=[{"output_dir": output_dir}],
            output="screen",
        ),
    ])
