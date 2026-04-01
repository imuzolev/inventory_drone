"""KPI Recorder launch file (D.4/D.5)."""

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

    output_dir_arg = DeclareLaunchArgument(
        "output_dir",
        default_value="/tmp/Drone_new_method/kpi",
        description="Directory for mission KPI CSV files",
    )
    output_dir = LaunchConfiguration("output_dir")

    kpi_node = Node(
        package="kpi_recorder",
        executable="kpi_recorder_node",
        name="kpi_recorder_node",
        parameters=[
            {"use_sim_time": use_sim_time},
            {"output_dir": output_dir},
        ],
        output="screen",
    )

    return LaunchDescription([
        use_sim_time_arg,
        output_dir_arg,
        SetParameter(name="use_sim_time", value=use_sim_time),
        LogInfo(msg="[KPIRecorder] Starting kpi_recorder_node..."),
        kpi_node,
        LogInfo(msg="[KPIRecorder] kpi_recorder_node launched."),
    ])
