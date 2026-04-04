"""
D.5 Full Mission launch — Nav2 transit + aisle scan + return to dock.

Starts the complete stack for one aisle inventory mission:
  1. SLAM (fast_lio2_wrapper)     — localization (Loop 3)
  2. Nav2 (nav2_config)           — global transit dock→aisle entry
  3. Loop2 + Barcode              — rack_follower + barcode_scanner + scan_policy_fsm
     └─ aisle_entry_controller    — handover Nav2 ↔ RackFollower (always enabled)
  4. KPI Recorder (kpi_recorder)  — records metrics, writes CSV on mission DONE

Mission sequence (automated):
  dock (-9.5, 0) ──Nav2──→ entry zone (-2.5, 0)
    → ENTRY_ZONE: cancel Nav2, activate RackFollower
    → RACK_FOLLOWING: scan_policy_fsm reads barcodes
    → EXIT_ZONE: deactivate RackFollower, resume Nav2
    → RETURN_TO_DOCK: Nav2 back to (-9.5, 0)
    → MISSION_COMPLETE: kpi_recorder finalizes CSV

Usage:
  ros2 launch drone_bringup d5_full_mission.launch.py
  ros2 launch drone_bringup d5_full_mission.launch.py use_sim_time:=true scan_side:=L

After launch, send initial Nav2 goal (aisle entry):
  ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \\
    "{pose: {header: {frame_id: map}, pose: {position: {x: -1.0, y: 0.0, z: 0.0},
      orientation: {w: 1.0}}}}"
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter


def generate_launch_description():
    # ── arguments ─────────────────────────────────────────────────────────────
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use /clock from Gazebo simulation",
    )
    scan_side_arg = DeclareLaunchArgument(
        "scan_side",
        default_value="BOTH",
        description="Aisle side to scan: L, R, or BOTH",
    )
    kpi_output_dir_arg = DeclareLaunchArgument(
        "kpi_output_dir",
        default_value="/tmp/Drone_new_method/kpi",
        description="Directory for mission KPI CSV files",
    )
    launch_fast_lio_arg = DeclareLaunchArgument(
        "launch_fast_lio",
        default_value="false",
        description=(
            "Set to 'true' to launch fastlio_mapping node "
            "(requires FAST_LIO built via install_fast_lio2.sh)"
        ),
    )

    use_sim_time = LaunchConfiguration("use_sim_time")
    scan_side = LaunchConfiguration("scan_side")
    kpi_output_dir = LaunchConfiguration("kpi_output_dir")
    launch_fast_lio = LaunchConfiguration("launch_fast_lio")

    # Propagate use_sim_time globally
    set_sim_time = SetParameter(name="use_sim_time", value=use_sim_time)

    # ── package directories ────────────────────────────────────────────────────
    bringup_dir = get_package_share_directory("drone_bringup")
    slam_dir = get_package_share_directory("fast_lio2_wrapper")
    nav2_dir = get_package_share_directory("nav2_config")
    kpi_dir = get_package_share_directory("kpi_recorder")

    # ── 1. SLAM (fast_lio2_wrapper) ────────────────────────────────────────────
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_dir, "launch", "fast_lio2.launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "launch_fast_lio": launch_fast_lio,
        }.items(),
    )

    # ── 2. Nav2 transit stack ──────────────────────────────────────────────────
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_dir, "launch", "nav2.launch.py")
        ),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
    )

    # ── 3. Loop2 + Barcode (rack_follower + barcode_scanner + aisle_entry) ─────
    loop2_barcode_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, "launch", "loop2_barcode.launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "scan_side": scan_side,
            "enable_aisle_entry_controller": "true",
        }.items(),
    )

    # ── 4. KPI Recorder ───────────────────────────────────────────────────────
    kpi_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(kpi_dir, "launch", "kpi_recorder.launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "output_dir": kpi_output_dir,
        }.items(),
    )

    # Delay SLAM+Nav2 slightly to let Gazebo/PX4 settle
    slam_delayed = TimerAction(period=3.0, actions=[slam_launch])
    nav2_delayed = TimerAction(period=5.0, actions=[nav2_launch])

    return LaunchDescription([
        # Args
        use_sim_time_arg,
        scan_side_arg,
        kpi_output_dir_arg,
        launch_fast_lio_arg,
        set_sim_time,

        LogInfo(msg="[D.5] Starting full mission stack: SLAM + Nav2 + Loop2+Barcode + KPI"),

        # Perception + control stack (start immediately)
        loop2_barcode_launch,

        # SLAM (slight delay — wait for LiDAR topic to be up)
        slam_delayed,

        # Nav2 (after SLAM is ready)
        nav2_delayed,

        # KPI recorder
        kpi_launch,

        LogInfo(msg="[D.5] All nodes launched. Send Nav2 goal to begin mission:"),
        LogInfo(
            msg='ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose '
                '"{pose: {header: {frame_id: map}, pose: {position: {x: -1.0, y: 0.0, z: 0.0},'
                ' orientation: {w: 1.0}}}}"'
        ),
    ])
