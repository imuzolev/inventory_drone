"""
Explore launch — SLAM mapping stack.

Starts nodes for autonomous exploration and 2D map building:
  1. pc2_to_scan.py             — PointCloud2 → LaserScan (2D slice)
  2. slam_toolbox               — online async SLAM → /map + TF map→odom
  3. px4_bridge                 — PX4 odometry → TF odom→base_link + cmd_vel→PX4
  4. twist_mux                  — velocity arbitration
  5. static TF                  — base_link → lidar_link (sensor offset)

Usage:
  # Terminal 1: bash scripts/start_all_explore.sh
  # Terminal 2: ros2 launch drone_bringup explore.launch.py
  # Terminal 3: python3 scripts/explore_mission.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use /clock from Gazebo simulation",
    )
    record_arg = DeclareLaunchArgument(
        "record", default_value="true",
        description="Record triptych to recordings/triptych_<ts>.mp4",
    )
    use_sim_time = LaunchConfiguration("use_sim_time")
    record_flag = LaunchConfiguration("record")
    set_sim_time = SetParameter(name="use_sim_time", value=use_sim_time)

    # --- Config paths ---
    project_config = os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(
            os.path.dirname(os.path.dirname(os.path.dirname(
                os.path.abspath(__file__)
            )))
        ))),
        "config",
    )
    project_root = os.path.dirname(project_config)

    slam_config = os.path.join(project_config, "slam_toolbox_online_async.yaml")
    rviz_config = os.path.join(project_config, "explore_viz.rviz")
    aruco_config = os.path.join(
        get_package_share_directory("aruco_detector"),
        "config", "aruco_detector.yaml",
    )

    # --- Nodes ---

    # 1. (REMOVED) pc2_to_scan — gz bridge now publishes /scan directly from
    #    the LaserScan output of the lidar_2d_v2 sensor (see launch_sim_explore.sh).

    # 1b. scan_level_filter — drop scans when drone is tilted (anti-mush)
    scan_filter_node = ExecuteProcess(
        cmd=["python3", os.path.join(project_root, "scripts", "scan_level_filter.py")],
        output="screen",
    )

    # 2. slam_toolbox — online async SLAM
    slam_toolbox_node = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        parameters=[slam_config],
        output="screen",
    )

    # 3. gt_to_tf — broadcast odom→base_link from Gazebo ground truth (ENU/FLU),
    #    bypassing PX4 EKF which is unstable under GT visual-odometry injection.
    gt_tf_node = ExecuteProcess(
        cmd=["python3", os.path.join(project_root, "scripts", "gt_to_tf.py")],
        output="screen",
    )

    # 3b. gt_to_px4_vio — inject GT pose into PX4 EKF as visual odometry.
    #     Without this, PX4 EKF never converges (xy_valid=False) and OFFBOARD
    #     mode cannot arm/fly. Required for SITL in featureless worlds.
    gt_vio_node = ExecuteProcess(
        cmd=["python3", os.path.join(project_root, "scripts", "gt_to_px4_vio.py")],
        output="screen",
    )

    # 4. twist_mux — velocity arbitration
    mux_dir = get_package_share_directory("twist_mux_config")
    twist_mux_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(mux_dir, "launch", "twist_mux.launch.py")
        ),
    )

    # 5. Static TF: base_link → link AND base_link → lidar_link
    #    (LiDAR is 6cm above base_link; Gazebo LaserScan uses frame "lidar_link")
    static_tf_lidar = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_tf_base_to_link",
        arguments=[
            "--x", "0", "--y", "0", "--z", "0.06",
            "--roll", "0", "--pitch", "0", "--yaw", "0",
            "--frame-id", "base_link",
            "--child-frame-id", "link",
        ],
    )
    static_tf_lidar_link = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_tf_base_to_lidar_link",
        arguments=[
            "--x", "0", "--y", "0", "--z", "0.06",
            "--roll", "0", "--pitch", "0", "--yaw", "0",
            "--frame-id", "base_link",
            "--child-frame-id", "lidar_link",
        ],
    )
    # Down camera frame: mounted at base_link -0.05 m in Z, optical axis -Z
    # (in SDF: pose=0 0 -0.05 0 1.5708 0 → pitch +90°). The optical convention
    # (z forward = +body-down) is handled inside the detector; the TF below is
    # just the link placement so tf2 can transform poses into base_link.
    static_tf_camera_down = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_tf_base_to_camera_down",
        arguments=[
            "--x", "0", "--y", "0", "--z", "-0.05",
            "--roll", "0", "--pitch", "1.5708", "--yaw", "0",
            "--frame-id", "base_link",
            "--child-frame-id", "camera_down_link",
        ],
    )
    # ROS optical frame for the down camera (z forward along view, x right, y down).
    # Gazebo sensor frame (x forward, y left, z up) → optical: roll=-pi/2, yaw=-pi/2
    static_tf_camera_down_optical = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_tf_camera_down_optical",
        arguments=[
            "--x", "0", "--y", "0", "--z", "0",
            "--roll", "-1.5708", "--pitch", "0", "--yaw", "-1.5708",
            "--frame-id", "camera_down_link",
            "--child-frame-id", "camera_down_optical_frame",
        ],
    )
    static_tf_camera_forward = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_tf_base_to_camera_forward",
        arguments=[
            "--x", "0", "--y", "0.06", "--z", "-0.04",
            "--roll", "0", "--pitch", "-0.1", "--yaw", "0",
            "--frame-id", "base_link",
            "--child-frame-id", "camera_forward_link",
        ],
    )

    # ArUco detector — publishes dock marker pose for precision landing
    aruco_node = Node(
        package="aruco_detector",
        executable="aruco_detector_node",
        name="aruco_detector_node",
        parameters=[aruco_config],
        output="screen",
    )

    # 6. RViz2 with explore visualization config
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config],
        output="screen",
    )

    # 7. gt_world_publisher — static GT geometry for triptych panel 1
    gt_world_node = ExecuteProcess(
        cmd=["python3", os.path.join(project_root, "scripts", "gt_world_publisher.py"),
             "--world", "simple_room"],
        output="screen",
    )

    # 8. triptych_viz — 3-panel visualizer (auto-launched, records by default)
    triptych_node = ExecuteProcess(
        cmd=["python3", os.path.join(project_root, "scripts", "triptych_viz.py"),
             "--record"],
        output="screen",
        condition=None,  # always run; --record honors record_arg via wrapper below
    )

    # 9. camera_viz — single OpenCV window with down + forward camera feeds
    camera_viz_node = ExecuteProcess(
        cmd=["python3", os.path.join(project_root, "scripts", "camera_viz.py")],
        output="screen",
    )

    return LaunchDescription([
        use_sim_time_arg,
        record_arg,
        set_sim_time,
        LogInfo(msg="=== Explore Stack: SLAM mapping mode ==="),
        static_tf_lidar,
        static_tf_lidar_link,
        static_tf_camera_down,
        static_tf_camera_down_optical,
        static_tf_camera_forward,
        aruco_node,
        scan_filter_node,
        slam_toolbox_node,
        gt_tf_node,
        gt_vio_node,
        twist_mux_launch,
        rviz_node,
        gt_world_node,
        triptych_node,
        camera_viz_node,
    ])
