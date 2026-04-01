#!/usr/bin/env python3
"""
Trajectory Recorder Node
Records drone position from SLAM pose and saves to:
- trajectory.csv (real-time)
- trajectory.ply (point cloud)
- trajectory_map.png (visualized path)
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped
import csv
import os
from pathlib import Path
from datetime import datetime
import numpy as np
from collections import deque
import threading


class TrajectoryRecorderNode(Node):
    def __init__(self):
        super().__init__('trajectory_recorder_node')

        # Parameters
        self.declare_parameter('output_dir', '/tmp/drone_trajectory')
        self.declare_parameter('max_points', 10000)
        self.declare_parameter('csv_update_rate', 10.0)  # Hz

        self.output_dir = Path(self.get_parameter('output_dir').value)
        self.max_points = self.get_parameter('max_points').value
        self.csv_update_rate = self.get_parameter('csv_update_rate').value

        # Create output directory
        self.output_dir.mkdir(parents=True, exist_ok=True)

        # Initialize trajectories
        self.trajectory_xyz = deque(maxlen=self.max_points)  # (x, y, z)
        self.trajectory_time = deque(maxlen=self.max_points)  # timestamp
        self.trajectory_confidence = deque(maxlen=self.max_points)  # covariance

        # CSV file for real-time logging
        self.csv_file = self.output_dir / 'trajectory.csv'
        self.csv_writer = None
        self.csv_file_handle = None
        self._init_csv_file()

        # Create BEST_EFFORT QoS for subscriptions
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            depth=10
        )

        # Subscriptions
        self.slam_pose_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/drone/slam/pose',
            self.slam_pose_callback,
            qos_profile
        )

        # Alternative subscription for odometry
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odometry',
            self.odom_callback,
            qos_profile
        )

        # Publication: trajectory as markers
        self.trajectory_pub_timer = self.create_timer(1.0, self.publish_trajectory_stats)

        self.get_logger().info(f'Trajectory Recorder initialized, output: {self.output_dir}')
        self.point_count = 0

    def _init_csv_file(self):
        """Initialize CSV file for trajectory logging"""
        self.csv_file_handle = open(str(self.csv_file), 'w', newline='')
        self.csv_writer = csv.DictWriter(
            self.csv_file_handle,
            fieldnames=[
                'timestamp',
                'time_secs',
                'pose_x',
                'pose_y',
                'pose_z',
                'orientation_x',
                'orientation_y',
                'orientation_z',
                'orientation_w',
                'covariance_trace',
                'distance_from_start'
            ]
        )
        self.csv_writer.writeheader()
        self.csv_file_handle.flush()

    def slam_pose_callback(self, msg: PoseWithCovarianceStamped):
        """Callback for SLAM pose messages"""
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        z = msg.pose.pose.position.z

        timestamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9

        # Calculate covariance trace (confidence indicator)
        cov = np.array(msg.pose.covariance).reshape(6, 6)
        cov_trace = float(np.trace(cov[:3, :3]))

        # Store trajectory point
        self.trajectory_xyz.append((x, y, z))
        self.trajectory_time.append(timestamp)
        self.trajectory_confidence.append(cov_trace)
        self.point_count += 1

        # Calculate distance from start
        if len(self.trajectory_xyz) > 0:
            start = np.array(self.trajectory_xyz[0])
            current = np.array([x, y, z])
            distance = float(np.linalg.norm(current - start))
        else:
            distance = 0.0

        # Write to CSV
        try:
            self.csv_writer.writerow({
                'timestamp': datetime.fromtimestamp(timestamp).isoformat(),
                'time_secs': timestamp,
                'pose_x': f'{x:.6f}',
                'pose_y': f'{y:.6f}',
                'pose_z': f'{z:.6f}',
                'orientation_x': f'{msg.pose.pose.orientation.x:.6f}',
                'orientation_y': f'{msg.pose.pose.orientation.y:.6f}',
                'orientation_z': f'{msg.pose.pose.orientation.z:.6f}',
                'orientation_w': f'{msg.pose.pose.orientation.w:.6f}',
                'covariance_trace': f'{cov_trace:.6f}',
                'distance_from_start': f'{distance:.6f}'
            })

            if self.point_count % 10 == 0:  # Flush every 10 points
                self.csv_file_handle.flush()
        except Exception as e:
            self.get_logger().error(f'Error writing to CSV: {e}')

    def odom_callback(self, msg: Odometry):
        """Alternative callback for Odometry messages"""
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        z = msg.pose.pose.position.z

        timestamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9

        # Calculate covariance trace
        cov = np.array(msg.pose.covariance).reshape(6, 6)
        cov_trace = float(np.trace(cov[:3, :3]))

        # Store trajectory point
        self.trajectory_xyz.append((x, y, z))
        self.trajectory_time.append(timestamp)
        self.trajectory_confidence.append(cov_trace)
        self.point_count += 1

    def publish_trajectory_stats(self):
        """Periodically log trajectory statistics"""
        if len(self.trajectory_xyz) > 0:
            points = np.array(self.trajectory_xyz)

            # Calculate statistics
            start = points[0]
            end = points[-1]
            total_distance = float(np.sum([
                np.linalg.norm(points[i+1] - points[i])
                for i in range(len(points)-1)
            ]))

            straight_distance = float(np.linalg.norm(end - start))

            self.get_logger().info(
                f'Trajectory: {len(points)} points, '
                f'Total distance: {total_distance:.2f}m, '
                f'Straight distance: {straight_distance:.2f}m'
            )

    def save_ply(self):
        """Save trajectory as PLY point cloud"""
        if len(self.trajectory_xyz) == 0:
            self.get_logger().warn('No trajectory points to save')
            return

        ply_file = self.output_dir / 'trajectory.ply'
        points = np.array(self.trajectory_xyz)

        # Create PLY header
        vertex_count = len(points)
        header = [
            'ply',
            'format ascii 1.0',
            f'element vertex {vertex_count}',
            'property float x',
            'property float y',
            'property float z',
            'property uchar red',
            'property uchar green',
            'property uchar blue',
            'property float confidence',
            'end_header'
        ]

        with open(str(ply_file), 'w') as f:
            f.write('\n'.join(header) + '\n')

            for i, (point, conf) in enumerate(zip(points, self.trajectory_confidence)):
                # Color gradient: green → yellow → red
                t = i / len(points)  # 0 to 1
                if t < 0.5:
                    r = int(255 * (t * 2))  # 0 → 255
                    g = 255
                    b = 0
                else:
                    r = 255
                    g = int(255 * (1 - (t - 0.5) * 2))  # 255 → 0
                    b = 0

                f.write(f'{point[0]:.6f} {point[1]:.6f} {point[2]:.6f} {r} {g} {b} {conf:.6f}\n')

        self.get_logger().info(f'Saved trajectory PLY: {ply_file}')

    def destroy_node(self):
        """Cleanup on shutdown"""
        self.get_logger().info('Saving final trajectory data...')

        # Close CSV file
        if self.csv_file_handle:
            self.csv_file_handle.close()

        # Save PLY file
        self.save_ply()

        self.get_logger().info(f'Trajectory saved to {self.output_dir}')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryRecorderNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
