#!/usr/bin/env python3
"""
Export Point Cloud from SLAM to PLY format
Records LiDAR point clouds during flight and saves as:
- pointcloud_combined.ply (all points)
- pointcloud_map.ply (voxelized map)
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
import numpy as np
from pathlib import Path
from datetime import datetime
import struct
import argparse
import sys

# Try to import point_cloud2 utilities, with fallback
try:
    from sensor_msgs import point_cloud2
    HAS_POINT_CLOUD2 = True
except (ImportError, ModuleNotFoundError):
    HAS_POINT_CLOUD2 = False


def read_points_fallback(msg, field_names=('x', 'y', 'z'), skip_nans=True):
    """Fallback function to read points from PointCloud2 message when point_cloud2 module is unavailable"""
    if not msg.data:
        return

    # Parse point cloud data manually
    data = msg.data
    point_step = msg.point_step
    row_step = msg.row_step

    # Get field offsets
    field_offsets = {}
    for field in msg.fields:
        field_offsets[field.name] = field.offset

    # Read points
    for i in range(msg.height * msg.width):
        point_data = data[i * point_step:(i + 1) * point_step]

        try:
            point = []
            for field_name in field_names:
                if field_name not in field_offsets:
                    point.append(0.0)
                    continue

                offset = field_offsets[field_name]
                # Assume float32 for now
                value = struct.unpack_from('f', point_data, offset)[0]

                if skip_nans and (np.isnan(value) or np.isinf(value)):
                    break

                point.append(value)

            if len(point) == len(field_names):
                yield tuple(point)
        except:
            continue


class PointCloudExporterNode(Node):
    def __init__(self, output_dir='/tmp/drone_pointcloud'):
        super().__init__('pointcloud_exporter_node')

        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)

        self.all_points = []
        self.all_colors = []
        self.point_count = 0
        self.max_points = 1000000

        # Create BEST_EFFORT QoS for point cloud subscription
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            depth=10
        )

        # Subscribe to LiDAR point cloud
        self.pointcloud_sub = self.create_subscription(
            PointCloud2,
            '/drone/perception/lidar/filtered',
            self.pointcloud_callback,
            qos_profile
        )

        # Timer for status updates
        self.status_timer = self.create_timer(5.0, self.print_status)

        self.get_logger().info(f'PointCloud Exporter initialized, output: {self.output_dir}')

    def pointcloud_callback(self, msg: PointCloud2):
        """Callback for point cloud messages"""
        try:
            # Extract points from PointCloud2 using available method
            if HAS_POINT_CLOUD2:
                points_generator = point_cloud2.read_points(
                    msg,
                    field_names=('x', 'y', 'z'),
                    skip_nans=True
                )
            else:
                points_generator = read_points_fallback(
                    msg,
                    field_names=('x', 'y', 'z'),
                    skip_nans=True
                )

            for point in points_generator:
                if self.point_count >= self.max_points:
                    self.get_logger().warn(f'Reached max points limit: {self.max_points}')
                    break

                x, y, z = point[:3]

                # Simple color based on height (Z value)
                # Blue (low) → Green (mid) → Red (high)
                z_normalized = (z + 2.0) / 4.0  # Assume Z range -2 to 2
                z_normalized = max(0, min(1, z_normalized))

                if z_normalized < 0.5:
                    # Blue to Green
                    r = 0
                    g = int(255 * (z_normalized * 2))
                    b = int(255 * (1 - z_normalized * 2))
                else:
                    # Green to Red
                    r = int(255 * ((z_normalized - 0.5) * 2))
                    g = int(255 * (1 - (z_normalized - 0.5) * 2))
                    b = 0

                self.all_points.append([x, y, z])
                self.all_colors.append([r, g, b])
                self.point_count += 1

        except Exception as e:
            self.get_logger().error(f'Error processing point cloud: {e}')

    def print_status(self):
        """Print periodic status"""
        self.get_logger().info(f'Captured {self.point_count} points')

    def save_ply(self):
        """Save point cloud as PLY file"""
        if not self.all_points:
            self.get_logger().warn('No points to save')
            return False

        points = np.array(self.all_points)
        colors = np.array(self.all_colors)

        ply_file = self.output_dir / 'pointcloud_combined.ply'

        # Create PLY header
        header = [
            'ply',
            'format ascii 1.0',
            f'element vertex {len(points)}',
            'property float x',
            'property float y',
            'property float z',
            'property uchar red',
            'property uchar green',
            'property uchar blue',
            'end_header'
        ]

        with open(str(ply_file), 'w') as f:
            f.write('\n'.join(header) + '\n')

            for point, color in zip(points, colors):
                f.write(f'{point[0]:.6f} {point[1]:.6f} {point[2]:.6f} {int(color[0])} {int(color[1])} {int(color[2])}\n')

        self.get_logger().info(f'Saved point cloud PLY: {ply_file} ({len(points)} points)')
        return True

    def save_ply_binary(self):
        """Save point cloud as binary PLY file (smaller)"""
        if not self.all_points:
            self.get_logger().warn('No points to save')
            return False

        points = np.array(self.all_points, dtype=np.float32)
        colors = np.array(self.all_colors, dtype=np.uint8)

        ply_file = self.output_dir / 'pointcloud_combined_binary.ply'

        # Create PLY header
        header = [
            'ply',
            'format binary_little_endian 1.0',
            f'element vertex {len(points)}',
            'property float x',
            'property float y',
            'property float z',
            'property uchar red',
            'property uchar green',
            'property uchar blue',
            'end_header'
        ]

        with open(str(ply_file), 'wb') as f:
            # Write header
            f.write('\n'.join(header).encode('utf-8') + b'\n')

            # Write binary data
            for point, color in zip(points, colors):
                # Write XYZ (float32 = 4 bytes each)
                f.write(struct.pack('<fff', point[0], point[1], point[2]))
                # Write RGB (uint8 = 1 byte each)
                f.write(struct.pack('<BBB', color[0], color[1], color[2]))

        file_size = ply_file.stat().st_size / (1024 * 1024)  # MB
        self.get_logger().info(
            f'Saved binary point cloud PLY: {ply_file} ({len(points)} points, {file_size:.2f}MB)'
        )
        return True

    def destroy_node(self):
        """Cleanup on shutdown"""
        self.get_logger().info('Saving point cloud...')
        self.save_ply()
        self.save_ply_binary()
        super().destroy_node()


def main(args=None):
    parser = argparse.ArgumentParser(description='Export point cloud from SLAM to PLY')
    parser.add_argument('--output-dir', type=str, default='/tmp/drone_pointcloud',
                       help='Output directory for PLY files')

    parsed_args = parser.parse_args(args[1:] if args else None)

    rclpy.init(args=args)
    node = PointCloudExporterNode(output_dir=parsed_args.output_dir)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
