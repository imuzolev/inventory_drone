#!/usr/bin/env python3
"""
Manual PointCloud2 → LaserScan converter.
Replaces pointcloud_to_laserscan node which has MessageFilter/TF issues in sim.
Subscribes to 3D PointCloud2, projects to 2D LaserScan.

Vectorised with numpy: the pure-Python per-point loop was ~18% CPU for the
32x720 Velodyne model and caused slam_toolbox to starve (~0.2 Hz /scan).
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import LaserScan, PointCloud2


class Pc2ToScan(Node):
    def __init__(self) -> None:
        super().__init__("pc2_to_scan")

        # Parameters
        self.declare_parameter("min_height", -0.3)
        self.declare_parameter("max_height", 0.3)
        self.declare_parameter("range_min", 0.15)
        self.declare_parameter("range_max", 15.0)
        self.declare_parameter("num_rays", 720)

        self.min_height = self.get_parameter("min_height").value
        self.max_height = self.get_parameter("max_height").value
        self.range_min = self.get_parameter("range_min").value
        self.range_max = self.get_parameter("range_max").value
        self.num_rays = self.get_parameter("num_rays").value

        self.angle_min = -math.pi
        self.angle_max = math.pi
        self.angle_increment = (self.angle_max - self.angle_min) / self.num_rays

        # Subscriber — use BEST_EFFORT to match both RELIABLE and BEST_EFFORT publishers
        sensor_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.sub_ = self.create_subscription(
            PointCloud2,
            "/drone/perception/lidar/raw/points",
            self._on_cloud,
            sensor_qos,
        )

        # Publisher — RELIABLE so slam_toolbox can subscribe
        pub_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.pub_ = self.create_publisher(LaserScan, "/scan", pub_qos)

        # Cached numpy dtype for structured view over the raw byte buffer.
        self._pt_dtype: np.dtype | None = None
        self._pt_dtype_sig: tuple | None = None
        self._scan_count = 0

        self.get_logger().info(
            f"pc2_to_scan: height=[{self.min_height}, {self.max_height}], "
            f"range=[{self.range_min}, {self.range_max}], rays={self.num_rays}"
        )

    def _get_pt_dtype(self, msg: PointCloud2) -> np.dtype | None:
        """Build (or reuse) a numpy structured dtype that overlays the raw
        point cloud bytes: one row per point, with zero-copy x/y/z views."""
        offsets = {f.name: f.offset for f in msg.fields}
        if "x" not in offsets or "y" not in offsets or "z" not in offsets:
            return None
        sig = (offsets["x"], offsets["y"], offsets["z"], msg.point_step)
        if self._pt_dtype is None or self._pt_dtype_sig != sig:
            self._pt_dtype = np.dtype({
                "names": ["x", "y", "z"],
                "formats": [np.float32, np.float32, np.float32],
                "offsets": [offsets["x"], offsets["y"], offsets["z"]],
                "itemsize": msg.point_step,
            })
            self._pt_dtype_sig = sig
        return self._pt_dtype

    def _on_cloud(self, msg: PointCloud2) -> None:
        dt = self._get_pt_dtype(msg)
        if dt is None:
            return

        n = msg.width * msg.height
        if n == 0:
            return

        # Zero-copy view over msg.data (array.array('B')) as structured points.
        arr = np.frombuffer(msg.data, dtype=dt, count=n)
        x = arr["x"]
        y = arr["y"]
        z = arr["z"]

        # Validity + height + range filter — fully vectorised.
        finite = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
        in_h = (z >= self.min_height) & (z <= self.max_height)
        r = np.hypot(x, y)
        in_r = (r >= self.range_min) & (r <= self.range_max)
        keep = finite & in_h & in_r

        r = r[keep]
        xk = x[keep]
        yk = y[keep]

        # Angle → bin
        ranges_out = np.full(self.num_rays, np.inf, dtype=np.float32)
        if r.size:
            angle = np.arctan2(yk, xk)
            idx = ((angle - self.angle_min) / self.angle_increment).astype(np.int32)
            ok = (idx >= 0) & (idx < self.num_rays)
            idx = idx[ok]
            r = r[ok]
            if r.size:
                # For repeated idx, keep the minimum range (closest hit).
                # np.minimum.at is unbuffered and handles duplicates correctly.
                np.minimum.at(ranges_out, idx, r)

        # Build LaserScan message
        scan = LaserScan()
        scan.header.stamp = msg.header.stamp
        # Output in base_link frame (avoids TF MessageFilter needing lidar_link→odom)
        scan.header.frame_id = "base_link"
        scan.angle_min = self.angle_min
        scan.angle_max = self.angle_max
        scan.angle_increment = self.angle_increment
        scan.time_increment = 0.0
        scan.scan_time = 0.1
        scan.range_min = self.range_min
        scan.range_max = self.range_max
        scan.ranges = ranges_out.tolist()
        scan.intensities = []

        self.pub_.publish(scan)

        self._scan_count += 1
        if self._scan_count % 50 == 1:
            hits = int(np.isfinite(ranges_out).sum())
            self.get_logger().info(
                f"published scan #{self._scan_count} ({hits}/{self.num_rays} hits, "
                f"stamp={msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d})"
            )


def main() -> None:
    rclpy.init()
    node = Pc2ToScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
