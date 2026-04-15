#!/usr/bin/env python3
"""Drop LiDAR scans when the drone is tilted.

The 2D LiDAR in x500_lidar_2d is rigidly attached to base_link, so when the
drone rolls or pitches, the scan plane tilts and walls appear at wrong angles.
SLAM then registers rotated submaps and the map turns to mush.

This node subscribes to /scan, looks up odom→base_link, computes roll/pitch,
and republishes to /scan_filtered only if both are below the threshold.
slam_toolbox should be configured to read /scan_filtered.
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


def quat_to_rp(q):
    sinr = 2.0 * (q.w * q.x + q.y * q.z)
    cosr = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(sinr, cosr)
    sinp = 2.0 * (q.w * q.y - q.z * q.x)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)
    return roll, pitch


class Filt(Node):
    def __init__(self):
        super().__init__("scan_level_filter")
        self.declare_parameter("max_tilt_deg", 5.0)
        self.max_tilt = math.radians(self.get_parameter("max_tilt_deg").value)
        self.tf_buf = Buffer()
        TransformListener(self.tf_buf, self)
        qos_in = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        qos_out = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.sub = self.create_subscription(LaserScan, "/scan", self.cb, qos_in)
        self.pub = self.create_publisher(LaserScan, "/scan_filtered", qos_out)
        self.passed = 0
        self.dropped = 0

    def cb(self, msg: LaserScan):
        try:
            tf = self.tf_buf.lookup_transform("odom", "base_link", rclpy.time.Time())
            roll, pitch = quat_to_rp(tf.transform.rotation)
        except Exception:
            # No TF yet — pass through (early startup)
            self.pub.publish(msg)
            return
        if abs(roll) > self.max_tilt or abs(pitch) > self.max_tilt:
            self.dropped += 1
            if self.dropped % 20 == 1:
                print(f"[scan_filter] DROP roll={math.degrees(roll):+.1f} pitch={math.degrees(pitch):+.1f} (passed={self.passed} dropped={self.dropped})", flush=True)
            return
        self.pub.publish(msg)
        self.passed += 1
        if self.passed % 50 == 1:
            print(f"[scan_filter] OK   roll={math.degrees(roll):+.1f} pitch={math.degrees(pitch):+.1f} (passed={self.passed} dropped={self.dropped})", flush=True)


def main():
    rclpy.init()
    n = Filt()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
