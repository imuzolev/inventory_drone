#!/usr/bin/env python3
"""
test_e3_aisle_blocked.py — E.3 Aisle Blocked Failsafe Test

Simulates a blocked aisle by:
  1. Publishing a valid SLAM pose + LiDAR cloud with NO obstacle for 5 s
     (IsPathClear → SUCCESS, mission proceeds normally)
  2. Publishing LiDAR cloud with obstacle at 1.5 m for up to 20 s
     (IsPathClear → FAILURE → aisle_blocked_handler triggers)

Checks that mission_manager responds with AISLE_BLOCKED on /drone/mission/state.

Usage (WSL, after colcon build and source):
  python3 scripts/test_e3_aisle_blocked.py

Exit code: 0 = AISLE_BLOCKED detected (test PASS), 1 = timeout (test FAIL)
"""

import sys
import time
import struct
import threading
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String


POSE_TOPIC        = "/drone/slam/pose"
HEALTH_TOPIC      = "/drone/slam/health"
LIDAR_TOPIC       = "/drone/perception/lidar/filtered"
MISSION_TOPIC     = "/drone/mission/state"

CLEAR_PHASE_SEC   = 5.0    # publish clear path first
BLOCKED_PHASE_SEC = 20.0   # then blocked path, wait for detection
OBSTACLE_DIST_M   = 1.5    # obstacle distance (< 3.0 m min_clearance)
CLEAR_DIST_M      = 5.0    # no obstacle (> 3.0 m min_clearance)


def _make_cloud(node: Node, obstacle_x: float) -> PointCloud2:
    """Create a minimal PointCloud2 with a single point at (obstacle_x, 0, 1.0)."""
    msg = PointCloud2()
    msg.header.frame_id = "base_link"
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.height = 1
    msg.width = 1
    msg.is_bigendian = False
    msg.is_dense = True

    fields = [
        PointField(name="x", offset=0,  datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4,  datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8,  datatype=PointField.FLOAT32, count=1),
    ]
    msg.fields = fields
    msg.point_step = 12
    msg.row_step = 12

    # y=0.0, z=1.0 — in the forward detection corridor
    data = struct.pack("fff", float(obstacle_x), 0.0, 1.0)
    msg.data = list(data)
    return msg


class AisleBlockedTestNode(Node):
    def __init__(self):
        super().__init__("e3_aisle_blocked_test")
        self.pose_pub   = self.create_publisher(PoseWithCovarianceStamped, POSE_TOPIC,   10)
        self.health_pub = self.create_publisher(String,                     HEALTH_TOPIC, 10)
        self.lidar_pub  = self.create_publisher(PointCloud2,                LIDAR_TOPIC,  10)
        self.state_sub  = self.create_subscription(
            String, MISSION_TOPIC, self._on_mission_state, 10)

        self.detected_aisle_blocked = False
        self.get_logger().info("[E3 Test] Node started")

    def _on_mission_state(self, msg: String):
        state = msg.data
        if state.startswith("AISLE_BLOCKED"):
            self.detected_aisle_blocked = True
            self.get_logger().info(
                f"[E3 Test] ✓ Received '{state}' on {MISSION_TOPIC}")

    def publish_pose(self):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = -1.0
        msg.pose.pose.position.y = 0.0
        msg.pose.pose.position.z = 1.0
        msg.pose.pose.orientation.w = 1.0
        msg.pose.covariance[0]  = 0.01
        msg.pose.covariance[7]  = 0.01
        msg.pose.covariance[14] = 0.01
        self.pose_pub.publish(msg)

    def publish_health(self):
        msg = String()
        msg.data = "OK"
        self.health_pub.publish(msg)

    def publish_lidar(self, obstacle_x: float):
        self.lidar_pub.publish(_make_cloud(self, obstacle_x))


def main():
    rclpy.init()
    node = AisleBlockedTestNode()

    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)

    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    # Phase 1: clear path — publish healthy pose + no obstacle
    node.get_logger().info(
        f"[E3 Test] Phase 1: Clear path for {CLEAR_PHASE_SEC:.0f} s ...")
    t_start = time.time()
    while time.time() - t_start < CLEAR_PHASE_SEC:
        node.publish_pose()
        node.publish_health()
        node.publish_lidar(CLEAR_DIST_M)
        time.sleep(0.1)

    # Phase 2: blocked path — obstacle at 1.5 m (< min_clearance=3.0 m)
    node.get_logger().info(
        f"[E3 Test] Phase 2: Obstacle at {OBSTACLE_DIST_M:.1f} m — "
        f"waiting up to {BLOCKED_PHASE_SEC:.0f} s for AISLE_BLOCKED ...")
    t_stop = time.time()
    while time.time() - t_stop < BLOCKED_PHASE_SEC:
        node.publish_pose()
        node.publish_health()
        node.publish_lidar(OBSTACLE_DIST_M)
        if node.detected_aisle_blocked:
            break
        time.sleep(0.1)

    # Result
    passed = node.detected_aisle_blocked
    if passed:
        node.get_logger().info(
            "[E3 Test] PASS — mission_manager detected blocked aisle and responded")
    else:
        node.get_logger().error(
            "[E3 Test] FAIL — no AISLE_BLOCKED within timeout")

    executor.shutdown()
    rclpy.shutdown()
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
