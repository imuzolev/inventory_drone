#!/usr/bin/env python3
"""
test_e2_odometry_failsafe.py — E.2 Odometry Loss Failsafe Test

Simulates odometry loss by:
  1. Publishing a valid SLAM pose for 5 seconds (IsLidarHealthy → SUCCESS)
  2. Stopping pose publication for 6 seconds (staleness timeout 5 s → FAILURE)

Checks that mission_manager responds with LIDAR_LOST on /drone/mission/state.

Usage (WSL, after colcon build and source):
  python3 scripts/test_e2_odometry_failsafe.py

Exit code: 0 = LIDAR_LOST detected (test PASS), 1 = timeout (test FAIL)
"""

import sys
import time
import threading
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import String


POSE_TOPIC       = "/drone/slam/pose"
HEALTH_TOPIC     = "/drone/slam/health"
MISSION_TOPIC    = "/drone/mission/state"
PUBLISH_PHASE_SEC = 5.0    # how long to publish healthy pose
STALE_PHASE_SEC   = 10.0   # how long to wait after stopping (must exceed timeout_no_pose_sec=5)
TOTAL_TIMEOUT_SEC = 30.0   # overall test timeout


class FailsafeTestNode(Node):
    def __init__(self):
        super().__init__("e2_failsafe_test")
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, POSE_TOPIC, 10)
        self.health_pub = self.create_publisher(String, HEALTH_TOPIC, 10)
        self.state_sub = self.create_subscription(
            String, MISSION_TOPIC, self._on_mission_state, 10)
        self.detected_lidar_lost = False
        self.detected_emergency_return = False
        self.get_logger().info("[E2 Test] Node started")

    def _on_mission_state(self, msg: String):
        state = msg.data
        if state == "LIDAR_LOST":
            self.detected_lidar_lost = True
            self.get_logger().info(f"[E2 Test] ✓ Received LIDAR_LOST on {MISSION_TOPIC}")
        elif state == "EMERGENCY_RETURN":
            self.detected_emergency_return = True
            self.get_logger().info(f"[E2 Test] ✓ Received EMERGENCY_RETURN on {MISSION_TOPIC}")

    def publish_healthy_pose(self):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = -5.0
        msg.pose.pose.position.y = 0.0
        msg.pose.pose.position.z = 1.0
        msg.pose.pose.orientation.w = 1.0
        # Low covariance (healthy)
        msg.pose.covariance[0]  = 0.01  # x
        msg.pose.covariance[7]  = 0.01  # y
        msg.pose.covariance[14] = 0.01  # z
        self.pose_pub.publish(msg)

    def publish_health_ok(self):
        msg = String()
        msg.data = "OK"
        self.health_pub.publish(msg)


def main():
    rclpy.init()
    node = FailsafeTestNode()

    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)

    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    # Phase 1: publish healthy pose for PUBLISH_PHASE_SEC
    node.get_logger().info(
        f"[E2 Test] Phase 1: Publishing healthy pose for {PUBLISH_PHASE_SEC:.0f} s ...")
    t_start = time.time()
    while time.time() - t_start < PUBLISH_PHASE_SEC:
        node.publish_healthy_pose()
        node.publish_health_ok()
        time.sleep(0.1)

    # Phase 2: stop publishing (simulate LiDAR/odometry loss)
    node.get_logger().info(
        f"[E2 Test] Phase 2: Pose stopped — waiting up to {STALE_PHASE_SEC:.0f} s "
        f"for LIDAR_LOST detection ...")
    t_stop = time.time()
    while time.time() - t_stop < STALE_PHASE_SEC:
        # Still publish health=OK so the staleness check (not health string) triggers
        node.publish_health_ok()
        if node.detected_lidar_lost or node.detected_emergency_return:
            break
        time.sleep(0.2)

    # Result
    passed = node.detected_lidar_lost or node.detected_emergency_return
    if passed:
        node.get_logger().info(
            "[E2 Test] PASS — mission_manager detected odometry loss and responded")
    else:
        node.get_logger().error(
            "[E2 Test] FAIL — no LIDAR_LOST/EMERGENCY_RETURN within timeout")

    executor.shutdown()
    rclpy.shutdown()
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
