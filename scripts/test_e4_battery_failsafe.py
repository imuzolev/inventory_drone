#!/usr/bin/env python3
"""
test_e4_battery_failsafe.py — E.4 Battery Critical Failsafe Test

Simulates battery drain by:
  1. Publishing battery_pct = 100 % for 5 s (IsBatteryOk → SUCCESS)
  2. Publishing battery_pct = 5 % for up to 15 s
     (dynamic threshold will be > 5 % → IsBatteryOk → FAILURE → EmergencyReturn)

Checks that mission_manager responds with BATTERY_LOW on /drone/mission/state.

Usage (WSL, after colcon build and source):
  python3 scripts/test_e4_battery_failsafe.py

Exit code: 0 = BATTERY_LOW detected (PASS), 1 = timeout (FAIL)
"""

import sys
import time
import threading
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Float32, String


POSE_TOPIC    = "/drone/slam/pose"
HEALTH_TOPIC  = "/drone/slam/health"
BATTERY_TOPIC = "/drone/telemetry/battery_pct"
MISSION_TOPIC = "/drone/mission/state"

FULL_PHASE_SEC  = 5.0    # publish full battery first
LOW_PHASE_SEC   = 15.0   # then critically low battery
FULL_BATTERY    = 100.0  # %
LOW_BATTERY     = 5.0    # % — well below any reasonable dynamic threshold


class BatteryFailsafeTestNode(Node):
    def __init__(self):
        super().__init__("e4_battery_failsafe_test")
        self.pose_pub    = self.create_publisher(PoseWithCovarianceStamped, POSE_TOPIC,    10)
        self.health_pub  = self.create_publisher(String,                     HEALTH_TOPIC,  10)
        self.battery_pub = self.create_publisher(Float32,                    BATTERY_TOPIC, 10)
        self.state_sub   = self.create_subscription(
            String, MISSION_TOPIC, self._on_mission_state, 10)
        self.detected_battery_low   = False
        self.detected_aborted       = False
        self.get_logger().info("[E4 Test] Node started")

    def _on_mission_state(self, msg: String):
        state = msg.data
        if state == "BATTERY_LOW":
            self.detected_battery_low = True
            self.get_logger().info(f"[E4 Test] ✓ Received BATTERY_LOW on {MISSION_TOPIC}")
        elif state == "MISSION_ABORTED_BATTERY":
            self.detected_aborted = True
            self.get_logger().info(f"[E4 Test] ✓ Received MISSION_ABORTED_BATTERY")

    def publish_pose(self, x: float = -5.0):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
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

    def publish_battery(self, pct: float):
        msg = Float32()
        msg.data = float(pct)
        self.battery_pub.publish(msg)


def main():
    rclpy.init()
    node = BatteryFailsafeTestNode()

    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    # Phase 1: full battery — mission proceeds normally
    node.get_logger().info(
        f"[E4 Test] Phase 1: Full battery ({FULL_BATTERY:.0f}%) for {FULL_PHASE_SEC:.0f} s ...")
    t0 = time.time()
    while time.time() - t0 < FULL_PHASE_SEC:
        node.publish_pose(x=-5.0)   # drone mid-aisle, ~4.5 m from dock (-9.5)
        node.publish_health()
        node.publish_battery(FULL_BATTERY)
        time.sleep(0.1)

    # Phase 2: critically low battery → IsBatteryOk should return FAILURE
    node.get_logger().info(
        f"[E4 Test] Phase 2: Battery {LOW_BATTERY:.0f}% — "
        f"waiting up to {LOW_PHASE_SEC:.0f} s for BATTERY_LOW ...")
    t1 = time.time()
    while time.time() - t1 < LOW_PHASE_SEC:
        node.publish_pose(x=-5.0)
        node.publish_health()
        node.publish_battery(LOW_BATTERY)
        if node.detected_battery_low or node.detected_aborted:
            break
        time.sleep(0.1)

    passed = node.detected_battery_low or node.detected_aborted
    if passed:
        node.get_logger().info(
            "[E4 Test] PASS — mission_manager detected critical battery and initiated return")
    else:
        node.get_logger().error(
            "[E4 Test] FAIL — no BATTERY_LOW/MISSION_ABORTED_BATTERY within timeout")

    executor.shutdown()
    rclpy.shutdown()
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
