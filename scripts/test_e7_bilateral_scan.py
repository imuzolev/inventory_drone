#!/usr/bin/env python3
"""
test_e7_bilateral_scan.py — E.7 Bilateral Scanning Static Validation

Verifies that scan_policy_fsm with scan_side="BOTH" generates KPI entries
for BOTH L and R sides from a single forward pass.

Test sequence:
  Phase 1 (2 s)   — rack OK → FSM: APPROACH → SCANNING
  Phase 2 (25 s)  — inject good detections at 0.5 m/s forward motion
                    → FSM traverses 12 slots, writes L_N + R_N KPI entries
  Phase 3         — verify slot_result topic received entries for both sides

Pass criteria:
  - Received slot_result messages with L_ prefix >= 10
  - Received slot_result messages with R_ prefix >= 10
  - FSM reached DONE
  - FSM never emitted FAILED

Usage (WSL, after colcon build and source):
  python3 scripts/test_e7_bilateral_scan.py

Exit: 0 = PASS, 1 = FAIL
"""

import json
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float32, String

RACK_STATUS_TOPIC   = "/drone/control/rack_follower/status"
WALL_DIST_TOPIC     = "/drone/control/rack_follower/wall_distance"
CMD_VEL_TOPIC       = "/drone/control/rack_follower/cmd_vel"
DETECTION_TOPIC     = "/drone/perception/barcode/detections"
BARCODE_STATUS_TOPIC = "/drone/perception/barcode/status"
SLOT_RESULT_TOPIC   = "/drone/perception/barcode/slot_result"

APPROACH_SEC   = 2.0
SCAN_TIMEOUT   = 60.0
GOOD_CONFIDENCE = 0.92
MIN_SIDE_SLOTS  = 10  # acceptance: ≥10 L + ≥10 R per pass


class BilateralScanTestNode(Node):
    def __init__(self) -> None:
        super().__init__("e7_bilateral_scan_test")

        self.rack_pub  = self.create_publisher(String, RACK_STATUS_TOPIC, 10)
        self.wall_pub  = self.create_publisher(Float32, WALL_DIST_TOPIC,  10)
        self.vel_pub   = self.create_publisher(Twist,  CMD_VEL_TOPIC,     10)
        self.det_pub   = self.create_publisher(String, DETECTION_TOPIC,   10)

        self.create_subscription(String, BARCODE_STATUS_TOPIC, self._on_status,      10)
        self.create_subscription(String, SLOT_RESULT_TOPIC,    self._on_slot_result, 10)

        self.fsm_state       = "UNKNOWN"
        self.saw_done        = False
        self.saw_failed      = False
        self.l_success_count = 0
        self.r_success_count = 0
        self.l_total_count   = 0
        self.r_total_count   = 0

        self.get_logger().info("[E7 Test] Node started")

    def _on_status(self, msg: String) -> None:
        if msg.data != self.fsm_state:
            self.get_logger().info(f"[E7 Test] barcode/status → {msg.data}")
            self.fsm_state = msg.data
        if msg.data == "DONE":
            self.saw_done = True
        elif msg.data == "FAILED":
            self.saw_failed = True

    def _on_slot_result(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            slot_id: str = data.get("slot_id", "")
            success: bool = bool(data.get("success", False))
            side = slot_id.split("_")[0] if "_" in slot_id else ""
            if side == "L":
                self.l_total_count += 1
                if success:
                    self.l_success_count += 1
            elif side == "R":
                self.r_total_count += 1
                if success:
                    self.r_success_count += 1
            self.get_logger().info(
                f"[E7 Test] slot_result: {slot_id} success={success}  "
                f"L:{self.l_success_count}/{self.l_total_count}  "
                f"R:{self.r_success_count}/{self.r_total_count}")
        except (json.JSONDecodeError, TypeError):
            pass

    def pub_rack_ok(self) -> None:
        m = String(); m.data = "OK"; self.rack_pub.publish(m)

    def pub_wall_dist(self, dist: float = 0.8) -> None:
        m = Float32(); m.data = dist; self.wall_pub.publish(m)

    def pub_cmd_vel(self, vx: float = 0.5) -> None:
        m = Twist(); m.linear.x = vx; self.vel_pub.publish(m)

    def pub_detection(self, confidence: float, value: str = "QR_TEST") -> None:
        payload = {"barcode_value": value, "confidence": confidence, "slot_id": ""}
        m = String(); m.data = json.dumps(payload); self.det_pub.publish(m)


def main() -> None:
    rclpy.init()
    node = BilateralScanTestNode()

    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    # ── Phase 1: rack OK → FSM APPROACH → SCANNING ───────────────────────
    node.get_logger().info(f"[E7 Test] Phase 1: Rack OK for {APPROACH_SEC:.0f}s")
    t0 = time.time()
    while time.time() - t0 < APPROACH_SEC:
        node.pub_rack_ok()
        node.pub_wall_dist(0.8)
        time.sleep(0.1)

    # ── Phase 2: forward motion + good detections → 12 slots → DONE ──────
    node.get_logger().info(
        f"[E7 Test] Phase 2: forward scan — waiting up to {SCAN_TIMEOUT:.0f}s for DONE")
    slot_counter = 0
    t1 = time.time()
    while time.time() - t1 < SCAN_TIMEOUT:
        node.pub_rack_ok()
        node.pub_wall_dist(0.8)
        node.pub_cmd_vel(0.5)
        node.pub_detection(GOOD_CONFIDENCE, f"QR_{slot_counter:03d}")
        slot_counter += 1
        if node.saw_done:
            break
        time.sleep(0.1)

    elapsed = time.time() - t1

    # ── Evaluate ──────────────────────────────────────────────────────────
    passed = (
        node.saw_done
        and not node.saw_failed
        and node.l_success_count >= MIN_SIDE_SLOTS
        and node.r_success_count >= MIN_SIDE_SLOTS
    )

    node.get_logger().info(
        f"[E7 Test] Results after {elapsed:.1f}s:\n"
        f"  FSM DONE     = {node.saw_done}\n"
        f"  FSM FAILED   = {node.saw_failed}\n"
        f"  L slots seen = {node.l_total_count}  (success={node.l_success_count})\n"
        f"  R slots seen = {node.r_total_count}  (success={node.r_success_count})\n"
        f"  Threshold    = {MIN_SIDE_SLOTS}/side\n"
        f"  Result       = {'PASS' if passed else 'FAIL'}")

    executor.shutdown()
    rclpy.shutdown()
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
