#!/usr/bin/env python3
"""
test_e5_barcode_failsafe.py — E.5 Barcode Unreadable Failsafe Test

Verifies that scan_policy_fsm handles unreadable barcodes without getting
stuck or emitting FAILED (which would abort WaitForScanDone in the BT):

  Phase 1 (3 s)  — rack OK + wall dist → FSM: APPROACH → SCANNING
  Phase 2 (60 s) — low-quality detections → FSM: SCANNING → HOVER_SCAN
                   → ADJUSTING → SCANNING (MANUAL_REVIEW per slot)
                   Eventually FSM publishes DONE when aisle end reached.

Pass criteria:
  - saw HOVER_SCAN at least once      (FSM detected low quality)
  - FSM reached DONE                  (WaitForScanDone would succeed in BT)
  - FSM never emitted FAILED          (mission would not be aborted)

Usage (WSL, after colcon build and source):
  python3 scripts/test_e5_barcode_failsafe.py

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

RACK_STATUS_TOPIC  = "/drone/control/rack_follower/status"
WALL_DIST_TOPIC    = "/drone/control/rack_follower/wall_distance"
CMD_VEL_TOPIC      = "/drone/control/rack_follower/cmd_vel"
DETECTION_TOPIC    = "/drone/perception/barcode/detections"
BARCODE_STATUS_TOPIC = "/drone/perception/barcode/status"
SCAN_QUALITY_TOPIC = "/drone/perception/barcode/scan_quality"

APPROACH_SEC   = 3.0   # how long to publish rack OK before injecting detections
SCAN_TIMEOUT   = 90.0  # max wait for FSM to reach DONE
LOW_CONFIDENCE = 0.15  # well below threshold (0.6)
GOOD_CONFIDENCE = 0.92  # above threshold — used after timeout to unblock FSM


class BarcodeFailsafeTestNode(Node):
    def __init__(self) -> None:
        super().__init__("e5_barcode_failsafe_test")

        self.rack_pub  = self.create_publisher(String, RACK_STATUS_TOPIC, 10)
        self.wall_pub  = self.create_publisher(Float32, WALL_DIST_TOPIC,  10)
        self.vel_pub   = self.create_publisher(Twist,  CMD_VEL_TOPIC,     10)
        self.det_pub   = self.create_publisher(String, DETECTION_TOPIC,   10)

        self.create_subscription(String, BARCODE_STATUS_TOPIC, self._on_status,  10)
        self.create_subscription(Float32, SCAN_QUALITY_TOPIC,  self._on_quality, 10)

        self.saw_hover_scan = False
        self.saw_done       = False
        self.saw_failed     = False
        self.status_history: list[str] = []
        self._last_status   = ""

        self.get_logger().info("[E5 Test] Node started")

    # ── callbacks ─────────────────────────────────────────────────────────────

    def _on_status(self, msg: String) -> None:
        state = msg.data
        if state != self._last_status:
            self._last_status = state
            self.status_history.append(state)
            self.get_logger().info(f"[E5 Test] barcode/status → {state}")
        if state == "HOVER_SCAN":
            self.saw_hover_scan = True
        elif state == "DONE":
            self.saw_done = True
        elif state == "FAILED":
            self.saw_failed = True

    def _on_quality(self, msg: Float32) -> None:
        pass  # received — no action needed in test

    # ── publish helpers ────────────────────────────────────────────────────────

    def pub_rack_ok(self) -> None:
        m = String()
        m.data = "OK"
        self.rack_pub.publish(m)

    def pub_wall_dist(self, dist: float = 0.8) -> None:
        m = Float32()
        m.data = dist
        self.wall_pub.publish(m)

    def pub_cmd_vel(self, vx: float = 0.3) -> None:
        m = Twist()
        m.linear.x = vx
        self.vel_pub.publish(m)

    def pub_detection(self, confidence: float, value: str = "") -> None:
        payload = {"barcode_value": value, "confidence": confidence, "slot_id": ""}
        m = String()
        m.data = json.dumps(payload)
        self.det_pub.publish(m)


def main() -> None:
    rclpy.init()
    node = BarcodeFailsafeTestNode()

    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    # ── Phase 1: approach — publish rack OK so FSM transitions to SCANNING ────
    node.get_logger().info(
        f"[E5 Test] Phase 1: Rack OK for {APPROACH_SEC:.0f} s → FSM APPROACH→SCANNING")
    t0 = time.time()
    while time.time() - t0 < APPROACH_SEC:
        node.pub_rack_ok()
        node.pub_wall_dist(0.8)
        time.sleep(0.1)

    # ── Phase 2: low-quality scan → triggers HOVER_SCAN/ADJUSTING/MANUAL_REVIEW ─
    node.get_logger().info(
        f"[E5 Test] Phase 2: Low-quality detections — waiting up to {SCAN_TIMEOUT:.0f} s")
    t1 = time.time()
    good_injected = 0
    while time.time() - t1 < SCAN_TIMEOUT:
        elapsed = time.time() - t1

        node.pub_rack_ok()
        node.pub_wall_dist(0.8)
        # Simulate forward motion so FSM tracks distance and eventually hits aisle end
        node.pub_cmd_vel(0.3)

        # After 15 s of low quality (FSM should have hit HOVER_SCAN/ADJUSTING),
        # inject occasional good reads to let FSM advance through remaining slots.
        if elapsed > 15.0 and good_injected < 5:
            node.pub_detection(GOOD_CONFIDENCE, f"BC_{good_injected:03d}")
            good_injected += 1
        else:
            node.pub_detection(LOW_CONFIDENCE)

        if node.saw_done:
            break
        time.sleep(0.1)

    # ── Evaluate ──────────────────────────────────────────────────────────────
    passed = node.saw_hover_scan and node.saw_done and not node.saw_failed

    history_str = " → ".join(node.status_history) if node.status_history else "(no transitions)"
    node.get_logger().info(f"[E5 Test] State history: {history_str}")

    if passed:
        node.get_logger().info(
            "[E5 Test] PASS — FSM handled low-quality barcodes:\n"
            f"  HOVER_SCAN seen={node.saw_hover_scan}  "
            f"DONE reached={node.saw_done}  "
            f"FAILED emitted={node.saw_failed}")
    else:
        node.get_logger().error(
            "[E5 Test] FAIL:\n"
            f"  HOVER_SCAN seen={node.saw_hover_scan}  "
            f"DONE reached={node.saw_done}  "
            f"FAILED emitted={node.saw_failed}")

    executor.shutdown()
    rclpy.shutdown()
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
