#!/usr/bin/env python3
"""test_d1_slam.py — D.1 SLAM acceptance test.

Verifies that /drone/slam/pose is publishing and position updates
when the drone moves.

Acceptance criteria:
  1. /drone/slam/pose receives at least 5 messages (SLAM is running)
  2. /drone/slam/health is OK or DEGRADED (not permanently FAILED)
  3. /drone/slam/imu is receiving data (IMU adapter working)
  4. Pose position changes by > 0.1m within the timeout (SLAM tracking)

Usage:
    python3 scripts/test_d1_slam.py
    python3 scripts/test_d1_slam.py --timeout 120
    python3 scripts/test_d1_slam.py --static   # skip movement check (static test)
"""

from __future__ import annotations

import argparse
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import Imu
from std_msgs.msg import String


class SlamTester(Node):
    """Subscribes to SLAM topics and verifies acceptance criteria."""

    def __init__(self, static_mode: bool = False) -> None:
        super().__init__("slam_tester_d1")
        self._static_mode = static_mode

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        status_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.create_subscription(
            PoseWithCovarianceStamped,
            "/drone/slam/pose",
            self._on_pose,
            sensor_qos,
        )
        self.create_subscription(
            String,
            "/drone/slam/health",
            self._on_health,
            status_qos,
        )
        self.create_subscription(
            Imu,
            "/drone/slam/imu",
            self._on_imu,
            sensor_qos,
        )

        self._pose_count: int = 0
        self._imu_count: int = 0
        self._health_status: str = "UNKNOWN"
        self._first_pose: tuple[float, float, float] | None = None
        self._last_pose: tuple[float, float, float] | None = None
        self._max_displacement: float = 0.0

    def _on_pose(self, msg: PoseWithCovarianceStamped) -> None:
        self._pose_count += 1
        pos = msg.pose.pose.position
        xyz = (pos.x, pos.y, pos.z)
        if self._first_pose is None:
            self._first_pose = xyz
            self.get_logger().info(
                f"[SLAM] First pose received: x={pos.x:.3f} y={pos.y:.3f} z={pos.z:.3f}"
            )
        self._last_pose = xyz
        if self._first_pose is not None:
            dx = pos.x - self._first_pose[0]
            dy = pos.y - self._first_pose[1]
            dz = pos.z - self._first_pose[2]
            disp = math.sqrt(dx * dx + dy * dy + dz * dz)
            if disp > self._max_displacement:
                self._max_displacement = disp

    def _on_health(self, msg: String) -> None:
        if self._health_status != msg.data:
            self.get_logger().info(f"[SLAM] Health: {msg.data}")
        self._health_status = msg.data

    def _on_imu(self, _msg: Imu) -> None:
        self._imu_count += 1


def main() -> int:
    parser = argparse.ArgumentParser(description="D.1 SLAM acceptance test")
    parser.add_argument("--timeout", type=float, default=120.0,
                        help="Max wait time in seconds (default: 120)")
    parser.add_argument("--static", action="store_true",
                        help="Skip movement check (useful if drone is not moving)")
    args = parser.parse_args()

    rclpy.init()
    node = SlamTester(static_mode=args.static)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)

    MIN_POSE_MSGS = 5
    MIN_IMU_MSGS = 20
    MIN_DISPLACEMENT_M = 0.1  # metres

    print("\n[D1 Test] Waiting for SLAM topics...")
    print(f"  Criteria:")
    print(f"    1. /drone/slam/pose    >= {MIN_POSE_MSGS} messages")
    print(f"    2. /drone/slam/imu     >= {MIN_IMU_MSGS} messages")
    print(f"    3. /drone/slam/health  != FAILED permanently")
    if not args.static:
        print(f"    4. Pose displacement   >= {MIN_DISPLACEMENT_M:.2f} m")
    print()

    deadline = time.monotonic() + args.timeout
    report_interval = 10.0
    next_report = time.monotonic() + report_interval

    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.1)

        now = time.monotonic()
        if now >= next_report:
            next_report = now + report_interval
            remaining = deadline - now
            print(
                f"[D1 Test] t-{remaining:.0f}s | "
                f"pose={node._pose_count} imu={node._imu_count} "
                f"health={node._health_status} "
                f"disp={node._max_displacement:.3f}m"
            )

        # Check if all criteria met (early exit)
        pose_ok = node._pose_count >= MIN_POSE_MSGS
        imu_ok = node._imu_count >= MIN_IMU_MSGS
        health_ok = node._health_status in ("OK", "DEGRADED")
        move_ok = args.static or node._max_displacement >= MIN_DISPLACEMENT_M

        if pose_ok and imu_ok and health_ok and move_ok:
            break

    # ── Final report ──────────────────────────────────────────────────────
    print()
    print("================================================================")
    print(" D.1 SLAM Test Results")
    print("================================================================")

    results: list[tuple[bool, str]] = []

    # Criterion 1: pose messages
    pose_ok = node._pose_count >= MIN_POSE_MSGS
    results.append((
        pose_ok,
        f"/drone/slam/pose messages: {node._pose_count} "
        f"(need >= {MIN_POSE_MSGS})"
    ))

    # Criterion 2: IMU messages
    imu_ok = node._imu_count >= MIN_IMU_MSGS
    results.append((
        imu_ok,
        f"/drone/slam/imu  messages: {node._imu_count} "
        f"(need >= {MIN_IMU_MSGS})"
    ))

    # Criterion 3: health not permanently FAILED
    health_ok = node._health_status in ("OK", "DEGRADED")
    results.append((
        health_ok,
        f"/drone/slam/health: {node._health_status} "
        f"(need OK or DEGRADED)"
    ))

    # Criterion 4: pose displacement (unless static mode)
    if not args.static:
        move_ok = node._max_displacement >= MIN_DISPLACEMENT_M
        results.append((
            move_ok,
            f"Pose displacement: {node._max_displacement:.3f} m "
            f"(need >= {MIN_DISPLACEMENT_M:.2f} m)"
        ))

    pass_count = 0
    for ok, desc in results:
        mark = "✓" if ok else "✗"
        print(f"  [{mark}] {desc}")
        if ok:
            pass_count += 1

    total = len(results)
    print()
    if pass_count == total:
        print(f" RESULT: ✓ PASS ({pass_count}/{total} criteria met)")
        print()
        print(" D.1 acceptance: SLAM is tracking in Gazebo simulation.")
        print(" /drone/slam/pose is updating — Loop 3 is operational.")
    else:
        print(f" RESULT: ✗ FAIL ({pass_count}/{total} criteria met)")
        print()
        print(" Troubleshooting:")
        if not imu_ok:
            print("   • IMU not arriving: check /fmu/out/sensor_combined and")
            print("     MicroXRCEAgent is running (MicroXRCEAgent udp4 -p 8888)")
        if not pose_ok:
            print("   • Pose not arriving: check launch_fast_lio:=true and")
            print("     'ros2 topic echo /Odometry' (FAST-LIO2 output)")
        if not health_ok:
            print("   • Health FAILED: FAST-LIO2 may have crashed, check logs")
        if not args.static and not move_ok:
            print("   • No displacement: run with --with-loop2 flag or move drone manually")
            print("     Re-run: bash scripts/run_d1_slam_test.sh --with-loop2")
    print("================================================================")

    node.destroy_node()
    rclpy.shutdown()

    return 0 if pass_count == total else 1


if __name__ == "__main__":
    sys.exit(main())
