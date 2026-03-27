#!/usr/bin/env python3
# Copyright 2024 Drone New Method Project
# SPDX-License-Identifier: Apache-2.0

"""SLAM Pose Bridge Node — republishes FAST-LIO2 odometry as PoseWithCovarianceStamped.

Subscribes
----------
/Odometry  (nav_msgs/Odometry) — FAST-LIO2 output

Publishes
---------
/drone/slam/pose   (geometry_msgs/PoseWithCovarianceStamped, BEST_EFFORT)
/drone/slam/health (std_msgs/String, transient_local)  OK | DEGRADED | FAILED

Health logic
------------
  OK       — receiving odometry, covariance trace ≤ cov_trace_threshold
  DEGRADED  — receiving odometry, covariance trace > cov_trace_threshold
  FAILED    — no odometry received within health_timeout_sec
"""

from __future__ import annotations

from typing import Optional

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import String


class SlamPoseBridgeNode(Node):
    """Bridge FAST-LIO2 /Odometry to /drone/slam/pose with health monitoring."""

    def __init__(self) -> None:
        super().__init__("slam_pose_bridge_node")

        # ── parameters ──────────────────────────────────────────────────
        self._cov_trace_threshold: float = self.declare_parameter(
            "cov_trace_threshold", 0.5
        ).value
        self._health_timeout_sec: float = self.declare_parameter(
            "health_timeout_sec", 1.0
        ).value
        self._odometry_topic: str = self.declare_parameter(
            "odometry_topic", "/Odometry"
        ).value

        # ── QoS profiles ────────────────────────────────────────────────
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        status_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # ── publishers ──────────────────────────────────────────────────
        self._pub_pose = self.create_publisher(
            PoseWithCovarianceStamped, "/drone/slam/pose", sensor_qos
        )
        self._pub_health = self.create_publisher(
            String, "/drone/slam/health", status_qos
        )

        # ── subscriber ──────────────────────────────────────────────────
        self.create_subscription(
            Odometry,
            self._odometry_topic,
            self._on_odometry,
            sensor_qos,
        )

        # ── internal state ───────────────────────────────────────────────
        self._last_msg_time: Optional[float] = None
        self._last_cov_trace: float = 0.0

        # ── health timer (2 Hz) ─────────────────────────────────────────
        self.create_timer(0.5, self._publish_health)

        self.get_logger().info(
            f"SlamPoseBridgeNode started — "
            f"odometry_topic={self._odometry_topic} "
            f"cov_trace_threshold={self._cov_trace_threshold}"
        )

    # ====================================================================
    #  Callbacks
    # ====================================================================

    def _on_odometry(self, msg: Odometry) -> None:
        """Extract pose from FAST-LIO2 Odometry and republish with covariance."""
        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header = msg.header
        pose_msg.pose = msg.pose

        self._pub_pose.publish(pose_msg)

        # Compute covariance trace from pose covariance (6x6 row-major)
        # Indices 0, 7, 14 are x, y, z variances
        cov = msg.pose.covariance
        self._last_cov_trace = cov[0] + cov[7] + cov[14]
        self._last_msg_time = self._now_sec()

    # ====================================================================
    #  Health monitoring
    # ====================================================================

    def _publish_health(self) -> None:
        status = self._compute_health()
        msg = String()
        msg.data = status
        self._pub_health.publish(msg)

    def _compute_health(self) -> str:
        if self._last_msg_time is None:
            return "FAILED"
        age = self._now_sec() - self._last_msg_time
        if age > self._health_timeout_sec:
            return "FAILED"
        if self._last_cov_trace > self._cov_trace_threshold:
            return "DEGRADED"
        return "OK"

    # ====================================================================
    #  Helpers
    # ====================================================================

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9


# ── entry point ─────────────────────────────────────────────────────────────

def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = SlamPoseBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
