#!/usr/bin/env python3
# Copyright 2024 Drone New Method Project
# SPDX-License-Identifier: Apache-2.0

"""IMU Adapter Node — converts PX4 SensorCombined (FRD) to sensor_msgs/Imu (FLU).

Subscribes
----------
/fmu/out/sensor_combined  (px4_msgs/SensorCombined, BEST_EFFORT)

Publishes
---------
/drone/slam/imu    (sensor_msgs/Imu, BEST_EFFORT)
/drone/slam/health (std_msgs/String, transient_local)  OK | DEGRADED | FAILED
"""

from __future__ import annotations

from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import Imu
from std_msgs.msg import String

try:
    from px4_msgs.msg import SensorCombined
    _PX4_AVAILABLE = True
except ImportError:
    _PX4_AVAILABLE = False


class ImuAdapterNode(Node):
    """Adapt PX4 SensorCombined (FRD body frame) to ROS sensor_msgs/Imu (FLU body frame).

    FRD → FLU sign convention:
      accel_flu.x =  accel_frd.x   (Forward  unchanged)
      accel_flu.y = -accel_frd.y   (Left    = -Right)
      accel_flu.z = -accel_frd.z   (Up      = -Down)

      gyro_flu.x =  gyro_frd.x
      gyro_flu.y = -gyro_frd.y
      gyro_flu.z = -gyro_frd.z
    """

    def __init__(self) -> None:
        super().__init__("imu_adapter_node")

        # ── parameters ──────────────────────────────────────────────────
        self._imu_frame_id: str = self.declare_parameter(
            "imu_frame_id", "base_link").value
        self._health_timeout_sec: float = self.declare_parameter(
            "health_timeout_sec", 1.0).value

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
        self._pub_imu = self.create_publisher(Imu, "/drone/slam/imu", sensor_qos)
        self._pub_health = self.create_publisher(
            String, "/drone/slam/health", status_qos
        )

        # ── subscriber ──────────────────────────────────────────────────
        if _PX4_AVAILABLE:
            self.create_subscription(
                SensorCombined,
                "/fmu/out/sensor_combined",
                self._on_sensor_combined,
                sensor_qos,
            )
        else:
            self.get_logger().error(
                "px4_msgs not available — imu_adapter_node will not receive IMU data"
            )

        # ── health watchdog timer ────────────────────────────────────────
        self._last_msg_time: Optional[float] = None
        self._msg_count: int = 0
        self.create_timer(0.5, self._publish_health)

        self.get_logger().info(
            f"ImuAdapterNode started — frame_id={self._imu_frame_id} "
            f"px4_msgs={'ok' if _PX4_AVAILABLE else 'MISSING'}"
        )

    # ====================================================================
    #  Callbacks
    # ====================================================================

    def _on_sensor_combined(self, msg: "SensorCombined") -> None:  # noqa: F821
        """Convert SensorCombined FRD → sensor_msgs/Imu FLU and publish."""
        imu = Imu()
        imu.header.stamp = self.get_clock().now().to_msg()
        imu.header.frame_id = self._imu_frame_id

        # FRD → FLU: flip y and z axes
        imu.linear_acceleration.x = float(msg.accelerometer_m_s2[0])
        imu.linear_acceleration.y = -float(msg.accelerometer_m_s2[1])
        imu.linear_acceleration.z = -float(msg.accelerometer_m_s2[2])

        imu.angular_velocity.x = float(msg.gyro_rad[0])
        imu.angular_velocity.y = -float(msg.gyro_rad[1])
        imu.angular_velocity.z = -float(msg.gyro_rad[2])

        # Orientation unknown — set covariance to -1 (not available)
        imu.orientation_covariance[0] = -1.0

        # Diagonal covariance: unknown but finite
        imu.linear_acceleration_covariance[0] = 0.01
        imu.linear_acceleration_covariance[4] = 0.01
        imu.linear_acceleration_covariance[8] = 0.01

        imu.angular_velocity_covariance[0] = 0.001
        imu.angular_velocity_covariance[4] = 0.001
        imu.angular_velocity_covariance[8] = 0.001

        self._pub_imu.publish(imu)
        self._last_msg_time = self._now_sec()
        self._msg_count += 1

    # ====================================================================
    #  Health monitoring
    # ====================================================================

    def _publish_health(self) -> None:
        status = self._compute_health()
        msg = String()
        msg.data = status
        self._pub_health.publish(msg)

    def _compute_health(self) -> str:
        if not _PX4_AVAILABLE:
            return "FAILED"
        if self._last_msg_time is None:
            return "FAILED"
        age = self._now_sec() - self._last_msg_time
        if age > self._health_timeout_sec:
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
    node = ImuAdapterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
