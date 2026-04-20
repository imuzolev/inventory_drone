#!/usr/bin/env python3
"""Enter OFFBOARD, arm, then climb via direct PX4 setpoints."""

from __future__ import annotations

import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleOdometry,
    VehicleStatus,
)
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


class OffboardTakeoff(Node):
    """Coordinate a minimal PX4 takeoff with direct offboard heartbeat."""

    def __init__(
        self,
        target_alt_m: float,
        climb_speed_mps: float,
        settle_sec: float,
        command_period_sec: float,
        command_timeout_sec: float,
        use_bridge: bool = False,
        cruise_forward_sec: float = 0.0,
        cruise_speed_mps: float = 0.22,
        use_sim_time: bool = False,
        exit_after_hover_sec: float = 0.0,
        cruise_ned_vn: float | None = None,
        cruise_ned_ve: float | None = None,
    ) -> None:
        from rclpy.parameter import Parameter

        overrides = []
        if use_sim_time:
            overrides.append(Parameter("use_sim_time", value=True))
        super().__init__(
            "offboard_takeoff_via_twist_mux",
            parameter_overrides=overrides,
        )

        px4_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )
        cmd_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )

        self._vehicle_command_pub = self.create_publisher(
            VehicleCommand, "/fmu/in/vehicle_command", px4_qos
        )
        self._offboard_mode_pub = self.create_publisher(
            OffboardControlMode, "/fmu/in/offboard_control_mode", px4_qos
        )
        self._setpoint_pub = self.create_publisher(
            TrajectorySetpoint, "/fmu/in/trajectory_setpoint", px4_qos
        )
        self._safety_cmd_pub = self.create_publisher(
            Twist, "/drone/safety/cmd_vel", cmd_qos
        )

        self.create_subscription(
            VehicleStatus, "/fmu/out/vehicle_status_v2", self._on_vehicle_status, px4_qos
        )
        self.create_subscription(
            VehicleLocalPosition,
            "/fmu/out/vehicle_local_position_v1",
            self._on_local_position,
            px4_qos,
        )
        self.create_subscription(
            VehicleOdometry,
            "/fmu/out/vehicle_odometry",
            self._on_odometry,
            px4_qos,
        )

        self._target_alt_m = target_alt_m
        self._climb_speed_mps = climb_speed_mps
        self._settle_sec = settle_sec
        self._command_period_sec = command_period_sec
        self._command_timeout_sec = command_timeout_sec

        self._use_bridge = use_bridge
        self._cruise_forward_sec = cruise_forward_sec
        self._cruise_speed_mps = cruise_speed_mps
        self._exit_after_hover_sec = exit_after_hover_sec
        self._cruise_ned_vn = cruise_ned_vn
        self._cruise_ned_ve = cruise_ned_ve

        self._arming_state = 0
        self._nav_state = 0
        self._xy_valid = False
        self._z_valid = False
        self._v_xy_valid = False
        self._v_z_valid = False
        self._heading_good_for_control = False
        self._z_ned_m = 0.0
        self._status_seen = False
        self._local_position_seen = False
        self._yaw_ned = 0.0
        self._odometry_seen = False

    def _on_vehicle_status(self, msg: VehicleStatus) -> None:
        self._status_seen = True
        self._arming_state = int(msg.arming_state)
        self._nav_state = int(msg.nav_state)

    def _on_odometry(self, msg: VehicleOdometry) -> None:
        self._odometry_seen = True
        q = msg.q
        self._yaw_ned = math.atan2(
            2.0 * (q[0] * q[3] + q[1] * q[2]),
            1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]),
        )

    def _on_local_position(self, msg: VehicleLocalPosition) -> None:
        self._local_position_seen = True
        self._xy_valid = bool(msg.xy_valid)
        self._z_valid = bool(msg.z_valid)
        self._v_xy_valid = bool(msg.v_xy_valid)
        self._v_z_valid = bool(msg.v_z_valid)
        self._heading_good_for_control = bool(msg.heading_good_for_control)
        self._z_ned_m = float(msg.z)

    def localization_ready(self) -> bool:
        return (
            self._local_position_seen
            and self._xy_valid
            and self._z_valid
            and self._v_xy_valid
            and self._v_z_valid
        )

    def current_altitude_m(self) -> float:
        return -self._z_ned_m

    def publish_offboard_heartbeat(
        self,
        vx: float = 0.0,
        vy: float = 0.0,
        vz_ned: float = 0.0,
        yaw_ned: float = float("nan"),
    ) -> None:
        """Publish OffboardControlMode + TrajectorySetpoint (velocity mode).

        yaw_ned=NaN → PX4 holds current heading (default, backwards-compatible).
        Pass a finite value to command the drone to point its nose at that yaw.
        """
        ocm = OffboardControlMode()
        ocm.timestamp = self.get_clock().now().nanoseconds // 1000
        ocm.position = False
        ocm.velocity = True
        ocm.acceleration = False
        ocm.attitude = False
        ocm.body_rate = False
        self._offboard_mode_pub.publish(ocm)

        sp = TrajectorySetpoint()
        sp.timestamp = ocm.timestamp
        sp.position = [float("nan"), float("nan"), float("nan")]
        sp.velocity = [vx, vy, vz_ned]
        sp.yaw = float(yaw_ned)
        sp.yawspeed = 0.0
        self._setpoint_pub.publish(sp)

    def publish_safety_twist(self, vz_up_mps: float) -> None:
        msg = Twist()
        msg.linear.x = 0.0
        msg.linear.y = 0.0
        msg.linear.z = vz_up_mps
        msg.angular.x = 0.0
        msg.angular.y = 0.0
        msg.angular.z = 0.0
        self._safety_cmd_pub.publish(msg)

    def send_vehicle_command(
        self,
        command: int,
        param1: float = 0.0,
        param2: float = 0.0,
    ) -> None:
        msg = VehicleCommand()
        msg.timestamp = self.get_clock().now().nanoseconds // 1000
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self._vehicle_command_pub.publish(msg)

    def spin_until(self, predicate, timeout_sec: float, heartbeat: bool = False) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if heartbeat:
                self.publish_offboard_heartbeat()
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                return True
        return predicate()

    def run(self) -> int:
        self.get_logger().info("Waiting for PX4 status and local position...")
        if not self.spin_until(
            lambda: self._status_seen and self._local_position_seen,
            timeout_sec=self._command_timeout_sec,
        ):
            self.get_logger().error("PX4 status/local position did not appear in time.")
            return 1

        self.get_logger().info("Waiting for valid local position before motion...")
        if not self.spin_until(self.localization_ready, timeout_sec=self._command_timeout_sec):
            self.get_logger().error(
                "Localization not ready: "
                f"xy_valid={self._xy_valid} z_valid={self._z_valid} "
                f"v_xy_valid={self._v_xy_valid} v_z_valid={self._v_z_valid} "
                f"heading_good_for_control={self._heading_good_for_control}"
            )
            return 1

        self.get_logger().info(f"Localization valid. Settling for {self._settle_sec:.1f}s...")
        settle_deadline = time.monotonic() + self._settle_sec
        while time.monotonic() < settle_deadline:
            if not self._use_bridge:
                self.publish_offboard_heartbeat()
            rclpy.spin_once(self, timeout_sec=0.02)

        if not self._use_bridge:
            self.get_logger().info("Publishing offboard heartbeat for 2s before mode switch...")
            heartbeat_deadline = time.monotonic() + 2.0
            while time.monotonic() < heartbeat_deadline:
                self.publish_offboard_heartbeat()
                rclpy.spin_once(self, timeout_sec=0.02)
        else:
            self.get_logger().info("Using px4_bridge for offboard heartbeat (--use-bridge)")
            time.sleep(1.0)

        self.get_logger().info("Requesting OFFBOARD mode...")
        mode_deadline = time.monotonic() + self._command_timeout_sec
        while time.monotonic() < mode_deadline:
            if not self._use_bridge:
                self.publish_offboard_heartbeat()
            self.send_vehicle_command(
                VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                1.0,
                6.0,
            )
            if self.spin_until(
                lambda: self._nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD,
                timeout_sec=self._command_period_sec,
            ):
                break
        if self._nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
            self.get_logger().error("OFFBOARD mode was not accepted.")
            return 1

        self.get_logger().info("OFFBOARD accepted. Requesting ARM...")
        arm_deadline = time.monotonic() + self._command_timeout_sec
        while time.monotonic() < arm_deadline:
            if not self._use_bridge:
                self.publish_offboard_heartbeat()
            self.send_vehicle_command(
                VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                1.0,
            )
            if self.spin_until(
                lambda: self._arming_state == VehicleStatus.ARMING_STATE_ARMED,
                timeout_sec=self._command_period_sec,
            ):
                break
        if self._arming_state != VehicleStatus.ARMING_STATE_ARMED:
            self.get_logger().error("ARM was not accepted.")
            return 1

        self.get_logger().info(
            f"Armed. Climbing to {self._target_alt_m:.2f} m at {self._climb_speed_mps:.2f} m/s..."
        )
        climb_deadline = time.monotonic() + max(
            self._command_timeout_sec,
            (self._target_alt_m / max(self._climb_speed_mps, 0.01)) + 5.0,
        )

        if self._use_bridge:
            # Climb via twist_mux safety channel → px4_bridge → PX4
            while time.monotonic() < climb_deadline:
                self.publish_safety_twist(self._climb_speed_mps)
                rclpy.spin_once(self, timeout_sec=0.02)
                if self.current_altitude_m() >= self._target_alt_m:
                    break
            self.publish_safety_twist(0.0)
            for _ in range(15):
                self.publish_safety_twist(0.0)
                rclpy.spin_once(self, timeout_sec=0.02)
        else:
            # Climb via direct TrajectorySetpoint (NED: negative vz = up)
            climb_vz_ned = -self._climb_speed_mps
            while time.monotonic() < climb_deadline:
                self.publish_offboard_heartbeat(vz_ned=climb_vz_ned)
                rclpy.spin_once(self, timeout_sec=0.02)
                if self.current_altitude_m() >= self._target_alt_m:
                    break
            for _ in range(15):
                self.publish_offboard_heartbeat()
                rclpy.spin_once(self, timeout_sec=0.02)

        if self.current_altitude_m() < self._target_alt_m * 0.8:
            self.get_logger().error(
                f"Takeoff incomplete. Current altitude: {self.current_altitude_m():.2f} m"
            )
            return 1

        self.get_logger().info(
            f"Takeoff complete. Current altitude: {self.current_altitude_m():.2f} m."
        )

        if self._cruise_forward_sec > 0.0 and not self._use_bridge:
            if not self._odometry_seen:
                self.get_logger().warn(
                    "No odometry yet — cruise uses yaw=0 (may not match aisle heading)."
                )
            if self._cruise_ned_vn is not None or self._cruise_ned_ve is not None:
                vn = 0.0 if self._cruise_ned_vn is None else self._cruise_ned_vn
                ve = 0.0 if self._cruise_ned_ve is None else self._cruise_ned_ve
                self.get_logger().info(
                    f"Cruise: fixed NED vn={vn:.3f} ve={ve:.3f} m/s for "
                    f"{self._cruise_forward_sec:.1f} s (warehouse aisle / C.6)…"
                )
            else:
                self.get_logger().info(
                    f"Cruise: {self._cruise_speed_mps:.2f} m/s NED horizontal for "
                    f"{self._cruise_forward_sec:.1f} s (along current yaw)…"
                )
            t_end = time.monotonic() + self._cruise_forward_sec
            while time.monotonic() < t_end:
                if self._cruise_ned_vn is not None or self._cruise_ned_ve is not None:
                    vn = 0.0 if self._cruise_ned_vn is None else self._cruise_ned_vn
                    ve = 0.0 if self._cruise_ned_ve is None else self._cruise_ned_ve
                else:
                    psi = self._yaw_ned
                    vn = self._cruise_speed_mps * math.cos(psi)
                    ve = self._cruise_speed_mps * math.sin(psi)
                self.publish_offboard_heartbeat(vx=vn, vy=ve, vz_ned=0.0)
                rclpy.spin_once(self, timeout_sec=0.05)
            self.get_logger().info("Cruise finished — hovering (offboard). Ctrl+C to exit.")

        if self._exit_after_hover_sec > 0.0:
            self.get_logger().info(
                f"Exit-after-hover: holding {self._exit_after_hover_sec:.1f}s then exiting "
                "(hand off to px4_bridge / rack_follower)."
            )
            t_end = time.monotonic() + self._exit_after_hover_sec
            while time.monotonic() < t_end and rclpy.ok():
                if self._use_bridge:
                    self.publish_safety_twist(0.0)
                else:
                    self.publish_offboard_heartbeat()
                rclpy.spin_once(self, timeout_sec=0.05)
            return 0

        self.get_logger().info(
            "Releasing script output; holding hover until interrupted."
        )
        while rclpy.ok():
            if not self._use_bridge:
                self.publish_offboard_heartbeat()
            rclpy.spin_once(self, timeout_sec=0.05)
        return 0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Take off using PX4 vehicle commands plus twist_mux safety topic.",
    )
    parser.add_argument("--target-alt", type=float, default=1.5, help="Target altitude in meters")
    parser.add_argument("--climb-speed", type=float, default=0.6, help="Climb speed in m/s")
    parser.add_argument("--settle-sec", type=float, default=10.0, help="Post-EKF settle time")
    parser.add_argument(
        "--command-period-sec",
        type=float,
        default=1.0,
        help="Delay between repeated ARM/OFFBOARD requests",
    )
    parser.add_argument(
        "--command-timeout-sec",
        type=float,
        default=20.0,
        help="Timeout per phase",
    )
    parser.add_argument(
        "--use-bridge",
        action="store_true",
        default=False,
        help="Rely on px4_bridge for OffboardControlMode heartbeat; "
             "climb via /drone/safety/cmd_vel through twist_mux",
    )
    parser.add_argument(
        "--cruise-forward-sec",
        type=float,
        default=0.0,
        help="After takeoff, fly forward in horizontal plane at --cruise-speed for this many "
             "seconds (direct TrajectorySetpoint only; ignored with --use-bridge).",
    )
    parser.add_argument(
        "--cruise-speed",
        type=float,
        default=0.22,
        help="Horizontal speed in m/s (NED) during cruise segment.",
    )
    parser.add_argument(
        "--use-sim-time",
        action="store_true",
        default=False,
        help="Set use_sim_time=true (Gazebo + /clock).",
    )
    parser.add_argument(
        "--exit-after-hover-sec",
        type=float,
        default=0.0,
        metavar="SEC",
        help="After takeoff (+ optional cruise), hold hover SEC seconds then exit cleanly. "
             "Use with --use-bridge so px4_bridge can take over (loop2_barcode + rack_follower).",
    )
    parser.add_argument(
        "--cruise-ned-vn",
        type=float,
        default=None,
        metavar="MPS",
        help="If set with --cruise-forward-sec, use this NED north velocity (inertial) "
             "instead of projecting --cruise-speed along yaw. C.6 / warehouse: try 0.12–0.16.",
    )
    parser.add_argument(
        "--cruise-ned-ve",
        type=float,
        default=None,
        metavar="MPS",
        help="If set, use this NED east velocity during cruise (see --cruise-ned-vn).",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)
    node = OffboardTakeoff(
        target_alt_m=args.target_alt,
        climb_speed_mps=args.climb_speed,
        settle_sec=args.settle_sec,
        command_period_sec=args.command_period_sec,
        command_timeout_sec=args.command_timeout_sec,
        use_bridge=args.use_bridge,
        cruise_forward_sec=args.cruise_forward_sec,
        cruise_speed_mps=args.cruise_speed,
        use_sim_time=args.use_sim_time,
        exit_after_hover_sec=args.exit_after_hover_sec,
        cruise_ned_vn=args.cruise_ned_vn,
        cruise_ned_ve=args.cruise_ned_ve,
    )
    try:
        return node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
