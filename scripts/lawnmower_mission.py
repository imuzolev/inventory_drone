#!/usr/bin/env python3
"""
Lawnmower-pattern mission: scan both shelves at 3 height levels.

Pattern (left shelf, ascending):
  L1 forward → climb → L2 backward → climb → L3 forward
Transition: yaw 180°, move to right shelf
Pattern (right shelf, descending):
  L3 backward → descend → L2 forward → descend → L1 backward
Return to start, land.

Usage:
  # Terminal 1: bash scripts/launch_sim.sh
  # Terminal 2: ros2 launch drone_bringup loop2.launch.py
  # Terminal 3: python3 scripts/lawnmower_mission.py --use-sim-time --use-bridge
"""

from __future__ import annotations

import argparse
import math
import time
from dataclasses import dataclass
from enum import Enum, auto
from typing import List

import numpy as np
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
from std_msgs.msg import String


class SegmentType(Enum):
    NAV = auto()       # P-control all axes to reach waypoint
    SCAN = auto()      # Constant forward speed + P-control lateral/vertical
    YAW = auto()       # Hold position, rotate yaw
    LAND = auto()      # Descend to ground


@dataclass
class Waypoint:
    """Waypoint in PX4 NED local frame (relative to spawn)."""
    north: float
    east: float
    down: float
    yaw: float          # NED yaw (rad), 0=North, pi/2=East
    segment_type: SegmentType
    label: str = ""


def normalize_angle(a: float) -> float:
    """Wrap angle to [-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def build_waypoints(
    aisle_length: float,
    shelf_offset: float,
    level_heights: list[float],
    scan_alt_offset: float,
) -> list[Waypoint]:
    """Build the lawnmower waypoint sequence.

    Coordinate mapping (verified empirically):
      Gazebo +X = NED East,  Gazebo +Y = NED North,  Gazebo +Z = NED -Down
      PX4 initial yaw ≈ π/2 (facing East = along Gazebo +X aisle).

    Aisle runs along East axis (0 to aisle_length).
    Left shelf (Gazebo Y+) = NED North (+shelf_offset).
    Right shelf (Gazebo Y-) = NED North (-shelf_offset).

    Left shelf scan yaw  = π/2  (facing East, camera points North = left shelf)
    Right shelf scan yaw = -π/2 (facing West, camera points South = right shelf)
    """
    wps: list[Waypoint] = []
    e_end = aisle_length  # East coordinate at end of aisle

    YAW_LEFT = math.pi / 2    # facing East, camera faces North (left shelf)
    YAW_RIGHT = -math.pi / 2  # facing West, camera faces South (right shelf)

    def alt_to_down(z_agl: float) -> float:
        return -(z_agl - scan_alt_offset)

    # --- Takeoff to first scan height ---
    h0 = level_heights[0]
    wps.append(Waypoint(0, 0, alt_to_down(h0), YAW_LEFT, SegmentType.NAV, "Takeoff hover"))

    # --- Left shelf (yaw=π/2, camera faces North = Gazebo +Y = left shelf) ---
    for i, h in enumerate(level_heights):
        d = alt_to_down(h)
        going_forward = (i % 2 == 0)
        start_e = 0.0 if going_forward else e_end
        end_e = e_end if going_forward else 0.0

        # Move to scan start position (lateral + altitude)
        wps.append(Waypoint(shelf_offset, start_e, d, YAW_LEFT, SegmentType.NAV,
                            f"Left L{i+1} position"))
        # Scan leg along East axis
        wps.append(Waypoint(shelf_offset, end_e, d, YAW_LEFT, SegmentType.SCAN,
                            f"Left L{i+1} scan"))

    # --- Transition to right shelf ---
    last_h = level_heights[-1]
    d_last = alt_to_down(last_h)
    last_e = e_end if (len(level_heights) % 2 == 1) else 0.0
    # Move to center
    wps.append(Waypoint(0, last_e, d_last, YAW_LEFT, SegmentType.NAV, "Center transition"))
    # Yaw to -π/2 (face West, camera on right shelf)
    wps.append(Waypoint(0, last_e, d_last, YAW_RIGHT, SegmentType.YAW, "Yaw to right"))
    # Move to right shelf position
    wps.append(Waypoint(-shelf_offset, last_e, d_last, YAW_RIGHT, SegmentType.NAV,
                        "Right shelf position"))

    # --- Right shelf (yaw=-π/2, camera faces South = Gazebo -Y = right shelf) ---
    reversed_levels = list(reversed(level_heights))
    for i, h in enumerate(reversed_levels):
        d = alt_to_down(h)
        if i == 0:
            start_e = last_e
            end_e = 0.0 if last_e == e_end else e_end
        else:
            going_same = (i % 2 == 0)
            if going_same:
                start_e = last_e
                end_e = 0.0 if last_e == e_end else e_end
            else:
                start_e = 0.0 if last_e == e_end else e_end
                end_e = last_e

        wps.append(Waypoint(-shelf_offset, start_e, d, YAW_RIGHT, SegmentType.NAV,
                            f"Right L{len(level_heights)-i} position"))
        wps.append(Waypoint(-shelf_offset, end_e, d, YAW_RIGHT, SegmentType.SCAN,
                            f"Right L{len(level_heights)-i} scan"))

    # --- Return to start ---
    final_e = wps[-1].east
    wps.append(Waypoint(0, final_e, alt_to_down(level_heights[0]), YAW_RIGHT,
                        SegmentType.NAV, "Return center"))
    wps.append(Waypoint(0, 0, alt_to_down(level_heights[0]), YAW_LEFT,
                        SegmentType.YAW, "Yaw to start"))
    wps.append(Waypoint(0, 0, alt_to_down(level_heights[0]), YAW_LEFT,
                        SegmentType.NAV, "Return home"))
    wps.append(Waypoint(0, 0, 0.0, YAW_LEFT, SegmentType.LAND, "Land"))

    return wps


class LawnmowerMission(Node):
    """Lawnmower pattern mission node."""

    def __init__(self, args: argparse.Namespace) -> None:
        from rclpy.parameter import Parameter

        overrides = []
        if args.use_sim_time:
            overrides.append(Parameter("use_sim_time", value=True))
        super().__init__("lawnmower_mission", parameter_overrides=overrides)

        # --- Parameters ---
        self._scan_speed = args.scan_speed
        self._transit_speed = args.transit_speed
        self._kp_xy = args.kp_xy
        self._kp_z = args.kp_z
        self._yaw_speed = args.yaw_speed
        self._wp_tol_xy = args.wp_tol_xy
        self._wp_tol_z = args.wp_tol_z
        self._yaw_tol = args.yaw_tol
        self._max_err = args.max_position_error
        self._east_limit = args.east_limit
        self._use_bridge = args.use_bridge
        self._settle_sec = args.settle_sec
        self._climb_speed = args.climb_speed

        # --- Build waypoints ---
        levels = [float(x) for x in args.level_heights.split(",")]
        self._waypoints = build_waypoints(
            aisle_length=args.aisle_length,
            shelf_offset=args.shelf_offset,
            level_heights=levels,
            scan_alt_offset=args.spawn_alt,
        )
        self._wp_idx = 0

        # --- QoS ---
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

        # --- Publishers ---
        self._vehicle_command_pub = self.create_publisher(
            VehicleCommand, "/fmu/in/vehicle_command", px4_qos)
        self._offboard_mode_pub = self.create_publisher(
            OffboardControlMode, "/fmu/in/offboard_control_mode", px4_qos)
        self._setpoint_pub = self.create_publisher(
            TrajectorySetpoint, "/fmu/in/trajectory_setpoint", px4_qos)
        self._mission_cmd_pub = self.create_publisher(
            Twist, "/drone/mission/cmd_vel", cmd_qos)
        self._safety_cmd_pub = self.create_publisher(
            Twist, "/drone/safety/cmd_vel", cmd_qos)
        self._status_pub = self.create_publisher(
            String, "/drone/lawnmower/status", cmd_qos)

        # --- Subscribers ---
        self.create_subscription(
            VehicleStatus, "/fmu/out/vehicle_status_v2",
            self._on_vehicle_status, px4_qos)
        self.create_subscription(
            VehicleLocalPosition, "/fmu/out/vehicle_local_position_v1",
            self._on_local_position, px4_qos)
        self.create_subscription(
            VehicleOdometry, "/fmu/out/vehicle_odometry",
            self._on_odometry, px4_qos)

        # --- State ---
        self._arming_state = 0
        self._nav_state = 0
        self._status_seen = False
        self._local_position_seen = False
        self._odometry_seen = False
        self._xy_valid = False
        self._z_valid = False
        self._v_xy_valid = False
        self._v_z_valid = False
        self._z_ned = 0.0
        self._north = 0.0
        self._east = 0.0
        self._down = 0.0
        self._yaw_ned = 0.0
        self._mission_phase = "INIT"

        self._log_waypoints()

    def _log_waypoints(self) -> None:
        self.get_logger().info(f"Lawnmower mission: {len(self._waypoints)} waypoints")
        for i, wp in enumerate(self._waypoints):
            self.get_logger().info(
                f"  WP{i:2d} [{wp.segment_type.name:4s}] "
                f"N={wp.north:6.1f} E={wp.east:5.2f} D={wp.down:5.1f} "
                f"yaw={math.degrees(wp.yaw):6.1f}° | {wp.label}"
            )

    # --- Callbacks ---
    def _on_vehicle_status(self, msg: VehicleStatus) -> None:
        self._status_seen = True
        self._arming_state = int(msg.arming_state)
        self._nav_state = int(msg.nav_state)

    def _on_local_position(self, msg: VehicleLocalPosition) -> None:
        self._local_position_seen = True
        self._xy_valid = bool(msg.xy_valid)
        self._z_valid = bool(msg.z_valid)
        self._v_xy_valid = bool(msg.v_xy_valid)
        self._v_z_valid = bool(msg.v_z_valid)
        self._z_ned = float(msg.z)

    def _on_odometry(self, msg: VehicleOdometry) -> None:
        self._odometry_seen = True
        self._north = float(msg.position[0])
        self._east = float(msg.position[1])
        self._down = float(msg.position[2])
        q = msg.q
        self._yaw_ned = math.atan2(
            2.0 * (q[0] * q[3] + q[1] * q[2]),
            1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]),
        )

    # --- Helpers ---
    def localization_ready(self) -> bool:
        return (self._local_position_seen and self._xy_valid
                and self._z_valid and self._v_xy_valid and self._v_z_valid)

    def current_alt(self) -> float:
        return -self._z_ned

    def _publish_status(self, text: str) -> None:
        if text != self._mission_phase:
            self._mission_phase = text
            self.get_logger().info(f"[STATUS] {text}")
        msg = String()
        msg.data = text
        self._status_pub.publish(msg)

    def _publish_offboard_heartbeat(
        self, vn: float = 0.0, ve: float = 0.0, vd: float = 0.0
    ) -> None:
        ts = self.get_clock().now().nanoseconds // 1000
        ocm = OffboardControlMode()
        ocm.timestamp = ts
        ocm.position = False
        ocm.velocity = True
        ocm.acceleration = False
        ocm.attitude = False
        ocm.body_rate = False
        self._offboard_mode_pub.publish(ocm)

        sp = TrajectorySetpoint()
        sp.timestamp = ts
        sp.position = np.array([float("nan")] * 3, dtype=np.float32)
        sp.velocity = np.array([vn, ve, vd], dtype=np.float32)
        sp.yaw = float("nan")
        sp.yawspeed = 0.0
        self._setpoint_pub.publish(sp)

    def _publish_position_setpoint(
        self, north: float, east: float, down: float, yaw: float
    ) -> None:
        """Publish position setpoint directly to PX4 (bypasses twist_mux)."""
        ts = self.get_clock().now().nanoseconds // 1000
        ocm = OffboardControlMode()
        ocm.timestamp = ts
        ocm.position = True
        ocm.velocity = False
        ocm.acceleration = False
        ocm.attitude = False
        ocm.body_rate = False
        self._offboard_mode_pub.publish(ocm)

        sp = TrajectorySetpoint()
        sp.timestamp = ts
        sp.position = np.array([north, east, down], dtype=np.float32)
        sp.velocity = np.array([float("nan")] * 3, dtype=np.float32)
        sp.yaw = yaw
        sp.yawspeed = float("nan")
        self._setpoint_pub.publish(sp)

    def _publish_mission_twist(
        self, vx_body: float, vy_body: float, vz_body: float, yawspeed: float = 0.0
    ) -> None:
        """Publish body-frame FLU Twist to safety channel (priority 100)
        to override rack_follower during lawnmower mission."""
        msg = Twist()
        msg.linear.x = vx_body
        msg.linear.y = vy_body
        msg.linear.z = vz_body
        msg.angular.z = yawspeed
        # Use safety channel to ensure no interference from rack_follower
        self._safety_cmd_pub.publish(msg)

    def _publish_safety_twist(self, vz_up: float = 0.0) -> None:
        msg = Twist()
        msg.linear.z = vz_up
        self._safety_cmd_pub.publish(msg)

    def _send_vehicle_command(
        self, command: int, param1: float = 0.0, param2: float = 0.0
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

    def _spin_until(self, predicate, timeout_sec: float, heartbeat: bool = False) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if heartbeat:
                self._publish_offboard_heartbeat()
            rclpy.spin_once(self, timeout_sec=0.02)
            if predicate():
                return True
        return predicate()

    # --- Position controller ---
    def _compute_body_velocity(self, wp: Waypoint) -> tuple[float, float, float, float]:
        """Compute body-frame velocity command toward waypoint.

        Returns (vx_body, vy_body, vz_body, yawspeed).
        """
        # Error in NED
        err_n = wp.north - self._north
        err_e = wp.east - self._east
        err_d = wp.down - self._down
        err_yaw = normalize_angle(wp.yaw - self._yaw_ned)

        # Safety: boundary check on North axis (lateral to shelves)
        if abs(self._north) > self._east_limit:
            self.get_logger().warn(
                f"SAFETY: North={self._north:.2f} exceeds limit {self._east_limit:.2f}! "
                "Pushing back to center."
            )
            err_n = -self._north * 0.5  # push back toward center

        psi = self._yaw_ned

        if wp.segment_type == SegmentType.YAW:
            # Hold position, rotate
            vn = self._kp_xy * err_n
            ve = self._kp_xy * err_e
            vd = self._kp_z * err_d
            # Clamp position hold
            vn = max(-self._transit_speed, min(self._transit_speed, vn))
            ve = max(-self._transit_speed, min(self._transit_speed, ve))
            vd = max(-self._transit_speed, min(self._transit_speed, vd))
            # Rotate to body
            vx = vn * math.cos(psi) + ve * math.sin(psi)
            vy = vn * math.sin(psi) - ve * math.cos(psi)
            vz = -vd
            yawspeed = max(-self._yaw_speed, min(self._yaw_speed, err_yaw * 1.5))
            return vx, vy, vz, yawspeed

        if wp.segment_type == SegmentType.SCAN:
            # Scanning leg: constant speed along aisle (East axis), P-control lateral + altitude
            scan_dir_e = 1.0 if err_e > 0 else -1.0
            # NED velocity: constant aisle speed on East, P-control North (lateral) + vertical
            ve = scan_dir_e * self._scan_speed
            vn = max(-self._transit_speed, min(self._transit_speed, self._kp_xy * err_n))
            vd = max(-self._transit_speed, min(self._transit_speed, self._kp_z * err_d))
            # Slow down near endpoint
            dist_e = abs(err_e)
            if dist_e < 1.0:
                ve = scan_dir_e * max(0.1, self._scan_speed * dist_e)
            # Rotate to body frame
            vx = vn * math.cos(psi) + ve * math.sin(psi)
            vy = vn * math.sin(psi) - ve * math.cos(psi)
            vz = -vd
            # Yaw hold
            yawspeed = max(-self._yaw_speed, min(self._yaw_speed, err_yaw * 1.0))
            return vx, vy, vz, yawspeed

        if wp.segment_type == SegmentType.LAND:
            # Descend
            vn = max(-self._transit_speed, min(self._transit_speed, self._kp_xy * err_n))
            ve = max(-self._transit_speed, min(self._transit_speed, self._kp_xy * err_e))
            # Slow descent
            vd = 0.15 if self._down < wp.down else 0.0
            vx = vn * math.cos(psi) + ve * math.sin(psi)
            vy = vn * math.sin(psi) - ve * math.cos(psi)
            vz = -vd
            yawspeed = max(-self._yaw_speed, min(self._yaw_speed, err_yaw * 1.0))
            return vx, vy, vz, yawspeed

        # NAV: P-control all axes
        vn = max(-self._transit_speed, min(self._transit_speed, self._kp_xy * err_n))
        ve = max(-self._transit_speed, min(self._transit_speed, self._kp_xy * err_e))
        vd = max(-self._transit_speed, min(self._transit_speed, self._kp_z * err_d))
        vx = vn * math.cos(psi) + ve * math.sin(psi)
        vy = vn * math.sin(psi) - ve * math.cos(psi)
        vz = -vd
        yawspeed = max(-self._yaw_speed, min(self._yaw_speed, err_yaw * 1.0))
        return vx, vy, vz, yawspeed

    def _waypoint_reached(self, wp: Waypoint) -> bool:
        err_n = wp.north - self._north
        err_e = wp.east - self._east
        err_d = wp.down - self._down
        dist_xy = math.sqrt(err_n ** 2 + err_e ** 2)
        dist_z = abs(err_d)
        err_yaw = abs(normalize_angle(wp.yaw - self._yaw_ned))

        if wp.segment_type == SegmentType.YAW:
            return dist_xy < self._wp_tol_xy * 2 and dist_z < self._wp_tol_z * 2 and err_yaw < self._yaw_tol

        if wp.segment_type == SegmentType.LAND:
            return self.current_alt() < 0.15

        if wp.segment_type == SegmentType.SCAN:
            # For scan legs, only check East (aisle) progress (+ reasonable lateral/alt)
            return abs(err_e) < self._wp_tol_xy and dist_z < self._wp_tol_z * 2

        return dist_xy < self._wp_tol_xy and dist_z < self._wp_tol_z

    # --- Main run ---
    def run(self) -> int:
        # Phase 1: Wait for PX4
        self._publish_status("WAITING_PX4")
        self.get_logger().info("Waiting for PX4 status and position...")
        if not self._spin_until(
            lambda: self._status_seen and self._local_position_seen,
            timeout_sec=30.0,
        ):
            self.get_logger().error("PX4 not responding.")
            return 1

        self.get_logger().info("Waiting for valid localization...")
        if not self._spin_until(self.localization_ready, timeout_sec=30.0):
            self.get_logger().error("Localization not ready.")
            return 1

        # Phase 2: Settle
        self._publish_status("SETTLING")
        self.get_logger().info(f"Settling for {self._settle_sec:.1f}s...")
        t_end = time.monotonic() + self._settle_sec
        while time.monotonic() < t_end:
            # Send position heartbeat at current position (hold still)
            self._publish_position_setpoint(
                self._north, self._east, self._down, self._yaw_ned)
            rclpy.spin_once(self, timeout_sec=0.02)

        # Phase 3: OFFBOARD + ARM
        self._publish_status("ARMING")
        self.get_logger().info("Sending position heartbeat 2s before mode switch...")
        t_end = time.monotonic() + 2.0
        while time.monotonic() < t_end:
            self._publish_position_setpoint(
                self._north, self._east, self._down, self._yaw_ned)
            rclpy.spin_once(self, timeout_sec=0.02)

        self.get_logger().info("Requesting OFFBOARD mode...")
        for _ in range(30):
            self._publish_position_setpoint(
                self._north, self._east, self._down, self._yaw_ned)
            self._send_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
            if self._spin_until(
                lambda: self._nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD,
                timeout_sec=1.0,
            ):
                break
        if self._nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
            self.get_logger().error("OFFBOARD not accepted.")
            return 1

        self.get_logger().info("OFFBOARD OK. Arming...")
        for _ in range(30):
            self._publish_position_setpoint(
                self._north, self._east, self._down, self._yaw_ned)
            self._send_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
            if self._spin_until(
                lambda: self._arming_state == VehicleStatus.ARMING_STATE_ARMED,
                timeout_sec=1.0,
            ):
                break
        if self._arming_state != VehicleStatus.ARMING_STATE_ARMED:
            self.get_logger().error("ARM not accepted.")
            return 1
        self.get_logger().info("Armed!")

        # Phase 4+5: Position-mode waypoint tracking
        # Use PX4 position controller directly — much more stable than velocity-mode
        self._publish_status("MISSION_START")
        self.get_logger().info("Starting position-mode waypoint tracking...")

        self._wp_idx = 0
        while self._wp_idx < len(self._waypoints) and rclpy.ok():
            wp = self._waypoints[self._wp_idx]
            self._publish_status(
                f"WP{self._wp_idx}/{len(self._waypoints)-1} "
                f"[{wp.segment_type.name}] {wp.label}"
            )

            stall_t = time.monotonic()
            last_log_s = -1
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.01)

                # For SCAN legs: interpolate position along East axis at scan_speed
                if wp.segment_type == SegmentType.SCAN:
                    elapsed = time.monotonic() - stall_t
                    prev_wp = self._waypoints[self._wp_idx - 1]
                    # Direction along East
                    total_dist_e = wp.east - prev_wp.east
                    if abs(total_dist_e) > 0.1:
                        dir_e = 1.0 if total_dist_e > 0 else -1.0
                        progress_e = dir_e * self._scan_speed * elapsed
                        target_e = prev_wp.east + progress_e
                        # Clamp to not overshoot
                        if dir_e > 0:
                            target_e = min(target_e, wp.east)
                        else:
                            target_e = max(target_e, wp.east)
                    else:
                        target_e = wp.east
                    self._publish_position_setpoint(wp.north, target_e, wp.down, wp.yaw)
                else:
                    # NAV/YAW/LAND: go directly to waypoint position
                    self._publish_position_setpoint(wp.north, wp.east, wp.down, wp.yaw)

                # Check if reached
                if self._waypoint_reached(wp):
                    self.get_logger().info(
                        f"WP{self._wp_idx} reached. "
                        f"Pos: N={self._north:.2f} E={self._east:.2f} "
                        f"D={self._down:.2f} yaw={math.degrees(self._yaw_ned):.1f}°"
                    )
                    break

                # Periodic logging
                elapsed = time.monotonic() - stall_t
                log_s = int(elapsed) // 5
                if log_s != last_log_s:
                    last_log_s = log_s
                    self.get_logger().info(
                        f"  t={elapsed:.0f}s N={self._north:.2f} E={self._east:.2f} "
                        f"D={self._down:.2f} yaw={math.degrees(self._yaw_ned):.0f}°"
                    )

                # Timeout
                timeout = 180.0 if wp.segment_type == SegmentType.SCAN else 45.0
                if elapsed > timeout:
                    self.get_logger().warn(
                        f"WP{self._wp_idx} timeout ({timeout:.0f}s). Skipping."
                    )
                    break

            self._wp_idx += 1

        # Phase 6: Land (disarm)
        self._publish_status("LANDING")
        self.get_logger().info("Mission complete. Sending LAND / DISARM...")
        # Stop all motion
        for _ in range(50):
            self._publish_mission_twist(0.0, 0.0, 0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.02)

        # Send LAND command
        self._send_vehicle_command(
            VehicleCommand.VEHICLE_CMD_NAV_LAND,
        )
        time.sleep(2.0)

        # Disarm
        self._send_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0,
        )

        self._publish_status("COMPLETE")
        self.get_logger().info("Lawnmower mission COMPLETE.")
        return 0


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Lawnmower scan mission")
    p.add_argument("--scan-speed", type=float, default=0.3, help="Forward speed during scanning (m/s)")
    p.add_argument("--transit-speed", type=float, default=0.4, help="Max speed during transitions (m/s)")
    p.add_argument("--kp-xy", type=float, default=0.8, help="P-gain for XY position control")
    p.add_argument("--kp-z", type=float, default=1.0, help="P-gain for Z position control")
    p.add_argument("--yaw-speed", type=float, default=0.3, help="Max yaw rate (rad/s)")
    p.add_argument("--wp-tol-xy", type=float, default=0.25, help="Waypoint XY tolerance (m)")
    p.add_argument("--wp-tol-z", type=float, default=0.15, help="Waypoint Z tolerance (m)")
    p.add_argument("--yaw-tol", type=float, default=0.15, help="Yaw tolerance (rad)")
    p.add_argument("--max-position-error", type=float, default=0.8, help="Max error before hover (m)")
    p.add_argument("--east-limit", type=float, default=1.3, help="Max |East| position (m)")
    p.add_argument("--shelf-offset", type=float, default=0.63, help="Lateral offset to shelf (m)")
    p.add_argument("--level-heights", type=str, default="0.8,1.6,2.4",
                   help="Comma-separated scan heights AGL (m)")
    p.add_argument("--aisle-length", type=float, default=18.0, help="Aisle length (m)")
    p.add_argument("--spawn-alt", type=float, default=0.2, help="Spawn altitude AGL (m)")
    p.add_argument("--settle-sec", type=float, default=8.0, help="EKF settle time (s)")
    p.add_argument("--climb-speed", type=float, default=0.5, help="Climb speed (m/s)")
    p.add_argument("--use-bridge", action="store_true",
                   help="Use px4_bridge for offboard heartbeat (requires loop2 running)")
    p.add_argument("--use-sim-time", action="store_true", help="Use simulation time")
    return p.parse_args()


def main() -> None:
    args = parse_args()
    rclpy.init()
    node = LawnmowerMission(args)
    try:
        rc = node.run()
    except KeyboardInterrupt:
        node.get_logger().info("Interrupted.")
        rc = 130
    finally:
        node.destroy_node()
        rclpy.shutdown()
    raise SystemExit(rc)


if __name__ == "__main__":
    main()
