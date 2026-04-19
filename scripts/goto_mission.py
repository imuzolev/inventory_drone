#!/usr/bin/env python3
"""Goto-point mission with A* planning and obstacle avoidance.

User flow:
  T1: bash scripts/start_all_explore.sh simple_room
  T2: ros2 launch drone_bringup explore.launch.py       # SLAM + RViz2
  T3: python3 -u scripts/goto_mission.py --use-sim-time
        - takeoff to --altitude (default 1.0 m)
        - hover at start
        - on each goal (/clicked_point or /goal_pose, frame: map):
            * build inflated occupancy grid from slam_toolbox /map
            * plan A* path, smooth, publish nav_msgs/Path
            * follow with pure-pursuit + reactive LiDAR avoidance
            * if unreachable → red marker, log "goal unreachable", keep hovering
            * if reached (dist < 0.20 m) → green marker, hover, wait for next
        - Ctrl+C → parent cleanup

Only horizontal XY is controlled. Altitude held via parent OffboardTakeoff
_alt_vd() (altitude hold around --altitude). Yaw not controlled.

ENU (slam_toolbox) vs NED (PX4): vN = vy_enu, vE = vx_enu, vD = -vz_enu.

Planner utilities (inflate_occupancy, astar, smooth_path, etc.) and the
obstacle-avoidance blocks (_compute_obstacle_velocity, _trigger_collision_escape)
are reused from explore_mission.py — same inflation/A* behaviour as the
exploration stack so paths look identical.
"""
from __future__ import annotations

import argparse
import math
import threading
import time
from typing import List, Optional, Tuple

import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Empty
from visualization_msgs.msg import Marker

try:
    from tf2_geometry_msgs import do_transform_pose_stamped as _do_tf_pose
except ImportError:  # humble: function sometimes nested
    from tf2_geometry_msgs.tf2_geometry_msgs import (
        do_transform_pose_stamped as _do_tf_pose,
    )

from offboard_takeoff_via_twist_mux import OffboardTakeoff

# Reuse planner utilities from exploration stack — no need to reinvent.
from explore_mission import (
    INFLATE_DESCENT,
    astar,
    clear_around,
    grid_to_world,
    inflate_occupancy,
    path_min_clearance,
    plan_progressive,
    smooth_path,
    world_to_grid,
)


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny, cosy)


def _normalize_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _normalize_angle_deg(a: float) -> float:
    a = a % 360.0
    if a > 180.0:
        a -= 360.0
    return a


# Chassis leg angles that false-trigger close LiDAR rays — identical to
# explore_mission.py filter.
_CHASSIS_ANGLES_DEG = [46.0, -46.0, 134.0, -134.0]
_CHASSIS_HALF_DEG = 8.0


def _is_chassis_ray(angle_body_rad: float, r: float) -> bool:
    if r > 0.35:
        return False
    deg = math.degrees(angle_body_rad)
    for ca in _CHASSIS_ANGLES_DEG:
        if abs(_normalize_angle_deg(deg - ca)) < _CHASSIS_HALF_DEG:
            return True
    return False


class GotoMission(OffboardTakeoff):
    def __init__(self, altitude: float, use_sim_time: bool) -> None:
        super().__init__(
            target_alt_m=altitude,
            climb_speed_mps=0.5,
            settle_sec=8.0,
            command_period_sec=1.0,
            command_timeout_sec=30.0,
            use_bridge=False,
            cruise_forward_sec=0.0,
            cruise_speed_mps=0.0,
            use_sim_time=use_sim_time,
            exit_after_hover_sec=0.0,
        )
        self._altitude = altitude

        # === CONTROL PARAMS ===
        # iter 5: 0.80 → 0.50 — user reports the drone wobbles at 0.80;
        # lower cruise gives the pure-pursuit + obstacle-avoidance loop room
        # to settle without oscillating around the path.
        self._max_speed = 0.50
        self._min_speed = 0.20         # creep speed near obstacles
        self._reach_tol = 0.20         # goal reached tolerance (m)
        self._lookahead = 1.5          # pure-pursuit lookahead (m)

        # === MOVE STATE MACHINE (stop-turn-go + post-turn settle + ramp) ===
        # idle    — hover, no active command
        # turning — |yaw_err| > align_tol, vn=ve=0, only yaw command
        # settling — yaw just aligned, hold vn=ve=0 for _post_turn_settle_sec
        #            so attitude stabilises before translation starts
        # moving  — linear ramp of velocity from 0 to 1.0 over _ramp_sec,
        #            so takeoff from standstill is gradual, not snap-to-max
        self._move_state = "idle"
        self._settle_start_t: Optional[float] = None
        self._move_start_t: Optional[float] = None
        # iter 6: 0.5s → 1.5s — user wants more time for attitude to settle
        # after the turn-in-place before translation begins.
        self._post_turn_settle_sec = 1.5
        self._ramp_sec = 1.5

        # === YAW SLEW-RATE LIMIT ===
        # We don't feed PX4 a raw atan2(vE,vN) setpoint anymore — instead we
        # slew-limit it at _yaw_rate_max so the drone turns gently. 30°/s is
        # slower than PX4's default MPC_YAWRAUTO_MAX (~45°/s). No PX4 param
        # change needed; the slewed setpoint is always ahead of the drone by
        # at most yaw_rate_max*dt, so PX4's controller never "races".
        self._yaw_rate_max = math.radians(30.0)
        self._prev_yaw_cmd: Optional[float] = None
        self._prev_yaw_t: Optional[float] = None
        # Near the goal, stop recomputing yaw so the drone doesn't spin to
        # chase tiny direction jitter when it's about to hover. PX4 holds
        # the last finite yaw setpoint while we send NaN.
        self._no_yaw_zone_m = 0.8

        # === OBSTACLE AVOIDANCE ===
        # iter 6: widened buffers after collisions still happened at 0.40 /
        # 0.70. Earlier slowdown gives PX4 time to brake against inertia.
        self._safety_far = 2.5
        self._safety_near = 0.8
        self._safety_half = math.radians(90.0)

        # === COLLISION EMERGENCY ===
        # iter 6: 0.40→0.45 (earlier trigger), 0.15→0.30 (stronger push),
        # 1.5→2.0s (longer escape window). Old escape distance (0.15·1.5 =
        # 0.22m) was less than the penetration we observed in logs (0.28m+).
        self._collision_range = 0.45
        self._collision_speed = 0.30
        self._collision_duration = 2.0
        self._collision_active_until = 0.0
        self._collision_vec = (0.0, 0.0)

        # === PLANNER ===
        # Monotone clearance chain (iter 6):
        #     collision_range (0.45m)
        #       ≤ inflation_min (10 cells * 0.05 = 0.50m)
        #       ≤ safety_near    (0.80m)
        # Wider inflation forces A* further from walls so pure-pursuit
        # tracking error can't push the drone into collision_range.
        self._inflate_cells = 11         # 55cm @ res 0.05
        self._inflate_descent = [11, 10]  # 55cm → 50cm, both ≥ collision_range
        self._unknown_penalty = 2.0
        self._replan_period = 3.0      # seconds between A* replans while in motion

        # === RETRY / STUCK DETECTION / REROUTE ===
        self._max_unreachable_retries = 5   # retries before truly giving up
        self._stuck_timeout = 10.0          # seconds without progress → add blocked zone & reroute
        self._blocked_zones: List[Tuple[float, float]] = []  # world coords of stuck points
        self._blocked_radius_m = 1.5        # radius of each blocked zone (metres)
        self._max_blocked_zones = 8         # after this many zones, give up
        self._min_path_clearance_m = 0.45   # iter 6: 0.40→0.45, matches collision_range

        # === MISSION MODE / RTH ===
        # IDLE: no goal, hover. GOTO: flying user-clicked goal.
        # RTH: flying back to home (triggered by /drone/goto/rth).
        # LANDING: precision-land in progress / finished.
        self._mode = "IDLE"
        self._home: Optional[Tuple[float, float, float, float]] = None
        self._rth_requested = False
        self._mission_complete = False

        # === PRECISION LANDING (ArUco dock) — copied from explore_mission ===
        self._pland_kp = 0.9
        self._pland_kd = 0.5
        self._pland_max_lat_v = 0.30
        self._pland_descent_v = 0.20
        self._pland_descent_v_slow = 0.08
        self._pland_slow_below_m = 0.5
        self._pland_center_tol = 0.08
        self._pland_descent_soft_m = 0.40
        self._pland_final_alt_m = 0.45
        self._pland_lost_timeout = 2.0
        self._pland_max_duration = 60.0

        self._aruco_pose_cam: Optional[PoseStamped] = None
        self._aruco_last_stamp: float = 0.0
        self._aruco_detected: bool = False

        # Shared cmd (planner thread writes; heartbeat reads under lock).
        # _cmd_yaw_ned = NaN means "hold current heading"; PX4 rotates to this
        # yaw when finite. Set it in the main goto loop so the drone points
        # its nose along the travel direction (avoids diagonal-width collisions
        # from the chassis LiDAR filter at ±46°).
        self._lock = threading.Lock()
        self._cmd_vn = 0.0
        self._cmd_ve = 0.0
        self._cmd_vd = 0.0
        self._cmd_yaw_ned = float("nan")
        # Below this planar speed we don't command a yaw — prevents spinning
        # in place on noise / hover / precision-land lateral corrections.
        self._yaw_cmd_min_speed = 0.15
        # Stop-turn-go: while current NED yaw differs from desired yaw by
        # more than this tolerance, XY velocity is zeroed so the drone
        # rotates in place first. Prevents diagonal motion during the turn
        # (the chassis LiDAR ±46° filter hides close obstacles on that axis).
        self._yaw_align_tol = math.radians(20.0)

        # Turn-escape: in a narrow corridor the drone's prop-tip radius
        # (~0.23m) plus collision_range exceeds the available clearance, so a
        # pure turn-in-place triggers repeated COLLISION and the drone can
        # never complete the rotation. When min clearance drops below this
        # threshold during turning, drift gently in the direction of the
        # largest free sector while yaw keeps slewing toward the target.
        self._turn_escape_clearance = 1.0
        self._turn_escape_speed = 0.12

        # Pose from TF map → base_link.
        self._pos_x = 0.0
        self._pos_y = 0.0
        self._pos_z = 0.0
        self._yaw = 0.0
        self._pose_ok = False

        # Latest goal + plan (protected by _goal_lock to avoid tearing).
        self._goal_lock = threading.Lock()
        self._goal: Optional[Tuple[float, float]] = None
        self._goal_seq = 0
        self._goal_new = False       # set by callback, consumed by planner

        # Latest map + scan.
        self._grid_msg: Optional[OccupancyGrid] = None
        self._scan: Optional[LaserScan] = None

        # --- Subscriptions ---
        goal_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.create_subscription(
            PointStamped, "/clicked_point", self._point_cb, goal_qos
        )
        self.create_subscription(
            PoseStamped, "/goal_pose", self._goal_cb, goal_qos
        )

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        scan_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.create_subscription(OccupancyGrid, "/map", self._map_cb, map_qos)
        self.create_subscription(LaserScan, "/scan", self._scan_cb, scan_qos)

        # RTH "button" — external trigger topic. Empty payload is enough;
        # we only need a signal. Operator publishes via `ros2 topic pub -1`.
        rth_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.create_subscription(Empty, "/drone/goto/rth", self._rth_cb, rth_qos)

        # ArUco dock marker — precision landing after RTH arrival.
        aruco_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.create_subscription(
            PoseStamped, "/drone/perception/aruco/pose",
            self._aruco_pose_cb, aruco_qos,
        )
        self.create_subscription(
            Bool, "/drone/perception/aruco/detected",
            self._aruco_det_cb, aruco_qos,
        )

        # --- Publishers ---
        marker_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        self._marker_pub = self.create_publisher(
            Marker, "/drone/goto/goal_marker", marker_qos
        )
        self._path_pub = self.create_publisher(
            Path, "/drone/goto/path", marker_qos
        )

        # --- TF ---
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self._tf_timer = self.create_timer(0.1, self._poll_tf)

        self._planner_thread = threading.Thread(
            target=self._planner_loop_outer, daemon=True
        )
        self._planner_thread.start()

    # ---- subs / TF ----
    def _map_cb(self, msg: OccupancyGrid) -> None:
        self._grid_msg = msg

    def _scan_cb(self, msg: LaserScan) -> None:
        self._scan = msg

    def _accept_goal(self, gx: float, gy: float, src: str) -> None:
        # During RTH/LANDING, external goals are ignored — RTH is the user's
        # explicit command and takes precedence until complete.
        if self._mode in ("RTH", "LANDING"):
            self.get_logger().warn(
                f"RTH in progress, ignoring new goal from {src} "
                f"({gx:+.2f},{gy:+.2f})"
            )
            return
        # Diagnostics: the #1 cause of "drone doesn't move" is clicking
        # inside reach_tol from the current drone position. Surface this
        # clearly so it's obvious in the log.
        dist = math.hypot(gx - self._pos_x, gy - self._pos_y)
        if not self._pose_ok:
            self.get_logger().warn(
                f"accepting goal but TF map→base_link is not ready — "
                f"pos=(0,0) assumed; clicks near origin will look 'reached' instantly"
            )
        with self._goal_lock:
            self._goal = (gx, gy)
            self._goal_seq += 1
            self._goal_new = True
            seq = self._goal_seq
        self.get_logger().info(
            f"new goal #{seq} from {src}: ({gx:+.2f}, {gy:+.2f})  "
            f"pos=({self._pos_x:+.2f},{self._pos_y:+.2f})  "
            f"dist={dist:.2f}m  reach_tol={self._reach_tol:.2f}m"
        )
        if dist < self._reach_tol:
            self.get_logger().warn(
                f"goal within reach_tol ({dist:.2f} < {self._reach_tol:.2f}m) — "
                f"planner will immediately mark it 'reached'. "
                f"Click FARTHER from the drone icon in RViz2."
            )
        self._publish_goal_marker(gx, gy, state="active")

    def _rth_cb(self, _msg: Empty) -> None:
        # Just raise the flag; the planner loop handles the transition so we
        # don't touch shared state (cur_goal, mode, path) from the callback.
        self._rth_requested = True
        self.get_logger().info("RTH command received")

    def _goal_cb(self, msg: PoseStamped) -> None:
        frame = (msg.header.frame_id or "").lstrip("/")
        if frame and frame != "map":
            self.get_logger().warn(
                f"Ignoring /goal_pose in frame '{msg.header.frame_id}'; expected 'map'"
            )
            return
        self._accept_goal(
            float(msg.pose.position.x), float(msg.pose.position.y), "/goal_pose"
        )

    def _point_cb(self, msg: PointStamped) -> None:
        frame = (msg.header.frame_id or "").lstrip("/")
        if frame and frame != "map":
            self.get_logger().warn(
                f"Ignoring /clicked_point in frame '{msg.header.frame_id}'; expected 'map'"
            )
            return
        self._accept_goal(float(msg.point.x), float(msg.point.y), "/clicked_point")

    def _publish_goal_marker(self, gx: float, gy: float, state: str) -> None:
        """state: 'active' (yellow) | 'reached' (green) | 'unreachable' (red)."""
        m = Marker()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = "goto_goal"
        m.id = 0
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position.x = gx
        m.pose.position.y = gy
        m.pose.position.z = self._altitude
        m.pose.orientation.w = 1.0
        m.scale.x = 0.4
        m.scale.y = 0.4
        m.scale.z = 0.4
        if state == "reached":
            m.color.r, m.color.g, m.color.b = 0.0, 1.0, 0.0
        elif state == "unreachable":
            m.color.r, m.color.g, m.color.b = 1.0, 0.0, 0.0
        else:  # active
            m.color.r, m.color.g, m.color.b = 1.0, 0.9, 0.0
        m.color.a = 1.0
        self._marker_pub.publish(m)

    def _publish_path(self, path_world: List[Tuple[float, float]]) -> None:
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        for (x, y) in path_world:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.position.z = float(self._altitude)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self._path_pub.publish(msg)

    def _poll_tf(self) -> None:
        try:
            tr = self._tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
        except Exception:
            return
        t = tr.transform.translation
        q = tr.transform.rotation
        self._pos_x = float(t.x)
        self._pos_y = float(t.y)
        self._pos_z = float(t.z)
        self._yaw = _yaw_from_quat(q.x, q.y, q.z, q.w)
        self._pose_ok = True

    def _aruco_pose_cb(self, msg: PoseStamped) -> None:
        self._aruco_pose_cam = msg
        self._aruco_last_stamp = time.monotonic()

    def _aruco_det_cb(self, msg: Bool) -> None:
        if not msg.data:
            self._aruco_detected = False
            return
        self._aruco_detected = True
        self._aruco_last_stamp = time.monotonic()

    # ---- heartbeat override: pull from shared cmd under lock ----
    def publish_offboard_heartbeat(
        self, vx: float = 0.0, vy: float = 0.0, vz_ned: float = 0.0
    ) -> None:
        yaw_ned = float("nan")
        if vx == 0.0 and vy == 0.0 and vz_ned == 0.0:
            with self._lock:
                vx = self._cmd_vn
                vy = self._cmd_ve
                vz_ned = self._cmd_vd
                yaw_ned = self._cmd_yaw_ned
        super().publish_offboard_heartbeat(
            vx=vx, vy=vy, vz_ned=vz_ned, yaw_ned=yaw_ned
        )

    def _slew_yaw(self, desired_ned: float) -> float:
        """Rate-limit the yaw setpoint so PX4 rotates at <= _yaw_rate_max.

        On first use (or after a gap > 0.5s of inactivity) we re-seed from
        the drone's current NED yaw so the setpoint doesn't jump.
        """
        now = time.monotonic()
        if (self._prev_yaw_cmd is None
                or not math.isfinite(self._prev_yaw_cmd)
                or self._prev_yaw_t is None
                or (now - self._prev_yaw_t) > 0.5):
            self._prev_yaw_cmd = self._yaw_ned
            self._prev_yaw_t = now
            return self._prev_yaw_cmd
        dt = max(0.01, now - self._prev_yaw_t)
        self._prev_yaw_t = now
        err = _normalize_angle(desired_ned - self._prev_yaw_cmd)
        max_step = self._yaw_rate_max * dt
        step = max(-max_step, min(max_step, err))
        self._prev_yaw_cmd = _normalize_angle(self._prev_yaw_cmd + step)
        return self._prev_yaw_cmd

    # ---- control helpers ----
    def _set_cmd(
        self,
        vn: float,
        ve: float,
        vd: float,
        yaw_ned: float = float("nan"),
    ) -> None:
        """yaw_ned=NaN → hold current heading. Pass a finite NED yaw to
        command the nose-to-motion direction in the main goto loop."""
        with self._lock:
            self._cmd_vn = vn
            self._cmd_ve = ve
            self._cmd_vd = vd
            self._cmd_yaw_ned = yaw_ned

    def _alt_vd(self) -> float:
        err = self._altitude - self.current_altitude_m()
        vz_up = max(-0.3, min(0.3, 0.4 * err))
        return -vz_up

    def _wait_for_takeoff(self) -> bool:
        while rclpy.ok():
            if self.current_altitude_m() >= self._altitude * 0.85:
                return True
            time.sleep(0.2)
        return False

    # ---- obstacle avoidance (copied from explore_mission, kept in sync) ----
    def _compute_obstacle_velocity(
        self, desired_vx_enu: float, desired_vy_enu: float
    ) -> Tuple[float, float, float, bool]:
        scan = self._scan
        if scan is None or scan.angle_increment <= 0.0:
            return desired_vx_enu, desired_vy_enu, float("inf"), False

        desired_yaw = math.atan2(desired_vy_enu, desired_vx_enu)
        desired_speed = math.hypot(desired_vx_enu, desired_vy_enu)
        if desired_speed < 1e-4:
            return 0.0, 0.0, float("inf"), False

        rmin_valid = max(scan.range_min, 0.12)
        ai = scan.angle_increment
        n = len(scan.ranges)

        yaw_rel = _normalize_angle(desired_yaw - self._yaw)
        lo = yaw_rel - self._safety_half
        hi = yaw_rel + self._safety_half
        i_lo = max(0, min(n - 1, int(math.floor((lo - scan.angle_min) / ai))))
        i_hi = max(0, min(n - 1, int(math.ceil((hi - scan.angle_min) / ai))))

        sector_min = float("inf")
        closest_angle_body = 0.0
        for i in range(i_lo, i_hi + 1):
            r = scan.ranges[i]
            angle_body = scan.angle_min + i * ai
            if math.isfinite(r) and r >= rmin_valid and r < sector_min:
                if not _is_chassis_ray(angle_body, r):
                    sector_min = r
                    closest_angle_body = angle_body

        global_min = float("inf")
        for i in range(n):
            r = scan.ranges[i]
            angle_body = scan.angle_min + i * ai
            if math.isfinite(r) and r >= rmin_valid and r < global_min:
                if not _is_chassis_ray(angle_body, r):
                    global_min = r

        if global_min < self._collision_range:
            return desired_vx_enu, desired_vy_enu, global_min, True

        if sector_min > self._safety_far:
            speed_factor = 1.0
        elif sector_min < self._safety_near:
            speed_factor = self._min_speed / max(desired_speed, 0.01)
        else:
            t = (sector_min - self._safety_near) / (self._safety_far - self._safety_near)
            target_speed = self._min_speed + t * (desired_speed - self._min_speed)
            speed_factor = target_speed / max(desired_speed, 0.01)

        vx = desired_vx_enu * speed_factor
        vy = desired_vy_enu * speed_factor

        if sector_min < self._safety_far:
            obstacle_world = self._yaw + closest_angle_body
            t_repulse = 1.0 - max(
                0.0,
                (sector_min - self._safety_near)
                / max(self._safety_far - self._safety_near, 0.01),
            )
            repulse_strength = 0.25 * t_repulse
            repulse_strength = max(0.0, min(0.25, repulse_strength))
            vx += -math.cos(obstacle_world) * repulse_strength
            vy += -math.sin(obstacle_world) * repulse_strength
            total = math.hypot(vx, vy)
            if total > self._max_speed:
                vx *= self._max_speed / total
                vy *= self._max_speed / total

        return vx, vy, sector_min, False

    def _trigger_collision_escape(self) -> None:
        scan = self._scan
        if scan is None or scan.angle_increment <= 0.0:
            return
        rmin_valid = max(scan.range_min, 0.12)
        ai = scan.angle_increment
        worst_r = float("inf")
        worst_angle = 0.0
        for i, r in enumerate(scan.ranges):
            angle_body = scan.angle_min + i * ai
            if math.isfinite(r) and r >= rmin_valid and r < worst_r:
                if not _is_chassis_ray(angle_body, r):
                    worst_r = r
                    worst_angle = angle_body
        if worst_r >= 100.0:
            return
        hit_world = self._yaw + worst_angle
        ex = -math.cos(hit_world) * self._collision_speed
        ey = -math.sin(hit_world) * self._collision_speed
        self._collision_active_until = time.monotonic() + self._collision_duration
        self._collision_vec = (ex, ey)
        self.get_logger().warn(
            f"COLLISION r={worst_r:.2f} angle_body={math.degrees(worst_angle):.1f}° "
            f"→ escape vx={ex:.2f} vy={ey:.2f} for {self._collision_duration:.1f}s"
        )

    def _compute_turn_escape(self) -> Tuple[float, float, float]:
        """While turning in place, drift away from the nearest wall if the
        drone is cornered.

        Returns (vn, ve, min_clearance). Returns (0,0,min_clearance) when
        min clearance ≥ _turn_escape_clearance (normal turn-in-place is safe);
        otherwise a small velocity opposite the closest LiDAR hit so the
        drone rotates AND slowly drifts into open space.
        """
        scan = self._scan
        if scan is None or scan.angle_increment <= 0.0:
            return 0.0, 0.0, float("inf")
        rmin_valid = max(scan.range_min, 0.12)
        ai = scan.angle_increment
        worst_r = float("inf")
        worst_angle = 0.0
        for i, r in enumerate(scan.ranges):
            angle_body = scan.angle_min + i * ai
            if math.isfinite(r) and r >= rmin_valid and r < worst_r:
                if not _is_chassis_ray(angle_body, r):
                    worst_r = r
                    worst_angle = angle_body
        if worst_r >= self._turn_escape_clearance:
            return 0.0, 0.0, worst_r
        hit_world = self._yaw + worst_angle
        ex_enu = -math.cos(hit_world) * self._turn_escape_speed
        ey_enu = -math.sin(hit_world) * self._turn_escape_speed
        # ENU→NED: vN = ey_enu, vE = ex_enu
        return ey_enu, ex_enu, worst_r

    # ---- planning ----
    def _stamp_blocked_zones(
        self, grid: np.ndarray, info: "MapMetaData"  # noqa: F821
    ) -> None:
        """Paint blocked zones onto the occupancy grid as solid obstacles."""
        if not self._blocked_zones:
            return
        res = info.resolution
        h, w = grid.shape
        for bx, by in self._blocked_zones:
            cx, cy = world_to_grid(bx, by, info)
            r_cells = max(1, int(self._blocked_radius_m / res))
            for dy in range(-r_cells, r_cells + 1):
                for dx in range(-r_cells, r_cells + 1):
                    if dx * dx + dy * dy <= r_cells * r_cells:
                        nx, ny = cx + dx, cy + dy
                        if 0 <= nx < w and 0 <= ny < h:
                            grid[ny, nx] = 100  # occupied

    def _plan_to_goal(
        self, gx: float, gy: float
    ) -> Tuple[Optional[List[Tuple[float, float]]], str]:
        """Plan a smoothed A* path from current pose to (gx,gy).

        Uses progressive inflation descent: tries A* with decreasing inflation
        radii (8 → 5 → 3 → 1 → 0 cells) so the drone can squeeze through narrow
        passages when the full-clearance path is blocked.  Stamps blocked zones
        (stuck points) as obstacles and retries without them if all routes are
        cut off.

        After planning, validates that the path has sufficient clearance from
        obstacles.  If the path goes through a bottleneck narrower than
        _min_path_clearance_m, marks the bottleneck as a blocked zone and
        replans to find a wider alternative route.

        Returns (path_world, status). path_world is None when unreachable.
        status: 'ok' | 'unreachable' | 'no_map'
        """
        grid_msg = self._grid_msg
        if grid_msg is None:
            return None, "no_map"
        info = grid_msg.info
        arr = np.asarray(grid_msg.data, dtype=np.int8).reshape(info.height, info.width)

        # Build blocked_zones in the format plan_progressive expects: (x, y, radius_m)
        bz: Optional[List[Tuple[float, float, float]]] = None
        if self._blocked_zones:
            bz = [(bx, by, self._blocked_radius_m) for bx, by in self._blocked_zones]

        path_world, inflate_used = plan_progressive(
            arr, info,
            (self._pos_x, self._pos_y), (gx, gy),
            inflate_levels=self._inflate_descent,
            unknown_penalty=self._unknown_penalty,
            blocked_zones=bz,
        )
        if path_world is None:
            return None, "unreachable"

        # --- Clearance check: reject paths through bottlenecks too narrow ---
        # Skip points near the drone (first ~1.5 m) — the drone is already
        # there, so clearance at its position is irrelevant.  Only check the
        # path AHEAD for genuinely narrow bottlenecks.
        _skip_dist = 1.5
        path_ahead = [
            p for p in path_world
            if math.hypot(p[0] - self._pos_x, p[1] - self._pos_y) > _skip_dist
        ]
        if path_ahead:
            min_cl, bn_idx, bn_pos = path_min_clearance(arr, info, path_ahead)
        else:
            min_cl = 999.0  # path too short — skip clearance check
            bn_idx, bn_pos = 0, (0.0, 0.0)
        if min_cl < self._min_path_clearance_m:
            self.get_logger().warn(
                f"path bottleneck: clearance={min_cl:.2f}m < "
                f"{self._min_path_clearance_m:.2f}m "
                f"at ({bn_pos[0]:+.2f},{bn_pos[1]:+.2f}) idx={bn_idx} "
                f"— blocking bottleneck and rerouting"
            )
            # Block the bottleneck so the replanner goes around
            if not any(
                math.hypot(bn_pos[0] - ex, bn_pos[1] - ey) < 0.5
                for ex, ey in self._blocked_zones
            ):
                self._blocked_zones.append(bn_pos)
            # Retry planning with the bottleneck blocked
            bz2 = [(bx, by, self._blocked_radius_m) for bx, by in self._blocked_zones]
            path2, inflate2 = plan_progressive(
                arr, info,
                (self._pos_x, self._pos_y), (gx, gy),
                inflate_levels=self._inflate_descent,
                unknown_penalty=self._unknown_penalty,
                blocked_zones=bz2,
            )
            if path2 is not None:
                path2_ahead = [
                    p for p in path2
                    if math.hypot(p[0] - self._pos_x, p[1] - self._pos_y) > _skip_dist
                ]
                min_cl2 = 999.0
                bn_pos2 = (0.0, 0.0)
                if path2_ahead:
                    min_cl2, _, bn_pos2 = path_min_clearance(arr, info, path2_ahead)
                if min_cl2 >= self._min_path_clearance_m:
                    self.get_logger().info(
                        f"reroute OK: clearance={min_cl2:.2f}m, "
                        f"inflation={inflate2} cells"
                    )
                    return path2, "ok"
                # Reroute is also narrow — block its bottleneck too and
                # return unreachable so the stuck-detection / retry mechanism
                # forces the planner to find a genuinely wide alternative.
                if not any(
                    math.hypot(bn_pos2[0] - ex, bn_pos2[1] - ey) < 0.5
                    for ex, ey in self._blocked_zones
                ):
                    self._blocked_zones.append(bn_pos2)
                self.get_logger().warn(
                    f"reroute also narrow ({min_cl2:.2f}m) at "
                    f"({bn_pos2[0]:+.2f},{bn_pos2[1]:+.2f}) "
                    f"— blocking both bottlenecks, returning unreachable"
                )
                return None, "unreachable"
            # Reroute failed entirely — keep first bottleneck blocked and
            # return unreachable so the planner tries a different direction.
            self.get_logger().warn(
                "reroute failed — keeping bottleneck blocked, returning unreachable"
            )
            return None, "unreachable"

        if inflate_used < self._inflate_cells:
            self.get_logger().info(
                f"narrow passage: inflation reduced to {inflate_used} cells"
            )
        return path_world, "ok"

    # ---- precision landing (copied from explore_mission, kept in sync) ----
    def _aruco_in_base_link(self) -> Optional[Tuple[float, float, float]]:
        pose = self._aruco_pose_cam
        if pose is None:
            return None
        try:
            tr = self._tf_buffer.lookup_transform(
                "base_link", pose.header.frame_id, rclpy.time.Time()
            )
        except Exception:
            return None
        try:
            out = _do_tf_pose(pose, tr)
        except Exception:
            return None
        return (
            float(out.pose.position.x),
            float(out.pose.position.y),
            float(out.pose.position.z),
        )

    def _precision_land(self) -> None:
        """Descend over the ArUco dock, then hand off to PX4 LAND + DISARM."""
        self.get_logger().info("precision-land: searching for ArUco dock")
        t_start = time.monotonic()
        last_log = 0.0
        saw_marker_at_least_once = False
        prev_ex: Optional[float] = None
        prev_ey: Optional[float] = None
        prev_t: Optional[float] = None

        while rclpy.ok() and (time.monotonic() - t_start) < self._pland_max_duration:
            now = time.monotonic()
            fresh = (now - self._aruco_last_stamp) < self._pland_lost_timeout
            marker = self._aruco_in_base_link() if fresh and self._aruco_detected else None

            if marker is None:
                self._set_cmd(0.0, 0.0, self._alt_vd())
                prev_ex = prev_ey = prev_t = None
                if not saw_marker_at_least_once and (now - t_start) > 10.0:
                    self.get_logger().info(
                        "precision-land: no marker after 10s → plain LAND"
                    )
                    break
                time.sleep(0.1)
                continue

            saw_marker_at_least_once = True
            ex, ey, ez = marker
            agl = -ez if ez < 0 else self.current_altitude_m()
            lat_err = math.hypot(ex, ey)

            dex = dey = 0.0
            if prev_ex is not None and prev_t is not None:
                dt = max(1e-3, now - prev_t)
                dex = (ex - prev_ex) / dt
                dey = (ey - prev_ey) / dt
            prev_ex, prev_ey, prev_t = ex, ey, now

            ux = self._pland_kp * ex + self._pland_kd * dex
            uy = self._pland_kp * ey + self._pland_kd * dey
            vx_body = max(-self._pland_max_lat_v, min(self._pland_max_lat_v, ux))
            vy_body = max(-self._pland_max_lat_v, min(self._pland_max_lat_v, uy))

            cy = math.cos(self._yaw)
            sy = math.sin(self._yaw)
            vx_enu = cy * vx_body - sy * vy_body
            vy_enu = sy * vx_body + cy * vy_body
            vn = vy_enu
            ve = vx_enu

            base_descent = (self._pland_descent_v_slow
                            if agl < self._pland_slow_below_m
                            else self._pland_descent_v)
            center_factor = max(0.0, 1.0 - lat_err / self._pland_descent_soft_m)
            vd = base_descent * center_factor

            self._set_cmd(vn, ve, vd)

            if agl <= self._pland_final_alt_m and lat_err < self._pland_center_tol:
                self.get_logger().info(
                    f"precision-land: {agl:.2f}m AGL, lat={lat_err*100:.1f}cm → LAND"
                )
                break

            if now - last_log >= 1.0:
                last_log = now
                self.get_logger().info(
                    f"pland agl={agl:.2f} lat={lat_err*100:.1f}cm "
                    f"body=({ex:+.2f},{ey:+.2f}) vN={vn:+.2f} vE={ve:+.2f} vD={vd:+.2f}"
                )
            time.sleep(0.1)

        # Hand off to PX4 LAND (VEHICLE_CMD_NAV_LAND = 21).
        self._set_cmd(0.0, 0.0, 0.0)
        try:
            from px4_msgs.msg import VehicleCommand  # type: ignore
            self.get_logger().info("precision-land: sending PX4 VEHICLE_CMD_NAV_LAND")
            self.send_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        except Exception as e:
            self.get_logger().warn(
                f"precision-land: NAV_LAND failed ({e}); descending via vd"
            )
            t_end = time.monotonic() + 8.0
            while rclpy.ok() and time.monotonic() < t_end:
                self._set_cmd(0.0, 0.0, 0.4)
                time.sleep(0.1)
        self._set_cmd(0.0, 0.0, 0.0)

        # Wait for touchdown, then force-disarm.
        try:
            from px4_msgs.msg import VehicleCommand  # type: ignore
            t_settle_end = time.monotonic() + 15.0
            stable_since: Optional[float] = None
            while rclpy.ok() and time.monotonic() < t_settle_end:
                agl = self.current_altitude_m()
                now = time.monotonic()
                if agl < 0.15:
                    if stable_since is None:
                        stable_since = now
                    elif now - stable_since >= 1.5:
                        break
                else:
                    stable_since = None
                time.sleep(0.1)
            self.get_logger().info("precision-land: touchdown — sending DISARM")
            self.send_vehicle_command(
                VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                param1=0.0,
                param2=21196.0,
            )
            self.get_logger().info("mission complete: drone disarmed")
        except Exception as e:
            self.get_logger().warn(f"precision-land: DISARM failed ({e})")

    # ---- planner loop ----
    def _planner_loop_outer(self) -> None:
        try:
            self._planner_loop()
        except Exception as e:
            import traceback
            self.get_logger().error(
                f"planner FATAL: {e}\n{traceback.format_exc()}"
            )

    def _planner_loop(self) -> None:
        self.get_logger().info("goto planner: waiting for takeoff...")
        if not self._wait_for_takeoff():
            return
        self.get_logger().info(
            f"goto planner: takeoff ok (alt={self.current_altitude_m():.2f}m). "
            "Hovering. Click in RViz2 (Publish Point / 2D Goal Pose) to fly."
        )

        # Wait for TF.
        t0 = time.monotonic()
        while rclpy.ok() and not self._pose_ok and (time.monotonic() - t0) < 15.0:
            self._set_cmd(0.0, 0.0, self._alt_vd())
            time.sleep(0.1)
        if not self._pose_ok:
            self.get_logger().warn(
                "No map→base_link TF within 15s. Goals may be off until TF appears."
            )

        # Snapshot home pose ASAP — before any movement. RTH will fly back here.
        if self._pose_ok and self._home is None:
            self._home = (self._pos_x, self._pos_y, self._pos_z, self._yaw)
            self.get_logger().info(
                f"home snapshot: ({self._home[0]:+.2f},{self._home[1]:+.2f}) "
                f"yaw={math.degrees(self._home[3]):+.1f}° — "
                f"click Doc-station toolbar button in RViz2 to RTH"
            )
        else:
            self.get_logger().warn(
                "no home snapshot (TF missing) — RTH command will be refused"
            )

        # Current plan state.
        cur_goal: Optional[Tuple[float, float]] = None
        cur_path: List[Tuple[float, float]] = []
        cur_idx = 0
        last_plan_t = 0.0
        last_log = 0.0
        reached_announced = False
        unreachable_retries = 0
        # Stuck detection: track best distance to goal.
        best_dist = float("inf")
        last_progress_t = 0.0
        self._mode = "IDLE"

        while rclpy.ok():
            now = time.monotonic()

            # --- RTH trigger handling (only outside of RTH/LANDING) ---
            if self._rth_requested and self._mode in ("IDLE", "GOTO"):
                self._rth_requested = False
                if self._home is None:
                    self.get_logger().warn(
                        "RTH requested but no home snapshot — cannot return"
                    )
                else:
                    hx, hy = self._home[0], self._home[1]
                    self.get_logger().info(
                        f"RTH engaged → home=({hx:+.2f},{hy:+.2f})"
                    )
                    self._mode = "RTH"
                    cur_goal = (hx, hy)
                    cur_path = []
                    cur_idx = 0
                    last_plan_t = 0.0  # force immediate plan
                    reached_announced = False
                    unreachable_retries = 0
                    best_dist = float("inf")
                    last_progress_t = time.monotonic()
                    self._blocked_zones.clear()
                    # Fresh turn-settle-ramp on RTH engage.
                    self._move_state = "idle"
                    self._settle_start_t = None
                    self._move_start_t = None
                    self._publish_goal_marker(hx, hy, state="active")

            # Collision recovery overrides everything (matches explore behaviour).
            if now < self._collision_active_until:
                ex, ey = self._collision_vec
                _, _, esc_sector, esc_emerg = self._compute_obstacle_velocity(ex, ey)
                if esc_emerg or esc_sector < self._collision_range:
                    self._set_cmd(0.0, 0.0, self._alt_vd())
                else:
                    # ENU→NED: vN=ey, vE=ex
                    self._set_cmd(ey, ex, self._alt_vd())
                time.sleep(0.1)
                continue

            # Consume new-goal flag.
            new_goal = False
            with self._goal_lock:
                goal = self._goal
                if self._goal_new:
                    new_goal = True
                    self._goal_new = False

            if new_goal and goal is not None:
                # _accept_goal refuses new goals in RTH/LANDING, so here we
                # know mode is IDLE or GOTO — safe to (re)engage GOTO.
                cur_goal = goal
                cur_path = []
                cur_idx = 0
                last_plan_t = 0.0  # force immediate plan
                reached_announced = False
                unreachable_retries = 0
                best_dist = float("inf")
                last_progress_t = time.monotonic()
                self._blocked_zones.clear()  # new goal → fresh slate
                # Fresh turn-settle-ramp on each new goal — so the drone
                # always turns first, then settles, then ramps up.
                self._move_state = "idle"
                self._settle_start_t = None
                self._move_start_t = None
                self._prev_yaw_cmd = None
                self._prev_yaw_t = None
                self._mode = "GOTO"

            if cur_goal is None:
                self._set_cmd(0.0, 0.0, self._alt_vd())
                time.sleep(0.1)
                continue

            gx, gy = cur_goal
            dist = math.hypot(gx - self._pos_x, gy - self._pos_y)

            # Reached?
            if dist < self._reach_tol:
                self._set_cmd(0.0, 0.0, self._alt_vd())
                if not reached_announced:
                    self._publish_goal_marker(gx, gy, state="reached")
                    self._publish_path([])  # clear path line
                    reached_announced = True
                    cur_path = []
                    self._blocked_zones.clear()
                    if self._mode == "RTH":
                        # Hand off to precision-land. _precision_land runs the
                        # full descent + PX4 NAV_LAND + force-DISARM and blocks
                        # until the drone is on the ground and disarmed.
                        self.get_logger().info(
                            f"RTH arrival at home (dist={dist:.2f}m) → precision-land"
                        )
                        self._mode = "LANDING"
                        self._precision_land()
                        self._set_cmd(0.0, 0.0, 0.0)
                        self.get_logger().info(
                            "RTH complete, landed on dock. Exiting."
                        )
                        self._mission_complete = True
                        # Break out of parent run()'s infinite heartbeat loop
                        # by shutting down rclpy → rclpy.ok() becomes False.
                        try:
                            rclpy.shutdown()
                        except Exception:
                            pass
                        return
                    else:
                        self.get_logger().info(
                            f"goal reached (dist={dist:.2f}m). Hovering."
                        )
                        self._mode = "IDLE"
                time.sleep(0.1)
                continue

            # --- Stuck detection: no progress → add blocked zone & reroute ---
            if cur_path and dist < best_dist - 0.15:
                best_dist = dist
                last_progress_t = now
            if cur_path and (now - last_progress_t) > self._stuck_timeout:
                if len(self._blocked_zones) >= self._max_blocked_zones:
                    # Too many blocked zones — truly unreachable.
                    self.get_logger().warn(
                        f"stuck {self._max_blocked_zones} times — goal unreachable"
                    )
                    self._publish_goal_marker(gx, gy, state="unreachable")
                    self._publish_path([])
                    cur_goal = None
                    cur_path = []
                    self._blocked_zones.clear()
                    unreachable_retries = 0
                    self._mode = "IDLE"
                    self._set_cmd(0.0, 0.0, self._alt_vd())
                    time.sleep(0.1)
                    continue
                # Block the waypoint the drone is trying to reach (the
                # bottleneck), not the drone's current hover position.  This
                # forces the replanner to find a wider alternative route.
                if cur_path and cur_idx < len(cur_path):
                    bx, by = cur_path[cur_idx]
                else:
                    bx, by = self._pos_x, self._pos_y
                # Avoid duplicating very close blocked zones
                if not any(
                    math.hypot(bx - ex, by - ey) < 0.5
                    for ex, ey in self._blocked_zones
                ):
                    self._blocked_zones.append((bx, by))
                else:
                    # If the waypoint is already blocked, block current pos as fallback
                    self._blocked_zones.append((self._pos_x, self._pos_y))
                self.get_logger().warn(
                    f"stuck → blocking ({bx:+.2f},{by:+.2f}), zone "
                    f"#{len(self._blocked_zones)}/{self._max_blocked_zones}, "
                    f"rerouting around bottleneck"
                )
                cur_path = []
                cur_idx = 0
                last_plan_t = 0.0
                last_progress_t = now
                best_dist = float("inf")

            # Replan periodically (or immediately on new goal).
            if (now - last_plan_t) >= self._replan_period or not cur_path:
                last_plan_t = now
                path_world, status = self._plan_to_goal(gx, gy)
                if status == "no_map":
                    # Fallback: direct flight — same behaviour as the basic
                    # version, so the drone still moves if the SLAM map
                    # hasn't arrived yet.
                    if not cur_path:
                        self.get_logger().info(
                            "no map yet, flying direct to goal"
                        )
                    cur_path = [(gx, gy)]
                    cur_idx = 0
                    unreachable_retries = 0
                elif status == "unreachable":
                    unreachable_retries += 1
                    if unreachable_retries >= self._max_unreachable_retries:
                        # Truly unreachable after all retries — give up.
                        tag = "RTH unreachable" if self._mode == "RTH" else "goal unreachable"
                        self.get_logger().warn(
                            f"{tag} ({gx:+.2f},{gy:+.2f}) after "
                            f"{unreachable_retries} retries — giving up"
                        )
                        self._publish_goal_marker(gx, gy, state="unreachable")
                        self._publish_path([])
                        cur_goal = None
                        cur_path = []
                        unreachable_retries = 0
                        self._mode = "IDLE"
                    else:
                        # Keep goal, hover, retry next cycle (map may update).
                        self.get_logger().info(
                            f"path blocked to ({gx:+.2f},{gy:+.2f}), "
                            f"retry {unreachable_retries}/{self._max_unreachable_retries} "
                            f"— waiting for map update"
                        )
                    self._set_cmd(0.0, 0.0, self._alt_vd())
                    time.sleep(0.1)
                    continue
                else:  # ok
                    unreachable_retries = 0
                    # Drop first point (that's where drone already sits).
                    if len(path_world) > 1:
                        path_world = path_world[1:]
                    cur_path = path_world
                    cur_idx = 0
                    self._publish_path(cur_path)

            if not cur_path:
                # Nothing to follow (shouldn't happen here, but hover safe).
                self._set_cmd(0.0, 0.0, self._alt_vd())
                time.sleep(0.1)
                continue

            # Advance pure-pursuit index.
            while cur_idx < len(cur_path) - 1:
                px, py = cur_path[cur_idx]
                if math.hypot(px - self._pos_x, py - self._pos_y) < self._lookahead:
                    cur_idx += 1
                else:
                    break
            lx, ly = cur_path[cur_idx]

            vx_enu = lx - self._pos_x
            vy_enu = ly - self._pos_y
            norm = math.hypot(vx_enu, vy_enu)
            if norm > 1e-3:
                approach_speed = self._max_speed
                if dist < 1.0:
                    approach_speed = max(self._min_speed, self._max_speed * dist)
                vx_enu = vx_enu / norm * approach_speed
                vy_enu = vy_enu / norm * approach_speed

            vx_enu, vy_enu, sector_min, is_emergency = \
                self._compute_obstacle_velocity(vx_enu, vy_enu)

            if is_emergency:
                self._set_cmd(0.0, 0.0, self._alt_vd())
                self._trigger_collision_escape()
                # Force replan after escape settles.
                last_plan_t = 0.0
                cur_path = []
                last_progress_t = time.monotonic()  # reset stuck timer
                # After escape, restart the turn-settle-ramp sequence.
                self._move_state = "idle"
                self._settle_start_t = None
                self._move_start_t = None
                self._prev_yaw_cmd = None
                self._prev_yaw_t = None
                time.sleep(0.1)
                continue

            vn = vy_enu  # NED north
            ve = vx_enu  # NED east
            # Stop-turn-go + post-turn settle + speed ramp + slew yaw.
            # States:
            #   turning  — rotate in place, vn=ve=0
            #   settling — yaw aligned, hold still for _post_turn_settle_sec
            #   moving   — translate with linear ramp 0→1 over _ramp_sec
            # Within _no_yaw_zone_m of the goal we stop commanding yaw (NaN)
            # so the drone keeps its current heading while finishing the
            # approach — prevents last-metre spinning caused by direction
            # jitter as dist→0.
            speed_ne = math.hypot(vn, ve)
            near_goal = dist < self._no_yaw_zone_m
            if speed_ne > self._yaw_cmd_min_speed and not near_goal:
                desired_yaw = math.atan2(ve, vn)
                # State machine uses the *actual* drone yaw error, so we wait
                # for the vehicle to physically rotate, not just the setpoint.
                yaw_err = _normalize_angle(desired_yaw - self._yaw_ned)
                if abs(yaw_err) > self._yaw_align_tol:
                    if self._move_state != "turning":
                        self._move_state = "turning"
                        self._settle_start_t = None
                        self._move_start_t = None
                    esc_vn, esc_ve, esc_clear = self._compute_turn_escape()
                    if esc_vn != 0.0 or esc_ve != 0.0:
                        vn = esc_vn
                        ve = esc_ve
                        if now - last_log >= 1.0:
                            self.get_logger().info(
                                f"turn-escape: clearance={esc_clear:.2f}m < "
                                f"{self._turn_escape_clearance:.2f}m → "
                                f"drift vN={vn:+.2f} vE={ve:+.2f} while rotating"
                            )
                    else:
                        vn = 0.0
                        ve = 0.0
                else:
                    if self._move_state == "turning":
                        self._move_state = "settling"
                        self._settle_start_t = now
                        vn = 0.0
                        ve = 0.0
                    elif self._move_state == "settling":
                        if (self._settle_start_t is None or
                                (now - self._settle_start_t)
                                < self._post_turn_settle_sec):
                            vn = 0.0
                            ve = 0.0
                        else:
                            self._move_state = "moving"
                            self._move_start_t = now
                            vn = 0.0  # first tick of moving: ramp=0
                            ve = 0.0
                    elif self._move_state == "moving":
                        elapsed = (now - self._move_start_t
                                   if self._move_start_t is not None else 0.0)
                        ramp = max(0.0, min(1.0, elapsed / self._ramp_sec))
                        vn *= ramp
                        ve *= ramp
                    else:  # 'idle'
                        self._move_state = "moving"
                        self._move_start_t = now
                        vn = 0.0
                        ve = 0.0
                # Slew-limit the yaw setpoint so PX4 turns at <= yaw_rate_max.
                yaw_ned = self._slew_yaw(desired_yaw)
            else:
                # No active yaw command (near goal or slow). Reset slew state
                # and move state so next engagement is fresh.
                yaw_ned = float("nan")
                self._prev_yaw_cmd = None
                self._prev_yaw_t = None
                if self._move_state != "idle" and speed_ne <= self._yaw_cmd_min_speed:
                    self._move_state = "idle"
                    self._settle_start_t = None
                    self._move_start_t = None
            self._set_cmd(vn, ve, self._alt_vd(), yaw_ned=yaw_ned)

            if now - last_log >= 1.0:
                last_log = now
                self.get_logger().info(
                    f"goto #{self._goal_seq}: pos=({self._pos_x:+.2f},{self._pos_y:+.2f}) "
                    f"goal=({gx:+.2f},{gy:+.2f}) dist={dist:.2f} "
                    f"path_idx={cur_idx}/{len(cur_path)} "
                    f"sector={sector_min:.2f} vN={vn:+.2f} vE={ve:+.2f}"
                )
            time.sleep(0.1)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--altitude", type=float, default=1.0, help="Hover altitude (m)")
    ap.add_argument("--use-sim-time", action="store_true", default=False)
    args = ap.parse_args()

    rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)
    node = GotoMission(altitude=args.altitude, use_sim_time=args.use_sim_time)
    try:
        rc = node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
