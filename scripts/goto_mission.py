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
from visualization_msgs.msg import Marker

from offboard_takeoff_via_twist_mux import OffboardTakeoff

# Reuse planner utilities from exploration stack — no need to reinvent.
from explore_mission import (
    astar,
    clear_around,
    grid_to_world,
    inflate_occupancy,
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
        self._max_speed = 0.4          # horizontal cap (faster than explore's 0.25 — no frontiers to sweep)
        self._min_speed = 0.05         # creep speed near obstacles
        self._reach_tol = 0.20         # goal reached tolerance (m)
        self._lookahead = 1.5          # pure-pursuit lookahead (m)

        # === OBSTACLE AVOIDANCE (copied from explore_mission) ===
        self._safety_far = 2.0
        self._safety_near = 0.7
        self._safety_half = math.radians(90.0)

        # === COLLISION EMERGENCY (copied from explore_mission) ===
        self._collision_range = 0.40
        self._collision_speed = 0.15
        self._collision_duration = 1.5
        self._collision_active_until = 0.0
        self._collision_vec = (0.0, 0.0)

        # === PLANNER ===
        self._inflate_cells = 3        # 15cm @ res 0.05 — same as explore
        self._unknown_penalty = 2.0
        self._replan_period = 3.0      # seconds between A* replans while in motion

        # Shared cmd (planner thread writes; heartbeat reads under lock).
        self._lock = threading.Lock()
        self._cmd_vn = 0.0
        self._cmd_ve = 0.0
        self._cmd_vd = 0.0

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
        with self._goal_lock:
            self._goal = (gx, gy)
            self._goal_seq += 1
            self._goal_new = True
            seq = self._goal_seq
        self.get_logger().info(
            f"new goal #{seq} from {src}: ({gx:+.2f}, {gy:+.2f})"
        )
        self._publish_goal_marker(gx, gy, state="active")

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

    # ---- heartbeat override: pull from shared cmd under lock ----
    def publish_offboard_heartbeat(
        self, vx: float = 0.0, vy: float = 0.0, vz_ned: float = 0.0
    ) -> None:
        if vx == 0.0 and vy == 0.0 and vz_ned == 0.0:
            with self._lock:
                vx = self._cmd_vn
                vy = self._cmd_ve
                vz_ned = self._cmd_vd
        super().publish_offboard_heartbeat(vx=vx, vy=vy, vz_ned=vz_ned)

    # ---- control helpers ----
    def _set_cmd(self, vn: float, ve: float, vd: float) -> None:
        with self._lock:
            self._cmd_vn = vn
            self._cmd_ve = ve
            self._cmd_vd = vd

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

    # ---- planning ----
    def _plan_to_goal(
        self, gx: float, gy: float
    ) -> Tuple[Optional[List[Tuple[float, float]]], str]:
        """Plan a smoothed A* path from current pose to (gx,gy).

        Returns (path_world, status). path_world is None when unreachable.
        status: 'ok' | 'unreachable' | 'no_map'
        """
        grid_msg = self._grid_msg
        if grid_msg is None:
            return None, "no_map"
        info = grid_msg.info
        arr = np.asarray(grid_msg.data, dtype=np.int8).reshape(info.height, info.width)
        inflated = inflate_occupancy(arr, self._inflate_cells)
        sx, sy = world_to_grid(self._pos_x, self._pos_y, info)
        gxg, gyg = world_to_grid(gx, gy, info)
        h, w = inflated.shape
        if not (0 <= sx < w and 0 <= sy < h and 0 <= gxg < w and 0 <= gyg < h):
            return None, "unreachable"
        # Drone physically sits at (sx,sy) — clear inflation there so A* starts.
        clear_around(inflated, sx, sy, self._inflate_cells + 1)
        # Goal may also fall inside inflated cells after dense scanning.
        clear_around(inflated, gxg, gyg, self._inflate_cells + 1)

        path = astar(inflated, (sx, sy), (gxg, gyg), self._unknown_penalty)
        if path is None:
            # Retry without inflation — same fallback as explore_mission.
            raw = inflate_occupancy(arr, 0)
            clear_around(raw, sx, sy, 2)
            clear_around(raw, gxg, gyg, 2)
            path = astar(raw, (sx, sy), (gxg, gyg), self._unknown_penalty)
            if path is None:
                return None, "unreachable"
            path = smooth_path(raw, path)
        else:
            path = smooth_path(inflated, path)
        path_world = [grid_to_world(x, y, info) for x, y in path]
        return path_world, "ok"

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

        # Current plan state.
        cur_goal: Optional[Tuple[float, float]] = None
        cur_path: List[Tuple[float, float]] = []
        cur_idx = 0
        last_plan_t = 0.0
        last_log = 0.0
        reached_announced = False

        while rclpy.ok():
            now = time.monotonic()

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
                cur_goal = goal
                cur_path = []
                cur_idx = 0
                last_plan_t = 0.0  # force immediate plan
                reached_announced = False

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
                    self.get_logger().info(
                        f"goal reached (dist={dist:.2f}m). Hovering."
                    )
                    self._publish_goal_marker(gx, gy, state="reached")
                    self._publish_path([])  # clear path line
                    reached_announced = True
                    cur_path = []
                time.sleep(0.1)
                continue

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
                elif status == "unreachable":
                    self.get_logger().warn(
                        f"goal unreachable ({gx:+.2f},{gy:+.2f}) — hovering"
                    )
                    self._publish_goal_marker(gx, gy, state="unreachable")
                    self._publish_path([])
                    cur_goal = None  # drop goal; wait for new click
                    cur_path = []
                    self._set_cmd(0.0, 0.0, self._alt_vd())
                    time.sleep(0.1)
                    continue
                else:  # ok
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
                time.sleep(0.1)
                continue

            vn = vy_enu  # NED north
            ve = vx_enu  # NED east
            self._set_cmd(vn, ve, self._alt_vd())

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
