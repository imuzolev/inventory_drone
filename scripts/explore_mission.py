#!/usr/bin/env python3
"""Frontier-based exploration (Yamauchi 1997) for drone in Gazebo + PX4 + slam_toolbox.

No hardcoded waypoints, no a-priori map knowledge. Decisions are made from
/map (nav_msgs/OccupancyGrid) and /scan (sensor_msgs/LaserScan) only. Pose
comes from TF map -> base_link.

Pipeline (planner thread):
  1. Detect frontiers (free cells adjacent to unknown).
  2. Cluster them with BFS, drop clusters < min_cluster_cells.
  3. Score each cluster: size / (euclidean_dist + 1.5).
  4. Pick best, plan A* (8-connected, inflated occupancy, unknown traversable
     with x3 cost penalty).
  5. Smooth path with line-of-sight shortcutting.
  6. Pure-pursuit follower with proportional obstacle avoidance on /scan.
  7. Hysteresis: hold goal until reached / unreachable / stuck / much-better.
  8. After 3 empty cycles -> A* home, save map, hover.

ENU world frame from slam_toolbox; PX4 setpoints in NED:
    vN = vy_enu, vE = vx_enu, vD = -vz_enu.

v2: Rewritten for safe, slow, collision-free exploration.
    - Proportional speed scaling from obstacle distance (no binary switch).
    - Gentle collision recovery (slow back-off, not full-speed escape).
    - Wide safety sector (±90°).
    - Larger inflation radius for A* planner.
    - Longer lookahead for smoother paths.
"""
from __future__ import annotations

import argparse
import heapq
import math
import os
import subprocess
import sys
import threading
import time
from collections import deque
from datetime import datetime
from typing import List, Optional, Tuple

import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

try:
    from tf2_geometry_msgs import do_transform_pose_stamped as _do_tf_pose
except ImportError:  # humble: function sometimes at tf2_geometry_msgs.tf2_geometry_msgs
    from tf2_geometry_msgs.tf2_geometry_msgs import (
        do_transform_pose_stamped as _do_tf_pose,
    )

# Автопилот-база: PX4 (Gazebo-стек, default) или ArduPilot (UE5-контур,
# пивот 05.07.26 — PLAN_UE5_SIMPLE_LAUNCH.md S4). Выбор через окружение,
# алгоритмическое ядро миссии одинаково для обеих баз.
if os.environ.get("DRONE_AUTOPILOT", "px4").lower() == "ardupilot":
    from guided_takeoff_mavlink import GuidedTakeoff as OffboardTakeoff
else:
    from offboard_takeoff_via_twist_mux import OffboardTakeoff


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


# ---------------------------------------------------------------------------
# Grid helpers
# ---------------------------------------------------------------------------

def inflate_occupancy(grid: np.ndarray, radius_cells: int) -> np.ndarray:
    """Return uint8 grid: 0=free, 1=occupied (inflated), 2=unknown.

    Original semantics: -1 unknown, 0..49 free, 50..100 occupied.
    """
    h, w = grid.shape
    out = np.zeros((h, w), dtype=np.uint8)
    out[grid == -1] = 2
    occ = grid >= 50
    if radius_cells > 0:
        from scipy.ndimage import binary_dilation
        try:
            struct = np.ones((2 * radius_cells + 1, 2 * radius_cells + 1), dtype=bool)
            occ = binary_dilation(occ, structure=struct, iterations=1)
        except Exception:
            occ_padded = np.pad(occ, radius_cells, mode="constant")
            acc = np.zeros_like(occ_padded)
            for dy in range(-radius_cells, radius_cells + 1):
                for dx in range(-radius_cells, radius_cells + 1):
                    acc |= np.roll(np.roll(occ_padded, dy, 0), dx, 1)
            occ = acc[radius_cells:-radius_cells, radius_cells:-radius_cells]
    out[occ] = 1
    return out


def clear_around(inflated: np.ndarray, cx: int, cy: int, radius: int) -> None:
    """Clear inflated cells around (cx, cy) — the drone is physically there."""
    h, w = inflated.shape
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            ny, nx = cy + dy, cx + dx
            if 0 <= ny < h and 0 <= nx < w and inflated[ny, nx] == 1:
                inflated[ny, nx] = 0


def world_to_grid(x: float, y: float, info) -> Tuple[int, int]:
    gx = int((x - info.origin.position.x) / info.resolution)
    gy = int((y - info.origin.position.y) / info.resolution)
    return gx, gy


def grid_to_world(gx: int, gy: int, info) -> Tuple[float, float]:
    x = info.origin.position.x + (gx + 0.5) * info.resolution
    y = info.origin.position.y + (gy + 0.5) * info.resolution
    return x, y


def find_frontier_cells(grid: np.ndarray) -> np.ndarray:
    """Return boolean mask of free cells adjacent to unknown."""
    free = (grid >= 0) & (grid < 50)
    unknown = grid == -1
    h, w = grid.shape
    pad = np.zeros((h + 2, w + 2), dtype=bool)
    pad[1:-1, 1:-1] = unknown
    neigh_unknown = (
        pad[0:-2, 0:-2] | pad[0:-2, 1:-1] | pad[0:-2, 2:]
        | pad[1:-1, 0:-2]                   | pad[1:-1, 2:]
        | pad[2:,   0:-2] | pad[2:,   1:-1] | pad[2:,   2:]
    )
    return free & neigh_unknown


def cluster_frontiers(mask: np.ndarray, min_size: int) -> List[List[Tuple[int, int]]]:
    h, w = mask.shape
    visited = np.zeros_like(mask, dtype=bool)
    out: List[List[Tuple[int, int]]] = []
    ys, xs = np.where(mask)
    for sy, sx in zip(ys.tolist(), xs.tolist()):
        if visited[sy, sx]:
            continue
        q = deque([(sy, sx)])
        visited[sy, sx] = True
        comp: List[Tuple[int, int]] = []
        while q:
            y, x = q.popleft()
            comp.append((y, x))
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    if dy == 0 and dx == 0:
                        continue
                    ny, nx = y + dy, x + dx
                    if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not visited[ny, nx]:
                        visited[ny, nx] = True
                        q.append((ny, nx))
        if len(comp) >= min_size:
            out.append(comp)
    return out


def bresenham_clear(grid_inflated: np.ndarray, x0: int, y0: int, x1: int, y1: int) -> bool:
    """Return True if straight line is collision free (1=occupied, 2=unknown both block)."""
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    x, y = x0, y0
    h, w = grid_inflated.shape
    while True:
        if not (0 <= y < h and 0 <= x < w):
            return False
        if grid_inflated[y, x] != 0:  # block on occupied AND unknown
            return False
        if x == x1 and y == y1:
            return True
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x += sx
        if e2 < dx:
            err += dx
            y += sy


def astar(
    inflated: np.ndarray,
    start: Tuple[int, int],
    goal: Tuple[int, int],
    unknown_penalty: float = 5.0,
    max_iter: int = 200000,
) -> Optional[List[Tuple[int, int]]]:
    """A* over grid. inflated: 0 free, 1 occupied, 2 unknown."""
    h, w = inflated.shape
    sx, sy = start
    gx, gy = goal
    if not (0 <= sx < w and 0 <= sy < h and 0 <= gx < w and 0 <= gy < h):
        return None
    if inflated[sy, sx] == 1 or inflated[gy, gx] == 1:
        return None

    def hcost(x: int, y: int) -> float:
        return math.hypot(x - gx, y - gy)

    open_h: List[Tuple[float, int, int, int]] = []
    heapq.heappush(open_h, (hcost(sx, sy), 0, sx, sy))
    g_score = {(sx, sy): 0.0}
    came_from: dict = {}
    it = 0
    NEIGH = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]
    while open_h and it < max_iter:
        it += 1
        _, _, cx, cy = heapq.heappop(open_h)
        if cx == gx and cy == gy:
            path = [(cx, cy)]
            while (cx, cy) in came_from:
                cx, cy = came_from[(cx, cy)]
                path.append((cx, cy))
            path.reverse()
            return path
        cur_g = g_score.get((cx, cy), float("inf"))
        if cur_g == float("inf"):
            continue  # stale entry
        for dx, dy in NEIGH:
            nx, ny = cx + dx, cy + dy
            if not (0 <= nx < w and 0 <= ny < h):
                continue
            cell = inflated[ny, nx]
            if cell == 1:
                continue
            step = math.hypot(dx, dy)
            if cell == 2:
                step *= unknown_penalty
            ng = cur_g + step
            if ng < g_score.get((nx, ny), float("inf")):
                g_score[(nx, ny)] = ng
                came_from[(nx, ny)] = (cx, cy)
                heapq.heappush(open_h, (ng + hcost(nx, ny), it, nx, ny))
    # Debug: log why A* failed
    print(f"[A*-debug] failed after {it} iters, visited={len(g_score)}, "
          f"open={len(open_h)}, start=({sx},{sy}), goal=({gx},{gy}), "
          f"grid={h}x{w}", flush=True)
    return None


def smooth_path(inflated: np.ndarray, path: List[Tuple[int, int]]) -> List[Tuple[int, int]]:
    if len(path) < 3:
        return path
    out = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1:
            x0, y0 = path[i]
            x1, y1 = path[j]
            if bresenham_clear(inflated, x0, y0, x1, y1):
                break
            j -= 1
        out.append(path[j])
        i = j
    return out


# ---------------------------------------------------------------------------
# Progressive inflation planner — shared with goto_mission.py
# ---------------------------------------------------------------------------

# Drone footprint radius ≈ 0.25m (chassis legs at ±46°/±134° report within
# 0.35m of the scanner). At the slam_toolbox default resolution (0.05m/cell)
# the minimum physically-safe inflation is ceil(0.25 / 0.05) = 5 cells.
#
# Monotone clearance chain (controller never panics over a corridor the
# planner thinks is safe):
#     collision_range (0.40m) ≤ inflation_min (9 cells * 0.05 = 0.45m)
#                              ≤ safety_near   (0.65m)
#                              ≤ safety_far    (1.20m)
# Iter13: iter12 still clipped at r=0.34 (prop tip ~11cm from wall).
# Matched goto_mission chain: +5cm on collision_range, +1 cell inflation,
# +10cm on safety_near, max_speed 0.50→0.40 (less tilt at escape).
INFLATE_DESCENT: List[int] = [10, 9]


def path_min_clearance(
    arr: np.ndarray,
    info: object,
    path_world: List[Tuple[float, float]],
) -> Tuple[float, int, Tuple[float, float]]:
    """Compute minimum obstacle clearance along a world-coordinate path.

    Uses distance_transform_edt on the raw occupancy grid (arr with -1/0..100
    semantics).  Returns (min_clearance_m, bottleneck_path_index,
    bottleneck_world_xy).  Bottleneck = the point on the path closest to
    an occupied cell.
    """
    h, w = arr.shape
    occ_mask = (arr >= 50).astype(np.uint8)
    try:
        from scipy.ndimage import distance_transform_edt
        dist = distance_transform_edt(1 - occ_mask).astype(np.float32)
    except ImportError:
        # Crude fallback — assume infinite clearance (skip check)
        if path_world:
            return 999.0, 0, path_world[0]
        return 999.0, 0, (0.0, 0.0)

    res = info.resolution
    min_d = float("inf")
    min_idx = 0
    min_pos = path_world[0] if path_world else (0.0, 0.0)

    for i, (wx, wy) in enumerate(path_world):
        gx, gy = world_to_grid(wx, wy, info)
        if 0 <= gx < w and 0 <= gy < h:
            d = float(dist[gy, gx]) * res
            if d < min_d:
                min_d = d
                min_idx = i
                min_pos = (wx, wy)

    return min_d, min_idx, min_pos


def plan_progressive(
    arr: np.ndarray,
    info: object,
    start_world: Tuple[float, float],
    goal_world: Tuple[float, float],
    inflate_levels: Optional[List[int]] = None,
    unknown_penalty: float = 2.0,
    blocked_zones: Optional[List[Tuple[float, float, float]]] = None,
    max_iter: int = 200_000,
) -> Tuple[Optional[List[Tuple[float, float]]], int]:
    """Plan A* with progressively smaller inflation until a path is found.

    Tries each inflation radius in *inflate_levels* (default INFLATE_DESCENT).
    If a path exists only through a narrow passage, a smaller inflation radius
    will find it — the drone will follow at reduced speed but won't be blocked.

    Args:
        arr: raw OccupancyGrid data reshaped to (H, W), int8.
        info: OccupancyGrid.info (origin, resolution, width, height).
        start_world: (x, y) in map/ENU frame.
        goal_world: (x, y) in map/ENU frame.
        inflate_levels: list of inflation radii (cells), tried in order.
        unknown_penalty: A* cost multiplier for unknown (-1) cells.
        blocked_zones: list of (x, y, radius_m) painted as obstacles.
        max_iter: A* iteration cap per attempt.

    Returns:
        (smoothed_path_world, inflate_used).  (None, -1) when unreachable.
    """
    if inflate_levels is None:
        inflate_levels = INFLATE_DESCENT

    sx, sy = world_to_grid(start_world[0], start_world[1], info)
    gxg, gyg = world_to_grid(goal_world[0], goal_world[1], info)
    h, w = arr.shape
    if not (0 <= sx < w and 0 <= sy < h and 0 <= gxg < w and 0 <= gyg < h):
        return None, -1

    for inflate in inflate_levels:
        grid = inflate_occupancy(arr, inflate)

        # Stamp blocked zones AFTER inflation (so dilation can't erase them).
        if blocked_zones:
            res = info.resolution
            for bx, by, br in blocked_zones:
                cx, cy = world_to_grid(bx, by, info)
                r_cells = max(1, int(br / res))
                for ddy in range(-r_cells, r_cells + 1):
                    for ddx in range(-r_cells, r_cells + 1):
                        if ddx * ddx + ddy * ddy <= r_cells * r_cells:
                            nx, ny = cx + ddx, cy + ddy
                            if 0 <= nx < w and 0 <= ny < h:
                                grid[ny, nx] = 1

        clear_r = max(inflate, 1) + 1
        clear_around(grid, sx, sy, clear_r)
        clear_around(grid, gxg, gyg, clear_r)

        path = astar(grid, (sx, sy), (gxg, gyg), unknown_penalty, max_iter)
        if path is not None:
            path = smooth_path(grid, path)
            return [grid_to_world(x, y, info) for x, y in path], inflate

    # Last resort: retry without blocked zones (they may be cutting off all routes).
    if blocked_zones:
        return plan_progressive(
            arr, info, start_world, goal_world, inflate_levels,
            unknown_penalty, blocked_zones=None, max_iter=max_iter,
        )

    return None, -1


# ---------------------------------------------------------------------------
# Mission node
# ---------------------------------------------------------------------------

class ExploreMission(OffboardTakeoff):
    def __init__(self, altitude: float, use_sim_time: bool) -> None:
        super().__init__(
            target_alt_m=altitude,
            climb_speed_mps=0.8,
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

        # === SPEED PARAMS (faster, less timid near obstacles) ===
        self._max_speed = 0.40          # iter13: 0.50 → 0.40 — less tilt, less prop-tip drift
        self._min_speed = 0.20          # minimum creep speed near obstacles
        self._return_speed = 0.30       # speed when returning home (iter 4b: 0.50 → 0.30 — escape vector can't catch up at 0.50)

        # === PURE PURSUIT ===
        self._lookahead = 1.5           # lookahead distance (was 0.8)
        self._reach_tol = 0.5           # goal reached tolerance

        # === OBSTACLE AVOIDANCE (proportional, less aggressive braking) ===
        self._safety_far = 1.2          # beyond this: full speed
        self._safety_near = 0.65        # iter13: was 0.55 — earlier repulsion
        self._safety_half = math.radians(75.0)  # scan sector ±75° (was ±90° — narrower, less side-noise)

        # === COLLISION EMERGENCY ===
        # collision_range MUST be ≤ INFLATE_DESCENT[-1] * resolution so the
        # controller never panics on corridors the planner considers clearable.
        # Iter13: INFLATE_DESCENT=[10,9] at 0.05m/cell → narrow-passage margin 0.45m;
        # collision_range=0.40 ≤ 0.45 ≤ safety_near=0.65. At r=0.40 emergency
        # the x500 prop tip (0.23m from LiDAR) is 0.17m from wall — adequate
        # margin for tilt/drift at cruise 0.40 m/s.
        self._collision_range = 0.40    # iter13: was 0.35 — prop-tip clip margin
        # iter12: 0.15 m/s × 1.0 s = 0.15 m travel — starting at r=0.20 this
        # ends at r≈0.35 which still re-triggers collision on the next tick.
        # 0.25 m/s × 2.0 s = 0.50 m clears the drone well past safety_near=0.55.
        self._collision_speed = 0.25    # iter12: was 0.15 — escape faster
        self._collision_duration = 2.0  # iter12: was 1.0 — longer back-off for real clearance
        self._collision_active_until = 0.0
        self._collision_vec = (0.0, 0.0)

        # === PLANNER (allow narrower passages) ===
        self._inflate_cells = 10         # iter13: 50cm at 0.05 res — matches INFLATE_DESCENT[0]
        self._min_cluster_cells = 12
        self._unknown_penalty = 2.0     # A* cost for unknown cells (5.0 was too high)

        # === BLACKLIST ===
        self._blacklist: List[Tuple[float, float, float]] = []
        self._blacklist_radius = 0.5    # reduced: 1.0 was too aggressive for small rooms
        self._blacklist_ttl = 45.0      # reduced: 90s blocked too many frontiers
        self._blacklist_ttl_soft = 12.0 # short TTL for A*-fail; frontier may become reachable later
        self._min_path_dist = 0.15      # skip frontiers with path < 0.15m (was 0.3 — too aggressive)

        # === BOTTLENECKS (hard-blocked regions around the drone's stuck pose) ===
        # Blacklisting a frontier *goal* after ZONE-STUCK doesn't help: A* will
        # route every alternate goal through the same narrow gap. Stamp the
        # drone's stuck position as an obstacle in the planner grid so future
        # A* calls avoid that pinch-point.
        # Entry: (x, y, radius_m, t_expire).
        self._stuck_bottlenecks: List[Tuple[float, float, float, float]] = []
        # iter12: widen from 0.5 → 0.75. At 0.5 A* can still route within 0.25m
        # of the collision point because inflation shrinks the blocked area.
        # 0.75 ensures the next plan goes clearly around the pinch.
        self._stuck_bottleneck_radius = 0.75
        self._stuck_bottleneck_ttl = 60.0

        # === TRIANGLE DETECTION ===
        # If the drone has been stuck in the same ~1m zone >=3 times within 30s
        # it's oscillating around an impassable region. Drop a bigger blocked
        # zone over the triangle centroid so the next replan picks a frontier
        # in a different direction instead of re-entering the pinch.
        self._recent_stuck_events: List[Tuple[float, float, float]] = []
        self._triangle_window = 30.0
        self._triangle_radius = 1.0
        self._triangle_min_events = 3
        self._triangle_escape_radius = 1.5
        self._triangle_escape_ttl = 120.0

        # === ALTERNATIVE ROUTING ===
        # When the best frontier is unreachable, try up to N-1 next-best frontiers
        # in the SAME replan cycle. Gives the drone "alternative paths" to unknown
        # zones — different frontiers often face the same unknown region from
        # different sides, so if one side is blocked another may work.
        self._max_alternatives = 6
        # If all ranked frontiers failed A* this many cycles in a row, clear the
        # soft blacklist so we retry everything once more before giving up.
        self._retry_cleared_after_cycles = 3

        self._lock = threading.Lock()
        self._cmd_vn = 0.0
        self._cmd_ve = 0.0
        self._cmd_vd = 0.0
        # Commanded NED yaw. NaN → PX4 holds current heading. Set to finite
        # atan2(vE, vN) in the main goto/RTH loops so the drone points its
        # nose along travel and the chassis LiDAR filter (±46°) doesn't sit
        # across the travel axis.
        self._cmd_yaw_ned = float("nan")
        self._yaw_cmd_min_speed = 0.15
        # Stop-turn-go: while current NED yaw differs from desired yaw by
        # more than this tolerance, XY velocity is zeroed so the drone
        # rotates in place first (see goto_mission.py for rationale).
        self._yaw_align_tol = math.radians(20.0)

        # Turn-escape: in narrow spaces prop-tip radius + collision_range
        # exceeds the available free disk, so a pure turn-in-place triggers
        # COLLISION and the rotation never finishes. When clearance drops
        # below threshold during turning, drift away from the nearest wall
        # while yaw keeps slewing toward the target direction.
        self._turn_escape_clearance = 1.0
        self._turn_escape_speed = 0.12
        self._exploration_done = False

        self._grid_msg: Optional[OccupancyGrid] = None
        self._scan: Optional[LaserScan] = None
        self._pos_x = 0.0
        self._pos_y = 0.0
        self._pos_z = 0.0
        self._yaw = 0.0
        self._pose_ok = False
        self._home: Optional[Tuple[float, float, float, float]] = None

        # === PRECISION LANDING (ArUco dock) ===
        self._pland_kp = 0.9            # P gain on lateral error (body frame)
        self._pland_kd = 0.5            # D gain (damps overshoot/oscillation)
        self._pland_max_lat_v = 0.30    # m/s, cap on lateral correction
        self._pland_descent_v = 0.20    # m/s, steady descent speed
        self._pland_descent_v_slow = 0.08  # m/s, slower near the ground
        self._pland_slow_below_m = 0.5  # switch to slow descent below this AGL
        self._pland_center_tol = 0.08   # m, lateral tolerance to TRIGGER final LAND
        self._pland_descent_soft_m = 0.40  # within this lat_err descent scales 1→0 linearly
        self._pland_final_alt_m = 0.45  # trigger PX4 LAND once below this AGL
        # NB: 0.45 not 0.30 — PX4 offboard refuses to descend below ~0.40m near
        # ground (anti-bump safety), so a tighter trigger never fires and we wait
        # for the 60s timeout. 0.45m + centred lat → hand off to PX4 immediately.
        self._pland_lost_timeout = 2.0  # s, if no marker → climb + hover
        self._pland_max_duration = 60.0 # s, hard cap

        self._aruco_pose_cam: Optional[PoseStamped] = None
        self._aruco_last_stamp: float = 0.0
        self._aruco_detected: bool = False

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

        # ArUco dock marker — used for precision landing at the end of the mission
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

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self._tf_timer = self.create_timer(0.1, self._poll_tf)

        os.makedirs("/tmp", exist_ok=True)
        self._log_fp = open("/tmp/explore_mission.log", "w", buffering=1)
        self._t_boot = time.monotonic()
        self._log("explore mission boot (v2 — safe)")

        self._planner_started = False
        self._planner_thread = threading.Thread(
            target=self._planner_loop_outer, daemon=True
        )
        self._planner_thread.start()

    # ---- logging ----
    def _log(self, msg: str) -> None:
        line = f"[{time.strftime('%H:%M:%S')}] {msg}\n"
        try:
            self._log_fp.write(line)
        except Exception:
            pass
        try:
            self.get_logger().info(msg)
        except Exception:
            pass

    # ---- subs ----
    def _map_cb(self, msg: OccupancyGrid) -> None:
        self._grid_msg = msg

    def _scan_cb(self, msg: LaserScan) -> None:
        self._scan = msg

    def _aruco_pose_cb(self, msg: PoseStamped) -> None:
        self._aruco_pose_cam = msg
        self._aruco_last_stamp = time.monotonic()

    def _aruco_det_cb(self, msg: Bool) -> None:
        if not msg.data:
            self._aruco_detected = False
            return
        self._aruco_detected = True
        self._aruco_last_stamp = time.monotonic()

    def _poll_tf(self) -> None:
        for parent, child in (("map", "base_link"), ("odom", "base_link")):
            try:
                tr = self._tf_buffer.lookup_transform(parent, child, rclpy.time.Time())
            except Exception:
                continue
            t = tr.transform.translation
            q = tr.transform.rotation
            self._pos_x = t.x
            self._pos_y = t.y
            self._pos_z = t.z
            self._yaw = _yaw_from_quat(q.x, q.y, q.z, q.w)
            if self._home is None and parent == "map":
                self._home = (t.x, t.y, t.z, self._yaw)
            self._pose_ok = True
            return

    # ---- heartbeat override ----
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

    # ---- obstacle sensing ----
    def _get_scan_ranges_world(self) -> Optional[List[Tuple[float, float]]]:
        """Return list of (angle_world, range) for all valid scan rays."""
        scan = self._scan
        if scan is None or scan.angle_increment <= 0.0:
            return None
        rmin = max(scan.range_min, 0.05)
        result = []
        for i, r in enumerate(scan.ranges):
            if math.isfinite(r) and r >= rmin:
                angle_body = scan.angle_min + i * scan.angle_increment
                angle_world = self._yaw + angle_body
                result.append((angle_world, r))
        return result

    def _compute_obstacle_velocity(
        self, desired_vx_enu: float, desired_vy_enu: float,
        repulse_gain: float = 1.0,
    ) -> Tuple[float, float, float, bool]:
        """Apply proportional obstacle avoidance.

        repulse_gain: scale the side-repulsion term. When following a planned
        path that already respects inflation (e.g. A\\* during RTH), pass 0.0
        so the drone doesn't fight its own waypoint with a duplicate avoidance
        force — that combo creates stable equilibria mid-flight.

        Returns (vx_enu, vy_enu, min_range_in_sector, is_emergency).
        """
        scan = self._scan
        if scan is None or scan.angle_increment <= 0.0:
            return desired_vx_enu, desired_vy_enu, float("inf"), False

        desired_yaw = math.atan2(desired_vy_enu, desired_vx_enu)
        desired_speed = math.hypot(desired_vx_enu, desired_vy_enu)
        if desired_speed < 1e-4:
            return 0.0, 0.0, float("inf"), False

        rmin_valid = max(scan.range_min, 0.12)  # absolute min (noise floor)
        ai = scan.angle_increment
        n = len(scan.ranges)

        # Chassis leg angles (body frame): ±46° and ±134° — filter within ±8°
        _CHASSIS_ANGLES_DEG = [46.0, -46.0, 134.0, -134.0]
        _CHASSIS_HALF_DEG = 8.0

        def _is_chassis_ray(angle_body_rad: float, r: float) -> bool:
            """Filter chassis leg readings: known angles + close range."""
            if r > 0.35:  # chassis never reads > 0.35m
                return False
            deg = math.degrees(angle_body_rad)
            for ca in _CHASSIS_ANGLES_DEG:
                if abs(_normalize_angle_deg(deg - ca)) < _CHASSIS_HALF_DEG:
                    return True
            return False

        # Find min range in forward sector (±safety_half around desired direction)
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

        # Emergency collision
        global_min = float("inf")
        global_min_angle = 0.0
        for i in range(n):
            r = scan.ranges[i]
            angle_body = scan.angle_min + i * ai
            if math.isfinite(r) and r >= rmin_valid and r < global_min:
                if not _is_chassis_ray(angle_body, r):
                    global_min = r
                    global_min_angle = angle_body

        if global_min < self._collision_range:
            return desired_vx_enu, desired_vy_enu, global_min, True

        # Pre-collision warning (±180°): oblique entry into a narrow passage
        # puts the closer wall OUTSIDE the ±safety_half forward sector, so the
        # sector_min stays "inf" and the drone charges at max speed straight
        # into the wall before the ±collision_range emergency trips.  Fold in
        # the nearest obstacle from the full 360° scan whenever it's closer
        # than safety_near, so both speed-scaling and repulsion treat the
        # side-wall the same as a head-on obstacle.
        if (
            global_min < self._safety_near
            and global_min < sector_min
        ):
            sector_min = global_min
            closest_angle_body = global_min_angle

        # Proportional speed scaling based on sector_min
        if sector_min > self._safety_far:
            speed_factor = 1.0
        elif sector_min < self._safety_near:
            speed_factor = self._min_speed / max(desired_speed, 0.01)
        else:
            # Linear interpolation between min_speed and desired_speed
            t = (sector_min - self._safety_near) / (self._safety_far - self._safety_near)
            target_speed = self._min_speed + t * (desired_speed - self._min_speed)
            speed_factor = target_speed / max(desired_speed, 0.01)

        vx = desired_vx_enu * speed_factor
        vy = desired_vy_enu * speed_factor

        # Add repulsive force when sector_min < safety_far
        if sector_min < self._safety_far:
            # Repulsion: push away from closest obstacle — stronger when closer
            obstacle_world = self._yaw + closest_angle_body
            t_repulse = 1.0 - max(0.0, (sector_min - self._safety_near) /
                                   max(self._safety_far - self._safety_near, 0.01))
            repulse_strength = 0.25 * t_repulse * repulse_gain
            repulse_strength = max(0.0, min(0.25, repulse_strength))
            vx += -math.cos(obstacle_world) * repulse_strength
            vy += -math.sin(obstacle_world) * repulse_strength

            # Clamp total speed
            total = math.hypot(vx, vy)
            if total > self._max_speed:
                vx *= self._max_speed / total
                vy *= self._max_speed / total

        return vx, vy, sector_min, False

    def _trigger_collision_escape(self) -> None:
        """Find the globally closest obstacle and set escape vector away from it."""
        scan = self._scan
        if scan is None or scan.angle_increment <= 0.0:
            return
        rmin_valid = max(scan.range_min, 0.12)
        ai = scan.angle_increment
        # Chassis angle filter (same as in _compute_obstacle_velocity)
        _CHASSIS_ANGLES_DEG = [46.0, -46.0, 134.0, -134.0]
        _CHASSIS_HALF_DEG = 8.0
        def _is_chassis(angle_rad: float, r: float) -> bool:
            if r > 0.35:
                return False
            deg = math.degrees(angle_rad)
            for ca in _CHASSIS_ANGLES_DEG:
                if abs(_normalize_angle_deg(deg - ca)) < _CHASSIS_HALF_DEG:
                    return True
            return False

        worst_r = float("inf")
        worst_angle = 0.0
        for i, r in enumerate(scan.ranges):
            angle_body = scan.angle_min + i * ai
            if math.isfinite(r) and r >= rmin_valid and r < worst_r:
                if not _is_chassis(angle_body, r):
                    worst_r = r
                    worst_angle = angle_body
        if worst_r >= 100.0:
            return
        hit_world = self._yaw + worst_angle
        # Escape = opposite direction, at gentle collision_speed
        ex = -math.cos(hit_world) * self._collision_speed
        ey = -math.sin(hit_world) * self._collision_speed
        now = time.monotonic()
        self._collision_active_until = now + self._collision_duration
        self._collision_vec = (ex, ey)
        # iter12: funnel collision through the same bookkeeping as ZONE-STUCK.
        # _register_stuck_event adds the bottleneck AND counts toward triangle
        # detection — so 3 collisions within 30s inside a 1m radius now trip
        # TRIANGLE (1.5m escape bottleneck, 120s TTL) instead of looping
        # indefinitely until 3 separate ZONE-STUCK events eventually fire.
        triangle = self._register_stuck_event(now, self._pos_x, self._pos_y)
        self._log(
            f"COLLISION r={worst_r:.2f} angle_body={math.degrees(worst_angle):.1f}° "
            f"angle_world={math.degrees(hit_world):.1f}° "
            f"→ escape vx={ex:.2f} vy={ey:.2f} for {self._collision_duration:.1f}s "
            f"[bottleneck @ ({self._pos_x:+.2f},{self._pos_y:+.2f}) "
            f"r={self._stuck_bottleneck_radius:.1f}m ttl={self._stuck_bottleneck_ttl:.0f}s"
            f"{' TRIANGLE' if triangle else ''}]"
        )

    def _compute_turn_escape(self) -> Tuple[float, float, float]:
        """While turning in place, drift away from the nearest wall if the
        drone is cornered.

        Returns (vn, ve, min_clearance). (0,0,min_clearance) when clearance
        ≥ _turn_escape_clearance — normal turn-in-place is safe. Otherwise a
        small velocity opposite the closest LiDAR hit so the drone rotates
        AND slowly drifts into open space instead of colliding during yaw.
        """
        scan = self._scan
        if scan is None or scan.angle_increment <= 0.0:
            return 0.0, 0.0, float("inf")
        rmin_valid = max(scan.range_min, 0.12)
        ai = scan.angle_increment
        _CHASSIS_ANGLES_DEG = [46.0, -46.0, 134.0, -134.0]
        _CHASSIS_HALF_DEG = 8.0

        def _is_chassis(angle_rad: float, r: float) -> bool:
            if r > 0.35:
                return False
            deg = math.degrees(angle_rad)
            for ca in _CHASSIS_ANGLES_DEG:
                if abs(_normalize_angle_deg(deg - ca)) < _CHASSIS_HALF_DEG:
                    return True
            return False

        worst_r = float("inf")
        worst_angle = 0.0
        for i, r in enumerate(scan.ranges):
            angle_body = scan.angle_min + i * ai
            if math.isfinite(r) and r >= rmin_valid and r < worst_r:
                if not _is_chassis(angle_body, r):
                    worst_r = r
                    worst_angle = angle_body
        if worst_r >= self._turn_escape_clearance:
            return 0.0, 0.0, worst_r
        hit_world = self._yaw + worst_angle
        ex_enu = -math.cos(hit_world) * self._turn_escape_speed
        ey_enu = -math.sin(hit_world) * self._turn_escape_speed
        # ENU→NED: vN = ey_enu, vE = ex_enu
        return ey_enu, ex_enu, worst_r

    # ---- bottleneck / triangle bookkeeping ----
    def _active_bottlenecks(
        self, now: float
    ) -> List[Tuple[float, float, float]]:
        """Return live (x, y, radius_m) for plan_progressive; GC expired ones."""
        self._stuck_bottlenecks = [
            b for b in self._stuck_bottlenecks if b[3] > now
        ]
        return [(x, y, r) for (x, y, r, _t) in self._stuck_bottlenecks]

    def _register_stuck_event(
        self, now: float, x: float, y: float
    ) -> bool:
        """Record ZONE-STUCK; add bottleneck; return True on triangle detection."""
        cutoff = now - self._triangle_window
        self._recent_stuck_events = [
            e for e in self._recent_stuck_events if e[2] > cutoff
        ]
        nearby = [
            (ex, ey) for (ex, ey, _t) in self._recent_stuck_events
            if math.hypot(ex - x, ey - y) < self._triangle_radius
        ]
        self._recent_stuck_events.append((x, y, now))
        self._stuck_bottlenecks.append(
            (x, y, self._stuck_bottleneck_radius,
             now + self._stuck_bottleneck_ttl)
        )
        if len(nearby) + 1 < self._triangle_min_events:
            return False
        pts = nearby + [(x, y)]
        cx = sum(p[0] for p in pts) / len(pts)
        cy = sum(p[1] for p in pts) / len(pts)
        self._stuck_bottlenecks.append(
            (cx, cy, self._triangle_escape_radius,
             now + self._triangle_escape_ttl)
        )
        self._log(
            f"TRIANGLE @ ({cx:+.2f},{cy:+.2f}) r={self._triangle_escape_radius:.1f}m "
            f"({len(pts)} stucks in {self._triangle_window:.0f}s)"
        )
        return True

    # ---- main planner ----
    def _planner_loop_outer(self) -> None:
        try:
            self._planner_loop()
        except Exception as e:
            import traceback
            tb = traceback.format_exc()
            print(f"[plan-stderr] FATAL: {e}\n{tb}", file=sys.stderr, flush=True)
            self._log(f"FATAL in planner: {e}\n{tb}")
            self._exploration_done = True

    def _wait_for_takeoff(self) -> bool:
        while rclpy.ok():
            if self.current_altitude_m() >= self._altitude * 0.85:
                return True
            time.sleep(0.2)
        return False

    def _set_cmd(
        self,
        vn: float,
        ve: float,
        vd: float,
        yaw_ned: float = float("nan"),
    ) -> None:
        """yaw_ned=NaN → hold current heading. Pass finite NED yaw to
        command nose-to-motion in the main goto/RTH loops."""
        with self._lock:
            self._cmd_vn = vn
            self._cmd_ve = ve
            self._cmd_vd = vd
            self._cmd_yaw_ned = yaw_ned

    def _alt_vd(self) -> float:
        err = self._altitude - self.current_altitude_m()
        vz_up = max(-0.3, min(0.3, 0.4 * err))
        return -vz_up

    def _planner_loop(self) -> None:
        self._log("planner waiting for takeoff...")
        if not self._wait_for_takeoff():
            return
        self._log(f"takeoff ok, alt={self.current_altitude_m():.2f}")

        # Wait for map + tf
        t0 = time.monotonic()
        while rclpy.ok() and (time.monotonic() - t0) < 30.0:
            if self._pose_ok and self._grid_msg is not None:
                break
            self._set_cmd(0.0, 0.0, self._alt_vd())
            time.sleep(0.1)
        if not self._pose_ok or self._grid_msg is None:
            self._log(f"no pose/map (pose_ok={self._pose_ok} grid={self._grid_msg is not None})")
            self._exploration_done = True
            return
        if self._home is None:
            self._home = (self._pos_x, self._pos_y, self._pos_z, self._yaw)
        self._log(f"home=({self._home[0]:.2f},{self._home[1]:.2f}) "
                  f"pos=({self._pos_x:.2f},{self._pos_y:.2f})")

        # Hold position for 10 seconds to let SLAM stabilize. 3s wasn't
        # enough: the occupancy grid has too little known-free space, A*
        # fails on first frontier, empty_cycles reaches 5 within 5s, and
        # the mission terminates before the drone moves at all.
        self._log("stabilizing SLAM for 10 seconds...")
        t_stable = time.monotonic() + 10.0
        while rclpy.ok() and time.monotonic() < t_stable:
            self._set_cmd(0.0, 0.0, self._alt_vd())
            time.sleep(0.1)

        empty_cycles = 0
        cur_goal: Optional[Tuple[float, float]] = None
        cur_score = 0.0
        cur_path_world: List[Tuple[float, float]] = []
        cur_path_idx = 0
        cur_goal_t = 0.0
        last_replan_better_t = 0.0
        last_progress_t = time.monotonic()
        last_progress_dist = float("inf")
        last_log = 0.0
        last_pose_log = 0.0
        pose_log_fp = open("/tmp/explore_pose.log", "w", buffering=1)
        n_goals = 0
        skip_count = 0
        # Set by triangle detection; next replan forbids descending inflation
        # below self._inflate_cells so A* can't re-enter the narrow pinch.
        force_max_inflation_next = False

        REPLAN_PERIOD = 2.0      # replan every 2s (was 3.0 — react faster to stuck)
        STUCK_TIMEOUT = 5.0      # seconds without progress → blacklist + replan (was 20.0)
        STUCK_MIN_PROGRESS = 0.2 # need >=0.2m progress in STUCK_TIMEOUT (was 0.3)
        # Position-stuck: if drone hasn't physically moved >ZONE_RADIUS in
        # ZONE_TIMEOUT seconds while a goal is active → blacklist this goal.
        # Reacts immediately (every loop tick), not only at replan boundaries.
        ZONE_TIMEOUT = 5.0
        ZONE_RADIUS = 0.30
        zone_anchor_pos: Tuple[float, float] = (self._pos_x, self._pos_y)
        zone_anchor_t = time.monotonic()
        last_plan_t = 0.0

        while rclpy.ok() and not self._exploration_done:
            t = time.monotonic() - self._t_boot
            now = time.monotonic()

            if now - last_pose_log >= 1.0:
                last_pose_log = now
                pose_log_fp.write(
                    f"t={t:.1f} x={self._pos_x:.2f} y={self._pos_y:.2f} z={self._pos_z:.2f}\n"
                )

            grid_msg = self._grid_msg
            if grid_msg is None:
                self._set_cmd(0.0, 0.0, self._alt_vd())
                time.sleep(0.1)
                continue

            info = grid_msg.info
            arr = np.asarray(grid_msg.data, dtype=np.int8).reshape(info.height, info.width)
            inflated = inflate_occupancy(arr, self._inflate_cells)

            # Position-stuck zone tracker: drone moved out of anchor → reset.
            if math.hypot(self._pos_x - zone_anchor_pos[0],
                          self._pos_y - zone_anchor_pos[1]) > ZONE_RADIUS:
                zone_anchor_pos = (self._pos_x, self._pos_y)
                zone_anchor_t = now

            # If we have a goal but haven't moved >ZONE_RADIUS for ZONE_TIMEOUT
            # seconds → blacklist this goal and force immediate replan.
            zone_stuck = (
                cur_goal is not None
                and now >= self._collision_active_until
                and (now - zone_anchor_t) > ZONE_TIMEOUT
            )
            if zone_stuck:
                triangle = self._register_stuck_event(
                    now, self._pos_x, self._pos_y
                )
                # Only blacklist the goal if the drone is stuck NEAR it —
                # i.e. physically at the destination and can't progress the
                # last stretch. If stuck far away, the issue is the path/
                # corridor; the goal itself (often the last remaining frontier
                # cluster in a corner) must stay reachable, otherwise scoring
                # filters it out and exploration terminates with corners
                # unexplored. The bottleneck at stuck position (radius 0.5m,
                # 60s TTL) forces A* to route around the pinch.
                goal_dist = math.hypot(
                    cur_goal[0] - self._pos_x,
                    cur_goal[1] - self._pos_y,
                )
                near_goal = goal_dist < 1.5
                # TRIANGLE (≥3 stucks in 30s at same centroid) means the goal
                # is unreachable through ANY A*-planned corridor: even with
                # new bottlenecks, the planner keeps finding paths the drone
                # physically can't traverse. Blacklist the goal regardless of
                # distance — scoring will pick a different cluster next cycle.
                force_blacklist = triangle
                do_blacklist = near_goal or force_blacklist
                self._log(
                    f"ZONE-STUCK {ZONE_TIMEOUT:.0f}s @ "
                    f"({self._pos_x:.2f},{self._pos_y:.2f}) "
                    f"goal=({cur_goal[0]:.2f},{cur_goal[1]:.2f}) "
                    f"goal_dist={goal_dist:.2f} "
                    f"→ bottleneck{'+blacklist' if do_blacklist else ''}+replan"
                    + (" [TRIANGLE]" if triangle else "")
                )
                if do_blacklist:
                    # TRIANGLE → hard TTL (45s), near_goal only → soft (12s).
                    ttl = self._blacklist_ttl if force_blacklist \
                        else self._blacklist_ttl_soft
                    self._blacklist.append(
                        (cur_goal[0], cur_goal[1], now + ttl)
                    )
                cur_goal = None
                cur_path_world = []
                zone_anchor_pos = (self._pos_x, self._pos_y)
                zone_anchor_t = now
                last_plan_t = 0.0  # force replan this cycle
                if triangle:
                    force_max_inflation_next = True

            need_replan = (now - last_plan_t) > REPLAN_PERIOD
            if cur_goal is None and (now - last_plan_t) > 1.0:
                need_replan = True

            best_frontier: Optional[Tuple[float, float, float, int]] = None
            n_clusters = 0
            n_frontier_cells = 0

            if need_replan:
                last_plan_t = now
                fmask = find_frontier_cells(arr)
                n_frontier_cells = int(fmask.sum())
                clusters = cluster_frontiers(fmask, self._min_cluster_cells)
                n_clusters = len(clusters)
                self._blacklist = [b for b in self._blacklist if b[2] > now]
                active_bottlenecks = self._active_bottlenecks(now)

                # Collect valid candidates first (geometry + filters),
                # then order them via greedy NN-tour (TSP heuristic).
                candidates: List[Tuple[int, float, float, int, int]] = []
                drone_gx, drone_gy = world_to_grid(self._pos_x, self._pos_y, info)
                for comp in clusters:
                    # For large clusters: pick the farthest free cell from drone
                    # For small clusters: use centroid (original behavior)
                    if len(comp) > 100:
                        # Pick frontier cell at ~75th percentile distance from drone
                        # (not farthest — that lands in unknown corners)
                        free_cells = [
                            (yy, xx, (yy - drone_gy) ** 2 + (xx - drone_gx) ** 2)
                            for (yy, xx) in comp
                            if inflated[yy, xx] == 0
                        ]
                        if not free_cells:
                            continue
                        free_cells.sort(key=lambda c: c[2])
                        pick_idx = min(len(free_cells) - 1, int(len(free_cells) * 0.75))
                        cy_i, cx_i = free_cells[pick_idx][0], free_cells[pick_idx][1]
                    else:
                        ys = np.array([c[0] for c in comp], dtype=np.float64)
                        xs = np.array([c[1] for c in comp], dtype=np.float64)
                        cy_i = int(round(float(ys.mean())))
                        cx_i = int(round(float(xs.mean())))
                        if not (0 <= cy_i < inflated.shape[0] and 0 <= cx_i < inflated.shape[1]) \
                                or inflated[cy_i, cx_i] != 0:
                            best_d = float("inf")
                            best_cell = None
                            for (yy, xx) in comp:
                                if inflated[yy, xx] == 0:
                                    dd = (yy - cy_i) ** 2 + (xx - cx_i) ** 2
                                    if dd < best_d:
                                        best_d = dd
                                        best_cell = (yy, xx)
                            if best_cell is None:
                                continue
                            cy_i, cx_i = best_cell
                    wx, wy = grid_to_world(cx_i, cy_i, info)
                    if any(
                        math.hypot(wx - bx, wy - by) < self._blacklist_radius
                        for bx, by, _ in self._blacklist
                    ):
                        continue
                    # Skip frontiers inside an active bottleneck — A* would
                    # fail on them and the cycle would just repeat.
                    if any(
                        math.hypot(wx - bx, wy - by) < br
                        for (bx, by, br) in active_bottlenecks
                    ):
                        continue
                    d = math.hypot(wx - self._pos_x, wy - self._pos_y)
                    # Penalize very close frontiers (< 0.15m) — not worth the maneuver
                    if d < 0.15:
                        continue
                    candidates.append((len(comp), wx, wy, cx_i, cy_i))

                # Greedy nearest-neighbor TSP tour through all candidates
                # starting from the drone's real pose+heading. This produces a
                # coherent sweep (no corner-to-corner jumps) and replaces the
                # prior local exp(-d) scoring which was globally inconsistent.
                #   cost = dist * (1 + TURN_ALPHA * dang / pi) / log1p(size)
                # - dist   : Euclidean from last tour point to candidate
                # - dang   : heading change (0 = keep going straight)
                # - size   : log-scaled bonus for large clusters (mild)
                # After picking a candidate, heading updates to the leg just
                # travelled so the next leg continues the sweep direction.
                TURN_ALPHA = 2.0  # 180° turn triples base cost
                scored: List[Tuple[float, int, float, float, int, int]] = []
                remaining = list(candidates)
                tour_x, tour_y = self._pos_x, self._pos_y
                tour_heading = self._yaw
                while remaining:
                    best_i = -1
                    best_cost = float("inf")
                    for i, (sz_i, wx_i, wy_i, _, _) in enumerate(remaining):
                        dx_i = wx_i - tour_x
                        dy_i = wy_i - tour_y
                        d_i = math.hypot(dx_i, dy_i)
                        ang_to_i = math.atan2(dy_i, dx_i) if d_i > 1e-6 else tour_heading
                        dang_i = abs(_normalize_angle(ang_to_i - tour_heading))
                        turn_mult_i = 1.0 + TURN_ALPHA * (dang_i / math.pi)
                        size_bonus_i = max(1.0, math.log1p(sz_i))
                        cost_i = (d_i * turn_mult_i) / size_bonus_i
                        if cost_i < best_cost:
                            best_cost = cost_i
                            best_i = i
                    sz_p, wx_p, wy_p, cx_p, cy_p = remaining.pop(best_i)
                    # Tour-rank "score" (earlier = higher) for log compatibility
                    tour_rank = float(len(candidates) - len(scored))
                    scored.append((tour_rank, sz_p, wx_p, wy_p, cx_p, cy_p))
                    if math.hypot(wx_p - tour_x, wy_p - tour_y) > 1e-6:
                        tour_heading = math.atan2(wy_p - tour_y, wx_p - tour_x)
                    tour_x, tour_y = wx_p, wy_p
                if scored:
                    sc, sz, wx, wy, gx_c, gy_c = scored[0]
                    best_frontier = (wx, wy, sc, sz)
                    self._log(
                        f"best frontier: ({wx:.2f},{wy:.2f}) score={sc:.2f} "
                        f"size={sz} n_scored={len(scored)} "
                        f"alts_available={min(len(scored), self._max_alternatives)}"
                    )
                else:
                    self._log(f"no scored frontiers (clusters={n_clusters} frontier_cells={fmask.sum()})")

                # Goal hysteresis logic
                pick_new = False
                if cur_goal is None:
                    pick_new = True
                else:
                    dx = cur_goal[0] - self._pos_x
                    dy = cur_goal[1] - self._pos_y
                    dist_cur = math.hypot(dx, dy)
                    if dist_cur < self._reach_tol:
                        self._log(f"reached goal ({cur_goal[0]:.2f},{cur_goal[1]:.2f})")
                        # Don't blacklist on reached — the area is explored,
                        # new frontiers will naturally appear elsewhere
                        pick_new = True
                    elif (now - last_progress_t) > STUCK_TIMEOUT and \
                            (last_progress_dist - dist_cur) < STUCK_MIN_PROGRESS:
                        self._log(f"stuck @ goal dist={dist_cur:.2f}; blacklisting & replan")
                        self._blacklist.append(
                            (cur_goal[0], cur_goal[1], now + self._blacklist_ttl)
                        )
                        pick_new = True
                    # Goal stickiness: once committed, stay committed until the
                    # goal is reached, A* fails, or ZONE-STUCK fires. Prior
                    # "much better frontier × 2" rule caused diagonal crossings
                    # between corners as cluster scores fluctuated.

                if pick_new:
                    if not scored:
                        empty_cycles += 1
                        self._log(f"no valid frontier (empty_cycles={empty_cycles})")
                        cur_goal = None
                        cur_path_world = []
                        # Before giving up: a stale soft-blacklist can hide the
                        # last remaining frontier cluster (e.g. an unreached
                        # corner whose goal was blacklisted on ZONE-STUCK).
                        # Drop soft entries so the next cycle re-scores them.
                        if empty_cycles >= self._retry_cleared_after_cycles:
                            soft_cutoff = now + self._blacklist_ttl_soft + 1.0
                            before = len(self._blacklist)
                            self._blacklist = [
                                b for b in self._blacklist if b[2] > soft_cutoff
                            ]
                            if len(self._blacklist) < before:
                                self._log(
                                    f"cleared {before - len(self._blacklist)} "
                                    f"soft-blacklisted frontiers for retry"
                                )
                        if empty_cycles >= 15:
                            self._log("exploration finished — no frontiers")
                            break
                    else:
                        # Try up to N ranked frontiers in this cycle — when the
                        # best is unreachable, next-best is usually a DIFFERENT
                        # direction to the same unknown region (alternative path).
                        picked = False
                        n_tried = 0
                        n_astar_failed = 0
                        n_too_close = 0
                        total_alts = min(len(scored), self._max_alternatives)
                        ALT_SEARCH_TIMEOUT = 5.0
                        t_alt_deadline = now + ALT_SEARCH_TIMEOUT
                        # On triangle detection, forbid descending inflation
                        # below _inflate_cells this replan — otherwise A* will
                        # find the same narrow pinch again. One-shot: consumed
                        # on entry, reset for future replans.
                        alt_inflate_levels: Optional[List[int]] = (
                            [self._inflate_cells] if force_max_inflation_next
                            else None
                        )
                        force_max_inflation_next = False
                        for alt_idx, (sc, sz, wx, wy, _gx, _gy) in enumerate(
                            scored[: self._max_alternatives]
                        ):
                            if time.monotonic() > t_alt_deadline:
                                self._log(
                                    f"alt-search timeout (>{ALT_SEARCH_TIMEOUT:.0f}s) "
                                    f"after {n_tried}/{total_alts} alts — blacklist & replan"
                                )
                                if cur_goal is not None:
                                    self._blacklist.append(
                                        (cur_goal[0], cur_goal[1],
                                         now + self._blacklist_ttl_soft)
                                    )
                                    cur_goal = None
                                    cur_path_world = []
                                break
                            n_tried += 1
                            self._log(
                                f"planning alt {alt_idx+1}/{total_alts} "
                                f"to ({wx:.2f},{wy:.2f}) score={sc:.2f}"
                            )
                            path_result, inflate_used = plan_progressive(
                                arr, info,
                                (self._pos_x, self._pos_y), (wx, wy),
                                inflate_levels=alt_inflate_levels,
                                unknown_penalty=self._unknown_penalty,
                                blocked_zones=active_bottlenecks,
                            )
                            if path_result is None:
                                n_astar_failed += 1
                                self._log(
                                    f"  A* failed to ({wx:.2f},{wy:.2f}); "
                                    f"soft-blacklisting {self._blacklist_ttl_soft}s"
                                )
                                self._blacklist.append(
                                    (wx, wy, now + self._blacklist_ttl_soft)
                                )
                                continue

                            # Path found — validate length
                            path_world_local = path_result
                            if len(path_world_local) > 1:
                                path_world_local = path_world_local[1:]
                            if len(path_world_local) <= 1:
                                path_dist = math.hypot(wx - self._pos_x, wy - self._pos_y)
                            else:
                                path_dist = sum(
                                    math.hypot(
                                        path_world_local[i+1][0] - path_world_local[i][0],
                                        path_world_local[i+1][1] - path_world_local[i][1],
                                    )
                                    for i in range(len(path_world_local) - 1)
                                )
                            if path_dist < self._min_path_dist:
                                n_too_close += 1
                                skip_count += 1
                                self._log(
                                    f"  skip too-close ({wx:.2f},{wy:.2f}) "
                                    f"path_dist={path_dist:.2f}m (skip_count={skip_count})"
                                )
                                if skip_count >= 3:
                                    self._blacklist.append(
                                        (wx, wy, now + self._blacklist_ttl)
                                    )
                                    skip_count = 0
                                continue  # try next alternative

                            # Success — commit this frontier
                            if inflate_used < self._inflate_cells:
                                self._log(
                                    f"  narrow passage: inflation={inflate_used} cells"
                                )
                            cur_path_world = path_world_local
                            empty_cycles = 0
                            skip_count = 0
                            cur_path_idx = 0
                            cur_goal = (wx, wy)
                            cur_score = sc
                            cur_goal_t = now
                            last_progress_t = now
                            last_progress_dist = math.hypot(
                                wx - self._pos_x, wy - self._pos_y
                            )
                            n_goals += 1
                            self._log(
                                f"NEW GOAL #{n_goals} ({wx:.2f},{wy:.2f}) "
                                f"score={sc:.2f} size={sz} pathlen={len(cur_path_world)} "
                                f"alt={alt_idx+1}/{n_tried}"
                            )
                            picked = True
                            break  # stop iterating alternatives

                        if not picked:
                            cur_goal = None
                            cur_path_world = []
                            # Distinguish "no path exists" from "all frontiers
                            # sit right on top of us" — only the former indicates
                            # exploration is stalling.  If every candidate failed
                            # purely because it was too close, the map will grow
                            # on the next scan and new, farther frontiers will
                            # appear; don't count that toward the finish gate.
                            if n_astar_failed > 0:
                                empty_cycles += 1
                                self._log(
                                    f"alternatives exhausted: {n_astar_failed} "
                                    f"A*-fail, {n_too_close} too-close "
                                    f"(empty_cycles={empty_cycles})"
                                )
                                if empty_cycles >= self._retry_cleared_after_cycles:
                                    soft_cutoff = now + self._blacklist_ttl_soft + 1.0
                                    before = len(self._blacklist)
                                    self._blacklist = [
                                        b for b in self._blacklist
                                        if b[2] > soft_cutoff
                                    ]
                                    if len(self._blacklist) < before:
                                        self._log(
                                            f"cleared {before - len(self._blacklist)} "
                                            f"soft-blacklisted frontiers for retry"
                                        )
                                if empty_cycles >= 15:
                                    self._log(
                                        "exploration finished — no reachable frontiers"
                                    )
                                    break
                            else:
                                # All candidates were too-close only — hover and
                                # let SLAM grow the map.  No empty_cycles bump.
                                self._log(
                                    f"all {n_tried} candidates too-close; "
                                    f"waiting for map to grow"
                                )
                elif cur_goal is not None and cur_path_world:
                    # Periodic replan to current goal — adapt path to map updates
                    # and try reduced inflation if current path is blocked.
                    replan_result, replan_inflate = plan_progressive(
                        arr, info,
                        (self._pos_x, self._pos_y), cur_goal,
                        unknown_penalty=self._unknown_penalty,
                        blocked_zones=active_bottlenecks,
                    )
                    if replan_result is not None:
                        if len(replan_result) > 1:
                            replan_result = replan_result[1:]
                        cur_path_world = replan_result
                        cur_path_idx = 0
                        if replan_inflate < self._inflate_cells:
                            self._log(
                                f"replan: narrow passage, inflation="
                                f"{replan_inflate} cells"
                            )

            # ---- collision recovery (overrides everything) ----
            # While this block is active the heartbeat thread uses the cmd we
            # commit here (PX4 gets a deterministic hover/escape setpoint at
            # ~20Hz).  We deliberately `continue` past the pure-pursuit block
            # below so no stale goal-following can sneak a non-zero velocity
            # through on the same tick the collision fired.
            if now < self._collision_active_until:
                ex, ey = self._collision_vec
                # Check if escape direction is also blocked — if so, stop
                _, _, esc_sector, esc_emerg = self._compute_obstacle_velocity(ex, ey)
                if esc_emerg or esc_sector < self._collision_range:
                    # Escape blocked on every side — hover in place AND drop
                    # any cached goal/path so the post-recovery replan cannot
                    # resume a route that was computed before the bottleneck
                    # just registered by _trigger_collision_escape existed.
                    vn = 0.0
                    ve = 0.0
                    phase_str = "RECOVERY-HOLD"
                    if cur_goal is not None or cur_path_world:
                        cur_goal = None
                        cur_path_world = []
                        last_plan_t = 0.0  # force replan next tick
                else:
                    vn = ey   # ENU→NED
                    ve = ex
                    phase_str = "RECOVERY"
                self._set_cmd(vn, ve, self._alt_vd())
                if now - last_log >= 1.0:
                    last_log = now
                    self._log(
                        f"t={t:.1f} phase={phase_str} pos=({self._pos_x:.2f},{self._pos_y:.2f}) "
                        f"vN={vn:.2f} vE={ve:.2f} esc_sector={esc_sector:.2f}"
                    )
                time.sleep(0.1)
                continue

            # ---- pure-pursuit follow with proportional avoidance ----
            vn = ve = 0.0
            sector_min = float("inf")
            is_emergency = False

            if cur_goal is not None and cur_path_world:
                gx, gy = cur_goal
                dist_to_goal = math.hypot(gx - self._pos_x, gy - self._pos_y)
                if dist_to_goal < last_progress_dist - 0.1:
                    last_progress_dist = dist_to_goal
                    last_progress_t = now

                # Advance path index
                while cur_path_idx < len(cur_path_world) - 1:
                    px, py = cur_path_world[cur_path_idx]
                    if math.hypot(px - self._pos_x, py - self._pos_y) < self._lookahead:
                        cur_path_idx += 1
                    else:
                        break

                lx, ly = cur_path_world[cur_path_idx]
                vx_enu = lx - self._pos_x
                vy_enu = ly - self._pos_y
                norm = math.hypot(vx_enu, vy_enu)
                if norm > 1e-3:
                    # Slow down when approaching goal
                    approach_speed = self._max_speed
                    if dist_to_goal < 1.0:
                        approach_speed = max(self._min_speed,
                                             self._max_speed * dist_to_goal)
                    vx_enu = vx_enu / norm * approach_speed
                    vy_enu = vy_enu / norm * approach_speed

                # Apply proportional obstacle avoidance
                vx_enu, vy_enu, sector_min, is_emergency = \
                    self._compute_obstacle_velocity(vx_enu, vy_enu)

                if is_emergency:
                    # Immediately stop, then set escape vector
                    self._set_cmd(0.0, 0.0, self._alt_vd())
                    # iter12: blacklist the goal so we don't re-plan to the
                    # same pinch immediately. Soft TTL (12s) by default; hard
                    # TTL (45s) when this is a repeat collision within 10s
                    # and within 2m — signals the goal is truly unreachable
                    # from here and a different frontier must be tried.
                    if cur_goal is not None:
                        last_coll_t = getattr(self, "_last_coll_t", 0.0)
                        last_coll_pos = getattr(self, "_last_coll_pos", None)
                        is_repeat = (
                            now - last_coll_t < 10.0
                            and last_coll_pos is not None
                            and math.hypot(
                                last_coll_pos[0] - self._pos_x,
                                last_coll_pos[1] - self._pos_y,
                            ) < 2.0
                        )
                        ttl = (
                            self._blacklist_ttl if is_repeat
                            else self._blacklist_ttl_soft
                        )
                        self._blacklist.append(
                            (cur_goal[0], cur_goal[1], now + ttl)
                        )
                        self._log(
                            f"collision near goal ({cur_goal[0]:.2f},{cur_goal[1]:.2f}), "
                            f"blacklisted {ttl:.0f}s{' [REPEAT]' if is_repeat else ''}, will replan"
                        )
                    else:
                        self._log("collision, no goal")
                    self._last_coll_t = now
                    self._last_coll_pos = (self._pos_x, self._pos_y)
                    self._trigger_collision_escape()
                    cur_goal = None
                    cur_path_world = []
                    last_progress_t = now
                    time.sleep(0.1)
                    continue

                # ENU -> NED
                vn = vy_enu
                ve = vx_enu

            # Point nose along motion direction (NED yaw = atan2(vE, vN)) so
            # the chassis LiDAR filter (±46°) doesn't sit across the travel
            # axis. Skip when near-still to avoid spin-in-place on noise.
            speed_ne = math.hypot(vn, ve)
            if speed_ne > self._yaw_cmd_min_speed:
                yaw_cmd = math.atan2(ve, vn)
                # Stop-turn-go: rotate in place while yaw error is large.
                yaw_err = _normalize_angle(yaw_cmd - self._yaw_ned)
                if abs(yaw_err) > self._yaw_align_tol:
                    esc_vn, esc_ve, esc_clear = self._compute_turn_escape()
                    if esc_vn != 0.0 or esc_ve != 0.0:
                        vn = esc_vn
                        ve = esc_ve
                    else:
                        vn = 0.0
                        ve = 0.0
            else:
                yaw_cmd = float("nan")
            self._set_cmd(vn, ve, self._alt_vd(), yaw_ned=yaw_cmd)

            if now - last_log >= 1.0:
                last_log = now
                gstr = (
                    f"({cur_goal[0]:.2f},{cur_goal[1]:.2f})" if cur_goal else "None"
                )
                dstr = (
                    f"{math.hypot(cur_goal[0]-self._pos_x, cur_goal[1]-self._pos_y):.2f}"
                    if cur_goal else "-"
                )
                self._log(
                    f"t={t:.1f} phase=EXPLORE pos=({self._pos_x:.2f},{self._pos_y:.2f}) "
                    f"goal={gstr} dist={dstr} "
                    f"frontiers={n_frontier_cells} clusters={n_clusters} "
                    f"path_idx={cur_path_idx}/{len(cur_path_world)} "
                    f"sector={sector_min:.2f} "
                    f"vN={vn:.2f} vE={ve:.2f}"
                )

            time.sleep(0.1)

        self._log("returning home")
        # Dock is the only sanctioned landing spot — retry RTH up to 2 passes
        # if the first ends far from home (equilibrium, map gaps, collisions).
        for rth_attempt in range(1, 3):
            self._return_home()
            if self._home is None:
                break
            dist_h = math.hypot(
                self._home[0] - self._pos_x, self._home[1] - self._pos_y
            )
            if dist_h < 1.0:
                break
            self._log(
                f"RTH pass {rth_attempt} ended {dist_h:.2f}m from home — retrying"
            )
        self._save_map_and_home()
        # Precision landing on the ArUco dock marker
        self._precision_land()
        # After _precision_land() PX4 is in AUTO.LAND (or already on the ground).
        # Do NOT send _alt_vd() here — it would command a climb back to
        # self._altitude and fight the LAND, producing chaotic hover above home.
        self._set_cmd(0.0, 0.0, 0.0)
        self._exploration_done = True

    def _return_home(self) -> None:
        if self._home is None:
            return
        hx, hy = self._home[0], self._home[1]
        t_end = time.monotonic() + 180.0
        self._log(f"RTH to ({hx:.2f},{hy:.2f})")
        last_log = 0.0
        # Stuck detector: if dist doesn't drop > 0.5m within 10s the drone is
        # caught in an A*-vs-repulsion equilibrium. Execute a perpendicular
        # escape nudge (alternating sides) and keep trying — dock is the only
        # sanctioned landing spot, so we do not hand off mid-map.
        stuck_anchor_t = time.monotonic()
        stuck_anchor_dist = math.hypot(hx - self._pos_x, hy - self._pos_y)
        escape_count = 0
        max_escapes = 4

        while rclpy.ok() and time.monotonic() < t_end:
            now = time.monotonic()
            dx = hx - self._pos_x
            dy = hy - self._pos_y
            dist = math.hypot(dx, dy)
            if (stuck_anchor_dist - dist) > 0.5:
                stuck_anchor_t = now
                stuck_anchor_dist = dist
                escape_count = 0  # progress resumed — reset escape budget
            elif (now - stuck_anchor_t) > 10.0:
                escape_count += 1
                if escape_count > max_escapes:
                    self._log(
                        f"RTH stuck @ dist={dist:.2f} — {max_escapes} escapes "
                        f"exhausted, giving up; fallback will reposition"
                    )
                    break
                side = 1.0 if (escape_count % 2 == 1) else -1.0
                home_ang = math.atan2(dy, dx)
                perp_ang = home_ang + side * math.pi / 2.0
                self._log(
                    f"RTH stuck @ dist={dist:.2f} — escape {escape_count}/"
                    f"{max_escapes} perpendicular side={int(side)}"
                )
                t_esc = time.monotonic() + 2.0
                esc_v = 0.3
                while rclpy.ok() and time.monotonic() < t_esc:
                    vn_esc = esc_v * math.sin(perp_ang)
                    ve_esc = esc_v * math.cos(perp_ang)
                    self._set_cmd(vn_esc, ve_esc, self._alt_vd())
                    time.sleep(0.1)
                stuck_anchor_t = time.monotonic()
                stuck_anchor_dist = math.hypot(hx - self._pos_x, hy - self._pos_y)
                continue
            if dist < 0.5:
                self._log(f"home reached, dist={dist:.2f}")
                # Hover for 3 seconds at home
                t_hover = time.monotonic() + 3.0
                while rclpy.ok() and time.monotonic() < t_hover:
                    self._set_cmd(0.0, 0.0, self._alt_vd())
                    time.sleep(0.1)
                break

            # Collision recovery during RTH
            if now < self._collision_active_until:
                ex, ey = self._collision_vec
                _, _, esc_sector, esc_emerg = self._compute_obstacle_velocity(ex, ey)
                if esc_emerg or esc_sector < self._collision_range:
                    self._set_cmd(0.0, 0.0, self._alt_vd())
                else:
                    self._set_cmd(ey, ex, self._alt_vd())
                time.sleep(0.1)
                continue

            # Plan A* to home (progressive inflation for narrow passages)
            grid_msg = self._grid_msg
            path_world: List[Tuple[float, float]] = []
            path_from_astar = False
            if grid_msg is not None:
                info = grid_msg.info
                arr = np.asarray(grid_msg.data, dtype=np.int8).reshape(
                    info.height, info.width
                )
                rth_result, _ = plan_progressive(
                    arr, info,
                    (self._pos_x, self._pos_y), (hx, hy),
                    unknown_penalty=self._unknown_penalty,
                    blocked_zones=self._active_bottlenecks(time.monotonic()),
                )
                if rth_result is not None:
                    path_world = rth_result
                    path_from_astar = True
            if not path_world:
                path_world = [(hx, hy)]

            # Find lookahead point
            lookahead_pt = path_world[-1]
            for px, py in path_world:
                d = math.hypot(px - self._pos_x, py - self._pos_y)
                if d >= self._lookahead:
                    lookahead_pt = (px, py)
                    break
            lx, ly = lookahead_pt
            vx_enu = lx - self._pos_x
            vy_enu = ly - self._pos_y
            norm = math.hypot(vx_enu, vy_enu)
            if norm > 1e-3:
                speed = min(self._return_speed, self._return_speed * dist)
                speed = max(self._min_speed, speed)
                vx_enu = vx_enu / norm * speed
                vy_enu = vy_enu / norm * speed

            # Apply obstacle avoidance during return too. With a valid A*
            # path the inflation already covers static geometry, but control
            # drift (~0.05m) + tilt at cruise (~0.05m) still put the drone
            # inside the collision_range if repulsion is fully disabled.
            # Use REDUCED repulsion (gain 0.35) — enough to steer away from
            # close walls, not enough to create stable equilibrium that
            # cancels the A* lookahead.
            rth_repulse_gain = 0.35 if path_from_astar else 1.0
            vx_enu, vy_enu, sector_min, is_emergency = \
                self._compute_obstacle_velocity(
                    vx_enu, vy_enu, repulse_gain=rth_repulse_gain
                )
            if is_emergency:
                self._set_cmd(0.0, 0.0, self._alt_vd())
                self._trigger_collision_escape()
                time.sleep(0.1)
                continue

            vn = vy_enu
            ve = vx_enu
            # Same nose-to-motion + stop-turn-go as the main explore loop.
            speed_ne = math.hypot(vn, ve)
            if speed_ne > self._yaw_cmd_min_speed:
                yaw_cmd = math.atan2(ve, vn)
                yaw_err = _normalize_angle(yaw_cmd - self._yaw_ned)
                if abs(yaw_err) > self._yaw_align_tol:
                    esc_vn, esc_ve, _esc_clear = self._compute_turn_escape()
                    if esc_vn != 0.0 or esc_ve != 0.0:
                        vn = esc_vn
                        ve = esc_ve
                    else:
                        vn = 0.0
                        ve = 0.0
            else:
                yaw_cmd = float("nan")
            self._set_cmd(vn, ve, self._alt_vd(), yaw_ned=yaw_cmd)

            if now - last_log >= 2.0:
                last_log = now
                self._log(f"RTH dist={dist:.2f} sector={sector_min:.2f} vN={vn:.2f} vE={ve:.2f}")

            time.sleep(0.1)

        self._set_cmd(0.0, 0.0, self._alt_vd())

    # ------------------------------------------------------------------
    # Precision landing (ArUco dock marker)
    # ------------------------------------------------------------------
    def _aruco_in_base_link(self) -> Optional[Tuple[float, float, float]]:
        """Transform the latest ArUco pose into base_link.

        Returns (ex, ey, ez): marker position in base_link (ENU/FLU body frame).
          ex > 0 -> marker in front of the drone (needs vN forward),
          ey > 0 -> marker to the left of the drone (needs vE = -ey? depends on yaw),
          ez < 0 -> marker below the drone (expected).
        Returns None if transform unavailable / marker stale.
        """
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
        """Descend over the ArUco dock, then hand off to PX4 LAND."""
        self._log("precision-land: searching for ArUco dock")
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
                # No recent detection — gentle hover, keep altitude, wait for detector.
                self._set_cmd(0.0, 0.0, self._alt_vd())
                prev_ex = prev_ey = prev_t = None  # reset D-term on dropout
                if not saw_marker_at_least_once and (now - t_start) > 10.0:
                    # Before plain LAND: ensure we are over the dock XY. If
                    # RTH ended early (equilibrium), landing here would leave
                    # the drone stranded mid-map. Re-run RTH as a safety net.
                    if self._home is not None:
                        dist_h = math.hypot(
                            self._home[0] - self._pos_x,
                            self._home[1] - self._pos_y,
                        )
                        if dist_h > 1.0:
                            self._log(
                                f"precision-land: no marker, off-dock by "
                                f"{dist_h:.2f}m — re-running RTH before LAND"
                            )
                            self._return_home()
                    self._log("precision-land: no marker → LAND at home XY")
                    break
                time.sleep(0.1)
                continue

            saw_marker_at_least_once = True
            ex, ey, ez = marker  # body-frame position of marker
            agl = -ez if ez < 0 else self.current_altitude_m()
            lat_err = math.hypot(ex, ey)

            # PD controller (body frame). D-term damps the oscillation we saw —
            # P-only with a tight gate caused hunting back-and-forth above the marker.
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

            # body FLU → world ENU using current yaw
            cy = math.cos(self._yaw)
            sy = math.sin(self._yaw)
            vx_enu = cy * vx_body - sy * vy_body
            vy_enu = sy * vx_body + cy * vy_body
            vn = vy_enu
            ve = vx_enu

            # Vertical: descend continuously, but scale speed by how centred we are.
            # Fully centred (lat_err≈0) → full descent. lat_err >= soft_m → stop descent.
            # This avoids the "all-or-nothing" gate that made the drone hover and hunt.
            base_descent = (self._pland_descent_v_slow
                            if agl < self._pland_slow_below_m
                            else self._pland_descent_v)
            center_factor = max(0.0, 1.0 - lat_err / self._pland_descent_soft_m)
            vd = base_descent * center_factor  # NED: down is positive

            self._set_cmd(vn, ve, vd)

            if agl <= self._pland_final_alt_m and lat_err < self._pland_center_tol:
                self._log(f"precision-land: {agl:.2f}m AGL, lat={lat_err*100:.1f}cm → LAND")
                break

            if now - last_log >= 1.0:
                last_log = now
                self._log(
                    f"pland agl={agl:.2f} lat={lat_err*100:.1f}cm "
                    f"body=({ex:+.2f},{ey:+.2f}) vN={vn:+.2f} vE={ve:+.2f} vD={vd:+.2f}"
                )
            time.sleep(0.1)

        # Hand off to PX4 LAND command (VEHICLE_CMD_NAV_LAND = 21)
        self._set_cmd(0.0, 0.0, 0.0)
        try:
            from px4_msgs.msg import VehicleCommand  # type: ignore
            self._log("precision-land: sending PX4 VEHICLE_CMD_NAV_LAND")
            self.send_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        except Exception as e:
            self._log(f"precision-land: NAV_LAND failed ({e}); descending via vd")
            t_end = time.monotonic() + 8.0
            while rclpy.ok() and time.monotonic() < t_end:
                self._set_cmd(0.0, 0.0, 0.4)
                time.sleep(0.1)
        self._set_cmd(0.0, 0.0, 0.0)

        # Wait for ground touch, then force-disarm so the propellers stop.
        # PX4 normally auto-disarms after AUTO.LAND, but the timeout can be a few
        # seconds — we ask explicitly to make mission completion deterministic.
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
            self._log("precision-land: touchdown — sending DISARM")
            # param1=0.0 → disarm; param2=21196.0 → force (bypass landed-check
            # safety in case PX4 hasn't latched the landed state yet).
            self.send_vehicle_command(
                VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                param1=0.0,
                param2=21196.0,
            )
            self._log("mission complete: drone disarmed")
        except Exception as e:
            self._log(f"precision-land: DISARM failed ({e})")

    def _save_map_and_home(self) -> None:
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        out_dir = os.path.join(
            "/mnt/c/CORTEXIS/Drone_new_method/maps", f"explored_{ts}"
        )
        os.makedirs(out_dir, exist_ok=True)
        map_base = os.path.join(out_dir, "map")
        self._log(f"map_saver_cli -> {map_base}")
        try:
            subprocess.run(
                [
                    "ros2", "run", "nav2_map_server", "map_saver_cli",
                    "-f", map_base,
                    "--ros-args", "-p", "use_sim_time:=true",
                ],
                timeout=20.0,
            )
        except Exception as e:
            self._log(f"map_saver_cli failed: {e}")
        if self._home is not None:
            hx, hy, hz, hyaw = self._home
            with open(os.path.join(out_dir, "home_pose.yaml"), "w") as f:
                f.write(
                    "# Home pose (first valid map->base_link TF)\n"
                    f"x: {hx}\ny: {hy}\nz: {hz}\nyaw: {hyaw}\n"
                )


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--altitude", type=float, default=1.0)
    ap.add_argument("--use-sim-time", action="store_true", default=True)
    args = ap.parse_args()

    rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)
    node = ExploreMission(altitude=args.altitude, use_sim_time=args.use_sim_time)
    try:
        rc = node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
