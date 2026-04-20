#!/usr/bin/env python3
"""SLAM map view — renders OccupancyGrid + LaserScan + drone pose as an image.

Publishes sensor_msgs/Image on /drone/slam_map_view for the presentation viewer.
Dark fog-of-war for unexplored areas, light for explored, black for obstacles.
"""
from __future__ import annotations

import math
import os

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import Image, LaserScan
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

# ---------------------------------------------------------------------------
# Render settings
# ---------------------------------------------------------------------------
OUT_SIZE = 600            # output image size (square)
VIEW_RANGE = 8.0          # metres around drone to render
PX_PER_M = OUT_SIZE / (2 * VIEW_RANGE)  # pixels per metre

# Drone icon
ICON_PATH = os.path.join(
    os.path.dirname(__file__), os.pardir,
    "simulation", "models", "drone_icon", "drone_icon.png",
)
ICON_SIZE_M = 1.0   # visual icon size on map (not physical drone size)

# Colours (BGR)
C_UNKNOWN  = (35, 32, 28)        # dark fog-of-war
C_FREE     = (235, 235, 230)     # explored free space
C_OCCUPIED = (15, 15, 15)        # walls/obstacles
C_LIDAR    = (0, 220, 100)       # LiDAR hit dots
C_PATH     = (255, 200, 0)
C_GOAL     = (0, 220, 255)
C_TRAIL    = (100, 80, 40)
C_GRID     = (50, 50, 50)


def _quat_to_yaw(q) -> float:
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def _load_drone_icon(size_px: int) -> tuple[np.ndarray, np.ndarray]:
    """Load the drone icon PNG and return (bgr, alpha) resized to size_px."""
    path = os.path.normpath(ICON_PATH)
    raw = cv2.imread(path, cv2.IMREAD_UNCHANGED)
    if raw is None:
        # Fallback: simple circle
        icon = np.zeros((size_px, size_px, 3), dtype=np.uint8)
        c = size_px // 2
        r = size_px // 3
        cv2.circle(icon, (c, c), r, (0, 0, 220), -1)
        alpha = np.zeros((size_px, size_px), dtype=np.uint8)
        cv2.circle(alpha, (c, c), r, 255, -1)
        return icon, alpha

    if raw.shape[2] == 4:
        bgr = raw[:, :, :3]
        alpha = raw[:, :, 3]
    else:
        bgr = raw
        alpha = np.full(raw.shape[:2], 255, dtype=np.uint8)

    # White background -> transparent
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    _, white_mask = cv2.threshold(gray, 200, 255, cv2.THRESH_BINARY)
    alpha[white_mask == 255] = 0

    bgr = cv2.resize(bgr, (size_px, size_px), interpolation=cv2.INTER_AREA)
    alpha = cv2.resize(alpha, (size_px, size_px), interpolation=cv2.INTER_AREA)
    return bgr, alpha


def _overlay_icon(
    canvas: np.ndarray,
    icon_bgr: np.ndarray, icon_alpha: np.ndarray,
    cx: int, cy: int, yaw_rad: float,
) -> None:
    """Paste rotated drone icon onto canvas at (cx, cy)."""
    sz = icon_bgr.shape[0]
    M = cv2.getRotationMatrix2D((sz / 2, sz / 2), math.degrees(yaw_rad), 1.0)
    rot_bgr = cv2.warpAffine(icon_bgr, M, (sz, sz), borderValue=(0, 0, 0))
    rot_alpha = cv2.warpAffine(icon_alpha, M, (sz, sz), borderValue=0)

    half = sz // 2
    x1, y1 = cx - half, cy - half
    x2, y2 = x1 + sz, y1 + sz

    h, w = canvas.shape[:2]
    sx1 = max(0, -x1)
    sy1 = max(0, -y1)
    sx2 = sz - max(0, x2 - w)
    sy2 = sz - max(0, y2 - h)
    dx1 = max(0, x1)
    dy1 = max(0, y1)
    dx2 = min(w, x2)
    dy2 = min(h, y2)

    if dx1 >= dx2 or dy1 >= dy2:
        return

    roi = canvas[dy1:dy2, dx1:dx2]
    src = rot_bgr[sy1:sy2, sx1:sx2]
    a = rot_alpha[sy1:sy2, sx1:sx2].astype(np.float32) / 255.0
    a3 = np.stack([a, a, a], axis=-1)
    blended = (src.astype(np.float32) * a3 + roi.astype(np.float32) * (1 - a3))
    canvas[dy1:dy2, dx1:dx2] = blended.astype(np.uint8)


class SlamMapView(Node):
    def __init__(self) -> None:
        super().__init__("slam_map_view")
        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Latest data
        self._grid: OccupancyGrid | None = None
        self._grid_img: np.ndarray | None = None  # cached rasterised grid
        self._scan: LaserScan | None = None
        self._path: list[tuple[float, float]] = []

        # Trail — unbounded, survives from start to end of mission.
        self._trail: list[tuple[float, float]] = []

        # Drone icon
        icon_px = max(1, int(ICON_SIZE_M * PX_PER_M))
        self._icon_bgr, self._icon_alpha = _load_drone_icon(icon_px)

        # --- Subscribers ---
        map_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        self.create_subscription(OccupancyGrid, "/map", self._map_cb, map_qos)

        scan_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        self.create_subscription(LaserScan, "/scan", self._scan_cb, scan_qos)

        path_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        self.create_subscription(Path, "/drone/goto/path", self._path_cb, path_qos)

        # --- Publisher ---
        pub_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        self.pub = self.create_publisher(Image, "/drone/slam_map_view", pub_qos)

        self.timer = self.create_timer(0.1, self._tick)  # 10 Hz
        self.get_logger().info(
            f"slam_map_view: {OUT_SIZE}x{OUT_SIZE}px, "
            f"view_range={VIEW_RANGE}m, {PX_PER_M:.1f}px/m"
        )

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------
    def _map_cb(self, msg: OccupancyGrid) -> None:
        self._grid = msg
        self._rasterise_grid(msg)

    def _scan_cb(self, msg: LaserScan) -> None:
        self._scan = msg

    def _path_cb(self, msg: Path) -> None:
        self._path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    # ------------------------------------------------------------------
    # Grid -> image cache
    # ------------------------------------------------------------------
    def _rasterise_grid(self, grid: OccupancyGrid) -> None:
        """Convert OccupancyGrid to a BGR image (full map, 1 cell = 1 pixel)."""
        w = grid.info.width
        h = grid.info.height
        data = np.array(grid.data, dtype=np.int8).reshape((h, w))

        img = np.full((h, w, 3), C_UNKNOWN, dtype=np.uint8)
        img[data == 0] = C_FREE
        img[data > 0] = C_OCCUPIED
        # Occupied cells with intermediate values -> darker shade
        occ_mask = data > 0
        if np.any(occ_mask):
            occ_vals = data[occ_mask].astype(np.float32) / 100.0
            darkness = (1.0 - occ_vals)  # 1=free-ish, 0=solid
            for c in range(3):
                channel = img[:, :, c].copy()
                channel[occ_mask] = (C_FREE[c] * darkness).astype(np.uint8)
                img[:, :, c] = channel

        self._grid_img = img

    # ------------------------------------------------------------------
    # World <-> pixel helpers (relative to drone-centred view)
    # ------------------------------------------------------------------
    def _w2px(self, wx: float, wy: float, dx: float, dy: float) -> tuple[int, int]:
        """World coords -> pixel in the output image (drone at centre)."""
        px = int((wx - dx + VIEW_RANGE) * PX_PER_M)
        py = int((VIEW_RANGE - (wy - dy)) * PX_PER_M)
        return px, py

    def _in_bounds(self, px: int, py: int) -> bool:
        return 0 <= px < OUT_SIZE and 0 <= py < OUT_SIZE

    # ------------------------------------------------------------------
    # Main render tick
    # ------------------------------------------------------------------
    def _tick(self) -> None:
        # Get drone pose
        try:
            t = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
            dx = t.transform.translation.x
            dy = t.transform.translation.y
            yaw = _quat_to_yaw(t.transform.rotation)
            has_pose = True
        except TransformException:
            dx, dy, yaw = 0.0, 0.0, 0.0
            has_pose = False

        # View centred on map origin for stable, centred display
        vx, vy = 0.0, 0.0

        # --- Background: extract visible portion of grid ---
        frame = np.full((OUT_SIZE, OUT_SIZE, 3), C_UNKNOWN, dtype=np.uint8)

        if self._grid is not None and self._grid_img is not None:
            self._render_grid(frame, vx, vy)

        # --- Planned path ---
        if len(self._path) >= 2:
            pts = []
            for wx, wy in self._path:
                px, py = self._w2px(wx, wy, vx, vy)
                pts.append((px, py))
            for i in range(len(pts) - 1):
                cv2.line(frame, pts[i], pts[i + 1], C_PATH, 2, cv2.LINE_AA)
            # Goal marker
            gx, gy = pts[-1]
            if self._in_bounds(gx, gy):
                cv2.circle(frame, (gx, gy), 8, C_GOAL, 2, cv2.LINE_AA)
                cv2.drawMarker(
                    frame, (gx, gy), C_GOAL,
                    cv2.MARKER_CROSS, 12, 2, cv2.LINE_AA,
                )

        # --- Trail ---
        if has_pose:
            # Append only on meaningful motion (≥1 cm) so the unbounded trail
            # stays lightweight over a full mission.
            if not self._trail or math.hypot(
                dx - self._trail[-1][0], dy - self._trail[-1][1]
            ) > 0.01:
                self._trail.append((dx, dy))
            if len(self._trail) > 1:
                pts = [self._w2px(wx, wy, vx, vy) for wx, wy in self._trail]
                arr = np.array(pts, dtype=np.int32)
                cv2.polylines(frame, [arr], False, C_TRAIL, 2, cv2.LINE_AA)

        # --- LiDAR scan ---
        if has_pose and self._scan is not None:
            self._render_scan(frame, dx, dy, yaw, vx, vy)

        # --- Drone icon ---
        if has_pose:
            cx, cy = self._w2px(dx, dy, vx, vy)
            _overlay_icon(frame, self._icon_bgr, self._icon_alpha, cx, cy, yaw)

        # --- Label ---
        cv2.putText(
            frame, "SLAM Map", (10, 25),
            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1, cv2.LINE_AA,
        )
        if has_pose:
            cv2.putText(
                frame, f"({dx:+.1f}, {dy:+.1f})", (10, OUT_SIZE - 12),
                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (140, 140, 140), 1, cv2.LINE_AA,
            )

        # Publish
        msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        self.pub.publish(msg)

    # ------------------------------------------------------------------
    def _render_grid(
        self, frame: np.ndarray, dx: float, dy: float,
    ) -> None:
        """Blit the visible portion of the cached grid image onto frame."""
        grid = self._grid
        gimg = self._grid_img
        if grid is None or gimg is None:
            return

        res = grid.info.resolution
        ox = grid.info.origin.position.x
        oy = grid.info.origin.position.y
        gw = grid.info.width
        gh = grid.info.height

        # World bounds of the visible window (centred on drone)
        wx_min = dx - VIEW_RANGE
        wy_min = dy - VIEW_RANGE
        wx_max = dx + VIEW_RANGE
        wy_max = dy + VIEW_RANGE

        # Grid-cell bounds corresponding to the visible window
        gx_min = max(0, int((wx_min - ox) / res))
        gx_max = min(gw, int(math.ceil((wx_max - ox) / res)))
        gy_min = max(0, int((wy_min - oy) / res))
        gy_max = min(gh, int(math.ceil((wy_max - oy) / res)))

        if gx_min >= gx_max or gy_min >= gy_max:
            return

        # Extract the visible slice and flip vertically:
        # grid row 0 = lowest y (bottom), but image row 0 = highest y (top)
        patch = gimg[gy_min:gy_max, gx_min:gx_max]
        if patch.size == 0:
            return
        patch = np.flip(patch, axis=0).copy()

        # World coords of the extracted patch edges
        patch_wx_min = ox + gx_min * res
        patch_wy_max = oy + gy_max * res   # top of patch in world

        # Destination rectangle in the output image
        dst_x0 = int((patch_wx_min - wx_min) * PX_PER_M)
        dst_y0 = int((wy_max - patch_wy_max) * PX_PER_M)
        dst_w = int((gx_max - gx_min) * res * PX_PER_M)
        dst_h = int((gy_max - gy_min) * res * PX_PER_M)

        if dst_w < 1 or dst_h < 1:
            return

        resized = cv2.resize(patch, (dst_w, dst_h), interpolation=cv2.INTER_NEAREST)

        # Clip to output bounds
        sx0 = max(0, -dst_x0)
        sy0 = max(0, -dst_y0)
        dx0 = max(0, dst_x0)
        dy0 = max(0, dst_y0)
        cw = min(resized.shape[1] - sx0, OUT_SIZE - dx0)
        ch = min(resized.shape[0] - sy0, OUT_SIZE - dy0)
        if cw <= 0 or ch <= 0:
            return

        frame[dy0:dy0 + ch, dx0:dx0 + cw] = resized[sy0:sy0 + ch, sx0:sx0 + cw]

    # ------------------------------------------------------------------
    def _render_scan(
        self, frame: np.ndarray, dx: float, dy: float, yaw: float,
        vx: float, vy: float,
    ) -> None:
        """Draw LiDAR hit points as small dots (no rays)."""
        scan = self._scan
        if scan is None:
            return

        angle = scan.angle_min
        for r in scan.ranges:
            if scan.range_min < r < scan.range_max:
                wx = dx + r * math.cos(yaw + angle)
                wy = dy + r * math.sin(yaw + angle)
                px, py = self._w2px(wx, wy, vx, vy)
                if self._in_bounds(px, py):
                    cv2.circle(frame, (px, py), 2, C_LIDAR, -1, cv2.LINE_AA)
            angle += scan.angle_increment


# ======================================================================
def main() -> None:
    rclpy.init()
    node = SlamMapView()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
