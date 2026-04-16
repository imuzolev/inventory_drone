#!/usr/bin/env python3
"""SLAM map view — renders OccupancyGrid + LaserScan + drone pose as an image.

Publishes sensor_msgs/Image on /drone/slam_map_view for the presentation viewer.
White = free, dark gray = unknown, black = occupied, green = LiDAR hits.
"""
from __future__ import annotations

import math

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

# Colours (BGR)
C_UNKNOWN  = (82, 92, 78)
C_FREE     = (235, 235, 235)
C_OCCUPIED = (0, 0, 0)
C_LIDAR    = (0, 255, 120)
C_LIDAR_RAY = (190, 230, 190)   # light green for ray lines
C_PATH     = (255, 200, 0)
C_GOAL     = (0, 220, 255)
C_DRONE    = (0, 100, 255)
C_TRAIL    = (100, 80, 40)
C_GRID     = (50, 50, 50)


def _quat_to_yaw(q) -> float:
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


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

        # Trail
        self._trail: list[tuple[float, float]] = []
        self._max_trail = 800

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
            self._trail.append((dx, dy))
            if len(self._trail) > self._max_trail:
                self._trail = self._trail[-self._max_trail:]
            if len(self._trail) > 1:
                pts = [self._w2px(wx, wy, vx, vy) for wx, wy in self._trail]
                arr = np.array(pts, dtype=np.int32)
                cv2.polylines(frame, [arr], False, C_TRAIL, 2, cv2.LINE_AA)

        # --- LiDAR scan ---
        if has_pose and self._scan is not None:
            self._render_scan(frame, dx, dy, yaw, vx, vy)

        # --- Drone marker ---
        if has_pose:
            cx, cy = self._w2px(dx, dy, vx, vy)
            # Triangle pointing in yaw direction
            sz = 10
            tip_x = int(cx + sz * 1.5 * math.cos(-yaw + math.pi / 2))
            tip_y = int(cy - sz * 1.5 * math.sin(-yaw + math.pi / 2))
            left_x = int(cx + sz * math.cos(-yaw + math.pi / 2 + 2.4))
            left_y = int(cy - sz * math.sin(-yaw + math.pi / 2 + 2.4))
            right_x = int(cx + sz * math.cos(-yaw + math.pi / 2 - 2.4))
            right_y = int(cy - sz * math.sin(-yaw + math.pi / 2 - 2.4))
            pts = np.array([[tip_x, tip_y], [left_x, left_y],
                            [right_x, right_y]], dtype=np.int32)
            cv2.fillPoly(frame, [pts], C_DRONE)
            cv2.polylines(frame, [pts], True, (255, 255, 255), 1, cv2.LINE_AA)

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
        """Draw LiDAR rays (lines from drone to hit point) on the frame."""
        scan = self._scan
        if scan is None:
            return

        cx, cy = self._w2px(dx, dy, vx, vy)
        angle = scan.angle_min
        for r in scan.ranges:
            if scan.range_min < r < scan.range_max:
                # Scan frame -> map frame
                wx = dx + r * math.cos(yaw + angle)
                wy = dy + r * math.sin(yaw + angle)
                px, py = self._w2px(wx, wy, vx, vy)
                if self._in_bounds(px, py):
                    cv2.line(frame, (cx, cy), (px, py), C_LIDAR_RAY, 1, cv2.LINE_AA)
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
