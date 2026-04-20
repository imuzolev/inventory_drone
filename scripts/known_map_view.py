#!/usr/bin/env python3
"""Known-map 2D view — publishes a pre-rendered floor plan with live drone position.

Draws the simple_room layout (walls, obstacles) as a top-down image, overlays
the drone icon at the current TF position/yaw.  Published as sensor_msgs/Image
on /drone/known_map_view for display in an RViz2 Image panel.
"""
from __future__ import annotations

import math
import os

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

# ---------------------------------------------------------------------------
# Map geometry
# ---------------------------------------------------------------------------
MAP_RANGE = 7.5          # metres from centre (-7.5 … +7.5)
PX_PER_M = 40            # resolution
IMG_SIZE = int(2 * MAP_RANGE * PX_PER_M)  # 600 px

ICON_PATH = os.path.join(
    os.path.dirname(__file__), os.pardir,
    "simulation", "models", "drone_icon", "drone_icon.png",
)
ICON_SIZE_M = 1.0   # visual icon size on map (not physical drone size)

# ---------------------------------------------------------------------------
# Colours (BGR)
# ---------------------------------------------------------------------------
C_BG      = (25, 22, 18)
C_FLOOR   = (45, 42, 38)
C_WALL    = (170, 170, 165)
C_PILLAR  = (130, 125, 120)
C_CRATE_B = (60, 110, 165)      # brown
C_CRATE_BL = (170, 100, 55)     # blue
C_CRATE_GR = (70, 140, 55)      # green
C_BARRIER = (150, 148, 140)
C_SPHERE  = (55, 50, 210)       # red
C_SHELF   = (120, 115, 105)
C_STRIPE_Y = (40, 210, 240)     # yellow
C_STRIPE_O = (30, 130, 240)     # orange
C_STRIPE_BL = (210, 110, 45)    # blue accent
C_DOCK    = (80, 180, 80)       # green landing pad
C_TRAIL   = (120, 100, 50)      # trajectory trail


def w2px(x: float, y: float) -> tuple[int, int]:
    """World (metres) -> pixel coords."""
    px = int((x + MAP_RANGE) * PX_PER_M)
    py = int((MAP_RANGE - y) * PX_PER_M)
    return px, py


def m2px(m: float) -> int:
    """Metres -> pixel length."""
    return max(1, int(m * PX_PER_M))


def draw_rotated_rect(
    img: np.ndarray, cx: float, cy: float,
    w: float, h: float, yaw: float, color: tuple[int, ...],
) -> None:
    """Draw a filled rotated rectangle in world coords."""
    rect = ((w2px(cx, cy)), (m2px(w), m2px(h)), -math.degrees(yaw))
    box = cv2.boxPoints(rect).astype(np.intp)
    cv2.fillPoly(img, [box], color)


def draw_circle(
    img: np.ndarray, cx: float, cy: float, r: float, color: tuple[int, ...],
) -> None:
    cv2.circle(img, w2px(cx, cy), m2px(r), color, -1, cv2.LINE_AA)


def draw_rect(
    img: np.ndarray, cx: float, cy: float,
    w: float, h: float, color: tuple[int, ...],
) -> None:
    """Axis-aligned filled rectangle."""
    x1, y1 = w2px(cx - w / 2, cy + h / 2)
    x2, y2 = w2px(cx + w / 2, cy - h / 2)
    cv2.rectangle(img, (x1, y1), (x2, y2), color, -1)


def build_static_map() -> np.ndarray:
    """Render the known floor plan once."""
    img = np.full((IMG_SIZE, IMG_SIZE, 3), C_BG, dtype=np.uint8)

    # Floor
    draw_rect(img, 0, 0, 12, 12, C_FLOOR)

    # Yellow safety lines along walls
    draw_rect(img, 0, 5.7, 11.0, 0.1, C_STRIPE_Y)
    draw_rect(img, 0, -5.7, 11.0, 0.1, C_STRIPE_Y)

    # Walls (each a different shade for visual variety)
    draw_rect(img, 0, 6.0, 12, 0.2, C_WALL)                # north
    draw_rect(img, 0, -6.0, 12, 0.2, C_WALL)               # south
    draw_rect(img, 6.0, 0, 0.2, 12, C_WALL)                # east
    draw_rect(img, -6.0, 0, 0.2, 12, C_WALL)               # west

    # Wall accent stripes
    # North — blue stripe at top
    draw_rect(img, 0, 5.89, 12, 0.08, C_STRIPE_BL)
    # West — orange stripe
    draw_rect(img, -5.89, 0, 0.08, 12, C_STRIPE_O)

    # --- Obstacles ---

    # Pillars
    draw_circle(img, 0, 0, 0.4, C_PILLAR)                  # center
    draw_circle(img, 0, 0, 0.42, C_STRIPE_O)               # band (drawn as ring)
    draw_circle(img, 0, 0, 0.35, C_PILLAR)                 # fill centre back

    # Crates — group 1 (SE, brown)
    draw_rotated_rect(img, 3.5, -3.0, 1.0, 0.8, 0.15, C_CRATE_B)
    draw_rotated_rect(img, 3.3, -2.85, 0.5, 0.5, 0.4, (50, 95, 150))
    draw_rotated_rect(img, 4.2, -2.5, 0.7, 0.7, -0.1, (45, 85, 140))

    # Crates — group 2 (NW)
    draw_rotated_rect(img, -4.0, 4.0, 0.8, 0.6, 0.3, C_CRATE_BL)
    draw_rotated_rect(img, -3.3, 4.3, 0.6, 0.5, -0.2, C_CRATE_GR)

    # Shelf (east wall) — simplified as filled rectangle
    draw_rect(img, 5.5, 0, 2.0, 0.6, C_SHELF)
    # Shelf items (small coloured squares)
    draw_rect(img, 5.5, 0.1, 0.3, 0.25, (50, 50, 210))
    draw_rect(img, 5.3, -0.1, 0.25, 0.2, (60, 140, 60))
    draw_rect(img, 5.0, 0.0, 0.4, 0.3, (155, 60, 155))

    # L-barrier (SW)
    draw_rect(img, -3.5, -2.5, 2.5, 0.15, C_BARRIER)
    draw_rect(img, -4.7, -1.75, 0.15, 1.65, C_BARRIER)
    # Orange stripe on barrier top
    draw_rect(img, -3.5, -2.43, 2.5, 0.06, C_STRIPE_O)

    # Red sphere
    draw_circle(img, -1.5, 1.5, 0.85, C_SPHERE)

    # Dock / landing pad marker
    draw_circle(img, 3.0, 3.0, 0.35, C_DOCK)

    # Labels (small, non-intrusive)
    font = cv2.FONT_HERSHEY_SIMPLEX
    cv2.putText(img, "DOCK", w2px(3.0, 2.5), font, 0.35, (100, 200, 100), 1, cv2.LINE_AA)

    return img


def load_drone_icon(size_px: int) -> tuple[np.ndarray, np.ndarray]:
    """Load the drone icon PNG and return (bgr, alpha) resized to size_px."""
    path = os.path.normpath(ICON_PATH)
    raw = cv2.imread(path, cv2.IMREAD_UNCHANGED)
    if raw is None:
        # Fallback: draw a simple arrow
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

    # The icon is red on white background. Make the white transparent.
    # Detect white-ish pixels (R>200, G>200, B>200) and zero their alpha.
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    _, white_mask = cv2.threshold(gray, 200, 255, cv2.THRESH_BINARY)
    alpha[white_mask == 255] = 0

    bgr = cv2.resize(bgr, (size_px, size_px), interpolation=cv2.INTER_AREA)
    alpha = cv2.resize(alpha, (size_px, size_px), interpolation=cv2.INTER_AREA)
    return bgr, alpha


def overlay_icon(
    canvas: np.ndarray,
    icon_bgr: np.ndarray, icon_alpha: np.ndarray,
    cx: int, cy: int, yaw_rad: float,
) -> None:
    """Paste rotated drone icon onto canvas at (cx, cy)."""
    sz = icon_bgr.shape[0]
    # Rotate icon around its centre
    M = cv2.getRotationMatrix2D((sz / 2, sz / 2), math.degrees(yaw_rad), 1.0)
    rot_bgr = cv2.warpAffine(icon_bgr, M, (sz, sz), borderValue=(0, 0, 0))
    rot_alpha = cv2.warpAffine(icon_alpha, M, (sz, sz), borderValue=0)

    half = sz // 2
    x1 = cx - half
    y1 = cy - half
    x2 = x1 + sz
    y2 = y1 + sz

    # Clip to canvas bounds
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


class KnownMapView(Node):
    def __init__(self) -> None:
        super().__init__("known_map_view")
        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        qos = QoSProfile(depth=1)
        qos.reliability = QoSReliabilityPolicy.RELIABLE
        qos.durability = QoSDurabilityPolicy.VOLATILE
        self.pub = self.create_publisher(Image, "/drone/known_map_view", qos)

        self.static_map = build_static_map()
        icon_size = m2px(ICON_SIZE_M)
        self.icon_bgr, self.icon_alpha = load_drone_icon(icon_size)

        # Trail history — unbounded, drops consecutive duplicates to keep
        # the buffer small (whole mission: ~1–2k unique pixel points).
        self.trail: list[tuple[int, int]] = []

        self.timer = self.create_timer(0.1, self._tick)  # 10 Hz
        self.get_logger().info(
            f"known_map_view: {IMG_SIZE}x{IMG_SIZE}px, {PX_PER_M}px/m"
        )

    def _tick(self) -> None:
        # Look up drone position
        try:
            t = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
            dx = t.transform.translation.x
            dy = t.transform.translation.y
            # Extract yaw from quaternion
            q = t.transform.rotation
            siny = 2.0 * (q.w * q.z + q.x * q.y)
            cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            yaw = math.atan2(siny, cosy)
            has_pose = True
        except TransformException:
            dx, dy, yaw = 0.0, 0.0, 0.0
            has_pose = False

        # Start from the static map copy
        frame = self.static_map.copy()

        if has_pose:
            px, py = w2px(dx, dy)
            # Append only when drone moved ≥ 1 px — trail survives from start
            # to end (takeoff → RTH → land) without being trimmed.
            if not self.trail or self.trail[-1] != (px, py):
                self.trail.append((px, py))

            # Draw trail
            if len(self.trail) > 1:
                pts = np.array(self.trail, dtype=np.int32)
                cv2.polylines(frame, [pts], False, C_TRAIL, 2, cv2.LINE_AA)

            # Draw drone icon
            overlay_icon(frame, self.icon_bgr, self.icon_alpha, px, py, yaw)

        # Publish
        msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        self.pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = KnownMapView()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
