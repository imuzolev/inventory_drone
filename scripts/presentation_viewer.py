#!/usr/bin/env python3
"""Presentation viewer — 5-panel display for drone demos.

Layout:
  +------------------+------------------+--------------------------+
  |  Gazebo Scene    |  Known Map       |                          |
  |  (chase camera)  |  (click to nav)  |       SLAM Map           |
  |                  |  [DOC] button    |   (occupancy + lidar)    |
  +------------------+------------------+                          |
  |  Camera - Down   | Camera - Forward  |                          |
  |                  |                  |                          |
  +------------------+------------------+--------------------------+

Controls:
  Click on Known Map    -> navigate drone to that point
  Click [DOC] button    -> return to dock station (RTH)
  F                     -> toggle fullscreen
  ESC / Q               -> quit
"""
from __future__ import annotations

import argparse
import signal
import subprocess
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import Image
from std_msgs.msg import Empty

# ---------------------------------------------------------------------------
# Known-map coordinate conversion (must match known_map_view.py)
# ---------------------------------------------------------------------------
MAP_RANGE = 7.5          # metres from centre
KM_PX_PER_M = 40
MAP_IMG_SIZE = int(2 * MAP_RANGE * KM_PX_PER_M)  # 600 px

# ---------------------------------------------------------------------------
# Layout dimensions
# ---------------------------------------------------------------------------
# Left panel: 2x2 grid of 4 cells.  Right panel: SLAM map (same total height).
# Separator gap between left and right panels.
CELL_W = 480             # each small cell width
CELL_H = 360             # each small cell height
GAP = 4                  # separator width (px)

LEFT_W = CELL_W * 2      # 960
LEFT_H = CELL_H * 2      # 720
SLAM_W = LEFT_H          # square, same height as left panel = 720
TOTAL_W = LEFT_W + GAP + SLAM_W   # 960 + 4 + 720 = 1684
TOTAL_H = LEFT_H                   # 720

# ---------------------------------------------------------------------------
# Topics
# ---------------------------------------------------------------------------
TOPICS: dict[str, str] = {
    "chase": "/drone/camera/chase/image_raw",
    "map":   "/drone/known_map_view",
    "down":  "/drone/camera/down/image_raw",
    "forward": "/drone/camera/forward/image_raw",
    "slam":  "/drone/slam_map_view",
}

LABELS: dict[str, str] = {
    "chase": "Gazebo Scene",
    "map":   "Known Map",
    "down":  "Camera - Down",
    "forward": "Camera - Forward",
    "slam":  "",                   # slam_map_view.py draws its own label
}

# Left 2x2 layout: (key, row, col)
LEFT_CELLS = [
    ("chase", 0, 0),
    ("map",   0, 1),
    ("down",  1, 0),
    ("forward", 1, 1),
]

# ---------------------------------------------------------------------------
# Colours (BGR)
# ---------------------------------------------------------------------------
C_BG    = (18, 18, 22)
C_LABEL = (200, 200, 200)
C_SEP   = (50, 50, 50)
C_HINT  = (100, 100, 100)
C_CLICK = (0, 220, 255)

# DOC button rectangle (relative to Known Map cell, bottom-left corner)
DOC_BTN_W = 60
DOC_BTN_H = 28
DOC_BTN_MARGIN = 10
# Will be placed in bottom-left of Known Map cell
DOC_BTN_REL_X = DOC_BTN_MARGIN
DOC_BTN_REL_Y = CELL_H - DOC_BTN_MARGIN - DOC_BTN_H


class PresentationViewer(Node):
    """ROS 2 node — 5-panel presentation viewer."""

    def __init__(self, use_sim_time: bool = True) -> None:
        super().__init__("presentation_viewer",
                         parameter_overrides=[
                             rclpy.parameter.Parameter(
                                 "use_sim_time",
                                 rclpy.Parameter.Type.BOOL,
                                 use_sim_time,
                             ),
                         ])
        self.bridge = CvBridge()
        self.frames: dict[str, np.ndarray | None] = {k: None for k in TOPICS}

        # Gazebo cameras publish BEST_EFFORT; Python nodes publish RELIABLE.
        # Use separate QoS profiles to match each publisher exactly.
        be_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        rel_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        # Topics published by Python nodes (RELIABLE)
        reliable_keys = {"map", "slam"}
        for key, topic in TOPICS.items():
            qos = rel_qos if key in reliable_keys else be_qos
            self.create_subscription(
                Image, topic,
                lambda msg, k=key: self._image_cb(msg, k),
                qos,
            )

        self.click_pub = self.create_publisher(PointStamped, "/clicked_point", 10)
        self.rth_pub = self.create_publisher(Empty, "/drone/goto/rth", 10)

        self._click_marker: tuple[int, int] | None = None
        self._click_ttl = 0
        self._doc_hover = False

        self.get_logger().info("Presentation viewer started (5-panel mode)")

    # ------------------------------------------------------------------
    def _image_cb(self, msg: Image, key: str) -> None:
        try:
            # .copy() prevents stale data if DDS middleware recycles the buffer
            self.frames[key] = self.bridge.imgmsg_to_cv2(msg, "bgr8").copy()
        except Exception as exc:
            self.get_logger().warn(f"cv_bridge error on {key}: {exc}")

    # ------------------------------------------------------------------
    def compose(self) -> np.ndarray:
        """Build the full composite frame."""
        canvas = np.full((TOTAL_H, TOTAL_W, 3), C_BG, dtype=np.uint8)

        # --- Left panel: 2x2 cells ---
        for key, row, col in LEFT_CELLS:
            x0 = col * CELL_W
            y0 = row * CELL_H
            frame = self.frames[key]
            if frame is not None:
                resized = cv2.resize(frame, (CELL_W, CELL_H))
                canvas[y0:y0 + CELL_H, x0:x0 + CELL_W] = resized

            label = LABELS[key]
            if label:
                cv2.putText(
                    canvas, label, (x0 + 10, y0 + 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.50, C_LABEL, 1, cv2.LINE_AA,
                )

        # DOC button on Known Map (row=0, col=1)
        map_x0 = CELL_W      # Known Map cell origin
        map_y0 = 0
        bx = map_x0 + DOC_BTN_REL_X
        by = map_y0 + DOC_BTN_REL_Y
        btn_color = (60, 200, 60) if not self._doc_hover else (80, 255, 80)
        cv2.rectangle(canvas, (bx, by), (bx + DOC_BTN_W, by + DOC_BTN_H),
                      btn_color, -1)
        cv2.rectangle(canvas, (bx, by), (bx + DOC_BTN_W, by + DOC_BTN_H),
                      (255, 255, 255), 1)
        cv2.putText(canvas, "DOC", (bx + 10, by + 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 2, cv2.LINE_AA)

        # "click to navigate" hint under Known Map label
        cv2.putText(canvas, "[click to navigate]",
                    (map_x0 + 10, map_y0 + 45),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, C_HINT, 1, cv2.LINE_AA)

        # Click marker
        if self._click_marker and self._click_ttl > 0:
            mx, my = self._click_marker
            cv2.circle(canvas, (mx, my), 8, C_CLICK, 2, cv2.LINE_AA)
            cv2.circle(canvas, (mx, my), 2, C_CLICK, -1, cv2.LINE_AA)
            self._click_ttl -= 1

        # Left cell separators
        cv2.line(canvas, (CELL_W, 0), (CELL_W, LEFT_H), C_SEP, 1)
        cv2.line(canvas, (0, CELL_H), (LEFT_W, CELL_H), C_SEP, 1)

        # --- Vertical separator between left and SLAM ---
        sep_x = LEFT_W
        cv2.rectangle(canvas, (sep_x, 0), (sep_x + GAP, TOTAL_H), C_SEP, -1)

        # --- Right panel: SLAM map ---
        slam_x0 = LEFT_W + GAP
        slam_frame = self.frames["slam"]
        if slam_frame is not None:
            resized = cv2.resize(slam_frame, (SLAM_W, LEFT_H))
            canvas[0:LEFT_H, slam_x0:slam_x0 + SLAM_W] = resized

        # Bottom hint
        cv2.putText(
            canvas, "F=Fullscreen  ESC=Quit",
            (TOTAL_W - 220, TOTAL_H - 8),
            cv2.FONT_HERSHEY_SIMPLEX, 0.35, C_HINT, 1, cv2.LINE_AA,
        )

        return canvas

    # ------------------------------------------------------------------
    def handle_click(
        self,
        event: int, x: int, y: int,
        flags: int, param: object,
    ) -> None:
        # Update DOC button hover state (for highlight)
        map_x0 = CELL_W
        bx = map_x0 + DOC_BTN_REL_X
        by = DOC_BTN_REL_Y
        self._doc_hover = (bx <= x <= bx + DOC_BTN_W and by <= y <= by + DOC_BTN_H)

        if event != cv2.EVENT_LBUTTONDOWN:
            return

        # --- DOC button click ---
        if self._doc_hover:
            self.send_rth()
            return

        # --- Known Map click (top-right cell in left panel) ---
        if CELL_W <= x < LEFT_W and y < CELL_H:
            local_x = x - CELL_W
            local_y = y

            map_px = local_x * MAP_IMG_SIZE / CELL_W
            map_py = local_y * MAP_IMG_SIZE / CELL_H

            world_x = map_px / KM_PX_PER_M - MAP_RANGE
            world_y = MAP_RANGE - map_py / KM_PX_PER_M

            msg = PointStamped()
            msg.header.frame_id = "map"
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.point.x = world_x
            msg.point.y = world_y
            msg.point.z = 0.0
            self.click_pub.publish(msg)

            self._click_marker = (x, y)
            self._click_ttl = 30

            self.get_logger().info(
                f"Navigate to ({world_x:+.2f}, {world_y:+.2f})"
            )

    # ------------------------------------------------------------------
    def send_rth(self) -> None:
        self.rth_pub.publish(Empty())
        self.get_logger().info("RTH (DOC) command sent")


# ======================================================================
def main() -> None:
    import os

    parser = argparse.ArgumentParser(description="Drone presentation viewer")
    parser.add_argument(
        "--use-sim-time", action="store_true", default=False,
        help="Use simulation clock",
    )
    parser.add_argument(
        "--no-fullscreen", action="store_true", default=False,
        help="Start in windowed mode (default: fullscreen)",
    )
    parser.add_argument(
        "--record", metavar="PATH", nargs="?", const="",
        help="Record viewer to MP4 (default: recordings/explore_TIMESTAMP.mp4)",
    )
    args = parser.parse_args()

    rclpy.init()
    node = PresentationViewer(use_sim_time=args.use_sim_time)

    executor = SingleThreadedExecutor()
    executor.add_node(node)

    win_name = "Drone Presentation"
    cv2.namedWindow(win_name, cv2.WINDOW_NORMAL)
    if not args.no_fullscreen:
        cv2.setWindowProperty(
            win_name, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN,
        )
    cv2.setMouseCallback(win_name, node.handle_click)

    fullscreen = not args.no_fullscreen
    shutdown = False

    # Video recording setup — pipe raw BGR frames to ffmpeg → H.264 MP4
    ffmpeg_proc: subprocess.Popen | None = None
    rec_path = ""
    if args.record is not None:
        rec_path = args.record
        if not rec_path:
            ts = time.strftime("%Y%m%d_%H%M%S")
            rec_dir = os.path.join(
                os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                "recordings",
            )
            os.makedirs(rec_dir, exist_ok=True)
            rec_path = os.path.join(rec_dir, f"explore_{ts}.mp4")
        ffmpeg_proc = subprocess.Popen(
            [
                "ffmpeg", "-y",
                "-f", "rawvideo", "-vcodec", "rawvideo",
                "-pix_fmt", "bgr24", "-s", f"{TOTAL_W}x{TOTAL_H}", "-r", "30",
                "-i", "-",
                "-c:v", "libx264", "-preset", "fast", "-crf", "23",
                "-pix_fmt", "yuv420p",
                rec_path,
            ],
            stdin=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
        )
        print(f"[recorder] Writing to {rec_path}", flush=True)

    def _sig_handler(sig: int, frame: object) -> None:
        nonlocal shutdown
        shutdown = True

    signal.signal(signal.SIGINT, _sig_handler)
    signal.signal(signal.SIGTERM, _sig_handler)

    try:
        while not shutdown:
            # Process all pending ROS callbacks (20ms budget)
            deadline = time.monotonic() + 0.020
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.001)

            frame = node.compose()
            cv2.imshow(win_name, frame)
            if ffmpeg_proc is not None and ffmpeg_proc.stdin:
                try:
                    ffmpeg_proc.stdin.write(frame.tobytes())
                except BrokenPipeError:
                    ffmpeg_proc = None

            key = cv2.waitKey(10) & 0xFF
            if key == 27 or key == ord("q"):
                break
            elif key == ord("f") or key == ord("F"):
                fullscreen = not fullscreen
                cv2.setWindowProperty(
                    win_name, cv2.WND_PROP_FULLSCREEN,
                    cv2.WINDOW_FULLSCREEN if fullscreen else cv2.WINDOW_NORMAL,
                )
    finally:
        if ffmpeg_proc is not None:
            if ffmpeg_proc.stdin:
                ffmpeg_proc.stdin.close()
            ffmpeg_proc.wait()
            print(f"[recorder] Saved: {rec_path}", flush=True)
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
