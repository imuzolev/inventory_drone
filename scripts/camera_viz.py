#!/usr/bin/env python3
"""Live camera viewer for the drone's onboard cameras.

Shows a single OpenCV window "Drone Cameras" with two side-by-side panels:
  - left panel : /drone/camera/down/image_raw    (downward-facing, ArUco dock)
  - right panel: /drone/camera/forward/image_raw (forward-facing, flight direction)

Panels auto-resize to a common height so streams of different resolutions
still line up. Missing streams are replaced by a black placeholder with a
"no signal" label, so the window appears even if only one camera publishes.

Press 'q' or ESC (with the window focused) to exit.

Usage:
    python3 scripts/camera_viz.py
"""
from __future__ import annotations

import signal
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


PANEL_H = 360  # common display height per panel (px)


class CameraVizNode(Node):
    def __init__(self) -> None:
        super().__init__(
            "camera_viz",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
            automatically_declare_parameters_from_overrides=True,
        )
        self._bridge = CvBridge()
        self._lock = threading.Lock()
        self._down: np.ndarray | None = None
        self._forward: np.ndarray | None = None
        self._t_down: float = 0.0
        self._t_forward: float = 0.0

        qos = QoSProfile(
            depth=2,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.create_subscription(
            Image, "/drone/camera/down/image_raw", self._on_down, qos)
        self.create_subscription(
            Image, "/drone/camera/forward/image_raw", self._on_forward, qos)
        self.get_logger().info(
            "camera_viz started: down=/drone/camera/down/image_raw "
            "forward=/drone/camera/forward/image_raw"
        )

    def _decode(self, msg: Image) -> np.ndarray | None:
        try:
            return self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f"cv_bridge decode failed: {e}")
            return None

    def _on_down(self, msg: Image) -> None:
        img = self._decode(msg)
        if img is None:
            return
        with self._lock:
            self._down = img
            self._t_down = time.monotonic()

    def _on_forward(self, msg: Image) -> None:
        img = self._decode(msg)
        if img is None:
            return
        with self._lock:
            self._forward = img
            self._t_forward = time.monotonic()

    def snapshot(self) -> tuple[np.ndarray | None, np.ndarray | None, float, float]:
        with self._lock:
            return (
                None if self._down is None else self._down.copy(),
                None if self._forward is None else self._forward.copy(),
                self._t_down,
                self._t_forward,
            )


def _resize_keep_aspect(img: np.ndarray, target_h: int) -> np.ndarray:
    h, w = img.shape[:2]
    if h == target_h:
        return img
    scale = target_h / float(h)
    new_w = max(1, int(round(w * scale)))
    return cv2.resize(img, (new_w, target_h), interpolation=cv2.INTER_AREA)


def _placeholder(label: str, h: int = PANEL_H, w: int = 480) -> np.ndarray:
    img = np.zeros((h, w, 3), dtype=np.uint8)
    cv2.putText(img, label, (20, h // 2), cv2.FONT_HERSHEY_SIMPLEX,
                0.8, (80, 80, 80), 2, cv2.LINE_AA)
    return img


def _annotate(img: np.ndarray, title: str, age_s: float | None) -> np.ndarray:
    out = img.copy()
    cv2.rectangle(out, (0, 0), (out.shape[1], 28), (0, 0, 0), -1)
    tag = title if age_s is None else f"{title}  [{age_s*1000:.0f} ms ago]"
    cv2.putText(out, tag, (8, 20), cv2.FONT_HERSHEY_SIMPLEX,
                0.6, (0, 255, 0) if (age_s is not None and age_s < 1.0) else (0, 180, 255),
                1, cv2.LINE_AA)
    return out


def main() -> int:
    rclpy.init()
    node = CameraVizNode()

    stop = threading.Event()

    def _sigint(_sig, _frm):  # noqa: ANN001
        stop.set()

    signal.signal(signal.SIGINT, _sigint)

    # Spin ROS in a background thread so the main thread owns the GUI.
    spin_thread = threading.Thread(
        target=lambda: rclpy.spin(node), daemon=True)
    spin_thread.start()

    win = "Drone Cameras"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, 1280, PANEL_H)

    try:
        while not stop.is_set():
            down, forward, td, tf = node.snapshot()
            now = time.monotonic()
            age_d = (now - td) if td > 0.0 else None
            age_f = (now - tf) if tf > 0.0 else None

            left = (
                _resize_keep_aspect(down, PANEL_H)
                if down is not None else _placeholder("no signal: down")
            )
            right = (
                _resize_keep_aspect(forward, PANEL_H)
                if forward is not None else _placeholder("no signal: forward")
            )
            left = _annotate(left, "DOWN (/drone/camera/down)", age_d)
            right = _annotate(right, "FORWARD (/drone/camera/forward)", age_f)

            canvas = np.hstack([left, right])
            cv2.imshow(win, canvas)

            key = cv2.waitKey(33) & 0xFF
            if key in (ord("q"), 27):
                break
            # NOTE: cv2.getWindowProperty(WND_PROP_VISIBLE) is unreliable under
            # WSLg/GTK3 — it can report 0 (not visible) even while the window
            # is displayed, causing premature exit. We only quit on q/ESC.
    finally:
        cv2.destroyAllWindows()
        rclpy.try_shutdown()
        spin_thread.join(timeout=1.0)
    return 0


if __name__ == "__main__":
    sys.exit(main())
