#!/usr/bin/env python3
"""Save one frame from /drone/camera/image_raw to disk (debug Gazebo + QR visibility).

Usage (WSL, sim running, after source ROS + install)::

  python3 scripts/save_drone_camera_frame.py -o /tmp/c6_cam.png

Requires: cv_bridge, sensor_msgs, rclpy.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import Image


class OneShotSaver(Node):
    def __init__(self, *, topic: str, out_path: Path, use_sim_time: bool) -> None:
        overrides = (
            [Parameter("use_sim_time", value=True)] if use_sim_time else []
        )
        super().__init__(
            "save_drone_camera_frame",
            parameter_overrides=overrides,
        )
        self._bridge = CvBridge()
        self._out = out_path
        self._done = False
        qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.create_subscription(Image, topic, self._cb, qos)

    def _cb(self, msg: Image) -> None:
        if self._done:
            return
        try:
            cv_img = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().error(f"cv_bridge: {exc}")
            rclpy.shutdown()
            return
        self._out.parent.mkdir(parents=True, exist_ok=True)
        import cv2

        cv2.imwrite(str(self._out), cv_img)
        mean = float(cv_img.reshape(-1, 3).mean())
        self.get_logger().info(
            f"Saved {self._out} shape={cv_img.shape} mean_bgr={mean:.1f}"
        )
        self._done = True
        rclpy.shutdown()


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument(
        "--topic",
        default="/drone/camera/image_raw",
        help="Image topic",
    )
    p.add_argument(
        "-o",
        "--output",
        type=Path,
        default=Path("/tmp/c6_cam.png"),
        help="Output PNG path",
    )
    p.add_argument(
        "--use-sim-time",
        action="store_true",
        help="Set use_sim_time (Gazebo)",
    )
    args = p.parse_args()
    rclpy.init()
    node = OneShotSaver(
        topic=args.topic, out_path=args.output, use_sim_time=args.use_sim_time
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
