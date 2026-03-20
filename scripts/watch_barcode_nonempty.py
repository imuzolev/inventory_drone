#!/usr/bin/env python3
"""Print /drone/perception/barcode/detections only when barcode_value is non-empty."""

from __future__ import annotations

import json
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


class WatchBarcode(Node):
    def __init__(self) -> None:
        super().__init__("watch_barcode_nonempty")
        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.create_subscription(
            String, "/drone/perception/barcode/detections", self._cb, qos
        )
        self._n_empty = 0

    def _cb(self, msg: String) -> None:
        raw = msg.data.strip()
        if not raw:
            return
        try:
            data = json.loads(raw)
        except json.JSONDecodeError:
            return
        val = data.get("barcode_value", "")
        if isinstance(val, str) and len(val) > 0:
            print(f"[HIT] {raw}", flush=True)
        else:
            self._n_empty += 1
            if self._n_empty % 300 == 1:
                self.get_logger().info(
                    f"... still scanning (empty frames ~{self._n_empty}), point camera at a QR"
                )


def main() -> None:
    rclpy.init()
    node = WatchBarcode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
