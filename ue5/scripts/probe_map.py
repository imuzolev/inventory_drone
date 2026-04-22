#!/usr/bin/env python3
"""Check if /map is being published and TF tree is complete.

Gate probe for Task 8 — avoids ros2 CLI daemon issues on WSL2 mirrored networking.
"""
from __future__ import annotations

import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener


MAP_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


class MapProbe(Node):
    def __init__(self) -> None:
        super().__init__("map_probe")
        self.got_map: OccupancyGrid | None = None
        self.create_subscription(OccupancyGrid, "/map", self._on_map, MAP_QOS)
        self.tf_buf = Buffer()
        TransformListener(self.tf_buf, self)

    def _on_map(self, msg: OccupancyGrid) -> None:
        self.got_map = msg


def summarize_map(m: OccupancyGrid) -> str:
    occupied = sum(1 for v in m.data if v > 50)
    free = sum(1 for v in m.data if 0 <= v <= 50)
    unknown = sum(1 for v in m.data if v == -1)
    w, h = m.info.width, m.info.height
    res = m.info.resolution
    ox, oy = m.info.origin.position.x, m.info.origin.position.y
    return (
        f"/map: {w}x{h} @ {res}m  origin=({ox:.2f},{oy:.2f})  "
        f"free={free} occupied={occupied} unknown={unknown}"
    )


def main() -> None:
    rclpy.init()
    node = MapProbe()
    # Spin long enough for CycloneDDS to discover /tf_static publishers on WSL2
    # mirrored networking (RELIABLE+TRANSIENT_LOCAL late-joiner delivery needs
    # a few seconds even after discovery completes).
    t_start = time.time()
    deadline = t_start + 25.0
    while time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.5)
        if node.got_map is not None and (time.time() - t_start) > 8.0:
            break

    # TF lookups
    tf_chain = [("map", "odom"), ("odom", "base_link"), ("base_link", "lidar_link")]
    tf_ok: list[str] = []
    tf_fail: list[str] = []
    for parent, child in tf_chain:
        try:
            node.tf_buf.lookup_transform(parent, child, rclpy.time.Time())
            tf_ok.append(f"{parent}->{child}")
        except Exception as e:
            tf_fail.append(f"{parent}->{child}: {type(e).__name__}")

    if node.got_map is None:
        print("MAP: NOT RECEIVED (timeout 25s)")
    else:
        print(summarize_map(node.got_map))

    print(f"TF ok:  {', '.join(tf_ok) if tf_ok else '(none)'}")
    if tf_fail:
        print(f"TF FAIL: {'; '.join(tf_fail)}")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
