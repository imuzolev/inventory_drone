#!/usr/bin/env python3
"""Save current /map (OccupancyGrid) snapshot as PGM + YAML (ROS map_server format).

Useful as a Task 8 gate artifact. Avoids depending on nav2 map_saver service,
which has multiple RMW / service-compatibility issues on WSL2 CycloneDDS.
"""
from __future__ import annotations

import argparse
import os
import sys
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


MAP_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


class MapSaver(Node):
    def __init__(self) -> None:
        super().__init__("map_saver")
        self.got_map: OccupancyGrid | None = None
        self.create_subscription(OccupancyGrid, "/map", self._on_map, MAP_QOS)

    def _on_map(self, msg: OccupancyGrid) -> None:
        self.got_map = msg


def save_pgm_yaml(m: OccupancyGrid, out_base: str) -> None:
    w, h = m.info.width, m.info.height
    # PGM uses rows top-to-bottom; OccupancyGrid data is row-major, (0,0) at
    # origin (lower-left). Flip rows so PGM matches standard orientation.
    with open(out_base + ".pgm", "wb") as f:
        f.write(f"P5\n{w} {h}\n255\n".encode())
        for row in range(h - 1, -1, -1):
            start = row * w
            end = start + w
            row_data = m.data[start:end]
            buf = bytearray(w)
            for i, v in enumerate(row_data):
                if v == -1:
                    buf[i] = 205  # unknown — gray
                elif v >= 50:
                    buf[i] = 0    # occupied — black
                else:
                    buf[i] = 254  # free — white
            f.write(bytes(buf))

    with open(out_base + ".yaml", "w") as f:
        f.write(
            f"image: {os.path.basename(out_base)}.pgm\n"
            f"resolution: {m.info.resolution}\n"
            f"origin: [{m.info.origin.position.x}, "
            f"{m.info.origin.position.y}, 0.0]\n"
            "negate: 0\n"
            "occupied_thresh: 0.65\n"
            "free_thresh: 0.196\n"
        )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("out_base", help="output path prefix (no extension)")
    parser.add_argument("--timeout", type=float, default=15.0)
    args = parser.parse_args()

    rclpy.init()
    node = MapSaver()
    deadline = time.time() + args.timeout
    while time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.5)
        if node.got_map is not None:
            break
    if node.got_map is None:
        print(f"ERR: /map not received in {args.timeout:.0f}s", file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(2)

    m = node.got_map
    os.makedirs(os.path.dirname(os.path.abspath(args.out_base)) or ".", exist_ok=True)
    save_pgm_yaml(m, args.out_base)

    occupied = sum(1 for v in m.data if v >= 50)
    free = sum(1 for v in m.data if 0 <= v < 50)
    unknown = sum(1 for v in m.data if v == -1)
    print(
        f"saved {args.out_base}.pgm ({m.info.width}x{m.info.height} @ "
        f"{m.info.resolution:.3f} m), free={free} occupied={occupied} unknown={unknown}"
    )

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
