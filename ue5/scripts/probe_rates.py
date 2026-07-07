#!/usr/bin/env python3
"""Замер частот сенсорных топиков UE5-стека (gate S3, финальный пункт).

rclpy вместо `ros2 topic hz`: CLI-daemon виснет на WSL2 (XML-RPC timeout).
Меряет /drone/perception/lidar/raw/points + обе камеры за окно --window сек.

Запуск (WSL, env как у стека): python3 ue5/scripts/probe_rates.py [--window 12]
Выход: 0 если все три топика ≥ --min-hz (default 9.0), иначе 1.
"""
from __future__ import annotations

import argparse
import sys
import time

import rclpy
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import Image, PointCloud2

BE_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=5,
)
# Всё сенсорное у адаптера — BEST_EFFORT (sensor QoS), включая лидар:
# RELIABLE-подписка на BE-издателя несовместима (0 сообщений + QoS warning).
TOPICS = [
    ("/drone/perception/lidar/raw/points", PointCloud2, BE_QOS),
    ("/drone/camera/forward/image_raw", Image, BE_QOS),
    ("/drone/camera/down/image_raw", Image, BE_QOS),
]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--window", type=float, default=12.0)
    ap.add_argument("--min-hz", type=float, default=9.0)
    args = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node("probe_rates")
    counts = {name: 0 for name, _, _ in TOPICS}

    def make_cb(name: str):
        def _cb(_msg) -> None:
            counts[name] += 1
        return _cb

    for name, msg_type, qos in TOPICS:
        node.create_subscription(msg_type, name, make_cb(name), qos)

    # discovery warmup, счёт с нуля после
    t_end = time.time() + 5.0
    while time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.2)
    for k in counts:
        counts[k] = 0

    t0 = time.time()
    while time.time() - t0 < args.window:
        rclpy.spin_once(node, timeout_sec=0.2)
    elapsed = time.time() - t0

    ok = True
    for name, _, _ in TOPICS:
        hz = counts[name] / elapsed
        status = "OK" if hz >= args.min_hz else "FAIL"
        if hz < args.min_hz:
            ok = False
        print(f"  {name}: {hz:.2f} Hz ({counts[name]} msgs / {elapsed:.1f}s) {status}")

    node.destroy_node()
    rclpy.try_shutdown()
    print("PROBE", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
