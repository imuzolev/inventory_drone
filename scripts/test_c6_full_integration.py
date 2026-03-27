#!/usr/bin/env python3
# Copyright 2026 Drone New Method Project
# SPDX-License-Identifier: Apache-2.0

"""C.6 full integration smoke — без Gazebo: mock публикаций detections + DONE.

Проверяет ту же логику, что ``test_c6_read_rate.py``: ≥10 уникальных L-пейлоадов
и (при --wait-done) остановка по статусу DONE.

Использование (WSL, после source ROS + install)::

  python3 scripts/test_c6_full_integration.py

Код выхода: 0 при успехе, 1 при провале.
"""

from __future__ import annotations

import importlib.util
import json
import os
import sys
from pathlib import Path

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import String

_scripts = Path(__file__).resolve().parent
_spec = importlib.util.spec_from_file_location(
    "c6_read_rate", _scripts / "test_c6_read_rate.py"
)
_mod = importlib.util.module_from_spec(_spec)
assert _spec.loader is not None
_spec.loader.exec_module(_mod)
C6ReadRateListener = _mod.C6ReadRateListener
expected_left_payloads = _mod.expected_left_payloads


class MockC6Publisher(Node):
    """Публикует 11 уникальных L-QR (достаточно для порога 10), затем DONE."""

    def __init__(self) -> None:
        super().__init__("c6_full_mock_publisher")
        cmd_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )
        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        self._pub_det = self.create_publisher(
            String, "/drone/perception/barcode/detections", cmd_qos
        )
        self._pub_status = self.create_publisher(
            String, "/drone/perception/barcode/status", status_qos
        )
        sorted_e = sorted(expected_left_payloads())
        self._payloads = sorted_e[:11]
        self._idx = 0
        self.create_timer(0.04, self._tick)

    def _tick(self) -> None:
        n = len(self._payloads)
        if self._idx < n:
            payload = self._payloads[self._idx]
            msg = String()
            msg.data = json.dumps({"barcode_value": payload, "confidence": 0.85})
            self._pub_det.publish(msg)
            self._idx += 1
            return
        if self._idx == n:
            st = String()
            st.data = "DONE"
            self._pub_status.publish(st)
            self._idx += 1
            self.get_logger().info("Published DONE")


def main() -> None:
    rclpy.init()
    listener = C6ReadRateListener(
        wait_done=True,
        timeout_sec=30.0,
        min_reads=10,
    )
    mock = MockC6Publisher()
    executor = SingleThreadedExecutor()
    executor.add_node(listener)
    executor.add_node(mock)
    code = 1
    try:
        while rclpy.ok() and not listener.should_stop():
            executor.spin_once(timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        n, total, rate = listener.summary()
        code = listener.exit_code()
        print("--- C.6 full integration (mock ROS2) ---")
        print(f"unique_reads: {n} / {total}")
        print(f"read_rate:    {rate:.3f}")
        print(f"pass (>=10): {'YES' if code == 0 else 'NO'}")
        try:
            executor.shutdown()
        except Exception:
            pass
        try:
            mock.destroy_node()
            listener.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(code)


if __name__ == "__main__":
    main()
