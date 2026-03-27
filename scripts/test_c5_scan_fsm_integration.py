#!/usr/bin/env python3
# Copyright 2024 Drone New Method Project
# SPDX-License-Identifier: Apache-2.0

"""C.5 — scan_policy_fsm integration test (mock rack_follower I/O, real FSM node).

Spawns ``ros2 run barcode_scanner scan_policy_fsm.py`` with ``c5_scan_fsm_test_params.yaml``,
publishes the same topics as rack_follower (status, wall_distance, cmd_vel) plus synthetic
barcode detections, and checks that ``/drone/perception/barcode/status`` visits:

  APPROACH → SCANNING → HOVER_SCAN → … → DONE

Pass criteria: ordered state list contains APPROACH, SCANNING, HOVER_SCAN, and DONE.

Requires: workspace sourced (``install/setup.bash``), ROS 2 Humble. Linux/WSL only.

Usage:
  python3 scripts/test_c5_scan_fsm_integration.py
"""

from __future__ import annotations

import json
import os
import signal
import subprocess
import sys
import time
from typing import List

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import Float32, String

# ── tunables ─────────────────────────────────────────────────────────────────
TEST_TIMEOUT_SEC = 45.0
CMD_VX = 0.35
STATUS_HZ = 20.0
CMD_HZ = 40.0


class C5MockRack(Node):
    """Mimics rack_follower publishers so FSM can leave APPROACH and integrate distance."""

    def __init__(self) -> None:
        super().__init__("c5_mock_rack_follower")

        sensor_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )
        cmd_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )

        self._pub_status = self.create_publisher(
            String, "/drone/control/rack_follower/status", cmd_qos
        )
        self._pub_wall = self.create_publisher(
            Float32, "/drone/control/rack_follower/wall_distance", cmd_qos
        )
        self._pub_cmd = self.create_publisher(
            Twist, "/drone/control/rack_follower/cmd_vel", cmd_qos
        )
        # RELIABLE — must match scan_policy_fsm + barcode_scanner_node
        self._pub_det = self.create_publisher(
            String, "/drone/perception/barcode/detections", cmd_qos
        )

        self._t0 = time.monotonic()
        self._status_timer = self.create_timer(1.0 / STATUS_HZ, self._tick_status_cmd)
        self._det_timer = self.create_timer(1.0 / 15.0, self._tick_detections)
        self._phase_ok = False

    def _elapsed(self) -> float:
        return time.monotonic() - self._t0

    def _tick_status_cmd(self) -> None:
        elapsed = self._elapsed()
        st = String()
        # Brief non-OK so FSM sets rack_stable_since on transition to OK
        if elapsed < 0.15:
            st.data = "FAILED"
        else:
            st.data = "OK"
            self._phase_ok = True
        self._pub_status.publish(st)

        w = Float32()
        w.data = 0.82
        self._pub_wall.publish(w)

        tw = Twist()
        if self._phase_ok:
            tw.linear.x = CMD_VX
        self._pub_cmd.publish(tw)

    def _tick_detections(self) -> None:
        if self._elapsed() < 0.9:
            return
        # Low confidence + empty payload → HOVER_SCAN path; later frames optional
        low = {
            "barcode_value": "",
            "confidence": 0.15,
            "frame_id": "mock",
        }
        m = String()
        m.data = json.dumps(low)
        self._pub_det.publish(m)


class C5StatusLogger(Node):
    def __init__(self, sequence: List[str]) -> None:
        super().__init__("c5_status_logger")
        self._seq = sequence
        self._last: str | None = None
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.create_subscription(
            String,
            "/drone/perception/barcode/status",
            self._on_status,
            qos,
        )

    def _on_status(self, msg: String) -> None:
        if self._last != msg.data:
            self._last = msg.data
            self._seq.append(msg.data)
            self.get_logger().info(f"FSM state → {msg.data}")


def main() -> int:
    rclpy.init(args=None, signal_handler_options=rclpy.SignalHandlerOptions.NO)

    pkg = get_package_share_directory("barcode_scanner")
    params = os.path.join(pkg, "config", "c5_scan_fsm_test_params.yaml")
    if not os.path.isfile(params):
        print(f"ERROR: missing params file: {params}", file=sys.stderr)
        return 2

    env = os.environ.copy()
    fsm_cmd = [
        "ros2",
        "run",
        "barcode_scanner",
        "scan_policy_fsm.py",
        "--ros-args",
        "--params-file",
        params,
    ]
    proc = subprocess.Popen(
        fsm_cmd,
        env=env,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
        preexec_fn=os.setsid if hasattr(os, "setsid") else None,
    )

    sequence: List[str] = []
    mock = C5MockRack()
    logger = C5StatusLogger(sequence)

    try:
        time.sleep(1.5)
        end = time.monotonic() + TEST_TIMEOUT_SEC
        while time.monotonic() < end:
            if proc.poll() is not None:
                err = proc.stderr.read().decode(errors="replace") if proc.stderr else ""
                print(f"FAIL — scan_policy_fsm exited early code={proc.returncode}\n{err}", file=sys.stderr)
                return 1
            rclpy.spin_once(mock, timeout_sec=0.05)
            rclpy.spin_once(logger, timeout_sec=0.05)
            if sequence and sequence[-1] == "DONE":
                break
        else:
            print(
                f"FAIL — timeout {TEST_TIMEOUT_SEC}s; states={sequence}",
                file=sys.stderr,
            )
            return 1

        need = ("APPROACH", "SCANNING", "HOVER_SCAN", "DONE")
        ok = all(n in sequence for n in need)
        if not ok:
            print(f"FAIL — expected states {need}; got sequence={sequence}", file=sys.stderr)
            return 1

        print(f"PASS — FSM state sequence (unique transitions): {sequence}")
        return 0
    finally:
        if proc.poll() is None:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            except (ProcessLookupError, PermissionError, AttributeError):
                proc.terminate()
            proc.wait(timeout=5.0)
        mock.destroy_node()
        logger.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
