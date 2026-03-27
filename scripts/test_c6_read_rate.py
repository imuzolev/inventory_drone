#!/usr/bin/env python3
# Copyright 2026 Drone New Method Project
# SPDX-License-Identifier: Apache-2.0

"""C.6 — measure unique left-rack QR reads during one aisle pass (Phase 0 read-rate).

Subscribes to ``/drone/perception/barcode/detections`` (JSON String, same as C.4/C.5).
Builds the expected set of 24 payloads from ``scripts/generate_barcodes.py`` format:

  "God is good! | barcode_L_XX_Y"  for XX in 01..12, Y in 1..2

Acceptance (tasks.md C.6): **≥10** unique left codes in one run.

Exit codes: 0 if unique_left_count >= min_reads (default 10), else 1.

Optional: wait until ``/drone/perception/barcode/status`` publishes ``DONE`` (FSM finished).
If ``--timeout SEC`` is also set, stop when **either** DONE **or** timeout is reached (recommended for
``run_c6_loop2_barcode_full.sh`` so the process cannot hang if FSM never reaches DONE).

Usage (WSL, after ``source /opt/ros/humble/setup.bash && source install/setup.bash``)::

  python3 scripts/test_c6_read_rate.py --wait-done

  python3 scripts/test_c6_read_rate.py --timeout 600

Requires: ROS 2 Humble, rclpy.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from typing import Set

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import String


def expected_left_payloads() -> Set[str]:
    return {
        f"God is good! | barcode_L_{s:02d}_{lvl}"
        for s in range(1, 13)
        for lvl in (1, 2)
    }


class C6ReadRateListener(Node):
    def __init__(
        self,
        *,
        wait_done: bool,
        timeout_sec: float | None,
        min_reads: int,
        use_sim_time: bool = False,
    ) -> None:
        overrides = []
        if use_sim_time:
            overrides.append(Parameter("use_sim_time", value=True))
        super().__init__(
            "c6_read_rate_listener",
            parameter_overrides=overrides,
        )
        self._expected = expected_left_payloads()
        self._seen: Set[str] = set()
        self._wait_done = wait_done
        self._timeout_sec = timeout_sec
        self._min_reads = min_reads
        self._done = False
        self._start = self.get_clock().now()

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

        self.create_subscription(
            String,
            "/drone/perception/barcode/detections",
            self._on_det,
            cmd_qos,
        )
        if self._wait_done:
            self.create_subscription(
                String,
                "/drone/perception/barcode/status",
                self._on_status,
                status_qos,
            )

    def should_stop(self) -> bool:
        if self._done:
            return True
        if self._timeout_sec is not None and self._elapsed() >= self._timeout_sec:
            return True
        return False

    def _on_det(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            return
        val = data.get("barcode_value", "")
        if not val or not isinstance(val, str):
            return
        if val in self._expected:
            self._seen.add(val)

    def _on_status(self, msg: String) -> None:
        if msg.data.strip() == "DONE":
            self._done = True
            self.get_logger().info("FSM status DONE — stopping listener.")

    def _elapsed(self) -> float:
        dt = self.get_clock().now() - self._start
        return dt.nanoseconds / 1e9

    def summary(self) -> tuple[int, int, float]:
        n = len(self._seen)
        total = len(self._expected)
        rate = n / total if total else 0.0
        return n, total, rate

    def exit_code(self) -> int:
        n, _, _ = self.summary()
        return 0 if n >= self._min_reads else 1


def main() -> None:
    p = argparse.ArgumentParser(description="C.6 left-rack barcode read-rate counter")
    p.add_argument(
        "--wait-done",
        action="store_true",
        help="Exit when /drone/perception/barcode/status == DONE (else use --timeout)",
    )
    p.add_argument(
        "--timeout",
        type=float,
        default=None,
        metavar="SEC",
        help="Max seconds (use if not --wait-done); default: no limit (Ctrl+C)",
    )
    p.add_argument(
        "--min-reads",
        type=int,
        default=10,
        metavar="N",
        help="Pass threshold: unique left codes >= N (default 10 per tasks.md C.6)",
    )
    p.add_argument(
        "--print-expected",
        action="store_true",
        help="Print 24 expected left payloads and exit (no ROS)",
    )
    p.add_argument(
        "--use-sim-time",
        action="store_true",
        help="Set use_sim_time=true (Gazebo + /clock; required with run_c6_gazebo_full.sh)",
    )
    args = p.parse_args()

    if args.print_expected:
        for s in sorted(expected_left_payloads()):
            print(s)
        print(f"count={len(expected_left_payloads())}", file=sys.stderr)
        sys.exit(0)

    if not args.wait_done and args.timeout is None:
        print(
            "Hint: use --wait-done (recommended with scan_policy_fsm) or --timeout SEC",
            file=sys.stderr,
        )

    rclpy.init()
    node = C6ReadRateListener(
        wait_done=args.wait_done,
        timeout_sec=args.timeout,
        min_reads=args.min_reads,
        use_sim_time=args.use_sim_time,
    )
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.should_stop():
                break
    except KeyboardInterrupt:
        pass
    finally:
        n, total, rate = node.summary()
        missing = sorted(node._expected - node._seen)
        print("--- C.6 read-rate (left rack) ---")
        print(f"unique_reads: {n} / {total}")
        print(f"read_rate:    {rate:.3f}")
        if missing:
            print(f"missing ({len(missing)}): {missing[:8]}{'...' if len(missing) > 8 else ''}")
        code = node.exit_code()
        print(f"pass (>={args.min_reads}): {'YES' if code == 0 else 'NO'}")
        try:
            node.destroy_node()
        finally:
            try:
                rclpy.shutdown()
            except Exception:
                pass
            sys.stdout.flush()
            sys.stderr.flush()
            os._exit(code)


if __name__ == "__main__":
    main()
