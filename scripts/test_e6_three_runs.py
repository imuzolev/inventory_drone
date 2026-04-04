#!/usr/bin/env python3
"""
test_e6_three_runs.py — E.6 Three Full Mission Runs Monitor

Monitors ONE mission run for completion by watching:
  /drone/mission/state  → waits for "MISSION_COMPLETE" (or "MISSION_FAILED")
  KPI output dir        → verifies a new CSV was written after completion

Invoked by run_e6_three_runs_test.sh once per run (3× total).

Usage:
  python3 scripts/test_e6_three_runs.py --run-number 1 --kpi-dir /tmp/e6_kpi --timeout 600

Exit:
  0  = MISSION_COMPLETE + KPI CSV written
  1  = MISSION_FAILED or timeout or no CSV written
"""

import argparse
import os
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

MISSION_STATE_TOPIC = "/drone/mission/state"
POLL_INTERVAL_SEC   = 5.0


class MissionRunMonitor(Node):
    def __init__(self, run_number: int, kpi_dir: str) -> None:
        super().__init__(f"e6_run_monitor_{run_number}")
        self.run_number  = run_number
        self.kpi_dir     = kpi_dir
        self.mission_state = "UNKNOWN"
        self.mission_done  = False
        self.mission_ok    = False

        self.create_subscription(String, MISSION_STATE_TOPIC, self._on_mission_state, 10)
        self.get_logger().info(
            f"[E6 Run {run_number}] Monitor started — watching {MISSION_STATE_TOPIC}")

    def _on_mission_state(self, msg: String) -> None:
        state = msg.data
        if state != self.mission_state:
            self.get_logger().info(f"[E6 Run {self.run_number}] mission/state → {state}")
            self.mission_state = state

        if state == "MISSION_COMPLETE":
            self.mission_done = True
            self.mission_ok   = True
        elif state == "MISSION_FAILED":
            self.mission_done = True
            self.mission_ok   = False

    def _count_csv_files(self) -> int:
        """Count CSV files in kpi_dir (mission-level files)."""
        try:
            files = [f for f in os.listdir(self.kpi_dir) if f.endswith(".csv")]
            return len(files)
        except FileNotFoundError:
            return 0


def main() -> None:
    parser = argparse.ArgumentParser(description="E.6 single mission run monitor")
    parser.add_argument("--run-number",  type=int, default=1, help="Run index (1-3)")
    parser.add_argument("--kpi-dir",     type=str, default="/tmp/e6_kpi",
                        help="Directory where kpi_recorder writes CSV files")
    parser.add_argument("--timeout",     type=float, default=600.0,
                        help="Max wait in seconds for mission completion")
    args = parser.parse_args()

    rclpy.init()
    node = MissionRunMonitor(run_number=args.run_number, kpi_dir=args.kpi_dir)

    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    # Record CSV count before run completes
    csv_before = node._count_csv_files()
    node.get_logger().info(f"[E6 Run {args.run_number}] CSV files before: {csv_before}")

    # Wait for mission completion or timeout
    t0 = time.time()
    last_log = t0
    while time.time() - t0 < args.timeout:
        if node.mission_done:
            break
        now = time.time()
        if now - last_log >= POLL_INTERVAL_SEC:
            elapsed = now - t0
            node.get_logger().info(
                f"[E6 Run {args.run_number}] Waiting... {elapsed:.0f}s / {args.timeout:.0f}s"
                f" | state={node.mission_state}")
            last_log = now
        time.sleep(0.5)

    elapsed_total = time.time() - t0

    if not node.mission_done:
        node.get_logger().error(
            f"[E6 Run {args.run_number}] TIMEOUT after {elapsed_total:.0f}s"
            f" — mission_state={node.mission_state}")
        executor.shutdown()
        rclpy.shutdown()
        sys.exit(1)

    # Check KPI CSV was written
    time.sleep(3.0)  # give kpi_recorder time to flush CSV
    csv_after = node._count_csv_files()
    new_csvs  = csv_after - csv_before

    node.get_logger().info(
        f"[E6 Run {args.run_number}] Completed in {elapsed_total:.1f}s"
        f" | state={node.mission_state}"
        f" | new KPI CSVs: {new_csvs}")

    # List new CSV files
    try:
        for f in sorted(os.listdir(args.kpi_dir)):
            if f.endswith(".csv"):
                fpath = os.path.join(args.kpi_dir, f)
                size  = os.path.getsize(fpath)
                node.get_logger().info(f"  {f}  ({size} bytes)")
    except FileNotFoundError:
        pass

    passed = node.mission_ok and new_csvs >= 1

    if passed:
        node.get_logger().info(
            f"[E6 Run {args.run_number}] PASS:"
            f" mission={node.mission_state}, KPI CSVs={new_csvs}")
    else:
        node.get_logger().error(
            f"[E6 Run {args.run_number}] FAIL:"
            f" mission_ok={node.mission_ok} ({node.mission_state}), KPI CSVs={new_csvs}")

    executor.shutdown()
    rclpy.shutdown()
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
