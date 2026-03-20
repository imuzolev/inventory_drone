#!/usr/bin/env python3
"""B.4 — Watchdog test: verify px4_bridge sends hover (zeros) after cmd_vel timeout.

Test procedure:
  1. Publish non-zero Twist on /cmd_vel_out for CMD_DURATION_SEC → confirms data path works.
  2. Stop publishing (simulate rack_follower kill).
  3. Monitor /fmu/in/trajectory_setpoint for MONITOR_SEC.
  4. PASS if all velocity components become 0.0 within WATCHDOG_GRACE_MS of the last cmd_vel.
  5. FAIL otherwise.

Usage (requires px4_bridge running):
  # Terminal A: ros2 run px4_bridge px4_bridge_node
  # Terminal B: python3 scripts/test_watchdog_b4.py
"""

from __future__ import annotations

import sys
import threading
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from px4_msgs.msg import TrajectorySetpoint
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

# ── tunables ──────────────────────────────────────────────────────────────────
WATCHDOG_MS: int = 200          # px4_bridge watchdog_timeout_ms default
WATCHDOG_GRACE_MS: int = 350    # extra margin for timer jitter / scheduling
CMD_PUB_HZ: float = 10.0        # publish rate during active phase
CMD_DURATION_SEC: float = 3.0   # how long to publish non-zero cmd_vel
SETTLE_AFTER_STOP_SEC: float = 0.8  # wait this long after stop before final verdict
SETPOINT_ZERO_THRESH: float = 1e-4  # treat |v| < threshold as "zero"
# ──────────────────────────────────────────────────────────────────────────────


class WatchdogTester(Node):
    def __init__(self) -> None:
        super().__init__("watchdog_b4_tester")

        cmd_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )
        px4_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )

        self._cmd_pub = self.create_publisher(Twist, "/cmd_vel_out", cmd_qos)
        self._traj_sub = self.create_subscription(
            TrajectorySetpoint,
            "/fmu/in/trajectory_setpoint",
            self._on_setpoint,
            px4_qos,
        )

        self._lock = threading.Lock()
        self._last_setpoint: Optional[TrajectorySetpoint] = None
        self._setpoint_count: int = 0

        self._publishing: bool = False
        self._stop_time: Optional[float] = None

        # Timeline events for report
        self._nonzero_seen: bool = False
        self._zero_seen_at: Optional[float] = None
        self._zero_latency_ms: Optional[float] = None

        self.get_logger().info(
            f"WatchdogTester ready — watchdog={WATCHDOG_MS}ms "
            f"grace={WATCHDOG_GRACE_MS}ms cmd_hz={CMD_PUB_HZ}"
        )

    # ── subscriber ────────────────────────────────────────────────────────────

    def _on_setpoint(self, msg: TrajectorySetpoint) -> None:
        with self._lock:
            self._last_setpoint = msg
            self._setpoint_count += 1

            vx, vy, vz = msg.velocity[0], msg.velocity[1], msg.velocity[2]
            is_zero = (
                abs(vx) < SETPOINT_ZERO_THRESH
                and abs(vy) < SETPOINT_ZERO_THRESH
                and abs(vz) < SETPOINT_ZERO_THRESH
            )

            if self._publishing:
                if not is_zero:
                    self._nonzero_seen = True
                return

            # After publishing stopped
            if is_zero and self._zero_seen_at is None and self._stop_time is not None:
                self._zero_seen_at = time.monotonic()
                self._zero_latency_ms = (self._zero_seen_at - self._stop_time) * 1000.0

    # ── publisher thread ──────────────────────────────────────────────────────

    def _pub_thread(self) -> None:
        msg = Twist()
        msg.linear.x = 0.3   # non-zero forward
        msg.linear.y = 0.05  # non-zero lateral

        period = 1.0 / CMD_PUB_HZ
        end_t = time.monotonic() + CMD_DURATION_SEC

        with self._lock:
            self._publishing = True

        self.get_logger().info(
            f"[PHASE 1] Publishing non-zero cmd_vel for {CMD_DURATION_SEC}s "
            f"@ {CMD_PUB_HZ}Hz  vx={msg.linear.x} vy={msg.linear.y}"
        )

        while time.monotonic() < end_t:
            self._cmd_pub.publish(msg)
            time.sleep(period)

        # Stop publishing — simulate rack_follower kill
        with self._lock:
            self._publishing = False
            self._stop_time = time.monotonic()

        self.get_logger().info(
            "[PHASE 2] Stopped publishing — simulating rack_follower kill. "
            f"Waiting {SETTLE_AFTER_STOP_SEC}s for watchdog to fire…"
        )

    # ── Phase 2 monitoring ────────────────────────────────────────────────────

    def _print_phase2_samples(self) -> None:
        """Print first few setpoints received after stopping to aid debugging."""
        self._phase2_samples: list[tuple[float, float, float]] = []

    def _record_phase2(self, msg: TrajectorySetpoint) -> None:
        if hasattr(self, "_phase2_samples") and len(self._phase2_samples) < 20:
            self._phase2_samples.append(
                (msg.velocity[0], msg.velocity[1], msg.velocity[2])
            )

    # ── main test ─────────────────────────────────────────────────────────────

    def run_test(self) -> bool:
        # Wait for px4_bridge to publish at least one setpoint before test
        self.get_logger().info("Waiting for px4_bridge to come up (first setpoint)…")
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            with self._lock:
                if self._setpoint_count > 0:
                    break
            time.sleep(0.1)
        else:
            self.get_logger().error(
                "FAIL — /fmu/in/trajectory_setpoint not received after 10s. "
                "Is px4_bridge running?"
            )
            return False

        self.get_logger().info(
            f"px4_bridge alive ({self._setpoint_count} setpoints received)"
        )

        # Phase 1: publish non-zero cmd_vel
        t = threading.Thread(target=self._pub_thread, daemon=True)
        t.start()
        t.join()

        # Phase 2: wait for watchdog
        time.sleep(SETTLE_AFTER_STOP_SEC)

        # ── verdict ──────────────────────────────────────────────────────────
        with self._lock:
            nonzero = self._nonzero_seen
            zero_latency = self._zero_latency_ms
            last_sp = self._last_setpoint

        print()
        print("=" * 60)
        print("B.4  WATCHDOG TEST RESULT")
        print("=" * 60)
        print(f"  Non-zero setpoints seen during cmd_vel phase : {nonzero}")

        if last_sp is not None:
            vx, vy, vz = last_sp.velocity[0], last_sp.velocity[1], last_sp.velocity[2]
            print(f"  Last setpoint velocity (vx/vy/vz)           : "
                  f"{vx:.4f} / {vy:.4f} / {vz:.4f}")

        if zero_latency is not None:
            print(f"  Zero velocity detected after stop            : {zero_latency:.0f} ms")
            threshold = WATCHDOG_MS + WATCHDOG_GRACE_MS
            print(f"  Threshold (watchdog + grace)                 : {threshold} ms")
        else:
            print("  Zero velocity detected after stop            : NOT SEEN")

        watchdog_fired = zero_latency is not None

        if nonzero and watchdog_fired and zero_latency <= WATCHDOG_MS + WATCHDOG_GRACE_MS:
            print()
            print("  ✓  PASS — RULE 2 CONFIRMED")
            print("     px4_bridge sent hover setpoint within watchdog timeout")
            print("     after cmd_vel source was killed.")
        else:
            print()
            print("  ✗  FAIL")
            if not nonzero:
                print("     Non-zero setpoints were never observed — "
                      "check cmd_vel path or px4_bridge QoS.")
            elif not watchdog_fired:
                print("     Hover (zero) setpoint was NOT seen after stop — "
                      "watchdog may not be working.")
            else:
                print(f"     Zero appeared after {zero_latency:.0f}ms "
                      f"which exceeds threshold {WATCHDOG_MS + WATCHDOG_GRACE_MS}ms.")
        print("=" * 60)

        return bool(nonzero and watchdog_fired
                    and zero_latency <= WATCHDOG_MS + WATCHDOG_GRACE_MS)


def main() -> None:
    rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)
    node = WatchdogTester()

    spin_thread = threading.Thread(
        target=rclpy.spin, args=(node,), daemon=True
    )
    spin_thread.start()

    passed = node.run_test()

    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
