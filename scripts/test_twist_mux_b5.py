#!/usr/bin/env python3
"""B.5 — twist_mux priority test: verify safety (pri 100) overrides rack_follower (pri 30).

Test procedure:
  Phase 1 (3 s): rack_follower publishes ONLY  vx=RACK_VX  → /cmd_vel_out shows vx≈RACK_VX
  Phase 2 (3 s): BOTH safety (vx=SAFETY_VX) and rack_follower publish → output shows vx≈SAFETY_VX
  Phase 3 (3 s): safety stops; rack_follower keeps publishing → after 0.5 s timeout,
                 /cmd_vel_out reverts to vx≈RACK_VX

Pass criteria:
  P1: at least one /cmd_vel_out message with linear.x close to RACK_VX
  P2: within 1 s of both publishing, output stabilises at SAFETY_VX (not RACK_VX)
  P3: after safety timeout (0.5 s) + grace, output reverts to RACK_VX

Usage:
  # Terminal A — launch twist_mux:
  #   ros2 launch twist_mux_config twist_mux.launch.py
  #
  # Terminal B — run this test (workspace sourced):
  #   python3 scripts/test_twist_mux_b5.py
  #
  # Or use the shell wrapper:
  #   bash scripts/run_b5_twist_mux_test.sh
"""

from __future__ import annotations

import sys
import threading
import time
from typing import List, Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

# ── tunables ──────────────────────────────────────────────────────────────────
RACK_VX: float = 0.10          # distinctive velocity for rack_follower channel
SAFETY_VX: float = 1.00        # distinctive velocity for safety channel
PUB_HZ: float = 10.0           # publish rate for both channels
PHASE_DURATION_SEC: float = 3.0
MUX_TIMEOUT_SEC: float = 0.5   # twist_mux topic timeout (from yaml)
TIMEOUT_GRACE_SEC: float = 0.3 # extra margin on top of MUX_TIMEOUT_SEC
MATCH_TOLERANCE: float = 0.05  # |measured - expected| < MATCH_TOLERANCE → match
SETTLE_SAMPLES: int = 5        # # consecutive matching samples to declare settled
STARTUP_WAIT_SEC: float = 5.0  # wait for twist_mux to start
# ──────────────────────────────────────────────────────────────────────────────

CMD_QOS = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
)


class TwistMuxTester(Node):
    def __init__(self) -> None:
        super().__init__("twist_mux_b5_tester")

        self._rack_pub = self.create_publisher(
            Twist, "/drone/control/rack_follower/cmd_vel", CMD_QOS
        )
        self._safety_pub = self.create_publisher(
            Twist, "/drone/safety/cmd_vel", CMD_QOS
        )
        self._out_sub = self.create_subscription(
            Twist, "/cmd_vel_out", self._on_cmd_vel_out, CMD_QOS
        )

        self._lock = threading.Lock()
        self._samples: List[float] = []   # linear.x from /cmd_vel_out
        self._msg_count: int = 0

        self.get_logger().info(
            f"TwistMuxTester ready — rack_vx={RACK_VX} safety_vx={SAFETY_VX} "
            f"hz={PUB_HZ} mux_timeout={MUX_TIMEOUT_SEC}s"
        )

    # ── subscriber ────────────────────────────────────────────────────────────

    def _on_cmd_vel_out(self, msg: Twist) -> None:
        with self._lock:
            self._samples.append(msg.linear.x)
            if len(self._samples) > 100:
                self._samples = self._samples[-100:]
            self._msg_count += 1

    def _recent_vx(self, n: int = 10) -> List[float]:
        with self._lock:
            return list(self._samples[-n:])

    def _clear_samples(self) -> None:
        with self._lock:
            self._samples.clear()

    # ── publisher helpers ─────────────────────────────────────────────────────

    def _publish_rack(self) -> None:
        msg = Twist()
        msg.linear.x = RACK_VX
        self._rack_pub.publish(msg)

    def _publish_safety(self) -> None:
        msg = Twist()
        msg.linear.x = SAFETY_VX
        self._safety_pub.publish(msg)

    def _run_publishers(
        self,
        duration: float,
        rack: bool,
        safety: bool,
    ) -> None:
        period = 1.0 / PUB_HZ
        end_t = time.monotonic() + duration
        while time.monotonic() < end_t:
            if rack:
                self._publish_rack()
            if safety:
                self._publish_safety()
            time.sleep(period)

    # ── helpers ───────────────────────────────────────────────────────────────

    def _wait_for_mux(self) -> bool:
        """Block until /cmd_vel_out receives at least one message."""
        self.get_logger().info(
            f"Waiting up to {STARTUP_WAIT_SEC}s for twist_mux on /cmd_vel_out…"
        )
        # Publish something on rack channel so mux has reason to forward
        deadline = time.monotonic() + STARTUP_WAIT_SEC
        period = 1.0 / PUB_HZ
        while time.monotonic() < deadline:
            self._publish_rack()
            time.sleep(period)
            with self._lock:
                if self._msg_count > 0:
                    self.get_logger().info("twist_mux is up — /cmd_vel_out active.")
                    return True
        return False

    def _count_matching(self, samples: List[float], target: float) -> int:
        return sum(1 for v in samples if abs(v - target) < MATCH_TOLERANCE)

    # ── main test ─────────────────────────────────────────────────────────────

    def run_test(self) -> bool:  # noqa: C901
        # ── startup ──────────────────────────────────────────────────────────
        if not self._wait_for_mux():
            self.get_logger().error(
                "FAIL — /cmd_vel_out not active after "
                f"{STARTUP_WAIT_SEC}s. Is twist_mux running?"
            )
            return False

        results: dict[str, bool] = {}

        # ── Phase 1: rack only ────────────────────────────────────────────────
        self.get_logger().info(
            f"[PHASE 1] rack_follower only (vx={RACK_VX}) for {PHASE_DURATION_SEC}s"
        )
        self._clear_samples()
        self._run_publishers(PHASE_DURATION_SEC, rack=True, safety=False)

        samples_p1 = self._recent_vx(20)
        match_rack_p1 = self._count_matching(samples_p1, RACK_VX)
        total_p1 = len(samples_p1)
        pass_p1 = total_p1 >= 3 and match_rack_p1 >= total_p1 // 2
        results["p1"] = pass_p1
        self.get_logger().info(
            f"  Phase 1: {match_rack_p1}/{total_p1} samples match RACK_VX={RACK_VX} "
            f"→ {'PASS' if pass_p1 else 'FAIL'}"
        )

        # ── Phase 2: both publish; safety should win ──────────────────────────
        self.get_logger().info(
            f"[PHASE 2] BOTH publishing (rack vx={RACK_VX}, safety vx={SAFETY_VX}) "
            f"for {PHASE_DURATION_SEC}s — safety should override"
        )
        self._clear_samples()
        # Pre-publish safety for one cycle so mux latches it immediately
        for _ in range(3):
            self._publish_safety()
            time.sleep(1.0 / PUB_HZ)
        self._clear_samples()  # discard transition samples
        self._run_publishers(PHASE_DURATION_SEC, rack=True, safety=True)

        samples_p2 = self._recent_vx(20)
        match_safety_p2 = self._count_matching(samples_p2, SAFETY_VX)
        match_rack_p2 = self._count_matching(samples_p2, RACK_VX)
        total_p2 = len(samples_p2)
        # Pass: majority of samples show safety velocity, not rack
        pass_p2 = total_p2 >= 3 and match_safety_p2 > match_rack_p2
        results["p2"] = pass_p2
        self.get_logger().info(
            f"  Phase 2: safety={match_safety_p2}, rack={match_rack_p2} "
            f"/ {total_p2} samples → {'PASS' if pass_p2 else 'FAIL'}"
        )

        # ── Phase 3: safety stops; rack should resume ─────────────────────────
        self.get_logger().info(
            f"[PHASE 3] safety stops; rack_follower continues (vx={RACK_VX}). "
            f"Waiting {MUX_TIMEOUT_SEC + TIMEOUT_GRACE_SEC:.1f}s for fallback…"
        )
        self._clear_samples()
        # Continue rack publishing; do NOT publish safety
        self._run_publishers(
            MUX_TIMEOUT_SEC + TIMEOUT_GRACE_SEC + 1.0, rack=True, safety=False
        )
        # The first ~MUX_TIMEOUT_SEC output may still show safety (mux hasn't timed it out yet).
        # Collect samples from the tail only (after timeout + grace).
        self._clear_samples()
        self._run_publishers(PHASE_DURATION_SEC, rack=True, safety=False)

        samples_p3 = self._recent_vx(20)
        match_rack_p3 = self._count_matching(samples_p3, RACK_VX)
        total_p3 = len(samples_p3)
        pass_p3 = total_p3 >= 3 and match_rack_p3 >= total_p3 // 2
        results["p3"] = pass_p3
        self.get_logger().info(
            f"  Phase 3: {match_rack_p3}/{total_p3} samples match RACK_VX={RACK_VX} "
            f"→ {'PASS' if pass_p3 else 'FAIL'}"
        )

        # ── final report ──────────────────────────────────────────────────────
        overall = all(results.values())
        print()
        print("=" * 62)
        print("B.5  TWIST_MUX PRIORITY TEST RESULT")
        print("=" * 62)
        print(f"  Phase 1 — rack only        → expected vx={RACK_VX}:    "
              f"{'PASS ✓' if results['p1'] else 'FAIL ✗'}")
        print(f"  Phase 2 — safety overrides → expected vx={SAFETY_VX}: "
              f"{'PASS ✓' if results['p2'] else 'FAIL ✗'}")
        print(f"  Phase 3 — safety times out → expected vx={RACK_VX}:    "
              f"{'PASS ✓' if results['p3'] else 'FAIL ✗'}")
        print()
        if overall:
            print("  ✓  OVERALL PASS — safety (pri 100) overrides rack_follower (pri 30)")
            print("     twist_mux correctly falls back when high-priority source times out.")
        else:
            print("  ✗  OVERALL FAIL — check individual phases above.")
        print("=" * 62)

        return overall


def main() -> None:
    rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)
    node = TwistMuxTester()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    passed = node.run_test()

    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
