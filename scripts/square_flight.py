#!/usr/bin/env python3
"""Take off, then fly a 2x2 m square (NED velocity setpoints).

Reuses OffboardTakeoff for the arm/offboard/climb sequence and overrides
publish_offboard_heartbeat() so the parent's post-takeoff hover loop transmits
the side velocities sequenced by a background thread.

Usage (in WSL, after launch_sim.sh):
    python3 scripts/square_flight.py --use-sim-time
"""
from __future__ import annotations

import argparse
import threading
import time

import rclpy

from offboard_takeoff_via_twist_mux import OffboardTakeoff


class SquareFlight(OffboardTakeoff):
    def __init__(self, side_m: float, speed_mps: float, **kwargs):
        super().__init__(**kwargs)
        self._side_m = side_m
        self._speed_mps = speed_mps
        self._sq_vn = 0.0
        self._sq_ve = 0.0
        self._sq_done = False
        self._sq_thread = threading.Thread(target=self._square_loop, daemon=True)
        self._sq_thread.start()

    # Override: when called with no horizontal velocity (parent's hover loop),
    # inject the current square-side velocity. Preserve any explicit caller
    # values used during climb / cruise.
    def publish_offboard_heartbeat(self, vx: float = 0.0, vy: float = 0.0,
                                    vz_ned: float = 0.0) -> None:
        if vx == 0.0 and vy == 0.0 and vz_ned == 0.0:
            vx = self._sq_vn
            vy = self._sq_ve
        super().publish_offboard_heartbeat(vx=vx, vy=vy, vz_ned=vz_ned)

    def _square_loop(self) -> None:
        # Wait until takeoff altitude reached.
        while rclpy.ok() and self.current_altitude_m() < self._target_alt_m * 0.9:
            time.sleep(0.1)
        time.sleep(2.0)  # extra settle after climb

        side_t = self._side_m / max(self._speed_mps, 0.01)
        v = self._speed_mps
        # NED: +N, +E, -N, -E → square in horizontal plane.
        sides = [(+v, 0.0), (0.0, +v), (-v, 0.0), (0.0, -v)]
        self.get_logger().info(
            f"Square: side={self._side_m} m at {v} m/s, "
            f"{side_t:.2f}s per side"
        )
        for i, (vn, ve) in enumerate(sides):
            self.get_logger().info(f"  side {i+1}/4 vn={vn:+.2f} ve={ve:+.2f}")
            self._sq_vn, self._sq_ve = vn, ve
            t_end = time.monotonic() + side_t
            while rclpy.ok() and time.monotonic() < t_end:
                time.sleep(0.05)
        self._sq_vn = self._sq_ve = 0.0
        self._sq_done = True
        self.get_logger().info("Square complete — hovering.")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--target-alt", type=float, default=1.5)
    ap.add_argument("--climb-speed", type=float, default=0.6)
    ap.add_argument("--settle-sec", type=float, default=10.0)
    ap.add_argument("--side", type=float, default=2.0, help="Square side length, m")
    ap.add_argument("--speed", type=float, default=0.3, help="Side speed, m/s (NED)")
    ap.add_argument("--use-sim-time", action="store_true", default=False)
    args = ap.parse_args()

    rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)
    node = SquareFlight(
        side_m=args.side,
        speed_mps=args.speed,
        target_alt_m=args.target_alt,
        climb_speed_mps=args.climb_speed,
        settle_sec=args.settle_sec,
        command_period_sec=1.0,
        command_timeout_sec=20.0,
        use_bridge=False,
        cruise_forward_sec=0.0,
        cruise_speed_mps=0.0,
        use_sim_time=args.use_sim_time,
        exit_after_hover_sec=0.0,
    )
    try:
        return node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
