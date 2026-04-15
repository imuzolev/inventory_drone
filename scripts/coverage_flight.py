#!/usr/bin/env python3
"""Full-map perimeter coverage flight with obstacle avoidance + return-to-home.

World: simple_room (12x12, walls at ±6, sphere obstacle radius 1 at origin).
Spawn: (-4, 0). Path is a relative 8x8 perimeter loop traced clockwise from
spawn — sums to zero so the drone returns exactly to start. All legs stay
≥4 m clear of the sphere and ≥2 m clear of the walls.

Reuses the same OffboardTakeoff + override pattern as square_flight.py.

Usage (in WSL, after launch_sim_explore.sh):
    python3 scripts/coverage_flight.py --use-sim-time
"""
from __future__ import annotations

import argparse
import threading
import time

import rclpy

from offboard_takeoff_via_twist_mux import OffboardTakeoff


class CoverageFlight(OffboardTakeoff):
    def __init__(self, speed_mps: float, **kwargs):
        super().__init__(**kwargs)
        self._v = speed_mps
        self._cmd_vn = 0.0
        self._cmd_ve = 0.0
        self._done = False
        self._thread = threading.Thread(target=self._coverage_loop, daemon=True)
        self._thread.start()

    def publish_offboard_heartbeat(self, vx: float = 0.0, vy: float = 0.0,
                                    vz_ned: float = 0.0) -> None:
        if vx == 0.0 and vy == 0.0 and vz_ned == 0.0:
            vx = self._cmd_vn
            vy = self._cmd_ve
        super().publish_offboard_heartbeat(vx=vx, vy=vy, vz_ned=vz_ned)

    def _coverage_loop(self) -> None:
        # Wait for takeoff altitude.
        while rclpy.ok() and self.current_altitude_m() < self._target_alt_m * 0.9:
            time.sleep(0.1)
        time.sleep(2.0)

        v = self._v
        # Relative legs (vn, ve, distance_m). Spawn (-4, 0) → traces 8x8
        # perimeter through corners (-4,+4), (+4,+4), (+4,-4), (-4,-4) and
        # back to spawn. ΣN = +4+0-8+0+4 = 0, ΣE = 0+8+0-8+0 = 0.
        legs = [
            (+v, 0.0, 4.0),  # (-4, 0) → (-4, +4)  NW corner
            (0.0, +v, 8.0),  # (-4,+4) → (+4, +4)  top edge
            (-v, 0.0, 8.0),  # (+4,+4) → (+4, -4)  east edge
            (0.0, -v, 8.0),  # (+4,-4) → (-4, -4)  bottom edge
            (+v, 0.0, 4.0),  # (-4,-4) → (-4,  0)  back to spawn
        ]
        total = sum(d for _, _, d in legs) / v
        self.get_logger().info(
            f"Coverage: 8x8 perimeter at {v} m/s, ~{total:.1f}s total"
        )
        for i, (vn, ve, dist) in enumerate(legs, 1):
            t_leg = dist / v
            self.get_logger().info(
                f"  leg {i}/{len(legs)} vn={vn:+.2f} ve={ve:+.2f} d={dist:.1f}m"
            )
            self._cmd_vn, self._cmd_ve = vn, ve
            t_end = time.monotonic() + t_leg
            while rclpy.ok() and time.monotonic() < t_end:
                time.sleep(0.05)
        self._cmd_vn = self._cmd_ve = 0.0
        self._done = True
        self.get_logger().info("Coverage complete — back at home, hovering.")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--target-alt", type=float, default=1.5)
    ap.add_argument("--climb-speed", type=float, default=0.6)
    ap.add_argument("--settle-sec", type=float, default=10.0)
    ap.add_argument("--speed", type=float, default=0.4, help="Leg speed, m/s")
    ap.add_argument("--use-sim-time", action="store_true", default=False)
    args = ap.parse_args()

    rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)
    node = CoverageFlight(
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
