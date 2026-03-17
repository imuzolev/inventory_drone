#!/usr/bin/env python3
"""Monitor rack_follower key topics for B.3 tuning.

Shows: wall_distance, lateral_error, status, cmd_vel, altitude, and running RMS.
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from std_msgs.msg import Float32, String
from geometry_msgs.msg import Twist
from px4_msgs.msg import VehicleLocalPosition
import time
import sys


class B3Monitor(Node):
    def __init__(self, duration: float = 120.0):
        super().__init__("b3_monitor")
        self.duration = duration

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
        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )

        self.wall_dist = None
        self.lat_error = None
        self.status = None
        self.cmd_vel = None
        self.alt = None
        self.pos_x = None
        self.pos_y = None
        self.count = 0

        self.errors: list[float] = []
        self.wall_ok_count = 0
        self.wall_lost_count = 0

        self.create_subscription(Float32, "/drone/control/rack_follower/wall_distance", self._on_wall, cmd_qos)
        self.create_subscription(Float32, "/drone/control/rack_follower/lateral_error", self._on_error, cmd_qos)
        self.create_subscription(String, "/drone/control/rack_follower/status", self._on_status, status_qos)
        self.create_subscription(Twist, "/cmd_vel_out", self._on_cmd, cmd_qos)
        self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position_v1", self._on_pos, px4_qos)

        self.create_timer(1.0, self._print)

    def _on_wall(self, msg: Float32) -> None:
        self.wall_dist = msg.data
        if math.isfinite(msg.data) and msg.data < 10.0:
            self.wall_ok_count += 1
        else:
            self.wall_lost_count += 1

    def _on_error(self, msg: Float32) -> None:
        self.lat_error = msg.data
        if math.isfinite(msg.data):
            self.errors.append(msg.data)

    def _on_status(self, msg: String) -> None:
        self.status = msg.data

    def _on_cmd(self, msg: Twist) -> None:
        self.cmd_vel = (msg.linear.x, msg.linear.y, msg.linear.z)

    def _on_pos(self, msg: VehicleLocalPosition) -> None:
        self.alt = -msg.z
        self.pos_x = msg.x
        self.pos_y = msg.y

    def _print(self) -> None:
        self.count += 1
        wd = f"{self.wall_dist:.3f}" if self.wall_dist is not None else " --- "
        le = f"{self.lat_error:+.3f}" if self.lat_error is not None and math.isfinite(self.lat_error) else " --- "
        st = self.status or "---"
        cv = f"vx={self.cmd_vel[0]:+.2f} vy={self.cmd_vel[1]:+.2f} vz={self.cmd_vel[2]:+.2f}" if self.cmd_vel else "---"
        alt = f"{self.alt:.2f}" if self.alt is not None else "---"
        pos = f"({self.pos_x:.1f},{self.pos_y:.1f})" if self.pos_x is not None else "(---)"

        rms_str = "---"
        if len(self.errors) > 2:
            rms = math.sqrt(sum(e * e for e in self.errors) / len(self.errors))
            rms_str = f"{rms:.4f}"

        wall_ratio = "---"
        total_wall = self.wall_ok_count + self.wall_lost_count
        if total_wall > 0:
            wall_ratio = f"{self.wall_ok_count}/{total_wall}"

        print(
            f"[{self.count:3d}] wall={wd}  err={le}  rms={rms_str}  "
            f"st={st:8s}  cmd=({cv})  alt={alt}m  pos={pos}  wall_track={wall_ratio}"
        )


def main() -> None:
    duration = 120.0
    if len(sys.argv) > 1:
        try:
            duration = float(sys.argv[1])
        except ValueError:
            pass

    rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)
    node = B3Monitor(duration=duration)
    try:
        start = time.monotonic()
        while time.monotonic() - start < duration:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        n = len(node.errors)
        if n > 0:
            rms = math.sqrt(sum(e * e for e in node.errors) / n)
            max_abs = max(abs(e) for e in node.errors)
            print(f"\n{'='*60}")
            print(f"  FINAL SUMMARY ({n} samples, {node.duration:.0f}s)")
            print(f"  RMS error:     {rms:.4f} m  {'PASS' if rms < 0.10 else 'FAIL'}")
            print(f"  Max |error|:   {max_abs:.4f} m")
            print(f"  Wall tracked:  {node.wall_ok_count}/{node.wall_ok_count + node.wall_lost_count}")
            print(f"{'='*60}")
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
