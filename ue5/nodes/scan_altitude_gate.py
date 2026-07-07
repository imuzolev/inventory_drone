#!/usr/bin/env python3
"""Gate SLAM scans by drone altitude (UE5 stack only).

Problem this solves (Task 9): slam_toolbox inserts its FIRST scan while the
drone still sits on the warehouse floor. At ~0.3 m the LiDAR slice hits pallet
bases / rack legs / floor clutter within 1-2 m in every direction, so the
initial map is a ~2x0.6 m blob with almost no free cells. A vertical takeoff
adds no horizontal travel, so `minimum_travel_distance: 0.15` never triggers
and the map stays that blob. The explore planner then finds no reachable
frontier (0.5 m inflation eats the whole blob) and terminates after 15 empty
cycles — the drone "explores" nothing and lands.

Fix: feed slam_toolbox only scans taken at flight altitude. This node relays
/scan_filtered -> /scan_gated while TF odom->base_link reports z above the
threshold; ground-level scans are dropped. The first scan slam_toolbox ever
sees is a clean 1 m-altitude slice with long rays down the aisles.

Gazebo stack is untouched: there slam_toolbox keeps reading /scan_filtered
(in the empty simple_room the ground scan sees the walls, so no gate needed).
"""
from __future__ import annotations

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


class ScanAltitudeGate(Node):
    def __init__(self) -> None:
        super().__init__("scan_altitude_gate")
        self.declare_parameter("min_altitude_m", 0.6)
        self.min_alt: float = self.get_parameter("min_altitude_m").value

        self.tf_buf = Buffer()
        TransformListener(self.tf_buf, self)

        qos_in = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        qos_out = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.sub = self.create_subscription(
            LaserScan, "/scan_filtered", self._cb, qos_in
        )
        self.pub = self.create_publisher(LaserScan, "/scan_gated", qos_out)

        self.gate_open = False
        self.passed = 0
        self.dropped = 0
        # Ground-latch: ноль odom-высоты — это точка СПАВНА AirSim, а не пол
        # (в settings.json спавн Z=-1 → на полу z≈-0.85). Порог сравниваем с
        # ДЕЛЬТОЙ от защёлкнутой стартовой высоты, а не с абсолютным z.
        self.ground_z: float | None = None
        self._ground_samples: list[float] = []
        self.get_logger().info(
            f"scan_altitude_gate: pass /scan_filtered -> /scan_gated "
            f"only {self.min_alt:.2f} m above latched ground level"
        )

    def _cb(self, msg: LaserScan) -> None:
        try:
            tf = self.tf_buf.lookup_transform(
                "odom", "base_link", rclpy.time.Time()
            )
            z = tf.transform.translation.z
        except Exception:
            # No odometry yet — treat as grounded, never poison the map.
            self.dropped += 1
            return

        if self.ground_z is None:
            self._ground_samples.append(z)
            if len(self._ground_samples) >= 10:
                self.ground_z = sorted(self._ground_samples)[
                    len(self._ground_samples) // 2
                ]
                print(
                    f"[scan_gate] ground latched at z={self.ground_z:+.2f} m",
                    flush=True,
                )
            self.dropped += 1
            return

        is_open = (z - self.ground_z) >= self.min_alt
        if is_open != self.gate_open:
            self.gate_open = is_open
            state = "OPEN" if is_open else "CLOSED"
            print(
                f"[scan_gate] {state} at agl={z - self.ground_z:+.2f} m "
                f"(z={z:+.2f}, ground={self.ground_z:+.2f}, "
                f"passed={self.passed} dropped={self.dropped})",
                flush=True,
            )

        if not is_open:
            self.dropped += 1
            return
        self.pub.publish(msg)
        self.passed += 1
        if self.passed % 100 == 1:
            print(
                f"[scan_gate] OK z={z:+.2f} m "
                f"(passed={self.passed} dropped={self.dropped})",
                flush=True,
            )


def main() -> None:
    rclpy.init()
    node = ScanAltitudeGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
