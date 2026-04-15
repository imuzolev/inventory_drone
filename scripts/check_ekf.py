#!/usr/bin/env python3
"""Quick EKF sanity check — prints PX4 vehicle_local_position for 5s."""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from px4_msgs.msg import VehicleLocalPosition


class Checker(Node):
    def __init__(self):
        super().__init__("ekf_checker")
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.sub = self.create_subscription(
            VehicleLocalPosition,
            "/fmu/out/vehicle_local_position_v1",
            self.cb,
            qos,
        )
        self.count = 0

    def cb(self, msg):
        self.count += 1
        if self.count % 10 == 1:
            print(
                f"[{self.count:4d}] xy_valid={msg.xy_valid} z_valid={msg.z_valid} "
                f"x={msg.x:+.3f} y={msg.y:+.3f} z={msg.z:+.3f} "
                f"vx={msg.vx:+.3f} vy={msg.vy:+.3f} vz={msg.vz:+.3f} "
                f"heading={msg.heading:+.3f} dist_bottom={msg.dist_bottom:+.3f}",
                flush=True,
            )


def main():
    rclpy.init()
    n = Checker()
    import time
    t0 = time.time()
    while time.time() - t0 < 8 and rclpy.ok():
        rclpy.spin_once(n, timeout_sec=0.1)
    print(f"DONE: received {n.count} messages")
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
