#!/usr/bin/env python3
import sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2

class Probe(Node):
    def __init__(self):
        super().__init__("probe_lidar")
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.count = 0
        self.sub = self.create_subscription(
            PointCloud2,
            "/airsim_node/PX4/lidar/points/Lidar1",
            self.cb,
            qos,
        )
        self.start = time.time()

    def cb(self, msg):
        self.count += 1
        if self.count <= 3 or self.count % 10 == 0:
            self.get_logger().info(
                f"got #{self.count} w={msg.width} h={msg.height} step={msg.row_step} total={len(msg.data)}"
            )

def main():
    rclpy.init()
    n = Probe()
    deadline = time.time() + 15.0
    while time.time() < deadline:
        rclpy.spin_once(n, timeout_sec=0.5)
    print(f"=== FINAL count={n.count} in 15s ===")
    n.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
