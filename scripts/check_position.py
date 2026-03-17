#!/usr/bin/env python3
"""Check drone position from PX4 odometry."""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from px4_msgs.msg import VehicleLocalPosition
import math, time

class PosCheck(Node):
    def __init__(self):
        super().__init__("pos_check")
        px4_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST)
        self.sub = self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position_v1",
                                            self.cb, px4_qos)
        self.got = False
    def cb(self, msg):
        if not self.got:
            self.got = True
            # PX4 NED local position (origin = takeoff point)
            # Takeoff point in Gazebo: (-9, 0, 0.2)
            # NED: x=North, y=East, z=Down
            # Gazebo ENU: X=East, Y=North, Z=Up
            ned_n, ned_e, ned_d = msg.x, msg.y, msg.z
            gz_x = -9.0 + ned_e  # East offset
            gz_y = 0.0 + ned_n   # North offset
            gz_z = 0.2 - ned_d   # Up from ground
            heading_deg = math.degrees(msg.heading)
            print(f"PX4 NED: N={ned_n:.2f} E={ned_e:.2f} D={ned_d:.2f}")
            print(f"Gazebo approx: X={gz_x:.2f} Y={gz_y:.2f} Z={gz_z:.2f}")
            print(f"Heading: {heading_deg:.1f} deg (NED yaw, 0=North, 90=East)")
            print(f"Alt AGL: {-ned_d:.2f} m")

def main():
    rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)
    node = PosCheck()
    start = time.monotonic()
    while time.monotonic() - start < 5 and not node.got:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not node.got:
        print("No position received")
    node.destroy_node()
    rclpy.try_shutdown()

if __name__ == "__main__":
    main()
