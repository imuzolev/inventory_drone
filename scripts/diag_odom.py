#!/usr/bin/env python3
"""Diagnostic: print PX4 odometry and local position."""
import math
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from px4_msgs.msg import VehicleOdometry, VehicleLocalPosition

rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)
node = rclpy.create_node("diag_odom")

odom_data = {}
lpos_data = {}


def on_odom(msg):
    odom_data["pos"] = list(msg.position)
    odom_data["q"] = list(msg.q)


def on_lpos(msg):
    lpos_data["x"] = msg.x
    lpos_data["y"] = msg.y
    lpos_data["z"] = msg.z
    lpos_data["xy_valid"] = msg.xy_valid
    lpos_data["z_valid"] = msg.z_valid


qos = QoSProfile(
    depth=5,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)
node.create_subscription(VehicleOdometry, "/fmu/out/vehicle_odometry", on_odom, qos)
node.create_subscription(
    VehicleLocalPosition, "/fmu/out/vehicle_local_position_v1", on_lpos, qos
)

for _ in range(50):
    rclpy.spin_once(node, timeout_sec=0.1)
    if odom_data and lpos_data:
        break

print("=== VehicleOdometry ===")
print(f"  position (NED): {odom_data.get('pos', 'N/A')}")
print(f"  quaternion: {odom_data.get('q', 'N/A')}")

print("\n=== VehicleLocalPosition ===")
print(f"  x={lpos_data.get('x','?')} y={lpos_data.get('y','?')} z={lpos_data.get('z','?')}")
print(f"  xy_valid={lpos_data.get('xy_valid','?')} z_valid={lpos_data.get('z_valid','?')}")

q = odom_data.get("q", [1, 0, 0, 0])
yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
print(f"  yaw_ned={math.degrees(yaw):.1f} deg")

# NED->ENU conversion (same as px4_bridge)
pos = odom_data.get("pos", [0, 0, 0])
print(f"\n=== TF world->base_link (should match) ===")
print(f"  ENU x (=NED east): {pos[1]:.3f}")
print(f"  ENU y (=NED north): {pos[0]:.3f}")
print(f"  ENU z (=NED -down): {-pos[2]:.3f}")

rclpy.try_shutdown()
