#!/usr/bin/env python3
"""Inspect pub QoS for camera and lidar topics."""
import time
import rclpy
from rclpy.node import Node

def main():
    rclpy.init()
    n = rclpy.create_node("probe_qos")
    # give discovery time
    time.sleep(3.0)
    topics = [
        "/airsim_node/PX4/forward_Scene/image",
        "/airsim_node/PX4/down_Scene/image",
        "/airsim_node/PX4/lidar/points/Lidar1",
        "/airsim_node/PX4/imu/Imu",
    ]
    for t in topics:
        infos = n.get_publishers_info_by_topic(t)
        print(f"=== {t}  ({len(infos)} publishers)")
        for i in infos:
            qos = i.qos_profile
            print(f"  reliability={qos.reliability}  durability={qos.durability}  "
                  f"history={qos.history}  depth={qos.depth}")
    rclpy.shutdown()

if __name__ == "__main__":
    main()
