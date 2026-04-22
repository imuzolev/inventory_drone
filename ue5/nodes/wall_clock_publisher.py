#!/usr/bin/env python3
"""Publish /clock from the system wall clock at 100 Hz.

UE5 + Cosys-AirSim does not publish /clock (unlike Gazebo). The mission
scripts (explore_mission.py, goto_mission.py) run with --use-sim-time=True
and block waiting for /clock ticks; their timers never fire without one.

This tiny publisher bridges that gap by making /clock = wall clock. Every
node with use_sim_time=true sees the same monotonic wall time, and ROS 2
timers tick normally. AirSim-internal sensor timestamps stay on their own
offset (UE uptime), but that is fine: SLAM and the adapter consume stamps
directly from message headers, not from /clock.
"""
from __future__ import annotations

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rosgraph_msgs.msg import Clock


# Clock QoS: RELIABLE + VOLATILE + small depth is what ROS 2 nodes with
# use_sim_time=true subscribe with by default.
CLOCK_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)


class WallClockPublisher(Node):
    def __init__(self) -> None:
        super().__init__("wall_clock_publisher")
        self.pub = self.create_publisher(Clock, "/clock", CLOCK_QOS)
        self.create_timer(0.01, self._tick)  # 100 Hz
        self.get_logger().info("publishing /clock = wall time at 100 Hz")

    def _tick(self) -> None:
        now_sec = time.time()
        msg = Clock()
        msg.clock.sec = int(now_sec)
        msg.clock.nanosec = int((now_sec - int(now_sec)) * 1_000_000_000)
        self.pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = WallClockPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
