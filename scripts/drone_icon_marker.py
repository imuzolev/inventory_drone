#!/usr/bin/env python3
"""Publishes a MESH_RESOURCE Marker that draws the red drone silhouette from
`simulation/models/drone_icon/drone_icon.png` (via drone_icon.dae) as a
horizontal textured quad anchored to `base_link`.

Key trick vs. earlier attempts: `frame_locked=True` + stamp=0. Without this
RViz2 runs the marker through a TF message-filter using the publisher's
wall-clock stamp, which silently conflicts with `use_sim_time` and every
message gets dropped — so the marker never renders. With frame_locked, RViz2
just looks up the latest base_link→map transform each frame and draws it.

Published on /drone/icon_marker_array as a MarkerArray of one element so the
existing RViz MarkerArray display keeps working without config churn.
"""
from __future__ import annotations

import os

import rclpy
from builtin_interfaces.msg import Time
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray

MESH_URI = "package://drone_bringup/drone_icon/drone_icon.dae"


class DroneIconMarker(Node):
    def __init__(self) -> None:
        super().__init__("drone_icon_marker")
        self.declare_parameter("frame_id", "base_link")
        self.declare_parameter("size_m", 0.9)   # quad edge length in metres
        self.declare_parameter("z_offset_m", 0.0)

        self.get_logger().info(f"Using mesh URI: {MESH_URI}")

        qos = QoSProfile(depth=1)
        qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        qos.reliability = QoSReliabilityPolicy.RELIABLE
        self.pub = self.create_publisher(MarkerArray, "/drone/icon_marker_array", qos)
        self._sent_clear = False
        self.timer = self.create_timer(0.5, self._tick)
        self.get_logger().info(
            f"drone_icon_marker: frame={self.get_parameter('frame_id').value} "
            f"size={self.get_parameter('size_m').value:.2f}m mesh={MESH_URI}"
        )

    def _tick(self) -> None:
        size = float(self.get_parameter("size_m").value)
        z = float(self.get_parameter("z_offset_m").value)
        frame = str(self.get_parameter("frame_id").value)

        arr = MarkerArray()
        if not self._sent_clear:
            # Wipe any leftover markers from previous runs (primitive attempts, old ids).
            clear = Marker()
            clear.header.frame_id = frame
            clear.header.stamp = Time()
            clear.action = Marker.DELETEALL
            arr.markers.append(clear)
            self._sent_clear = True

        m = Marker()
        m.header.frame_id = frame
        m.header.stamp = Time()  # zero → use latest TF
        m.ns = "drone_icon_glb"
        m.id = 42
        m.type = Marker.MESH_RESOURCE
        m.action = Marker.ADD
        m.frame_locked = True
        m.mesh_resource = MESH_URI
        m.mesh_use_embedded_materials = True
        m.scale.x = size
        m.scale.y = size
        m.scale.z = size
        # color is ignored when mesh_use_embedded_materials=True — keep full alpha
        m.color.r = 1.0
        m.color.g = 1.0
        m.color.b = 1.0
        m.color.a = 1.0
        m.pose.position.z = z
        m.pose.orientation.w = 1.0

        arr.markers.append(m)
        self.pub.publish(arr)


def main() -> None:
    rclpy.init()
    node = DroneIconMarker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
