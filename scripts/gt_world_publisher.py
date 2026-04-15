#!/usr/bin/env python3
"""Publish ground-truth world geometry as MarkerArray for RViz2.

Reads which world to render from --world arg (simple_room | warehouse_phase0)
and publishes a latched MarkerArray on /viz/ground_truth in frame `map`.
Also publishes a small red sphere marker on /viz/drone_marker in frame `base_link`
so the drone is visible in all RViz panels.
"""
import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point


def box(mid, ns, x, y, z, sx, sy, sz, rgba):
    m = Marker()
    m.header.frame_id = "map"
    m.ns = ns
    m.id = mid
    m.type = Marker.CUBE
    m.action = Marker.ADD
    m.pose.position.x = float(x)
    m.pose.position.y = float(y)
    m.pose.position.z = float(z)
    m.pose.orientation.w = 1.0
    m.scale.x = float(sx)
    m.scale.y = float(sy)
    m.scale.z = float(sz)
    m.color.r, m.color.g, m.color.b, m.color.a = rgba
    return m


def sphere(mid, ns, x, y, z, r, rgba):
    m = Marker()
    m.header.frame_id = "map"
    m.ns = ns
    m.id = mid
    m.type = Marker.SPHERE
    m.action = Marker.ADD
    m.pose.position.x = float(x)
    m.pose.position.y = float(y)
    m.pose.position.z = float(z)
    m.pose.orientation.w = 1.0
    m.scale.x = m.scale.y = m.scale.z = 2.0 * float(r)
    m.color.r, m.color.g, m.color.b, m.color.a = rgba
    return m


def build_simple_room(ox=0.0, oy=0.0):
    # map ≡ world: gt_to_tf publishes odom→base_link directly from gz pose
    # (no spawn subtraction), and slam_toolbox's map→odom is identity. So
    # SDF coords go straight into the markers — no offset needed.
    arr = MarkerArray()
    wall = (0.75, 0.75, 0.7, 1.0)
    floor = (0.35, 0.35, 0.35, 1.0)
    obstacle = (0.85, 0.2, 0.2, 1.0)
    i = 0
    arr.markers.append(box(i, "floor", ox, oy, 0, 12, 12, 0.1, floor)); i += 1
    arr.markers.append(box(i, "walls", ox,   oy+6, 2.5, 12, 0.2, 5, wall)); i += 1
    arr.markers.append(box(i, "walls", ox,   oy-6, 2.5, 12, 0.2, 5, wall)); i += 1
    arr.markers.append(box(i, "walls", ox+6, oy,   2.5, 0.2, 12, 5, wall)); i += 1
    arr.markers.append(box(i, "walls", ox-6, oy,   2.5, 0.2, 12, 5, wall)); i += 1
    arr.markers.append(sphere(i, "obstacle", ox, oy, 1.0, 1.0, obstacle)); i += 1
    # ArUco dock marker at takeoff point (3,3), 0.5x0.5 m flat pad
    dock = (0.1, 0.9, 0.9, 1.0)  # cyan
    arr.markers.append(box(i, "aruco_dock", 3.0, 3.0, 0.06, 0.5, 0.5, 0.02, dock)); i += 1
    # Crosshair ring for visibility from map top-down
    ring = Marker()
    ring.header.frame_id = "map"
    ring.ns = "aruco_dock"
    ring.id = i; i += 1
    ring.type = Marker.CYLINDER
    ring.action = Marker.ADD
    ring.pose.position.x = 3.0
    ring.pose.position.y = 3.0
    ring.pose.position.z = 0.08
    ring.pose.orientation.w = 1.0
    ring.scale.x = ring.scale.y = 0.7
    ring.scale.z = 0.005
    ring.color.r, ring.color.g, ring.color.b, ring.color.a = 1.0, 0.9, 0.0, 0.8
    arr.markers.append(ring)
    return arr


def build_warehouse_phase0():
    arr = MarkerArray()
    floor = (0.45, 0.45, 0.45, 1.0)
    rack = (0.55, 0.45, 0.35, 1.0)
    shelf = (0.5, 0.4, 0.3, 1.0)
    pillar = (0.3, 0.3, 0.3, 1.0)
    i = 0
    arr.markers.append(box(i, "floor", 0, 0, 0, 25, 12, 0.1, floor)); i += 1
    # Rack back walls
    arr.markers.append(box(i, "racks", 0,  2.95, 2.0, 18.2, 0.1, 4.0, rack)); i += 1
    arr.markers.append(box(i, "racks", 0, -2.95, 2.0, 18.2, 0.1, 4.0, rack)); i += 1
    # Shelves L/R, 4 levels
    for z in (0.8, 1.6, 2.4, 3.2):
        arr.markers.append(box(i, "shelves", 0,  1.7, z, 18, 0.5, 0.04, shelf)); i += 1
        arr.markers.append(box(i, "shelves", 0, -1.7, z, 18, 0.5, 0.04, shelf)); i += 1
    # Pillars: 13 per side, step 1.5m
    for k in range(13):
        x = -9.0 + 1.5 * k
        arr.markers.append(box(i, "pillars", x,  1.72, 2.0, 0.08, 0.08, 4.0, pillar)); i += 1
        arr.markers.append(box(i, "pillars", x, -1.72, 2.0, 0.08, 0.08, 4.0, pillar)); i += 1
    return arr


def build_drone_marker():
    arr = MarkerArray()
    m = Marker()
    m.header.frame_id = "base_link"
    m.ns = "drone"
    m.id = 0
    m.type = Marker.SPHERE
    m.action = Marker.ADD
    m.pose.orientation.w = 1.0
    m.scale.x = m.scale.y = m.scale.z = 0.4
    m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.1, 0.1, 1.0
    arr.markers.append(m)
    return arr


class GTPublisher(Node):
    def __init__(self, world: str):
        super().__init__("gt_world_publisher")
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub_world = self.create_publisher(MarkerArray, "/viz/ground_truth", latched)
        self.pub_drone = self.create_publisher(MarkerArray, "/viz/drone_marker", latched)

        if world == "warehouse_phase0":
            arr = build_warehouse_phase0()
        else:
            arr = build_simple_room()

        self.pub_world.publish(arr)
        self.pub_drone.publish(build_drone_marker())
        self.get_logger().info(f"Published ground truth for world={world} ({len(arr.markers)} markers)")
        # Re-publish periodically so late RViz instances catch it even without TRANSIENT_LOCAL.
        self._arr = arr
        self.create_timer(2.0, self._republish)

    def _republish(self):
        self.pub_world.publish(self._arr)
        self.pub_drone.publish(build_drone_marker())


def main():
    world = "simple_room"
    for i, a in enumerate(sys.argv):
        if a == "--world" and i + 1 < len(sys.argv):
            world = sys.argv[i + 1]
    rclpy.init()
    node = GTPublisher(world)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
