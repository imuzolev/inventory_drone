#!/usr/bin/env python3
"""GT → TF: gz Pose_V → ROS TF odom→base_link (ENU/FLU, bypasses PX4 EKF).

Subscribes to /world/<world>/pose/info via gz.transport13, finds the drone
model, and broadcasts a TF transform odom→base_link directly from the
ground-truth ENU pose. No coordinate gymnastics: gz pose is already ENU/FLU.

This decouples SLAM and triptych visualization from the unstable PX4 EKF
when GT visual-odometry injection is in use.

Run: python3 scripts/gt_to_tf.py [--world simple_room] [--model x500_lidar_2d_0]
"""
import argparse
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

from gz.transport13 import Node as GzNode
from gz.msgs10.pose_v_pb2 import Pose_V


class GtTf(Node):
    def __init__(self):
        super().__init__(
            "gt_to_tf",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
            automatically_declare_parameters_from_overrides=True,
        )
        self.br = TransformBroadcaster(self)
        self.lock = threading.Lock()
        self.latest = None  # (x,y,z,qw,qx,qy,qz)
        self.n = 0
        # Republish at fixed rate using sim clock so that TF stamps stay
        # synchronized with /scan and slam_toolbox.
        self.create_timer(0.02, self._on_timer)  # 50 Hz

    def push(self, x, y, z, qw, qx, qy, qz):
        with self.lock:
            self.latest = (x, y, z, qw, qx, qy, qz)

    def _on_timer(self):
        with self.lock:
            v = self.latest
        if v is None:
            return
        x, y, z, qw, qx, qy, qz = v
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "odom"
        t.child_frame_id = "base_link"
        t.transform.translation.x = float(x)
        t.transform.translation.y = float(y)
        t.transform.translation.z = float(z)
        t.transform.rotation.w = float(qw)
        t.transform.rotation.x = float(qx)
        t.transform.rotation.y = float(qy)
        t.transform.rotation.z = float(qz)
        self.br.sendTransform(t)
        self.n += 1
        if self.n % 100 == 1:
            print(f"[gt_tf] #{self.n} ENU=({x:+.2f},{y:+.2f},{z:+.2f})", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", default="simple_room")
    ap.add_argument("--model", default="x500_warehouse_0")
    args = ap.parse_args()

    rclpy.init()
    node = GtTf()

    gz = GzNode()
    topic = f"/world/{args.world}/pose/info"

    def cb(msg: Pose_V):
        for p in msg.pose:
            if p.name != args.model:
                continue
            node.push(
                p.position.x, p.position.y, p.position.z,
                p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z,
            )
            return

    if not gz.subscribe(Pose_V, topic, cb):
        print(f"FAIL: cannot subscribe gz topic {topic}", flush=True)
        return
    print(f"[gt_tf] subscribed to {topic}, filter={args.model}", flush=True)

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
