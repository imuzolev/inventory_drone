#!/usr/bin/env python3
"""GT pose injection: gz Pose_V → PX4 vehicle_visual_odometry.

Subscribes directly to gz topic /world/<world>/pose/info via gz.transport13,
filters for the drone entity, converts ENU→NED, and publishes VehicleOdometry
to /fmu/in/vehicle_visual_odometry. Velocity is computed by finite difference.

Why: PX4 EKF in this SITL world drifts catastrophically. We feed GT so the
drone has trustworthy pose for OFFBOARD.

Run: python3 scripts/gt_to_px4_vio.py [--world simple_room] [--model x500_lidar_2d_0]
"""
import argparse
import math
import threading

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from px4_msgs.msg import VehicleOdometry
from gz.transport13 import Node as GzNode
from gz.msgs10.pose_v_pb2 import Pose_V


class Pub(Node):
    def __init__(self):
        # use_sim_time: critical — PX4 SITL is in lockstep with gz sim clock,
        # so timestamps must match sim time, not wall clock. Without this,
        # PX4 EKF rejects all VIO messages as out-of-window.
        super().__init__(
            "gt_to_px4_vio",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
            automatically_declare_parameters_from_overrides=True,
        )
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.pub = self.create_publisher(VehicleOdometry, "/fmu/in/vehicle_visual_odometry", qos)
        self.lock = threading.Lock()
        self.prev_n = None
        self.prev_e = None
        self.prev_d = None
        self.prev_t = None  # ROS time (sim) in seconds, used for finite-difference velocity
        self.n_msgs = 0

    def _now_us(self) -> int:
        return self.get_clock().now().nanoseconds // 1000

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def push(self, n, e, d, qw, qx, qy, qz):
        # Sim clock may not be ready yet (very early in launch); skip until /clock arrives.
        ts_us = self._now_us()
        if ts_us <= 0:
            return
        now_s = self._now_sec()
        vn = ve = vd = float('nan')
        with self.lock:
            if self.prev_t is not None:
                dt = now_s - self.prev_t
                if dt > 1e-3:
                    vn = (n - self.prev_n) / dt
                    ve = (e - self.prev_e) / dt
                    vd = (d - self.prev_d) / dt
            self.prev_n, self.prev_e, self.prev_d, self.prev_t = n, e, d, now_s

        out = VehicleOdometry()
        out.timestamp = ts_us
        out.timestamp_sample = ts_us
        out.pose_frame = VehicleOdometry.POSE_FRAME_NED
        out.position = [float(n), float(e), float(d)]
        out.q = [float(qw), float(qx), float(qy), float(qz)]
        out.velocity_frame = VehicleOdometry.VELOCITY_FRAME_NED
        if math.isnan(vn):
            out.velocity = [float('nan')] * 3
        else:
            out.velocity = [float(vn), float(ve), float(vd)]
        out.angular_velocity = [float('nan')] * 3
        # Variances: realistic mocap-grade uncertainty.
        # Too low (0.001) makes EKF over-trust VIO and conflict with IMU integration,
        # leading to oscillation/jumps. 1cm pos / 1 deg orient / 5cm/s vel is sane.
        out.position_variance = [1e-4, 1e-4, 1e-4]
        out.orientation_variance = [3e-4, 3e-4, 3e-4]
        out.velocity_variance = [2.5e-3, 2.5e-3, 2.5e-3]
        out.reset_counter = 0
        out.quality = 100
        self.pub.publish(out)
        self.n_msgs += 1
        if self.n_msgs % 200 == 1:
            print(f"[gt_vio] #{self.n_msgs} t={ts_us}us NED=({n:+.2f},{e:+.2f},{d:+.2f})", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", default="simple_room")
    ap.add_argument("--model", default="x500_warehouse_0")
    args = ap.parse_args()

    rclpy.init()
    pub = Pub()

    gz = GzNode()
    topic = f"/world/{args.world}/pose/info"

    def cb(msg: Pose_V):
        for p in msg.pose:
            if p.name != args.model:
                continue
            x_e = p.position.x
            y_e = p.position.y
            z_e = p.position.z
            qx = p.orientation.x
            qy = p.orientation.y
            qz = p.orientation.z
            qw = p.orientation.w
            # ENU → NED: n=y, e=x, d=-z
            n = y_e
            e = x_e
            d = -z_e
            # Quaternion ENU(FLU) → NED(FRD): convert via Euler
            sinr = 2.0 * (qw * qx + qy * qz)
            cosr = 1.0 - 2.0 * (qx * qx + qy * qy)
            roll = math.atan2(sinr, cosr)
            sinp = 2.0 * (qw * qy - qz * qx)
            sinp = max(-1.0, min(1.0, sinp))
            pitch = math.asin(sinp)
            siny = 2.0 * (qw * qz + qx * qy)
            cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
            yaw_e = math.atan2(siny, cosy)
            roll_n = roll
            pitch_n = -pitch
            yaw_n = math.pi / 2.0 - yaw_e
            cy = math.cos(yaw_n * 0.5); sy = math.sin(yaw_n * 0.5)
            cp = math.cos(pitch_n * 0.5); sp = math.sin(pitch_n * 0.5)
            cr = math.cos(roll_n * 0.5); sr = math.sin(roll_n * 0.5)
            nqw = cr * cp * cy + sr * sp * sy
            nqx = sr * cp * cy - cr * sp * sy
            nqy = cr * sp * cy + sr * cp * sy
            nqz = cr * cp * sy - sr * sp * cy
            pub.push(n, e, d, nqw, nqx, nqy, nqz)
            return

    if not gz.subscribe(Pose_V, topic, cb):
        print(f"FAIL: cannot subscribe gz topic {topic}", flush=True)
        return
    print(f"[gt_vio] subscribed to {topic}, filter={args.model}", flush=True)

    try:
        while rclpy.ok():
            rclpy.spin_once(pub, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    pub.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
