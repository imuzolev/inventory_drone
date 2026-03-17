#!/usr/bin/env python3
"""Diagnose point cloud data for rack_follower debugging."""
import rclpy, struct, time, math
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2

class CloudDiag(Node):
    def __init__(self):
        super().__init__("cloud_diag")
        sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                                durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(PointCloud2, "/drone/perception/lidar/filtered", self.cb, sensor_qos)
        self.count = 0

    def cb(self, msg):
        self.count += 1
        if self.count > 3:
            return
        n = msg.width * msg.height
        frame = msg.header.frame_id
        step = msg.point_step
        offsets = {}
        for f in msg.fields:
            offsets[f.name] = f.offset

        xs, ys, zs = [], [], []
        for i in range(min(n, 5000)):
            ptr = i * step
            x = struct.unpack_from('f', msg.data, ptr + offsets['x'])[0]
            y = struct.unpack_from('f', msg.data, ptr + offsets['y'])[0]
            z = struct.unpack_from('f', msg.data, ptr + offsets['z'])[0]
            if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
                xs.append(x); ys.append(y); zs.append(z)

        print(f"\n=== Cloud #{self.count} frame={frame} total={n} valid={len(xs)} ===")
        if xs:
            print(f"  X: min={min(xs):.2f} max={max(xs):.2f} mean={sum(xs)/len(xs):.2f}")
            print(f"  Y: min={min(ys):.2f} max={max(ys):.2f} mean={sum(ys)/len(ys):.2f}")
            print(f"  Z: min={min(zs):.2f} max={max(zs):.2f} mean={sum(zs)/len(zs):.2f}")
            left = [y for y in ys if y > 0]
            right = [y for y in ys if y < 0]
            print(f"  Left (y>0): {len(left)} pts, min_y={min(left):.2f}" if left else "  Left: 0 pts")
            print(f"  Right (y<0): {len(right)} pts, max_y={max(right):.2f}" if right else "  Right: 0 pts")
            # Check rack_follower filters
            filt = [(x,y,z) for x,y,z in zip(xs,ys,zs)
                    if abs(x) < 2.0 and -2.0 < z < 2.0 and y > 0]
            print(f"  After RF filter (|x|<2, -2<z<2, y>0): {len(filt)} pts")
            if filt:
                min_y = min(p[1] for p in filt)
                print(f"    min_y (wall dist) = {min_y:.3f}")
        else:
            print("  NO VALID POINTS")

def main():
    rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)
    node = CloudDiag()
    start = time.monotonic()
    while time.monotonic() - start < 10 and node.count < 3:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.try_shutdown()

if __name__ == "__main__":
    main()
