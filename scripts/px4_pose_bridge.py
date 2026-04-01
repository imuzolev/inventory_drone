#!/usr/bin/env python3
"""
Temporary pose bridge for D.5 testing without FAST-LIO2.
Converts PX4 vehicle_local_position → /drone/slam/pose (PoseWithCovarianceStamped).
Replace with FAST-LIO2 output once slam package is installed.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from geometry_msgs.msg import PoseWithCovarianceStamped
from px4_msgs.msg import VehicleLocalPosition


class PX4PoseBridge(Node):
    def __init__(self):
        super().__init__('px4_pose_bridge')
        self.sub = self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position_v1',
            self._on_pos,
            qos_profile=QoSProfile(
                depth=5,
                reliability=ReliabilityPolicy.BEST_EFFORT,
            ),
        )
        self.pub = self.create_publisher(
            PoseWithCovarianceStamped,
            '/drone/slam/pose',
            qos_profile=QoSProfile(
                depth=5,
                reliability=ReliabilityPolicy.RELIABLE,
            ),
        )
        self.get_logger().info('PX4PoseBridge started — /fmu/out/vehicle_local_position_v1 → /drone/slam/pose')

    def _on_pos(self, msg: VehicleLocalPosition):
        pose = PoseWithCovarianceStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = 'map'
        # PX4 NED local frame has origin at home position (drone spawn = Gazebo -9, 0, 0.2).
        # In the warehouse world: PX4 North ≈ Gazebo +X, PX4 East ≈ Gazebo +Y.
        # Convert to world frame: add home offset (-9, 0).
        pose.pose.pose.position.x = -9.0 + msg.x   # North in NED + home_x → world X
        pose.pose.pose.position.y = 0.0 + msg.y    # East in NED + home_y → world Y
        pose.pose.pose.position.z = -msg.z          # Down in NED → Up (Z)
        pose.pose.pose.orientation.w = 1.0
        # Low covariance = confident pose
        pose.pose.covariance[0] = 0.05
        pose.pose.covariance[7] = 0.05
        pose.pose.covariance[14] = 0.05
        self.pub.publish(pose)


def main(args=None):
    rclpy.init(args=args)
    node = PX4PoseBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
