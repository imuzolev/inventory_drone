#!/usr/bin/env python3
"""UE5 frame adapter — bridges Cosys-AirSim topics/TF to the Gazebo contract.

The downstream stack (explore_mission.py, goto_mission.py, slam_toolbox,
pc2_to_scan.py, presentation.rviz, ArUco detector) is written against the
Gazebo x500_warehouse model. It expects:

    Topics
        /drone/perception/lidar/raw/points   sensor_msgs/PointCloud2
        /drone/camera/forward/image_raw      sensor_msgs/Image
        /drone/camera/down/image_raw         sensor_msgs/Image

    TF tree
        map -> odom -> base_link -> {lidar_link, camera_forward_link,
                                      camera_down_link, camera_down_optical_frame}

    Message frame_ids
        LiDAR clouds -> lidar_link
        Forward cam -> camera_forward_link
        Down cam    -> camera_down_link

Cosys-AirSim publishes under /airsim_node/PX4/* with frame_ids PX4,
PX4/odom_local, PX4/Lidar1, PX4/forward_body, PX4/down_body, ... This node
bridges the two worlds without patching the wrapper:

    - Relays sensor messages to Gazebo topic names with rewritten frame_id.
    - Reads /tf_airsim, /tf_static_airsim (airsim_node must be launched with
      /tf:=/tf_airsim /tf_static:=/tf_static_airsim remaps) and republishes
      only the dynamic PX4 -> PX4/odom_local edge as odom -> base_link on
      /tf. All AirSim static TFs are dropped — the bringup launch provides
      its own Gazebo-matching base_link -> sensor static transforms.
"""

from __future__ import annotations

import os
from copy import deepcopy

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import Image, PointCloud2
from tf2_msgs.msg import TFMessage


# Имя vehicle из settings.json. С пивота на ArduPilot (05.07.26) — "Copter";
# можно переопределить окружением при работе со старым PX4-settings.
VEHICLE = os.environ.get("UE5_VEHICLE_NAME", "Copter")

# AirSim -> Gazebo frame renames. Any frame not in this map passes through
# unchanged (so unknown edges keep their AirSim names for visibility).
FRAME_MAP = {
    VEHICLE: "odom",
    f"{VEHICLE}/odom_local": "base_link",
    "world": "map",
}

# Dynamic TF edges we forward from /tf_airsim to /tf (after rename).
DYNAMIC_TF_EDGES_TO_FORWARD = {
    (VEHICLE, f"{VEHICLE}/odom_local"),
}

# Static TF edges we forward from /tf_static_airsim to /tf_static (after
# rename). Empty on purpose — the bringup launch owns all static transforms
# so the UE5 and Gazebo paths publish an identical frame geometry.
STATIC_TF_EDGES_TO_FORWARD: set[tuple[str, str]] = set()


def sensor_qos(depth: int = 5) -> QoSProfile:
    return QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
    )


def reliable_qos(depth: int = 5) -> QoSProfile:
    return QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
    )


def tf_static_qos() -> QoSProfile:
    return QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        history=HistoryPolicy.KEEP_LAST,
        depth=100,
    )


class UE5FrameAdapter(Node):
    def __init__(self) -> None:
        super().__init__("ue5_frame_adapter")

        self._lidar_count = 0
        self._fwd_count = 0
        self._down_count = 0
        self._tf_count = 0
        self._tf_dropped_edges: set[tuple[str, str]] = set()

        # --- Sensor relays -------------------------------------------------
        # LiDAR: airsim_node publishes BEST_EFFORT (SensorDataQoS, patched
        # wrapper.cpp). RELIABLE delivery of ~100 KB PC2 msgs hung on WSL2
        # mirrored networking even with raised net.core.rmem_max — switched
        # to BE which is the ROS 2 convention for PointCloud2 anyway.
        self.lidar_pub = self.create_publisher(
            PointCloud2, "/drone/perception/lidar/raw/points", sensor_qos()
        )
        self.create_subscription(
            PointCloud2,
            f"/airsim_node/{VEHICLE}/lidar/points/Lidar1",
            self._on_lidar,
            reliable_qos(depth=10),
        )

        # Cameras BEST_EFFORT (ROS 2 convention for images). RELIABLE at
        # 230 KB/frame on WSL2 loopback0 (MTU 1500, MaxMessageSize=1400)
        # chokes on fragment-retry loops — 10 Hz → 1-2 Hz.
        self.cam_fwd_pub = self.create_publisher(
            Image, "/drone/camera/forward/image_raw", sensor_qos()
        )
        self.create_subscription(
            Image,
            f"/airsim_node/{VEHICLE}/forward_Scene/image",
            self._on_forward_image,
            sensor_qos(),
        )

        self.cam_down_pub = self.create_publisher(
            Image, "/drone/camera/down/image_raw", sensor_qos()
        )
        self.create_subscription(
            Image,
            f"/airsim_node/{VEHICLE}/down_Scene/image",
            self._on_down_image,
            sensor_qos(),
        )

        # Optional: forward AirSim odom as-is but on a neutral topic for
        # debugging / logging. Not consumed by the Gazebo pipeline.
        self.odom_pub = self.create_publisher(
            Odometry, "/ue5/airsim/odom", reliable_qos(depth=20)
        )
        self.create_subscription(
            Odometry,
            f"/airsim_node/{VEHICLE}/odom_local",
            self._on_odom,
            reliable_qos(depth=20),
        )

        # --- TF relays -----------------------------------------------------
        self.tf_pub = self.create_publisher(TFMessage, "/tf", 100)
        self.create_subscription(
            TFMessage, "/tf_airsim", self._on_tf, 100
        )

        self.tf_static_pub = self.create_publisher(
            TFMessage, "/tf_static", tf_static_qos()
        )
        self.create_subscription(
            TFMessage, "/tf_static_airsim", self._on_tf_static, tf_static_qos()
        )

        # Status heartbeat every 5s
        self.create_timer(5.0, self._log_status)

        self.get_logger().info(
            f"ue5_frame_adapter ready: bridging AirSim /airsim_node/{VEHICLE}/* "
            "to Gazebo contract"
        )

    # --- Sensor callbacks --------------------------------------------------

    def _on_lidar(self, msg: PointCloud2) -> None:
        msg.header.frame_id = "lidar_link"
        self.lidar_pub.publish(msg)
        self._lidar_count += 1

    def _on_forward_image(self, msg: Image) -> None:
        msg.header.frame_id = "camera_forward_link"
        self.cam_fwd_pub.publish(msg)
        self._fwd_count += 1

    def _on_down_image(self, msg: Image) -> None:
        msg.header.frame_id = "camera_down_link"
        self.cam_down_pub.publish(msg)
        self._down_count += 1

    def _on_odom(self, msg: Odometry) -> None:
        msg.header.frame_id = "odom"
        msg.child_frame_id = "base_link"
        self.odom_pub.publish(msg)

    # --- TF callbacks ------------------------------------------------------

    def _rewrite_and_filter(
        self,
        msg: TFMessage,
        allowed_edges: set[tuple[str, str]],
    ) -> TFMessage:
        out = TFMessage()
        for t in msg.transforms:
            edge = (t.header.frame_id, t.child_frame_id)
            if edge not in allowed_edges:
                if edge not in self._tf_dropped_edges:
                    self._tf_dropped_edges.add(edge)
                continue
            t2 = deepcopy(t)
            t2.header.frame_id = FRAME_MAP.get(t.header.frame_id, t.header.frame_id)
            t2.child_frame_id = FRAME_MAP.get(t.child_frame_id, t.child_frame_id)
            out.transforms.append(t2)
        return out

    def _on_tf(self, msg: TFMessage) -> None:
        out = self._rewrite_and_filter(msg, DYNAMIC_TF_EDGES_TO_FORWARD)
        if out.transforms:
            self.tf_pub.publish(out)
            self._tf_count += len(out.transforms)

    def _on_tf_static(self, msg: TFMessage) -> None:
        out = self._rewrite_and_filter(msg, STATIC_TF_EDGES_TO_FORWARD)
        if out.transforms:
            self.tf_static_pub.publish(out)

    # --- Diagnostics -------------------------------------------------------

    def _log_status(self) -> None:
        self.get_logger().info(
            f"[relay 5s] lidar={self._lidar_count} fwd={self._fwd_count} "
            f"down={self._down_count} tf={self._tf_count} | "
            f"dropped_edges={len(self._tf_dropped_edges)}"
        )
        self._lidar_count = 0
        self._fwd_count = 0
        self._down_count = 0
        self._tf_count = 0


def main() -> None:
    rclpy.init()
    node = UE5FrameAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
