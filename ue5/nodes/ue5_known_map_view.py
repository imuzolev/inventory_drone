#!/usr/bin/env python3
"""UE5 Known-map view — нейтральная сетка + живая позиция дрона.

Gazebo-версия (scripts/known_map_view.py) рисует захардкоженный план
simple_room — в UE5 (factory.umap) это чужая карта и путает оператора.
Здесь вместо плана — метрическая сетка 1 м с осями, точкой старта (DOCK)
и той же геометрией пикселей (MAP_RANGE=7.5, 40 px/м), чтобы клик-навигация
в presentation_viewer.py работала без изменений.

Публикует sensor_msgs/Image на /drone/known_map_view (контракт viewer'а).
"""
from __future__ import annotations

import math
import os
import sys

# Переиспользуем иконку дрона и хелперы из Gazebo-версии.
sys.path.insert(0, os.path.join(
    os.path.dirname(os.path.abspath(__file__)), os.pardir, os.pardir, "scripts"
))

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from known_map_view import (  # noqa: E402
    IMG_SIZE,
    MAP_RANGE,
    PX_PER_M,
    load_drone_icon,
    m2px,
    overlay_icon,
    w2px,
)
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

C_BG = (25, 22, 18)
C_FLOOR = (45, 42, 38)
C_GRID = (60, 57, 52)
C_GRID_MAJOR = (85, 80, 74)
C_AXIS = (110, 105, 98)
C_DOCK = (80, 180, 80)
C_TRAIL = (120, 100, 50)
C_TEXT = (140, 135, 128)


def build_static_map() -> np.ndarray:
    img = np.full((IMG_SIZE, IMG_SIZE, 3), C_BG, dtype=np.uint8)
    x1, y1 = w2px(-MAP_RANGE, MAP_RANGE)
    x2, y2 = w2px(MAP_RANGE, -MAP_RANGE)
    cv2.rectangle(img, (x1, y1), (x2, y2), C_FLOOR, -1)

    # 1-метровая сетка, каждые 5 м — ярче
    for m in range(-int(MAP_RANGE), int(MAP_RANGE) + 1):
        c = C_GRID_MAJOR if m % 5 == 0 else C_GRID
        px, _ = w2px(float(m), 0.0)
        cv2.line(img, (px, 0), (px, IMG_SIZE), c, 1)
        _, py = w2px(0.0, float(m))
        cv2.line(img, (0, py), (IMG_SIZE, py), c, 1)

    # Оси через (0,0)
    px0, py0 = w2px(0.0, 0.0)
    cv2.line(img, (px0, 0), (px0, IMG_SIZE), C_AXIS, 1)
    cv2.line(img, (0, py0), (IMG_SIZE, py0), C_AXIS, 1)

    # Старт/док в (0,0) — миссии берут home из первой TF-позиции (спавн)
    cv2.circle(img, (px0, py0), m2px(0.35), C_DOCK, 2, cv2.LINE_AA)
    font = cv2.FONT_HERSHEY_SIMPLEX
    cv2.putText(img, "DOCK", (px0 + 8, py0 - 8), font, 0.35,
                (100, 200, 100), 1, cv2.LINE_AA)
    cv2.putText(img, "UE5 factory (grid 1m)", (10, IMG_SIZE - 10), font, 0.4,
                C_TEXT, 1, cv2.LINE_AA)
    return img


class UE5KnownMapView(Node):
    def __init__(self) -> None:
        super().__init__("known_map_view")
        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        qos = QoSProfile(depth=1)
        qos.reliability = QoSReliabilityPolicy.RELIABLE
        qos.durability = QoSDurabilityPolicy.VOLATILE
        self.pub = self.create_publisher(Image, "/drone/known_map_view", qos)

        self.static_map = build_static_map()
        self.icon_bgr, self.icon_alpha = load_drone_icon(m2px(1.0))
        self.trail: list[tuple[int, int]] = []

        self.create_timer(0.1, self._tick)  # 10 Hz
        self.get_logger().info(
            f"ue5_known_map_view: {IMG_SIZE}x{IMG_SIZE}px grid, {PX_PER_M}px/m"
        )

    def _tick(self) -> None:
        try:
            t = self.tf_buffer.lookup_transform(
                "map", "base_link", rclpy.time.Time()
            )
            dx = t.transform.translation.x
            dy = t.transform.translation.y
            q = t.transform.rotation
            siny = 2.0 * (q.w * q.z + q.x * q.y)
            cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            yaw = math.atan2(siny, cosy)
            has_pose = True
        except TransformException:
            dx, dy, yaw = 0.0, 0.0, 0.0
            has_pose = False

        frame = self.static_map.copy()
        if has_pose:
            px, py = w2px(dx, dy)
            if not self.trail or self.trail[-1] != (px, py):
                self.trail.append((px, py))
            if len(self.trail) > 1:
                pts = np.array(self.trail, dtype=np.int32)
                cv2.polylines(frame, [pts], False, C_TRAIL, 2, cv2.LINE_AA)
            overlay_icon(frame, self.icon_bgr, self.icon_alpha, px, py, yaw)

        msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        self.pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = UE5KnownMapView()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
