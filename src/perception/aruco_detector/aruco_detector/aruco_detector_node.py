#!/usr/bin/env python3
"""ArUco detector node for precision landing on the dock marker.

Subscribes to a downward-facing monocular camera, detects the target ArUco
marker, runs PnP against the camera intrinsics, and publishes the marker
pose relative to the camera optical frame.

Topics:
  in  : <image_topic>       sensor_msgs/Image
        <info_topic>        sensor_msgs/CameraInfo  (required for intrinsics)
  out : /drone/perception/aruco/pose     geometry_msgs/PoseStamped
        /drone/perception/aruco/detected std_msgs/Bool
        /drone/perception/aruco/status   std_msgs/String  (OK/DEGRADED/FAILED)

Pose frame: camera optical frame (`camera_frame` param).
x = right in image, y = down, z = forward into scene.
For a down-facing camera that means: x,y are lateral offsets in the camera's
image plane, z is the distance from lens to marker (≈ altitude above dock).
"""
from __future__ import annotations

from typing import Optional

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String

# Map a small whitelist of DICT_* names to OpenCV enums (cv2.aruco.DICT_*).
_DICT_ENUMS = {
    0: cv2.aruco.DICT_4X4_50,
    1: cv2.aruco.DICT_4X4_100,
    2: cv2.aruco.DICT_4X4_250,
    3: cv2.aruco.DICT_4X4_1000,
    4: cv2.aruco.DICT_5X5_50,
    5: cv2.aruco.DICT_5X5_100,
    10: cv2.aruco.DICT_6X6_50,
    16: cv2.aruco.DICT_APRILTAG_36h11,
}


def _get_detector(dict_enum: int):
    aruco = cv2.aruco
    if hasattr(aruco, "ArucoDetector"):
        dictionary = aruco.getPredefinedDictionary(dict_enum)
        params = aruco.DetectorParameters()
        return ("new", aruco.ArucoDetector(dictionary, params))
    # Fallback for OpenCV < 4.7
    dictionary = aruco.Dictionary_get(dict_enum)
    params = aruco.DetectorParameters_create()
    return ("old", (dictionary, params))


class ArucoDetectorNode(Node):
    def __init__(self) -> None:
        super().__init__("aruco_detector_node")

        self.declare_parameter("dictionary_id", 0)
        self.declare_parameter("target_id", 0)
        self.declare_parameter("marker_size_m", 0.375)
        self.declare_parameter("image_topic", "/drone/camera/down/image_raw")
        self.declare_parameter("info_topic", "/drone/camera/down/camera_info")
        self.declare_parameter("camera_frame", "camera_down_link")
        self.declare_parameter("publish_rate_hz", 0.0)

        dict_id = int(self.get_parameter("dictionary_id").value)
        self._target_id = int(self.get_parameter("target_id").value)
        self._marker_size = float(self.get_parameter("marker_size_m").value)
        self._camera_frame = str(self.get_parameter("camera_frame").value)
        self._min_period = 0.0
        rate = float(self.get_parameter("publish_rate_hz").value)
        if rate > 0.0:
            self._min_period = 1.0 / rate

        dict_enum = _DICT_ENUMS.get(dict_id, cv2.aruco.DICT_4X4_50)
        self._api, self._detector = _get_detector(dict_enum)

        self._bridge = CvBridge()
        self._K: Optional[np.ndarray] = None
        self._D: Optional[np.ndarray] = None
        self._last_pub_t = 0.0

        image_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
        )
        info_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
        )

        self.create_subscription(
            Image, str(self.get_parameter("image_topic").value),
            self._on_image, image_qos,
        )
        self.create_subscription(
            CameraInfo, str(self.get_parameter("info_topic").value),
            self._on_info, info_qos,
        )

        self._pub_pose = self.create_publisher(
            PoseStamped, "/drone/perception/aruco/pose", 10)
        self._pub_detected = self.create_publisher(
            Bool, "/drone/perception/aruco/detected", 10)
        self._pub_status = self.create_publisher(
            String, "/drone/perception/aruco/status", 10)

        self._status_timer = self.create_timer(1.0, self._publish_status)
        self.get_logger().info(
            f"aruco_detector started: dict={dict_id} target_id={self._target_id} "
            f"size={self._marker_size:.3f}m api={self._api}"
        )

    # ---- callbacks ----
    def _on_info(self, msg: CameraInfo) -> None:
        self._K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self._D = np.array(msg.d, dtype=np.float64).reshape(-1)
        if self._D.size == 0:
            self._D = np.zeros(5, dtype=np.float64)

    def _publish_status(self) -> None:
        msg = String()
        if self._K is None:
            msg.data = "DEGRADED: waiting for camera_info"
        else:
            msg.data = "OK"
        self._pub_status.publish(msg)

    def _detect(self, gray: np.ndarray):
        if self._api == "new":
            corners, ids, _ = self._detector.detectMarkers(gray)
        else:
            dictionary, params = self._detector
            corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary,
                                                     parameters=params)
        return corners, ids

    def _on_image(self, msg: Image) -> None:
        if self._K is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self._min_period > 0.0 and (now - self._last_pub_t) < self._min_period:
            return

        try:
            frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.get_logger().warn(f"cv_bridge failed: {e}")
            return
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        corners, ids = self._detect(gray)
        if ids is None or len(ids) == 0:
            self._pub_detected.publish(Bool(data=False))
            return

        # Find the target id
        hit = None
        for i, mid in enumerate(ids.flatten().tolist()):
            if mid == self._target_id:
                hit = i
                break
        if hit is None:
            self._pub_detected.publish(Bool(data=False))
            return

        # Marker corners in object frame (origin at centre, z=0).
        s = self._marker_size / 2.0
        obj = np.array([
            [-s,  s, 0.0],
            [ s,  s, 0.0],
            [ s, -s, 0.0],
            [-s, -s, 0.0],
        ], dtype=np.float64)
        img = corners[hit].reshape(-1, 2).astype(np.float64)

        ok, rvec, tvec = cv2.solvePnP(
            obj, img, self._K, self._D, flags=cv2.SOLVEPNP_IPPE_SQUARE
        )
        if not ok:
            self._pub_detected.publish(Bool(data=False))
            return

        # rvec -> quaternion
        R, _ = cv2.Rodrigues(rvec)
        qw, qx, qy, qz = _rot_to_quat(R)

        pose = PoseStamped()
        pose.header.stamp = msg.header.stamp
        pose.header.frame_id = self._camera_frame
        pose.pose.position.x = float(tvec[0])
        pose.pose.position.y = float(tvec[1])
        pose.pose.position.z = float(tvec[2])
        pose.pose.orientation.w = qw
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        self._pub_pose.publish(pose)
        self._pub_detected.publish(Bool(data=True))
        self._last_pub_t = now


def _rot_to_quat(R: np.ndarray):
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0.0:
        s = 0.5 / np.sqrt(tr + 1.0)
        w = 0.25 / s
        x = (R[2, 1] - R[1, 2]) * s
        y = (R[0, 2] - R[2, 0]) * s
        z = (R[1, 0] - R[0, 1]) * s
    elif (R[0, 0] > R[1, 1]) and (R[0, 0] > R[2, 2]):
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return float(w), float(x), float(y), float(z)


def main() -> int:
    rclpy.init()
    node = ArucoDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
