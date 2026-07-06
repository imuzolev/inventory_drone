#!/usr/bin/env python3
"""viz_pusher — бортовой TCP-пушер визуализации (UE5-контур, план S6).

Паттерн interceptor (frame_pusher.py → ue5_camera_viewer.py): все GUI-окна
уезжают из WSL на Windows. Эта rclpy-нода подписывается на уже существующие
топики и толкает JPEG/PNG + JSON-статус единственному TCP-клиенту
(`ue5/scripts/ue5_viewer.py` на Windows, connect 127.0.0.1:9017).

Отдаёт:
  cam_f / cam_d  — JPEG кадры камер (throttle ~5 Гц)
  map            — PNG отрендеренной SLAM-карты с дроном и хвостом
                   траектории (~1 Гц) + мета origin/res для кликов
  scan           — прореженный /scan_filtered + поза (5 Гц)
  status         — поза, высота, yaw, размер карты (5 Гц)

Обратный канал (клик по карте в viewer):
  {"type": "click", "wx": <м>, "wy": <м>} → PointStamped /clicked_point
  (то, что слушает goto-миссия; в explore не используется).

Протокол кадра: 4B big-endian длина JSON-заголовка, JSON, 4B длина payload,
payload. На реальном дроне меняется только IP клиента — architecture S6.
"""
from __future__ import annotations

import json
import math
import socket
import struct
import threading
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import Image, LaserScan
from tf2_ros import Buffer, TransformListener

SENSOR_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=5,
)
MAP_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)

PORT = 9017
CAM_PERIOD = 0.2       # 5 Гц на камеру
MAP_PERIOD = 1.0
STATUS_PERIOD = 0.2
TRAIL_LEN = 2000


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class VizPusher(Node):
    def __init__(self) -> None:
        super().__init__("viz_pusher")
        self._bridge = CvBridge()
        self._lock = threading.Lock()
        self._client: socket.socket | None = None

        self._last_sent = {"cam_f": 0.0, "cam_d": 0.0, "map": 0.0, "status": 0.0}
        self._map_msg: OccupancyGrid | None = None
        self._scan: LaserScan | None = None
        self._pose: tuple[float, float, float, float] | None = None  # x y z yaw
        self._trail: deque[tuple[float, float]] = deque(maxlen=TRAIL_LEN)
        self._t0 = time.monotonic()

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self, spin_thread=False)

        self.create_subscription(
            Image, "/drone/camera/forward/image_raw",
            lambda m: self._on_cam(m, "cam_f"), SENSOR_QOS,
        )
        self.create_subscription(
            Image, "/drone/camera/down/image_raw",
            lambda m: self._on_cam(m, "cam_d"), SENSOR_QOS,
        )
        self.create_subscription(OccupancyGrid, "/map", self._on_map, MAP_QOS)
        self.create_subscription(LaserScan, "/scan_filtered", self._on_scan, SENSOR_QOS)

        self._click_pub = self.create_publisher(PointStamped, "/clicked_point", 10)

        self.create_timer(0.1, self._poll_tf)
        self.create_timer(STATUS_PERIOD, self._push_status_scan)
        self.create_timer(MAP_PERIOD, self._push_map)

        threading.Thread(target=self._server_loop, daemon=True).start()
        self.get_logger().info(f"viz_pusher: TCP server on 0.0.0.0:{PORT}")

    # ---------------------------------------------------------------- TCP --
    def _server_loop(self) -> None:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("0.0.0.0", PORT))
        srv.listen(1)
        while True:
            conn, addr = srv.accept()
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.get_logger().info(f"viewer connected: {addr}")
            with self._lock:
                old = self._client
                self._client = conn
            if old is not None:
                try:
                    old.close()
                except OSError:
                    pass
            threading.Thread(
                target=self._client_rx_loop, args=(conn,), daemon=True
            ).start()

    def _client_rx_loop(self, conn: socket.socket) -> None:
        buf = b""
        try:
            while True:
                data = conn.recv(4096)
                if not data:
                    break
                buf += data
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    self._handle_client_msg(line)
        except OSError:
            pass
        with self._lock:
            if self._client is conn:
                self._client = None
        self.get_logger().info("viewer disconnected")

    def _handle_client_msg(self, line: bytes) -> None:
        try:
            msg = json.loads(line.decode("utf-8"))
        except (ValueError, UnicodeDecodeError):
            return
        if msg.get("type") == "click":
            pt = PointStamped()
            pt.header.frame_id = "map"
            pt.header.stamp = self.get_clock().now().to_msg()
            pt.point.x = float(msg["wx"])
            pt.point.y = float(msg["wy"])
            self._click_pub.publish(pt)
            self.get_logger().info(f"click → /clicked_point ({pt.point.x:.2f}, {pt.point.y:.2f})")

    def _send(self, header: dict, payload: bytes = b"") -> None:
        with self._lock:
            conn = self._client
        if conn is None:
            return
        header["n"] = len(payload)
        hb = json.dumps(header).encode("utf-8")
        try:
            conn.sendall(struct.pack(">I", len(hb)) + hb + payload)
        except OSError:
            with self._lock:
                if self._client is conn:
                    self._client = None

    # ----------------------------------------------------------- callbacks --
    def _on_cam(self, msg: Image, kind: str) -> None:
        now = time.monotonic()
        if now - self._last_sent[kind] < CAM_PERIOD:
            return
        self._last_sent[kind] = now
        try:
            img = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception:
            return
        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            self._send({"t": kind}, jpg.tobytes())

    def _on_map(self, msg: OccupancyGrid) -> None:
        self._map_msg = msg

    def _on_scan(self, msg: LaserScan) -> None:
        self._scan = msg

    def _poll_tf(self) -> None:
        try:
            tf = self._tf_buffer.lookup_transform(
                "map", "base_link", rclpy.time.Time()
            )
        except Exception:
            return
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = _yaw_from_quat(q.x, q.y, q.z, q.w)
        self._pose = (t.x, t.y, t.z, yaw)
        if not self._trail or (
            (self._trail[-1][0] - t.x) ** 2 + (self._trail[-1][1] - t.y) ** 2 > 0.01
        ):
            self._trail.append((t.x, t.y))

    # ------------------------------------------------------------- pushers --
    def _push_status_scan(self) -> None:
        pose = self._pose
        st = {
            "t": "status",
            "up_sec": round(time.monotonic() - self._t0, 1),
        }
        if pose:
            st.update(
                x=round(pose[0], 2), y=round(pose[1], 2),
                alt=round(pose[2], 2), yaw_deg=round(math.degrees(pose[3]), 1),
            )
        m = self._map_msg
        if m is not None:
            st["map_wh_m"] = [
                round(m.info.width * m.info.resolution, 1),
                round(m.info.height * m.info.resolution, 1),
            ]
        self._send(st)

        scan = self._scan
        if scan is not None and pose is not None:
            step = max(1, len(scan.ranges) // 360)
            ranges = [
                round(r, 2) if math.isfinite(r) else -1.0
                for r in scan.ranges[::step]
            ]
            self._send(
                {
                    "t": "scan",
                    "amin": scan.angle_min,
                    "ainc": scan.angle_increment * step,
                    "rmax": scan.range_max,
                    "yaw": pose[3],
                    "ranges": ranges,
                }
            )

    def _push_map(self) -> None:
        m = self._map_msg
        if m is None:
            return
        w, h = m.info.width, m.info.height
        if w == 0 or h == 0:
            return
        grid = np.array(m.data, dtype=np.int8).reshape(h, w)
        img = np.full((h, w), 128, dtype=np.uint8)
        img[grid == 0] = 230
        img[grid > 50] = 20
        img = np.flipud(img)  # row 0 = max y
        bgr = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)

        res = m.info.resolution
        ox, oy = m.info.origin.position.x, m.info.origin.position.y

        def to_px(wx: float, wy: float) -> tuple[int, int]:
            px = int((wx - ox) / res)
            py = h - 1 - int((wy - oy) / res)
            return px, py

        for tx, ty in self._trail:
            px, py = to_px(tx, ty)
            if 0 <= px < w and 0 <= py < h:
                bgr[py, px] = (180, 120, 30)
        if self._pose:
            px, py = to_px(self._pose[0], self._pose[1])
            if 0 <= px < w and 0 <= py < h:
                cv2.circle(bgr, (px, py), max(2, int(0.15 / res)), (0, 0, 220), -1)
                yaw = self._pose[3]
                tip = (
                    px + int(math.cos(yaw) * 0.5 / res),
                    py - int(math.sin(yaw) * 0.5 / res),
                )
                cv2.line(bgr, (px, py), tip, (0, 0, 220), 1)

        ok, png = cv2.imencode(".png", bgr)
        if ok:
            self._send(
                {
                    "t": "map",
                    "ox": ox, "oy": oy, "res": res, "w": w, "h": h,
                },
                png.tobytes(),
            )


def main() -> None:
    rclpy.init()
    node = VizPusher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
