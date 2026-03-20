#!/usr/bin/env python3
"""C.4 — Verify camera → ZXing → /drone/perception/barcode/detections.

Publishes synthetic camera frames (PNG from warehouse textures) to
`/drone/camera/image_raw` and waits for a non-empty `barcode_value` on
`/drone/perception/barcode/detections` (JSON in std_msgs/String).

Requires `barcode_scanner_node` running (ZXing enabled). Does not require Gazebo;
for field validation with a real drone, position manually and use
`ros2 topic echo /drone/perception/barcode/detections`.

Usage:
  # Terminal A: ros2 run barcode_scanner barcode_scanner_node
  # Terminal B: python3 scripts/test_barcode_pipeline_c4.py
"""

from __future__ import annotations

import argparse
import json
import sys
import threading
import time
from pathlib import Path
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

try:
    import cv2  # type: ignore[import-untyped]
except ImportError as exc:
    raise SystemExit(
        "OpenCV (cv2) required: sudo apt install python3-opencv (ROS 2 env)"
    ) from exc

# Defaults — match ros2_conventions / barcode_scanner_params.yaml
DEFAULT_CAMERA_TOPIC = "/drone/camera/image_raw"
DEFAULT_DET_TOPIC = "/drone/perception/barcode/detections"
DEFAULT_FRAME_ID = "camera_link"


class BarcodePipelineTester(Node):
    def __init__(
        self,
        *,
        png_path: Path,
        camera_topic: str,
        det_topic: str,
        pub_hz: float,
        frame_id: str,
    ) -> None:
        super().__init__("barcode_pipeline_c4_tester")

        self._png_path = png_path
        self._pub_hz = pub_hz
        self._frame_id = frame_id

        img_bgr = cv2.imread(str(png_path), cv2.IMREAD_COLOR)
        if img_bgr is None:
            raise RuntimeError(f"Failed to read image: {png_path}")

        self._height, self._width = img_bgr.shape[:2]
        self._step = img_bgr.shape[1] * 3
        self._img_bytes = img_bgr.tobytes()

        sensor_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )
        det_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )

        self._pub = self.create_publisher(Image, camera_topic, sensor_qos)
        self._det_sub = self.create_subscription(
            String, det_topic, self._on_detection, det_qos
        )

        period = 1.0 / pub_hz if pub_hz > 0 else 0.1
        self._timer = self.create_timer(period, self._publish_frame)

        self._lock = threading.Lock()
        self._decoded_value: Optional[str] = None
        self._last_raw: Optional[str] = None

        self.get_logger().info(
            f"C4 tester: publishing {self._width}x{self._height} bgr8 @ {pub_hz}Hz "
            f"→ {camera_topic}; listening on {det_topic}"
        )

    def _publish_frame(self) -> None:
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._frame_id
        msg.height = self._height
        msg.width = self._width
        msg.encoding = "bgr8"
        msg.is_bigendian = 0
        msg.step = self._step
        msg.data = self._img_bytes
        self._pub.publish(msg)

    def _on_detection(self, msg: String) -> None:
        raw = msg.data.strip()
        with self._lock:
            self._last_raw = raw
        if not raw:
            return
        try:
            data = json.loads(raw)
        except json.JSONDecodeError:
            return
        val = data.get("barcode_value")
        if isinstance(val, str) and len(val) > 0:
            with self._lock:
                if self._decoded_value is None:
                    self._decoded_value = val

    def wait_for_barcode(self, timeout_sec: float) -> Optional[str]:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            with self._lock:
                if self._decoded_value is not None:
                    return self._decoded_value
            time.sleep(0.02)
        with self._lock:
            return self._decoded_value


def default_png_path() -> Path:
    repo = Path(__file__).resolve().parent.parent
    return repo / "simulation" / "models" / "barcodes" / "textures" / "barcode_L_01_1.png"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--png",
        type=Path,
        default=default_png_path(),
        help="Path to QR PNG (default: warehouse texture barcode_L_01_1.png)",
    )
    parser.add_argument("--timeout-sec", type=float, default=8.0)
    parser.add_argument("--pub-hz", type=float, default=10.0)
    parser.add_argument("--camera-topic", default=DEFAULT_CAMERA_TOPIC)
    parser.add_argument("--det-topic", default=DEFAULT_DET_TOPIC)
    parser.add_argument("--frame-id", default=DEFAULT_FRAME_ID)
    args = parser.parse_args()

    if not args.png.is_file():
        print(
            f"ERROR: PNG not found: {args.png}\n"
            "Run: python3 scripts/generate_barcodes.py",
            file=sys.stderr,
        )
        sys.exit(2)

    rclpy.init()
    node: Optional[BarcodePipelineTester] = None
    try:
        node = BarcodePipelineTester(
            png_path=args.png,
            camera_topic=args.camera_topic,
            det_topic=args.det_topic,
            pub_hz=args.pub_hz,
            frame_id=args.frame_id,
        )
    except RuntimeError as e:
        print(f"ERROR: {e}", file=sys.stderr)
        sys.exit(2)

    assert node is not None
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    value = node.wait_for_barcode(args.timeout_sec)

    with node._lock:
        last_raw = node._last_raw

    node.destroy_node()
    rclpy.shutdown()

    print()
    print("=" * 60)
    print("C.4  BARCODE PIPELINE (camera → ZXing → detections)")
    print("=" * 60)
    if last_raw:
        preview = last_raw if len(last_raw) < 200 else last_raw[:197] + "..."
        print(f"  Last message on detections (preview): {preview}")
    else:
        print("  Last message on detections: (none received)")

    if value:
        print(f"  Decoded barcode_value: {value!r}")
        print()
        print("  ✓  PASS — non-empty barcode_value on /drone/perception/barcode/detections")
        sys.exit(0)

    print()
    print("  ✗  FAIL — no decoded barcode_value within timeout")
    print("     Ensure barcode_scanner_node is running with ZXing (HAS_ZXING).")
    sys.exit(1)


if __name__ == "__main__":
    main()
