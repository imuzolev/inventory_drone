#!/usr/bin/env python3
# Copyright 2024 Drone New Method Project
# SPDX-License-Identifier: Apache-2.0

"""
KPI Recorder Node (Task D.4)

Aggregates mission-level metrics from barcode scanning:
- Tracks all barcode detections during a mission
- Records slot-level KPIs (via SlotKPI from barcode_scanner)
- Publishes mission-level aggregates (/drone/telemetry/kpi)
- Writes comprehensive mission CSV for F.1-F.2 analysis

Data flow:
  barcode_scanner_node → /drone/perception/barcode/detections
                      → /drone/perception/barcode/scan_quality
                      ↓
           kpi_recorder_node (collects, aggregates)
                      ↓
  /drone/telemetry/kpi (mission metrics published)
  kpi/mission_YYYYMMDD_HHMMSS.csv (mission CSV written)
"""

import csv
import json
import os
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path
from typing import Optional

import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from std_msgs.msg import String, Float32
from geometry_msgs.msg import PoseWithCovarianceStamped


@dataclass
class MissionKPI:
    """Mission-level aggregated metrics."""
    mission_id: str
    start_time: str
    end_time: Optional[str] = None
    duration_sec: float = 0.0

    # Barcode scanning metrics
    total_slots_attempted: int = 0
    total_slots_success: int = 0
    success_rate: float = 0.0

    total_detections: int = 0
    unique_barcodes: int = 0
    l_slots_success: int = 0
    r_slots_success: int = 0

    avg_confidence: float = 0.0
    avg_attempts_per_slot: float = 0.0
    avg_time_per_slot_sec: float = 0.0

    # Navigation metrics
    nav2_distance_traveled_m: float = 0.0
    rack_following_distance_m: float = 0.0
    total_distance_m: float = 0.0

    # Status
    mission_status: str = "IN_PROGRESS"  # IN_PROGRESS, SUCCESS, FAILED, INCOMPLETE


class KPIRecorder(Node):
    """Records and aggregates mission KPIs."""

    def __init__(self):
        super().__init__('kpi_recorder_node')

        # Parameters
        self.declare_parameter('output_dir', '/tmp/Drone_new_method/kpi')

        # Mission tracking
        self._mission_id = datetime.now().strftime("%Y%m%d_%H%M%S")
        self._mission_start = datetime.now()
        self._mission_kpi = MissionKPI(
            mission_id=self._mission_id,
            start_time=self._mission_start.isoformat(),
        )

        # CSV writer
        self._csv_writer: Optional[csv.DictWriter] = None
        self._csv_file: Optional[object] = None
        self._csv_path = self._init_csv()

        # Statistics
        self._slot_confidences = []
        self._slot_attempts = []
        self._slot_times = []
        self._detected_barcodes = set()

        # Position tracking for distance
        self._last_position = (0.0, 0.0, 0.0)
        self._nav2_distance = 0.0
        self._rack_distance = 0.0
        self._current_mode = "IDLE"  # IDLE, TRANSIT_TO_AISLE, RACK_FOLLOWING, EXIT_ZONE

        # Guard: only finalize on DONE after aisle traversal has started
        self._rack_following_started = False

        # Setup subscriptions
        self.create_subscription(
            String,
            '/drone/perception/barcode/detections',
            self._on_barcode_detection,
            qos_profile=QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
        )

        self.create_subscription(
            Float32,
            '/drone/perception/barcode/scan_quality',
            self._on_scan_quality,
            qos_profile=QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE),
        )

        self.create_subscription(
            String,
            '/drone/control/aisle_entry_controller/status',
            self._on_aisle_entry_status,
            qos_profile=QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE),
        )

        self.create_subscription(
            PoseWithCovarianceStamped,
            '/drone/slam/pose',
            self._on_slam_pose,
            qos_profile=QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT),
        )

        self.create_subscription(
            String,
            '/drone/perception/barcode/status',
            self._on_scan_policy_status,
            qos_profile=QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE),
        )

        self.create_subscription(
            String,
            '/drone/perception/barcode/slot_result',
            self._on_slot_result,
            qos_profile=QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
        )

        # Setup publishers
        self._kpi_pub = self.create_publisher(
            String,
            '/drone/telemetry/kpi',
            qos_profile=QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )

        # Status publisher
        self._status_pub = self.create_publisher(
            String,
            '/drone/telemetry/kpi_recorder/status',
            qos_profile=QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
        )

        # Timer for periodic updates
        self.create_timer(2.0, self._publish_kpi_update)

        self._publish_status("INITIALIZED")
        self.get_logger().info(
            f"KPIRecorder initialized — mission_id={self._mission_id}, "
            f"csv={self._csv_path}"
        )

    def _init_csv(self) -> str:
        """Initialize CSV writer for mission metrics."""
        kpi_dir = Path(self.get_parameter('output_dir').get_parameter_value().string_value)
        kpi_dir.mkdir(parents=True, exist_ok=True)

        csv_path = kpi_dir / f"mission_{self._mission_id}.csv"
        self._csv_file = open(csv_path, 'w', newline='')
        fieldnames = [f.name for f in MissionKPI.__dataclass_fields__.values()]
        self._csv_writer = csv.DictWriter(self._csv_file, fieldnames=fieldnames)
        self._csv_writer.writeheader()
        self._csv_file.flush()

        return str(csv_path)

    def _on_barcode_detection(self, msg: String):
        """Process raw barcode detection — only track unique barcodes and count."""
        try:
            parts = msg.data.split('|')
            if len(parts) >= 3:
                barcode_value = parts[1]

                self._mission_kpi.total_detections += 1
                self._detected_barcodes.add(barcode_value)

        except (ValueError, IndexError) as e:
            self.get_logger().warn(f"Failed to parse detection: {msg.data} ({e})")

    def _on_scan_quality(self, msg: Float32):
        """Track scan quality metric (logged only, not mixed into slot-level avg)."""
        pass  # Per-frame quality is noise; slot-level confidence comes from _on_slot_result

    def _on_aisle_entry_status(self, msg: String):
        """Track mode changes for distance calculation."""
        self._current_mode = msg.data
        if msg.data == "RACK_FOLLOWING":
            self._rack_following_started = True

    def _on_scan_policy_status(self, msg: String):
        """Finalize mission when scan policy reports DONE."""
        if (msg.data == "DONE"
                and self._mission_kpi.mission_status == "IN_PROGRESS"
                and self._rack_following_started):
            self.get_logger().info("Scan policy DONE received — finalizing mission KPI")
            self.mission_complete()

    def _on_slot_result(self, msg: String):
        """Track per-side slot success counts from scan_policy_fsm slot_result events.

        This is the SOLE source of truth for slot-level KPIs (not raw detections).
        """
        try:
            data = json.loads(msg.data)
            slot_id: str = data.get("slot_id", "")
            success: bool = bool(data.get("success", False))
            confidence: float = float(data.get("confidence", 0.0))
            attempt_count: int = int(data.get("attempt_count", 1))
            time_spent_sec: float = float(data.get("time_spent_sec", 0.0))
            side = slot_id.split("_")[0] if "_" in slot_id else ""

            self._mission_kpi.total_slots_attempted += 1
            self._slot_confidences.append(confidence)
            self._slot_attempts.append(attempt_count)
            self._slot_times.append(time_spent_sec)

            if success:
                self._mission_kpi.total_slots_success += 1
                if side == "L":
                    self._mission_kpi.l_slots_success += 1
                elif side == "R":
                    self._mission_kpi.r_slots_success += 1
        except (json.JSONDecodeError, TypeError, IndexError) as e:
            self.get_logger().warn(f"Failed to parse slot_result: {msg.data} ({e})")

    def _on_slam_pose(self, msg: PoseWithCovarianceStamped):
        """Track position for distance traveled."""
        current_pos = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            msg.pose.pose.position.z,
        )

        # Calculate distance increment
        if self._last_position != (0.0, 0.0, 0.0):
            dx = current_pos[0] - self._last_position[0]
            dy = current_pos[1] - self._last_position[1]
            dz = current_pos[2] - self._last_position[2]

            distance = (dx**2 + dy**2 + dz**2) ** 0.5

            if self._current_mode == "TRANSIT_TO_AISLE":
                self._nav2_distance += distance
            elif self._current_mode == "RACK_FOLLOWING":
                self._rack_distance += distance

            self._mission_kpi.nav2_distance_traveled_m = self._nav2_distance
            self._mission_kpi.rack_following_distance_m = self._rack_distance
            self._mission_kpi.total_distance_m = self._nav2_distance + self._rack_distance

        self._last_position = current_pos

    def _publish_kpi_update(self):
        """Publish current KPI aggregates."""
        # Update duration
        elapsed = (datetime.now() - self._mission_start).total_seconds()
        self._mission_kpi.duration_sec = elapsed

        # Update averages
        if self._slot_confidences:
            self._mission_kpi.avg_confidence = sum(self._slot_confidences) / len(
                self._slot_confidences
            )

        if self._mission_kpi.total_slots_attempted > 0:
            if self._slot_attempts:
                self._mission_kpi.avg_attempts_per_slot = sum(
                    self._slot_attempts
                ) / len(self._slot_attempts)
            if self._slot_times:
                self._mission_kpi.avg_time_per_slot_sec = sum(
                    self._slot_times
                ) / len(self._slot_times)

        # Calculate success rate
        if self._mission_kpi.total_slots_attempted > 0:
            self._mission_kpi.success_rate = (
                self._mission_kpi.total_slots_success
                / self._mission_kpi.total_slots_attempted
            )

        self._mission_kpi.unique_barcodes = len(self._detected_barcodes)

        # Publish as String (JSON-like format)
        kpi_msg = String()
        kpi_msg.data = str(self._mission_kpi)
        self._kpi_pub.publish(kpi_msg)

    def _publish_status(self, status: str):
        """Publish status message."""
        msg = String()
        msg.data = status
        self._status_pub.publish(msg)

    def mission_complete(self, publish: bool = True):
        """Call when mission ends to finalize metrics."""
        self._mission_kpi.end_time = datetime.now().isoformat()
        self._mission_kpi.mission_status = "SUCCESS"

        # Write final row to CSV (always, even on shutdown)
        if self._csv_writer:
            self._csv_writer.writerow(asdict(self._mission_kpi))
            self._csv_file.flush()
            self._csv_file.close()

        self.get_logger().info(
            f"Mission complete — success_rate={self._mission_kpi.success_rate:.1%}, "
            f"L_success={self._mission_kpi.l_slots_success}, "
            f"R_success={self._mission_kpi.r_slots_success}, "
            f"distance={self._mission_kpi.total_distance_m:.1f}m, "
            f"csv={self._csv_path}"
        )

        if publish:
            self._publish_status("MISSION_COMPLETE")


def main(args=None):
    """Main entry point."""
    rclpy.init(args=args)
    node = KPIRecorder()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        if node._mission_kpi.mission_status == "IN_PROGRESS":
            node.mission_complete(publish=False)
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
