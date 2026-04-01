#!/usr/bin/env python3
# Copyright 2024 Drone New Method Project
# SPDX-License-Identifier: Apache-2.0

"""
Aisle Entry Controller Node (D.3)

Coordinates handover between Nav2 (global transit) and RackFollower (aisle traversal).

State machine:
  1. TRANSIT_TO_AISLE — Nav2 drives to aisle entry point
  2. ENTRY_ZONE — in 1.5m buffer, transitioning to rack-following
  3. RACK_FOLLOWING — active wall-following mode
  4. EXIT_ZONE — leaving aisle, transitioning back to Nav2
  5. RETURN_TO_DOCK — Nav2 resume for return

Handover logic:
  - Entry: cancel Nav2 → activate RackFollower → wait stable → switch priority
  - Exit: deactivate RackFollower → resume Nav2 → switch priority back
"""

import math
from enum import Enum
from dataclasses import dataclass
from typing import Optional
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup

from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped, Twist
from std_msgs.msg import String, Float32, Bool
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus


class State(Enum):
    """FSM state for aisle entry/exit handover."""
    IDLE = 0
    TRANSIT_TO_AISLE = 1        # Nav2 driving to entry zone
    ENTRY_ZONE = 2              # in buffer, preparing for rack-follow
    RACK_FOLLOWING = 3          # active wall-following mode
    EXIT_ZONE = 4               # leaving aisle
    RETURN_TO_DOCK = 5          # nav2 resume for return
    ERROR = 6


@dataclass
class Position:
    """Drone position in map frame."""
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    timestamp: float = 0.0


@dataclass
class StableStateMonitor:
    """Tracks when a condition stays stable for duration_sec."""
    threshold: float
    duration_sec: float
    satisfied: bool = False
    start_time: Optional[float] = None

    def update(self, value: float, current_time: float) -> bool:
        """
        Update monitor with new value.
        Returns True if condition has been satisfied for duration_sec.
        """
        if abs(value) < self.threshold:
            if not self.satisfied:
                self.satisfied = True
                self.start_time = current_time
            elif current_time - self.start_time >= self.duration_sec:
                return True
        else:
            self.satisfied = False
            self.start_time = None

        return False

    def reset(self):
        """Reset monitor."""
        self.satisfied = False
        self.start_time = None


class AisleEntryController(Node):
    """Main controller node."""

    def __init__(self):
        super().__init__('aisle_entry_controller_node')

        # Load parameters
        self._load_parameters()

        # State machine
        self._state = State.IDLE
        self._position = Position()
        self._lateral_error: float = float('inf')
        self._rack_follower_healthy = False
        self._scan_policy_ready = False

        # Monitoring
        self._stable_monitor = StableStateMonitor(
            threshold=self.lateral_error_threshold,
            duration_sec=self.stable_duration_sec,
        )
        self._entry_zone_entry_time: Optional[float] = None

        # Nav2 action client
        self._nav2_action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._nav2_goal_handle = None
        self._return_goal_sent = False
        self._mission_complete = False

        # Create callback groups
        self._sensor_cb_group = MutuallyExclusiveCallbackGroup()
        self._control_cb_group = ReentrantCallbackGroup()

        # Subscribers
        self.create_subscription(
            PoseWithCovarianceStamped,
            self.declare_parameter('slam_pose_topic', '/drone/slam/pose').value,
            self._on_slam_pose,
            qos_profile=rclpy.qos.QoSProfile(
                reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
                depth=5,
            ),
            callback_group=self._sensor_cb_group,
        )

        self.create_subscription(
            String,
            self.declare_parameter('rack_follower_status_topic',
                                   '/drone/control/rack_follower/status').value,
            self._on_rack_follower_status,
            qos_profile=rclpy.qos.QoSProfile(depth=5),
            callback_group=self._sensor_cb_group,
        )

        self.create_subscription(
            Float32,
            self.declare_parameter('lateral_error_topic',
                                   '/drone/control/rack_follower/lateral_error').value,
            self._on_lateral_error,
            qos_profile=rclpy.qos.QoSProfile(depth=5),
            callback_group=self._sensor_cb_group,
        )

        self.create_subscription(
            String,
            self.declare_parameter('scan_policy_state_topic',
                                   '/drone/perception/barcode/status').value,
            self._on_scan_policy_state,
            qos_profile=rclpy.qos.QoSProfile(depth=5),
            callback_group=self._sensor_cb_group,
        )

        # Publishers
        self._status_pub = self.create_publisher(
            String, '/drone/control/aisle_entry_controller/status', 10
        )
        self._rack_follower_enable_pub = self.create_publisher(
            Bool, '/drone/control/aisle_entry_controller/rack_follower_enable', 10
        )
        self._twist_mux_priority_pub = self.create_publisher(
            String, '/drone/control/aisle_entry_controller/mux_priority_switch', 10
        )

        # Main control loop timer
        self.create_timer(
            0.1,  # 10 Hz
            self._control_loop,
            callback_group=self._control_cb_group,
        )

        self._publish_status("INIT")
        self.get_logger().info("AisleEntryController initialized")

    def _load_parameters(self):
        """Load all parameters from YAML."""
        self.aisle_entry_x = self.declare_parameter('aisle_entry_x', -1.0).value
        self.entry_zone_depth = self.declare_parameter('entry_zone_depth', 1.5).value
        self.aisle_exit_x = self.declare_parameter('aisle_exit_x', 9.0).value

        self.lateral_error_threshold = self.declare_parameter(
            'lateral_error_threshold', 0.05
        ).value
        self.stable_duration_sec = self.declare_parameter('stable_duration_sec', 1.0).value
        self.rack_detection_required = self.declare_parameter(
            'rack_detection_required', True
        ).value

        self.entry_speed_limit = self.declare_parameter('entry_speed_limit', 0.2).value
        self.nav2_cancel_timeout_sec = self.declare_parameter(
            'nav2_cancel_timeout_sec', 5.0
        ).value

        self.nav2_priority = self.declare_parameter('nav2_priority', 10).value
        self.rack_follower_priority = self.declare_parameter(
            'rack_follower_priority', 50
        ).value

        self.entry_zone_timeout_sec = self.declare_parameter(
            'entry_zone_timeout_sec', 30.0
        ).value

        self.dock_x = self.declare_parameter('dock_x', -9.5).value
        self.dock_y = self.declare_parameter('dock_y', 0.0).value
        self.dock_z = self.declare_parameter('dock_z', 1.0).value

        self.debug_enabled = self.declare_parameter('debug_enabled', False).value

    # ========== CALLBACKS ==========

    def _on_slam_pose(self, msg: PoseWithCovarianceStamped):
        """Update drone position from SLAM."""
        self._position = Position(
            x=msg.pose.pose.position.x,
            y=msg.pose.pose.position.y,
            z=msg.pose.pose.position.z,
            timestamp=self.get_clock().now().nanoseconds / 1e9,
        )

    def _on_rack_follower_status(self, msg: String):
        """Track rack_follower health status."""
        self._rack_follower_healthy = msg.data == "OK"

    def _on_lateral_error(self, msg: Float32):
        """Track lateral error (distance to wall)."""
        self._lateral_error = msg.data

    def _on_scan_policy_state(self, msg: String):
        """Track scan policy FSM state."""
        # APPROACH, SCANNING, HOVER_SCAN, ADJUSTING, DONE, FAILED
        self._scan_policy_ready = msg.data in ("SCANNING", "HOVER_SCAN", "ADJUSTING")

    # ========== MAIN CONTROL LOOP ==========

    def _control_loop(self):
        """Main FSM control loop (10 Hz)."""
        current_time = self.get_clock().now().nanoseconds / 1e9

        try:
            if self._state == State.IDLE:
                self._handle_idle()

            elif self._state == State.TRANSIT_TO_AISLE:
                self._handle_transit_to_aisle()

            elif self._state == State.ENTRY_ZONE:
                self._handle_entry_zone(current_time)

            elif self._state == State.RACK_FOLLOWING:
                self._handle_rack_following()

            elif self._state == State.EXIT_ZONE:
                self._handle_exit_zone()

            elif self._state == State.RETURN_TO_DOCK:
                self._handle_return_to_dock()

            elif self._state == State.ERROR:
                self._handle_error()

        except Exception as e:
            self.get_logger().error(f"Control loop error: {e}")
            self._state = State.ERROR
            self._publish_status("ERROR")

    def _handle_idle(self):
        """Wait for activation signal (e.g., mission start)."""
        # For now, start automatically if position becomes available
        if abs(self._position.x) > 1e-6 or abs(self._position.y) > 1e-6:
            self._state = State.TRANSIT_TO_AISLE
            self._publish_status("TRANSIT_TO_AISLE")
            if self.debug_enabled:
                self.get_logger().info("Transitioned to TRANSIT_TO_AISLE")

    def _handle_transit_to_aisle(self):
        """
        Nav2 is driving to aisle entry.
        Monitor distance; when entering entry zone, transition to ENTRY_ZONE.
        """
        distance_to_entry = self.aisle_entry_x - self._position.x

        # Entry zone starts at (entry_x - depth)
        if distance_to_entry <= self.entry_zone_depth:
            self._state = State.ENTRY_ZONE
            self._entry_zone_entry_time = self.get_clock().now().nanoseconds / 1e9
            self._publish_status("ENTRY_ZONE")
            if self.debug_enabled:
                self.get_logger().info(
                    f"Entered entry zone (x={self._position.x:.2f}, "
                    f"distance_to_entry={distance_to_entry:.2f}m)"
                )

    def _handle_entry_zone(self, current_time: float):
        """
        In entry zone buffer (1.5m before aisle).
        Handover logic:
          1. Cancel Nav2 action
          2. Activate RackFollower
          3. Wait for stable lateral error (< 0.05m for 1 sec)
          4. Switch twist_mux priority
          5. Signal scan_policy to enter SCANNING
          6. Transition to RACK_FOLLOWING
        """
        # Check timeout
        if self._entry_zone_entry_time is not None:
            elapsed = current_time - self._entry_zone_entry_time
            if elapsed > self.entry_zone_timeout_sec:
                self.get_logger().error(
                    f"Entry zone timeout ({elapsed:.1f}s) — aborting handover"
                )
                self._state = State.ERROR
                self._publish_status("ERROR_ENTRY_TIMEOUT")
                return

        # Step 1: Cancel Nav2 (once, at entry)
        if self._nav2_goal_handle is not None and not hasattr(self, '_nav2_cancelled'):
            self._cancel_nav2_action()
            self._nav2_cancelled = True

        # Step 2: Activate RackFollower
        if not hasattr(self, '_rack_follower_activated'):
            self._activate_rack_follower()
            self._rack_follower_activated = True

        # Step 3: Wait for stable lateral error
        if self._stable_monitor.update(self._lateral_error, current_time):
            # Condition satisfied: error < threshold for duration_sec
            self._state = State.RACK_FOLLOWING
            self._publish_status("RACK_FOLLOWING")
            self._switch_twist_mux_priority("rack_follower")

            # Signal scan policy to start
            self._signal_scan_policy_start()

            if self.debug_enabled:
                self.get_logger().info(
                    f"Handover complete — entering RACK_FOLLOWING mode "
                    f"(lateral_error={self._lateral_error:.3f}m, x={self._position.x:.2f}m)"
                )
            # Clean up temp flags
            delattr(self, '_nav2_cancelled')
            delattr(self, '_rack_follower_activated')
            self._stable_monitor.reset()

    def _handle_rack_following(self):
        """
        RackFollower is active, traversing the aisle.
        Monitor X position; when exiting aisle (X > aisle_exit_x), transition to EXIT_ZONE.
        """
        if self._position.x > self.aisle_exit_x:
            self._state = State.EXIT_ZONE
            self._publish_status("EXIT_ZONE")
            if self.debug_enabled:
                self.get_logger().info(
                    f"Aisle exit detected (x={self._position.x:.2f}m, "
                    f"threshold={self.aisle_exit_x}m)"
                )

    def _handle_exit_zone(self):
        """
        Leaving aisle.
        Handover logic:
          1. Deactivate RackFollower
          2. Resume Nav2 with current position
          3. Switch twist_mux priority back to Nav2
          4. Transition to RETURN_TO_DOCK
        """
        if not hasattr(self, '_exit_zone_handled'):
            # Step 1: Deactivate RackFollower
            self._deactivate_rack_follower()

            # Step 2: Resume Nav2 (with current position as origin for next goal)
            self._resume_nav2()

            # Step 3: Switch priority back to Nav2
            self._switch_twist_mux_priority("nav2")

            if self.debug_enabled:
                self.get_logger().info(
                    f"Aisle traversal complete — resuming Nav2 (x={self._position.x:.2f}m)"
                )

            self._exit_zone_handled = True

        # Transition to return-to-dock
        self._state = State.RETURN_TO_DOCK
        self._publish_status("RETURN_TO_DOCK")

    def _handle_return_to_dock(self):
        """
        Send Nav2 goal to dock position and wait for completion.
        """
        if self._mission_complete:
            return

        if not self._return_goal_sent:
            self._return_goal_sent = True
            self.get_logger().info(
                f"Sending return-to-dock goal: ({self.dock_x}, {self.dock_y})"
            )
            self._send_dock_goal()

    def _send_dock_goal(self):
        """Send NavigateToPose goal to dock position via Nav2 action client."""
        if not self._nav2_action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("Nav2 action server not available for return-to-dock")
            self._state = State.ERROR
            self._publish_status("ERROR_NAV2_UNAVAILABLE")
            return

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = self.dock_x
        goal.pose.pose.position.y = self.dock_y
        goal.pose.pose.position.z = self.dock_z
        goal.pose.pose.orientation.w = 1.0  # facing +X

        send_future = self._nav2_action_client.send_goal_async(goal)
        send_future.add_done_callback(self._on_dock_goal_accepted)

    def _on_dock_goal_accepted(self, future):
        """Called when Nav2 accepts (or rejects) the dock goal."""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Return-to-dock goal rejected by Nav2")
            self._state = State.ERROR
            self._publish_status("ERROR_DOCK_GOAL_REJECTED")
            return

        self._nav2_goal_handle = goal_handle
        self.get_logger().info("Return-to-dock goal accepted — Nav2 navigating to dock")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_dock_goal_result)

    def _on_dock_goal_result(self, future):
        """Called when Nav2 finishes navigating to dock."""
        result = future.result()
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(
                f"Return to dock complete — mission finished "
                f"(x={self._position.x:.2f}, y={self._position.y:.2f})"
            )
            self._mission_complete = True
            self._publish_status("MISSION_COMPLETE")
        else:
            self.get_logger().warn(
                f"Return-to-dock Nav2 ended with status={result.status} — "
                "publishing MISSION_COMPLETE anyway"
            )
            self._mission_complete = True
            self._publish_status("MISSION_COMPLETE")

    def _handle_error(self):
        """Error state — publish error and wait."""
        self._publish_status("ERROR")
        # Deactivate everything for safety
        self._deactivate_rack_follower()

    # ========== HELPER METHODS ==========

    def _cancel_nav2_action(self):
        """Cancel ongoing Nav2 NavigateToPose action."""
        if self._nav2_goal_handle is None:
            self.get_logger().warn("No Nav2 goal to cancel")
            return

        future = self._nav2_goal_handle.cancel_goal_async()

        def done_callback(f):
            if f.result().return_code == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info("Nav2 action cancelled successfully")
            else:
                self.get_logger().warn(f"Nav2 cancel returned: {f.result().return_code}")

        future.add_done_callback(done_callback)

    def _activate_rack_follower(self):
        """Enable RackFollower node."""
        self._rack_follower_enable_pub.publish(Bool(data=True))
        self.get_logger().info("RackFollower activated")

    def _deactivate_rack_follower(self):
        """Disable RackFollower node."""
        self._rack_follower_enable_pub.publish(Bool(data=False))
        self.get_logger().info("RackFollower deactivated")

    def _resume_nav2(self):
        """Resume Nav2 navigation (noop for now; would send new goal)."""
        self.get_logger().info("Nav2 resume signal sent (noop for Phase 0)")

    def _switch_twist_mux_priority(self, target: str):
        """
        Signal twist_mux to switch priority.
        target: "nav2" or "rack_follower"
        """
        self._twist_mux_priority_pub.publish(String(data=target))
        self.get_logger().info(f"twist_mux priority switched to: {target}")

    def _signal_scan_policy_start(self):
        """Signal scan_policy_fsm to transition to SCANNING."""
        # For Phase 0, scan_policy is already running in APPROACH
        # and will auto-transition when wall is stable
        self.get_logger().info("Scan policy auto-transition to SCANNING on wall stability")

    def _publish_status(self, status: str):
        """Publish current status."""
        self._status_pub.publish(String(data=status))


def main(args=None):
    """Main entry point."""
    rclpy.init(args=args)
    node = AisleEntryController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
