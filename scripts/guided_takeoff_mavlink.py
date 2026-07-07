#!/usr/bin/env python3
"""GuidedTakeoff — ArduPilot/MAVLink-база миссий, интерфейс = OffboardTakeoff.

Пивот UE5-контура на ArduPilot (PLAN_UE5_SIMPLE_LAUNCH.md, S4). Миссии
(`explore_mission.py`, `goto_mission.py`) наследуются от этого класса вместо
PX4-версии, когда `DRONE_AUTOPILOT=ardupilot`; алгоритмическое ядро миссий не
меняется:

  - `publish_offboard_heartbeat(vx, vy, vz_ned, yaw_ned)` →
    SET_POSITION_TARGET_LOCAL_NED (velocity + yaw, кадр NED) на ArduCopter
    GUIDED. Вызывается run-циклом ~20 Гц; миссия переопределяет метод и
    подставляет свои скорости.
  - `send_vehicle_command(cmd, p1, p2)` → COMMAND_LONG. Константы
    px4_msgs.VehicleCommand.* численно равны MAV_CMD_* (NAV_LAND=21,
    COMPONENT_ARM_DISARM=400) — трансляция не нужна.
  - Телеметрия: LOCAL_POSITION_NED → `_z_ned_m`; ATTITUDE → `_yaw_ned`;
    HEARTBEAT → armed/mode. Семантика NED и знаков совпадает с PX4-базой.

Failsafe-заметка (safety rule 2): у PX4 offboard пропадание heartbeat'ов
роняет режим; у ArduCopter GUIDED свой аналог — velocity-цель протухает через
GUID_TIMEOUT (3 c default) и коптер переходит в position hold. Плюс GCS
failsafe по нашему 1 Гц heartbeat'у.

Подключение: env UE5_MAVLINK_URL (default tcp:127.0.0.1:5770 — instance 1
из ue5_arducopter_sitl.sh; подключение к tcp разблокирует serial0-accept SITL).
"""
from __future__ import annotations

import math
import os
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from pymavlink import mavutil
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)

DEFAULT_URL = "tcp:127.0.0.1:5770"

# type_mask для SET_POSITION_TARGET_LOCAL_NED: игнорировать позицию и
# ускорение, использовать скорость (+yaw при конечном значении).
_IGNORE_POS = 0x0007
_IGNORE_ACC = 0x01C0
_IGNORE_YAW = 0x0400
_IGNORE_YAW_RATE = 0x0800
_MASK_VEL_YAW = _IGNORE_POS | _IGNORE_ACC | _IGNORE_YAW_RATE
_MASK_VEL_ONLY = _MASK_VEL_YAW | _IGNORE_YAW


class GuidedTakeoff(Node):
    """MAVLink-двойник OffboardTakeoff (см. offboard_takeoff_via_twist_mux)."""

    def __init__(
        self,
        target_alt_m: float,
        climb_speed_mps: float,
        settle_sec: float,
        command_period_sec: float,
        command_timeout_sec: float,
        use_bridge: bool = False,
        cruise_forward_sec: float = 0.0,
        cruise_speed_mps: float = 0.22,
        use_sim_time: bool = False,
        exit_after_hover_sec: float = 0.0,
        cruise_ned_vn: float | None = None,
        cruise_ned_ve: float | None = None,
    ) -> None:
        from rclpy.parameter import Parameter

        overrides = []
        if use_sim_time:
            overrides.append(Parameter("use_sim_time", value=True))
        super().__init__("guided_takeoff_mavlink", parameter_overrides=overrides)

        cmd_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )
        # Совместимость: safety-канал остаётся ROS-топиком (в UE5-контуре
        # twist_mux нет, подписчиков может не быть — это ок).
        self._safety_cmd_pub = self.create_publisher(
            Twist, "/drone/safety/cmd_vel", cmd_qos
        )

        self._target_alt_m = target_alt_m
        self._climb_speed_mps = climb_speed_mps
        self._settle_sec = settle_sec
        self._command_period_sec = command_period_sec
        self._command_timeout_sec = command_timeout_sec
        self._use_bridge = use_bridge  # не используется (нет px4_bridge)
        self._cruise_forward_sec = cruise_forward_sec
        self._cruise_speed_mps = cruise_speed_mps
        self._exit_after_hover_sec = exit_after_hover_sec
        self._cruise_ned_vn = cruise_ned_vn
        self._cruise_ned_ve = cruise_ned_ve

        # Контракт атрибутов OffboardTakeoff (читаются миссиями)
        self._arming_state = 0
        self._nav_state = 0
        self._xy_valid = False
        self._z_valid = False
        self._v_xy_valid = False
        self._v_z_valid = False
        self._heading_good_for_control = False
        self._z_ned_m = 0.0
        self._status_seen = False
        self._local_position_seen = False
        self._yaw_ned = 0.0
        self._odometry_seen = False

        self._mav_lock = threading.Lock()
        self._armed = False
        self._mode: str | None = None
        self._last_pos_mono = 0.0

        url = os.environ.get("UE5_MAVLINK_URL", DEFAULT_URL)
        self.get_logger().info(f"MAVLink: connecting {url} ...")
        self._mav = mavutil.mavlink_connection(url, autoreconnect=True)

        self._stop = threading.Event()
        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._rx_thread.start()
        self._hb_thread = threading.Thread(target=self._gcs_heartbeat_loop, daemon=True)
        self._hb_thread.start()

    # ------------------------------------------------------------------ RX --
    def _rx_loop(self) -> None:
        while not self._stop.is_set():
            try:
                msg = self._mav.recv_match(blocking=True, timeout=1.0)
            except Exception:
                time.sleep(0.2)
                continue
            if msg is None:
                continue
            t = msg.get_type()
            if t == "HEARTBEAT":
                if msg.get_srcSystem() != self._mav.target_system and self._mav.target_system:
                    continue
                self._status_seen = True
                armed = bool(
                    msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                )
                with self._mav_lock:
                    self._armed = armed
                    self._arming_state = 2 if armed else 1  # px4 ARMING_STATE_ARMED=2
            elif t == "LOCAL_POSITION_NED":
                with self._mav_lock:
                    self._local_position_seen = True
                    self._z_ned_m = float(msg.z)
                    self._xy_valid = True
                    self._z_valid = True
                    self._v_xy_valid = True
                    self._v_z_valid = True
                    self._heading_good_for_control = True
                    self._last_pos_mono = time.monotonic()
            elif t == "ATTITUDE":
                with self._mav_lock:
                    self._odometry_seen = True
                    self._yaw_ned = float(msg.yaw)
            elif t == "STATUSTEXT":
                self.get_logger().info(f"[FCU] {msg.text}")

    def _gcs_heartbeat_loop(self) -> None:
        while not self._stop.is_set():
            try:
                self._mav.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_GCS,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                    0, 0, 0,
                )
            except Exception:
                pass
            time.sleep(1.0)

    # ----------------------------------------------------- контракт базы --
    def localization_ready(self) -> bool:
        with self._mav_lock:
            fresh = (time.monotonic() - self._last_pos_mono) < 2.0
            return self._local_position_seen and fresh

    def current_altitude_m(self) -> float:
        with self._mav_lock:
            return -self._z_ned_m

    def publish_offboard_heartbeat(
        self,
        vx: float = 0.0,
        vy: float = 0.0,
        vz_ned: float = 0.0,
        yaw_ned: float = float("nan"),
    ) -> None:
        """Velocity-setpoint в GUIDED. yaw_ned=NaN → держать текущий курс."""
        if math.isnan(yaw_ned):
            mask = _MASK_VEL_ONLY
            yaw = 0.0
        else:
            mask = _MASK_VEL_YAW
            yaw = float(yaw_ned)
        try:
            self._mav.mav.set_position_target_local_ned_send(
                0,
                self._mav.target_system,
                self._mav.target_component,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                mask,
                0.0, 0.0, 0.0,
                float(vx), float(vy), float(vz_ned),
                0.0, 0.0, 0.0,
                yaw, 0.0,
            )
        except Exception as e:  # соединение перезапустится (autoreconnect)
            self.get_logger().warn(f"setpoint send failed: {e}")

    def publish_safety_twist(self, vz_up_mps: float) -> None:
        msg = Twist()
        msg.linear.z = vz_up_mps
        self._safety_cmd_pub.publish(msg)

    def send_vehicle_command(
        self,
        command: int,
        param1: float = 0.0,
        param2: float = 0.0,
    ) -> None:
        try:
            self._mav.mav.command_long_send(
                self._mav.target_system,
                self._mav.target_component,
                int(command),
                0,
                float(param1), float(param2), 0, 0, 0, 0, 0,
            )
        except Exception as e:
            self.get_logger().warn(f"command_long({command}) send failed: {e}")

    def spin_until(self, predicate, timeout_sec: float, heartbeat: bool = False) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if heartbeat:
                self.publish_offboard_heartbeat()
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                return True
        return predicate()

    # --------------------------------------------------------------- run --
    def _set_mode_guided(self) -> None:
        mapping = self._mav.mode_mapping() or {}
        mode_id = mapping.get("GUIDED", 4)
        self._mav.mav.set_mode_send(
            self._mav.target_system,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode_id,
        )

    def run(self) -> int:
        self.get_logger().info("Waiting for ArduPilot heartbeat and local position...")
        # НЕ wait_heartbeat: единственный читатель соединения — rx-поток
        # (второй recv в main конкурирует и оба теряют сообщения). Готовность —
        # по состоянию, которое rx-поток выставил из HEARTBEAT.
        if not self.spin_until(
            lambda: self._status_seen and self._mav.target_system != 0,
            timeout_sec=self._command_timeout_sec * 2,
        ):
            self.get_logger().error("No MAVLink heartbeat from ArduCopter.")
            return 1
        self.get_logger().info(
            f"heartbeat ok (sysid={self._mav.target_system}); requesting streams"
        )
        self._mav.mav.request_data_stream_send(
            self._mav.target_system,
            self._mav.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL,
            10,
            1,
        )

        if not self.spin_until(
            lambda: self._status_seen and self._local_position_seen,
            timeout_sec=self._command_timeout_sec,
        ):
            self.get_logger().error("ArduPilot status/local position did not appear in time.")
            return 1

        self.get_logger().info("Waiting for valid local position before motion...")
        if not self.spin_until(self.localization_ready, timeout_sec=self._command_timeout_sec):
            self.get_logger().error("Localization not ready (LOCAL_POSITION_NED stale).")
            return 1

        self.get_logger().info(f"Localization valid. Settling for {self._settle_sec:.1f}s...")
        settle_deadline = time.monotonic() + self._settle_sec
        while time.monotonic() < settle_deadline:
            rclpy.spin_once(self, timeout_sec=0.02)

        # GUIDED + ARM (prearm/EKF отпустит, когда готов — retry-цикл)
        self.get_logger().info("Requesting GUIDED mode + ARM...")
        arm_deadline = time.monotonic() + max(self._command_timeout_sec, 120.0)
        last_try = 0.0
        while time.monotonic() < arm_deadline:
            with self._mav_lock:
                if self._armed:
                    break
            if time.monotonic() - last_try > 5.0:
                last_try = time.monotonic()
                self._set_mode_guided()
                self.send_vehicle_command(
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1.0
                )
            rclpy.spin_once(self, timeout_sec=0.1)
        with self._mav_lock:
            armed = self._armed
        if not armed:
            self.get_logger().error("ARM was not accepted (prearm — см. [FCU] выше).")
            return 1
        self.get_logger().info("Armed. NAV_TAKEOFF...")

        # NAV_TAKEOFF: высота в param7 — send_vehicle_command не подходит (2 параметра)
        self._mav.mav.command_long_send(
            self._mav.target_system,
            self._mav.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0,
            0, 0, 0, 0, 0, 0, float(self._target_alt_m),
        )

        climb_deadline = time.monotonic() + max(
            self._command_timeout_sec,
            (self._target_alt_m / max(self._climb_speed_mps, 0.01)) + 15.0,
        )
        while time.monotonic() < climb_deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.current_altitude_m() >= self._target_alt_m * 0.9:
                break

        if self.current_altitude_m() < self._target_alt_m * 0.8:
            self.get_logger().error(
                f"Takeoff incomplete. Current altitude: {self.current_altitude_m():.2f} m"
            )
            return 1
        self.get_logger().info(
            f"Takeoff complete. Current altitude: {self.current_altitude_m():.2f} m."
        )

        if self._cruise_forward_sec > 0.0:
            t_end = time.monotonic() + self._cruise_forward_sec
            while time.monotonic() < t_end:
                if self._cruise_ned_vn is not None or self._cruise_ned_ve is not None:
                    vn = self._cruise_ned_vn or 0.0
                    ve = self._cruise_ned_ve or 0.0
                else:
                    psi = self._yaw_ned
                    vn = self._cruise_speed_mps * math.cos(psi)
                    ve = self._cruise_speed_mps * math.sin(psi)
                self.publish_offboard_heartbeat(vx=vn, vy=ve, vz_ned=0.0)
                rclpy.spin_once(self, timeout_sec=0.05)
            self.get_logger().info("Cruise finished — hovering (guided).")

        if self._exit_after_hover_sec > 0.0:
            self.get_logger().info(
                f"Exit-after-hover: holding {self._exit_after_hover_sec:.1f}s then exiting."
            )
            t_end = time.monotonic() + self._exit_after_hover_sec
            while time.monotonic() < t_end and rclpy.ok():
                self.publish_offboard_heartbeat()
                rclpy.spin_once(self, timeout_sec=0.05)
            return 0

        self.get_logger().info(
            "Releasing script output; holding hover until interrupted."
        )
        while rclpy.ok():
            self.publish_offboard_heartbeat()
            rclpy.spin_once(self, timeout_sec=0.05)
        return 0

    def destroy_node(self) -> None:  # noqa: D102
        self._stop.set()
        try:
            self._mav.close()
        except Exception:
            pass
        super().destroy_node()
