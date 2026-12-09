#!/usr/bin/env python3
"""Мост датчиков Gazebo Harmonic -> ArduCopter SITL по MAVLink (Этап S2).

Подключается к SITL (`SERIAL2`, по умолчанию `tcp:127.0.0.1:5763`) и инжектирует:
  1. Виртуальный MicoAir MTF-01 (вниз):
     - `/iris_inventory/mtf01/scan` -> MAVLink `DISTANCE_SENSOR` (`orientation=25`, 2..800 см);
     - MAVLink `OPTICAL_FLOW` (`FLOW_TYPE=5`):
       * по умолчанию — из `/iris_inventory/odometry` (скорость + угловые скорости в FRD)
         и высоты нижнего лидара с реалистичной моделью диапазона (`0.08..8.0 м`) и качества;
       * при `--visual-flow` — визуальный поток методом фазовой корреляции (`cv2.phaseCorrelate`)
         по нижней камере `/iris_inventory/mtf01/image` (`64×64`, HFOV `42°`) и плитке пола.
  2. Виртуальный Benewake TF-Luna (вперёд `+X`):
     - `/iris_inventory/tf_luna/scan` (минимум валидных лучей в конусе ±1°) ->
       MAVLink `DISTANCE_SENSOR` (`orientation=0`, 20..800 см).

Соглашение `AP_OpticalFlow_MAV` в ArduCopter (`FLOW_TYPE=5`):
  ArduPilot вычисляет `state.flowRate = (flow_x / count) * (1 + 0.001 * FLOW_FXSCALER) * dt`.
  При `FLOW_FXSCALER = FLOW_FYSCALER = -800` масштаб = `0.2`, что даёт шаг ~0.008 рад/с на 25 Гц.
"""

from __future__ import annotations

import argparse
import math
import os
import signal
import sys
import threading
import time

os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")

import gz.transport13 as gzt  # noqa: E402
from gz.msgs10.image_pb2 import Image  # noqa: E402
from gz.msgs10.laserscan_pb2 import LaserScan  # noqa: E402
from gz.msgs10.odometry_pb2 import Odometry  # noqa: E402
from pymavlink import mavutil  # noqa: E402

MAV_DISTANCE_SENSOR_LASER = 0
ORIENT_FORWARD = 0   # MAV_SENSOR_ROTATION_NONE
ORIENT_RIGHT = 2     # MAV_SENSOR_ROTATION_YAW_90
ORIENT_LEFT = 6      # MAV_SENSOR_ROTATION_YAW_270
ORIENT_DOWN = 25     # MAV_SENSOR_ROTATION_PITCH_270

MTF01_MIN_M = 0.02
MTF01_MAX_M = 8.00
MTF01_FLOW_MIN_M = 0.08
MTF01_FLOW_MAX_M = 8.00
MTF01_POS_Z_FRD = 0.05  # датчик стоит на 5 см ниже центра масс (+Z в FRD)
MTF01_CAM_HFOV_RAD = 0.733038  # 42 deg из sim/models/iris_inventory/model.sdf

TFLUNA_MIN_M = 0.20
TFLUNA_MAX_M = 8.00


def _stamp_sec(header) -> float:
    return float(header.stamp.sec) + float(header.stamp.nsec) * 1e-9


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def _quat_rotate_world_to_body_flu(
    vx: float, vy: float, vz: float, qx: float, qy: float, qz: float, qw: float
) -> tuple[float, float, float]:
    """Повернуть вектор из мировой системы ENU в связанную FLU (обратный кватернион q*)."""
    # q* = (-qx, -qy, -qz, qw)
    ix, iy, iz, iw = -qx, -qy, -qz, qw
    # t = 2 * cross(q_vec, v)
    tx = 2.0 * (iy * vz - iz * vy)
    ty = 2.0 * (iz * vx - ix * vz)
    tz = 2.0 * (ix * vy - iy * vx)
    # v' = v + iw * t + cross(q_vec, t)
    rx = vx + iw * tx + (iy * tz - iz * ty)
    ry = vy + iw * ty + (iz * tx - ix * tz)
    rz = vz + iw * tz + (ix * ty - iy * tx)
    return rx, ry, rz


def compute_optflow_rates_frd(
    vx_frd: float,
    vy_frd: float,
    gx_frd: float,
    gy_frd: float,
    range_m: float,
    pos_z_frd: float = MTF01_POS_Z_FRD,
) -> tuple[float, float]:
    """Угловые скорости оптического потока (рад/с) в конвенции `AP_OpticalFlow_SITL`.

    В ArduPilot (`AP_OpticalFlow_SITL.cpp` + `NavEKF3_Measurements.cpp`):
      `flowRate.x = -relVelSensor.y / range + gyro.x`
      `flowRate.y = +relVelSensor.x / range + gyro.y`
    где `relVelSensor = vel_frd + cross(gyro_frd, (0, 0, pos_z_frd))`.
    """
    vsx = vx_frd + gy_frd * pos_z_frd
    vsy = vy_frd - gx_frd * pos_z_frd
    r = max(range_m, MTF01_FLOW_MIN_M)
    flow_rate_x = -vsy / r + gx_frd
    flow_rate_y = +vsx / r + gy_frd
    return flow_rate_x, flow_rate_y


def encode_mav_optflow_int16(
    flow_rate_x: float, flow_rate_y: float, dt_s: float, flow_scaler: float = -800.0
) -> tuple[int, int]:
    """Кодирование rad/s -> int16 `(flow_x, flow_y)` для драйвера `AP_OpticalFlow_MAV`."""
    scale = max(0.05, 1.0 + 0.001 * float(flow_scaler))
    denom = max(1e-4, scale * _clamp(dt_s, 0.01, 0.25))
    fx = int(round(_clamp(flow_rate_x / denom, -32000.0, 32000.0)))
    fy = int(round(_clamp(flow_rate_y / denom, -32000.0, 32000.0)))
    return fx, fy


class GzSensorsBridge:
    def __init__(
        self,
        mavlink_addr: str = "tcp:127.0.0.1:5763",
        mtf01_scan_topic: str = "/iris_inventory/mtf01/scan",
        mtf01_img_topic: str = "/iris_inventory/mtf01/image",
        tfluna_scan_topic: str = "/iris_inventory/tf_luna/scan",
        tfluna_left_topic: str = "/iris_inventory/tf_luna_left/scan",
        tfluna_right_topic: str = "/iris_inventory/tf_luna_right/scan",
        odom_topic: str = "/iris_inventory/odometry",
        visual_flow: bool = False,
        flow_hz: float = 25.0,
        flow_scaler: float = -800.0,
        set_ekf_origin: bool = True,
        log_interval_s: float = 5.0,
    ) -> None:
        self.mavlink_addr = mavlink_addr
        self.mtf01_scan_topic = mtf01_scan_topic
        self.mtf01_img_topic = mtf01_img_topic
        self.tfluna_scan_topic = tfluna_scan_topic
        self.tfluna_left_topic = tfluna_left_topic
        self.tfluna_right_topic = tfluna_right_topic
        self.odom_topic = odom_topic
        self.visual_flow = visual_flow
        self.flow_dt_min = 1.0 / max(1.0, float(flow_hz))
        self.flow_scaler = float(flow_scaler)
        self.set_ekf_origin = bool(set_ekf_origin)
        self.log_interval_s = float(log_interval_s)

        self._stop = threading.Event()
        self._mav_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._mav = None
        self._node: gzt.Node | None = None
        self._t0_mono = time.monotonic()

        self._down_range_m: float | None = None
        self._down_range_t: float = 0.0
        self._front_range_m: float | None = None
        self._left_range_m: float | None = None
        self._right_range_m: float | None = None
        self._last_flow_sim_t: float | None = None
        self._prev_odom_pose: tuple[float, float, float, float] | None = None

        # Состояние для опционального --visual-flow
        self._prev_gray = None
        self._prev_img_t: float | None = None
        self._hann = None

        self._cnt_down = 0
        self._cnt_front = 0
        self._cnt_flow = 0
        self._last_flow_rates = (0.0, 0.0, 0)

    def _boot_ms(self) -> int:
        return int((time.monotonic() - self._t0_mono) * 1000.0) & 0xFFFFFFFF

    def _connect_mavlink(self, timeout_s: float = 45.0) -> bool:
        deadline = time.monotonic() + timeout_s
        while not self._stop.is_set() and time.monotonic() < deadline:
            m = None
            try:
                m = mavutil.mavlink_connection(self.mavlink_addr, source_system=250)
                hb = m.wait_heartbeat(timeout=10)
            except Exception:
                hb = None
            if hb is not None and m is not None:
                self._mav = m
                print(
                    f"[gz_sensors_bridge] connected to {self.mavlink_addr} "
                    f"(sys={m.target_system}, comp={m.target_component}, "
                    f"mode={'visual' if self.visual_flow else 'odom'})",
                    flush=True,
                )
                return True
            if m is not None:
                try:
                    m.close()
                except Exception:
                    pass
            self._stop.wait(0.5)
        return False

    def _send_distance(
        self,
        *,
        min_cm: int,
        max_cm: int,
        dist_cm: int,
        sensor_id: int,
        orientation: int,
        quality: int,
    ) -> None:
        m = self._mav
        if m is None or self._stop.is_set():
            return
        with self._mav_lock:
            try:
                m.mav.distance_sensor_send(
                    self._boot_ms(),
                    min_cm,
                    max_cm,
                    dist_cm,
                    MAV_DISTANCE_SENSOR_LASER,
                    sensor_id,
                    orientation,
                    255,
                    0.0,
                    0.0,
                    [0.0, 0.0, 0.0, 0.0],
                    quality,
                )
            except Exception:
                pass

    def _send_optflow(
        self,
        *,
        flow_x_int: int,
        flow_y_int: int,
        flow_comp_m_x: float,
        flow_comp_m_y: float,
        quality: int,
        ground_distance: float,
        flow_rate_x: float,
        flow_rate_y: float,
    ) -> None:
        m = self._mav
        if m is None or self._stop.is_set():
            return
        usec = int(time.time() * 1e6) & 0xFFFFFFFFFFFFFFFF
        with self._mav_lock:
            try:
                m.mav.optical_flow_send(
                    usec,
                    0,
                    int(flow_x_int),
                    int(flow_y_int),
                    float(flow_comp_m_x),
                    float(flow_comp_m_y),
                    int(_clamp(quality, 0, 255)),
                    float(ground_distance),
                    float(flow_rate_x),
                    float(flow_rate_y),
                )
            except Exception:
                pass

    def _on_mtf01_scan(self, msg: LaserScan) -> None:
        if self._stop.is_set():
            return
        valid = [float(r) for r in msg.ranges if math.isfinite(r) and MTF01_MIN_M <= r <= MTF01_MAX_M]
        now_m = time.monotonic()
        if valid:
            r = min(valid)
            with self._state_lock:
                self._down_range_m = r
                self._down_range_t = now_m
            dist_cm = int(round(_clamp(r, MTF01_MIN_M, MTF01_MAX_M) * 100.0))
            quality = 100
        else:
            with self._state_lock:
                self._down_range_m = None
            dist_cm = int(MTF01_MAX_M * 100)
            quality = 1
        self._send_distance(
            min_cm=int(MTF01_MIN_M * 100),
            max_cm=int(MTF01_MAX_M * 100),
            dist_cm=dist_cm,
            sensor_id=0,
            orientation=ORIENT_DOWN,
            quality=quality,
        )
        self._cnt_down += 1

    def _on_tfluna_scan(self, msg: LaserScan) -> None:
        if self._stop.is_set():
            return
        # Минимум по 3 лучам (±1°) консервативен для безопасности препятствий и соответствует лучу TF-Luna 2°.
        valid = [float(r) for r in msg.ranges if math.isfinite(r) and TFLUNA_MIN_M <= r <= TFLUNA_MAX_M]
        if valid:
            r = min(valid)
            with self._state_lock:
                self._front_range_m = r
            dist_cm = int(round(_clamp(r, TFLUNA_MIN_M, TFLUNA_MAX_M) * 100.0))
            quality = 100
        else:
            with self._state_lock:
                self._front_range_m = None
            dist_cm = int(TFLUNA_MAX_M * 100)
            quality = 1
        self._send_distance(
            min_cm=int(TFLUNA_MIN_M * 100),
            max_cm=int(TFLUNA_MAX_M * 100),
            dist_cm=dist_cm,
            sensor_id=1,
            orientation=ORIENT_FORWARD,
            quality=quality,
        )
        self._cnt_front += 1

    def _on_tfluna_side_scan(self, msg: LaserScan, *, is_left: bool) -> None:
        if self._stop.is_set():
            return
        valid = [float(r) for r in msg.ranges if math.isfinite(r) and TFLUNA_MIN_M <= r <= TFLUNA_MAX_M]
        if valid:
            r = min(valid)
            with self._state_lock:
                if is_left:
                    self._left_range_m = r
                else:
                    self._right_range_m = r
            dist_cm = int(round(_clamp(r, TFLUNA_MIN_M, TFLUNA_MAX_M) * 100.0))
            quality = 100
        else:
            with self._state_lock:
                if is_left:
                    self._left_range_m = None
                else:
                    self._right_range_m = None
            dist_cm = int(TFLUNA_MAX_M * 100)
            quality = 1
        self._send_distance(
            min_cm=int(TFLUNA_MIN_M * 100),
            max_cm=int(TFLUNA_MAX_M * 100),
            dist_cm=dist_cm,
            sensor_id=2 if is_left else 3,
            orientation=ORIENT_LEFT if is_left else ORIENT_RIGHT,
            quality=quality,
        )

    def _on_odom(self, msg: Odometry) -> None:
        if self._stop.is_set() or self.visual_flow:
            return
        sim_t = _stamp_sec(msg.header)
        if sim_t <= 0.0:
            sim_t = time.monotonic() - self._t0_mono

        # Измеряем мировую скорость по позе (надёжно, не зависит от фрейма twist в OdometryPublisher)
        px = float(msg.pose.position.x)
        py = float(msg.pose.position.y)
        pz = float(msg.pose.position.z)
        qx = float(msg.pose.orientation.x)
        qy = float(msg.pose.orientation.y)
        qz = float(msg.pose.orientation.z)
        qw = float(msg.pose.orientation.w)

        prev = self._prev_odom_pose
        self._prev_odom_pose = (sim_t, px, py, pz)
        if prev is None:
            return
        dt_pose = sim_t - prev[0]
        if dt_pose <= 1e-4:
            return

        if self._last_flow_sim_t is not None and (sim_t - self._last_flow_sim_t) < self.flow_dt_min - 1e-3:
            return
        dt_send = (sim_t - self._last_flow_sim_t) if self._last_flow_sim_t is not None else self.flow_dt_min
        self._last_flow_sim_t = sim_t

        # Мировая скорость в ENU -> связанная FLU -> ArduPilot FRD
        vx_w = (px - prev[1]) / dt_pose
        vy_w = (py - prev[2]) / dt_pose
        vz_w = (pz - prev[3]) / dt_pose
        vx_flu, vy_flu, _vz_flu = _quat_rotate_world_to_body_flu(vx_w, vy_w, vz_w, qx, qy, qz, qw)
        vx_frd = vx_flu
        vy_frd = -vy_flu

        # Угловые скорости из twist.angular (в body FLU) -> FRD
        gx_frd = float(msg.twist.angular.x)
        gy_frd = -float(msg.twist.angular.y)

        with self._state_lock:
            rng = self._down_range_m
            rng_age = time.monotonic() - self._down_range_t

        if rng is not None and rng_age <= 0.35 and MTF01_FLOW_MIN_M <= rng <= MTF01_FLOW_MAX_M:
            fr_x, fr_y = compute_optflow_rates_frd(vx_frd, vy_frd, gx_frd, gy_frd, rng)
            fx_i, fy_i = encode_mav_optflow_int16(fr_x, fr_y, dt_send, self.flow_scaler)
            qual = 220
            gnd = rng
            cx, cy = vx_frd, vy_frd
        else:
            fr_x = fr_y = 0.0
            fx_i = fy_i = 0
            qual = 0
            gnd = -1.0
            cx = cy = 0.0

        self._send_optflow(
            flow_x_int=fx_i,
            flow_y_int=fy_i,
            flow_comp_m_x=cx,
            flow_comp_m_y=cy,
            quality=qual,
            ground_distance=gnd,
            flow_rate_x=fr_x,
            flow_rate_y=fr_y,
        )
        self._cnt_flow += 1
        self._last_flow_rates = (fr_x, fr_y, qual)

    def _on_mtf01_image(self, msg: Image) -> None:
        if self._stop.is_set() or not self.visual_flow:
            return
        import cv2
        import numpy as np

        w, h = int(msg.width), int(msg.height)
        if w <= 0 or h <= 0 or len(msg.data) < w * h * 3:
            return
        sim_t = _stamp_sec(msg.header)
        if sim_t <= 0.0:
            sim_t = time.monotonic() - self._t0_mono

        rgb = np.frombuffer(msg.data, dtype=np.uint8, count=w * h * 3).reshape((h, w, 3))
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY).astype(np.float32)

        if self._prev_gray is None or self._prev_img_t is None or self._prev_gray.shape != gray.shape:
            self._prev_gray = gray
            self._prev_img_t = sim_t
            self._hann = cv2.createHanningWindow((w, h), cv2.CV_32F)
            return

        dt_s = sim_t - self._prev_img_t
        if dt_s < 0.005:
            return

        # phaseCorrelate(src1, src2) возвращает (dx, dy) сдвига src2 относительно src1
        (du, dv), resp = cv2.phaseCorrelate(self._prev_gray, gray, self._hann)
        self._prev_gray = gray
        self._prev_img_t = sim_t

        with self._state_lock:
            rng = self._down_range_m
            rng_age = time.monotonic() - self._down_range_t

        f_px = (w / 2.0) / math.tan(MTF01_CAM_HFOV_RAD / 2.0)
        if rng is not None and rng_age <= 0.35 and MTF01_FLOW_MIN_M <= rng <= MTF01_FLOW_MAX_M and resp > 0.08:
            # Для нижней камеры (pitch=+90 deg FLU): +u = +Y_frd, +v = -X_frd
            fr_x = (float(du) / f_px) / dt_s
            fr_y = (float(dv) / f_px) / dt_s
            fx_i, fy_i = encode_mav_optflow_int16(fr_x, fr_y, dt_s, self.flow_scaler)
            qual = int(_clamp(resp * 255.0, 50.0, 250.0))
            gnd = rng
            cx = fr_y * rng
            cy = -fr_x * rng
        else:
            fr_x = fr_y = 0.0
            fx_i = fy_i = 0
            qual = 0
            gnd = -1.0
            cx = cy = 0.0

        self._send_optflow(
            flow_x_int=fx_i,
            flow_y_int=fy_i,
            flow_comp_m_x=cx,
            flow_comp_m_y=cy,
            quality=qual,
            ground_distance=gnd,
            flow_rate_x=fr_x,
            flow_rate_y=fr_y,
        )
        self._cnt_flow += 1
        self._last_flow_rates = (fr_x, fr_y, qual)

    def run(self) -> int:
        if not self._connect_mavlink():
            print(
                f"[gz_sensors_bridge] ERROR: cannot connect to {self.mavlink_addr}",
                file=sys.stderr,
                flush=True,
            )
            return 1

        self._node = gzt.Node()
        ok = True
        ok &= bool(self._node.subscribe(LaserScan, self.mtf01_scan_topic, self._on_mtf01_scan))
        ok &= bool(self._node.subscribe(LaserScan, self.tfluna_scan_topic, self._on_tfluna_scan))
        self._node.subscribe(
            LaserScan,
            self.tfluna_left_topic,
            lambda msg: self._on_tfluna_side_scan(msg, is_left=True),
        )
        self._node.subscribe(
            LaserScan,
            self.tfluna_right_topic,
            lambda msg: self._on_tfluna_side_scan(msg, is_left=False),
        )
        if self.visual_flow:
            ok &= bool(self._node.subscribe(Image, self.mtf01_img_topic, self._on_mtf01_image))
        else:
            ok &= bool(self._node.subscribe(Odometry, self.odom_topic, self._on_odom))
        if not ok:
            print("[gz_sensors_bridge] ERROR: failed to subscribe to Gazebo topics", file=sys.stderr, flush=True)
            return 2

        t_log = time.monotonic()
        origin_sent_at = 0.0
        origin_sent_count = 0
        try:
            while not self._stop.is_set():
                # Вычитываем входящий буфер MAVLink, чтобы TCP-сокет SITL не переполнялся
                with self._mav_lock:
                    if self._mav is not None:
                        while self._mav.recv_match(blocking=False) is not None:
                            pass
                now = time.monotonic()
                # В GPS-denied ArduCopter для арма в LOITER нужен локальный EKF-origin (без GPS).
                if self.set_ekf_origin and origin_sent_count < 3 and (now - origin_sent_at) >= 3.0:
                    origin_sent_at = now
                    origin_sent_count += 1
                    with self._mav_lock:
                        if self._mav is not None:
                            try:
                                self._mav.mav.set_gps_global_origin_send(
                                    self._mav.target_system,
                                    int(55.7558 * 1e7),
                                    int(37.6173 * 1e7),
                                    150000,
                                )
                            except Exception:
                                pass
                if self.log_interval_s > 0 and now - t_log >= self.log_interval_s:
                    t_log = now
                    with self._state_lock:
                        dr = self._down_range_m
                        fr = self._front_range_m
                        lr = self._left_range_m
                        rr = self._right_range_m
                    fx, fy, q = self._last_flow_rates
                    print(
                        f"[gz_sensors_bridge] down={dr if dr is not None else -1:.2f}m "
                        f"front={fr if fr is not None else -1:.2f}m "
                        f"left={lr if lr is not None else -1:.2f}m "
                        f"right={rr if rr is not None else -1:.2f}m "
                        f"flow=({fx:+.2f},{fy:+.2f}) q={q} "
                        f"tx=(down:{self._cnt_down} front:{self._cnt_front} flow:{self._cnt_flow})",
                        flush=True,
                    )
                self._stop.wait(0.05)
        finally:
            self.stop()
        return 0

    def stop(self) -> None:
        self._stop.set()
        with self._mav_lock:
            if self._mav is not None:
                try:
                    self._mav.close()
                except Exception:
                    pass
                self._mav = None


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--mavlink", default="tcp:127.0.0.1:5763", help="адрес MAVLink SITL SERIAL2")
    ap.add_argument("--mtf01-scan-topic", default="/iris_inventory/mtf01/scan")
    ap.add_argument("--mtf01-img-topic", default="/iris_inventory/mtf01/image")
    ap.add_argument("--tfluna-scan-topic", default="/iris_inventory/tf_luna/scan")
    ap.add_argument("--odom-topic", default="/iris_inventory/odometry")
    ap.add_argument(
        "--visual-flow",
        action="store_true",
        help="считать optical flow по нижней камере /iris_inventory/mtf01/image вместо одометрии",
    )
    ap.add_argument("--flow-hz", type=float, default=25.0, help="частота отправки OPTICAL_FLOW, Гц")
    ap.add_argument(
        "--flow-scaler",
        type=float,
        default=-800.0,
        help="значение FLOW_FXSCALER/FLOW_FYSCALER в SITL (по умолчанию -800 -> масштаб 0.2)",
    )
    ap.add_argument(
        "--no-ekf-origin",
        action="store_true",
        help="не отправлять SET_GPS_GLOBAL_ORIGIN при старте",
    )
    ap.add_argument("--log-interval", type=float, default=5.0)
    args = ap.parse_args(argv)

    bridge = GzSensorsBridge(
        mavlink_addr=args.mavlink,
        mtf01_scan_topic=args.mtf01_scan_topic,
        mtf01_img_topic=args.mtf01_img_topic,
        tfluna_scan_topic=args.tfluna_scan_topic,
        odom_topic=args.odom_topic,
        visual_flow=args.visual_flow,
        flow_hz=args.flow_hz,
        flow_scaler=args.flow_scaler,
        set_ekf_origin=not args.no_ekf_origin,
        log_interval_s=args.log_interval,
    )

    def _on_sig(_s: int, _f: object) -> None:
        bridge.stop()

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, _on_sig)

    return bridge.run()


if __name__ == "__main__":
    raise SystemExit(main())
