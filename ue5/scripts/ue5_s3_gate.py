#!/usr/bin/env python3
"""S3 gate — ArduCopter SITL ↔ UE5/Cosys-AirSim link (PLAN_UE5_SIMPLE_LAUNCH.md).

Подключается к SITL по MAVLink (tcp:5770, instance 1 — само подключение
разблокирует serial0-accept SITL), ждёт EKF/prearm, GUIDED → arm → takeoff,
проверяет высоту и дрейф в hover. Печатает вердикт GATE PASS/FAIL.

Один читающий цикл с диспетчеризацией по типу: recv_match(type=...) в
pymavlink ВЫБРАСЫВАЕТ не подходящие сообщения — параллельные выборки разных
типов теряют heartbeat'ы (этим болела первая версия гейта).

Запуск (WSL): python3 ue5/scripts/ue5_s3_gate.py [--alt 2.5] [--hover-sec 15]
"""
from __future__ import annotations

import argparse
import sys
import time

from pymavlink import mavutil

CONN = "tcp:127.0.0.1:5770"


def log(msg: str) -> None:
    print(f"[s3-gate] {msg}", flush=True)


class Telemetry:
    """Единая точка чтения MAVLink-потока."""

    def __init__(self, m: mavutil.mavfile) -> None:
        self.m = m
        self.armed = False
        self.rel_alt: float | None = None

    def pump(self, budget_sec: float) -> None:
        deadline = time.time() + budget_sec
        while time.time() < deadline:
            msg = self.m.recv_match(blocking=True, timeout=0.1)
            if msg is None:
                continue
            t = msg.get_type()
            if t == "HEARTBEAT":
                self.armed = bool(
                    msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                )
            elif t == "GLOBAL_POSITION_INT":
                self.rel_alt = msg.relative_alt / 1000.0
            elif t == "STATUSTEXT":
                log(f"  STATUSTEXT: {msg.text}")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--alt", type=float, default=2.5)
    ap.add_argument("--hover-sec", type=float, default=15.0)
    args = ap.parse_args()

    log(f"connecting {CONN} ...")
    m = mavutil.mavlink_connection(CONN, autoreconnect=True)
    hb = m.wait_heartbeat(timeout=90)
    if hb is None:
        log("FAIL: no heartbeat in 90s")
        return 1
    log(f"heartbeat: type={hb.type} autopilot={hb.autopilot} sysid={m.target_system}")

    m.mav.request_data_stream_send(
        m.target_system, m.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1,
    )
    tele = Telemetry(m)

    mode_id = m.mode_mapping()["GUIDED"]
    m.set_mode(mode_id)
    log("mode GUIDED requested; waiting for prearm/EKF (up to 180s)...")

    t0 = time.time()
    last_try = 0.0
    while time.time() - t0 < 180 and not tele.armed:
        if time.time() - last_try > 5.0:
            last_try = time.time()
            m.set_mode(mode_id)
            m.mav.command_long_send(
                m.target_system, m.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                1, 0, 0, 0, 0, 0, 0,
            )
            log(f"  arm attempt @t+{time.time() - t0:.0f}s")
        tele.pump(0.5)

    if not tele.armed:
        log("FAIL: not armed in 180s (см. STATUSTEXT выше — prearm-причина)")
        return 1
    log(f"ARMED @t+{time.time() - t0:.0f}s")

    m.mav.command_long_send(
        m.target_system, m.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
        0, 0, 0, 0, 0, 0, args.alt,
    )
    log(f"takeoff to {args.alt} m ...")

    t0 = time.time()
    reached = False
    while time.time() - t0 < 45:
        tele.pump(0.3)
        if not tele.armed:
            log("FAIL: disarmed during takeoff")
            return 1
        if tele.rel_alt is not None and tele.rel_alt >= args.alt * 0.9:
            reached = True
            log(f"altitude {tele.rel_alt:.2f} m reached @t+{time.time() - t0:.1f}s")
            break
    if not reached:
        log(f"FAIL: takeoff stalled at {tele.rel_alt if tele.rel_alt is not None else -99:.2f} m in 45s")
        return 1

    log(f"hover {args.hover_sec:.0f}s, measuring drift ...")
    samples: list[float] = []
    t0 = time.time()
    while time.time() - t0 < args.hover_sec:
        tele.pump(0.4)
        if tele.rel_alt is not None:
            samples.append(tele.rel_alt)
    if not samples:
        log("FAIL: no altitude telemetry during hover")
        return 1
    drift = max(samples) - min(samples)
    log(f"hover: n={len(samples)} alt[{min(samples):.2f}..{max(samples):.2f}] drift={drift:.2f} m")

    ok = drift < 1.0
    log("GATE PASS" if ok else f"GATE FAIL: drift {drift:.2f} >= 1.0 m")
    log("(дрон оставлен в hover — LAND/disarm делает вызывающий или kill_all)")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
