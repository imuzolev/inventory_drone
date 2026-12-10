#!/usr/bin/env python3
"""Сквозной прогон складской инвентаризации в UE 5.2 (`factory.umap`) + ArduCopter SITL.

Запускает те же реальные бортовые модули `real/`, что и Gazebo-сценарий S3:
  - `arducopter --model airsim -I1` (честный GPS-denied + MTF-01 + TF-Luna)
  - `sim/ue5/servo_udp2tcp.py` (WSL-половина servo-релея к AirSim на Windows)
  - `sim/ue5/ue5_scene_setup.py` (инспекция стеллажей `factory.umap` + коридор 3.5 м + 96 QR + ArUco)
  - `sim/ue5/ue5_bridge.py` (AirSim -> MAVLink датчики + FRM1 потоки камер + ArUco + 2x2 MP4)
  - `real/flight/ardupilot/fpv_handoff.py --do shelf --shelf-mode corridor --take-mode loiter`
  - 2× `real/onboard/barcode_reader.py --source stream` (`:5601` левая + `:5602` правая)
  - `real/flight/ardupilot/fpv_report.py` и `real/report/make_report.py --flight-log --xlsx`
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import signal
import socket
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
SIM_DIR = REPO_ROOT / "sim"
UE5_SIM_DIR = SIM_DIR / "ue5"
ARDUPILOT_DIR = Path(os.environ.get("ARDUPILOT_DIR", "/home/imuzolev/ardupilot"))
SITL_BIN = ARDUPILOT_DIR / "build" / "sitl" / "bin" / "arducopter"

PAUSE_MARKER_LEFT = Path("/dev/shm/inventory-barcode-pause-left")
PAUSE_MARKER_RIGHT = Path("/dev/shm/inventory-barcode-pause-right")
ARUCO_FILE = Path("/dev/shm/inventory-aruco-target.json")
MODE_LOITER = 5
DIST_ORIENT_FORWARD = 0
DIST_ORIENT_RIGHT = 2
DIST_ORIENT_LEFT = 6
DIST_ORIENT_DOWN = 25


def windows_host_ip() -> str:
    out = subprocess.check_output(["ip", "route", "show", "default"], text=True)
    return out.split("via")[1].split()[0]


def _wait_tcp(host: str, port: int, timeout_s: float = 60.0) -> bool:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        try:
            with socket.create_connection((host, port), timeout=1.5):
                return True
        except OSError:
            time.sleep(0.5)
    return False


def _stop_proc(
    proc: subprocess.Popen | None, name: str, sig: int = signal.SIGINT, timeout: float = 10.0
) -> None:
    if proc is None or proc.poll() is not None:
        return
    try:
        proc.send_signal(sig)
        proc.wait(timeout=timeout)
    except Exception:
        try:
            proc.terminate()
            proc.wait(timeout=3.0)
        except Exception:
            try:
                proc.kill()
                proc.wait(timeout=2.0)
            except Exception:
                pass
    print(f"[ue5] stopped {name} (rc={proc.returncode})", flush=True)


def _drain_telemetry(m, state: dict) -> None:
    while True:
        msg = m.recv_match(
            type=[
                "HEARTBEAT",
                "GPS_RAW_INT",
                "ATTITUDE",
                "GLOBAL_POSITION_INT",
                "LOCAL_POSITION_NED",
                "SCALED_PRESSURE",
                "DISTANCE_SENSOR",
                "STATUSTEXT",
                "PARAM_VALUE",
            ],
            blocking=False,
        )
        if msg is None:
            break
        kind = msg.get_type()
        if kind == "HEARTBEAT":
            state["mode"] = msg.custom_mode
            state["armed"] = bool(msg.base_mode & 128)
        elif kind == "GPS_RAW_INT":
            ft = int(msg.fix_type)
            state["gps_fix"] = ft
            state["gps_fix_max"] = max(state["gps_fix_max"], ft)
            state["gps_msgs"] += 1
        elif kind == "ATTITUDE":
            state["roll_deg"] = math.degrees(msg.roll)
            state["pitch_deg"] = math.degrees(msg.pitch)
            state["yaw_deg"] = math.degrees(msg.yaw)
        elif kind == "GLOBAL_POSITION_INT":
            state["rel_alt"] = msg.relative_alt / 1000.0
        elif kind == "LOCAL_POSITION_NED":
            state["ned_x"] = msg.x
            state["ned_y"] = msg.y
            state["ned_z"] = msg.z
            state["has_local_ned"] = True
        elif kind == "SCALED_PRESSURE":
            if state["p0"] is None:
                state["p0"] = msg.press_abs
            state["baro_alt"] = 44330.0 * (1.0 - (msg.press_abs / state["p0"]) ** 0.1903)
        elif kind == "DISTANCE_SENSOR":
            qual = getattr(msg, "signal_quality", 0)
            cur = getattr(msg, "current_distance", 0)
            if cur > 0 and qual != 1:
                if msg.orientation == DIST_ORIENT_FORWARD:
                    state["dist_front"] = cur / 100.0
                elif msg.orientation == DIST_ORIENT_LEFT:
                    state["dist_left"] = cur / 100.0
                elif msg.orientation == DIST_ORIENT_RIGHT:
                    state["dist_right"] = cur / 100.0
                elif msg.orientation == DIST_ORIENT_DOWN:
                    state["dist_down"] = cur / 100.0
        elif kind == "PARAM_VALUE":
            pid = msg.param_id.decode() if isinstance(msg.param_id, bytes) else str(msg.param_id)
            pid = pid.rstrip("\x00")
            if pid == "GPS_TYPE":
                state["gps_type_param"] = int(round(msg.param_value))
        elif kind == "STATUSTEXT":
            txt = msg.text.strip()
            if txt:
                state["last_status"] = txt
                if "origin set" in txt.lower() or "using opticalflow" in txt.lower():
                    state["ekf_origin"] = True
                if any(k in txt for k in ("PreArm:", "EKF3", "Arming", "Disarming", "Ready to FLY")):
                    print(f"[sitl] {txt}", flush=True)


def _wait_cond(m, state: dict, pred, timeout_s: float, label: str) -> bool:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        _drain_telemetry(m, state)
        if pred(state):
            return True
        time.sleep(0.05)
    print(f"[ue5] timeout waiting for {label} (last_status={state.get('last_status')})", flush=True)
    return False


def _last_csv_phase(csv_path: Path) -> str:
    if not csv_path.exists():
        return ""
    try:
        lines = csv_path.read_text(encoding="utf-8", errors="replace").splitlines()
    except OSError:
        return ""
    if len(lines) < 2:
        return ""
    header = lines[0].split(",")
    col = "faza" if "faza" in header else ("phase" if "phase" in header else "")
    if not col:
        return ""
    idx = header.index(col)
    for raw in reversed(lines[1:]):
        if not raw.strip():
            continue
        row = next(csv.reader([raw]))
        if idx < len(row):
            return row[idx].strip()
    return ""


def _check_videos_ffprobe(video_dir: Path) -> tuple[bool, list[str]]:
    expected_mp4 = [
        "cam_left.mp4",
        "cam_right.mp4",
        "cam_downward.mp4",
        "cam_3rd_person.mp4",
        "overview_quad.mp4",
    ]
    notes: list[str] = []
    all_ok = True
    for name in expected_mp4:
        p = video_dir / name
        if not p.exists() or p.stat().st_size < 1024:
            all_ok = False
            notes.append(f"{name}: MISSING/EMPTY")
            continue
        r = subprocess.run(
            ["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", str(p)],
            capture_output=True,
            text=True,
        )
        if r.returncode != 0 or not r.stdout.strip():
            all_ok = False
            notes.append(f"{name}: FFPROBE FAIL ({r.stderr.strip()})")
        else:
            notes.append(f"{name}: OK ({float(r.stdout.strip()):.1f}s, {p.stat().st_size // 1024}KB)")
    return all_ok, notes


def main(argv: list[str] | None = None) -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="replace")
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--win-host", default="", help="IP Windows-хоста с UE 5.2 (авто по default route)")
    ap.add_argument("--airsim-port", type=int, default=41451)
    ap.add_argument("--probe-only", action="store_true", help="только проинспектировать factory.umap и выйти")
    ap.add_argument("--no-spawn", action="store_true", help="не спавнить коридор/QR/ArUco объекты")
    ap.add_argument("--origin-ned", default="0.0,0.0,0.0", help="начало коридора в AirSim NED (x,y,z)")
    ap.add_argument("--yaw-offset-deg", type=float, default=0.0)
    ap.add_argument("--corridor-length", type=float, default=10.60, help="длина 3-секционного коридора factory.umap, м")
    ap.add_argument("--corridor-tiers", default="0.0,1.05,2.47,3.92", help="относительные высоты 4 физических ярусов, м")
    ap.add_argument("--corridor-cruise-us", type=int, default=165)
    ap.add_argument("--corridor-yaw-max-us", type=int, default=180)
    ap.add_argument("--shelf-climb-us", type=int, default=125)
    ap.add_argument("--shelf-descend-us", type=int, default=105)
    ap.add_argument("--hover-alt", type=float, default=0.65, help="начальная высота висения (ярус 1), м")
    ap.add_argument("--dist-min", type=float, default=0.80, help="порог боковой защиты до стеллажа, м")
    ap.add_argument("--max-pass-sec", type=float, default=360.0)
    ap.add_argument("--record-video", action="store_true")
    ap.add_argument("--video-fps", type=float, default=10.0)
    ap.add_argument("--preview-port", type=int, default=5610)
    ap.add_argument("--out-dir", type=Path, default=None)
    args = ap.parse_args(argv)

    win_host = args.win_host or windows_host_ip()
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    run_dir = args.out_dir or (SIM_DIR / "out" / f"ue5_{stamp}")
    run_dir.mkdir(parents=True, exist_ok=True)

    print(f"[ue5] waiting for Cosys-AirSim RPC at {win_host}:{args.airsim_port}...", flush=True)
    if not _wait_tcp(win_host, args.airsim_port, timeout_s=90.0):
        print(f"[ue5] ERR: AirSim RPC not reachable at {win_host}:{args.airsim_port}", flush=True)
        return 2

    if not SITL_BIN.exists():
        print(f"[ue5] ERR: ArduCopter SITL binary not found: {SITL_BIN}", flush=True)
        return 2

    sys.path.insert(0, str(SIM_DIR / "bridges"))
    sys.path.insert(0, str(UE5_SIM_DIR))
    from pymavlink import mavutil
    from virtual_rc import VirtualRC
    import ue5_scene_setup

    sitl_work = run_dir / "sitl_work"
    scan_dir_left = run_dir / "scan_logs_left"
    scan_dir_right = run_dir / "scan_logs_right"
    sitl_work.mkdir(parents=True, exist_ok=True)
    scan_dir_left.mkdir(parents=True, exist_ok=True)
    scan_dir_right.mkdir(parents=True, exist_ok=True)
    for shm in (PAUSE_MARKER_LEFT, PAUSE_MARKER_RIGHT, ARUCO_FILE):
        if shm.exists():
            shm.unlink()

    rc = VirtualRC(host="127.0.0.1", port=5501, hz=50.0)
    relay_proc = sitl_proc = bridge_proc = handoff_proc = None
    reader_left_proc = reader_right_proc = None
    fpv_csv = run_dir / "fpv_0001.csv"
    handoff_log_path = run_dir / "fpv_handoff.log"

    state = {
        "mode": None,
        "armed": False,
        "ekf_origin": False,
        "has_local_ned": False,
        "gps_fix": None,
        "gps_fix_max": 0,
        "gps_msgs": 0,
        "gps_type_param": None,
        "roll_deg": 0.0,
        "pitch_deg": 0.0,
        "yaw_deg": -90.0,
        "rel_alt": 0.0,
        "baro_alt": 0.0,
        "p0": None,
        "ned_x": 0.0,
        "ned_y": 0.0,
        "ned_z": 0.0,
        "dist_front": None,
        "dist_left": None,
        "dist_right": None,
        "dist_down": None,
        "last_status": "",
    }
    mission_t0 = time.monotonic()
    landing_xy_rel: tuple[float, float] = (0.0, 0.0)
    landing_err_m = 99.0

    try:
        # 1. Servo-релей (WSL UDP 9012 -> Windows TCP 9101 -> AirSim UDP 9012)
        #    Запускается ДО ue5_scene_setup.py, так как ArduCopterApi::recvRotorControl()
        #    удерживает игровой тик UE5 в lockstep до прихода первых servo-пакетов от SITL.
        relay_log = (run_dir / "servo_relay_wsl.log").open("w", encoding="utf-8")
        relay_proc = subprocess.Popen(
            [
                sys.executable,
                "-u",
                str(UE5_SIM_DIR / "servo_udp2tcp.py"),
                "--udp-port",
                "9012",
                "--tcp-port",
                "9101",
                "--win-host",
                win_host,
            ],
            stdout=relay_log,
            stderr=subprocess.STDOUT,
        )

        # 2. ArduCopter SITL (--model airsim -I1 -> SERIAL0:5770, SERIAL1:5772, SERIAL2:5773)
        defaults = ",".join(
            [
                str(ARDUPILOT_DIR / "Tools" / "autotest" / "default_params" / "copter.parm"),
                str(ARDUPILOT_DIR / "Tools" / "autotest" / "default_params" / "airsim-quadX.parm"),
                str(UE5_SIM_DIR / "sitl_ue5_inventory.parm"),
            ]
        )
        sitl_cmd = [
            str(SITL_BIN),
            "--model",
            "airsim",
            "--instance",
            "1",
            "--slave",
            "0",
            "--sim-address=127.0.0.1",
            "--speedup",
            "1",
            "--home",
            "47.641468,-122.140165,122,270",
            "--defaults",
            defaults,
            "--rc-in-port",
            "5501",
            "-w",
        ]
        print("[ue5] starting ArduCopter SITL (--model airsim -I1)...", flush=True)
        sitl_log = (run_dir / "sitl.log").open("w", encoding="utf-8")
        sitl_proc = subprocess.Popen(sitl_cmd, cwd=str(sitl_work), stdout=sitl_log, stderr=subprocess.STDOUT)

        if not _wait_tcp("127.0.0.1", 5770, timeout_s=35.0):
            print("[ue5] ERR: SITL tcp:5770 did not open", flush=True)
            return 2

        rc.start()
        m = mavutil.mavlink_connection("tcp:127.0.0.1:5770")
        m.wait_heartbeat(timeout=20.0)
        print(f"[ue5] MAVLink heartbeat OK (tcp:5770, sys={m.target_system})", flush=True)

        # 3. Инспекция сцены factory.umap (+ спавн коридора, 96 QR и ArUco-площадки)
        #    Выполняется после запуска SITL lockstep, когда игровой поток UE5 активен.
        scene_cmd = [
            sys.executable,
            "-u",
            str(UE5_SIM_DIR / "ue5_scene_setup.py"),
            "--host",
            win_host,
            "--port",
            str(args.airsim_port),
            "--probe",
            "--out-json",
            str(run_dir / "factory_layout.json"),
            "--origin-ned",
            args.origin_ned,
            "--yaw-offset-deg",
            str(args.yaw_offset_deg),
        ]
        if not args.probe_only and not args.no_spawn:
            scene_cmd.append("--spawn")
        r_scene = subprocess.run(scene_cmd, check=False)
        if r_scene.returncode != 0:
            print(f"[ue5] WARN: scene setup returned rc={r_scene.returncode}", flush=True)
        if args.probe_only:
            print(f"[ue5] probe complete -> {run_dir / 'factory_layout.json'}", flush=True)
            return r_scene.returncode

        for msg_id, us in (
            (24, 500000),
            (29, 100000),
            (30, 50000),
            (32, 50000),
            (33, 50000),
            (132, 50000),
        ):
            m.mav.command_long_send(m.target_system, m.target_component, 511, 0, msg_id, us, 0, 0, 0, 0, 0)
        m.mav.param_request_read_send(m.target_system, m.target_component, b"GPS_TYPE", -1)

        # 4. Единый мост UE 5.2 (MTF-01 + TF-Luna + FRM1 камеры + ArUco + 2x2 MP4/Live)
        bridge_cmd = [
            sys.executable,
            "-u",
            str(UE5_SIM_DIR / "ue5_bridge.py"),
            "--airsim-host",
            win_host,
            "--airsim-port",
            str(args.airsim_port),
            "--mavlink",
            "tcp:127.0.0.1:5773",
            "--cam-left-port",
            "5601",
            "--cam-right-port",
            "5602",
            "--preview-port",
            str(args.preview_port),
            "--aruco-file",
            str(ARUCO_FILE),
            "--cam-hz",
            str(args.video_fps),
        ]
        if args.record_video:
            bridge_cmd += ["--video-dir", str(run_dir / "videos")]
        bridge_log = (run_dir / "ue5_bridge.log").open("w", encoding="utf-8")
        bridge_proc = subprocess.Popen(bridge_cmd, stdout=bridge_log, stderr=subprocess.STDOUT)

        # Ожидание EKF3 origin и сенсоров MTF-01/TF-Luna
        print("[ue5] waiting for GPS-denied EKF3 origin & MTF-01/TF-Luna streams...", flush=True)
        t_ekf = time.monotonic()
        while time.monotonic() - t_ekf < 40.0:
            _drain_telemetry(m, state)
            if (
                state["ekf_origin"]
                and state["dist_down"] is not None
                and state["dist_down"] < 2.0
                and time.monotonic() - t_ekf >= 16.0
            ):
                break
            time.sleep(0.1)
        print(
            f"[ue5] EKF3 ready (dt={time.monotonic()-t_ekf:.1f}s, origin={state['ekf_origin']}, "
            f"gps_type={state['gps_type_param']}, gps_fix={state['gps_fix']}, "
            f"down={state['dist_down']}, L={state['dist_left']}, R={state['dist_right']})",
            flush=True,
        )
        if state["gps_fix_max"] != 0:
            raise RuntimeError(f"Нарушен GPS-denied: GPS_RAW_INT.fix_type={state['gps_fix_max']} != 0")

        # 5. Два параллельных реальных barcode_reader.py (левая и правая камеры)
        reader_cfg = str(SIM_DIR / "configs" / "barcode_reader_sim_dv20.yaml")
        rl_log = (run_dir / "barcode_reader_left.log").open("w", encoding="utf-8")
        reader_left_proc = subprocess.Popen(
            [
                sys.executable,
                "-u",
                str(REPO_ROOT / "real" / "onboard" / "barcode_reader.py"),
                "--config",
                reader_cfg,
                "--source",
                "stream",
                "--input",
                "tcp://127.0.0.1:5601",
                "--log-dir",
                str(scan_dir_left),
                "--pause-marker",
                str(PAUSE_MARKER_LEFT),
            ],
            stdout=rl_log,
            stderr=subprocess.STDOUT,
        )
        rr_log = (run_dir / "barcode_reader_right.log").open("w", encoding="utf-8")
        reader_right_proc = subprocess.Popen(
            [
                sys.executable,
                "-u",
                str(REPO_ROOT / "real" / "onboard" / "barcode_reader.py"),
                "--config",
                reader_cfg,
                "--source",
                "stream",
                "--input",
                "tcp://127.0.0.1:5602",
                "--log-dir",
                str(scan_dir_right),
                "--pause-marker",
                str(PAUSE_MARKER_RIGHT),
            ],
            stdout=rr_log,
            stderr=subprocess.STDOUT,
        )

        # 6. Реальный полётный контроллер fpv_handoff.py (--do shelf --shelf-mode corridor)
        handoff_env = os.environ.copy()
        handoff_env["DRONE_FC"] = "tcp:127.0.0.1:5772"
        hl_f = handoff_log_path.open("w", encoding="utf-8")
        handoff_proc = subprocess.Popen(
            [
                sys.executable,
                "-u",
                str(REPO_ROOT / "real" / "flight" / "ardupilot" / "fpv_handoff.py"),
                "--do",
                "shelf",
                "--shelf-mode",
                "corridor",
                "--take-mode",
                "loiter",
                "--go-ch",
                "0",
                "--corridor-length",
                f"{args.corridor_length:.2f}",
                "--corridor-tiers",
                args.corridor_tiers,
                "--corridor-cruise-us",
                str(args.corridor_cruise_us),
                "--corridor-yaw-max-us",
                str(args.corridor_yaw_max_us),
                "--shelf-climb-us",
                str(args.shelf_climb_us),
                "--shelf-descend-us",
                str(args.shelf_descend_us),
                "--shelf-pause-file",
                f"{PAUSE_MARKER_LEFT},{PAUSE_MARKER_RIGHT}",
                "--shelf-pause-ttl",
                "1.0",
                "--shelf-pause-max",
                "1.5",
                "--dist-min",
                f"{args.dist_min:.2f}",
                "--dist-retreat-us",
                "120",
                "--aruco-file",
                str(ARUCO_FILE),
                "--aruco-rel-fwd",
                "0.00",
                "--aruco-rel-right",
                "0.00",
                "--aruco-transit-alt-rel",
                "1.00",
                "--rc-timeout",
                "1.5",
                "--tel-timeout",
                "2.0",
                "--log",
                str(fpv_csv),
            ],
            env=handoff_env,
            stdout=hl_f,
            stderr=subprocess.STDOUT,
        )

        # Ожидание готовности fpv_handoff.py
        t_wait = time.monotonic()
        ready = False
        while time.monotonic() - t_wait < 30.0:
            if handoff_log_path.exists() and "Управление у пилота" in handoff_log_path.read_text(
                encoding="utf-8", errors="replace"
            ):
                ready = True
                break
            if handoff_proc.poll() is not None:
                break
            time.sleep(0.25)
        if not ready:
            txt = handoff_log_path.read_text(encoding="utf-8", errors="replace") if handoff_log_path.exists() else ""
            print(f"[ue5] ERR: fpv_handoff did not become ready:\n{txt}", flush=True)
            return 2
        print("[ue5] fpv_handoff preflight PASS — ready!", flush=True)

        # 7. Взлёт в GPS-denied LOITER с ArUco-площадки на высоту яруса 1
        mission_t0 = time.monotonic()
        rc.set_sticks(roll=1500, pitch=1500, thr=1000, yaw=1500)
        rc.set_mode("LOITER")
        if not _wait_cond(m, state, lambda s: s["mode"] == MODE_LOITER, 10.0, "LOITER"):
            raise RuntimeError("Не удалось переключить режим в LOITER")

        print("[ue5] arming in GPS-denied LOITER via CH5...", flush=True)
        for attempt in range(8):
            rc.set_arm(False)
            time.sleep(0.5)
            rc.set_arm(True)
            if _wait_cond(m, state, lambda s: s["armed"], 4.0, f"ARM try {attempt + 1}"):
                break
        if not state["armed"]:
            raise RuntimeError(f"Не удалось заармиться в LOITER; last_status={state['last_status']}")

        print(f"[ue5] climbing in LOITER to tier 1 ({args.hover_alt:.2f} m)...", flush=True)
        t_up = time.monotonic()
        rc.set_sticks(thr=1680)
        while time.monotonic() - t_up < 14.0:
            _drain_telemetry(m, state)
            cur_z = state["dist_down"] if state["dist_down"] is not None else state["rel_alt"]
            if cur_z >= args.hover_alt - 0.04:
                break
            time.sleep(0.05)
        rc.set_sticks(thr=1500)
        t_hold = time.monotonic()
        while time.monotonic() - t_hold < 2.0:
            _drain_telemetry(m, state)
            time.sleep(0.05)

        print(
            f"[ue5] Tier 1 hover: down={state['dist_down']}m baro={state['baro_alt']:.2f}m "
            f"yaw={state['yaw_deg']:+.1f}deg L={state['dist_left']} R={state['dist_right']} -> CH6 UP (Pi)!",
            flush=True,
        )
        rc.set_pi_switch(True)

        # 8. Мониторинг автономного 4-ярусного прохода + тест 4-осевого перехвата + посадка на ArUco
        t_pass = time.monotonic()
        t_last_log = t_pass
        nudged_sticks = False
        nudge_t0: float | None = None
        last_phase = ""
        while time.monotonic() - t_pass < args.max_pass_sec:
            _drain_telemetry(m, state)
            elapsed = time.monotonic() - t_pass
            phase = _last_csv_phase(fpv_csv)
            if phase and phase != last_phase:
                last_phase = phase
                print(
                    f"[ue5] t+{elapsed:5.1f}s PHASE -> '{phase}' "
                    f"ned=({state['ned_x']:+.2f},{state['ned_y']:+.2f},{state['ned_z']:+.2f}) "
                    f"down={state['dist_down']} yaw={state['yaw_deg']:+.1f}deg "
                    f"L={state['dist_left']} R={state['dist_right']}",
                    flush=True,
                )
            if time.monotonic() - t_last_log >= 8.0:
                t_last_log = time.monotonic()
                print(
                    f"[ue5] t+{elapsed:5.1f}s ned=({state['ned_x']:+.2f},{state['ned_y']:+.2f},{state['ned_z']:+.2f}) "
                    f"down={state['dist_down']} baro={state['baro_alt']:.2f}m "
                    f"yaw={state['yaw_deg']:+.1f}deg L={state['dist_left']} R={state['dist_right']} phase='{phase}'",
                    flush=True,
                )

            if not nudged_sticks and elapsed >= 3.0 and "ярус 1" in phase:
                rc.set_sticks(roll=1620, pitch=1380, thr=1500, yaw=1500)
                nudged_sticks = True
                nudge_t0 = time.monotonic()
                print("[ue5] pilot stick nudge test (roll=1620, pitch=1380) during Pi ownership", flush=True)
            elif nudged_sticks and nudge_t0 is not None and (time.monotonic() - nudge_t0) >= 1.5:
                rc.set_sticks(roll=1500, pitch=1500, thr=1500, yaw=1500)
                nudge_t0 = None

            if not state["armed"] and elapsed > 2.0:
                print(f"[ue5] ABORT pass: disarmed unexpectedly at t+{elapsed:.1f}s", flush=True)
                break
            if "завершён" in phase:
                print(f"[ue5] autonomous 4-tier corridor + ArUco approach DONE at t+{elapsed:.1f}s!", flush=True)
                break
            if handoff_proc.poll() is not None:
                print(f"[ue5] fpv_handoff exited at t+{elapsed:.1f}s (rc={handoff_proc.returncode})", flush=True)
                break
            time.sleep(0.1)

        # 9. Финальное касание на ArUco: CH6 DOWN -> LAND -> автодизарм
        print("[ue5] flipping CH6 DOWN (pilot) -> LAND on ArUco pad...", flush=True)
        rc.set_sticks(roll=1500, pitch=1500, thr=1500, yaw=1500)
        rc.set_pi_switch(False)
        time.sleep(0.25)
        rc.set_mode("LAND")
        _wait_cond(m, state, lambda s: not s["armed"], 30.0, "LAND & DISARM")
        rc.set_arm(False)
        rc.set_sticks(thr=1000)
        time.sleep(1.0)

        # Точная ошибка посадки по AirSim ground-truth (старт дрона = центр площадки ArUco ID=0)
        try:
            _, air_client = ue5_scene_setup._connect_airsim(win_host, args.airsim_port)
            vp = air_client.simGetVehiclePose("Copter").position
            landing_xy_rel = (float(vp.x_val), float(vp.y_val))
            landing_err_m = math.hypot(landing_xy_rel[0], landing_xy_rel[1])
            print(
                f"[ue5] LANDED rel_to_ArUco=({landing_xy_rel[0]:+.3f}, {landing_xy_rel[1]:+.3f}, {vp.z_val:+.3f}) "
                f"-> error={landing_err_m:.3f} m",
                flush=True,
            )
        except Exception as exc:
            print(f"[ue5] WARN could not read AirSim final pose: {exc}", flush=True)

    finally:
        _stop_proc(reader_left_proc, "barcode_reader_left")
        _stop_proc(reader_right_proc, "barcode_reader_right")
        _stop_proc(handoff_proc, "fpv_handoff")
        rc.stop()
        _stop_proc(bridge_proc, "ue5_bridge", timeout=20.0)
        _stop_proc(sitl_proc, "arducopter", signal.SIGTERM)
        _stop_proc(relay_proc, "servo_udp2tcp", signal.SIGTERM)

    flight_duration_s = time.monotonic() - mission_t0

    # 10. Разбор полётного лога fpv_report.py + проверка MP4 + сборка отчётов (.md + .xlsx)
    if fpv_csv.exists():
        r_fpv = subprocess.run(
            [sys.executable, str(REPO_ROOT / "real" / "flight" / "ardupilot" / "fpv_report.py"), str(fpv_csv)],
            capture_output=True,
            text=True,
        )
        (run_dir / "fpv_report.txt").write_text(r_fpv.stdout + "\n" + r_fpv.stderr, encoding="utf-8")
        print(r_fpv.stdout.strip(), flush=True)

    if args.record_video:
        vid_ok, vid_notes = _check_videos_ffprobe(run_dir / "videos")
        print(f"[ue5] videos valid={vid_ok}: " + "; ".join(vid_notes), flush=True)

    left_csvs = sorted(scan_dir_left.glob("scan_*.csv"))
    right_csvs = sorted(scan_dir_right.glob("scan_*.csv"))
    scan_inputs = [str(p) for p in (left_csvs + right_csvs) if not p.name.endswith("_perf.csv")]
    if scan_inputs:
        expected_ue5 = ue5_scene_setup.write_ue5_expected_csv(
            SIM_DIR / "assets" / "print_out" / "expected_codes.csv",
            run_dir / "expected_codes_ue5.csv",
        )
        meta_path = run_dir / "mission_meta.json"
        meta_path.write_text(
            json.dumps(
                {
                    "simulator": "Unreal Engine 5.2 (factory.umap) + Cosys-AirSim + ArduCopter SITL",
                    "gps_denied": state["gps_fix_max"] == 0 and state["gps_type_param"] in (None, 0),
                    "gps_type": state["gps_type_param"] if state["gps_type_param"] is not None else 0,
                    "gps_fix_max": state["gps_fix_max"],
                    "flight_duration_s": round(flight_duration_s, 1),
                    "aruco_id": 0,
                    "landing_xy_rel": [round(landing_xy_rel[0], 4), round(landing_xy_rel[1], 4)],
                    "aruco_landing_error_m": round(landing_err_m, 4),
                    "route_summary": (
                        f"UE 5.2 factory.umap двухсторонний коридор 3.5 м (L+R), "
                        f"4 яруса (0.65/1.70/3.12/4.57 м), длина {args.corridor_length:.1f} м, "
                        f"посадка ArUco ID=0 (ошибка {landing_err_m:.3f} м)"
                    ),
                },
                indent=2,
                ensure_ascii=False,
            ),
            encoding="utf-8",
        )
        rep_cmd = [
            sys.executable,
            str(REPO_ROOT / "real" / "report" / "make_report.py"),
            *scan_inputs,
            "--expected",
            str(expected_ue5),
            "--out",
            str(run_dir / "inventory_report.md"),
            "--xlsx",
            str(run_dir / "inventory_report.xlsx"),
            "--mission-meta",
            str(meta_path),
        ]
        if fpv_csv.exists():
            rep_cmd += ["--flight-log", str(fpv_csv)]
        subprocess.run(rep_cmd, check=False)
        print(f"[ue5] reports -> {run_dir / 'inventory_report.xlsx'}", flush=True)

    return 0


if __name__ == "__main__":
    sys.exit(main())
