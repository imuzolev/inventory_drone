#!/usr/bin/env python3
"""Сквозной 3D-прогон двухстороннего складского коридора: проход по 4 ярусам с разворотами 180° +
одновременное сканирование левого и правого стеллажей + посадка на ArUco + Excel (.xlsx).

Запускает РЕАЛЬНЫЕ модули борта без подмены алгоритмов:
  - `real/flight/ardupilot/fpv_handoff.py --do shelf --shelf-mode corridor --take-mode loiter --aruco-file ...`
  - `real/flight/ardupilot/aruco_landing.py` (через `sim/bridges/gz_aruco_bridge.py`, нижняя камера)
  - ДВА параллельных экземпляра `real/onboard/barcode_reader.py --source stream` (левая + правая камеры)
  - `real/flight/ardupilot/fpv_report.py`
  - `real/report/make_report.py <left_csv> <right_csv> --flight-log --xlsx --mission-meta`

Маршрут (GPS-denied, `GPS_TYPE=0`, MTF-01 + боковые TF-Luna, полный 4-осевой перехват под `CH6`):
  1. Взлёт с ArUco ID=0 на входе в коридор `(-2.60, 0.00)` на высоту яруса 1 (`0.50 м`), нос вдоль `+X`.
  2. Ярус 1 (`0.50 м`): полёт вдоль обоих стеллажей `(-2.60 -> +2.30)`, одновременное чтение L и R.
  3. Разворот на 180° + подъём на ярус 2 (`1.00 м`).
  4. Ярус 2 (`1.00 м`): полёт обратно `(+2.30 -> -2.60)`, одновременное чтение L и R.
  5. Разворот на 180° + подъём на ярус 3 (`1.50 м`) -> полёт `(-2.60 -> +2.30)`.
  6. Разворот на 180° + подъём на ярус 4 (`2.00 м`) -> полёт `(+2.30 -> -2.60)` прямо к точке старта.
  7. Визуальное центрирование нижней камерой на ArUco ID=0, точная посадка (`< 0.20 м`) и дизарм.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import signal
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")

from pymavlink import mavutil  # noqa: E402
import gz.transport13 as gzt  # noqa: E402
from gz.msgs10.odometry_pb2 import Odometry  # noqa: E402

REPO_ROOT = Path(__file__).resolve().parents[2]
SIM_DIR = REPO_ROOT / "sim"
sys.path.insert(0, str(SIM_DIR / "bridges"))
sys.path.insert(0, str(REPO_ROOT / "real" / "flight" / "ardupilot"))
sys.path.insert(0, str(REPO_ROOT / "real" / "report"))
from virtual_rc import VirtualRC  # noqa: E402
import fpv_report  # noqa: E402

ARDUPILOT_DIR = Path(os.environ.get("ARDUPILOT_DIR", "/home/imuzolev/ardupilot"))
ARDUPILOT_GZ_DIR = Path(os.environ.get("ARDUPILOT_GZ_DIR", "/home/imuzolev/ardupilot_gazebo"))
SITL_BIN = ARDUPILOT_DIR / "build" / "sitl" / "bin" / "arducopter"
PAUSE_MARKER_LEFT = Path("/dev/shm/inventory-barcode-pause-left")
PAUSE_MARKER_RIGHT = Path("/dev/shm/inventory-barcode-pause-right")
ARUCO_FILE = Path("/dev/shm/inventory-aruco-target.json")

ARUCO_PAD_X = -2.60
ARUCO_PAD_Y = 0.00
MODE_LOITER = 5
DIST_ORIENT_FORWARD = 0
DIST_ORIENT_RIGHT = 2
DIST_ORIENT_LEFT = 6
DIST_ORIENT_DOWN = 25


def _sim_env() -> dict[str, str]:
    env = os.environ.copy()
    env["PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION"] = "python"
    env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = (
        f"{ARDUPILOT_GZ_DIR / 'build'}:{env.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')}"
    )
    env["GZ_SIM_RESOURCE_PATH"] = (
        f"{SIM_DIR / 'models'}:{SIM_DIR / 'worlds'}:{ARDUPILOT_GZ_DIR / 'models'}:"
        f"{env.get('GZ_SIM_RESOURCE_PATH', '')}"
    )
    return env


def _stop_proc(
    proc: subprocess.Popen | None, name: str, sig: int = signal.SIGINT, timeout: float = 8.0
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
    print(f"[s3] stopped {name} (rc={proc.returncode})", flush=True)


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
                if "PreArm:" in txt or "EKF3" in txt or "Arming" in txt or "Disarming" in txt:
                    print(f"[sitl] {txt}", flush=True)


def _wait_cond(m, state: dict, pred, timeout_s: float, label: str) -> bool:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        _drain_telemetry(m, state)
        if pred(state):
            return True
        time.sleep(0.05)
    print(f"[s3] TIMEOUT waiting for {label}; state={state}", flush=True)
    return False


def _last_csv_phase_and_dist(path: Path) -> tuple[str, str]:
    if not path.exists():
        return "", ""
    try:
        with path.open(encoding="utf-8") as f:
            lines = f.readlines()
        if len(lines) < 2:
            return "", ""
        row = next(csv.reader([lines[-1]]))
        phase = row[25] if len(row) > 25 else ""
        dist = row[36] if len(row) > 36 else ""
        return phase, dist
    except OSError:
        return "", ""


def _wait_handoff_ready(proc: subprocess.Popen, log_path: Path, timeout_s: float = 25.0) -> bool:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        if log_path.exists():
            txt = log_path.read_text(encoding="utf-8", errors="replace")
            if "Управление у пилота" in txt:
                return True
        if proc.poll() is not None:
            txt = log_path.read_text(encoding="utf-8", errors="replace") if log_path.exists() else ""
            print(f"[s3] fpv_handoff exited early (rc={proc.returncode}):\n{txt}", flush=True)
            return False
        time.sleep(0.2)
    return False


def _check_videos_ffprobe(video_dir: Path) -> tuple[bool, list[str]]:
    expected_mp4 = [
        "cam_left.mp4",
        "cam_right.mp4",
        "cam_downward.mp4",
        "cam_3rd_person.mp4",
        "cam_top.mp4",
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
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--headless", action="store_true", help="запустить Gazebo без GUI (gz sim -s -r)")
    ap.add_argument("--visual-flow", action="store_true", help="включить --visual-flow в gz_sensors_bridge.py")
    ap.add_argument("--corridor-length", type=float, default=4.90, help="длина прохода вдоль стеллажей, м")
    ap.add_argument(
        "--corridor-tiers",
        default="0.0,0.50,1.00,1.50",
        help="относительные высоты ярусов сверх высоты висения, м",
    )
    ap.add_argument("--corridor-cruise-us", type=int, default=145, help="отклонение pitch вдоль прохода, мкс")
    ap.add_argument("--corridor-yaw-max-us", type=int, default=180, help="макс. отклонение yaw при развороте 180°, мкс")
    ap.add_argument("--shelf-climb-us", type=int, default=105)
    ap.add_argument("--shelf-descend-us", type=int, default=95)
    ap.add_argument("--hover-alt", type=float, default=0.50, help="начальная высота висения (ярус 1), м")
    ap.add_argument("--dist-min", type=float, default=1.00, help="порог боковой защиты от сближения со стеллажом, м")
    ap.add_argument("--max-pass-sec", type=float, default=280.0, help="таймаут полного маршрута 4 ярусов + ArUco, с")
    ap.add_argument("--record-video", action="store_true", help="записывать MP4 со всех камер + 2x2 quad")
    ap.add_argument("--video-fps", type=float, default=12.0, help="FPS записи видео")
    ap.add_argument("--preview-port", type=int, default=0, help="TCP-порт live-просмотрщика (0 = выкл)")
    ap.add_argument("--out-dir", type=Path, default=None)
    args = ap.parse_args(argv)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    run_dir = args.out_dir or (SIM_DIR / "out" / f"s3_{stamp}")
    sitl_work = run_dir / "sitl_work"
    scan_dir_left = run_dir / "scan_logs_left"
    scan_dir_right = run_dir / "scan_logs_right"
    sitl_work.mkdir(parents=True, exist_ok=True)
    scan_dir_left.mkdir(parents=True, exist_ok=True)
    scan_dir_right.mkdir(parents=True, exist_ok=True)
    for shm in (PAUSE_MARKER_LEFT, PAUSE_MARKER_RIGHT, ARUCO_FILE):
        if shm.exists():
            shm.unlink()

    env = _sim_env()
    rc = VirtualRC(host="127.0.0.1", port=5501, hz=50.0)

    gz_proc = sitl_proc = cam_left_proc = cam_right_proc = None
    sensors_proc = aruco_proc = recorder_proc = handoff_proc = None
    reader_left_proc = reader_right_proc = None
    fpv_csv = run_dir / "fpv_0001.csv"
    handoff_stdout = run_dir / "fpv_handoff.log"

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
        "yaw_deg": 90.0,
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
    odom_state = {"x": ARUCO_PAD_X, "y": ARUCO_PAD_Y, "z": 0.20, "ready": False}
    mission_t0 = time.monotonic()
    seen_phases: list[str] = []
    landing_xy: tuple[float, float] = (0.0, 0.0)
    landing_err_m: float = 99.0

    try:
        # 1. Gazebo Harmonic (двухсторонний коридор: Левый + Правый стеллажи + ArUco)
        gz_cmd = ["gz", "sim"] + (["-s", "-r"] if args.headless else ["-r"]) + [
            str(SIM_DIR / "worlds" / "warehouse_inventory.sdf")
        ]
        print(f"[s3] starting Gazebo ({'headless' if args.headless else 'GUI'}) -> {run_dir}", flush=True)
        gz_log = (run_dir / "gazebo.log").open("w", encoding="utf-8")
        gz_proc = subprocess.Popen(gz_cmd, env=env, stdout=gz_log, stderr=subprocess.STDOUT)
        time.sleep(2.5)

        # 2. ArduCopter SITL (GPS-denied + MTF-01 + TF-Luna)
        defaults = ",".join(
            [
                str(ARDUPILOT_DIR / "Tools" / "autotest" / "default_params" / "copter.parm"),
                str(ARDUPILOT_DIR / "Tools" / "autotest" / "default_params" / "gazebo-iris.parm"),
                str(SIM_DIR / "configs" / "sitl_s1_base.parm"),
                str(SIM_DIR / "configs" / "sitl_s2_sensors.parm"),
            ]
        )
        sitl_cmd = [
            str(SITL_BIN),
            "-S",
            "-I0",
            "--model",
            "JSON",
            "--speedup",
            "1",
            "--wipe",
            "--defaults",
            defaults,
            "--rc-in-port",
            "5501",
        ]
        print("[s3] starting ArduCopter SITL (GPS-denied + MTF-01 + side/front TF-Luna)...", flush=True)
        sitl_log = (run_dir / "sitl.log").open("w", encoding="utf-8")
        sitl_proc = subprocess.Popen(
            sitl_cmd, cwd=str(sitl_work), env=env, stdout=sitl_log, stderr=subprocess.STDOUT
        )

        # 3. Мосты: виртуальный пульт, левая и правая камеры, MTF-01/TF-Luna, нижняя камера ArUco, видеозапись
        rc.start()

        cam_l_log = (run_dir / "cam_bridge_left.log").open("w", encoding="utf-8")
        cam_left_proc = subprocess.Popen(
            [
                sys.executable,
                str(SIM_DIR / "bridges" / "gz_cam_bridge.py"),
                "--topic",
                "/iris_inventory/cam_left/image",
                "--port",
                "5601",
            ],
            env=env,
            stdout=cam_l_log,
            stderr=subprocess.STDOUT,
        )

        cam_r_log = (run_dir / "cam_bridge_right.log").open("w", encoding="utf-8")
        cam_right_proc = subprocess.Popen(
            [
                sys.executable,
                str(SIM_DIR / "bridges" / "gz_cam_bridge.py"),
                "--topic",
                "/iris_inventory/cam_right/image",
                "--port",
                "5602",
            ],
            env=env,
            stdout=cam_r_log,
            stderr=subprocess.STDOUT,
        )

        sensors_log = (run_dir / "sensors_bridge.log").open("w", encoding="utf-8")
        sensors_cmd = [
            sys.executable,
            "-u",
            str(SIM_DIR / "bridges" / "gz_sensors_bridge.py"),
            "--mavlink",
            "tcp:127.0.0.1:5763",
        ]
        if args.visual_flow:
            sensors_cmd.append("--visual-flow")
        sensors_proc = subprocess.Popen(
            sensors_cmd, env=env, stdout=sensors_log, stderr=subprocess.STDOUT
        )

        aruco_log = (run_dir / "aruco_bridge.log").open("w", encoding="utf-8")
        aruco_proc = subprocess.Popen(
            [
                sys.executable,
                "-u",
                str(SIM_DIR / "bridges" / "gz_aruco_bridge.py"),
                "--out-file",
                str(ARUCO_FILE),
            ],
            env=env,
            stdout=aruco_log,
            stderr=subprocess.STDOUT,
        )

        if args.record_video or args.preview_port > 0:
            video_dir = run_dir / "videos"
            rec_log = (run_dir / "video_recorder.log").open("w", encoding="utf-8")
            rec_cmd = [
                sys.executable,
                "-u",
                str(SIM_DIR / "bridges" / "gz_video_recorder.py"),
                "--mode",
                "corridor",
                "--out-dir",
                str(video_dir),
                "--fps",
                f"{args.video_fps:.1f}",
            ]
            if args.preview_port > 0:
                rec_cmd += ["--preview-port", str(args.preview_port)]
            print(
                f"[s3] starting gz_video_recorder.py (corridor) -> {video_dir}"
                + (f" (live tcp:{args.preview_port})" if args.preview_port > 0 else ""),
                flush=True,
            )
            recorder_proc = subprocess.Popen(
                rec_cmd, env=env, stdout=rec_log, stderr=subprocess.STDOUT
            )

        # 4. Подключение наблюдателя пилота к SERIAL0 (tcp:127.0.0.1:5760)
        m = None
        for _ in range(30):
            cand = None
            try:
                cand = mavutil.mavlink_connection("tcp:127.0.0.1:5760")
                hb = cand.wait_heartbeat(timeout=10)
            except Exception:
                hb = None
            if hb is not None and cand is not None:
                m = cand
                break
            if cand is not None:
                try:
                    cand.close()
                except Exception:
                    pass
            time.sleep(0.5)
        if m is None:
            raise RuntimeError("Не удалось подключиться к SITL tcp:127.0.0.1:5760")
        print(f"[s3] SITL connected (sys={m.target_system})", flush=True)

        for msg_id, us in (
            (24, 500000),
            (29, 100000),
            (30, 50000),
            (32, 50000),
            (33, 50000),
            (132, 50000),
        ):
            m.mav.command_long_send(
                m.target_system, m.target_component, 511, 0, msg_id, us, 0, 0, 0, 0, 0
            )
        m.mav.param_request_read_send(m.target_system, m.target_component, b"GPS_TYPE", -1)

        gz_node = gzt.Node()

        def _on_odom(msg: Odometry) -> None:
            odom_state["x"] = msg.pose.position.x
            odom_state["y"] = msg.pose.position.y
            odom_state["z"] = msg.pose.position.z
            odom_state["ready"] = True

        gz_node.subscribe(Odometry, "/iris_inventory/odometry", _on_odom)

        print("[s3] waiting for GPS-denied EKF3 origin & MTF-01/TF-Luna streams...", flush=True)
        t_ekf = time.monotonic()
        while time.monotonic() - t_ekf < 35.0:
            _drain_telemetry(m, state)
            if (
                state["ekf_origin"]
                and state["dist_down"] is not None
                and state["gps_msgs"] >= 1
                and time.monotonic() - t_ekf >= 18.0
            ):
                break
            time.sleep(0.1)
        print(
            f"[s3] EKF3 ready (dt={time.monotonic()-t_ekf:.1f}s, origin={state['ekf_origin']}, "
            f"gps_type={state['gps_type_param']}, gps_fix={state['gps_fix']}, "
            f"down={state['dist_down']}, left={state['dist_left']}, right={state['dist_right']})",
            flush=True,
        )
        if state["gps_fix_max"] != 0:
            raise RuntimeError(f"Нарушен GPS-denied: GPS_RAW_INT.fix_type={state['gps_fix_max']} != 0")
        if state["gps_type_param"] not in (None, 0):
            raise RuntimeError(f"Нарушен GPS-denied: GPS_TYPE={state['gps_type_param']} != 0")

        # 5. Запуск РЕАЛЬНОГО fpv_handoff.py (двухсторонний коридор по 4 ярусам с разворотами 180° + ArUco)
        handoff_env = env.copy()
        handoff_env["DRONE_FC"] = "tcp:127.0.0.1:5762"
        handoff_f = handoff_stdout.open("w", encoding="utf-8")
        pause_files = f"{PAUSE_MARKER_LEFT},{PAUSE_MARKER_RIGHT}"
        handoff_cmd = [
            sys.executable,
            "-u",
            str(REPO_ROOT / "real" / "flight" / "ardupilot" / "fpv_handoff.py"),
            "--do",
            "shelf",
            "--shelf-mode",
            "corridor",
            "--go-ch",
            "0",
            "--take-mode",
            "loiter",
            "--corridor-length",
            f"{args.corridor_length:.2f}",
            "--corridor-tiers",
            str(args.corridor_tiers),
            "--corridor-cruise-us",
            str(args.corridor_cruise_us),
            "--corridor-yaw-max-us",
            str(args.corridor_yaw_max_us),
            "--shelf-climb-us",
            str(args.shelf_climb_us),
            "--shelf-descend-us",
            str(args.shelf_descend_us),
            "--shelf-pause-file",
            pause_files,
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
            "1.15",
            "--rc-timeout",
            "1.5",
            "--tel-timeout",
            "2.0",
            "--log",
            str(fpv_csv),
        ]
        print("[s3] starting real fpv_handoff.py (--do shelf --shelf-mode corridor + ArUco)...", flush=True)
        handoff_proc = subprocess.Popen(
            handoff_cmd, env=handoff_env, stdout=handoff_f, stderr=subprocess.STDOUT
        )
        if not _wait_handoff_ready(handoff_proc, handoff_stdout, timeout_s=25.0):
            raise RuntimeError(f"fpv_handoff.py не прошёл preflight; см. {handoff_stdout}")
        print("[s3] fpv_handoff preflight PASS — ready!", flush=True)

        # 6. Одновременный запуск ДВУХ реальных читалок barcode_reader.py (левая и правая камеры)
        reader_l_log = (run_dir / "barcode_reader_left_stdout.log").open("w", encoding="utf-8")
        reader_left_proc = subprocess.Popen(
            [
                sys.executable,
                str(REPO_ROOT / "real" / "onboard" / "barcode_reader.py"),
                "--config",
                str(SIM_DIR / "configs" / "barcode_reader_sim_dv20.yaml"),
                "--source",
                "stream",
                "--input",
                "tcp://127.0.0.1:5601",
                "--log-dir",
                str(scan_dir_left),
                "--pause-marker",
                str(PAUSE_MARKER_LEFT),
            ],
            env=env,
            stdout=reader_l_log,
            stderr=subprocess.STDOUT,
        )

        reader_r_log = (run_dir / "barcode_reader_right_stdout.log").open("w", encoding="utf-8")
        reader_right_proc = subprocess.Popen(
            [
                sys.executable,
                str(REPO_ROOT / "real" / "onboard" / "barcode_reader.py"),
                "--config",
                str(SIM_DIR / "configs" / "barcode_reader_sim_dv20.yaml"),
                "--source",
                "stream",
                "--input",
                "tcp://127.0.0.1:5602",
                "--log-dir",
                str(scan_dir_right),
                "--pause-marker",
                str(PAUSE_MARKER_RIGHT),
            ],
            env=env,
            stdout=reader_r_log,
            stderr=subprocess.STDOUT,
        )
        print("[s3] started BOTH real barcode_reader.py instances (left tcp:5601 + right tcp:5602)", flush=True)
        time.sleep(1.5)
        for name, proc, log_p in (
            ("barcode_reader_left", reader_left_proc, run_dir / "barcode_reader_left_stdout.log"),
            ("barcode_reader_right", reader_right_proc, run_dir / "barcode_reader_right_stdout.log"),
        ):
            if proc.poll() is not None:
                err_txt = log_p.read_text(encoding="utf-8", errors="replace") if log_p.exists() else ""
                raise RuntimeError(f"{name} завершился при старте (rc={proc.returncode}):\n{err_txt}")

        # 7. Взлёт в GPS-denied LOITER с ArUco-площадки (-2.60, 0.00) на высоту яруса 1 (0.50 м)
        mission_t0 = time.monotonic()
        rc.set_sticks(roll=1500, pitch=1500, thr=1000, yaw=1500)
        rc.set_mode("LOITER")
        if not _wait_cond(m, state, lambda s: s["mode"] == MODE_LOITER, 8.0, "LOITER"):
            raise RuntimeError("Не удалось переключить режим в LOITER")

        print("[s3] arming in GPS-denied LOITER via CH5...", flush=True)
        for attempt in range(6):
            rc.set_arm(False)
            time.sleep(0.5)
            rc.set_arm(True)
            if _wait_cond(m, state, lambda s: s["armed"], 4.0, f"ARM LOITER try {attempt + 1}"):
                break
        if not state["armed"]:
            raise RuntimeError(f"Не удалось заармиться в LOITER; last_status={state['last_status']}")

        print(f"[s3] climbing in LOITER over ArUco pad to tier 1 ({args.hover_alt:.2f} m)...", flush=True)
        t_up = time.monotonic()
        rc.set_sticks(thr=1680)
        while time.monotonic() - t_up < 12.0:
            _drain_telemetry(m, state)
            cur_z = odom_state["z"] if odom_state["ready"] else state["rel_alt"]
            if cur_z >= args.hover_alt - 0.04:
                break
            time.sleep(0.05)
        rc.set_sticks(thr=1500)

        t_hold = time.monotonic()
        while time.monotonic() - t_hold < 2.2:
            _drain_telemetry(m, state)
            time.sleep(0.05)

        print(
            f"[s3] Tier 1 hover stable: odom=({odom_state['x']:+.2f},{odom_state['y']:+.2f},{odom_state['z']:.2f}), "
            f"yaw={state['yaw_deg']:+.1f}deg, left={state['dist_left']}, right={state['dist_right']} -> flipping CH6 UP (Pi)",
            flush=True,
        )

        # 8. Автономный проход по 4 ярусам с разворотами 180° + посадка на ArUco под CH6 UP
        rc.set_pi_switch(True)
        t_pass = time.monotonic()
        t_last_log = t_pass
        nudged_sticks = False
        nudge_t0 = None
        last_phase = ""

        while time.monotonic() - t_pass < args.max_pass_sec:
            _drain_telemetry(m, state)
            elapsed = time.monotonic() - t_pass
            phase, _csv_dist = _last_csv_phase_and_dist(fpv_csv)

            if phase and phase != last_phase:
                last_phase = phase
                seen_phases.append(phase)
                print(
                    f"[s3] t+{elapsed:5.1f}s PHASE -> '{phase}' "
                    f"odom=({odom_state['x']:+.2f},{odom_state['y']:+.2f},{odom_state['z']:.2f}) "
                    f"yaw={state['yaw_deg']:+.1f}deg L={state['dist_left']} R={state['dist_right']}",
                    flush=True,
                )

            if time.monotonic() - t_last_log >= 5.0:
                t_last_log = time.monotonic()
                print(
                    f"[s3] t+{elapsed:5.1f}s odom=({odom_state['x']:+.2f},{odom_state['y']:+.2f},{odom_state['z']:.2f}) "
                    f"yaw={state['yaw_deg']:+.1f}deg baro={state['baro_alt']:.2f}m "
                    f"L={state['dist_left']} R={state['dist_right']} phase='{phase}'",
                    flush=True,
                )

            # Тест 4-осевого перехвата на ярусе 1: шевелим стики пилота
            if not nudged_sticks and elapsed >= 3.0 and "ярус 1" in phase:
                rc.set_sticks(roll=1620, pitch=1380, thr=1500, yaw=1500)
                nudged_sticks = True
                nudge_t0 = time.monotonic()
                print("[s3] pilot stick nudge test (roll=1620, pitch=1380) during Pi ownership", flush=True)
            elif nudged_sticks and nudge_t0 is not None and (time.monotonic() - nudge_t0) >= 1.5:
                rc.set_sticks(roll=1500, pitch=1500, thr=1500, yaw=1500)
                nudge_t0 = None

            if not state["armed"] and elapsed > 2.0:
                print(f"[s3] ABORT pass: disarmed unexpectedly at t+{elapsed:.1f}s", flush=True)
                break

            if "завершён" in phase:
                print(
                    f"[s3] autonomous 4-tier corridor + ArUco approach DONE at t+{elapsed:.1f}s "
                    f"(odom=({odom_state['x']:+.2f},{odom_state['y']:+.2f},{odom_state['z']:.2f}))",
                    flush=True,
                )
                break
            time.sleep(0.1)

        # 9. Финальное вертикальное касание на ArUco: CH6 DOWN -> LAND -> автодизарм
        print("[s3] flipping CH6 DOWN (pilot) -> LAND on ArUco pad...", flush=True)
        rc.set_sticks(roll=1500, pitch=1500, thr=1500, yaw=1500)
        rc.set_pi_switch(False)
        time.sleep(0.25)
        rc.set_mode("LAND")
        _wait_cond(m, state, lambda s: not s["armed"], 25.0, "LAND & DISARM")
        rc.set_arm(False)
        rc.set_sticks(thr=1000)
        time.sleep(1.0)

        landing_xy = (float(odom_state["x"]), float(odom_state["y"]))
        landing_err_m = math.hypot(landing_xy[0] - ARUCO_PAD_X, landing_xy[1] - ARUCO_PAD_Y)
        print(
            f"[s3] LANDED at odom=({landing_xy[0]:+.3f}, {landing_xy[1]:+.3f}, {odom_state['z']:.3f}), "
            f"target ArUco=({ARUCO_PAD_X:+.2f}, {ARUCO_PAD_Y:+.2f}) -> error={landing_err_m:.3f} m",
            flush=True,
        )

    finally:
        _stop_proc(reader_left_proc, "barcode_reader_left", signal.SIGINT)
        _stop_proc(reader_right_proc, "barcode_reader_right", signal.SIGINT)
        _stop_proc(handoff_proc, "fpv_handoff", signal.SIGINT)
        rc.stop()
        _stop_proc(recorder_proc, "video_recorder", signal.SIGINT, timeout=20.0)
        _stop_proc(aruco_proc, "aruco_bridge", signal.SIGINT)
        _stop_proc(sensors_proc, "sensors_bridge", signal.SIGINT)
        _stop_proc(cam_left_proc, "cam_bridge_left", signal.SIGINT)
        _stop_proc(cam_right_proc, "cam_bridge_right", signal.SIGINT)
        _stop_proc(sitl_proc, "sitl", signal.SIGTERM)
        _stop_proc(gz_proc, "gazebo", signal.SIGTERM)

    flight_duration_s = time.monotonic() - mission_t0

    # 10. Метаданные миссии + отчёты fpv_report.py и make_report.py (.md + .xlsx) по ОБОИМ сканерам
    mission_meta = {
        "gps_denied": state["gps_fix_max"] == 0 and state["gps_type_param"] in (None, 0),
        "gps_type": state["gps_type_param"] if state["gps_type_param"] is not None else 0,
        "gps_fix_max": state["gps_fix_max"],
        "flight_duration_s": round(flight_duration_s, 1),
        "aruco_id": 0,
        "aruco_pad_xy": [ARUCO_PAD_X, ARUCO_PAD_Y],
        "landing_xy": [round(landing_xy[0], 4), round(landing_xy[1], 4)],
        "aruco_landing_error_m": round(landing_err_m, 4),
        "route_summary": (
            "Двухсторонний коридор (L+R): Ярус 1 (туда) -> разворот 180° -> Ярус 2 (обратно) -> "
            "разворот 180° -> Ярус 3 (туда) -> разворот 180° -> Ярус 4 (обратно) -> посадка на ArUco ID=0"
        ),
        "seen_phases": seen_phases,
    }
    meta_path = run_dir / "mission_meta.json"
    meta_path.write_text(json.dumps(mission_meta, ensure_ascii=False, indent=2), encoding="utf-8")

    print("\n=== fpv_report.py ===", flush=True)
    rep1 = subprocess.run(
        [sys.executable, str(REPO_ROOT / "real" / "flight" / "ardupilot" / "fpv_report.py"), str(fpv_csv)],
        capture_output=True,
        text=True,
    )
    print(rep1.stdout, flush=True)
    if rep1.stderr:
        print(rep1.stderr, file=sys.stderr, flush=True)

    scan_csvs_left = sorted(p for p in scan_dir_left.glob("scan_*.csv") if not p.name.endswith("_perf.csv"))
    scan_csvs_right = sorted(p for p in scan_dir_right.glob("scan_*.csv") if not p.name.endswith("_perf.csv"))
    scan_csvs = scan_csvs_left + scan_csvs_right
    if not scan_csvs_left or not scan_csvs_right:
        print(
            f"[s3] FAIL: нет scan_*.csv (left={len(scan_csvs_left)}, right={len(scan_csvs_right)})",
            file=sys.stderr,
            flush=True,
        )
        return 2

    md_report = run_dir / "inventory_report.md"
    xlsx_report = run_dir / "inventory_report.xlsx"
    print("=== make_report.py (LEFT + RIGHT) --flight-log --xlsx ===", flush=True)
    rep2 = subprocess.run(
        [
            sys.executable,
            str(REPO_ROOT / "real" / "report" / "make_report.py"),
            *[str(p) for p in scan_csvs],
            "--expected",
            str(SIM_DIR / "assets" / "print_out" / "expected_codes.csv"),
            "--flight-log",
            str(fpv_csv),
            "--out",
            str(md_report),
            "--xlsx",
            str(xlsx_report),
            "--mission-meta",
            str(meta_path),
        ],
        capture_output=True,
        text=True,
    )
    print(rep2.stdout, flush=True)
    if rep2.returncode != 0:
        print(rep2.stderr, file=sys.stderr, flush=True)
        return 3

    # 11. Строгая проверка всех критериев двухстороннего коридора
    fpv_rows = fpv_report.read(str(fpv_csv))
    bad_echo = sum(1 for r in fpv_rows if r["echo"] == 0)
    lost_rc = sum(1 for r in fpv_rows if r["rc_ok"] == 0)
    eps = fpv_report.episodes(fpv_rows)
    sh = fpv_report.shelf_summary(eps[0]) if eps else None

    import excel_export
    import make_report

    scan_rows = make_report.load_scans(scan_csvs)
    exp_rows = make_report.load_expected(SIM_DIR / "assets" / "print_out" / "expected_codes.csv", {"shelf"})
    pairing = excel_export.pair_cells_and_boxes(scan_rows, exp_rows)

    cell_pct = 100.0 * pairing.found_cells / max(1, pairing.total_cells)
    box_pct = 100.0 * pairing.found_boxes / max(1, pairing.total_boxes)
    pair_ok_pct = 100.0 * pairing.matched_ok / max(1, pairing.total_cells)

    left_recs = [r for r in pairing.records if r.side == "L"]
    right_recs = [r for r in pairing.records if r.side == "R"]
    left_ok_pct = 100.0 * sum(1 for r in left_recs if r.status == "OK") / max(1, len(left_recs))
    right_ok_pct = 100.0 * sum(1 for r in right_recs if r.status == "OK") / max(1, len(right_recs))

    all_phases_text = "\n".join(seen_phases)
    corridor_ok = (
        "ярус 1 (туда)" in all_phases_text
        and "разворот 1->2" in all_phases_text
        and "ярус 2 (обратно)" in all_phases_text
        and "разворот 2->3" in all_phases_text
        and "ярус 3 (туда)" in all_phases_text
        and "разворот 3->4" in all_phases_text
        and "ярус 4 (обратно)" in all_phases_text
    )

    xlsx_ok = False
    if xlsx_report.exists():
        import openpyxl

        wb = openpyxl.load_workbook(str(xlsx_report))
        xlsx_ok = (
            "Инвентаризация" in wb.sheetnames
            and "Сводка" in wb.sheetnames
            and wb["Инвентаризация"].max_row == pairing.total_cells + 1
        )
        wb.close()

    videos_ok = True
    video_notes: list[str] = []
    if args.record_video:
        videos_ok, video_notes = _check_videos_ffprobe(run_dir / "videos")

    checks = {
        "gps_denied_fix0": state["gps_msgs"] >= 1 and state["gps_fix_max"] == 0 and state["gps_type_param"] in (None, 0),
        "corridor_4_tiers_and_turns": corridor_ok,
        "echo_and_rc_zero_errors": bad_echo == 0 and lost_rc == 0,
        "rpy_4axis_zero_violations": sh is not None and sh["rpy_violations"] == 0,
        "left_rack_pairs_ge_80pct": left_ok_pct >= 80.0,
        "right_rack_pairs_ge_80pct": right_ok_pct >= 80.0,
        "qr_cells_ge_80pct": cell_pct >= 80.0,
        "qr_boxes_ge_80pct": box_pct >= 80.0,
        "qr_pairs_ok_ge_80pct": pair_ok_pct >= 80.0,
        "xlsx_valid": xlsx_ok,
        "aruco_landing_lt_20cm": landing_err_m < 0.20,
        "videos_valid": videos_ok,
    }
    all_ok = all(checks.values())
    print("\n=== S3 DUAL-SIDED CORRIDOR (4 TIERS + 180° TURNS + L/R QR + ARUCO + XLSX) CHECK ===", flush=True)
    for k, ok in checks.items():
        print(f"  [{'PASS' if ok else 'FAIL'}] {k}", flush=True)
    print(
        f"  QR summary: cells={pairing.found_cells}/{pairing.total_cells} ({cell_pct:.1f}%), "
        f"boxes={pairing.found_boxes}/{pairing.total_boxes} ({box_pct:.1f}%), "
        f"pairs_OK={pairing.matched_ok}/{pairing.total_cells} ({pair_ok_pct:.1f}%) "
        f"[L={left_ok_pct:.1f}%, R={right_ok_pct:.1f}%]",
        flush=True,
    )
    print(
        f"  ArUco landing: ({landing_xy[0]:+.3f}, {landing_xy[1]:+.3f}) vs "
        f"({ARUCO_PAD_X:+.2f}, {ARUCO_PAD_Y:+.2f}) -> err={landing_err_m:.3f} m",
        flush=True,
    )
    if video_notes:
        print("  Videos: " + "; ".join(video_notes), flush=True)
    print(f"  Artifacts: {run_dir}", flush=True)
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
