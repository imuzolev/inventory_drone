#!/usr/bin/env python3
"""Автоматический сквозной прогон Этапа S2 (GPS-denied: MTF-01 + TF-Luna + ветер).

Запускает РЕАЛЬНЫЕ модули борта без подмены алгоритмов:
  - `real/flight/ardupilot/fpv_handoff.py --do shelf --go-ch 0 --take-mode loiter --dist-target 1.5 --dist-min 1.0`
  - `real/onboard/barcode_reader.py --source stream --pause-marker /dev/shm/inventory-barcode-pause`
  - `real/flight/ardupilot/fpv_report.py`
  - `real/report/make_report.py --flight-log`

Сценарий виртуального пилота (UDP --rc-in-port 5501):
  1. Запустить Gazebo (warehouse_inventory.sdf), ArduCopter SITL (S1+S2, GPS_TYPE=0),
     gz_cam_bridge.py и gz_sensors_bridge.py (MTF-01 + TF-Luna -> tcp:127.0.0.1:5763).
  2. Подтвердить честный GPS-denied (GPS_TYPE=0 и GPS_RAW_INT.fix_type == 0) и готовность EKF3/MTF-01.
  3. Поднять fpv_handoff.py (--do shelf --take-mode loiter --dist-target 1.5 --dist-min 1.0) и barcode_reader.py.
  4. Перевести CH7 -> LOITER, CH5 -> ARM, подняться на ~0.50 м и зафиксировать удержание точки.
  5. Подать внешнее возмущение через `/world/warehouse_inventory/wrench/persistent`
     (боковое + к стеллажу на 2.8 с) и снять через `/world/warehouse_inventory/wrench/clear`,
     проверив удержание точки и возврат по odom и углам roll/pitch.
  6. Плавно подлететь ближе 1.0 м (~0.88 м до стеллажа) и поднять CH6 -> Pi:
     подтвердить срабатывание защиты `< 1.0 м`, отход к `~1.5 м` по TF-Luna и автономный проход `--do shelf`
     (с проверкой 4-осевого перехвата и пауз читалки).
  7. Опустить CH6 -> пилот, посадить в LAND и разоружить по CH5.
  8. Собрать отчёты (`fpv_report.py` и `make_report.py --flight-log`) и проверить все критерии S2.
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import re
import signal
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")

from pymavlink import mavutil  # noqa: E402
import gz.transport13 as gzt  # noqa: E402
from gz.msgs10.entity_pb2 import Entity  # noqa: E402
from gz.msgs10.entity_wrench_pb2 import EntityWrench  # noqa: E402
from gz.msgs10.odometry_pb2 import Odometry  # noqa: E402

REPO_ROOT = Path(__file__).resolve().parents[2]
SIM_DIR = REPO_ROOT / "sim"
sys.path.insert(0, str(SIM_DIR / "bridges"))
sys.path.insert(0, str(REPO_ROOT / "real" / "flight" / "ardupilot"))
from virtual_rc import VirtualRC  # noqa: E402
import fpv_report  # noqa: E402

ARDUPILOT_DIR = Path(os.environ.get("ARDUPILOT_DIR", "/home/imuzolev/ardupilot"))
ARDUPILOT_GZ_DIR = Path(os.environ.get("ARDUPILOT_GZ_DIR", "/home/imuzolev/ardupilot_gazebo"))
SITL_BIN = ARDUPILOT_DIR / "build" / "sitl" / "bin" / "arducopter"
PAUSE_MARKER = Path("/dev/shm/inventory-barcode-pause")

WRENCH_LINK_NAME = "iris_inventory::payload_link"
WRENCH_PERSISTENT_TOPIC = "/world/warehouse_inventory/wrench/persistent"
WRENCH_CLEAR_TOPIC = "/world/warehouse_inventory/wrench/clear"

MODE_LOITER = 5
DIST_ORIENT_FORWARD = 0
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
    proc: subprocess.Popen | None, name: str, sig: int = signal.SIGINT, timeout: float = 6.0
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
    print(f"[s2] stopped {name} (rc={proc.returncode})", flush=True)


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
                    state["dist_front_t"] = time.monotonic()
                elif msg.orientation == DIST_ORIENT_DOWN:
                    state["dist_down"] = cur / 100.0
                    state["dist_down_t"] = time.monotonic()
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
    print(f"[s2] TIMEOUT waiting for {label}; state={state}", flush=True)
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
            print(f"[s2] fpv_handoff exited early (rc={proc.returncode}):\n{txt}", flush=True)
            return False
        time.sleep(0.2)
    return False


def _publish_wrench(pub_persistent, fx: float, fy: float, fz: float = 0.0) -> None:
    msg = EntityWrench()
    msg.entity.name = WRENCH_LINK_NAME
    msg.entity.type = Entity.LINK
    msg.wrench.force.x = float(fx)
    msg.wrench.force.y = float(fy)
    msg.wrench.force.z = float(fz)
    pub_persistent.publish(msg)


def _clear_wrench(pub_clear) -> None:
    msg = Entity()
    msg.name = WRENCH_LINK_NAME
    msg.type = Entity.LINK
    pub_clear.publish(msg)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--headless", action="store_true", help="запустить Gazebo без GUI (gz sim -s -r)")
    ap.add_argument("--visual-flow", action="store_true", help="включить --visual-flow в gz_sensors_bridge.py")
    ap.add_argument("--shelf-top", type=float, default=1.75, help="высота подъёма --shelf-top от alt0, м")
    ap.add_argument("--shelf-climb-us", type=int, default=110)
    ap.add_argument("--shelf-descend-us", type=int, default=100)
    ap.add_argument("--hover-alt", type=float, default=0.50, help="высота начального висения в LOITER, м")
    ap.add_argument("--dist-target", type=float, default=1.50, help="целевая дистанция до стеллажа TF-Luna, м")
    ap.add_argument("--dist-min", type=float, default=1.00, help="порог защиты от сближения со стеллажом, м")
    ap.add_argument("--dist-deadband", type=float, default=0.08)
    ap.add_argument("--dist-kp", type=float, default=120.0)
    ap.add_argument("--dist-max-us", type=int, default=90)
    ap.add_argument("--dist-retreat-us", type=int, default=120)
    ap.add_argument("--dist-gap-m", type=float, default=0.45, help="порог фильтрации просветов между полками, м")
    ap.add_argument("--gust-fx", type=float, default=1.0, help="сила порыва к стеллажу (+X), Н")
    ap.add_argument("--gust-fy", type=float, default=0.9, help="боковая сила порыва (+Y), Н")
    ap.add_argument("--gust-sec", type=float, default=2.8, help="длительность порыва, с")
    ap.add_argument("--approach-dist", type=float, default=0.90, help="целевая дистанция сближения (< 1.0 м) перед CH6, м")
    ap.add_argument("--max-pass-sec", type=float, default=120.0)
    ap.add_argument("--record-video", action="store_true", help="записывать MP4 с 4 ракурсов (onboard/3rd/side/top + quad)")
    ap.add_argument("--video-fps", type=float, default=15.0, help="FPS записи видео")
    ap.add_argument("--preview-port", type=int, default=0, help="TCP-порт live-просмотрщика (0 = выкл)")
    ap.add_argument("--out-dir", type=Path, default=None)
    args = ap.parse_args(argv)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    run_dir = args.out_dir or (SIM_DIR / "out" / f"s2_{stamp}")
    sitl_work = run_dir / "sitl_work"
    scan_dir = run_dir / "scan_logs"
    sitl_work.mkdir(parents=True, exist_ok=True)
    scan_dir.mkdir(parents=True, exist_ok=True)
    if PAUSE_MARKER.exists():
        PAUSE_MARKER.unlink()

    env = _sim_env()
    rc = VirtualRC(host="127.0.0.1", port=5501, hz=50.0)

    gz_proc = sitl_proc = cam_proc = sensors_proc = recorder_proc = handoff_proc = reader_proc = None
    fpv_csv = run_dir / "fpv_0001.csv"
    handoff_stdout = run_dir / "fpv_handoff.log"

    # Метрики сценария S2 для финальной верификации
    gust_metrics = {
        "applied": False,
        "x0": 0.0,
        "y0": 0.0,
        "max_dx": 0.0,
        "max_dy": 0.0,
        "max_x": 0.0,
        "max_tilt_deg": 0.0,
        "rec_dx": 99.0,
        "rec_dy": 99.0,
        "min_dist_front": 99.0,
    }
    approach_dist_at_take = None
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
        "rel_alt": 0.0,
        "baro_alt": 0.0,
        "p0": None,
        "ned_x": 0.0,
        "ned_y": 0.0,
        "ned_z": 0.0,
        "dist_front": None,
        "dist_front_t": 0.0,
        "dist_down": None,
        "dist_down_t": 0.0,
        "last_status": "",
    }
    pub_wrench_clear = None

    try:
        # 1. Gazebo Harmonic
        gz_cmd = ["gz", "sim"] + (["-s", "-r"] if args.headless else ["-r"]) + [
            str(SIM_DIR / "worlds" / "warehouse_inventory.sdf")
        ]
        print(f"[s2] starting Gazebo ({'headless' if args.headless else 'GUI'}) -> {run_dir}", flush=True)
        gz_log = (run_dir / "gazebo.log").open("w", encoding="utf-8")
        gz_proc = subprocess.Popen(gz_cmd, env=env, stdout=gz_log, stderr=subprocess.STDOUT)
        time.sleep(2.5)

        # 2. ArduCopter SITL (S1 + S2 GPS-denied MTF-01 + TF-Luna)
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
        print("[s2] starting ArduCopter SITL (GPS-denied + MTF-01 + TF-Luna)...", flush=True)
        sitl_log = (run_dir / "sitl.log").open("w", encoding="utf-8")
        sitl_proc = subprocess.Popen(
            sitl_cmd, cwd=str(sitl_work), env=env, stdout=sitl_log, stderr=subprocess.STDOUT
        )

        # 3. Виртуальный пульт, видеомост и мост датчиков S2
        rc.start()
        cam_log = (run_dir / "cam_bridge.log").open("w", encoding="utf-8")
        cam_proc = subprocess.Popen(
            [sys.executable, str(SIM_DIR / "bridges" / "gz_cam_bridge.py"), "--port", "5600"],
            env=env,
            stdout=cam_log,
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
        print("[s2] starting gz_sensors_bridge.py -> tcp:127.0.0.1:5763...", flush=True)
        sensors_proc = subprocess.Popen(
            sensors_cmd, env=env, stdout=sensors_log, stderr=subprocess.STDOUT
        )

        if args.record_video or args.preview_port > 0:
            video_dir = run_dir / "videos"
            rec_log = (run_dir / "video_recorder.log").open("w", encoding="utf-8")
            rec_cmd = [
                sys.executable,
                "-u",
                str(SIM_DIR / "bridges" / "gz_video_recorder.py"),
                "--mode",
                "single",
                "--out-dir",
                str(video_dir),
                "--fps",
                f"{args.video_fps:.1f}",
            ]
            if args.preview_port > 0:
                rec_cmd += ["--preview-port", str(args.preview_port)]
            print(
                f"[s2] starting gz_video_recorder.py -> {video_dir}"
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
        print(f"[s2] SITL connected (sys={m.target_system})", flush=True)

        # Запрос потоков телеметрии (GPS_RAW_INT, SCALED_PRESSURE, ATTITUDE, LOCAL_POSITION_NED,
        # GLOBAL_POSITION_INT, DISTANCE_SENSOR) + проверка параметра GPS_TYPE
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

        # Подписка на истинную одометрию Gazebo + паблишеры wrench (заранее, до порыва)
        odom_state = {"x": 0.0, "y": 0.0, "z": 0.0, "ready": False}
        gz_node = gzt.Node()

        def _on_odom(msg: Odometry) -> None:
            odom_state["x"] = msg.pose.position.x
            odom_state["y"] = msg.pose.position.y
            odom_state["z"] = msg.pose.position.z
            odom_state["ready"] = True

        gz_node.subscribe(Odometry, "/iris_inventory/odometry", _on_odom)
        pub_wrench_persistent = gz_node.advertise(WRENCH_PERSISTENT_TOPIC, EntityWrench)
        pub_wrench_clear = gz_node.advertise(WRENCH_CLEAR_TOPIC, Entity)

        # Ждём инициализации EKF3 без GPS (origin от gz_sensors_bridge + оба дальномера)
        print("[s2] waiting for GPS-denied EKF3 origin & MTF-01/TF-Luna streams...", flush=True)
        t_ekf = time.monotonic()
        while time.monotonic() - t_ekf < 35.0:
            _drain_telemetry(m, state)
            if (
                state["ekf_origin"]
                and state["dist_down"] is not None
                and state["dist_front"] is not None
                and state["gps_msgs"] >= 1
                and time.monotonic() - t_ekf >= 18.0
            ):
                break
            time.sleep(0.1)
        print(
            f"[s2] EKF3 ready (dt={time.monotonic()-t_ekf:.1f}s, origin={state['ekf_origin']}, "
            f"gps_type={state['gps_type_param']}, gps_fix={state['gps_fix']}, "
            f"down={state['dist_down']}, front={state['dist_front']})",
            flush=True,
        )
        if state["gps_fix_max"] != 0:
            raise RuntimeError(f"Нарушен GPS-denied: GPS_RAW_INT.fix_type={state['gps_fix_max']} != 0")
        if state["gps_type_param"] not in (None, 0):
            raise RuntimeError(f"Нарушен GPS-denied: GPS_TYPE={state['gps_type_param']} != 0")

        # 5. Запуск РЕАЛЬНОГО fpv_handoff.py (--do shelf --take-mode loiter --dist-target 1.5 --dist-min 1.0)
        handoff_env = env.copy()
        handoff_env["DRONE_FC"] = "tcp:127.0.0.1:5762"
        handoff_f = handoff_stdout.open("w", encoding="utf-8")
        handoff_cmd = [
            sys.executable,
            "-u",
            str(REPO_ROOT / "real" / "flight" / "ardupilot" / "fpv_handoff.py"),
            "--do",
            "shelf",
            "--go-ch",
            "0",
            "--take-mode",
            "loiter",
            "--shelf-top",
            f"{args.shelf_top:.2f}",
            "--shelf-climb-us",
            str(args.shelf_climb_us),
            "--shelf-descend-us",
            str(args.shelf_descend_us),
            "--shelf-top-hold",
            "1.5",
            "--shelf-pause-file",
            str(PAUSE_MARKER),
            "--shelf-pause-ttl",
            "1.5",
            "--shelf-pause-max",
            "3.5",
            "--dist-target",
            f"{args.dist_target:.2f}",
            "--dist-min",
            f"{args.dist_min:.2f}",
            "--dist-deadband",
            f"{args.dist_deadband:.2f}",
            "--dist-kp",
            f"{args.dist_kp:.1f}",
            "--dist-max-us",
            str(args.dist_max_us),
            "--dist-retreat-us",
            str(args.dist_retreat_us),
            "--dist-gap-m",
            f"{args.dist_gap_m:.2f}",
            "--log",
            str(fpv_csv),
        ]
        print("[s2] starting real fpv_handoff.py --do shelf --take-mode loiter --dist-target 1.5...", flush=True)
        handoff_proc = subprocess.Popen(
            handoff_cmd, env=handoff_env, stdout=handoff_f, stderr=subprocess.STDOUT
        )
        if not _wait_handoff_ready(handoff_proc, handoff_stdout, timeout_s=25.0):
            raise RuntimeError(f"fpv_handoff.py не прошёл preflight; см. {handoff_stdout}")
        print("[s2] fpv_handoff preflight PASS — ready!", flush=True)

        # 6. Запуск РЕАЛЬНОГО barcode_reader.py (--source stream)
        reader_log = (run_dir / "barcode_reader_stdout.log").open("w", encoding="utf-8")
        reader_cmd = [
            sys.executable,
            str(REPO_ROOT / "real" / "onboard" / "barcode_reader.py"),
            "--config",
            str(SIM_DIR / "configs" / "barcode_reader_sim_dv20.yaml"),
            "--source",
            "stream",
            "--input",
            "tcp://127.0.0.1:5600",
            "--log-dir",
            str(scan_dir),
            "--pause-marker",
            str(PAUSE_MARKER),
        ]
        print("[s2] starting real barcode_reader.py --source stream...", flush=True)
        reader_proc = subprocess.Popen(
            reader_cmd, env=env, stdout=reader_log, stderr=subprocess.STDOUT
        )
        time.sleep(1.5)
        if reader_proc.poll() is not None:
            reader_log.flush()
            err_txt = (run_dir / "barcode_reader_stdout.log").read_text(encoding="utf-8", errors="replace")
            raise RuntimeError(
                f"barcode_reader.py завершился при старте (rc={reader_proc.returncode}):\n{err_txt}"
            )

        # 7. Взлёт в GPS-denied LOITER на MTF-01
        rc.set_sticks(roll=1500, pitch=1500, thr=1000, yaw=1500)
        rc.set_mode("LOITER")
        if not _wait_cond(m, state, lambda s: s["mode"] == MODE_LOITER, 8.0, "LOITER"):
            raise RuntimeError("Не удалось переключить режим в LOITER")

        print("[s2] arming in GPS-denied LOITER via CH5...", flush=True)
        for attempt in range(6):
            rc.set_arm(False)
            time.sleep(0.5)
            rc.set_arm(True)
            if _wait_cond(m, state, lambda s: s["armed"], 4.0, f"ARM LOITER try {attempt + 1}"):
                break
        if not state["armed"]:
            raise RuntimeError(f"Не удалось заармиться в LOITER; last_status={state['last_status']}")

        print(f"[s2] climbing in LOITER to {args.hover_alt:.2f} m...", flush=True)
        t_up = time.monotonic()
        rc.set_sticks(thr=1680)
        while time.monotonic() - t_up < 12.0:
            _drain_telemetry(m, state)
            cur_z = odom_state["z"] if odom_state["ready"] else state["rel_alt"]
            if cur_z >= args.hover_alt - 0.04:
                break
            time.sleep(0.05)
        rc.set_sticks(thr=1500)

        # Выдержка в LOITER 3.0 с перед тестом возмущения
        t_hold = time.monotonic()
        while time.monotonic() - t_hold < 3.0:
            _drain_telemetry(m, state)
            time.sleep(0.05)

        x0, y0, z0 = odom_state["x"], odom_state["y"], odom_state["z"]
        print(
            f"[s2] LOITER hover stable: odom=({x0:+.2f},{y0:+.2f},{z0:.2f}), "
            f"dist_front={state['dist_front']}, dist_down={state['dist_down']}, gps_fix={state['gps_fix']}",
            flush=True,
        )

        # 8. Тест внешнего возмущения (ветер/порыв: боковое + к стеллажу на 2.8 с) в LOITER
        print(
            f"[s2] applying persistent gust wrench ({args.gust_fx:+.2f}N X, {args.gust_fy:+.2f}N Y) "
            f"for {args.gust_sec:.1f}s...",
            flush=True,
        )
        gust_metrics["x0"] = x0
        gust_metrics["y0"] = y0
        gust_metrics["max_x"] = x0
        gust_metrics["applied"] = True
        _publish_wrench(pub_wrench_persistent, args.gust_fx, args.gust_fy, 0.0)

        t_gust = time.monotonic()
        while time.monotonic() - t_gust < args.gust_sec:
            _drain_telemetry(m, state)
            dx = abs(odom_state["x"] - x0)
            dy = abs(odom_state["y"] - y0)
            tilt = math.hypot(state["roll_deg"], state["pitch_deg"])
            gust_metrics["max_dx"] = max(gust_metrics["max_dx"], dx)
            gust_metrics["max_dy"] = max(gust_metrics["max_dy"], dy)
            gust_metrics["max_x"] = max(gust_metrics["max_x"], odom_state["x"])
            gust_metrics["max_tilt_deg"] = max(gust_metrics["max_tilt_deg"], tilt)
            if state["dist_front"] is not None:
                gust_metrics["min_dist_front"] = min(gust_metrics["min_dist_front"], state["dist_front"])
            time.sleep(0.05)

        _clear_wrench(pub_wrench_clear)
        time.sleep(0.1)
        _clear_wrench(pub_wrench_clear)
        print(
            f"[s2] gust cleared; during gust: max_dx={gust_metrics['max_dx']:.2f}m, "
            f"max_dy={gust_metrics['max_dy']:.2f}m, max_tilt={gust_metrics['max_tilt_deg']:.1f}deg, "
            f"min_dist_front={gust_metrics['min_dist_front']:.2f}m — waiting 3.0s recovery...",
            flush=True,
        )

        t_rec = time.monotonic()
        while time.monotonic() - t_rec < 3.0:
            _drain_telemetry(m, state)
            time.sleep(0.05)

        gust_metrics["rec_dx"] = abs(odom_state["x"] - x0)
        gust_metrics["rec_dy"] = abs(odom_state["y"] - y0)
        print(
            f"[s2] post-gust LOITER position: odom=({odom_state['x']:+.2f},{odom_state['y']:+.2f},{odom_state['z']:.2f}), "
            f"err=({gust_metrics['rec_dx']:.2f}m, {gust_metrics['rec_dy']:.2f}m)",
            flush=True,
        )

        # 9. Сближение ближе 1.0 м (~0.88–0.92 м) перед включением CH6 вверх для проверки защиты < 1.0 м
        print(
            f"[s2] approaching rack manually to <= {args.approach_dist:.2f} m to test < {args.dist_min:.1f} m guard...",
            flush=True,
        )
        t_app = time.monotonic()
        while time.monotonic() - t_app < 10.0:
            _drain_telemetry(m, state)
            d = state["dist_front"]
            if d is not None and d <= args.approach_dist + 0.04:
                break
            # При RC2_REVERSED=0 pitch < 1500 летит вперёд (+X к стеллажу)
            rc.set_sticks(roll=1500, pitch=1410, thr=1500, yaw=1500)
            time.sleep(0.05)
        rc.set_sticks(roll=1500, pitch=1500, thr=1500, yaw=1500)
        # Короткая пауза 0.6 с на торможение LOITER и доводка при необходимости
        t_brk = time.monotonic()
        while time.monotonic() - t_brk < 0.6:
            _drain_telemetry(m, state)
            time.sleep(0.05)
        if state["dist_front"] is not None and state["dist_front"] >= args.dist_min - 0.03:
            t_nudge = time.monotonic()
            while time.monotonic() - t_nudge < 4.0:
                _drain_telemetry(m, state)
                if state["dist_front"] is not None and state["dist_front"] <= args.approach_dist:
                    break
                rc.set_sticks(roll=1500, pitch=1430, thr=1500, yaw=1500)
                time.sleep(0.05)
            rc.set_sticks(roll=1500, pitch=1500, thr=1500, yaw=1500)
            time.sleep(0.25)
            _drain_telemetry(m, state)

        approach_dist_at_take = state["dist_front"]
        print(
            f"[s2] ready for handoff: dist_front={approach_dist_at_take}, "
            f"odom=({odom_state['x']:+.2f},{odom_state['y']:+.2f},{odom_state['z']:.2f}) -> flipping CH6 UP (Pi)",
            flush=True,
        )

        # 10. Передача управления Pi: CH6 вверх!
        rc.set_pi_switch(True)
        t_pass = time.monotonic()
        t_last_log = t_pass
        nudged_sticks = False
        nudge_t0 = None
        done_seen_t = None
        guard_seen = False

        while time.monotonic() - t_pass < args.max_pass_sec:
            _drain_telemetry(m, state)
            elapsed = time.monotonic() - t_pass
            phase, csv_dist = _last_csv_phase_and_dist(fpv_csv)

            if "защита дистанции" in phase and not guard_seen:
                guard_seen = True
                print(
                    f"[s2] t+{elapsed:4.1f}s GUARD ACTIVE! phase='{phase}', dist_csv={csv_dist}, "
                    f"odom_x={odom_state['x']:+.2f}",
                    flush=True,
                )

            if time.monotonic() - t_last_log >= 3.0:
                t_last_log = time.monotonic()
                print(
                    f"[s2] t+{elapsed:4.1f}s odom=({odom_state['x']:+.2f},{odom_state['y']:+.2f},{odom_state['z']:.2f}) "
                    f"baro={state['baro_alt']:.2f}m dist={state['dist_front']} phase={phase}",
                    flush=True,
                )

            # После выхода из защиты дистанции кратко шевелим стики пилота — проверяем 4-осевой перехват!
            if not nudged_sticks and elapsed >= 7.0 and "защита дистанции" not in phase:
                rc.set_sticks(roll=1620, pitch=1380, thr=1500, yaw=1500)
                nudged_sticks = True
                nudge_t0 = time.monotonic()
                print("[s2] pilot stick nudge test (roll=1620, pitch=1380) during Pi ownership", flush=True)
            elif nudged_sticks and nudge_t0 is not None and (time.monotonic() - nudge_t0) >= 1.5:
                rc.set_sticks(roll=1500, pitch=1500, thr=1500, yaw=1500)
                nudge_t0 = None

            if not state["armed"] and elapsed > 2.0:
                print(f"[s2] ABORT pass: disarmed unexpectedly at t+{elapsed:.1f}s", flush=True)
                break
            if "завершён" in phase:
                if done_seen_t is None:
                    done_seen_t = time.monotonic()
                    print(
                        f"[s2] shelf pass DONE at t+{elapsed:.1f}s "
                        f"(odom_z={odom_state['z']:.2f} m, dist_front={state['dist_front']})",
                        flush=True,
                    )
                elif time.monotonic() - done_seen_t >= 1.5:
                    break
            time.sleep(0.1)

        # 11. Возврат пилоту (CH6 вниз) -> LAND -> DISARM
        print("[s2] flipping CH6 DOWN (pilot) -> LAND...", flush=True)
        rc.set_sticks(roll=1500, pitch=1500, thr=1500, yaw=1500)
        rc.set_pi_switch(False)
        time.sleep(1.5)
        rc.set_mode("LAND")
        _wait_cond(m, state, lambda s: not s["armed"], 25.0, "LAND & DISARM")
        rc.set_arm(False)
        rc.set_sticks(thr=1000)
        time.sleep(1.0)

    finally:
        if pub_wrench_clear is not None:
            try:
                _clear_wrench(pub_wrench_clear)
            except Exception:
                pass
        _stop_proc(reader_proc, "barcode_reader", signal.SIGINT)
        _stop_proc(handoff_proc, "fpv_handoff", signal.SIGINT)
        rc.stop()
        _stop_proc(recorder_proc, "video_recorder", signal.SIGINT, timeout=20.0)
        _stop_proc(sensors_proc, "sensors_bridge", signal.SIGINT)
        _stop_proc(cam_proc, "cam_bridge", signal.SIGINT)
        _stop_proc(sitl_proc, "sitl", signal.SIGTERM)
        _stop_proc(gz_proc, "gazebo", signal.SIGTERM)

    # 12. Запуск РЕАЛЬНЫХ генераторов отчётов
    print("\n=== fpv_report.py ===", flush=True)
    rep1 = subprocess.run(
        [sys.executable, str(REPO_ROOT / "real" / "flight" / "ardupilot" / "fpv_report.py"), str(fpv_csv)],
        capture_output=True,
        text=True,
    )
    print(rep1.stdout, flush=True)
    if rep1.stderr:
        print(rep1.stderr, file=sys.stderr, flush=True)

    scan_csvs = sorted(p for p in scan_dir.glob("scan_*.csv") if not p.name.endswith("_perf.csv"))
    if not scan_csvs:
        print(f"[s2] FAIL: нет scan_*.csv в {scan_dir}", file=sys.stderr, flush=True)
        return 2

    md_report = run_dir / "inventory_report.md"
    print("=== make_report.py --flight-log ===", flush=True)
    rep2 = subprocess.run(
        [
            sys.executable,
            str(REPO_ROOT / "real" / "report" / "make_report.py"),
            str(scan_csvs[0]),
            "--expected",
            str(SIM_DIR / "assets" / "print_out" / "expected_codes.csv"),
            "--flight-log",
            str(fpv_csv),
            "--out",
            str(md_report),
        ],
        capture_output=True,
        text=True,
    )
    print(rep2.stdout, flush=True)
    if rep2.returncode != 0:
        print(rep2.stderr, file=sys.stderr, flush=True)
        return 3

    md_text = md_report.read_text(encoding="utf-8")
    print(f"[s2] Report written: {md_report}", flush=True)
    for line in md_text.splitlines()[:45]:
        print("  ", line, flush=True)

    # 13. Строгая проверка всех критериев Этапа S2
    fpv_rows = fpv_report.read(str(fpv_csv))
    bad_echo = sum(1 for r in fpv_rows if r["echo"] == 0)
    lost_rc = sum(1 for r in fpv_rows if r["rc_ok"] == 0)
    eps = fpv_report.episodes(fpv_rows)
    sh = fpv_report.shelf_summary(eps[0]) if eps else None

    m_pct = re.search(r"(\d+(?:\.\d+)?)%", rep2.stdout + "\n" + md_text)
    share = float(m_pct.group(1)) if m_pct else 0.0

    gps_ok = (
        state["gps_msgs"] >= 1
        and state["gps_fix_max"] == 0
        and state["gps_type_param"] in (None, 0)
    )
    loiter_gust_ok = (
        gust_metrics["applied"]
        and gust_metrics["max_tilt_deg"] >= 1.5
        and gust_metrics["max_dx"] < 0.65
        and gust_metrics["max_dy"] < 0.65
        and gust_metrics["min_dist_front"] > 0.85
        and gust_metrics["rec_dx"] < 0.35
        and gust_metrics["rec_dy"] < 0.35
    )
    dist_guard_ok = (
        sh is not None
        and sh["dist_count"] > 50
        and sh["dist_min"] is not None
        and sh["dist_min"] < args.dist_min
        and sh["dist_guard_hits"] >= 1
        and sh["dist_median"] is not None
        and (args.dist_target - 0.30) <= sh["dist_median"] <= (args.dist_target + 0.30)
    )
    pass_ok = sh is not None and bool(sh["completed"])
    echo_ok = bad_echo == 0 and lost_rc == 0
    rpy_ok = sh is not None and sh["rpy_violations"] == 0
    codes_ok = share >= 80.0

    checks = {
        "gps_denied_fix0": gps_ok,
        "loiter_gust_hold": loiter_gust_ok,
        "dist_guard_and_1m5_hold": dist_guard_ok,
        "shelf_completed": pass_ok,
        "echo_and_rc_zero_errors": echo_ok,
        "rpy_4axis_zero_violations": rpy_ok,
        "codes_ge_80pct": codes_ok,
    }
    all_ok = all(checks.values())
    print("\n=== S2 CRITERIA CHECK ===", flush=True)
    for k, v in checks.items():
        print(f"  {k}: {'PASS' if v else 'FAIL'}", flush=True)
    print(
        f"[s2] DETAILS: gps_fix_max={state['gps_fix_max']} (msgs={state['gps_msgs']}), "
        f"gust=(dx={gust_metrics['max_dx']:.2f}m, dy={gust_metrics['max_dy']:.2f}m, "
        f"rec=({gust_metrics['rec_dx']:.2f},{gust_metrics['rec_dy']:.2f})m, tilt={gust_metrics['max_tilt_deg']:.1f}deg), "
        f"dist=({sh['dist_min'] if sh else None} / med={sh['dist_median'] if sh else None} / "
        f"max={sh['dist_max'] if sh else None}, guard_hits={sh['dist_guard_hits'] if sh else None}), "
        f"echo_bad={bad_echo}, rc_lost={lost_rc}, rpy_viol={sh['rpy_violations'] if sh else None}, "
        f"recognized={share:.1f}%, run_dir={run_dir}, ALL_PASS={all_ok}",
        flush=True,
    )
    return 0 if all_ok else 4


if __name__ == "__main__":
    raise SystemExit(main())
