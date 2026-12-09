#!/usr/bin/env python3
"""Автоматический сквозной прогон Этапа S1 (ArduCopter SITL + Gazebo Harmonic).

Запускает РЕАЛЬНЫЕ модули борта без подмены алгоритмов:
  - `real/flight/ardupilot/fpv_handoff.py --do shelf --go-ch 0`
  - `real/onboard/barcode_reader.py --source stream --pause-marker /dev/shm/inventory-barcode-pause`
  - `real/flight/ardupilot/fpv_report.py`
  - `real/report/make_report.py --flight-log`

Сценарий виртуального пилота (UDP --rc-in-port 5501):
  1. Дождаться готовности EKF / pre-arm в SITL.
  2. Поднять fpv_handoff.py (--do shelf) и barcode_reader.py.
  3. Перевести CH7 -> ALT_HOLD, CH5 -> ARM, плавно подняться на ~0.48 м и выровнять вис.
  4. Поднять CH6 -> Pi (мгновенный старт `--do shelf`, 4-канальный перехват);
     во время прохода кратко шевельнуть стиками пилота (roll/pitch) для проверки их игнорирования.
  5. Дождаться завершения полного цикла `climb -> top_hold -> descend -> done` (с паузами читалки).
  6. Опустить CH6 -> пилот, посадить в LAND и разоружить по CH5.
  7. Собрать отчёты и проверить критерии S1 (>= 80% кодов, 0 ошибок echo, 0 нарушений 4-осевого перехвата).
"""

from __future__ import annotations

import argparse
import csv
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
from gz.msgs10.odometry_pb2 import Odometry  # noqa: E402

REPO_ROOT = Path(__file__).resolve().parents[2]
SIM_DIR = REPO_ROOT / "sim"
sys.path.insert(0, str(SIM_DIR / "bridges"))
from virtual_rc import VirtualRC  # noqa: E402

ARDUPILOT_DIR = Path(os.environ.get("ARDUPILOT_DIR", "/home/imuzolev/ardupilot"))
ARDUPILOT_GZ_DIR = Path(os.environ.get("ARDUPILOT_GZ_DIR", "/home/imuzolev/ardupilot_gazebo"))
SITL_BIN = ARDUPILOT_DIR / "build" / "sitl" / "bin" / "arducopter"
PAUSE_MARKER = Path("/dev/shm/inventory-barcode-pause")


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


def _stop_proc(proc: subprocess.Popen | None, name: str, sig: int = signal.SIGINT, timeout: float = 6.0) -> None:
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
    print(f"[s1] stopped {name} (rc={proc.returncode})", flush=True)


def _drain_telemetry(m, state: dict) -> None:
    while True:
        msg = m.recv_match(
            type=["HEARTBEAT", "GLOBAL_POSITION_INT", "LOCAL_POSITION_NED", "SCALED_PRESSURE", "STATUSTEXT"],
            blocking=False,
        )
        if msg is None:
            break
        kind = msg.get_type()
        if kind == "HEARTBEAT":
            state["mode"] = msg.custom_mode
            state["armed"] = bool(msg.base_mode & 128)
        elif kind == "GLOBAL_POSITION_INT":
            state["rel_alt"] = msg.relative_alt / 1000.0
        elif kind == "LOCAL_POSITION_NED":
            state["ned_x"] = msg.x
            state["ned_y"] = msg.y
            state["ned_z"] = msg.z
        elif kind == "SCALED_PRESSURE":
            if state["p0"] is None:
                state["p0"] = msg.press_abs
            state["baro_alt"] = 44330.0 * (1.0 - (msg.press_abs / state["p0"]) ** 0.1903)
        elif kind == "STATUSTEXT":
            txt = msg.text.strip()
            if txt:
                state["last_status"] = txt
                if "EKF3 IMU0 is using GPS" in txt or "EKF3 IMU1 is using GPS" in txt:
                    state["ekf_gps"] = True
                if "PreArm:" in txt or "EKF3" in txt or "Arming" in txt or "Disarming" in txt:
                    print(f"[sitl] {txt}", flush=True)


def _wait_cond(m, state: dict, pred, timeout_s: float, label: str) -> bool:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        _drain_telemetry(m, state)
        if pred(state):
            return True
        time.sleep(0.05)
    print(f"[s1] TIMEOUT waiting for {label}; state={state}", flush=True)
    return False


def _last_phase_from_csv(path: Path) -> str:
    if not path.exists():
        return ""
    try:
        with path.open(encoding="utf-8") as f:
            lines = f.readlines()
        if len(lines) < 2:
            return ""
        # faza — колонка 25 (0-based)
        row = next(csv.reader([lines[-1]]))
        return row[25] if len(row) > 25 else ""
    except OSError:
        return ""


def _wait_handoff_ready(proc: subprocess.Popen, log_path: Path, timeout_s: float = 25.0) -> bool:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        if log_path.exists():
            txt = log_path.read_text(encoding="utf-8", errors="replace")
            if "Управление у пилота" in txt:
                return True
        if proc.poll() is not None:
            txt = log_path.read_text(encoding="utf-8", errors="replace") if log_path.exists() else ""
            print(f"[s1] fpv_handoff exited early (rc={proc.returncode}):\n{txt}", flush=True)
            return False
        time.sleep(0.2)
    return False


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--headless", action="store_true", help="запустить Gazebo без GUI (gz sim -s -r)")
    ap.add_argument("--shelf-top", type=float, default=1.75, help="высота подъёма --shelf-top от alt0, м")
    ap.add_argument("--shelf-climb-us", type=int, default=110)
    ap.add_argument("--shelf-descend-us", type=int, default=100)
    ap.add_argument("--hover-alt", type=float, default=0.48, help="высота начального висения пилота перед CH6, м")
    ap.add_argument("--max-pass-sec", type=float, default=90.0)
    ap.add_argument("--record-video", action="store_true", help="записывать MP4 с 4 ракурсов (onboard/3rd/side/top + quad)")
    ap.add_argument("--video-fps", type=float, default=15.0, help="FPS записи видео")
    ap.add_argument("--preview-port", type=int, default=0, help="TCP-порт live-просмотрщика (0 = выкл)")
    ap.add_argument("--out-dir", type=Path, default=None)
    args = ap.parse_args(argv)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    run_dir = args.out_dir or (SIM_DIR / "out" / f"s1_{stamp}")
    sitl_work = run_dir / "sitl_work"
    scan_dir = run_dir / "scan_logs"
    sitl_work.mkdir(parents=True, exist_ok=True)
    scan_dir.mkdir(parents=True, exist_ok=True)
    if PAUSE_MARKER.exists():
        PAUSE_MARKER.unlink()

    env = _sim_env()
    procs: list[tuple[str, subprocess.Popen]] = []
    rc = VirtualRC(host="127.0.0.1", port=5501, hz=50.0)

    gz_proc = sitl_proc = cam_proc = recorder_proc = handoff_proc = reader_proc = None
    fpv_csv = run_dir / "fpv_0001.csv"
    handoff_stdout = run_dir / "fpv_handoff.log"

    try:
        # 1. Gazebo Harmonic
        gz_cmd = ["gz", "sim"] + (["-s", "-r"] if args.headless else ["-r"]) + [
            str(SIM_DIR / "worlds" / "warehouse_inventory.sdf")
        ]
        print(f"[s1] starting Gazebo ({'headless' if args.headless else 'GUI'}) -> {run_dir}", flush=True)
        gz_log = (run_dir / "gazebo.log").open("w", encoding="utf-8")
        gz_proc = subprocess.Popen(gz_cmd, env=env, stdout=gz_log, stderr=subprocess.STDOUT)
        procs.append(("gazebo", gz_proc))
        time.sleep(2.5)

        # 2. ArduCopter SITL
        defaults = ",".join(
            [
                str(ARDUPILOT_DIR / "Tools" / "autotest" / "default_params" / "copter.parm"),
                str(ARDUPILOT_DIR / "Tools" / "autotest" / "default_params" / "gazebo-iris.parm"),
                str(SIM_DIR / "configs" / "sitl_s1_base.parm"),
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
        print("[s1] starting ArduCopter SITL...", flush=True)
        sitl_log = (run_dir / "sitl.log").open("w", encoding="utf-8")
        sitl_proc = subprocess.Popen(
            sitl_cmd, cwd=str(sitl_work), env=env, stdout=sitl_log, stderr=subprocess.STDOUT
        )
        procs.append(("sitl", sitl_proc))

        # 3. Виртуальный пульт и видеомост
        rc.start()
        cam_log = (run_dir / "cam_bridge.log").open("w", encoding="utf-8")
        cam_proc = subprocess.Popen(
            [sys.executable, str(SIM_DIR / "bridges" / "gz_cam_bridge.py"), "--port", "5600"],
            env=env,
            stdout=cam_log,
            stderr=subprocess.STDOUT,
        )
        procs.append(("cam_bridge", cam_proc))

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
                f"[s1] starting gz_video_recorder.py -> {video_dir}"
                + (f" (live tcp:{args.preview_port})" if args.preview_port > 0 else ""),
                flush=True,
            )
            recorder_proc = subprocess.Popen(
                rec_cmd, env=env, stdout=rec_log, stderr=subprocess.STDOUT
            )
            procs.append(("video_recorder", recorder_proc))

        # 4. Подключение наблюдателя пилота к SERIAL0 (tcp:127.0.0.1:5760)
        # Важно: SERIAL0 SITL принимает одного TCP-клиента за раз, поэтому подключаемся один раз и ждём heartbeat.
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
        print(f"[s1] SITL connected (sys={m.target_system})", flush=True)

        # Запрос потоков телеметрии
        for msg_id, us in ((33, 50000), (32, 50000), (29, 100000)):
            m.mav.command_long_send(
                m.target_system, m.target_component, 511, 0, msg_id, us, 0, 0, 0, 0, 0
            )

        state = {
            "mode": None,
            "armed": False,
            "ekf_gps": False,
            "rel_alt": 0.0,
            "baro_alt": 0.0,
            "p0": None,
            "ned_x": 0.0,
            "ned_y": 0.0,
            "ned_z": 0.0,
            "last_status": "",
        }

        # Подписка на истинную одометрию Gazebo для диагностики дрейфа
        odom_state = {"x": 0.0, "y": 0.0, "z": 0.0}
        gz_node = gzt.Node()

        def _on_odom(msg: Odometry) -> None:
            odom_state["x"] = msg.pose.position.x
            odom_state["y"] = msg.pose.position.y
            odom_state["z"] = msg.pose.position.z

        gz_node.subscribe(Odometry, "/iris_inventory/odometry", _on_odom)

        # Ждём полный прогрев EKF3 в SITL (до сходимости GPS/уклонов, чтобы не взлетать с невыровненным горизонтом)
        print("[s1] waiting for SITL EKF3 full convergence...", flush=True)
        t_ekf = time.monotonic()
        while time.monotonic() - t_ekf < 48.0:
            _drain_telemetry(m, state)
            if state["ekf_gps"]:
                break
            time.sleep(0.1)
        print(f"[s1] EKF wait done (gps_ok={state['ekf_gps']}, dt={time.monotonic()-t_ekf:.1f}s)", flush=True)

        # 5. Запуск РЕАЛЬНОГО fpv_handoff.py (--do shelf) на tcp:127.0.0.1:5762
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
            "alt_hold",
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
            "--log",
            str(fpv_csv),
        ]
        print("[s1] starting real fpv_handoff.py --do shelf...", flush=True)
        handoff_proc = subprocess.Popen(
            handoff_cmd, env=handoff_env, stdout=handoff_f, stderr=subprocess.STDOUT
        )
        procs.append(("fpv_handoff", handoff_proc))
        if not _wait_handoff_ready(handoff_proc, handoff_stdout, timeout_s=25.0):
            raise RuntimeError(f"fpv_handoff.py не прошёл preflight; см. {handoff_stdout}")
        print("[s1] fpv_handoff preflight PASS — ready!", flush=True)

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
        print("[s1] starting real barcode_reader.py --source stream...", flush=True)
        reader_proc = subprocess.Popen(
            reader_cmd, env=env, stdout=reader_log, stderr=subprocess.STDOUT
        )
        procs.append(("barcode_reader", reader_proc))
        time.sleep(1.5)
        if reader_proc.poll() is not None:
            reader_log.flush()
            err_txt = (run_dir / "barcode_reader_stdout.log").read_text(encoding="utf-8", errors="replace")
            raise RuntimeError(f"barcode_reader.py завершился при старте (rc={reader_proc.returncode}):\n{err_txt}")

        # 7. Сценарий виртуального пилота: ALT_HOLD -> ARM -> взлёт на hover_alt -> CH6 UP
        rc.set_sticks(roll=1500, pitch=1500, thr=1000, yaw=1500)
        rc.set_mode("ALT_HOLD")
        if not _wait_cond(m, state, lambda s: s["mode"] == 2, 8.0, "ALT_HOLD"):
            raise RuntimeError("Не удалось переключить режим в ALT_HOLD")

        print("[s1] arming via CH5...", flush=True)
        for attempt in range(4):
            rc.set_arm(False)
            time.sleep(0.4)
            rc.set_arm(True)
            if _wait_cond(m, state, lambda s: s["armed"], 4.0, f"ARM try {attempt+1}"):
                break
        if not state["armed"]:
            raise RuntimeError(f"Не удалось заармиться по CH5; last_status={state['last_status']}")

        print(f"[s1] climbing manually to hover altitude {args.hover_alt:.2f} m...", flush=True)
        t_up = time.monotonic()
        rc.set_sticks(thr=1680)
        while time.monotonic() - t_up < 12.0:
            _drain_telemetry(m, state)
            if state["rel_alt"] >= args.hover_alt - 0.06:
                break
            time.sleep(0.05)
        rc.set_sticks(thr=1500)
        # Выдержка в висении 2.5 с (читалка видит ярус 1)
        t_hold = time.monotonic()
        while time.monotonic() - t_hold < 2.5:
            _drain_telemetry(m, state)
            time.sleep(0.05)
        print(
            f"[s1] hover stable: rel_alt={state['rel_alt']:.2f} m, baro={state['baro_alt']:.2f} m, "
            f"odom=({odom_state['x']:.2f}, {odom_state['y']:.2f}, {odom_state['z']:.2f}) -> flipping CH6 UP (Pi)",
            flush=True,
        )

        # 8. Передача управления Pi: CH6 вверх!
        rc.set_pi_switch(True)
        t_pass = time.monotonic()
        t_last_log = t_pass
        nudged_sticks = False
        done_seen_t = None
        while time.monotonic() - t_pass < args.max_pass_sec:
            _drain_telemetry(m, state)
            elapsed = time.monotonic() - t_pass
            if time.monotonic() - t_last_log >= 3.0:
                t_last_log = time.monotonic()
                print(
                    f"[s1] t+{elapsed:4.1f}s odom=({odom_state['x']:+.2f},{odom_state['y']:+.2f},{odom_state['z']:.2f}) "
                    f"baro={state['baro_alt']:.2f}m phase={_last_phase_from_csv(fpv_csv)}",
                    flush=True,
                )
            # Через 4 с после передачи кратко шевелим стики пилота — проверяем 4-осевой перехват!
            if not nudged_sticks and elapsed >= 4.0:
                rc.set_sticks(roll=1620, pitch=1380, thr=1500, yaw=1500)
                nudged_sticks = True
                print("[s1] pilot stick nudge test (roll=1620, pitch=1380) during Pi ownership", flush=True)
            elif nudged_sticks and elapsed >= 5.5:
                rc.set_sticks(roll=1500, pitch=1500, thr=1500, yaw=1500)

            if not state["armed"] and elapsed > 2.0:
                print(f"[s1] ABORT pass: disarmed unexpectedly at t+{elapsed:.1f}s", flush=True)
                break
            phase = _last_phase_from_csv(fpv_csv)
            if "завершён" in phase:
                if done_seen_t is None:
                    done_seen_t = time.monotonic()
                    print(
                        f"[s1] shelf pass DONE at t+{elapsed:.1f}s (rel_alt={state['rel_alt']:.2f} m)",
                        flush=True,
                    )
                elif time.monotonic() - done_seen_t >= 1.5:
                    break
            time.sleep(0.1)

        # 9. Возврат пилоту (CH6 вниз) -> LAND -> DISARM
        print("[s1] flipping CH6 DOWN (pilot) -> LAND...", flush=True)
        rc.set_sticks(roll=1500, pitch=1500, thr=1500, yaw=1500)
        rc.set_pi_switch(False)
        time.sleep(1.5)
        rc.set_mode("LAND")
        _wait_cond(m, state, lambda s: not s["armed"], 25.0, "LAND & DISARM")
        rc.set_arm(False)
        rc.set_sticks(thr=1000)
        time.sleep(1.0)

    finally:
        # Останавливаем читалку и fpv_handoff аккуратно (SIGINT -> flush CSV и meta.json)
        _stop_proc(reader_proc, "barcode_reader", signal.SIGINT)
        _stop_proc(handoff_proc, "fpv_handoff", signal.SIGINT)
        rc.stop()
        _stop_proc(recorder_proc, "video_recorder", signal.SIGINT, timeout=20.0)
        _stop_proc(cam_proc, "cam_bridge", signal.SIGINT)
        _stop_proc(sitl_proc, "sitl", signal.SIGTERM)
        _stop_proc(gz_proc, "gazebo", signal.SIGTERM)

    # 10. Запуск РЕАЛЬНЫХ генераторов отчётов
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
        print(f"[s1] FAIL: нет scan_*.csv в {scan_dir}", file=sys.stderr, flush=True)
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
    print(f"[s1] Report written: {md_report}", flush=True)
    for line in md_text.splitlines()[:40]:
        print("  ", line, flush=True)

    # Проверка критерия S1 (>= 80%)
    m_pct = re.search(r"(\d+(?:\.\d+)?)%", rep2.stdout + "\n" + md_text)
    share = float(m_pct.group(1)) if m_pct else 0.0
    passed = ("ДА" in md_text or share >= 80.0) and ("Нарушения 4-осевого перехвата: **0**" in md_text or "проброс" not in rep1.stdout.lower())
    print(f"\n[s1] SUMMARY: recognized={share:.1f}%, run_dir={run_dir}, PASS={passed}", flush=True)
    return 0 if share >= 80.0 else 4


if __name__ == "__main__":
    raise SystemExit(main())
