"""Офлайн-тесты моста и конфигурации UE 5.2 (Cosys-AirSim -> real/)."""

from __future__ import annotations

import json
import math
import struct
import sys
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
UE5_SIM_DIR = REPO_ROOT / "sim" / "ue5"
sys.path.insert(0, str(UE5_SIM_DIR))
sys.path.insert(0, str(REPO_ROOT / "real" / "onboard"))

import ue5_bridge
import ue5_scene_setup


def test_settings_inventory_json_structure() -> None:
    cfg = json.loads((UE5_SIM_DIR / "settings_inventory.json").read_text(encoding="utf-8"))
    assert cfg["SimMode"] == "Multirotor"
    veh = cfg["Vehicles"]["Copter"]
    assert veh["VehicleType"] == "ArduCopter"
    assert veh["LocalHostIp"] == "0.0.0.0"
    assert veh["ControlPort"] == 9012
    assert veh["UdpPort"] == 9013
    assert veh["AllowAPIAlways"] is True
    for cam in ("cam_left", "cam_right", "cam_down", "cam_3rd"):
        assert cam in veh["Cameras"]
        cap = veh["Cameras"][cam]["CaptureSettings"][0]
        assert cap["Width"] >= 800 and cap["Height"] >= 450
    for sens in ("dist_down", "dist_front", "dist_left", "dist_right"):
        assert veh["Sensors"][sens]["SensorType"] == 5
        assert veh["Sensors"][sens]["Enabled"] is True
        assert veh["Sensors"][sens]["ExternalController"] is False


def test_sitl_ue5_parm_safety_and_gps_denied() -> None:
    lines = (UE5_SIM_DIR / "sitl_ue5_inventory.parm").read_text(encoding="utf-8").splitlines()
    params: dict[str, str] = {}
    for ln in lines:
        s = ln.strip()
        if not s or s.startswith("#"):
            continue
        k, v = s.split()[:2]
        params[k] = v
    assert params["SCHED_LOOP_RATE"] == "200"
    assert params["GPS_TYPE"] == "0"
    assert params["FLOW_TYPE"] == "5"
    assert params["RC_OVERRIDE_TIME"] == "0.2"
    assert params["FLTMODE_CH"] == "7"
    assert params["RC5_OPTION"] == "153"
    assert params["RNGFND1_ORIENT"] == "25"
    assert params["RNGFND2_ORIENT"] == "0"
    assert params["RNGFND3_ORIENT"] == "6"
    assert params["RNGFND4_ORIENT"] == "2"


def test_frm1_and_jpg1_packet_encoding() -> None:
    import frame_source

    img = np.zeros((60, 80, 3), dtype=np.uint8)
    img[10:20, 15:30] = (40, 180, 220)
    pkt = ue5_bridge.encode_frm1_packet(img, seq=42, t_unix=1234.5)
    magic, w, h, nbytes, ts = frame_source.STREAM_HEADER.unpack(pkt[:28])
    assert magic == b"FRM1"
    assert (w, h, nbytes) == (80, 60, 80 * 60 * 3)
    assert math.isclose(ts, 1234.5)
    assert len(pkt) == 28 + nbytes

    jpkt = ue5_bridge.encode_jpg1_packet(img)
    assert jpkt is not None
    jmagic, jlen = struct.unpack("<4sI", jpkt[:8])
    assert jmagic == b"JPG1"
    assert len(jpkt) == 8 + jlen


def test_decode_airsim_bgr_rgb_and_rgba() -> None:
    rgb_in = np.zeros((12, 16, 3), dtype=np.uint8)
    rgb_in[:, :] = (10, 80, 220)  # R=10, G=80, B=220
    out3 = ue5_bridge.decode_airsim_bgr(rgb_in.tobytes(), 16, 12)
    assert out3 is not None and out3.shape == (12, 16, 3)
    assert tuple(int(v) for v in out3[0, 0]) == (220, 80, 10)  # B, G, R

    rgba_in = np.zeros((12, 16, 4), dtype=np.uint8)
    rgba_in[:, :] = (15, 95, 240, 255)
    out4 = ue5_bridge.decode_airsim_bgr(rgba_in.tobytes(), 16, 12)
    assert out4 is not None and out4.shape == (12, 16, 3)
    assert tuple(int(v) for v in out4[0, 0]) == (240, 95, 15)


def test_optflow_math_and_ned_rotation() -> None:
    # Единичный кватернион сохраняет вектор скорости
    vx, vy, vz = ue5_bridge.quat_ned_to_body_frd(1.0, -0.5, 0.2, 0.0, 0.0, 0.0, 1.0)
    assert math.isclose(vx, 1.0) and math.isclose(vy, -0.5) and math.isclose(vz, 0.2)

    frx, fry = ue5_bridge.compute_optflow_rates_frd(1.0, 0.0, 0.0, 0.0, range_m=2.0)
    assert math.isclose(frx, 0.0) and math.isclose(fry, 0.5)
    fx, fy = ue5_bridge.encode_mav_optflow_int16(frx, fry, dt_s=0.04, flow_scaler=-800.0)
    assert fx == 0 and fy > 0


def test_corridor_rangefinders_and_aruco_tilt_compensation() -> None:
    # Внутри коридора (Y=-30.0 -> pos_rel=(0, -4.0, -1.0)), Yaw=-90° (вдоль -Y)
    q_m90 = (0.0, 0.0, -math.sqrt(0.5), math.sqrt(0.5))
    d_down, d_front, d_left, d_right = ue5_bridge.compute_corridor_rangefinders_ned(
        (0.0, -4.0, -1.0), q_m90
    )
    assert math.isclose(d_down, 1.222, abs_tol=0.01)
    assert math.isclose(d_front, 8.0, abs_tol=0.01)
    assert math.isclose(d_left, 1.30, abs_tol=0.02)
    assert math.isclose(d_right, 1.30, abs_tol=0.02)

    # Разворот на 180° (Yaw=+90°), смещение на +0.30 м к восточному стеллажу
    q_p90 = (0.0, 0.0, +math.sqrt(0.5), math.sqrt(0.5))
    _, _, d_left_turn, d_right_turn = ue5_bridge.compute_corridor_rangefinders_ned(
        (0.30, -4.0, -1.0), q_p90
    )
    assert math.isclose(d_left_turn, 1.00, abs_tol=0.02)
    assert math.isclose(d_right_turn, 1.60, abs_tol=0.02)

    # Компенсация наклона нижней камеры убирает ложное смещение от крена/тангажа
    roll_rad = math.radians(5.0)
    pitch_rad = math.radians(-4.0)
    h = 2.0
    det_raw = ue5_bridge.ArucoDetection(
        found=True,
        marker_id=0,
        err_right_m=0.10 + h * math.tan(roll_rad),
        err_fwd_m=-0.05 - h * math.tan(pitch_rad),
        est_alt_m=h,
    )
    det_comp = ue5_bridge.compensate_aruco_tilt(det_raw, roll_rad, pitch_rad, alt_m=h)
    assert math.isclose(det_comp.err_right_m, 0.10, abs_tol=1e-6)
    assert math.isclose(det_comp.err_fwd_m, -0.05, abs_tol=1e-6)


def test_scene_setup_spawns_96_qr_plus_aruco(tmp_path: Path) -> None:
    manifest = json.loads((REPO_ROOT / "sim" / "assets" / "labels_manifest.json").read_text(encoding="utf-8"))
    items = ue5_scene_setup.compute_label_spawns_from_manifest(
        manifest,
        repo_root=REPO_ROOT,
        origin_ned=(1.0, -2.0, 0.0),
        yaw_offset_deg=0.0,
    )
    # 48 пар * 2 (ячейка + коробка) = 96 QR + 1 площадка ArUco = 97 объектов
    assert len(items) == 97
    assert items[-1].name == ue5_scene_setup.ARUCO_ACTOR_NAME
    assert items[-1].texture_win_path.endswith("aruco_id0.png")

    # Режим factory.umap: ответный стеллаж + балки + 96 QR + ArUco = 178 объектов
    rack_items, label_items = ue5_scene_setup.compute_factory_corridor_spawns(manifest, repo_root=REPO_ROOT)
    assert len(label_items) == 97
    assert len(rack_items) + len(label_items) == 178
    assert label_items[-1].name == ue5_scene_setup.ARUCO_ACTOR_NAME

    # Генерация expected_codes_ue5.csv с фактическими высотами 4 ярусов
    import csv

    out_csv = ue5_scene_setup.write_ue5_expected_csv(
        REPO_ROOT / "sim" / "assets" / "print_out" / "expected_codes.csv",
        tmp_path / "expected_codes_ue5.csv",
    )
    with out_csv.open(encoding="utf-8", newline="") as f:
        shelf_rows = [r for r in csv.DictReader(f) if r.get("purpose") == "shelf"]
    assert len(shelf_rows) == 96
    heights = {r["shelf_height_m"] for r in shelf_rows}
    assert heights == {"0.65", "1.70", "3.12", "4.57"}

    # Проверка перевода WSL-пути в Windows
    assert ue5_scene_setup.to_windows_path("/mnt/c/CORTEXIS/inventory_drone/a.png") == (
        "C:\\CORTEXIS\\inventory_drone\\a.png"
    )
    est = ue5_scene_setup.infer_aisle_from_rack_poses(
        [{"name": "s1", "x": 0.0, "y": -2.0, "z": 0.0}, {"name": "s2", "x": 6.0, "y": 2.0, "z": 0.0}]
    )
    assert est["aisle_center_ned"] == [3.0, 0.0, 0.0]
