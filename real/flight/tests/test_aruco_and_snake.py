"""Unit- и closed-loop-тесты детекции ArUco, контроллера посадки и 3-секционной змейки."""

from __future__ import annotations

import math
import sys
import types
from pathlib import Path

import cv2
import numpy as np

ARDU_DIR = Path(__file__).resolve().parents[1] / "ardupilot"
if str(ARDU_DIR) not in sys.path:
    sys.path.insert(0, str(ARDU_DIR))

import aruco_landing
import fpv_handoff
from warehouse_mission import CorridorShelfController, SnakeShelfController


def _make_downward_frame_with_aruco(
    *,
    width: int = 800,
    height: int = 450,
    marker_id: int = 0,
    marker_px: int = 120,
    offset_u: int = 0,
    offset_v: int = 0,
) -> np.ndarray:
    canvas = np.full((height, width, 3), 185, dtype=np.uint8)
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    marker = cv2.aruco.generateImageMarker(aruco_dict, marker_id, marker_px)

    pad_px = round(marker_px * 1.6)
    cx = width // 2 + offset_u
    cy = height // 2 + offset_v
    px0, py0 = cx - pad_px // 2, cy - pad_px // 2
    mx0, my0 = cx - marker_px // 2, cy - marker_px // 2
    canvas[py0 : py0 + pad_px, px0 : px0 + pad_px] = 250
    canvas[my0 : my0 + marker_px, mx0 : mx0 + marker_px] = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)
    return canvas


def test_aruco_detector_signs_and_metric_offset() -> None:
    det = aruco_landing.ArucoDetector(target_id=0, marker_size_m=0.40, hfov_rad=1.5009832)

    # 1. Маркер в центре -> нулевое смещение
    f_center = _make_downward_frame_with_aruco(offset_u=0, offset_v=0, marker_px=120)
    r0 = det.detect(f_center)
    assert r0.found is True and r0.marker_id == 0
    assert abs(r0.err_right_m) < 0.015
    assert abs(r0.err_fwd_m) < 0.015
    assert r0.est_alt_m is not None and 1.2 <= r0.est_alt_m <= 1.7

    # 2. Маркер справа (+u) и сверху (-v -> впереди дрона +fwd)
    f_rf = _make_downward_frame_with_aruco(offset_u=+120, offset_v=-60, marker_px=120)
    r1 = det.detect(f_rf)
    assert r1.found is True
    assert abs(r1.err_right_m - 0.40) < 0.03
    assert abs(r1.err_fwd_m - 0.20) < 0.03

    # 3. Маркер слева (-u) и снизу (+v -> сзади дрона -fwd)
    f_lb = _make_downward_frame_with_aruco(offset_u=-90, offset_v=+90, marker_px=120)
    r2 = det.detect(f_lb)
    assert r2.found is True
    assert abs(r2.err_right_m - (-0.30)) < 0.03
    assert abs(r2.err_fwd_m - (-0.30)) < 0.03

    # 4. Чужой ID маркера игнорируется
    f_wrong = _make_downward_frame_with_aruco(marker_id=5, marker_px=120)
    assert det.detect(f_wrong).found is False


def test_aruco_target_file_atomic_and_ttl(tmp_path: Path) -> None:
    p = tmp_path / "aruco.json"
    d = aruco_landing.ArucoDetection(found=True, marker_id=0, err_right_m=0.12, err_fwd_m=-0.08, size_px=100.0)
    now = 1796800000.0
    assert aruco_landing.write_aruco_target_atomic(p, d, t_unix=now) is True
    loaded = aruco_landing.read_aruco_target(p, p.stat().st_mtime + 0.1, ttl=0.6)
    assert loaded is not None and loaded.found is True
    assert abs(loaded.err_right_m - 0.12) < 1e-4
    stale = aruco_landing.read_aruco_target(p, p.stat().st_mtime + 2.0, ttl=0.6)
    assert stale is None


def test_aruco_landing_controller_closed_loop_convergence() -> None:
    for pitch_sign in (+1, -1):
        ctrl = aruco_landing.ArucoLandingController(
            hover_thr=1500,
            pitch_back_sign=pitch_sign,
            descend_us=95,
        )
        right = -0.60
        fwd = +0.45
        alt = 1.80
        dt = 0.05
        t = 0.0
        for _ in range(500):
            err_r = -right
            err_f = -fwd
            det = aruco_landing.ArucoDetection(
                found=alt >= 0.35,
                marker_id=0,
                err_right_m=err_r,
                err_fwd_m=err_f,
                est_alt_m=alt,
                size_px=100.0,
            )
            r_pwm, p_pwm, thr_pwm, y_pwm = ctrl.step(t, det, alt_m=alt)
            assert all(pwm > 0 for pwm in (r_pwm, p_pwm, thr_pwm, y_pwm))
            v_right = (r_pwm - 1500) * 0.005
            v_fwd = -pitch_sign * (p_pwm - 1500) * 0.005
            v_z = (thr_pwm - 1500) * 0.004
            right += v_right * dt
            fwd += v_fwd * dt
            alt = max(0.18, alt + v_z * dt)
            t += dt
            if ctrl.state == "landed":
                break
        assert ctrl.state == "landed" and ctrl.ready_to_land is True
        assert math.hypot(right, fwd) < 0.08
        assert alt <= 0.35


def _snake_args(**overrides) -> types.SimpleNamespace:
    base = {
        "do": "shelf",
        "sw_ch": 6,
        "sw_hi": 1700,
        "sw_lo": 1600,
        "go_ch": 0,
        "go_hi": 1700,
        "go_lo": 1600,
        "go_wait": 0.0,
        "take_mode": "loiter",
        "settle": 1.0,
        "hold": 1.0,
        "deflect": 80,
        "deflect_thr": 0,
        "max_sec": 0.0,
        "grace": 5.0,
        "max_angle": 30.0,
        "max_rate": 400.0,
        "min_volt": 21.0,
        "rc_timeout": 0.5,
        "tel_timeout": 1.0,
        "shelf_sections": 3,
        "shelf_bay_step": 1.60,
        "shelf_shift_dir": 1,
        "shelf_top": 1.60,
        "shelf_ceiling_margin": 0.50,
        "shelf_tol": 0.12,
        "shelf_top_hold": 0.3,
        "shelf_climb_us": 100,
        "shelf_descend_us": 95,
        "shelf_pause_file": "",
        "shelf_pause_ttl": 1.5,
        "shelf_pause_max": 1.0,
        "dist_target": 1.50,
        "dist_min": 1.00,
        "dist_deadband": 0.08,
        "dist_kp": 120.0,
        "dist_max_us": 90,
        "dist_retreat_us": 120,
        "dist_slew_us": 30,
        "dist_gap_m": 0.45,
        "dist_pitch_sign": 0,
        "aruco_file": "/dev/shm/test-aruco.json",
        "aruco_rel_fwd": 0.0,
        "aruco_rel_right": 0.0,
        "aruco_transit_alt_rel": 1.25,
    }
    base.update(overrides)
    return types.SimpleNamespace(**base)


def test_snake_shelf_controller_3_sections_return_to_start_both_rc2_signs() -> None:
    """Полный маршрут 3 секций «змейкой» + возврат в точку взлёта (0, 0) для RC2_REVERSED=0 и 1."""
    for pitch_sign in (+1, -1):
        a = _snake_args(dist_pitch_sign=pitch_sign)
        ctrl = SnakeShelfController(a, hover_thr=1500, pitch_back_sign=pitch_sign)

        fwd = 0.0
        right = 0.0
        alt = 0.50
        dt = 0.05
        t = 0.0
        phases_seen: set[str] = set()
        pause_fired = False

        for _ in range(3000):
            dist_front = max(0.3, 1.50 - fwd)
            shelf_pause = False
            if not pause_fired and ctrl.section == 1 and 0.95 <= alt <= 1.05:
                shelf_pause = True
                pause_fired = True

            # Маркер ArUco расположен строго в точке взлёта (fwd=0.0, right=0.0)
            err_f = 0.0 - fwd
            err_r = 0.0 - right
            aruco_seen = math.hypot(err_f, err_r) <= 1.2 and alt >= 0.35
            det = aruco_landing.ArucoDetection(
                found=aruco_seen,
                marker_id=0,
                err_right_m=err_r if aruco_seen else 0.0,
                err_fwd_m=err_f if aruco_seen else 0.0,
                est_alt_m=alt,
                size_px=100.0 if aruco_seen else 0.0,
            )

            st = {
                "alt": alt,
                "dist_front": dist_front,
                "dist_down": alt,
                "ned_x": -right,
                "ned_y": fwd,
                "yaw_deg": 90.0,
                "shelf_pause": shelf_pause,
                "aruco_det": det,
            }
            r_pwm, p_pwm, thr_pwm, y_pwm = ctrl.sticks(t, st)
            assert all(pwm > 0 for pwm in (r_pwm, p_pwm, thr_pwm, y_pwm))
            phases_seen.add(ctrl.phase)

            right += (r_pwm - 1500) * 0.005 * dt
            fwd += -pitch_sign * (p_pwm - 1500) * 0.005 * dt
            alt = max(0.18, alt + (thr_pwm - 1500) * 0.004 * dt)
            t += dt
            if ctrl.state == "done":
                break

        assert ctrl.state == "done"
        assert any("секция 1 подъём" in p for p in phases_seen)
        assert any("переход 1->2" in p for p in phases_seen)
        assert any("секция 2 спуск" in p for p in phases_seen)
        assert any("переход 2->3" in p for p in phases_seen)
        assert any("секция 3 подъём" in p for p in phases_seen)
        assert any("возврат к ArUco" in p for p in phases_seen)
        assert any("снижение ArUco" in p for p in phases_seen)
        assert any("пауза (штрихкод)" in p for p in phases_seen)
        # Точность возврата и посадки на точку взлёта (0.0, 0.0)
        assert math.hypot(fwd, right) < 0.08


def test_snake_hard_ceiling_and_baro_loss_all_phases() -> None:
    """Жёсткий потолок и потеря барометра работают на всех фазах, включая возврат и ArUco."""
    a = _snake_args(shelf_top=1.60, shelf_ceiling_margin=0.50)
    ctrl = SnakeShelfController(a, hover_thr=1500, pitch_back_sign=1)

    base = {
        "alt": 0.50,
        "dist_front": 1.50,
        "dist_down": 0.50,
        "ned_x": 0.0,
        "ned_y": 0.0,
        "yaw_deg": 90.0,
        "shelf_pause": False,
        "aruco_det": aruco_landing.ArucoDetection(found=True, marker_id=0, err_right_m=0.2, err_fwd_m=0.1),
    }
    ctrl.sticks(0.0, base)  # alt0 = 0.50 -> hard_ceiling = 2.60

    for phase_state in ("scan_up", "pause", "shift_top", "transit_to_pad", "aruco_land"):
        ctrl.state = phase_state
        # 1. Превышение жёсткого потолка -> немедленное снижение (thr < hover_thr)
        cmd_ceil = ctrl.sticks(1.0, dict(base, alt=2.70))
        assert cmd_ceil[2] < 1500
        assert "потолок" in ctrl.phase

        # 2. Потеря барометра -> безопасный вис (1500, 1500, hover_thr, 1500)
        ctrl.state = phase_state
        cmd_nobaro = ctrl.sticks(1.1, dict(base, alt=None))
        assert cmd_nobaro == (1500, 1500, 1500, 1500)
        assert "нет барометра" in ctrl.phase


def test_supervisor_ch6_down_and_ch5_disarm_release_during_snake() -> None:
    a = _snake_args()
    sup = fpv_handoff.Supervisor(a, hover_thr=1500, dz=(0.0, 0.0, 0.0), pitch_back_sign=1)
    assert isinstance(sup.shelf, SnakeShelfController)

    base_st = {
        "sw": 1900, "go": 0, "mode": fpv_handoff.MODE_LOITER,
        "roll_in": 1500, "pitch_in": 1500, "thr_in": 1500, "yaw_in": 1500,
        "tilt": 2.0, "rate": 5.0, "volts": 24.5, "rc_age": 0.02, "att_age": 0.02,
        "rc_health": True, "echo": True, "armed": True, "alt": 0.5,
        "dist_front": 1.5, "dist_down": 0.5, "ned_x": 0.0, "ned_y": 0.0, "yaw_deg": 90.0,
        "outs": (1500, 1500, 1500, 1500),
    }
    cmd, _ = sup.step(1.0, base_st)
    assert isinstance(cmd, tuple) and sup.pi_rules is True

    # CH6 вниз -> мгновенный RELEASE
    st_down = dict(base_st, sw=1100)
    cmd2, _ = sup.step(1.1, st_down)
    assert cmd2 is fpv_handoff.RELEASE and sup.pi_rules is False

    # Повторный вход и дизарм по CH5 -> мгновенный RELEASE и блокировка
    cmd3, _ = sup.step(1.5, base_st)
    assert isinstance(cmd3, tuple) and sup.pi_rules is True
    st_disarm = dict(base_st, armed=False)
    cmd4, _ = sup.step(1.6, st_disarm)
    assert cmd4 is fpv_handoff.RELEASE and sup.pi_rules is False and sup.blocked is True


def test_corridor_controller_4_tiers_turns_side_guard_and_aruco_landing() -> None:
    """Полный 4-ярусный проход по коридору с 3 разворотами на 180° и посадкой на ArUco."""
    for pitch_sign in (+1, -1):
        a = _snake_args(
            shelf_mode="corridor",
            corridor_length=4.90,
            corridor_tiers="0.0,0.50,1.00,1.50",
            corridor_cruise_us=145,
            corridor_yaw_max_us=180,
            dist_pitch_sign=pitch_sign,
        )
        ctrl = CorridorShelfController(a, hover_thr=1500, pitch_back_sign=pitch_sign)

        # Старт в (0, 0) с курсом yaw0 = 90° (на Восток = вдоль +Y_ned)
        ned_x = 0.0
        ned_y = 0.0
        yaw_rad = math.pi / 2.0
        alt = 0.50
        dt = 0.05
        t = 0.0
        phases_seen: set[str] = set()
        pause_fired = False
        side_guard_fired = False

        for _ in range(5000):
            # Координаты в системе коридора: along = ned_y, cross = -ned_x
            along = ned_y
            cross = -ned_x
            dist_l = 1.50 + cross if math.cos(yaw_rad - math.pi / 2.0) >= 0 else 1.50 - cross
            dist_r = 1.50 - cross if math.cos(yaw_rad - math.pi / 2.0) >= 0 else 1.50 + cross
            if not side_guard_fired and ctrl.tier == 1 and 1.5 <= along <= 1.7:
                dist_l = 0.85
                side_guard_fired = True

            shelf_pause = False
            if not pause_fired and ctrl.tier == 2 and 2.4 <= along <= 2.6:
                shelf_pause = True
                pause_fired = True

            # ArUco строго в стартовой точке (ned_x=0, ned_y=0), ошибки в текущей СК дрона
            e_n = 0.0 - ned_x
            e_e = 0.0 - ned_y
            err_fwd = e_n * math.cos(yaw_rad) + e_e * math.sin(yaw_rad)
            err_right = -e_n * math.sin(yaw_rad) + e_e * math.cos(yaw_rad)
            aruco_seen = math.hypot(err_fwd, err_right) <= 1.2 and alt >= 0.35
            det = aruco_landing.ArucoDetection(
                found=aruco_seen,
                marker_id=0,
                err_right_m=err_right if aruco_seen else 0.0,
                err_fwd_m=err_fwd if aruco_seen else 0.0,
                est_alt_m=alt,
                size_px=100.0 if aruco_seen else 0.0,
            )

            st = {
                "alt": alt,
                "dist_left": dist_l,
                "dist_right": dist_r,
                "dist_down": alt,
                "ned_x": ned_x,
                "ned_y": ned_y,
                "yaw_deg": math.degrees(yaw_rad),
                "shelf_pause": shelf_pause,
                "aruco_det": det,
            }
            r_pwm, p_pwm, thr_pwm, y_pwm = ctrl.sticks(t, st)
            assert all(pwm > 0 for pwm in (r_pwm, p_pwm, thr_pwm, y_pwm))
            phases_seen.add(ctrl.phase)

            v_right = (r_pwm - 1500) * 0.005
            v_fwd = -pitch_sign * (p_pwm - 1500) * 0.005
            v_z = (thr_pwm - 1500) * 0.004
            yaw_rate = (y_pwm - 1500) * 0.006  # rad/s
            v_n = v_fwd * math.cos(yaw_rad) - v_right * math.sin(yaw_rad)
            v_e = v_fwd * math.sin(yaw_rad) + v_right * math.cos(yaw_rad)
            ned_x += v_n * dt
            ned_y += v_e * dt
            yaw_rad = math.atan2(math.sin(yaw_rad + yaw_rate * dt), math.cos(yaw_rad + yaw_rate * dt))
            alt = max(0.18, alt + v_z * dt)
            t += dt
            if ctrl.state == "done":
                break

        assert ctrl.state == "done"
        assert any("ярус 1 (туда)" in p for p in phases_seen)
        assert any("разворот 1->2" in p for p in phases_seen)
        assert any("подъём на ярус 2" in p for p in phases_seen)
        assert any("ярус 2 (обратно)" in p for p in phases_seen)
        assert any("разворот 2->3" in p for p in phases_seen)
        assert any("ярус 3 (туда)" in p for p in phases_seen)
        assert any("разворот 3->4" in p for p in phases_seen)
        assert any("ярус 4 (обратно)" in p for p in phases_seen)
        assert any("защита дистанции" in p for p in phases_seen)
        assert any("пауза (штрихкод)" in p for p in phases_seen)
        assert any("снижение ArUco" in p for p in phases_seen)
        assert math.hypot(ned_x, ned_y) < 0.08


def test_corridor_supervisor_and_multi_pause_marker(tmp_path: Path) -> None:
    a = _snake_args(shelf_mode="corridor")
    sup = fpv_handoff.Supervisor(a, hover_thr=1500, dz=(0.0, 0.0, 0.0), pitch_back_sign=1)
    assert isinstance(sup.shelf, CorridorShelfController)

    # Проверка списка файлов паузы через запятую (левая + правая камеры)
    p1 = tmp_path / "pause_l"
    p2 = tmp_path / "pause_r"
    p2.write_text("1", encoding="utf-8")
    now = p2.stat().st_mtime + 0.1
    assert fpv_handoff.read_pause_marker(f"{p1},{p2}", now, 1.5) is True
    p2.write_text("0", encoding="utf-8")
    assert fpv_handoff.read_pause_marker(f"{p1},{p2}", now, 1.5) is False
