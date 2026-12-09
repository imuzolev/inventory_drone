#!/usr/bin/env python3
"""Аудит согласованности конфигов, systemd-юнитов, CLI и deploy-скриптов без железа.

Проверяет без доступа к дрону и без pymavlink/pyserial:
  1. Согласованность copter-gold.param и copter-forward.param с fpv_params.CHECKS
     и проверками fpv_handoff.preflight().
  2. Валидность ExecStart в inventory-handoff.service и всех пресетов (активных и
     закомментированных) в handoff.conf.example через fpv_handoff.build_parser().
  3. Политику Conflicts= в inventory-handoff.service и barcode-reader.service
     (совместимы в Э4, обе конфликтуют со sling-handoff.service).
  4. Валидность YAML-конфигов читалки (barcode_reader.yaml,
     barcode_reader_op5b_decxin.yaml) и deploy.yaml (host == 192.168.0.59).
  5. Компиляцию всех .py в real/flight/ardupilot/ и чистый --help под cp1251
     для всех CLI-утилит с argparse.
  6. Структуру, безопасность и (при наличии bash) синтаксис / --dry-run
     скриптов install_flight.sh и install_onboard.sh.

Запуск: py -3 -m pytest real/flight/tests/test_config_consistency.py -q
"""

from __future__ import annotations

import io
import os
import py_compile
import re
import shlex
import shutil
import subprocess
import sys
import types
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
FLIGHT_DIR = REPO_ROOT / "real" / "flight"
ARDUPILOT_DIR = FLIGHT_DIR / "ardupilot"
CONFIG_DIR = FLIGHT_DIR / "config"
FLIGHT_DEPLOY_DIR = FLIGHT_DIR / "deploy"
ONBOARD_DIR = REPO_ROOT / "real" / "onboard"
ONBOARD_DEPLOY_DIR = ONBOARD_DIR / "deploy"

for _p in (str(ARDUPILOT_DIR), str(ONBOARD_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import barcode_reader
import fpv_handoff
import fpv_params
import reader_config

ARGPARSE_CLI_SCRIPTS = (
    "ahrs_check.py",
    "batt_cal.py",
    "fc_ardupilot.py",
    "fpv_handoff.py",
    "fpv_params.py",
    "fpv_report.py",
)


def _parse_conflicts(unit_path: Path) -> set[str]:
    units: set[str] = set()
    for line in unit_path.read_text(encoding="utf-8").splitlines():
        stripped = line.strip()
        if stripped.startswith("Conflicts="):
            units.update(stripped.split("=", 1)[1].split())
    return units


def _non_comment_shell_lines(path: Path) -> list[str]:
    lines: list[str] = []
    for raw in path.read_text(encoding="utf-8").splitlines():
        s = raw.strip()
        if not s or s.startswith("#"):
            continue
        lines.append(s)
    return lines


def test_copter_params_match_checks_and_preflight(monkeypatch):
    gold = dict(fpv_params.read_file(CONFIG_DIR / "copter-gold.param"))
    fwd = dict(fpv_params.read_file(CONFIG_DIR / "copter-forward.param"))

    assert len(gold) >= 1000, "copter-gold.param должен быть полным дампом FC"
    assert len(fwd) >= 20, "copter-forward.param не должен быть пустым"

    # 1. Каждый параметр из copter-forward.param обязан совпадать с copter-gold.param.
    fwd_diffs = []
    for name, val in fwd.items():
        if name not in gold or abs(gold[name] - val) >= 1e-3:
            fwd_diffs.append((name, val, gold.get(name)))
    assert not fwd_diffs, f"Расхождения copter-forward vs copter-gold: {fwd_diffs}"

    # 2. Таблица fpv_params.CHECKS: все параметры есть в gold и все want совпадают.
    missing_in_gold = []
    mismatches = []
    for name, want, _why in fpv_params.CHECKS:
        if name not in gold:
            missing_in_gold.append(name)
            continue
        if want is not None:
            if abs(gold[name] - want) >= 1e-3:
                mismatches.append((name, "gold", want, gold[name]))
            if name in fwd and abs(fwd[name] - want) >= 1e-3:
                mismatches.append((name, "fwd", want, fwd[name]))
    assert not missing_in_gold, f"Параметры CHECKS отсутствуют в copter-gold: {missing_in_gold}"
    assert not mismatches, f"Расхождения CHECKS: {mismatches}"

    # Живой дамп copter-gold.param не подделан (ARMING_SKIPCHK=64), а cmd_check даёт 0.
    assert gold["ARMING_SKIPCHK"] == pytest.approx(64.0)
    monkeypatch.setattr(fpv_params, "get_param", lambda _m, n: gold.get(n))
    buf = io.StringIO()
    monkeypatch.setattr(sys, "stdout", buf)
    rc = fpv_params.cmd_check(object())
    assert rc == 0, f"fpv_params.cmd_check вернул {rc}:\n{buf.getvalue()}"

    # 3. Явные инварианты fpv_handoff.py::preflight на copter-gold.param.
    assert round(gold["RCMAP_ROLL"]) == 1
    assert round(gold["RCMAP_PITCH"]) == 2
    assert round(gold["RCMAP_THROTTLE"]) == 3
    assert round(gold["RCMAP_YAW"]) == 4
    assert round(gold["FLTMODE_CH"]) == 7
    assert round(gold["RC5_OPTION"]) == 31
    assert round(gold["RC6_OPTION"]) == 0
    assert round(gold["RC7_OPTION"]) == 0
    assert round(gold["RC8_OPTION"]) == 0
    assert (round(gold["RC_OPTIONS"]) & fpv_handoff.RC_OPT_IGNORE_OVERRIDES) == 0
    assert 0.0 < gold["RC_OVERRIDE_TIME"] <= 3.0
    assert round(gold["SERIAL1_PROTOCOL"]) == 23
    assert round(gold["SERIAL4_PROTOCOL"]) == 2
    assert round(gold["SERIAL4_BAUD"]) == 115
    assert round(gold["FS_THR_ENABLE"]) == 3

    # 4. Сквозной прогон fpv_handoff.preflight() по живому дампу copter-gold.param
    #    с неиспользуемым CH8 (chan8_raw=0, дефолт --go-ch 0).
    class FakeLink:
        def recv_match(self, type=None, blocking=False, timeout=0):
            return types.SimpleNamespace(
                chancount=7,
                chan1_raw=1500,
                chan2_raw=1500,
                chan3_raw=1000,
                chan4_raw=1500,
                chan5_raw=2000,
                chan6_raw=1000,
                chan7_raw=1500,
                chan8_raw=0,
            )

    monkeypatch.setattr(fpv_handoff, "get_param", lambda _m, n: gold.get(n))
    args = fpv_handoff.build_parser().parse_args(["--do", "shelf", "--rc-probe", "0.02"])
    assert args.go_ch == 0
    rate = fpv_handoff.preflight(FakeLink(), args)
    assert rate > 0.0


def test_handoff_execstart_and_presets_parse():
    unit_text = (FLIGHT_DEPLOY_DIR / "inventory-handoff.service").read_text(encoding="utf-8")
    exec_lines = [
        line.strip().split("=", 1)[1]
        for line in unit_text.splitlines()
        if line.strip().startswith("ExecStart=")
    ]
    assert len(exec_lines) == 1, "В inventory-handoff.service должна быть ровно одна строка ExecStart"
    tokens = shlex.split(exec_lines[0])
    script_idx = next(i for i, tok in enumerate(tokens) if tok.endswith("fpv_handoff.py"))
    assert tokens[-1] == "$HANDOFF_ARGS", "ExecStart должен завершаться $HANDOFF_ARGS"
    base_args = tokens[script_idx + 1 : -1]

    parser = fpv_handoff.build_parser()
    base_ns = parser.parse_args(base_args)
    assert base_ns.do == "level"
    assert base_ns.take_mode == "alt_hold"
    assert base_ns.go_ch == 0

    conf_lines = (FLIGHT_DEPLOY_DIR / "handoff.conf.example").read_text(encoding="utf-8").splitlines()
    preset_re = re.compile(r'^(#\s*)?HANDOFF_ARGS="([^"]*)"\s*$')
    active_presets: list[str] = []
    all_presets: list[tuple[bool, str]] = []
    for line in conf_lines:
        m = preset_re.match(line.strip())
        if not m:
            continue
        is_active = m.group(1) is None
        arg_str = m.group(2)
        all_presets.append((is_active, arg_str))
        if is_active:
            active_presets.append(arg_str)

    assert len(active_presets) == 1, f"Ожидалась 1 активная строка HANDOFF_ARGS, найдено: {active_presets}"
    assert len(all_presets) >= 4, f"Ожидались все пресеты (level/climb/shelf/motors), найдено: {all_presets}"

    parsed_modes: set[str] = set()
    for is_active, arg_str in all_presets:
        ns = parser.parse_args(base_args + shlex.split(arg_str))
        parsed_modes.add(ns.do)
        if is_active:
            assert ns.do == "level", "Активным пресетом по умолчанию должен быть безопасный --do level"
        if ns.do == "shelf":
            assert ns.take_mode == "alt_hold"
            assert ns.shelf_top > 0
            assert ns.shelf_ceiling_margin > 0
            assert ns.shelf_pause_max > 0

    assert {"level", "climb", "shelf", "motors"}.issubset(parsed_modes)


def test_barcode_reader_execstart_and_presets_parse():
    unit_path = ONBOARD_DEPLOY_DIR / "barcode-reader.service"
    unit_raw = unit_path.read_bytes()
    assert b"\r" not in unit_raw, "barcode-reader.service должен иметь LF без CRLF"
    unit_text = unit_raw.decode("utf-8")

    assert "EnvironmentFile=-/home/orangepi/barcode/reader.conf" in unit_text
    exec_lines = [
        line.strip().split("=", 1)[1]
        for line in unit_text.splitlines()
        if line.strip().startswith("ExecStart=")
    ]
    assert len(exec_lines) == 1, "В barcode-reader.service должна быть ровно одна строка ExecStart"
    tokens = shlex.split(exec_lines[0])
    script_idx = next(i for i, tok in enumerate(tokens) if tok.endswith("barcode_reader.py"))
    assert tokens[-1] == "$READER_ARGS", "ExecStart должен завершаться $READER_ARGS"
    base_args = tokens[script_idx + 1 : -1]

    base_ns = barcode_reader.parse_args(base_args)
    assert base_ns.config == Path("barcode_reader.yaml")
    assert base_ns.pause_marker is None

    conf_path = ONBOARD_DEPLOY_DIR / "reader.conf.example"
    conf_raw = conf_path.read_bytes()
    assert b"\r" not in conf_raw, "reader.conf.example должен иметь LF без CRLF"
    conf_lines = conf_raw.decode("utf-8").splitlines()

    preset_re = re.compile(r'^(#\s*)?READER_ARGS="([^"]*)"\s*$')
    active_presets: list[str] = []
    all_presets: list[tuple[bool, str]] = []
    for line in conf_lines:
        m = preset_re.match(line.strip())
        if not m:
            continue
        is_active = m.group(1) is None
        arg_str = m.group(2)
        all_presets.append((is_active, arg_str))
        if is_active:
            active_presets.append(arg_str)

    assert len(active_presets) == 1, f"Ожидалась 1 активная строка READER_ARGS, найдено: {active_presets}"
    assert active_presets[0] == "", "Активный пресет по умолчанию должен оставлять базовый профиль DV20"
    assert len(all_presets) >= 4, f"Ожидались базовый, Э4 (pause-marker) и OP5B+DECXIN пресеты: {all_presets}"

    saw_dv20_base = False
    saw_dv20_e4 = False
    saw_decxin = False
    for _is_active, arg_str in all_presets:
        ns = barcode_reader.parse_args(base_args + shlex.split(arg_str))
        cfg_path = ONBOARD_DIR / ns.config
        assert cfg_path.is_file(), f"Конфиг из пресета не найден: {cfg_path}"
        cfg = reader_config.with_overrides(
            reader_config.load_config(cfg_path),
            log_dir=ns.log_dir,
            rotate_deg=ns.rotate_deg,
            device=barcode_reader._device_arg(ns.device),
            pause_marker=ns.pause_marker,
        )
        if ns.config.name == "barcode_reader.yaml" and not cfg.pause_marker.enabled:
            saw_dv20_base = True
        if (
            ns.config.name == "barcode_reader.yaml"
            and cfg.pause_marker.enabled
            and cfg.pause_marker.path == fpv_handoff.DEFAULT_PAUSE_FILE
        ):
            saw_dv20_e4 = True
        if (
            ns.config.name == "barcode_reader_op5b_decxin.yaml"
            and cfg.pause_marker.enabled
            and cfg.rotate.deg == 0
        ):
            saw_decxin = True

    assert saw_dv20_base, "В reader.conf.example не найден базовый пресет Э2 DV20"
    assert saw_dv20_e4, "В reader.conf.example не найден пресет Э4 DV20 + --pause-marker"
    assert saw_decxin, "В reader.conf.example не найден пресет OP5B + DECXIN"


def test_systemd_conflicts_and_paths_policy():
    flight_unit = FLIGHT_DEPLOY_DIR / "inventory-handoff.service"
    onboard_unit = ONBOARD_DEPLOY_DIR / "barcode-reader.service"

    flight_conflicts = _parse_conflicts(flight_unit)
    onboard_conflicts = _parse_conflicts(onboard_unit)

    assert "sling-handoff.service" in flight_conflicts
    assert "sling-handoff.service" in onboard_conflicts
    assert "barcode-reader.service" not in flight_conflicts
    assert "inventory-handoff.service" not in onboard_conflicts

    flight_text = flight_unit.read_text(encoding="utf-8")
    assert "Environment=DRONE_FC=/dev/ttyS0" in flight_text
    assert "Environment=DRONE_LOG_DIR=/home/orangepi/" in flight_text
    assert "/var/log" not in flight_text


def test_onboard_yaml_and_deploy_configs():
    base_cfg = reader_config.load_config(ONBOARD_DIR / "barcode_reader.yaml")
    decxin_cfg = reader_config.load_config(ONBOARD_DIR / "barcode_reader_op5b_decxin.yaml")

    assert base_cfg.pause_marker.enabled is False
    assert base_cfg.pause_marker.path == fpv_handoff.DEFAULT_PAUSE_FILE
    assert base_cfg.log.dir.startswith("/home/orangepi/")
    assert base_cfg.camera.width == 1920 and base_cfg.camera.height == 1080
    assert base_cfg.rotate.deg == 180

    assert decxin_cfg.pause_marker.enabled is True
    assert decxin_cfg.pause_marker.path == fpv_handoff.DEFAULT_PAUSE_FILE
    assert decxin_cfg.log.dir.startswith("/home/orangepi/")
    assert decxin_cfg.rotate.deg == 0
    assert decxin_cfg.timing.cam_lag_s == pytest.approx(0.10)
    assert decxin_cfg.camera.fps <= 120, "400 fps запрещён из-за ERR-H-011 (USB 3.0 disconnect)"

    deploy_cfg = yaml.safe_load((ONBOARD_DEPLOY_DIR / "deploy.yaml").read_text(encoding="utf-8"))
    assert deploy_cfg["board"]["host"] == "192.168.0.59"
    assert deploy_cfg["board"]["user"] == "orangepi"
    assert deploy_cfg["remote"]["log_dir"].startswith("/home/orangepi/")


def test_ardupilot_scripts_compile_and_cli_help_cp1251():
    py_files = sorted(ARDUPILOT_DIR.glob("*.py"))
    assert py_files, "В real/flight/ardupilot/ не найдены .py файлы"
    for path in py_files:
        py_compile.compile(str(path), doraise=True)

    env = dict(os.environ, PYTHONIOENCODING="cp1251")
    for name in ARGPARSE_CLI_SCRIPTS:
        script = ARDUPILOT_DIR / name
        assert script.is_file(), f"Не найден скрипт {script}"
        res = subprocess.run(
            [sys.executable, str(script), "--help"],
            check=False,
            env=env,
            capture_output=True,
            timeout=15,
        )
        stderr = res.stderr.decode("cp1251", errors="replace")
        stdout = res.stdout.decode("cp1251", errors="replace")
        assert res.returncode == 0, f"{name} --help завершился с кодом {res.returncode}: {stderr}"
        assert stdout.strip(), f"{name} --help ничего не вывел в stdout"
        assert "UnicodeEncodeError" not in stderr
        assert "ModuleNotFoundError" not in stderr
        assert "Traceback" not in stderr


def test_deploy_shell_scripts_safety_and_syntax():
    install_flight = FLIGHT_DEPLOY_DIR / "install_flight.sh"
    install_onboard = ONBOARD_DEPLOY_DIR / "install_onboard.sh"

    forbidden_tokens = (
        "motor_test",
        "MOT_PWM_TYPE",
        "ESC_CALIBRATION",
        "--motors-may-move",
        "fpv_params.py apply",
    )

    for script in (install_flight, install_onboard):
        raw = script.read_bytes()
        assert b"\r" not in raw, f"{script.name} должен иметь переводы строк LF без CRLF"
        text = raw.decode("utf-8")
        lines = _non_comment_shell_lines(script)

        assert "set -euo pipefail" in lines, f"{script.name}: отсутствует set -euo pipefail"
        assert any(
            re.search(r"(^|\s)sync(\s|$|;)", ln) for ln in lines
        ), f"{script.name}: отсутствует sync (урок ERR-S-001, commit=600)"

        for bad in forbidden_tokens:
            assert bad not in text, f"{script.name} не должен содержать '{bad}'"

        # Ни один из скриптов не должен запускать службы командой systemctl start.
        assert not any(
            re.search(r"^\s*(sudo\s+|run_cmd\s+sudo\s+)?systemctl\s+start\b", ln) for ln in lines
        ), f"{script.name} не должен запускать службу через systemctl start"

    # Специфичные проверки install_flight.sh
    flight_text = install_flight.read_text(encoding="utf-8")
    flight_lines = _non_comment_shell_lines(install_flight)
    assert "/dev/ttyS0" in flight_text
    assert "sling-handoff.service" in flight_text
    assert "DO_ENABLE=0" in flight_lines
    assert 'PRESET="level"' in flight_lines
    # systemctl enable допускается только под флагом --enable ($DO_ENABLE -eq 1).
    enable_idx = [
        i
        for i, ln in enumerate(flight_lines)
        if re.search(r"^\s*(sudo\s+|run_cmd\s+sudo\s+)?systemctl\s+enable\b", ln)
    ]
    assert len(enable_idx) == 1
    guard_window = "\n".join(flight_lines[max(0, enable_idx[0] - 3) : enable_idx[0]])
    assert 'DO_ENABLE" -eq 1' in guard_window

    # Специфичная проверка install_onboard.sh: никаких systemctl enable вообще.
    onboard_lines = _non_comment_shell_lines(install_onboard)
    assert not any(
        re.search(r"systemctl\s+enable\b", ln) for ln in onboard_lines
    ), "install_onboard.sh не должен вызывать systemctl enable"

    # Специфичная проверка probe_onboard.sh: Orange Pi 5B, только чтение, LF и bash -n.
    probe_script = ONBOARD_DEPLOY_DIR / "probe_onboard.sh"
    probe_raw = probe_script.read_bytes()
    assert b"\r" not in probe_raw, "probe_onboard.sh должен иметь LF без CRLF"
    probe_text = probe_raw.decode("utf-8")
    assert "/dev/ttyAS2" not in probe_text, "probe_onboard.sh не должен упоминать устаревший /dev/ttyAS2"
    for required in (
        "/dev/ttyS0",
        "inventory-handoff.service",
        "usbcore\\.autosuspend=-1",
        "/proc/cmdline",
        "/proc/mounts",
        "commit=",
        "640x480",
    ):
        assert required in probe_text, f"В probe_onboard.sh отсутствует '{required}'"
    for forbidden in ("systemctl stop", "systemctl start", "systemctl disable", "sudo", "rm ", "pip install"):
        assert forbidden not in probe_text, f"probe_onboard.sh должен быть read-only (найдено '{forbidden}')"

    # При наличии bash проверяем синтаксис и --dry-run.
    bash = shutil.which("bash")
    if bash:
        for rel in (
            "real/flight/deploy/install_flight.sh",
            "real/onboard/deploy/install_onboard.sh",
            "real/onboard/deploy/probe_onboard.sh",
        ):
            r = subprocess.run(
                [bash, "-n", rel], check=False, cwd=REPO_ROOT, capture_output=True, timeout=15
            )
            assert r.returncode == 0, f"bash -n {rel} failed: {r.stderr.decode('utf-8', 'replace')}"

        for preset in ("level", "shelf"):
            r = subprocess.run(
                [bash, "real/flight/deploy/install_flight.sh", "--dry-run", "--preset", preset],
                check=False,
                cwd=REPO_ROOT,
                capture_output=True,
                timeout=15,
            )
            out = r.stdout.decode("utf-8", errors="replace")
            err = r.stderr.decode("utf-8", errors="replace")
            assert r.returncode == 0, f"install_flight.sh --dry-run --preset {preset} failed: {err}"
            assert "[dry-run] sync && sudo sync" in out
            assert "[dry-run] sudo systemctl enable" not in out
            assert "sudo systemctl start" not in out or "запуск вручную" in out
