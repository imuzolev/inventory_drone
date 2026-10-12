#!/usr/bin/env python3
"""Заливка читалки Э0.3 на Orange Pi: пакет из git → scp → офлайн-установка → пробный прогон.

Запуск на ноутбуке (параметры — deploy.yaml):
  py -3 real/onboard/deploy/deploy.py lock            обновить wheels.lock (после правки requirements)
  py -3 real/onboard/deploy/deploy.py pack            собрать пакет из HEAD (без борта)
  py -3 real/onboard/deploy/deploy.py check           осмотреть борт, только чтение
  py -3 real/onboard/deploy/deploy.py push <пакет>    залить пакет и установить

Пакет собирается из закоммиченного real/onboard (блобы git, LF), а не из рабочей копии
Windows (CRLF ломает bash и systemd). Внутри: код без tests/, колёса под борт строго по хешам
wheels.lock (интернета на поле нет), пробные кадры, SHA256SUMS. Установка (install_onboard.sh) —
в отдельный venv remote.root/.venv, без sudo; sling-handoff, камеру, полётник и службу
barcode-reader не трогает. Пароль скрипт не спрашивает и не хранит: ssh/scp спрашивают сами.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import io
import re
import shlex
import subprocess
import sys
import tarfile
import tempfile
from collections import defaultdict
from dataclasses import dataclass, replace
from datetime import datetime, timezone
from pathlib import Path, PurePosixPath

import yaml

HERE = Path(__file__).resolve().parent
ONBOARD = HERE.parent
REPO_PREFIX = "real/onboard/"
# Не едет на борт: тесты (тянут генератор листов и pypdfium2), то, что собрал сам deploy.
EXCLUDE_PREFIXES = ("tests/", "deploy/out/")
BUNDLE_TOP = "bundle"
INSTALL_SCRIPT = "deploy/install_onboard.sh"
LOCK = "deploy/wheels.lock"
REQUIREMENTS = "requirements-onboard.txt"
PROBE_SCRIPT = HERE / "probe_onboard.sh"
SLING_DIR = "perehvat"  # SLING на борту: /home/orangepi/perehvat — сюда ничего не кладём
PIP_TIMEOUT_S = 60


class DeployError(RuntimeError):
    """Ошибка, после которой заливать нельзя; текст — для пользователя."""


@dataclass(frozen=True)
class Board:
    host: str
    user: str
    bind_address: str
    connect_timeout_s: int


@dataclass(frozen=True)
class Remote:
    root: str
    log_dir: str


@dataclass(frozen=True)
class Wheels:
    python_version: str
    abi: str
    pip_version: str
    platforms: tuple[str, ...]
    test_platforms: tuple[str, ...]


@dataclass(frozen=True)
class Smoke:
    sizes: tuple[str, ...]
    distance_m: float
    roll_deg: int
    repeats: int


@dataclass(frozen=True)
class DeployConfig:
    board: Board
    remote: Remote
    wheels: Wheels
    smoke: Smoke


# --- конфиг --------------------------------------------------------------------------------


def _section(raw: dict[str, object], name: str, types: dict[str, type | tuple[type, ...]]) -> dict:
    sec = raw.get(name)
    if not isinstance(sec, dict):
        raise DeployError(f"deploy.yaml: нет раздела {name}")
    if set(sec) != set(types):
        raise DeployError(f"deploy.yaml: {name}: ключи {sorted(sec)}, ждём {sorted(types)}")
    for key, want in types.items():
        val = sec[key]
        if not isinstance(val, want) or (isinstance(val, bool) and want is not bool):
            raise DeployError(f"deploy.yaml: {name}.{key} = {val!r} — не тот тип")
    return sec


def _str_list(val: list, what: str) -> tuple[str, ...]:
    if not all(isinstance(x, str) and x for x in val):
        raise DeployError(f"deploy.yaml: {what} — нужен список непустых строк")
    return tuple(val)


def _home_path(path: str, user: str, what: str) -> str:
    """Путь на борту: только внутри /home/<user>/ и не в папке SLING — проверка до любого ssh."""
    p = PurePosixPath(path)
    home = PurePosixPath("/home") / user
    if not p.is_absolute() or ".." in p.parts or home not in p.parents:
        raise DeployError(f"deploy.yaml: {what} = {path!r} — нужен путь внутри {home}/ без «..»")
    if SLING_DIR in p.relative_to(home).parts[:1]:
        raise DeployError(f"deploy.yaml: {what} = {path!r} — это папка SLING, туда не ставим")
    return str(p)


def load_config(path: Path) -> DeployConfig:
    try:
        raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as e:
        raise DeployError(f"{path}: {e}") from e
    if not isinstance(raw, dict) or set(raw) != {"board", "remote", "wheels", "smoke"}:
        raise DeployError("deploy.yaml: нужны ровно разделы board, remote, wheels, smoke")
    b = _section(raw, "board", {"host": str, "user": str, "bind_address": str, "connect_timeout_s": int})
    r = _section(raw, "remote", {"root": str, "log_dir": str})
    w = _section(
        raw,
        "wheels",
        {"python_version": str, "abi": str, "pip_version": str, "platforms": list, "test_platforms": list},
    )
    s = _section(raw, "smoke", {"sizes": list, "distance_m": (int, float), "roll_deg": int, "repeats": int})
    if not re.fullmatch(r"[a-z_][a-z0-9_-]*", b["user"]) or not b["host"] or b["connect_timeout_s"] <= 0:
        raise DeployError("deploy.yaml: board.user/host неверные или connect_timeout_s ≤ 0")
    if w["abi"] != "cp" + w["python_version"].replace(".", ""):
        raise DeployError(f"deploy.yaml: wheels.abi {w['abi']} не от python {w['python_version']}")
    if s["repeats"] < 1 or s["roll_deg"] not in (0, 90, 180, 270):
        raise DeployError("deploy.yaml: smoke.repeats < 1 или roll_deg не 0/90/180/270")
    platforms = _str_list(w["platforms"], "wheels.platforms")
    sizes = _str_list(s["sizes"], "smoke.sizes")
    if not platforms or not sizes:
        raise DeployError("deploy.yaml: пустые wheels.platforms или smoke.sizes")
    return DeployConfig(
        board=Board(b["host"], b["user"], b["bind_address"], b["connect_timeout_s"]),
        remote=Remote(
            _home_path(r["root"], b["user"], "remote.root"),
            _home_path(r["log_dir"], b["user"], "remote.log_dir"),
        ),
        wheels=Wheels(
            w["python_version"],
            w["abi"],
            w["pip_version"],
            platforms,
            _str_list(w["test_platforms"], "wheels.test_platforms"),
        ),
        smoke=Smoke(sizes, float(s["distance_m"]), s["roll_deg"], s["repeats"]),
    )


# --- git -----------------------------------------------------------------------------------


def _git(repo: Path, *args: str) -> bytes:
    proc = subprocess.run(["git", "-C", str(repo), *args], capture_output=True, check=False)
    if proc.returncode != 0:
        raise DeployError(f"git {' '.join(args)}: {proc.stderr.decode('utf-8', 'replace').strip()}")
    return proc.stdout


def repo_root(start: Path) -> Path:
    return Path(_git(start, "rev-parse", "--show-toplevel").decode().strip())


def onboard_files(repo: Path) -> list[str]:
    """Пути real/onboard/… в HEAD, кроме EXCLUDE_PREFIXES — относительно real/onboard."""
    out = _git(repo, "ls-tree", "-r", "-z", "--name-only", "HEAD", "--", REPO_PREFIX)
    rels = [p.decode("utf-8")[len(REPO_PREFIX) :] for p in out.split(b"\0") if p]
    keep = sorted(r for r in rels if not r.startswith(EXCLUDE_PREFIXES))
    missing = [f for f in (INSTALL_SCRIPT, LOCK, REQUIREMENTS) if f not in keep]
    if missing:
        raise DeployError(f"в HEAD нет {missing} — закоммитьте real/onboard")
    return keep


def blob(repo: Path, rel: str) -> bytes:
    """Содержимое файла как в git (LF), без перевода концов строк рабочей копии."""
    return _git(repo, "cat-file", "blob", f"HEAD:{REPO_PREFIX}{rel}")


def dirty_paths(repo: Path) -> list[str]:
    out = _git(repo, "status", "--porcelain", "--", REPO_PREFIX).decode("utf-8")
    return [line[3:] for line in out.splitlines() if line.strip()]


# --- колёса --------------------------------------------------------------------------------


def _pins(text: str) -> dict[str, str]:
    """{нормализованное имя: версия} из строк вида `name==ver ...` (комментарии и `\\` — мимо)."""
    pins: dict[str, str] = {}
    for line in text.splitlines():
        m = re.match(r"\s*([A-Za-z0-9][A-Za-z0-9._-]*)==([^\s;\\]+)", line)
        if m:
            pins[_norm(m.group(1))] = m.group(2)
    return pins


def _norm(name: str) -> str:
    return re.sub(r"[-_.]+", "-", name).lower()


def check_lock(requirements: str, lock: str, pip_version: str) -> None:
    """wheels.lock обязан закреплять ровно то же, что requirements-onboard.txt, плюс pip."""
    want = {**_pins(requirements), "pip": pip_version}
    have = _pins(lock)
    if want != have:
        raise DeployError(
            f"wheels.lock не совпадает с {REQUIREMENTS} + pip=={pip_version}: "
            f"ждём {want}, в lock {have} — обновите: deploy.py lock"
        )


def _pip_download(cfg: Wheels, platforms: tuple[str, ...], req: Path, dest: Path, hashes: bool) -> None:
    cmd = [sys.executable, "-m", "pip", "download", "--disable-pip-version-check", "--only-binary=:all:"]
    cmd += ["--timeout", str(PIP_TIMEOUT_S), "--no-deps", "-d", str(dest), "-r", str(req)]
    if hashes:
        cmd.append("--require-hashes")
    for plat in platforms:
        cmd += ["--platform", plat]
    cmd += ["--python-version", cfg.python_version, "--implementation", "cp"]
    for abi in (cfg.abi, "abi3", "none"):
        cmd += ["--abi", abi]
    proc = subprocess.run(
        cmd, capture_output=True, text=True, encoding="utf-8", errors="replace", check=False
    )
    if proc.returncode != 0:
        raise DeployError(f"pip download ({', '.join(platforms)}) не смог:\n{proc.stderr.strip()}")


def download_wheels(cfg: Wheels, lock: Path, dest: Path) -> list[Path]:
    """Колёса под борт строго по хешам lock (и pip — поднять venv без ensurepip и без сети)."""
    _pip_download(cfg, cfg.platforms, lock, dest, hashes=True)
    wheels = sorted(dest.glob("*.whl"))
    want = _pins(lock.read_text(encoding="utf-8"))
    got = {_norm(w.name.split("-")[0]) for w in wheels}
    if got != set(want):
        raise DeployError(f"pip download: колёса {sorted(got)}, ждём {sorted(want)}")
    return wheels


def make_lock(cfg: Wheels, requirements: Path) -> str:
    """wheels.lock: версии из requirements + pip, хеши колёс под борт и под проверку в WSL."""
    hashes: dict[str, set[str]] = defaultdict(set)
    versions: dict[str, str] = {}
    with tempfile.TemporaryDirectory(prefix="lock_") as tmp:
        req = Path(tmp) / "req.txt"
        req.write_text(
            requirements.read_text(encoding="utf-8") + f"\npip=={cfg.pip_version}\n", encoding="utf-8"
        )
        for i, platforms in enumerate(p for p in (cfg.platforms, cfg.test_platforms) if p):
            dest = Path(tmp) / f"w{i}"
            _pip_download(cfg, platforms, req, dest, hashes=False)
            for whl in dest.glob("*.whl"):
                name, version = whl.name.split("-")[:2]
                versions[_norm(name)] = version
                hashes[_norm(name)].add(hashlib.sha256(whl.read_bytes()).hexdigest())
    lines = [
        "# Колёса читалки строго по хешам (pip --require-hashes). Не править руками —",
        "# deploy.py lock. Хеши: борт (wheels.platforms) + проверка в WSL (wheels.test_platforms).",
    ]
    for name in sorted(versions):
        hs = " \\\n    ".join(f"--hash=sha256:{h}" for h in sorted(hashes[name]))
        lines.append(f"{name}=={versions[name]} \\\n    {hs}")
    return "\n".join(lines) + "\n"


# --- пакет ---------------------------------------------------------------------------------


def smoke_frames(cfg: Smoke, work: Path) -> list[tuple[str, bytes]]:
    """Пробные JPEG-кадры DV20 (synth.py) и expected.csv: [(имя, байты)]."""
    sys.path.insert(0, str(ONBOARD / "tests"))
    try:
        import cv2
        import numpy as np

        from synth import FRAME_H, FRAME_W, build_sheets, camera_frame
    finally:
        sys.path.pop(0)
    # Размеры qr_120mm/c128_1.5mm есть и в shelf.pdf — берём лесенку, как tests/conftest.py.
    sheets = {s.size: s for s in build_sheets(work) if s.pdf.name == "ladder.pdf"}
    missing = [s for s in cfg.sizes if s not in sheets]
    if missing:
        raise DeployError(f"smoke.sizes: нет таких листов {missing}; есть {sorted(sheets)}")

    def jpeg(bgr: np.ndarray) -> bytes:
        ok, buf = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 90])
        if not ok:
            raise DeployError("cv2.imencode не сжал пробный кадр")
        return buf.tobytes()

    files = [("000_empty.jpg", jpeg(np.full((FRAME_H, FRAME_W, 3), 128, np.uint8)))]
    expected = io.StringIO()
    w = csv.writer(expected, lineterminator="\n")
    w.writerow(["value", "symbology"])
    for i, size in enumerate(cfg.sizes, start=1):
        code = sheets[size]
        data = jpeg(camera_frame(code, distance_m=cfg.distance_m, roll_deg=cfg.roll_deg, motion_px=2))
        files += [(f"{i:03d}_{size}_{k}.jpg", data) for k in range(cfg.repeats)]
        w.writerow([code.value, code.symbology])
    files.append(("expected.csv", expected.getvalue().encode("utf-8")))
    return files


def _add(tar: tarfile.TarFile, name: str, data: bytes, mode: int = 0o644) -> None:
    info = tarfile.TarInfo(f"{BUNDLE_TOP}/{name}")
    info.size = len(data)
    info.mode = mode
    info.mtime = int(datetime.now(timezone.utc).timestamp())
    tar.addfile(info, io.BytesIO(data))


def pack(cfg: DeployConfig, out_dir: Path, *, allow_dirty: bool = False, repo: Path | None = None) -> Path:
    repo = repo or repo_root(ONBOARD)
    dirty = dirty_paths(repo)
    if dirty and not allow_dirty:
        raise DeployError(
            "в real/onboard есть незакоммиченное — на борт едет только коммит:\n  " + "\n  ".join(dirty)
        )
    sha = _git(repo, "rev-parse", "--short=12", "HEAD").decode().strip()
    files = {f"onboard/{rel}": blob(repo, rel) for rel in onboard_files(repo)}
    crlf = [name for name, data in files.items() if b"\r\n" in data]
    if crlf:
        raise DeployError(f"CRLF в git-блобах (bash/systemd на борту сломаются): {crlf}")
    lock = files[f"onboard/{LOCK}"]
    check_lock(files[f"onboard/{REQUIREMENTS}"].decode(), lock.decode(), cfg.wheels.pip_version)
    with tempfile.TemporaryDirectory(prefix="deploy_") as tmp:
        work = Path(tmp)
        (work / "wheels.lock").write_bytes(lock)
        (work / "wheels").mkdir()
        for whl in download_wheels(cfg.wheels, work / "wheels.lock", work / "wheels"):
            files[f"wheels/{whl.name}"] = whl.read_bytes()
        (work / "sheets").mkdir()
        for name, data in smoke_frames(cfg.smoke, work / "sheets"):
            files[f"smoke/{name}"] = data
    stamp = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
    files["BUNDLE.txt"] = (
        f"rev {sha}\npacked_utc {stamp}\ndirty {'yes' if dirty else 'no'}\n"
        f"python {cfg.wheels.python_version}\n"
    ).encode()
    sums = "".join(f"{hashlib.sha256(d).hexdigest()}  {n}\n" for n, d in sorted(files.items()))
    out_dir.mkdir(parents=True, exist_ok=True)
    out = out_dir / f"onboard_{sha}_{stamp}.tar"
    with tarfile.open(out, "w", format=tarfile.PAX_FORMAT) as tar:
        for name, data in sorted(files.items()):
            _add(tar, name, data, 0o755 if name.endswith(".sh") else 0o644)
        _add(tar, "SHA256SUMS", sums.encode())
    return out


# --- ssh -----------------------------------------------------------------------------------


def ssh_base(b: Board) -> list[str]:
    cmd = ["ssh", "-o", f"ConnectTimeout={b.connect_timeout_s}"]
    if b.bind_address:
        cmd += ["-b", b.bind_address]
    return [*cmd, f"{b.user}@{b.host}"]


def scp_cmd(b: Board, local: Path, remote_path: str) -> list[str]:
    cmd = ["scp", "-o", f"ConnectTimeout={b.connect_timeout_s}"]
    if b.bind_address:
        cmd += ["-o", f"BindAddress={b.bind_address}"]
    return [*cmd, str(local), f"{b.user}@{b.host}:{remote_path}"]


def unpack_and_install_cmd(remote: Remote) -> str:
    """Удалённая команда push: распаковать только bundle/…, затем install_onboard.sh."""
    q = shlex.quote
    return (
        f"set -e; cd {q(remote.root)}; "
        # Пакет — только файлы под bundle/: ни абсолютных путей, ни «..», ни ссылок.
        f"bad=$(tar -tvf incoming.tar | awk '$1 !~ /^[-d]/ || $NF !~ /^{BUNDLE_TOP}\\// "
        f"|| $NF ~ /(^|\\/)\\.\\.(\\/|$)/'); "
        f'if [ -n "$bad" ]; then echo "пакет с чужими путями:"; echo "$bad"; exit 3; fi; '
        f"rm -rf {BUNDLE_TOP}; tar --no-same-owner -xf incoming.tar; rm -f incoming.tar; "
        f"bash {BUNDLE_TOP}/onboard/{INSTALL_SCRIPT} {q(remote.root)} {q(remote.log_dir)}"
    )


def _run(cmd: list[str], stdin: bytes | None = None) -> int:
    print("→", " ".join(shlex.quote(c) for c in cmd), flush=True)
    try:
        return subprocess.run(cmd, input=stdin, check=False).returncode
    except FileNotFoundError as e:
        raise DeployError(f"нет программы {cmd[0]} (OpenSSH-клиент Windows)") from e


def check(cfg: DeployConfig) -> int:
    # Скрипт уходит в stdin bash; из рабочей копии Windows он может прийти с CRLF.
    script = PROBE_SCRIPT.read_bytes().replace(b"\r\n", b"\n")
    remote = f"bash -s -- {shlex.quote(cfg.remote.root)} {shlex.quote(cfg.remote.log_dir)}"
    return _run([*ssh_base(cfg.board), remote], stdin=script)


def push(cfg: DeployConfig, bundle: Path) -> int:
    if not bundle.is_file() or bundle.suffix != ".tar":
        raise DeployError(f"нет пакета {bundle} (соберите: deploy.py pack)")
    code = _run([*ssh_base(cfg.board), f"mkdir -p {shlex.quote(cfg.remote.root)}"])
    if code == 0:
        code = _run(scp_cmd(cfg.board, bundle, f"{cfg.remote.root}/incoming.tar"))
    if code == 0:
        code = _run([*ssh_base(cfg.board), unpack_and_install_cmd(cfg.remote)])
    return code


# --- CLI -----------------------------------------------------------------------------------


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--config", type=Path, default=HERE / "deploy.yaml")
    ap.add_argument("--bind", help="вместо board.bind_address ('' — без привязки)")
    ap.add_argument("--host", help="вместо board.host")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("lock", help=f"переписать {LOCK} по {REQUIREMENTS}")
    p = sub.add_parser("pack", help="собрать пакет из HEAD")
    p.add_argument("--out", type=Path, default=HERE / "out")
    p.add_argument("--allow-dirty", action="store_true", help="собрать HEAD, даже если рядом правки")
    p.add_argument(
        "--test-platforms",
        action="store_true",
        help="колёса wheels.test_platforms — проверка установки в WSL x86_64, не для борта",
    )
    sub.add_parser("check", help="осмотреть борт (только чтение)")
    u = sub.add_parser("push", help="залить пакет и установить")
    u.add_argument("bundle", type=Path)
    return ap.parse_args(argv)


def with_overrides(cfg: DeployConfig, args: argparse.Namespace) -> DeployConfig:
    board = replace(
        cfg.board,
        host=args.host or cfg.board.host,
        bind_address=cfg.board.bind_address if args.bind is None else args.bind,
    )
    wheels = cfg.wheels
    if getattr(args, "test_platforms", False):
        if not wheels.test_platforms:
            raise DeployError("deploy.yaml: wheels.test_platforms пуст")
        wheels = replace(wheels, platforms=wheels.test_platforms)
    return replace(cfg, board=board, wheels=wheels)


def main(argv: list[str] | None = None) -> int:
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8")  # кириллица в консоли Windows
    args = parse_args(argv)
    try:
        cfg = with_overrides(load_config(args.config), args)
        if args.cmd == "lock":
            (HERE / "wheels.lock").write_text(
                make_lock(cfg.wheels, ONBOARD / REQUIREMENTS), encoding="utf-8", newline="\n"
            )
            print(f"записан {HERE / 'wheels.lock'}")
            return 0
        if args.cmd == "pack":
            out = pack(cfg, args.out, allow_dirty=args.allow_dirty)
            print(f"пакет: {out} ({out.stat().st_size / 1e6:.1f} МБ)")
            return 0
        if args.cmd == "check":
            return check(cfg)
        return push(cfg, args.bundle)
    except DeployError as e:
        print(f"deploy: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
