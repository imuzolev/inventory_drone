"""install_onboard.sh по-настоящему: pack → распаковка командой push → установка в чужой $HOME.

Только Linux (WSL Ubuntu 22.04 = Python 3.10, как на борту) и только с BARCODE_IT=1: качает
колёса wheels.test_platforms (x86_64) по хешам wheels.lock — нужна сеть, ~1 мин:
  BARCODE_IT=1 ~/.venv_barcode310/bin/python -m pytest tests/test_install_onboard.py -q
Ловит то, что юнит-тесты deploy.py не видят: bash-ошибки установщика, venv без ensurepip,
перенос venv, откат, проверки пакета и папки SLING.
"""

from __future__ import annotations

import io
import os
import shutil
import subprocess
import sys
import tarfile
from dataclasses import replace
from pathlib import Path

import pytest

DEPLOY = Path(__file__).resolve().parents[1] / "deploy"
sys.path.insert(0, str(DEPLOY))

import deploy  # noqa: E402

pytestmark = pytest.mark.skipif(
    not sys.platform.startswith("linux") or os.environ.get("BARCODE_IT") != "1",
    reason="только Linux и BARCODE_IT=1 (качает колёса)",
)


def sh(cmd: str, home: Path, cwd: Path | None = None) -> subprocess.CompletedProcess[str]:
    env = {**os.environ, "HOME": str(home)}
    return subprocess.run(["bash", "-c", cmd], cwd=cwd, env=env, capture_output=True, text=True, check=False)


@pytest.fixture(scope="module")
def bundle(tmp_path_factory: pytest.TempPathFactory) -> Path:
    """Пакет из рабочей копии real/onboard (на /mnt/c она с CRLF — autocrlf=input даст LF в git)."""
    tmp = tmp_path_factory.mktemp("it")
    repo = tmp / "repo"
    shutil.copytree(
        DEPLOY.parent,
        repo / "real" / "onboard",
        ignore=shutil.ignore_patterns("__pycache__", "out", ".pytest_cache", ".ruff_cache"),
    )
    for args in (
        ["init", "-q"],
        ["config", "core.autocrlf", "input"],
        ["add", "-A"],
        ["-c", "user.name=t", "-c", "user.email=t@t", "commit", "-q", "-m", "it"],
    ):
        subprocess.run(["git", "-C", str(repo), *args], check=True, capture_output=True)
    cfg = deploy.load_config(DEPLOY / "deploy.yaml")
    cfg = replace(cfg, wheels=replace(cfg.wheels, platforms=cfg.wheels.test_platforms))
    return deploy.pack(cfg, tmp / "out", repo=repo)


def push_locally(tar: Path, home: Path) -> subprocess.CompletedProcess[str]:
    remote = deploy.Remote(str(home / "barcode"), str(home / "barcode_logs"))
    Path(remote.root).mkdir(parents=True, exist_ok=True)
    shutil.copy(tar, Path(remote.root) / "incoming.tar")
    return sh(deploy.unpack_and_install_cmd(remote), home)


def test_install_upgrade_and_guards(bundle: Path, tmp_path: Path) -> None:
    home = tmp_path / "home"
    root = home / "barcode"

    first = push_locally(bundle, home)
    assert first.returncode == 0, first.stdout + first.stderr
    assert "[smoke] кодов 2/2" in first.stdout
    assert (root / "onboard" / "barcode_reader.py").is_file()
    assert not (root / "incoming.tar").exists() and not (root / ".venv.new").exists()
    assert (home / "barcode_logs").is_dir()
    imp = sh(f"{root}/.venv/bin/python -c 'import cv2, zxingcpp, yaml'", home)
    assert imp.returncode == 0, imp.stderr  # venv жив после переноса из .venv.new

    second = push_locally(bundle, home)
    assert second.returncode == 0, second.stdout + second.stderr
    assert (root / "onboard.prev").is_dir() and (root / ".venv.prev").is_dir()

    # Битый пакет: установка останавливается до подмены, рабочая пара не тронута.
    (root / "bundle" / "onboard" / "decode.py").write_text("x = 1\n", encoding="utf-8")
    broken = sh(f"bash {root}/bundle/onboard/deploy/install_onboard.sh {root} {home}/barcode_logs", home)
    assert broken.returncode == 1 and "SHA256SUMS" in broken.stderr
    assert (root / "onboard" / "decode.py").read_text(encoding="utf-8") != "x = 1\n"

    # Папка SLING и путь вне $HOME — отказ до любых действий.
    for target in (home / "perehvat", Path("/tmp/barcode_it_outside")):
        bad = sh(f"bash {root}/bundle/onboard/deploy/install_onboard.sh {target} {home}/l", home)
        assert bad.returncode == 1, bad.stdout + bad.stderr
        assert not target.exists()


def test_push_rejects_foreign_paths_in_tar(tmp_path: Path) -> None:
    home = tmp_path / "home"
    evil = tmp_path / "evil.tar"
    with tarfile.open(evil, "w") as tar:
        for name in ("bundle/x", "../escape", "bundle/../../escape2"):
            info = tarfile.TarInfo(name)
            info.size = 1
            tar.addfile(info, io.BytesIO(b"x"))
    res = push_locally(evil, home)
    assert res.returncode == 3, res.stdout + res.stderr
    assert "чужими путями" in res.stdout
    assert not (home / "barcode" / "bundle").exists()
    assert not (home / "escape").exists() and not (tmp_path / "escape2").exists()
