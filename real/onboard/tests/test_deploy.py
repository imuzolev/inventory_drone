"""deploy.py / smoke_check.py: конфиг, ssh с привязкой, пакет из git (LF, без tests/), пробный прогон."""

from __future__ import annotations

import hashlib
import subprocess
import sys
import tarfile
from pathlib import Path

import pytest

DEPLOY = Path(__file__).resolve().parents[1] / "deploy"
sys.path.insert(0, str(DEPLOY))

import deploy  # noqa: E402
import smoke_check  # noqa: E402
from barcode_reader import main as reader_main  # noqa: E402

CFG = deploy.load_config(DEPLOY / "deploy.yaml")
LOCK = b"pyyaml==6.0.3 \\\n    --hash=sha256:aa\npip==26.2.1 \\\n    --hash=sha256:bb\n"


def test_config_from_repo_is_valid() -> None:
    assert CFG.board.user == "orangepi"
    assert CFG.remote.root.startswith("/home/orangepi/")
    assert all(p.endswith("aarch64") for p in CFG.wheels.platforms)
    assert all(p.endswith("x86_64") for p in CFG.wheels.test_platforms)


@pytest.mark.parametrize(
    ("old", "new", "err"),
    [
        ("root: /home/orangepi/barcode", "root: barcode", "внутри"),
        ("root: /home/orangepi/barcode", "root: /home/orangepi/../x", "внутри"),
        ("root: /home/orangepi/barcode", "root: /opt/barcode", "внутри"),
        ("root: /home/orangepi/barcode", "root: /home/orangepi", "внутри"),
        ("root: /home/orangepi/barcode", "root: /home/orangepi/perehvat", "SLING"),
        ("log_dir: /home/orangepi/barcode_logs", "log_dir: /home/orangepi/perehvat/logs", "SLING"),
        ("log_dir: /home/orangepi/barcode_logs", "log_dir: /var/log/barcode", "внутри"),
        ("abi: cp310", "abi: cp311", "не от python"),
        ("user: orangepi", "user: 'orangepi; rm -rf ~'", "board.user"),
        ("connect_timeout_s: 10", "connect_timeout_s: '10'", "не тот тип"),
        ("roll_deg: 180", "roll_deg: 136", "0/90/180/270"),
        ("  repeats: 5", "  repeats: 5\n  extra: 1", "ключи"),
    ],
)
def test_bad_config_rejected(tmp_path: Path, old: str, new: str, err: str) -> None:
    text = (DEPLOY / "deploy.yaml").read_text(encoding="utf-8")
    assert old in text
    (tmp_path / "d.yaml").write_text(text.replace(old, new), encoding="utf-8")
    with pytest.raises(deploy.DeployError, match=err):
        deploy.load_config(tmp_path / "d.yaml")


def test_ssh_and_scp_bind_to_lan_address() -> None:
    b = deploy.Board("10.0.0.5", "orangepi", "10.0.0.2", 7)
    assert deploy.ssh_base(b) == ["ssh", "-o", "ConnectTimeout=7", "-b", "10.0.0.2", "orangepi@10.0.0.5"]
    scp = deploy.scp_cmd(b, Path("p.tar"), "/home/orangepi/barcode/incoming.tar")
    assert "BindAddress=10.0.0.2" in scp
    assert scp[-1] == "orangepi@10.0.0.5:/home/orangepi/barcode/incoming.tar"
    no_bind = deploy.Board("h", "u", "", 7)
    assert "-b" not in deploy.ssh_base(no_bind)
    assert not any("BindAddress" in c for c in deploy.scp_cmd(no_bind, Path("p.tar"), "/x"))


def test_test_platforms_override() -> None:
    args = deploy.parse_args(["--bind", "", "--host", "10.1.1.1", "pack", "--test-platforms"])
    cfg = deploy.with_overrides(CFG, args)
    assert cfg.wheels.platforms == CFG.wheels.test_platforms
    assert cfg.board.bind_address == "" and cfg.board.host == "10.1.1.1"
    assert deploy.with_overrides(CFG, deploy.parse_args(["check"])).board == CFG.board


def test_lock_in_repo_matches_requirements() -> None:
    deploy.check_lock(
        (DEPLOY.parent / "requirements-onboard.txt").read_text(encoding="utf-8"),
        (DEPLOY / "wheels.lock").read_text(encoding="utf-8"),
        CFG.wheels.pip_version,
    )
    lock = (DEPLOY / "wheels.lock").read_text(encoding="utf-8")
    # Четыре колеса со сборкой под платформу × (борт aarch64 + WSL x86_64) + pip (одно на всех).
    assert lock.count("--hash=sha256:") == 4 * 2 + 1


# --- pack во временном git-репо: без сети и без генерации кадров ------------------------------


def git(repo: Path, *args: str) -> None:
    subprocess.run(["git", "-C", str(repo), *args], check=True, capture_output=True)


@pytest.fixture
def repo(tmp_path: Path) -> Path:
    r = tmp_path / "репо"  # кириллица в пути, как у пользователя
    on = r / "real" / "onboard"
    (on / "deploy").mkdir(parents=True)
    (on / "tests").mkdir()
    (on / "barcode_reader.py").write_bytes(b"print('hi')\n")
    (on / "requirements-onboard.txt").write_bytes(b"# borta\nPyYAML==6.0.3  # yaml\n")
    (on / "deploy" / "wheels.lock").write_bytes(LOCK)
    (on / "deploy" / "install_onboard.sh").write_bytes(b"#!/usr/bin/env bash\necho ok\n")
    (on / "tests" / "test_x.py").write_bytes(b"x = 1\n")
    git(r, "init", "-q")
    git(r, "config", "user.email", "t@t")
    git(r, "config", "user.name", "t")
    git(r, "config", "core.autocrlf", "true")  # как на ноутбуке пользователя
    git(r, "add", "-A")
    git(r, "commit", "-q", "-m", "init")
    # Рабочую копию заново из git — теперь с CRLF, как у пользователя.
    (on / "deploy" / "install_onboard.sh").unlink()
    git(r, "checkout", "--", "real/onboard/deploy/install_onboard.sh")
    return r


@pytest.fixture
def offline(monkeypatch: pytest.MonkeyPatch) -> None:
    def fake_wheels(cfg: deploy.Wheels, lock: Path, dest: Path) -> list[Path]:
        assert lock.read_bytes() == LOCK
        for name in ("pip-26.2.1-py3-none-any.whl", "pyyaml-6.0.3-cp310-cp310-linux_aarch64.whl"):
            (dest / name).write_bytes(name.encode())
        return sorted(dest.glob("*.whl"))

    monkeypatch.setattr(deploy, "download_wheels", fake_wheels)
    smoke = [("001.jpg", b"jpg"), ("expected.csv", b"value,symbology\n")]
    monkeypatch.setattr(deploy, "smoke_frames", lambda cfg, work: smoke)


def read_tar(path: Path) -> tuple[dict[str, bytes], dict[str, tarfile.TarInfo]]:
    data: dict[str, bytes] = {}
    info: dict[str, tarfile.TarInfo] = {}
    with tarfile.open(path) as tar:
        for m in tar.getmembers():
            f = tar.extractfile(m)
            assert f is not None
            data[m.name], info[m.name] = f.read(), m
    return data, info


def test_pack_from_git_lf_without_tests(repo: Path, tmp_path: Path, offline: None) -> None:
    out = deploy.pack(CFG, tmp_path / "out", repo=repo)

    files, info = read_tar(out)
    assert set(files) == {
        "bundle/BUNDLE.txt",
        "bundle/SHA256SUMS",
        "bundle/onboard/barcode_reader.py",
        "bundle/onboard/requirements-onboard.txt",
        "bundle/onboard/deploy/install_onboard.sh",
        "bundle/onboard/deploy/wheels.lock",
        "bundle/wheels/pip-26.2.1-py3-none-any.whl",
        "bundle/wheels/pyyaml-6.0.3-cp310-cp310-linux_aarch64.whl",
        "bundle/smoke/001.jpg",
        "bundle/smoke/expected.csv",
    }
    # Рабочая копия при autocrlf=true — CRLF; в пакете — как в git, LF.
    assert b"\r\n" in (repo / "real/onboard/deploy/install_onboard.sh").read_bytes()
    assert files["bundle/onboard/deploy/install_onboard.sh"] == b"#!/usr/bin/env bash\necho ok\n"
    assert info["bundle/onboard/deploy/install_onboard.sh"].mode == 0o755
    assert all(m.isfile() for m in info.values())
    for line in files["bundle/SHA256SUMS"].decode().splitlines():  # формат sha256sum -c
        digest, name = line.split("  ", 1)
        assert hashlib.sha256(files[f"bundle/{name}"]).hexdigest() == digest
    assert b"dirty no\n" in files["bundle/BUNDLE.txt"]
    assert b"python 3.10\n" in files["bundle/BUNDLE.txt"]


def test_pack_refuses_uncommitted(repo: Path, tmp_path: Path, offline: None) -> None:
    (repo / "real/onboard/barcode_reader.py").write_bytes(b"print('edited')\n")
    with pytest.raises(deploy.DeployError, match="незакоммиченное"):
        deploy.pack(CFG, tmp_path / "out", repo=repo)
    files, _ = read_tar(deploy.pack(CFG, tmp_path / "out", repo=repo, allow_dirty=True))
    assert files["bundle/onboard/barcode_reader.py"] == b"print('hi')\n"  # едет коммит, не правка
    assert b"dirty yes\n" in files["bundle/BUNDLE.txt"]


def test_pack_refuses_crlf_blob(repo: Path, tmp_path: Path, offline: None) -> None:
    git(repo, "config", "core.autocrlf", "false")
    (repo / "real/onboard/deploy/install_onboard.sh").write_bytes(b"#!/usr/bin/env bash\r\necho ok\r\n")
    git(repo, "commit", "-q", "-am", "crlf")
    with pytest.raises(deploy.DeployError, match="CRLF"):
        deploy.pack(CFG, tmp_path / "out", repo=repo)


def test_pack_refuses_stale_lock(repo: Path, tmp_path: Path, offline: None) -> None:
    (repo / "real/onboard/requirements-onboard.txt").write_bytes(b"PyYAML==6.0.4\n")
    git(repo, "commit", "-q", "-am", "bump")
    with pytest.raises(deploy.DeployError, match=r"deploy\.py lock"):
        deploy.pack(CFG, tmp_path / "out", repo=repo)


def test_pack_needs_install_script(repo: Path, tmp_path: Path, offline: None) -> None:
    git(repo, "rm", "-q", "real/onboard/deploy/install_onboard.sh")
    git(repo, "commit", "-q", "-m", "rm")
    with pytest.raises(deploy.DeployError, match=r"install_onboard\.sh"):
        deploy.pack(CFG, tmp_path / "out", repo=repo)


# --- пробные кадры пакета реально читаются, smoke_check это видит ---------------------------


def test_smoke_frames_pass_smoke_check(tmp_path: Path) -> None:
    frames = tmp_path / "smoke"
    frames.mkdir()
    (tmp_path / "sheets").mkdir()
    for name, data in deploy.smoke_frames(CFG.smoke, tmp_path / "sheets"):
        (frames / name).write_bytes(data)
    logs = tmp_path / "logs"

    assert reader_main(["--source", "images", "--input", str(frames), "--log-dir", str(logs)]) == 0
    # expected.csv лежит рядом с кадрами, как в пакете: читалка берёт только картинки
    assert smoke_check.check(logs, frames / "expected.csv") == []

    wrong = tmp_path / "wrong.csv"
    wrong.write_text("value,symbology\n999999,QR\n", encoding="utf-8")
    problems = smoke_check.check(logs, wrong)
    assert len(problems) == 1 and "999999" in problems[0]
    assert smoke_check.main([str(logs), str(wrong)]) == 1
    assert smoke_check.main([str(tmp_path / "нет"), str(wrong)]) == 1
    assert smoke_check.main([]) == 2


def test_probe_script_is_read_only() -> None:
    text = (DEPLOY / "probe_onboard.sh").read_text(encoding="utf-8")
    for forbidden in ("systemctl stop", "systemctl start", "systemctl disable", "sudo", "rm ", "pip install"):
        assert forbidden not in text, forbidden
