"""Сквозной прогон barcode_reader.main: картинки/видео → CSV, кадры, perf, meta."""

from __future__ import annotations

import csv
import json
from pathlib import Path

import cv2
import numpy as np
import pytest
import zxingcpp

from barcode_reader import main
from synth import FRAME_H, FRAME_W, SheetCode, camera_frame

# Всё, что синтетика на 1.0 м у камеры вверх ногами читает уверенно (1 мм — вопрос стенда Э0.4).
SIZES = ("qr_80mm", "qr_120mm", "qr_150mm", "c128_1.5mm", "c128_2.5mm")


def save(path: Path, bgr: np.ndarray) -> None:
    ok, buf = cv2.imencode(path.suffix, bgr)
    assert ok
    buf.tofile(str(path))  # кириллица в пути на Windows


def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def one(pattern: str, where: Path) -> Path:
    (found,) = sorted(where.glob(pattern))
    return found


def test_images_end_to_end(tmp_path: Path, sheets: dict[str, SheetCode]) -> None:
    frames = tmp_path / "кадры"  # кириллица: так выглядят пути на ноутбуке пользователя
    frames.mkdir()
    save(frames / "000_empty.jpg", np.full((FRAME_H, FRAME_W, 3), 128, np.uint8))
    for i, size in enumerate(SIZES, start=1):
        bgr = camera_frame(sheets[size], distance_m=1.0, roll_deg=180, motion_px=2)
        save(frames / f"{i:03d}_{size}.jpg", bgr)
        save(frames / f"{i:03d}_{size}_again.jpg", bgr)  # повтор — новой строки не будет
    logs = tmp_path / "логи"

    code = main(["--source", "images", "--input", str(frames), "--log-dir", str(logs)])

    assert code == 0
    got = read_csv(one("scan_*[0-9].csv", logs))
    want = {(sheets[s].value, sheets[s].symbology) for s in SIZES}
    assert {(r["value"], r["symbology"]) for r in got} == want
    first = [r for r in got if r["reads"] == "1"]
    final = [r for r in got if r["reads"] == "2"]
    # Повтор в пределах 2 с строки не дал; при закрытии — итоговая строка с reads=2.
    assert len(first) == len(final) == len(want) == len(got) / 2
    assert all(r["frame"] == "" for r in final)
    assert all(r["valid"] == "1" and r["alt_rel_m"] == "" for r in got)
    frames_dir = one("scan_*_frames", logs)
    assert sorted(p.name for p in frames_dir.iterdir()) == sorted(r["frame"] for r in first)
    for r in first:
        img = cv2.imdecode(np.fromfile(str(frames_dir / r["frame"]), np.uint8), cv2.IMREAD_COLOR)
        assert img is not None and img.shape[:2] == (FRAME_H, FRAME_W)
        if r["symbology"] == "QR":  # кадр-доказательство перевёрнут: QR в нём стоит ровно
            assert abs(float(r["orientation_deg"]) - 180) < 3
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            (qr,) = zxingcpp.read_barcodes(gray, formats=zxingcpp.BarcodeFormat.QRCode)
            tl, tr = qr.position.top_left, qr.position.top_right
            assert abs(tr.y - tl.y) < 0.05 * (tr.x - tl.x), (tl, tr)

    perf = read_csv(one("scan_*_perf.csv", logs))
    assert perf and float(perf[-1]["decode_fps"]) > 0
    meta = json.loads(one("scan_*_meta.json", logs).read_text(encoding="utf-8"))
    assert meta["stop_reason"] == "end_of_input"
    assert meta["frames_decoded"] == 1 + 2 * len(SIZES)
    assert meta["evidence_written"] == len(want) and meta["evidence_dropped"] == 0
    assert meta["codes"] == {f"{v}/{s}": 2 for v, s in want}
    assert meta["config"]["rotate"]["deg"] == 180
    assert "читалка упала" not in one("scan_*.log", logs).read_text(encoding="utf-8")


def test_video_end_to_end(tmp_path: Path, sheets: dict[str, SheetCode]) -> None:
    video = tmp_path / "pass.avi"
    writer = cv2.VideoWriter(str(video), cv2.VideoWriter_fourcc(*"MJPG"), 10, (FRAME_W, FRAME_H))
    assert writer.isOpened()
    blank = np.full((FRAME_H, FRAME_W, 3), 128, np.uint8)
    qr, c128 = sheets["qr_120mm"], sheets["c128_2.5mm"]
    for bgr in [blank] * 3 + [camera_frame(qr, distance_m=1.0, roll_deg=180)] * 3 + [
        camera_frame(c128, distance_m=1.0, roll_deg=180)
    ] * 3:
        writer.write(bgr)
    writer.release()

    code = main(["--source", "video", "--input", str(video), "--log-dir", str(tmp_path / "logs")])

    assert code == 0
    got = read_csv(one("scan_*[0-9].csv", tmp_path / "logs"))
    assert {(r["value"], r["symbology"]) for r in got} == {(qr.value, "QR"), (c128.value, "Code128")}


def test_rotate_override_from_cli(tmp_path: Path, sheets: dict[str, SheetCode]) -> None:
    """--rotate-deg 0 (веб-камера ноутбука): в meta 0, коды читаются как обычно."""
    frames = tmp_path / "f"
    frames.mkdir()
    save(frames / "a.jpg", camera_frame(sheets["c128_2.5mm"], distance_m=1.0, roll_deg=0))
    logs = tmp_path / "l"
    code = main(["--source", "images", "--input", str(frames), "--log-dir", str(logs), "--rotate-deg", "0"])
    assert code == 0
    assert len(read_csv(one("scan_*[0-9].csv", logs))) == 1
    meta = json.loads(one("scan_*_meta.json", logs).read_text(encoding="utf-8"))
    assert meta["config"]["rotate"]["deg"] == 0


def test_odd_rotate_deg_rejected(tmp_path: Path) -> None:
    with pytest.raises(SystemExit) as e:
        main(["--source", "images", "--input", str(tmp_path), "--rotate-deg", "136"])
    assert e.value.code == 2


def test_broken_image_is_an_error(tmp_path: Path) -> None:
    frames = tmp_path / "f"
    frames.mkdir()
    (frames / "bad.jpg").write_bytes(b"not a jpeg")
    code = main(["--source", "images", "--input", str(frames), "--log-dir", str(tmp_path / "l")])
    assert code == 1
    meta = json.loads(one("scan_*_meta.json", tmp_path / "l").read_text(encoding="utf-8"))
    assert meta["stop_reason"] == "error"


def test_bad_config_exit_1(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    cfg = tmp_path / "c.yaml"
    cfg.write_text("camera: {}\n", encoding="utf-8")
    assert main(["--config", str(cfg), "--source", "images", "--input", str(tmp_path)]) == 1
    assert "конфиг:" in capsys.readouterr().err
