"""Assemble the map history & highlights, verify every MP4 and its underlying measurements."""

import csv
import json
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from fractions import Fraction
from pathlib import Path

import cv2
import numpy as np
from aisles_scene import BASE, texture_path
from render_demo import (
    BG,
    CAMERAS,
    CASES,
    CYAN,
    FILES,
    FPS,
    WHITE,
    Mapping,
    Replay,
    Writer,
    label,
    run,
    trial_folder,
)


def movie(root, n):
    return root / (FILES[n - 1] + ".mp4")


def open_movie(path):
    cap = cv2.VideoCapture(texture_path(path))
    if not cap.isOpened():
        raise ValueError(path)
    return cap


def frame_at(cap, i):
    cap.set(cv2.CAP_PROP_POS_FRAMES, int(i))
    ok, im = cap.read()
    if not ok:
        raise ValueError(i)
    return im


def banner(frame, title, sub):
    im = frame.copy()
    im[888:] = BG
    im[888:892] = CYAN
    label(im, 56, 912, title, 43, WHITE, True)
    label(im, 58, 991, sub, 29, CYAN)
    return im


def memory(root):
    first = Replay(root / "flight")
    repeat = Replay(root / "pallet")
    data = repeat.report
    origin = np.array(data["estimated_origin"])
    shift = origin - BASE
    if not np.linalg.norm(shift) or not (repeat.folder / "restart.json").exists():
        raise ValueError("Missing displaced restart")
    w = Writer(root, 10)
    cap = open_movie(movie(root, 2))
    try:
        for i in range(first.frames):
            if not cap.grab():
                raise RuntimeError(i)
            if i % 12 == 0 or i == first.frames - 1:
                ok, im = cap.retrieve()
                if not ok:
                    raise RuntimeError(i)
                w.write(
                    banner(
                        im,
                        "01    Первый вылет    /    ×12",
                        "Карта строится с нуля по мере поступления сканов. Голубые точки сохраняют форму склада.",
                    )
                )
        grid = json.loads((root / "flight/map_replay.json").read_text())
        old = banner(
            im,
            "02    Карта сохранена    /    map.npz",
            f"{grid['occupied']} занятых вокселей    •    {grid['free']} свободных    •    шаг 15 см    /    итог первого вылета",
        )
        for _ in range(90):
            w.write(old)
        cap.release()
        cap = open_movie(movie(root, 4))
        m = Mapping(repeat)
        for stamp, title, sub in [
            (
                repeat.ts[0] - 0.01,
                "03    Перезапуск UE    /    загрузка map.npz",
                "Сиреневые точки показывают занятые воксели первого вылета. Ожидаем стартовый скан.",
            ),
            (
                repeat.match_time,
                "04    Повторная локализация на базе",
                f"Бирюзовый скан    •    сдвиг X {shift[0]:+.2f} м, Y {shift[1]:+.2f} м    •    совпадение {data['match']:.2%}    •    порог 60%",
            ),
        ]:
            shot = banner(m.draw(repeat.at(stamp)), title, sub)
            for _ in range(105):
                w.write(shot)
        for i in range(repeat.frames):
            ok, im = cap.read()
            if not ok:
                raise RuntimeError(i)
            t = repeat.begin + i / FPS
            if t < data["injected_time"]:
                desc = "05    Проверка пути по новой съёмке и сохранённой карте"
            elif t < repeat.stop:
                desc = "06    В мире UE появился паллет"
            else:
                desc = (
                    "07    Движение заблокировано    /    новые точки выделены красным"
                )
            cv2.rectangle(im, (0, 78), (1919, 183), BG, -1)
            label(im, 45, 103, desc, 36, WHITE, True)
            w.write(im)
    finally:
        w.close()
        cap.release()


def highlights(root):
    w = Writer(root, 11)
    r = Replay(root / "flight")
    first_scan = next(t[0] for t in r.states if t[1] == "scan") - r.begin
    clips = [
        (1, 0, 4),
        (3, first_scan + 1, 7),
        (2, first_scan + 7, 5),
        (3, r.duration * 0.62, 6),
        (10, 19, 10),
        *[(i, -6, 6) for i in range(4, 10)],
        (1, -9, 9),
    ]
    total = 0
    if r.industrial:
        clips[3] = (
            3,
            next(t[0] for t in r.states if t[1] == "scan" and t[2] == 2) - r.begin + 2,
            6,
        )
        clips[4] = (10, r.duration / 12 + 1, 9)
        import industrial
        from demo_frames import load_image

        def still(path, title, caption, seconds):
            im = cv2.imdecode(np.fromfile(path, np.uint8), 1)
            im = cv2.resize(im, (1920, 1080), interpolation=cv2.INTER_CUBIC)
            label(im, 42, 38, title, 42, WHITE, True, True)
            label(im, 42, 97, caption, 28, CYAN, True, True)
            for _ in range(seconds * FPS):
                w.write(im)
            return seconds * FPS

        total += still(
            root / "control/survey.jpg",
            "Склад    /    A   •   B   •   C",
            f"{r.rows} прохода    •    {r.total} паллетомест    •    {2 * r.total} QR-кода",
            4,
        )
        total += still(
            root / "ruler/scale.jpg",
            "Масштаб аппарата",
            "Ширина с защитой 32,4 см    /    поддон 105 × 100 см",
            3,
        )
        measurements = json.loads((r.folder / "measurements.json").read_text())

        def centre(m):
            points = np.array(list(m["corners"].values()))
            return abs(points[:, :, 0].mean() - 640)

        m = min(measurements, key=centre)
        # Find a centred photograph of that same pair, not necessarily its first reading.
        from demo_frames import boxes

        candidates = []
        for seq in range(m["seq"], min(len(r.ft), m["seq"] + 26)):
            cam = CAMERAS.index(m["camera"])
            frame = load_image(r.folder, seq, cam)
            found = boxes(frame)
            if (m["cell"], m["box"]) in industrial.associate(found):
                coords = {k: found[k] for k in (m["cell"], m["box"])}
                candidates.append((centre({"corners": coords}), seq, frame))
        if candidates:
            _, seq, frame = min(candidates)
            cv2.imencode(".png", frame)[1].tofile(root / "labels.png")
        else:
            (root / "labels.png").write_bytes((r.folder / m["image"]).read_bytes())
        total += still(
            root / "labels.png",
            "Маркировка груза",
            f"На балке    {m['cell']}      /      на коробке    {m['box']}",
            4,
        )
    try:
        for n, start, duration in clips:
            cap = open_movie(movie(root, n))
            length = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
            begin = max(0, round(start * FPS) + (length if start < 0 else 0))
            cap.set(cv2.CAP_PROP_POS_FRAMES, begin)
            for _ in range(min(duration * FPS, length - begin)):
                ok, im = cap.read()
                if not ok:
                    raise RuntimeError(n)
                w.write(im)
                total += 1
            cap.release()
    finally:
        w.close()
    if not 60 <= total / FPS <= 90:
        raise ValueError("Unexpected presentation duration")
    return total


def packet_timing(packets, expected_frames):
    # B-frames can reorder PTS in decode order. DTS must increase in file order.
    pts = np.sort([p["pts"] for p in packets])
    dts = np.array([p["dts"] for p in packets])
    if (
        len(pts) != expected_frames
        or np.any(np.diff(pts) <= 0)
        or np.any(np.diff(dts) <= 0)
    ):
        raise ValueError("Invalid packet count or timestamps")
    return pts, {
        "packets": len(pts),
        "min_pts_step_ticks": int(np.diff(pts).min()),
        "min_dts_step_ticks": int(np.diff(dts).min()),
    }


def check_video(path, expected, measured=None):
    probe = json.loads(
        subprocess.check_output(
            [
                "ffprobe",
                "-v",
                "error",
                "-select_streams",
                "v:0",
                "-show_entries",
                "stream=codec_name,width,height,avg_frame_rate,duration,nb_frames,time_base:packet=pts,dts",
                "-of",
                "json",
                str(path),
            ]
        )
    )
    info = probe["streams"][0]
    total = expected["frames"]
    pts, timing = packet_timing(probe["packets"], total)
    info.update(timing)
    tick = float(Fraction(info["time_base"]))
    if measured is None:
        measured = np.arange(total) / FPS
    error_ms = float(np.max(np.abs(pts * tick - measured)) * 1000)
    if error_ms > (10 if path.name.startswith("cam_") else tick * 500):
        raise ValueError((path, error_ms))
    info["max_pts_error_ms"] = error_ms
    if info["codec_name"] != "h264" or int(info["nb_frames"]) != expected["frames"]:
        raise ValueError((path, info, expected))
    if abs(float(info["duration"]) - expected["seconds"]) > 0.12:
        raise ValueError((path, info, expected))
    if not path.name.startswith("cam_") and (
        info["width"],
        info["height"],
        info["avg_frame_rate"],
    ) != (1920, 1080, "30/1"):
        raise ValueError(info)
    progress = subprocess.check_output(
        [
            "ffmpeg",
            "-v",
            "warning",
            "-xerror",
            "-threads",
            "3",
            "-i",
            str(path),
            "-map",
            "0:v:0",
            "-fps_mode",
            "passthrough",
            "-enc_time_base",
            "demux",
            "-progress",
            "pipe:1",
            "-f",
            "null",
            "-",
        ],
        text=True,
    )
    fields = dict(line.split("=", 1) for line in progress.splitlines() if "=" in line)
    if fields["progress"] != "end" or int(fields["frame"]) != total:
        raise ValueError((path, fields))
    info["decoded_frames"] = int(fields["frame"])
    cap = open_movie(path)
    tiles = []
    previous = -1
    for j, k in enumerate([min(7, total // 10), total // 2, total - 3]):
        if path.name.startswith("cam_"):
            # A seek based on average FPS can select the wrong frame for VFR.
            for _ in range(k - previous):
                if not cap.grab():
                    raise ValueError((path, k))
            previous = k
            ok, im = cap.retrieve()
            if not ok:
                raise ValueError((path, k))
        else:
            im = frame_at(cap, k)
        if im.std() < 2:
            raise ValueError((path, k, "blank"))
        cv2.imencode(".jpg", im, [cv2.IMWRITE_JPEG_QUALITY, 94])[1].tofile(
            path.parent / "checks" / f"{path.stem}_{j}.jpg"
        )
        tiles.append(cv2.resize(im, (480, 270), interpolation=cv2.INTER_AREA))
    cap.release()
    info.update(expected=expected, decoded=True)
    print(path.name, info["duration"], flush=True)
    return info, np.hstack(tiles)


def measurement_audit(r):
    """Check clock, camera handoff, decoded neighbours and actual module pitch."""
    from demo_frames import boxes
    from industrial import associate

    data = json.loads((r.folder / "measurements.json").read_text())
    events = json.loads((r.folder / "reads.json").read_text())
    reads = {seq: (set(codes), set(ok)) for seq, _, codes, ok in events if codes}
    for seq, t, _, _ in events:
        if abs(t - r.times[seq, 0]) > 1e-6:
            raise ValueError(f"{r.folder.name} invalid frame time {seq}")
    moving = []
    errors = []
    for m in data:
        cell, box = m["cell"], m["box"]
        seq = m["seq"]
        codes, ok = reads[seq]
        cam = CAMERAS.index(m["camera"])
        side = ("LR" if int(cell[-1]) % 2 else "RL")[cam]
        if (
            side != cell[2]
            or not {cell, box} <= codes
            or (cell in ok) != (box == m["expected"])
        ):
            raise ValueError(m)
        im = cv2.imdecode(np.fromfile(r.folder / m["image"], np.uint8), 1)
        detected = boxes(im)
        if (cell, box) not in associate(detected):
            raise ValueError(m)
        for key in (cell, box):
            points = np.array(detected[key])
            if not np.array_equal(points, m["corners"][key]):
                raise ValueError(key)
            if m["speed"] > 0.3:
                moving.extend(
                    np.linalg.norm(points - np.roll(points, 1, axis=0), axis=1) / 21
                )
        errors.append(abs(m["time"] - r.times[seq, cam]) * 1000)
    if len(data) != r.total or r.qr[-1][1:] != (r.total * 2, r.report["pairs"]):
        raise ValueError("Counter mismatch")
    if r.report.get("control_swap"):
        expected = {("C1L21", "B1L31"), ("C1L31", "B1L21")}
        if {
            (m["cell"], m["box"]) for m in data if m["box"] != m["expected"]
        } != expected:
            raise ValueError("Unverified swap")
    return {
        "photos": len(data),
        "max_clock_offset_ms": max(errors),
        "moving_codes": len(moving) // 4,
        "pixels_per_module_min_median_max": np.percentile(
            moving, [0, 50, 100]
        ).tolist(),
    }


def chase_clearance(r):
    """Minimum boom tip clearance to the generated rack envelope at each state."""
    import industrial as wh
    from aisles_scene import FLOOR

    camera = json.loads((r.folder / "cameras.json").read_text())["Vehicles"]["Survey"][
        "Cameras"
    ]["cam_external"]
    offset = np.array([camera[k] for k in "XYZ"])
    rot = np.asarray([s[10:14] for s in r.states])
    cross = np.cross(rot[:, :3], offset)
    tip = r.path + offset + 2 * (np.cross(rot[:, :3], cross) + rot[:, 3:] * cross)
    gaps = []
    for _, _, sign, front in wh.faces():
        centre = np.array([wh.CENTER, front + sign * wh.DEPTH / 2, FLOOR - 5.85 / 2])
        half = np.array([3 * wh.BAY + 0.08, wh.DEPTH / 2 + 0.04, 5.85 / 2])
        gaps.append(np.linalg.norm(np.maximum(abs(tip - centre) - half, 0), axis=1))
    return {
        "min_rack_envelope_m": float(np.min(gaps)),
        "min_floor_m": float(FLOOR - tip[:, 2].max()),
    }


def verify_evidence(r):
    cache = {}
    with (r.folder / "inventory.csv").open() as f:
        rows = list(csv.DictReader(f))
    for row in rows:
        for key in ("cell", "box"):
            file = row[key + "_frame"]
            if file not in cache:
                img = cv2.imdecode(
                    np.fromfile(r.folder / file, np.uint8), cv2.IMREAD_COLOR
                )
                cache[file] = run.decode(img)
            if row[key] not in cache[file]:
                raise ValueError(row)
    if r.industrial:
        evidence = json.loads((r.folder / "measurements.json").read_text())
        index = {m["cell"]: m for m in evidence}
        for row in rows:
            m = index[row["cell"]]
            if (
                row["status"] != "OK"
                or m["box"] != row["box"]
                or m["expected"] != row["box"]
                or row["cell_frame"] != m["image"]
                or row["box_frame"] != m["image"]
            ):
                raise ValueError(row)
    if (
        len(rows) != r.total
        or len({i[k] for i in rows for k in ("cell", "box")}) != 2 * r.total
    ):
        raise ValueError("Incomplete inventory")
    if (
        len({tuple(pair) for pair in r.report["completed"]}) != r.rows * 4
        or r.report["contacts"]
        or not r.report["aruco"]
    ):
        raise ValueError(r.report)
    return len(cache)


def sync_check(replay):
    output = replay.begin + np.arange(replay.frames) / FPS
    batches = [replay.at(t).seq for t in output]
    return {
        "source_pts_max_error_ms": {},
        "max_nearest_batch_ms": float(
            np.max(np.abs(output - replay.ft[batches])) * 1000
        ),
        "reused_frames": int(np.count_nonzero(np.diff(batches) == 0)),
        "accepted_scans": len(replay.scans),
        "map_updates": sum("integrated" in scan for scan in replay.scans),
        "p99_batch_skew_ms": float(
            np.percentile(np.ptp(replay.times, axis=1) * 1000, 99)
        ),
    }


def verify(root):
    (root / "checks").mkdir(exist_ok=True)
    r = Replay(root / "flight")
    source_frames = verify_evidence(r)
    result = {
        "evidence_images": source_frames,
        "timing": r.stats,
        "sync": sync_check(r),
        "map": json.loads((root / "flight/map_replay.json").read_text()),
        "videos": {},
    }
    if r.industrial:
        result["measurements"] = measurement_audit(r)
        result["swap"] = measurement_audit(Replay(root / "control"))
        result["external"] = chase_clearance(r)
    trials = [Replay(trial_folder(root, case)) for case in CASES]
    for case, trial in zip(CASES, trials):
        if trial.case != case or not trial.report["passed"] or trial.report["contacts"]:
            raise ValueError(trial.folder)
    result["case_sources"] = {trial.case: trial.folder.name for trial in trials}
    result["cases"] = {trial.case: trial.report for trial in trials}
    result["case_timing"] = {
        trial.case: {**trial.stats, **sync_check(trial)} for trial in trials
    }
    expected = (
        [r.frames] * 3
        + [trial.frames for trial in trials]
        + [
            (r.frames + 11) // 12
            + int((r.frames - 1) % 12 != 0)
            + 300
            + trials[0].frames,
            int((root / "highlights.frames").read_text()),
        ]
    )
    checks = [
        (movie(root, i + 1), {"frames": n, "seconds": n / FPS})
        for i, n in enumerate(expected)
    ]
    for i, camera in enumerate(CAMERAS):
        checks.append(
            (
                root / (camera + ".mp4"),
                {"frames": len(r.times), "seconds": r.times[-1, i] - r.times[0, i]},
                r.times[:, i] - r.times[0, i],
            )
        )
    with ThreadPoolExecutor(4) as pool:
        futures = [pool.submit(check_video, *job) for job in checks]
        sheet = []
        for (path, *_), future in zip(checks, futures):
            info, row = future.result()
            if path.stem in CAMERAS:
                result["sync"]["source_pts_max_error_ms"][path.stem] = info[
                    "max_pts_error_ms"
                ]
            sheet.append(row)
            result["videos"][path.name] = info
            if len(sheet) == 3:
                cv2.imencode(".jpg", np.vstack(sheet))[1].tofile(
                    root / "checks" / f"sheet{len(result['videos']) // 3}.jpg"
                )
                sheet = []
    (root / "video_validation.json").write_text(json.dumps(result, indent=2))


if __name__ == "__main__":
    root = Path(sys.argv[1]).resolve()
    cv2.setNumThreads(1)
    if "--verify" not in sys.argv:
        memory(root)
        (root / "highlights.frames").write_text(str(highlights(root)))
    verify(root)
