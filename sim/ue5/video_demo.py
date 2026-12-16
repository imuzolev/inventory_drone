"""Run in the existing warehouse-obstacles worktree with Windows Python."""

import argparse
import json
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path

from render_demo import CASES, FILES

HERE = Path(__file__).resolve().parent


def execute(root, script, name, *args):
    with (root / f"{name}.txt").open("w") as log:
        subprocess.run(
            [sys.executable, "-u", str(HERE / script), *map(str, args)],
            stdout=log,
            stderr=subprocess.STDOUT,
            check=True,
        )


def capture(root, name, industrial=False):
    extra = []
    if name != "flight":
        extra = ["--case", name, "--map", root / "map.npz", "--speed", 0.54]
        if name == "pallet":
            extra += ["--shifted"]
    if industrial:
        if name == "flight":
            extra = ["--speed", 0.29]
        elif name == "ruler":
            extra = ["--scale-test", "--speed", 0.65]
        elif name == "control":
            extra = ["--swap", "--speed", 0.59]
        extra += ["--rows", 2]
    if not (root / name).exists():
        execute(root, "record_demo.py", name, root / name, *extra)
    if name == "ruler":
        return
    report = json.loads((root / name / "report.json").read_text())
    if not report["passed"]:
        raise RuntimeError(f"Flight failed: {root / name}")
    if name == "flight":
        for artifact in ("map.npz", "inventory.csv", "track.csv", "report.json"):
            shutil.copyfile(root / name / artifact, root / artifact)
    print(name, report["result"], report.get("qr"), flush=True)


def render(root, index):
    if (not index or (root / (FILES[index - 1] + ".mp4")).exists()) and (
        root / f"render{index}.ok"
    ).exists():
        return
    execute(root, "render_demo.py", f"render{index}", root, index)
    (root / f"render{index}.ok").touch()


def produce(root, industrial=False):
    if industrial:
        capture(root, "ruler", True)
        capture(root, "control", True)
    capture(root, "flight", industrial)
    with ThreadPoolExecutor(max_workers=3) as pool:
        videos = [pool.submit(render, root, i) for i in [2, 1, 0]]
        for name in ("pallet", "beam", "sensor", "position", "ambiguous", "transfer"):
            capture(root, name, industrial)
            videos.append(pool.submit(render, root, 4 + list(CASES).index(name)))
            if len(videos) == 4:

                def combined():
                    videos[0].result()
                    videos[1].result()
                    render(root, 3)

                videos.append(pool.submit(combined))
        for video in videos:
            video.result()
    execute(root, "demo_review.py", "validation", root)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--resume", type=Path)
    parser.add_argument("--industrial", action="store_true")
    args = parser.parse_args()
    out = args.resume or HERE.parent / "out" / datetime.now().strftime(
        "ue5_video_demo_%d-%m-%Y_%H%M%S"
    )
    out.mkdir(exist_ok=bool(args.resume))
    print(out.resolve(), flush=True)
    produce(out.resolve(), args.industrial or (out / "control").exists())
