"""Second pass over recorded frames for QR / ArUco corner coordinates."""

import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import zxingcpp
from record_demo import CAMERAS, run


def load_image(folder, seq, camera):
    path = folder / CAMERAS[camera] / f"{seq:06}.jpg"
    return cv2.imdecode(np.fromfile(path, np.uint8), cv2.IMREAD_COLOR)


def boxes(frame):
    result = {}
    gray = np.maximum.reduce(cv2.split(frame))
    for code in zxingcpp.read_barcodes(gray, formats=zxingcpp.BarcodeFormat.QRCode):
        if code.valid:
            p = code.position
            result[code.text] = [
                (c.x, c.y)
                for c in (p.top_left, p.top_right, p.bottom_right, p.bottom_left)
            ]
    return result


def detect(folder, live=False):
    detector = run.bridge.ArucoDetector()
    with (folder / "corners.jsonl").open("w") as log:
        seq = 0
        while True:
            if not (folder / "cam_external" / f"{seq + 2:06}.jpg").exists():
                if live and not (folder / "report.json").exists():
                    time.sleep(0.5)
                    continue
                if live:
                    time.sleep(5)
                    live = False
                if not (folder / "cam_external" / f"{seq:06}.jpg").exists():
                    break
            det = detector.detect(load_image(folder, seq, 2))
            log.write(
                json.dumps(
                    [boxes(load_image(folder, seq, i)) for i in range(2)]
                    + [det.to_dict() if det.found else None]
                )
                + "\n"
            )
            seq += 1
    print("Corners", seq)


if __name__ == "__main__":
    detect(Path(sys.argv[1]), "--live" in sys.argv)
