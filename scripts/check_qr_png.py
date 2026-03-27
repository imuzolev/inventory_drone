#!/usr/bin/env python3
"""Quick check: OpenCV QR decode on gz_barcodes PNG (WSL path)."""
import sys

import cv2


def main() -> None:
    path = sys.argv[1] if len(sys.argv) > 1 else "/home/imuzolev/gz_barcodes/barcode_L_01_1.png"
    img = cv2.imread(path)
    if img is None:
        print("FAIL: cannot read", path)
        sys.exit(2)
    det = cv2.QRCodeDetector()
    val, pts, _ = det.detectAndDecode(img)
    print("path:", path)
    print("decode:", repr(val[:120] if val else val))
    sys.exit(0 if val else 1)


if __name__ == "__main__":
    main()
