#!/usr/bin/env python3
"""Generate ArUco marker PNG for the Gazebo dock model.

Usage:
    python3 scripts/gen_aruco_marker.py [--id 0] [--size-px 600] [--out PATH]

Produces a black/white PNG (DICT_4X4_50, id=0 by default) used as the texture
of ``simulation/models/aruco_dock``. The physical marker is 0.5 m x 0.5 m;
the PNG already contains ~12.5 % white border on each side, so the *inner*
(printed) square is 0.375 m — this is the value used in the detector.
"""
from __future__ import annotations

import argparse
import os
import sys

try:
    import cv2
    import numpy as np
except ImportError:
    print("ERROR: requires opencv-contrib-python and numpy.", file=sys.stderr)
    print("  pip install opencv-contrib-python numpy", file=sys.stderr)
    sys.exit(1)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--id", type=int, default=0, help="ArUco id (DICT_4X4_50)")
    ap.add_argument("--size-px", type=int, default=600,
                    help="output PNG side (px) including white border")
    ap.add_argument("--border-ratio", type=float, default=0.125,
                    help="white border fraction per side (0.125 -> 12.5%)")
    ap.add_argument("--out", default=None, help="output PNG path")
    args = ap.parse_args()

    if hasattr(cv2.aruco, "getPredefinedDictionary"):
        aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    else:  # very old OpenCV
        aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)

    inner_px = int(round(args.size_px * (1.0 - 2 * args.border_ratio)))
    if hasattr(cv2.aruco, "generateImageMarker"):
        marker = cv2.aruco.generateImageMarker(aruco_dict, args.id, inner_px)
    else:
        marker = cv2.aruco.drawMarker(aruco_dict, args.id, inner_px)

    canvas = np.full((args.size_px, args.size_px), 255, dtype=np.uint8)
    off = (args.size_px - inner_px) // 2
    canvas[off:off + inner_px, off:off + inner_px] = marker

    default_out = os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        "..", "simulation", "models", "aruco_dock",
        "materials", "textures", f"aruco_{args.id}.png",
    )
    out_path = os.path.abspath(args.out or default_out)
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    cv2.imwrite(out_path, canvas)
    print(f"wrote {out_path}  ({args.size_px}x{args.size_px}, id={args.id})")
    print(f"  inner printed square: {inner_px}px = "
          f"{inner_px / args.size_px * 100:.1f}% of side")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
