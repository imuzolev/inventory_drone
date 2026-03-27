#!/usr/bin/env python3
"""
Generate warehouse_phase0.pgm — static occupancy map for Nav2 transit.

Transit corridor world coordinates:
  X: -15.0 m  to  -1.0 m   (14 m long,  dock side → aisle entry)
  Y:  -3.0 m  to  +3.0 m   ( 6 m wide,  clear transit lane)

Resolution: 0.1 m/pixel  →  140 × 60 pixels

ROS 2 / Nav2 gray value conventions:
  254 = free
    0 = occupied (lethal)
  205 = unknown (not used here — full static map)

Run once from any Python 3 environment:
  python3 generate_map.py
"""

import pathlib

RESOLUTION = 0.1          # m per pixel

WORLD_X_MIN = -15.0
WORLD_X_MAX =  -1.0
WORLD_Y_MIN =  -3.0
WORLD_Y_MAX =   3.0

WIDTH  = round((WORLD_X_MAX - WORLD_X_MIN) / RESOLUTION)  # 140 px
HEIGHT = round((WORLD_Y_MAX - WORLD_Y_MIN) / RESOLUTION)  # 60 px

OUT_DIR  = pathlib.Path(__file__).parent
PGM_FILE = OUT_DIR / "warehouse_phase0.pgm"


def pixel_value(row: int, col: int) -> int:
    """Return occupancy byte for this pixel.

    Coordinate origin of the PGM is top-left:
      col=0 → X_MIN,  row=0 → Y_MAX  (PGM rows top→bottom = Y decreasing)

    Border (1-pixel) = wall (0 = occupied).
    Interior = free (254).
    """
    if row == 0 or row == HEIGHT - 1 or col == 0 or col == WIDTH - 1:
        return 0    # wall / occupied
    return 254      # free space


def main() -> None:
    with open(PGM_FILE, "wb") as fout:
        # P5 binary PGM header
        header = (
            "P5\n"
            "# warehouse_phase0 transit corridor — dock X=-9.5 to aisle entry X=-1\n"
            f"# World X:[{WORLD_X_MIN},{WORLD_X_MAX}] Y:[{WORLD_Y_MIN},{WORLD_Y_MAX}] "
            f"res={RESOLUTION} m/px origin=({WORLD_X_MIN},{WORLD_Y_MIN})\n"
            f"{WIDTH} {HEIGHT}\n"
            "255\n"
        )
        fout.write(header.encode("ascii"))
        for row in range(HEIGHT):
            fout.write(bytes(pixel_value(row, col) for col in range(WIDTH)))

    size = PGM_FILE.stat().st_size
    print(f"Written: {PGM_FILE}  ({WIDTH}x{HEIGHT} px, {size} bytes)")


if __name__ == "__main__":
    main()
