#!/usr/bin/env python3
"""
Generate warehouse_phase0.pgm — static occupancy map for Nav2 transit.

Transit corridor world coordinates:
  X: -15.0 m  to  -1.0 m   (14 m long — dock side → aisle entry)
  Y:  -3.0 m  to  +3.0 m   ( 6 m wide — clear transit lane)

Resolution: 0.1 m/pixel  →  140 × 60 pixels

ROS 2 / Nav2 grey-value conventions (negate: 0):
  254 = free     (white)
    0 = occupied (black / lethal wall)
  205 = unknown  (not used here — full static map)

PGM row ordering (top-left origin):
  row 0   → Y =  +3.0 m  (Y_MAX)
  row 59  → Y =  -3.0 m  (Y_MIN)
  col 0   → X = -15.0 m  (X_MIN)
  col 139 → X =  -1.0 m  (X_MAX)

Run once from any Python 3 environment — no external dependencies:
  python3 generate_map.py

The script is also importable: call generate_pgm() directly.
"""

import pathlib

# ---------------------------------------------------------------------------
# Map geometry constants
# ---------------------------------------------------------------------------
RESOLUTION: float = 0.1        # m per pixel

WORLD_X_MIN: float = -15.0
WORLD_X_MAX: float =  -1.0
WORLD_Y_MIN: float =  -3.0
WORLD_Y_MAX: float =   3.0

WIDTH:  int = round((WORLD_X_MAX - WORLD_X_MIN) / RESOLUTION)  # 140 px
HEIGHT: int = round((WORLD_Y_MAX - WORLD_Y_MIN) / RESOLUTION)  # 60  px

OUT_DIR  = pathlib.Path(__file__).parent
PGM_FILE = OUT_DIR / "warehouse_phase0.pgm"

# ---------------------------------------------------------------------------
# Pixel values
# ---------------------------------------------------------------------------
PIXEL_FREE:     int = 254   # white  — navigable interior
PIXEL_OCCUPIED: int = 0     # black  — wall / obstacle


def pixel_value(row: int, col: int) -> int:
    """Return occupancy byte for pixel at (row, col).

    Convention:
      border ring (row/col == 0 or max-1) → wall (0 = occupied)
      interior                            → free (254)
    """
    if row == 0 or row == HEIGHT - 1 or col == 0 or col == WIDTH - 1:
        return PIXEL_OCCUPIED
    return PIXEL_FREE


def generate_pgm(out_path: pathlib.Path = PGM_FILE) -> None:
    """Write the P5 (binary PGM) occupancy map to *out_path*."""
    with open(out_path, "wb") as fout:
        # P5 binary PGM header (ASCII lines, then raw pixel bytes)
        header = (
            "P5\n"
            "# warehouse_phase0 transit corridor\n"
            f"# World X:[{WORLD_X_MIN},{WORLD_X_MAX}]"
            f" Y:[{WORLD_Y_MIN},{WORLD_Y_MAX}]"
            f" res={RESOLUTION} m/px\n"
            f"# origin: ({WORLD_X_MIN},{WORLD_Y_MIN})"
            "  nav2 map_server: origin=[-15.0,-3.0,0.0]\n"
            f"# Key points: dock=(-9.5,0)  aisle_entry=(-1.0,0)\n"
            f"{WIDTH} {HEIGHT}\n"
            "255\n"
        )
        fout.write(header.encode("ascii"))
        for row in range(HEIGHT):
            fout.write(bytes(pixel_value(row, col) for col in range(WIDTH)))

    size = out_path.stat().st_size
    print(
        f"Written: {out_path}  "
        f"({WIDTH}x{HEIGHT} px, {size} bytes)"
    )
    print(f"  World X: [{WORLD_X_MIN}, {WORLD_X_MAX}] m  "
          f"Y: [{WORLD_Y_MIN}, {WORLD_Y_MAX}] m")
    print(f"  Dock      (-9.5, 0.0) → pixel col={int((-9.5 - WORLD_X_MIN)/RESOLUTION)}"
          f", row={int((WORLD_Y_MAX - 0.0)/RESOLUTION)}")
    print(f"  Aisle entry (-1.0, 0.0) → pixel col={int((-1.0 - WORLD_X_MIN)/RESOLUTION)}"
          f", row={int((WORLD_Y_MAX - 0.0)/RESOLUTION)}")


def main() -> None:
    generate_pgm()


if __name__ == "__main__":
    main()
