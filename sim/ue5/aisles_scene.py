"""One NED layout for the factory, sensor trials and flight plan (metres)."""

import ctypes
import json
import math
from pathlib import Path

import cv2
import numpy as np
import ue5_scene_setup as scene

SETTINGS = Path(__file__).with_name("settings_aisles.json")
CONFIG = json.loads(SETTINGS.read_text())
VEHICLE = "Survey"
VEH = CONFIG["Vehicles"][VEHICLE]
BASE = np.array([VEH[k] for k in "XYZ"])
LANE, HOME = BASE[:2]
FLOOR = scene.FACTORY_FLOOR_Z_NED
ROWS = (-11.5, -16.0, -20.5, -25.0, -29.5)
HEIGHTS = (0.85, 1.95, 3.15, 4.45)
CENTER = -1.2
BAY = 0.7
WIDTH = 6 * BAY
START, END = CENTER - BAY * 2.5, CENTER + BAY * 2.5
HALF = 1.75
TRANSIT = 1.55
OBSTACLES = {
    # Centre x, y, height above floor, dimensions along world axes
    "pallet": (-0.65, ROWS[0], 0.60, (0.95, 1.2, 1.2)),
    "beam": (END, ROWS[0], 1.86, (1.3, 3.4, 0.25)),
    "transfer": (LANE, (ROWS[0] + ROWS[1]) / 2, 1.0, (1.2, 0.8, 2.0)),
}


def industrial_layout():
    import industrial as wh

    global LANE, HOME, ROWS, HEIGHTS, CENTER, BAY, WIDTH, START, END
    LANE, HOME, ROWS, HEIGHTS = wh.LANE, wh.HOME, wh.ROWS, wh.HEIGHTS
    CENTER, BAY, WIDTH, START, END = wh.CENTER, wh.BAY, 6 * wh.BAY, wh.START, wh.END
    BASE[:2] = LANE, HOME
    OBSTACLES.update(wh.OBSTACLES)


def route(count):
    yield "takeoff", 0, 0, (LANE, HOME, TRANSIT), 0
    for row, y in enumerate(ROWS[:count], 1):
        yield "transfer", row, 0, (LANE, y, TRANSIT), 0
        yield "entry", row, 0, (LANE, y, HEIGHTS[0]), 0
        for tier, h in enumerate(HEIGHTS, 1):
            x, yaw = (END, 0) if tier % 2 else (START, 180)
            if tier > 1:
                yield "turn", row, tier, (START if tier % 2 else END, y, h), yaw
            yield "scan", row, tier, (x, y, h), yaw
        yield "exit", row, 4, (LANE, y, HEIGHTS[-1]), 180
        yield "descend", row, 0, (LANE, y, TRANSIT), 0
    yield "return", 0, 0, (LANE, HOME, TRANSIT), 0


def pairs(row, side, tier):
    for col in range(1, 7):
        key = f"{row}{side}{col}{tier}"
        yield "C" + key, "B" + key


def panel(row, side, tier):
    # 250 mm QR, one texture per shelf. Viewed from the right, columns run backwards.
    img = np.full((320, 1680, 3), 255, np.uint8)
    encoder = cv2.QRCodeEncoder_create()
    for col, pair in enumerate(pairs(row, side, tier)):
        x = (col if side == "L" else 5 - col) * 280 + 90
        for j, code in enumerate(pair):
            y = 30 + j * 160
            qr = encoder.encode(code)
            img[y : y + 100, x : x + 100] = cv2.resize(
                qr, (100, 100), interpolation=cv2.INTER_NEAREST
            )[:, :, None]
    return img


def texture_path(path):
    # This plugin casts UTF-8 bytes directly to TCHAR even on a successful RPC.
    buf = ctypes.create_unicode_buffer(32768)
    if (
        not ctypes.windll.kernel32.GetShortPathNameW(str(path), buf, len(buf))
        or not buf.value.isascii()
    ):
        raise ValueError(f"ASCII path or Windows 8.3 alias required for {path}")
    return buf.value


def cube(c, a, name, x, y, h, size, material=None, texture=None, yaw=0):
    pose = a.Pose(a.Vector3r(x, y, FLOOR - h), scene._euler_to_quat(a, 0, 0, yaw))
    scale = a.Vector3r(*(d / scene.EDITOR_CUBE_UNIT_M for d in size))
    obj = c.simSpawnObject("aisle_" + name, "EditorCube", pose, scale, False, False)
    if not obj:
        raise RuntimeError(name)
    if texture and not c.simSetObjectMaterialFromTexture(obj, texture_path(texture)):
        raise RuntimeError(texture)
    if material and not c.simSetObjectMaterial(obj, material):
        raise RuntimeError(material)


def spawn(c, a, out, industrial=False):
    cube(
        c,
        a,
        "pad",
        LANE,
        HOME,
        0.005,
        (0.8, 0.8, 0.01),
        texture=scene.DEFAULT_ARUCO_TEX,
    )
    if industrial:
        return
    for row, y in enumerate(ROWS, 1):
        for side, sign in (("L", -1), ("R", 1)):
            front = y + sign * HALF
            key = f"{row}{side}"
            for j in (-1, 0, 1):
                cube(
                    c,
                    a,
                    f"post{key}_{j + 1}",
                    CENTER + j * WIDTH / 2,
                    front + sign * 0.22,
                    2.52,
                    (0.07, 0.4, 5.04),
                    scene.MAT_YELLOW,
                )
            for tier, h in enumerate(HEIGHTS, 1):
                label = f"{key}{tier}"
                cube(
                    c,
                    a,
                    "beam" + label,
                    CENTER,
                    front + sign * 0.2,
                    h - 0.45,
                    (WIDTH, 0.42, 0.1),
                    scene.MAT_YELLOW,
                )
                cube(
                    c,
                    a,
                    "load" + label,
                    CENTER,
                    front + sign * 0.22,
                    h,
                    (WIDTH, 0.4, 0.8),
                    scene.MAT_BOXES[tier - 1],
                )
                tex = out / f"{label}.png"
                cv2.imencode(".png", panel(row, side, tier))[1].tofile(tex)
                cube(
                    c,
                    a,
                    "qr" + label,
                    CENTER,
                    front,
                    h,
                    (0.01, WIDTH, 0.80),
                    texture=tex,
                    yaw=-sign * math.pi / 2,
                )
