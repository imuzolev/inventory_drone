"""Industrial factory layout. NED x/y in metres, z here is height above floor."""

import math
import random

import cv2
import numpy as np
import ue5_scene_setup as scene

LANE, HOME = -6.32, -7.95
ROWS = (-11.1, -16.8)
HALF, DEPTH = 1.75, 1.04
CENTER, BAY = -1.15, 1.23
START, END = CENTER - 2.5 * BAY, CENTER + 2.5 * BAY
HEIGHTS = (0.83, 2.14, 3.45, 4.76)
PALLET = (1.05, 1.0, 0.145)
OBSTACLES = {
    "pallet": (-1.55, ROWS[0], 0.60, (1.05, 1.0, 1.2)),
    "beam": (END, ROWS[0], 1.86, (1.3, 3.5, 0.25)),
    "transfer": (LANE, sum(ROWS) / 2, 1.0, (1.05, 1.0, 2.0)),
}
CUBE = "/Engine/EditorMeshes/EditorCube"
Y, K, W = scene.MAT_YELLOW, scene.MAT_BLACK, scene.MAT_WOOD


def faces():
    for row, y in enumerate(ROWS, 1):
        for side, sign in (("L", -1), ("R", 1)):
            yield row, side, sign, y + sign * HALF


def label(text):
    qr = np.pad(cv2.QRCodeEncoder_create().encode(text), 2, constant_values=255)
    img = np.full((320, 410, 3), 249, np.uint8)
    img[15:305, 10:300] = cv2.resize(qr, (290, 290), interpolation=cv2.INTER_NEAREST)[
        :, :, None
    ]
    strip = np.full((110, 320, 3), 249, np.uint8)
    cv2.putText(
        strip,
        text,
        (12, 65),
        cv2.FONT_HERSHEY_DUPLEX,
        2.65,
        (22, 22, 22),
        4,
        cv2.LINE_AA,
    )
    cv2.putText(
        strip,
        "LOC" if text.startswith("C") else "UNIT",
        (15, 98),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.82,
        (63, 59, 48),
        2,
        cv2.LINE_AA,
    )
    img[:, 300:] = cv2.rotate(strip, cv2.ROTATE_90_CLOCKWISE)
    return img


def associate(found):
    """Match only unambiguous vertical neighbours in one exposure."""
    cells = {}
    boxes = {}
    for text, pts in found.items():
        p = np.asarray(pts, float)
        width = np.linalg.norm(p[1] - p[0])
        if text.startswith("C"):
            cells[text] = (*p.mean(axis=0), width)
        elif text.startswith("B"):
            boxes[text] = (*p.mean(axis=0), width)
    edges = []
    for c, (x, y, w) in cells.items():
        for b, (u, v, d) in boxes.items():
            span = (w + d) / 2
            if (
                0.65 * w < d < 1.4 * w
                and abs(x - u) < 2.4 * span
                and 2.4 * span < y - v < 6.2 * span
            ):
                edges.append((c, b))
    return [(c, b) for c, b in edges if sum(a == c or z == b for a, z in edges) == 1]


def cargo(cell, swap):
    code = "B" + cell[1:]
    return {"B1L21": "B1L31", "B1L31": "B1L21"}.get(code, code) if swap else code


def geometry(out, swap=False, fixture=None, scale_test=False):
    lines = []

    def part(mat, x, y, h, sx, sy, sz, yaw=0, roll=0, mesh=CUBE, solid=True):
        lines.append(
            " ".join(map(str, (mesh, mat, int(solid), x, y, h, sx, sy, sz, yaw, roll)))
        )

    def decal(text, x, y, h, yaw, sign=False):
        if sign:
            img = np.full((420, 420, 3), (56, 36, 19), np.uint8)
            cv2.rectangle(img, (7, 7), (413, 413), (26, 183, 244), 13)
            cv2.putText(
                img,
                text,
                (91, 331),
                cv2.FONT_HERSHEY_DUPLEX,
                11,
                (252, 252, 252),
                22,
                cv2.LINE_AA,
            )
        else:
            img = label(text)
        cv2.imencode(".png", img)[1].tofile(out / (text + ".png"))
        part(
            text + ".png",
            x,
            y,
            h,
            0.001,
            0.46 if sign else 0.205,
            0.46 if sign else 0.16,
            yaw,
            solid=False,
        )

    def pallet(x, y, h):
        part(
            "-",
            x,
            y,
            h + PALLET[2] / 2,
            *PALLET,
            mesh="/Game/warehouse/meshes/SM_wooden_pallet",
        )

    def carton(x, y, h, w, d, z, n, yaw=0):
        if abs(yaw) == 90:
            w, d = d, w
        part(
            "-",
            x,
            y,
            h + z / 2,
            w,
            d,
            z,
            yaw,
            mesh=f"/Game/warehouse/meshes/SM_box_{n:02}",
        )

    def loaded(x, y, height):
        pallet(x, y, 0)
        levels = round(height / 0.55)
        z = (height - PALLET[2]) / levels
        for layer in range(levels):
            for i in (-1, 1):
                for j in (-1, 1):
                    carton(
                        x + i * 0.255,
                        y + j * 0.246,
                        PALLET[2] + layer * z,
                        0.50,
                        0.475,
                        z,
                        4 + (layer + i + j) % 4,
                        90,
                    )

    if fixture:
        x, y, h, size = OBSTACLES[fixture]
        if fixture == "beam":
            part(Y, x, y, h, *size)
            for edge in (-1, 1):
                part(K, x + 0.61 * edge, y, h, 0.035, 3.5, 0.25)
        else:
            loaded(x, y, h * 2)
        return lines
    if scale_test:
        loaded(LANE, ROWS[0] + 1.0, 0.62)
    for row, side, s, f in faces():
        # B is back-to-back. The two rear frames are tied across the central gap.
        for j in range(4):
            x = CENTER + (2 * j - 3) * BAY
            for d in (0.045, DEPTH - 0.045):
                part(K, x, f + s * d, 2.925, 0.084, 0.085, 5.85)
                part(Y, x, f + s * d, 0.16, 0.112, 0.112, 0.32)
                part(K, x, f + s * d, 0.24, 0.114, 0.114, 0.035)
                part(K, x, f + s * d, 0.012, 0.16, 0.16, 0.024)
            for k in range(6):
                run = DEPTH - 0.17
                part(
                    K,
                    x,
                    f + s * DEPTH / 2,
                    0.67 + 0.9 * k,
                    0.042,
                    math.hypot(run, 0.9),
                    0.045,
                    roll=(-1) ** k * math.degrees(math.atan2(0.9, run)),
                )
            if row == 1 and side == "L":
                for z in (0.35, 2.82, 5.45):
                    part(K, x, sum(ROWS) / 2, z, 0.06, 0.12, 0.06)
        part(Y, CENTER, f - s * 0.24, 0.003, 6 * BAY, 0.069, 0.004, solid=False)
        for tier, h in enumerate(HEIGHTS, 1):
            beam = h - 0.27
            top = beam + 0.105
            for j in (-2, 0, 2):
                x = CENTER + j * BAY
                for d in (0.044, DEPTH - 0.044):
                    part(Y, x, f + s * d, beam, 2 * BAY - 0.084, 0.088, 0.21)
                    for lip in (-1, 1):
                        part(
                            Y,
                            x,
                            f + s * (d - 0.048),
                            beam + 0.098 * lip,
                            2 * BAY - 0.084,
                            0.008,
                            0.014,
                        )
                    for edge in (-1, 1):
                        part(
                            Y,
                            x + edge * (BAY - 0.065),
                            f + s * (d - 0.047),
                            beam,
                            0.046,
                            0.006,
                            0.26,
                        )
                        for dz in (-0.08, 0.08):
                            part(
                                K,
                                x + edge * (BAY - 0.065),
                                f + s * (d - 0.052),
                                beam + dz,
                                0.018,
                                0.006,
                                0.018,
                            )
                for k in range(9):
                    part(
                        K,
                        x + (k - 4) * 0.26,
                        f + s * DEPTH / 2,
                        top - 0.026,
                        0.055,
                        DEPTH - 0.176,
                        0.052,
                    )
            for col in range(1, 7):
                x = START + BAY * (col - 1)
                cell = f"C{row}{side}{col}{tier}"
                code = cargo(cell, swap)
                rng = random.Random(code)
                pallet(x, f + s * 0.52, top)
                bottom = top + PALLET[2]
                z = rng.uniform(0.64, 0.83)
                width = rng.uniform(0.52, 0.63)
                dx = rng.choice([-0.115, 0.115])
                d = 0.49
                carton(
                    x + dx,
                    f + s * (0.05 + d / 2),
                    bottom,
                    width,
                    d,
                    z,
                    rng.choice([4, 5, 6]),
                    90 if s == 1 else -90,
                )
                w2 = 0.5 - width / 2 + abs(dx) - 0.015
                carton(
                    x - math.copysign(0.50 - w2 / 2, dx),
                    f + s * 0.30,
                    bottom,
                    w2,
                    0.47,
                    rng.uniform(0.48, 0.84),
                    4,
                )
                for j in (-1, 1):
                    carton(
                        x + 0.25 * j,
                        f + s * 0.77,
                        bottom,
                        0.48,
                        0.43,
                        rng.uniform(0.56, 0.85),
                        rng.choice([4, 5, 7, 8]),
                    )
                if z < 0.68:
                    carton(
                        x + dx, f + s * 0.3, bottom + z, width - 0.018, 0.46, 0.159, 1
                    )
                decal(cell, x, f - s * 0.001, beam, -s * 90)
                decal(code, x + dx + s * 0.055, f + s * 0.0485, bottom + 0.105, -s * 90)
    for name, y in zip(
        "ABC", (ROWS[0] + HALF + 0.52, sum(ROWS) / 2, ROWS[1] - HALF - 0.52)
    ):
        x = CENTER - 3 * BAY
        part(K, x - 0.055, y, 5.43, 0.04, 1.10, 0.086)
        decal(name, x - 0.077, y, 5.43, 0, True)
    for j in range(14):
        part(Y, LANE + 0.76, HOME - 0.85 * j, 0.003, 0.075, 0.49, 0.004, solid=False)
    return lines


def prepare(out, cfg, case, swap=False, scale_test=False):
    plan = out / "rack.txt"
    plan.write_text("\n".join(geometry(out, swap, scale_test=scale_test)))
    veh = cfg["Vehicles"]["Survey"]
    (out / "rack.txt.origin").write_text(
        f"X={veh['X']} Y={veh['Y']} Z={scene.FACTORY_FLOOR_Z_NED - veh['Z']}"
    )
    if case in OBSTACLES:
        (out / "rack.txt.fixture").write_text("\n".join(geometry(out, fixture=case)))
    return plan
