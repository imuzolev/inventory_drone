#!/usr/bin/env python3
"""Инспекция сцены UE 5.2 (`factory.umap`) и динамическая расстановка коридора, 96 QR и ArUco.

Через Cosys-AirSim Python API (`simListSceneObjects`, `simGetObjectPose`,
`simSpawnObject`, `simSetObjectMaterial`, `simSetObjectMaterialFromTexture`):
  * `--probe`: находит стеллажи (`BP_shelf_*`) в `factory.umap`, определяет центр прохода,
    координаты полок и сохраняет отчёт `factory_layout.json`.
  * `--spawn`: строит узкий двухсторонний коридор 3.5 м рядом с восточным рядом жёлтых
    стеллажей `factory.umap` (`X = 3.75`), спавнит симметричный ответный стеллаж (`X = 0.25`)
    из нативных материалов карты (`M_yellow_metal`, `M_black_metals`, `M_old_wood`, `M_boxes/M_a1..b3`),
    размещает все 96 QR-этикеток из `sim/assets/labels_manifest.json` на 4 реальных ярусах
    (`0.65 / 1.70 / 3.12 / 4.57 м`) и стартово-посадочную площадку ArUco ID=0 в `(2.00, -26.00)`.
  * `--cleanup`: удаляет ранее заспавненные объекты `inv_*`.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_MANIFEST = REPO_ROOT / "sim" / "assets" / "labels_manifest.json"
DEFAULT_EXPECTED_CSV = REPO_ROOT / "sim" / "assets" / "print_out" / "expected_codes.csv"
DEFAULT_ARUCO_TEX = REPO_ROOT / "sim" / "models" / "aruco_pad" / "textures" / "aruco_id0.png"
SPAWN_PREFIX = "inv_qr_"
RACK_PREFIX = "inv_rack_"
ARUCO_ACTOR_NAME = "inv_aruco_pad"

# Базовый размер меша EditorCube в Unreal Engine (256 см = 2.56 м; чистые UV [0, 1])
EDITOR_CUBE_UNIT_M = 2.56

# Калиброванная геометрия 2-стороннего коридора внутри `factory.umap` (AirSim NED от PlayerStart)
FACTORY_FLOOR_Z_NED = 0.472
FACTORY_AISLE_CENTER_X = 2.00
FACTORY_LEFT_RACK_FRONT_X = 0.25   # ответный (западный) стеллаж, сторона L (слева при Yaw=-90)
FACTORY_RIGHT_RACK_FRONT_X = 3.75  # штатный (восточный) ряд BP_shelf (x=4.514), сторона R
FACTORY_ARUCO_XY = (2.00, -26.00)
FACTORY_BAY_YS = (-28.63, -31.87, -35.19, -38.49)
FACTORY_LINE_Y_MAP = {
    "A": -27.83,
    "B": -29.43,
    "C": -31.07,
    "D": -32.67,
    "E": -34.39,
    "F": -35.99,
}
# 4 физических яруса жёлтых стеллажей factory.umap: (высота QR ячейки, высота QR коробки, высота пролёта)
FACTORY_TIER_H_MAP = {
    1: (0.48, 0.82, 0.65),
    2: (1.52, 1.86, 1.70),
    3: (2.95, 3.29, 3.12),
    4: (4.40, 4.74, 4.57),
}
FACTORY_BEAM_HS = (0.06, 1.52, 2.95, 4.40, 5.84)

MAT_YELLOW = "/Game/warehouse/materials/M_other/M_yellow_metal"
MAT_BLACK = "/Game/warehouse/materials/M_other/M_black_metals"
MAT_WOOD = "/Game/warehouse/materials/M_other/M_old_wood"
MAT_BOXES = (
    "/Game/warehouse/materials/M_boxes/M_a1",
    "/Game/warehouse/materials/M_boxes/M_a2",
    "/Game/warehouse/materials/M_boxes/M_a3",
    "/Game/warehouse/materials/M_boxes/M_b1",
    "/Game/warehouse/materials/M_boxes/M_b2",
    "/Game/warehouse/materials/M_boxes/M_b3",
)


@dataclass(frozen=True)
class SpawnItem:
    name: str
    asset_name: str
    x_ned: float
    y_ned: float
    z_ned: float
    roll_rad: float
    pitch_rad: float
    yaw_rad: float
    scale_x: float
    scale_y: float
    scale_z: float
    texture_win_path: str = ""
    material_path: str = ""


def _patch_msgpack_limits(max_bytes: int = 32 * 1024 * 1024) -> None:
    try:
        import msgpack
    except ImportError:
        return
    if getattr(msgpack, "_ue5_bridge_patched", False):
        return
    orig_unpacker = msgpack.Unpacker

    def _patched_unpacker(*args, **kwargs):
        kwargs.setdefault("max_bin_len", max_bytes)
        kwargs.setdefault("max_str_len", max_bytes)
        kwargs.setdefault("max_array_len", 1024 * 1024)
        return orig_unpacker(*args, **kwargs)

    msgpack.Unpacker = _patched_unpacker  # type: ignore[misc]
    msgpack._ue5_bridge_patched = True  # type: ignore[attr-defined]


def _euler_to_quat(airsim_mod, roll_rad: float, pitch_rad: float, yaw_rad: float):
    if hasattr(airsim_mod, "utils") and hasattr(airsim_mod.utils, "euler_to_quaternion"):
        return airsim_mod.utils.euler_to_quaternion(roll_rad, pitch_rad, yaw_rad)
    return airsim_mod.to_quaternion(pitch_rad, roll_rad, yaw_rad)


def to_windows_path(path: Path | str) -> str:
    """Преобразовать путь (WSL `/mnt/c/...` или Windows `C:\\...`) в Windows-путь для UE 5.2."""
    s = str(path)
    m = re.match(r"^/mnt/([a-zA-Z])/(.*)$", s)
    if m:
        drive = m.group(1).upper()
        rest = m.group(2).replace("/", "\\")
        return f"{drive}:\\{rest}"
    return s.replace("/", "\\")


def enu_to_airsim_ned(
    x_enu: float,
    y_enu: float,
    z_enu: float,
    origin_ned: tuple[float, float, float] = (0.0, 0.0, 0.0),
    yaw_offset_deg: float = 0.0,
) -> tuple[float, float, float]:
    """Преобразовать локальные координаты коридора ENU (X вдоль коридора, +Y влево, +Z вверх)
    в мировые координаты AirSim NED (+X вперёд, +Y вправо, +Z вниз)."""
    lx = float(x_enu)
    ly = -float(y_enu)
    lz = -float(z_enu)
    ang = math.radians(float(yaw_offset_deg))
    c, s = math.cos(ang), math.sin(ang)
    rx = c * lx - s * ly
    ry = s * lx + c * ly
    ox, oy, oz = origin_ned
    return (ox + rx, oy + ry, oz + lz)


def compute_label_spawns_from_manifest(
    manifest: dict[str, Any],
    repo_root: Path = REPO_ROOT,
    origin_ned: tuple[float, float, float] = (0.0, 0.0, 0.0),
    yaw_offset_deg: float = 0.0,
    asset_name: str = "EditorCube",
    cell_size_m: float = 0.25,
    box_size_m: float = 0.28,
    aruco_pos_enu: tuple[float, float, float] = (-2.60, 0.0, 0.005),
    aruco_size_m: float = 0.80,
) -> list[SpawnItem]:
    """Собрать список 96 QR-табличек и площадки ArUco в произвольной системе координат (общий режим)."""
    items: list[SpawnItem] = []
    unit = EDITOR_CUBE_UNIT_M if asset_name == "EditorCube" else 1.0
    yaw_off_rad = math.radians(float(yaw_offset_deg))

    for pair in manifest.get("pairs", []):
        side = str(pair.get("side", "L")).upper()
        cell_id = str(pair["cell"])
        box_id = str(pair["expected_box"])
        tex_dir = repo_root / "sim" / "models" / (
            "warehouse_rack_left" if side == "L" else "warehouse_rack_right"
        ) / "textures"

        panel_yaw = yaw_off_rad + (math.pi if side == "L" else 0.0)
        cx, cy, cz = pair["cell_pos_world"]
        nx, ny, nz = enu_to_airsim_ned(cx, cy, cz, origin_ned=origin_ned, yaw_offset_deg=yaw_offset_deg)
        items.append(
            SpawnItem(
                name=f"{SPAWN_PREFIX}cell_{cell_id}",
                asset_name=asset_name,
                x_ned=nx,
                y_ned=ny,
                z_ned=nz,
                roll_rad=0.0,
                pitch_rad=0.0,
                yaw_rad=panel_yaw,
                scale_x=cell_size_m / unit,
                scale_y=0.004,
                scale_z=cell_size_m / unit,
                texture_win_path=to_windows_path(tex_dir / str(pair["cell_texture"])),
            )
        )

        bx, by, bz = pair["box_pos_world"]
        nx, ny, nz = enu_to_airsim_ned(bx, by, bz, origin_ned=origin_ned, yaw_offset_deg=yaw_offset_deg)
        items.append(
            SpawnItem(
                name=f"{SPAWN_PREFIX}box_{cell_id}_{box_id}",
                asset_name=asset_name,
                x_ned=nx,
                y_ned=ny,
                z_ned=nz,
                roll_rad=0.0,
                pitch_rad=0.0,
                yaw_rad=panel_yaw,
                scale_x=box_size_m / unit,
                scale_y=0.004,
                scale_z=box_size_m / unit,
                texture_win_path=to_windows_path(tex_dir / str(pair["box_texture"])),
            )
        )

    ax, ay, az = aruco_pos_enu
    anx, any_, anz = enu_to_airsim_ned(ax, ay, az, origin_ned=origin_ned, yaw_offset_deg=yaw_offset_deg)
    items.append(
        SpawnItem(
            name=ARUCO_ACTOR_NAME,
            asset_name=asset_name,
            x_ned=anx,
            y_ned=any_,
            z_ned=anz,
            roll_rad=0.0,
            pitch_rad=0.0,
            yaw_rad=yaw_off_rad,
            scale_x=aruco_size_m / unit,
            scale_y=aruco_size_m / unit,
            scale_z=0.004,
            texture_win_path=to_windows_path(repo_root / "sim" / "models" / "aruco_pad" / "textures" / "aruco_id0.png"),
        )
    )
    return items


def compute_factory_corridor_spawns(
    manifest: dict[str, Any],
    repo_root: Path = REPO_ROOT,
    floor_z_ned: float = FACTORY_FLOOR_Z_NED,
    cell_size_m: float = 0.25,
    box_size_m: float = 0.28,
    aruco_size_m: float = 0.80,
) -> tuple[list[SpawnItem], list[SpawnItem]]:
    """Построить калиброванный 2-сторонний коридор 3.5 м в `factory.umap`:
      1. `rack_items`: ответный 4-секционный жёлтый стеллаж на X=0.25 (напротив штатного ряда X=3.75)
         из нативных материалов UE 5.2 + недостающие балки 3-го яруса на восточных секциях BP_shelf_2.
      2. `label_items`: 96 QR-этикеток (EditorCube, чистые UV [0,1]) точно на балках и коробках
         4 реальных ярусов + стартово-посадочная площадка ArUco ID=0 на полу в (2.00, -26.00).
    """
    u = EDITOR_CUBE_UNIT_M
    rack_items: list[SpawnItem] = []

    # 1. Ответный западный стеллаж: передняя грань X = 0.25, глубина 1.40 м (X = -1.15 .. +0.25)
    rack_depth = 1.40
    rack_cx = FACTORY_LEFT_RACK_FRONT_X - rack_depth * 0.5  # -0.45
    rack_len = 13.30
    rack_cy = -33.56  # покрывает 4 секции: -28.63, -31.87, -35.19, -38.49

    for bi, h in enumerate(FACTORY_BEAM_HS):
        rack_items.append(
            SpawnItem(
                name=f"{RACK_PREFIX}beam_{bi}",
                asset_name="EditorCube",
                x_ned=rack_cx,
                y_ned=rack_cy,
                z_ned=floor_z_ned - h,
                roll_rad=0.0,
                pitch_rad=0.0,
                yaw_rad=0.0,
                scale_x=rack_depth / u,
                scale_y=rack_len / u,
                scale_z=0.10 / u,
                material_path=MAT_YELLOW,
            )
        )

    post_ys = (-26.97, -30.25, -33.53, -36.84, -40.15)
    for pi, py in enumerate(post_ys):
        for si, px in enumerate((FACTORY_LEFT_RACK_FRONT_X - 0.05, FACTORY_LEFT_RACK_FRONT_X - 1.35)):
            rack_items.append(
                SpawnItem(
                    name=f"{RACK_PREFIX}post_{pi}_{si}",
                    asset_name="EditorCube",
                    x_ned=px,
                    y_ned=py,
                    z_ned=floor_z_ned - 2.95,
                    roll_rad=0.0,
                    pitch_rad=0.0,
                    yaw_rad=0.0,
                    scale_x=0.10 / u,
                    scale_y=0.10 / u,
                    scale_z=5.90 / u,
                    material_path=MAT_BLACK,
                )
            )

    box_idx = 0
    for bi, by in enumerate(FACTORY_BAY_YS):
        for col_off in (-0.80, +0.80):
            py = by + col_off
            for ti, bh in enumerate(FACTORY_BEAM_HS[:4]):
                rack_items.append(
                    SpawnItem(
                        name=f"{RACK_PREFIX}pal_{box_idx}",
                        asset_name="EditorCube",
                        x_ned=rack_cx + 0.05,
                        y_ned=py,
                        z_ned=floor_z_ned - (bh + 0.11),
                        roll_rad=0.0,
                        pitch_rad=0.0,
                        yaw_rad=0.0,
                        scale_x=1.25 / u,
                        scale_y=1.35 / u,
                        scale_z=0.12 / u,
                        material_path=MAT_WOOD,
                    )
                )
                box_h, box_w, box_d = 1.06, 1.28, 1.24
                rack_items.append(
                    SpawnItem(
                        name=f"{RACK_PREFIX}box_{box_idx}",
                        asset_name="EditorCube",
                        x_ned=(FACTORY_LEFT_RACK_FRONT_X - 0.03) - box_d * 0.5,
                        y_ned=py,
                        z_ned=floor_z_ned - (bh + 0.17 + box_h * 0.5),
                        roll_rad=0.0,
                        pitch_rad=0.0,
                        yaw_rad=0.0,
                        scale_x=box_d / u,
                        scale_y=box_w / u,
                        scale_z=box_h / u,
                        material_path=MAT_BOXES[(box_idx + bi + ti) % len(MAT_BOXES)],
                    )
                )
                box_idx += 1

    # Дополнить жёлтую балку 3-го яруса (h=2.95 м) на восточных секциях BP_shelf_2 (-28.63, -31.87)
    for bi, by in enumerate((-28.63, -31.87)):
        rack_items.append(
            SpawnItem(
                name=f"{RACK_PREFIX}east_beam_{bi}",
                asset_name="EditorCube",
                x_ned=FACTORY_RIGHT_RACK_FRONT_X + 0.03,
                y_ned=by,
                z_ned=floor_z_ned - 2.95,
                roll_rad=0.0,
                pitch_rad=0.0,
                yaw_rad=0.0,
                scale_x=0.08 / u,
                scale_y=3.20 / u,
                scale_z=0.10 / u,
                material_path=MAT_YELLOW,
            )
        )

    # 2. 96 QR-этикеток (EditorCube, тонкая ось X = 0.004, лицо смотрит в коридор)
    label_items: list[SpawnItem] = []
    c_sc = cell_size_m / u
    b_sc = box_size_m / u
    for pair in manifest.get("pairs", []):
        side = str(pair.get("side", "L")).upper()
        line_letter = str(pair["line"])[-1].upper()
        shelf = int(pair["shelf"])
        py = FACTORY_LINE_Y_MAP[line_letter]
        ch, bh, _ = FACTORY_TIER_H_MAP[shelf]
        px = (FACTORY_LEFT_RACK_FRONT_X + 0.015) if side == "L" else (FACTORY_RIGHT_RACK_FRONT_X - 0.015)
        panel_yaw = math.pi if side == "L" else 0.0
        tex_dir = repo_root / "sim" / "models" / (
            "warehouse_rack_left" if side == "L" else "warehouse_rack_right"
        ) / "textures"

        label_items.append(
            SpawnItem(
                name=f"{SPAWN_PREFIX}cell_{pair['cell']}",
                asset_name="EditorCube",
                x_ned=px,
                y_ned=py,
                z_ned=floor_z_ned - ch,
                roll_rad=0.0,
                pitch_rad=0.0,
                yaw_rad=panel_yaw,
                scale_x=0.004,
                scale_y=c_sc,
                scale_z=c_sc,
                texture_win_path=to_windows_path(tex_dir / str(pair["cell_texture"])),
            )
        )
        label_items.append(
            SpawnItem(
                name=f"{SPAWN_PREFIX}box_{pair['cell']}_{pair['expected_box']}",
                asset_name="EditorCube",
                x_ned=px,
                y_ned=py,
                z_ned=floor_z_ned - bh,
                roll_rad=0.0,
                pitch_rad=0.0,
                yaw_rad=panel_yaw,
                scale_x=0.004,
                scale_y=b_sc,
                scale_z=b_sc,
                texture_win_path=to_windows_path(tex_dir / str(pair["box_texture"])),
            )
        )

    # 3. Стартово-посадочная площадка ArUco ID=0 на полу прямо под точкой спавна дрона
    ax, ay = FACTORY_ARUCO_XY
    a_sc = aruco_size_m / u
    label_items.append(
        SpawnItem(
            name=ARUCO_ACTOR_NAME,
            asset_name="EditorCube",
            x_ned=ax,
            y_ned=ay,
            z_ned=floor_z_ned - 0.005,
            roll_rad=0.0,
            pitch_rad=0.0,
            yaw_rad=0.0,
            scale_x=a_sc,
            scale_y=a_sc,
            scale_z=0.004,
            texture_win_path=to_windows_path(repo_root / "sim" / "models" / "aruco_pad" / "textures" / "aruco_id0.png"),
        )
    )
    return rack_items, label_items


def write_ue5_expected_csv(
    src_csv: Path,
    dst_csv: Path,
) -> Path:
    """Сформировать копию `expected_codes.csv` с фактическими высотами 4 ярусов `factory.umap`."""
    dst_csv.parent.mkdir(parents=True, exist_ok=True)
    with src_csv.open("r", encoding="utf-8", newline="") as fin:
        reader = csv.DictReader(fin)
        fieldnames = reader.fieldnames or []
        rows = []
        for row in reader:
            if row.get("purpose") == "shelf" and row.get("shelf"):
                shelf_n = int(row["shelf"])
                if shelf_n in FACTORY_TIER_H_MAP:
                    ch, bh, flight_h = FACTORY_TIER_H_MAP[shelf_n]
                    row["shelf_height_m"] = f"{flight_h:.2f}"
                    row["z_m"] = f"{(ch if row.get('kind') == 'cell' else bh):.2f}"
            rows.append(row)
    with dst_csv.open("w", encoding="utf-8", newline="") as fout:
        writer = csv.DictWriter(fout, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    return dst_csv


def infer_aisle_from_rack_poses(
    rack_poses: list[dict[str, Any]],
) -> dict[str, Any]:
    """Оценить геометрию прохода склада по координатам акторов стеллажей в NED."""
    if not rack_poses:
        return {"count": 0, "aisle_center_ned": [0.0, 0.0, 0.0], "x_span": [0.0, 0.0], "y_span": [0.0, 0.0]}
    xs = [float(p["x"]) for p in rack_poses]
    ys = [float(p["y"]) for p in rack_poses]
    zs = [float(p["z"]) for p in rack_poses]
    cx = 0.5 * (min(xs) + max(xs))
    cy = 0.5 * (min(ys) + max(ys))
    cz = max(zs)
    return {
        "count": len(rack_poses),
        "aisle_center_ned": [round(cx, 3), round(cy, 3), round(cz, 3)],
        "x_span": [round(min(xs), 3), round(max(xs), 3)],
        "y_span": [round(min(ys), 3), round(max(ys), 3)],
        "z_span": [round(min(zs), 3), round(max(zs), 3)],
    }


def _connect_airsim(host: str, port: int):
    _patch_msgpack_limits()
    import cosysairsim as airsim

    client = airsim.MultirotorClient(ip=host, port=port)
    client.confirmConnection()
    return airsim, client


def probe_scene(host: str, port: int, out_json: Path | None = None) -> dict[str, Any]:
    """Просканировать объекты `factory.umap` через AirSim RPC и вернуть сводку по стеллажам."""
    _, client = _connect_airsim(host, port)
    all_objs = client.simListSceneObjects(".*")
    rack_names = [n for n in all_objs if re.search(r"shelf|rack|pallet|box", n, re.IGNORECASE)]
    rack_poses: list[dict[str, Any]] = []
    for name in sorted(rack_names):
        if not re.search(r"shelf|rack", name, re.IGNORECASE):
            continue
        if name.startswith(RACK_PREFIX):
            continue
        pose = client.simGetObjectPose(name)
        pos = pose.position
        if math.isfinite(pos.x_val) and math.isfinite(pos.y_val) and math.isfinite(pos.z_val):
            rack_poses.append(
                {
                    "name": name,
                    "x": round(float(pos.x_val), 3),
                    "y": round(float(pos.y_val), 3),
                    "z": round(float(pos.z_val), 3),
                }
            )
    summary = {
        "total_scene_objects": len(all_objs),
        "warehouse_related_objects": len(rack_names),
        "racks": rack_poses[:80],
        "aisle_estimate": infer_aisle_from_rack_poses(rack_poses),
    }
    if out_json is not None:
        out_json.parent.mkdir(parents=True, exist_ok=True)
        out_json.write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    return summary


def cleanup_spawned(host: str, port: int) -> int:
    _, client = _connect_airsim(host, port)
    names = client.simListSceneObjects(f"({SPAWN_PREFIX}.*|{RACK_PREFIX}.*|{ARUCO_ACTOR_NAME})")
    removed = 0
    for name in names:
        try:
            if client.simDestroyObject(name):
                removed += 1
        except Exception:
            pass
    return removed


def spawn_inventory_scene(
    host: str,
    port: int,
    manifest_path: Path = DEFAULT_MANIFEST,
    origin_ned: tuple[float, float, float] = (0.0, 0.0, 0.0),
    yaw_offset_deg: float = 0.0,
    asset_name: str = "EditorCube",
    factory_corridor: bool = True,
) -> tuple[int, int]:
    """Разместить ответный стеллаж (если `factory_corridor=True`), 96 QR и ArUco-площадку в UE 5.2."""
    airsim, client = _connect_airsim(host, port)
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))

    # Зачистить предыдущие inv_* объекты
    for old_name in client.simListSceneObjects(f"({SPAWN_PREFIX}.*|{RACK_PREFIX}.*|{ARUCO_ACTOR_NAME})"):
        try:
            client.simDestroyObject(old_name)
        except Exception:
            pass

    if factory_corridor:
        rack_items, label_items = compute_factory_corridor_spawns(manifest, repo_root=REPO_ROOT)
        all_items = rack_items + label_items
    else:
        all_items = compute_label_spawns_from_manifest(
            manifest,
            repo_root=REPO_ROOT,
            origin_ned=origin_ned,
            yaw_offset_deg=yaw_offset_deg,
            asset_name=asset_name,
        )

    spawned = 0
    textured = 0
    for item in all_items:
        pose = airsim.Pose(
            airsim.Vector3r(item.x_ned, item.y_ned, item.z_ned),
            _euler_to_quat(airsim, item.roll_rad, item.pitch_rad, item.yaw_rad),
        )
        scale = airsim.Vector3r(item.scale_x, item.scale_y, item.scale_z)
        ok_name = client.simSpawnObject(item.name, item.asset_name, pose, scale, False, False)
        if not ok_name:
            continue
        spawned += 1
        try:
            if item.material_path:
                if client.simSetObjectMaterial(ok_name, item.material_path):
                    textured += 1
            elif item.texture_win_path:
                if client.simSetObjectMaterialFromTexture(ok_name, item.texture_win_path):
                    textured += 1
        except Exception as exc:
            print(f"[ue5_scene] WARN material/texture failed for {ok_name}: {exc}", flush=True)
    return spawned, textured


def main(argv: list[str] | None = None) -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="replace")
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--host", default="127.0.0.1", help="IP хоста с UE 5.2 (AirSim RPC)")
    ap.add_argument("--port", type=int, default=41451, help="TCP-порт AirSim RPC")
    ap.add_argument("--probe", action="store_true", help="просканировать стеллажи factory.umap")
    ap.add_argument("--spawn", action="store_true", help="заспавнить коридор, 96 QR-этикеток и ArUco-площадку")
    ap.add_argument("--cleanup", action="store_true", help="удалить ранее созданные объекты inv_*")
    ap.add_argument("--origin-ned", default="0.0,0.0,0.0", help="начало коридора в AirSim NED (x,y,z)")
    ap.add_argument("--yaw-offset-deg", type=float, default=0.0, help="поворот коридора в UE, град")
    ap.add_argument("--asset-name", default="EditorCube", help="имя базового меша UE для плашек")
    ap.add_argument("--legacy-layout", action="store_true", help="использовать относительный ENU-спавн без ответного стеллажа")
    ap.add_argument("--manifest", type=Path, default=DEFAULT_MANIFEST)
    ap.add_argument("--out-json", type=Path, default=None)
    args = ap.parse_args(argv)

    ox, oy, oz = (float(v.strip()) for v in args.origin_ned.split(","))
    if args.cleanup:
        n = cleanup_spawned(args.host, args.port)
        print(f"[ue5_scene] removed {n} spawned objects", flush=True)
    if args.probe:
        summary = probe_scene(args.host, args.port, out_json=args.out_json)
        print(json.dumps(summary["aisle_estimate"], indent=2, ensure_ascii=False), flush=True)
        print(
            f"[ue5_scene] total_objects={summary['total_scene_objects']} racks={len(summary['racks'])}",
            flush=True,
        )
    if args.spawn:
        spawned, textured = spawn_inventory_scene(
            args.host,
            args.port,
            manifest_path=args.manifest,
            origin_ned=(ox, oy, oz),
            yaw_offset_deg=args.yaw_offset_deg,
            asset_name=args.asset_name,
            factory_corridor=not args.legacy_layout,
        )
        print(f"[ue5_scene] spawned={spawned}, textured={textured}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
