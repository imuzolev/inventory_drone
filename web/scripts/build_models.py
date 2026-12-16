"""Generate metric-accurate glTF 2.0 (.glb) warehouse assets for Babylon.js 9.

All dimensions match ``sim/ue5/industrial.py`` and ``sim/ue5/inventory_catalog.py``:
  * ``pallet.glb``        — 1.05 x 0.145 x 1.00 m wooden euro-pallet
  * ``box.glb``           — 0.76 x 0.68 x 0.68 m uniform kraft cardboard box
  * ``rack_upright.glb``  — 0.084 x 5.85 x 1.04 m steel rack end-frame with Z-bracing

Coordinate convention: glTF 2.0 right-handed Y-up, metres, bottom resting at Y = 0.
"""

from __future__ import annotations

import json
import math
import struct
from pathlib import Path
from typing import Any

import numpy as np

OUT_DIR = Path(__file__).resolve().parents[1] / "public" / "models"


def _box_mesh(
    cx: float,
    cy: float,
    cz: float,
    sx: float,
    sy: float,
    sz: float,
    rot_x_rad: float = 0.0,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Return (positions, normals, uvs, indices) for an oriented 3D box."""
    hx, hy, hz = sx / 2.0, sy / 2.0, sz / 2.0
    faces = [
        # +Z (front)
        ([(-hx, -hy, hz), (hx, -hy, hz), (hx, hy, hz), (-hx, hy, hz)], (0, 0, 1)),
        # -Z (back)
        ([(hx, -hy, -hz), (-hx, -hy, -hz), (-hx, hy, -hz), (hx, hy, -hz)], (0, 0, -1)),
        # +X (right)
        ([(hx, -hy, hz), (hx, -hy, -hz), (hx, hy, -hz), (hx, hy, hz)], (1, 0, 0)),
        # -X (left)
        ([(-hx, -hy, -hz), (-hx, -hy, hz), (-hx, hy, hz), (-hx, hy, -hz)], (-1, 0, 0)),
        # +Y (top)
        ([(-hx, hy, hz), (hx, hy, hz), (hx, hy, -hz), (-hx, hy, -hz)], (0, 1, 0)),
        # -Y (bottom)
        ([(-hx, -hy, -hz), (hx, -hy, -hz), (hx, -hy, hz), (-hx, -hy, hz)], (0, -1, 0)),
    ]
    pos_list: list[tuple[float, float, float]] = []
    nrm_list: list[tuple[float, float, float]] = []
    uv_list: list[tuple[float, float]] = []
    idx_list: list[int] = []

    ca, sa = math.cos(rot_x_rad), math.sin(rot_x_rad)

    def rot_x(v: tuple[float, float, float]) -> tuple[float, float, float]:
        x, y, z = v
        return (x, y * ca - z * sa, y * sa + z * ca)

    for fi, (verts, normal) in enumerate(faces):
        base = fi * 4
        rn = rot_x(normal)
        for v in verts:
            rv = rot_x(v)
            pos_list.append((rv[0] + cx, rv[1] + cy, rv[2] + cz))
            nrm_list.append(rn)
        uv_list.extend([(0.0, 1.0), (1.0, 1.0), (1.0, 0.0), (0.0, 0.0)])
        idx_list.extend([base, base + 1, base + 2, base, base + 2, base + 3])

    return (
        np.asarray(pos_list, dtype=np.float32),
        np.asarray(nrm_list, dtype=np.float32),
        np.asarray(uv_list, dtype=np.float32),
        np.asarray(idx_list, dtype=np.uint32),
    )


def _merge_boxes(
    boxes: list[tuple[float, float, float, float, float, float, float]],
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    all_p, all_n, all_u, all_i = [], [], [], []
    offset = 0
    for b in boxes:
        p, n, u, idx = _box_mesh(*b)
        all_p.append(p)
        all_n.append(n)
        all_u.append(u)
        all_i.append(idx + offset)
        offset += len(p)
    return (
        np.vstack(all_p),
        np.vstack(all_n),
        np.vstack(all_u),
        np.concatenate(all_i),
    )


def _write_glb(
    path: Path,
    primitives: list[dict[str, Any]],
    materials: list[dict[str, Any]],
    mesh_name: str,
) -> None:
    """Serialize one or more mesh primitives into a standard glTF 2.0 .glb binary."""
    bin_chunks: list[bytes] = []
    buffer_views: list[dict[str, Any]] = []
    accessors: list[dict[str, Any]] = []
    gltf_prims: list[dict[str, Any]] = []

    byte_offset = 0

    def add_buffer(data: bytes, target: int | None) -> int:
        nonlocal byte_offset
        pad = (4 - (len(data) % 4)) % 4
        padded = data + b"\x00" * pad
        bv: dict[str, Any] = {
            "buffer": 0,
            "byteOffset": byte_offset,
            "byteLength": len(data),
        }
        if target is not None:
            bv["target"] = target
        bv_idx = len(buffer_views)
        buffer_views.append(bv)
        bin_chunks.append(padded)
        byte_offset += len(padded)
        return bv_idx

    for prim in primitives:
        pos: np.ndarray = prim["positions"]
        nrm: np.ndarray = prim["normals"]
        uv: np.ndarray = prim["uvs"]
        idx: np.ndarray = prim["indices"]

        bv_pos = add_buffer(pos.tobytes(), 34962)
        acc_pos = len(accessors)
        accessors.append(
            {
                "bufferView": bv_pos,
                "componentType": 5126,
                "count": len(pos),
                "type": "VEC3",
                "min": [float(v) for v in pos.min(axis=0)],
                "max": [float(v) for v in pos.max(axis=0)],
            }
        )

        bv_nrm = add_buffer(nrm.tobytes(), 34962)
        acc_nrm = len(accessors)
        accessors.append(
            {
                "bufferView": bv_nrm,
                "componentType": 5126,
                "count": len(nrm),
                "type": "VEC3",
            }
        )

        bv_uv = add_buffer(uv.tobytes(), 34962)
        acc_uv = len(accessors)
        accessors.append(
            {
                "bufferView": bv_uv,
                "componentType": 5126,
                "count": len(uv),
                "type": "VEC2",
            }
        )

        bv_idx = add_buffer(idx.tobytes(), 34963)
        acc_idx = len(accessors)
        accessors.append(
            {
                "bufferView": bv_idx,
                "componentType": 5125,
                "count": len(idx),
                "type": "SCALAR",
                "min": [int(idx.min())],
                "max": [int(idx.max())],
            }
        )

        gltf_prims.append(
            {
                "attributes": {
                    "POSITION": acc_pos,
                    "NORMAL": acc_nrm,
                    "TEXCOORD_0": acc_uv,
                },
                "indices": acc_idx,
                "material": prim["material"],
            }
        )

    bin_blob = b"".join(bin_chunks)
    gltf: dict[str, Any] = {
        "asset": {"version": "2.0", "generator": "inventory_drone build_models.py"},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": [{"mesh": 0, "name": mesh_name}],
        "meshes": [{"name": mesh_name, "primitives": gltf_prims}],
        "materials": materials,
        "buffers": [{"byteLength": len(bin_blob)}],
        "bufferViews": buffer_views,
        "accessors": accessors,
    }
    json_bytes = json.dumps(gltf, separators=(",", ":")).encode("utf-8")
    json_pad = (4 - (len(json_bytes) % 4)) % 4
    json_bytes += b" " * json_pad

    total_len = 12 + 8 + len(json_bytes) + 8 + len(bin_blob)
    header = struct.pack("<4sII", b"glTF", 2, total_len)
    chunk0 = struct.pack("<I4s", len(json_bytes), b"JSON") + json_bytes
    chunk1 = struct.pack("<I4s", len(bin_blob), b"BIN\x00") + bin_blob

    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(header + chunk0 + chunk1)


def build_pallet(path: Path) -> None:
    """1.05 x 0.145 x 1.00 m wooden euro-pallet."""
    w, h, d = 1.05, 0.145, 1.00
    board_t = 0.022
    block_h = h - 2 * board_t
    parts: list[tuple[float, float, float, float, float, float, float]] = []

    # 7 top deck boards spanning X
    for i in range(7):
        z = -d / 2.0 + 0.06 + i * ((d - 0.12) / 6.0)
        parts.append((0.0, h - board_t / 2.0, z, w, board_t, 0.10, 0.0))

    # 3 bottom runner boards spanning Z
    for x in (-w / 2.0 + 0.06, 0.0, w / 2.0 - 0.06):
        parts.append((x, board_t / 2.0, 0.0, 0.11, board_t, d, 0.0))

    # 9 support blocks
    for x in (-w / 2.0 + 0.06, 0.0, w / 2.0 - 0.06):
        for z in (-d / 2.0 + 0.065, 0.0, d / 2.0 - 0.065):
            parts.append((x, board_t + block_h / 2.0, z, 0.11, block_h, 0.13, 0.0))

    pos, nrm, uv, idx = _merge_boxes(parts)
    materials = [
        {
            "name": "PalletWood",
            "pbrMetallicRoughness": {
                "baseColorFactor": [0.64, 0.50, 0.34, 1.0],
                "metallicFactor": 0.0,
                "roughnessFactor": 0.88,
            },
        }
    ]
    _write_glb(
        path,
        [{"positions": pos, "normals": nrm, "uvs": uv, "indices": idx, "material": 0}],
        materials,
        "EuroPallet",
    )


def build_box(path: Path) -> None:
    """0.76 x 0.68 x 0.68 m uniform craft corrugated box with tape and front label."""
    w, h, d = 0.76, 0.68, 0.68
    pos_b, nrm_b, uv_b, idx_b = _box_mesh(0.0, h / 2.0, 0.0, w, h, d)
    # Packing tape strip across top seam & slight wrap down front/back
    pos_t, nrm_t, uv_t, idx_t = _merge_boxes(
        [
            (0.0, h + 0.002, 0.0, 0.065, 0.004, d + 0.004, 0.0),
            (0.0, h - 0.05, d / 2.0 + 0.002, 0.065, 0.10, 0.004, 0.0),
            (0.0, h - 0.05, -d / 2.0 - 0.002, 0.065, 0.10, 0.004, 0.0),
        ]
    )
    # White shipping / SKU QR label plate on front (+Z) face
    pos_l, nrm_l, uv_l, idx_l = _box_mesh(0.0, 0.24, d / 2.0 + 0.003, 0.205, 0.16, 0.003)

    materials = [
        {
            "name": "KraftCardboard",
            "pbrMetallicRoughness": {
                "baseColorFactor": [0.74, 0.58, 0.40, 1.0],
                "metallicFactor": 0.0,
                "roughnessFactor": 0.86,
            },
        },
        {
            "name": "PackingTape",
            "pbrMetallicRoughness": {
                "baseColorFactor": [0.58, 0.44, 0.29, 1.0],
                "metallicFactor": 0.0,
                "roughnessFactor": 0.48,
            },
        },
        {
            "name": "ShippingLabel",
            "pbrMetallicRoughness": {
                "baseColorFactor": [0.95, 0.95, 0.94, 1.0],
                "metallicFactor": 0.0,
                "roughnessFactor": 0.65,
            },
        },
    ]
    _write_glb(
        path,
        [
            {"positions": pos_b, "normals": nrm_b, "uvs": uv_b, "indices": idx_b, "material": 0},
            {"positions": pos_t, "normals": nrm_t, "uvs": uv_t, "indices": idx_t, "material": 1},
            {"positions": pos_l, "normals": nrm_l, "uvs": uv_l, "indices": idx_l, "material": 2},
        ],
        materials,
        "WarehouseBox",
    )


def build_rack_upright(path: Path) -> None:
    """0.084 x 5.85 x 1.04 m steel rack end-frame with Z-bracing and safety guards."""
    depth = 1.04
    height = 5.85
    steel_parts: list[tuple[float, float, float, float, float, float, float]] = []
    guard_parts: list[tuple[float, float, float, float, float, float, float]] = []

    for z_off in (-depth / 2.0 + 0.045, depth / 2.0 - 0.045):
        steel_parts.append((0.0, height / 2.0, z_off, 0.084, height, 0.085, 0.0))
        steel_parts.append((0.0, 0.012, z_off, 0.16, 0.024, 0.16, 0.0))
        guard_parts.append((0.0, 0.16, z_off, 0.112, 0.32, 0.112, 0.0))

    run_d = depth - 0.17
    diag_len = math.hypot(run_d, 0.90)
    angle = math.atan2(0.90, run_d)
    for k in range(6):
        y = 0.67 + 0.90 * k
        rot = angle if k % 2 == 0 else -angle
        steel_parts.append((0.0, y, 0.0, 0.042, 0.045, diag_len, rot))

    pos_s, nrm_s, uv_s, idx_s = _merge_boxes(steel_parts)
    pos_g, nrm_g, uv_g, idx_g = _merge_boxes(guard_parts)

    materials = [
        {
            "name": "DarkPaintedSteel",
            "pbrMetallicRoughness": {
                "baseColorFactor": [0.20, 0.24, 0.29, 1.0],
                "metallicFactor": 0.65,
                "roughnessFactor": 0.42,
            },
        },
        {
            "name": "SafetyYellowSteel",
            "pbrMetallicRoughness": {
                "baseColorFactor": [0.89, 0.67, 0.13, 1.0],
                "metallicFactor": 0.25,
                "roughnessFactor": 0.45,
            },
        },
    ]
    _write_glb(
        path,
        [
            {"positions": pos_s, "normals": nrm_s, "uvs": uv_s, "indices": idx_s, "material": 0},
            {"positions": pos_g, "normals": nrm_g, "uvs": uv_g, "indices": idx_g, "material": 1},
        ],
        materials,
        "RackUprightFrame",
    )


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    build_pallet(OUT_DIR / "pallet.glb")
    build_box(OUT_DIR / "box.glb")
    build_rack_upright(OUT_DIR / "rack_upright.glb")
    for name in ("pallet.glb", "box.glb", "rack_upright.glb"):
        p = OUT_DIR / name
        print(f"Built {p} ({p.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
