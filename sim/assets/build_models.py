#!/usr/bin/env python3
"""Генератор SDF-моделей двухсторонних стеллажей (`warehouse_rack_left`, `warehouse_rack_right`),
ArUco-площадки (`aruco_pad`) и калибровочного стенда (`calibration_stand`).

Координаты и размеры всех 96 QR-этикеток (2 стороны × 3 секции × 4 яруса × 2 паллетоместа, 0 Code128)
и посадочного ArUco-маркера берутся строго из `sim/assets/labels_manifest.json`.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any

SIM_DIR = Path(__file__).resolve().parents[1]
MANIFEST_PATH = SIM_DIR / "assets" / "labels_manifest.json"
MODELS_DIR = SIM_DIR / "models"

HALF_PI = math.pi / 2.0
PI = math.pi


def _model_config(name: str, description: str) -> str:
    return f"""<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <author>
    <name>inventory_drone</name>
  </author>
  <description>{description}</description>
</model>
"""


def _label_visual(
    name: str,
    x: float,
    y: float,
    z: float,
    w_m: float,
    h_m: float,
    tex_rel: str,
    roll: float,
    pitch: float,
    yaw: float,
) -> str:
    """Плоский визуал этикетки с матовым PBR-материалом (без бликов)."""
    return f"""      <visual name="{name}">
        <pose>{x:.5f} {y:.5f} {z:.5f} {roll:.7f} {pitch:.7f} {yaw:.7f}</pose>
        <cast_shadows>false</cast_shadows>
        <geometry>
          <plane>
            <normal>0 0 1</normal>
            <size>{w_m:.5f} {h_m:.5f}</size>
          </plane>
        </geometry>
        <material>
          <ambient>1.0 1.0 1.0 1</ambient>
          <diffuse>1.0 1.0 1.0 1</diffuse>
          <specular>0.01 0.01 0.01 1</specular>
          <pbr>
            <metal>
              <albedo_map>{tex_rel}</albedo_map>
              <roughness>0.96</roughness>
              <metalness>0.0</metalness>
            </metal>
          </pbr>
        </material>
      </visual>"""


def _box_visual_and_collision(
    name: str,
    x: float,
    y: float,
    z: float,
    sx: float,
    sy: float,
    sz: float,
    rgba: tuple[float, float, float, float],
    with_collision: bool = True,
) -> str:
    r, g, b, a = rgba
    col = ""
    if with_collision:
        col = f"""      <collision name="{name}_col">
        <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>
        <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
      </collision>\n"""
    vis = f"""      <visual name="{name}_vis">
        <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>
        <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
        <material>
          <ambient>{r:.3f} {g:.3f} {b:.3f} {a:.3f}</ambient>
          <diffuse>{r:.3f} {g:.3f} {b:.3f} {a:.3f}</diffuse>
          <specular>0.08 0.08 0.08 1</specular>
        </material>
      </visual>"""
    return col + vis


def build_corridor_rack(manifest: dict[str, Any], side: str) -> int:
    """Собрать 3-секционный стеллаж стороны коридора (`L` -> нормаль -Y, `R` -> нормаль +Y)."""
    assert side in ("L", "R")
    model_name = "warehouse_rack_left" if side == "L" else "warehouse_rack_right"
    depth_sign = +1.0 if side == "L" else -1.0
    # Левый стеллаж (нормаль -Y, текстура вправо +X, вверх +Z): roll=+pi/2, yaw=0
    # Правый стеллаж (нормаль +Y, текстура вправо -X, вверх +Z): roll=+pi/2, yaw=pi
    label_roll = HALF_PI
    label_pitch = 0.0
    label_yaw = 0.0 if side == "L" else PI

    side_items = [item for item in manifest["shelf"] if item.get("side") == side]
    rack_dir = MODELS_DIR / model_name
    rack_dir.mkdir(parents=True, exist_ok=True)
    (rack_dir / "model.config").write_text(
        _model_config(
            model_name,
            f"3-bay corridor warehouse rack (side {side}, {len(side_items)} QR labels, 0 Code128)",
        ),
        encoding="utf-8",
    )

    parts: list[str] = []
    depth = 0.85
    bay_w = float(manifest.get("grid_scheme", {}).get("bay_width_m", 1.60))
    total_h = 2.65
    steel_blue = (0.16, 0.28, 0.48, 1.0)
    beam_orange = (0.82, 0.36, 0.10, 1.0)
    shelf_deck = (0.58, 0.56, 0.52, 1.0)
    cardboard_a = (0.64, 0.50, 0.34, 1.0)
    cardboard_b = (0.56, 0.43, 0.29, 1.0)
    fascia_gray = (0.84, 0.84, 0.84, 1.0)

    # 4 вертикальные стойки вдоль оси X (образуют 3 секции: [-2.4,-0.8], [-0.8,+0.8], [+0.8,+2.4])
    upright_xs = (-1.5 * bay_w, -0.5 * bay_w, 0.5 * bay_w, 1.5 * bay_w)
    for idx, ux in enumerate(upright_xs):
        parts.append(
            _box_visual_and_collision(
                f"upright_front_{idx}",
                ux,
                depth_sign * 0.03,
                total_h / 2.0,
                0.06,
                0.06,
                total_h,
                steel_blue,
            )
        )
        parts.append(
            _box_visual_and_collision(
                f"upright_back_{idx}",
                ux,
                depth_sign * (depth - 0.03),
                total_h / 2.0,
                0.06,
                0.06,
                total_h,
                steel_blue,
            )
        )

    shelves_m = sorted({float(item["shelf_height_m"]) for item in side_items})
    bay_centers = (-bay_w, 0.0, +bay_w)
    for sec_idx, bx in enumerate(bay_centers, start=1):
        for s_idx, sh in enumerate(shelves_m, start=1):
            beam_z = sh - 0.125
            parts.append(
                _box_visual_and_collision(
                    f"beam_s{sec_idx}_t{s_idx}",
                    bx,
                    depth_sign * 0.030,
                    beam_z,
                    bay_w - 0.06,
                    0.05,
                    0.06,
                    beam_orange,
                )
            )
            parts.append(
                _box_visual_and_collision(
                    f"deck_s{sec_idx}_t{s_idx}",
                    bx,
                    depth_sign * (depth / 2.0),
                    beam_z + 0.015,
                    bay_w - 0.08,
                    depth - 0.08,
                    0.03,
                    shelf_deck,
                )
            )
            # Светлая панель под два QR паллетомест (передняя кромка строго y_local = 0.0)
            parts.append(
                _box_visual_and_collision(
                    f"fascia_s{sec_idx}_t{s_idx}",
                    bx,
                    depth_sign * 0.008,
                    sh - 0.140,
                    1.20,
                    0.016,
                    0.165,
                    fascia_gray,
                )
            )
            # Два картонных короба на полке (передняя грань |y| = 0.025 м, z = sh + 0.085 м)
            box_h = 0.30
            box_z = sh + 0.085
            parts.append(
                _box_visual_and_collision(
                    f"cargo_p1_s{sec_idx}_t{s_idx}",
                    bx - 0.35,
                    depth_sign * 0.365,
                    box_z,
                    0.66,
                    0.68,
                    box_h,
                    cardboard_a if (sec_idx + s_idx) % 2 == 0 else cardboard_b,
                )
            )
            parts.append(
                _box_visual_and_collision(
                    f"cargo_p2_s{sec_idx}_t{s_idx}",
                    bx + 0.35,
                    depth_sign * 0.365,
                    box_z,
                    0.66,
                    0.68,
                    box_h,
                    cardboard_b if (sec_idx + s_idx) % 2 == 0 else cardboard_a,
                )
            )

    # Задняя стенка за стеллажом (стабильное отражение боковых дальномеров)
    parts.append(
        _box_visual_and_collision(
            "rack_back_panel",
            0.0,
            depth_sign * (depth + 0.02),
            total_h / 2.0,
            3 * bay_w,
            0.02,
            total_h,
            (0.42, 0.44, 0.47, 1.0),
        )
    )
    # Нижний паллетный цоколь
    for sec_idx, bx in enumerate(bay_centers, start=1):
        parts.append(
            _box_visual_and_collision(
                f"base_pallet_s{sec_idx}",
                bx,
                depth_sign * 0.38,
                0.13,
                bay_w - 0.14,
                0.72,
                0.26,
                (0.55, 0.45, 0.32, 1.0),
            )
        )

    # Все 48 QR-этикеток этой стороны (24 ячеек + 24 коробок, 0 Code128)
    for item in side_items:
        if item.get("symbology") != "QR":
            raise RuntimeError(f"На стеллаже допускаются только QR-коды, получено: {item}")
        kind = str(item["kind"])
        cell = str(item["cell"])
        val = str(item["value"])
        vis_name = f"qr_{kind}_{cell}_{val}"
        parts.append(
            _label_visual(
                vis_name,
                x=float(item["x_local_m"]),
                y=float(item["y_local_m"]),
                z=float(item["z_local_m"]),
                w_m=float(item["width_m"]),
                h_m=float(item["height_m"]),
                tex_rel=f"textures/{item['texture']}",
                roll=label_roll,
                pitch=label_pitch,
                yaw=label_yaw,
            )
        )

    sdf = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{model_name}">
    <static>true</static>
    <link name="rack_link">
{chr(10).join(parts)}
    </link>
  </model>
</sdf>
"""
    (rack_dir / "model.sdf").write_text(sdf, encoding="utf-8")
    return len(side_items)


def build_aruco_pad(manifest: dict[str, Any]) -> None:
    """Собрать плоскую посадочную ArUco-площадку на полу склада (`aruco_pad`)."""
    pad_info = manifest["aruco_pad"]
    pad_dir = MODELS_DIR / "aruco_pad"
    pad_dir.mkdir(parents=True, exist_ok=True)
    pad_size = float(pad_info["pad_size_m"])
    tex_name = str(pad_info["texture"])
    dict_name = str(pad_info["dictionary"])
    marker_id = int(pad_info["marker_id"])

    (pad_dir / "model.config").write_text(
        _model_config(
            "aruco_pad",
            f"Precision landing pad with ArUco {dict_name} ID={marker_id} ({pad_info['marker_size_m']} m)",
        ),
        encoding="utf-8",
    )

    sdf = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="aruco_pad">
    <static>true</static>
    <link name="pad_link">
      <collision name="pad_col">
        <pose>0 0 0.002 0 0 0</pose>
        <geometry>
          <box><size>{pad_size:.4f} {pad_size:.4f} 0.004</size></box>
        </geometry>
      </collision>
      <visual name="pad_vis">
        <pose>0 0 0.0045 0 0 0</pose>
        <cast_shadows>false</cast_shadows>
        <geometry>
          <plane>
            <normal>0 0 1</normal>
            <size>{pad_size:.4f} {pad_size:.4f}</size>
          </plane>
        </geometry>
        <material>
          <ambient>1.0 1.0 1.0 1</ambient>
          <diffuse>1.0 1.0 1.0 1</diffuse>
          <specular>0.01 0.01 0.01 1</specular>
          <pbr>
            <metal>
              <albedo_map>textures/{tex_name}</albedo_map>
              <roughness>0.96</roughness>
              <metalness>0.0</metalness>
            </metal>
          </pbr>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""
    (pad_dir / "model.sdf").write_text(sdf, encoding="utf-8")


def build_calibration_stand(manifest: dict[str, Any]) -> None:
    """Собрать калибровочный стенд с этикетками `ladder.pdf` (Э0.4)."""
    stand_dir = MODELS_DIR / "calibration_stand"
    stand_dir.mkdir(parents=True, exist_ok=True)
    (stand_dir / "model.config").write_text(
        _model_config(
            "calibration_stand",
            "Calibration stand with ladder.pdf QR (80/120/150 mm) and Code128 (1.0/1.5/2.5 mm)",
        ),
        encoding="utf-8",
    )

    parts: list[str] = [
        _box_visual_and_collision(
            "stand_board", 0.02, 0.0, 1.15, 0.04, 1.20, 1.60, (0.86, 0.86, 0.84, 1.0)
        ),
        _box_visual_and_collision(
            "stand_leg_l", 0.06, 0.50, 0.18, 0.35, 0.06, 0.36, (0.28, 0.28, 0.30, 1.0)
        ),
        _box_visual_and_collision(
            "stand_leg_r", 0.06, -0.50, 0.18, 0.35, 0.06, 0.36, (0.28, 0.28, 0.30, 1.0)
        ),
    ]

    qr_items = [x for x in manifest.get("ladder", []) if x["symbology"] == "QR"]
    c128_items = [x for x in manifest.get("ladder", []) if x["symbology"] == "Code128"]
    ys_qr = (0.34, 0.0, -0.36)
    ys_c128 = (0.34, 0.0, -0.34)

    for idx, item in enumerate(qr_items[:3]):
        parts.append(
            _label_visual(
                f"ladder_qr_{idx + 1}",
                x=-0.002,
                y=ys_qr[idx],
                z=1.42,
                w_m=float(item["width_m"]),
                h_m=float(item["height_m"]),
                tex_rel=f"textures/{item['texture']}",
                roll=HALF_PI,
                pitch=0.0,
                yaw=-HALF_PI,
            )
        )
    for idx, item in enumerate(c128_items[:3]):
        parts.append(
            _label_visual(
                f"ladder_c128_{idx + 1}",
                x=-0.002,
                y=ys_c128[idx],
                z=0.92,
                w_m=float(item["width_m"]),
                h_m=float(item["height_m"]),
                tex_rel=f"textures/{item['texture']}",
                roll=HALF_PI,
                pitch=0.0,
                yaw=-HALF_PI,
            )
        )

    sdf = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="calibration_stand">
    <static>true</static>
    <link name="stand_link">
{chr(10).join(parts)}
    </link>
  </model>
</sdf>
"""
    (stand_dir / "model.sdf").write_text(sdf, encoding="utf-8")


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="replace")
    manifest = json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))
    n_left = build_corridor_rack(manifest, "L")
    n_right = build_corridor_rack(manifest, "R")
    build_aruco_pad(manifest)
    if manifest.get("ladder"):
        build_calibration_stand(manifest)
    print(
        f"OK: generated warehouse_rack_left ({n_left} QR) + warehouse_rack_right ({n_right} QR), "
        f"aruco_pad (ID={manifest['aruco_pad']['marker_id']}), "
        f"calibration_stand ({len(manifest.get('ladder', []))} labels)"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
