#!/usr/bin/env python3
"""Генератор SDF-моделей стеллажа (`warehouse_rack`) и стенда (`calibration_stand`) из labels_manifest.json.

Размеры каждой этикетки берутся строго в метрах из `sim/assets/labels_manifest.json`,
созданного `sim/assets/generate_textures.py` из реальных `real/print/sheets.yaml` / `shelf.pdf` / `ladder.pdf`.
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
    roll: float = HALF_PI,
    pitch: float = 0.0,
    yaw: float = -HALF_PI,
) -> str:
    """Плоский визуал этикетки с матовым PBR-материалом (без бликов), нормаль смотрит вдоль -X."""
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


def build_warehouse_rack(manifest: dict[str, Any]) -> None:
    """Собрать 3-секционный складской стеллаж: центр — тестовая колонка 1 (16 реальных кодов)."""
    rack_dir = MODELS_DIR / "warehouse_rack"
    rack_dir.mkdir(parents=True, exist_ok=True)
    (rack_dir / "model.config").write_text(
        _model_config(
            "warehouse_rack",
            "3-bay warehouse rack with real shelf.pdf QR/Code128 labels on column 1 (0.5..2.0 m)",
        ),
        encoding="utf-8",
    )

    parts: list[str] = []
    # Локальная система стеллажа: передняя кромка балок и этикеток находится при x = 0.0 (нормаль -X),
    # глубина стеллажа уходит в +X (0.0 .. 0.85 м).
    depth = 0.85
    bay_w = 1.60
    total_h = 2.65
    steel_blue = (0.16, 0.28, 0.48, 1.0)
    beam_orange = (0.82, 0.36, 0.10, 1.0)
    shelf_deck = (0.58, 0.56, 0.52, 1.0)
    cardboard_a = (0.64, 0.50, 0.34, 1.0)
    cardboard_b = (0.56, 0.43, 0.29, 1.0)
    fascia_gray = (0.76, 0.76, 0.76, 1.0)

    # 4 вертикальные рамы (образуют 3 секции: y in [-2.4,-0.8], [-0.8,+0.8], [+0.8,+2.4])
    upright_ys = (-1.5 * bay_w, -0.5 * bay_w, 0.5 * bay_w, 1.5 * bay_w)
    for idx, uy in enumerate(upright_ys):
        parts.append(
            _box_visual_and_collision(
                f"upright_front_{idx}", 0.03, uy, total_h / 2.0, 0.06, 0.06, total_h, steel_blue
            )
        )
        parts.append(
            _box_visual_and_collision(
                f"upright_back_{idx}", depth - 0.03, uy, total_h / 2.0, 0.06, 0.06, total_h, steel_blue
            )
        )

    # Ярусы из manifests (0.5, 1.0, 1.5, 2.0 м)
    shelves_m = sorted({float(item["shelf_height_m"]) for item in manifest["shelf"]})
    bay_centers = (-bay_w, 0.0, bay_w)
    for b_idx, by in enumerate(bay_centers):
        for s_idx, sh in enumerate(shelves_m, start=1):
            # Несущая полка (чуть ниже центра этикетки, чтобы этикетка сидела на передней панели полки/короба)
            beam_z = sh - 0.115
            parts.append(
                _box_visual_and_collision(
                    f"beam_b{b_idx}_s{s_idx}",
                    0.035,
                    by,
                    beam_z,
                    0.05,
                    bay_w - 0.06,
                    0.06,
                    beam_orange,
                )
            )
            parts.append(
                _box_visual_and_collision(
                    f"deck_b{b_idx}_s{s_idx}",
                    depth / 2.0,
                    by,
                    beam_z,
                    depth - 0.08,
                    bay_w - 0.08,
                    0.03,
                    shelf_deck,
                )
            )
            # Короба на полках — дают реалистичную отражающую поверхность для TF-Luna (x >= 0.03 м)
            box_h = 0.34
            box_z = beam_z + 0.015 + box_h / 2.0
            parts.append(
                _box_visual_and_collision(
                    f"cargo_left_b{b_idx}_s{s_idx}",
                    0.38,
                    by + 0.34,
                    box_z,
                    0.68,
                    0.62,
                    box_h,
                    cardboard_a if (b_idx + s_idx) % 2 == 0 else cardboard_b,
                )
            )
            parts.append(
                _box_visual_and_collision(
                    f"cargo_right_b{b_idx}_s{s_idx}",
                    0.38,
                    by - 0.34,
                    box_z,
                    0.68,
                    0.62,
                    box_h,
                    cardboard_b if (b_idx + s_idx) % 2 == 0 else cardboard_a,
                )
            )
            # Светло-серая передняя панель под этикетки на центральной колонке 1 (b_idx == 1)
            if b_idx == 1:
                parts.append(
                    _box_visual_and_collision(
                        f"fascia_c01_s{s_idx}",
                        0.008,
                        by,
                        sh,
                        0.016,
                        1.15,
                        0.23,
                        fascia_gray,
                    )
                )

    # Задняя стенка за стеллажом (чтобы луч TF-Luna не уходил в пустоту при промахе между коробами)
    parts.append(
        _box_visual_and_collision(
            "rack_back_panel", depth + 0.02, 0.0, total_h / 2.0, 0.02, 3 * bay_w, total_h, (0.42, 0.44, 0.47, 1.0)
        )
    )
    # Нижний паллетный цоколь на полу под 1-м ярусом (z = 0..0.37 м), чтобы TF-Luna видел ~1.5 м на старте
    for b_idx, by in enumerate(bay_centers):
        parts.append(
            _box_visual_and_collision(
                f"base_pallet_b{b_idx}",
                0.38,
                by,
                0.18,
                0.72,
                bay_w - 0.14,
                0.36,
                (0.55, 0.45, 0.32, 1.0),
            )
        )

    # Раскладка 16 реальных этикеток на колонке 1 (центр y = 0.0, передняя плоскость x = -0.002 м)
    # Позиция 1 (слева от камеры: y > 0): QR @ y=+0.34, Code128 @ y=+0.15
    # Позиция 2 (справа от камеры: y < 0): QR @ y=-0.15, Code128 @ y=-0.34
    y_map = {
        (1, "QR"): +0.34,
        (1, "Code128"): +0.15,
        (2, "QR"): -0.15,
        (2, "Code128"): -0.34,
    }
    for item in manifest["shelf"]:
        pos = int(item["position"])
        sym = str(item["symbology"])
        sh_idx = int(item["shelf"])
        sh_h = float(item["shelf_height_m"])
        y = y_map[(pos, sym)]
        vis_name = f"label_c{item['column']:02d}_s{sh_idx}_p{pos}_{sym.lower()}"
        parts.append(
            _label_visual(
                vis_name,
                x=-0.002,
                y=y,
                z=sh_h,
                w_m=float(item["width_m"]),
                h_m=float(item["height_m"]),
                tex_rel=f"textures/{item['texture']}",
            )
        )

    sdf = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="warehouse_rack">
    <static>true</static>
    <link name="rack_link">
{chr(10).join(parts)}
    </link>
  </model>
</sdf>
"""
    (rack_dir / "model.sdf").write_text(sdf, encoding="utf-8")


def build_calibration_stand(manifest: dict[str, Any]) -> None:
    """Собрать калибровочный стенд с 6 реальными этикетками `ladder.pdf` (Э0.4)."""
    stand_dir = MODELS_DIR / "calibration_stand"
    stand_dir.mkdir(parents=True, exist_ok=True)
    (stand_dir / "model.config").write_text(
        _model_config(
            "calibration_stand",
            "Calibration stand with ladder.pdf QR (80/120/150 mm) and Code128 (1.0/1.5/2.5 mm)",
        ),
        encoding="utf-8",
    )

    parts: list[str] = []
    # Щит 1.2 м × 1.6 м, центр на высоте 1.15 м
    parts.append(
        _box_visual_and_collision(
            "stand_board", 0.02, 0.0, 1.15, 0.04, 1.20, 1.60, (0.86, 0.86, 0.84, 1.0)
        )
    )
    parts.append(
        _box_visual_and_collision(
            "stand_leg_l", 0.06, 0.50, 0.18, 0.35, 0.06, 0.36, (0.28, 0.28, 0.30, 1.0)
        )
    )
    parts.append(
        _box_visual_and_collision(
            "stand_leg_r", 0.06, -0.50, 0.18, 0.35, 0.06, 0.36, (0.28, 0.28, 0.30, 1.0)
        )
    )

    qr_items = [x for x in manifest["ladder"] if x["symbology"] == "QR"]
    c128_items = [x for x in manifest["ladder"] if x["symbology"] == "Code128"]
    ys_qr = (0.34, 0.0, -0.36)
    ys_c128 = (0.34, 0.0, -0.34)

    for idx, item in enumerate(qr_items):
        parts.append(
            _label_visual(
                f"ladder_qr_{idx+1}",
                x=-0.002,
                y=ys_qr[idx],
                z=1.42,
                w_m=float(item["width_m"]),
                h_m=float(item["height_m"]),
                tex_rel=f"textures/{item['texture']}",
            )
        )
    for idx, item in enumerate(c128_items):
        parts.append(
            _label_visual(
                f"ladder_c128_{idx+1}",
                x=-0.002,
                y=ys_c128[idx],
                z=0.92,
                w_m=float(item["width_m"]),
                h_m=float(item["height_m"]),
                tex_rel=f"textures/{item['texture']}",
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
    build_warehouse_rack(manifest)
    build_calibration_stand(manifest)
    print(
        f"OK: generated warehouse_rack ({len(manifest['shelf'])} labels) and "
        f"calibration_stand ({len(manifest['ladder'])} labels)"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
