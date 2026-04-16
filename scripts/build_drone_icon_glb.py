#!/usr/bin/env python3
"""Bakes simulation/models/drone_icon/drone_icon.png into a self-contained
glTF 2.0 binary (.glb) so RViz2/Ogre/Assimp can render the icon without any
external-file path resolution (the PNG is embedded inside the GLB).

Run once — produces drone_icon.glb next to the PNG.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
import trimesh
from PIL import Image

HERE = Path("/mnt/c/CORTEXIS/Drone_new_method/simulation/models/drone_icon")
PNG = HERE / "drone_icon.png"
OUT = HERE / "drone_icon.glb"


def main() -> None:
    img = Image.open(PNG).convert("RGBA")

    # Horizontal 1x1 m quad centered at origin, facing +Z.
    vertices = np.array(
        [
            [-0.5, -0.5, 0.0],
            [0.5, -0.5, 0.0],
            [0.5, 0.5, 0.0],
            [-0.5, 0.5, 0.0],
        ],
        dtype=np.float32,
    )
    faces = np.array([[0, 1, 2], [0, 2, 3]], dtype=np.int64)
    # UVs: OBJ/GLTF conventions differ — flip V so PNG is not upside-down.
    uv = np.array([[0.0, 1.0], [1.0, 1.0], [1.0, 0.0], [0.0, 0.0]], dtype=np.float32)

    material = trimesh.visual.material.PBRMaterial(
        name="drone_icon",
        baseColorTexture=img,
        baseColorFactor=[1.0, 1.0, 1.0, 1.0],
        alphaMode="BLEND",
        doubleSided=True,
    )
    visual = trimesh.visual.TextureVisuals(uv=uv, material=material)
    mesh = trimesh.Trimesh(vertices=vertices, faces=faces, visual=visual, process=False)

    mesh.export(OUT.as_posix())
    print(f"wrote {OUT} ({OUT.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
