#!/usr/bin/env python3
"""Generates a proper Collada 1.4.1 via pycollada — 1x1 m quad referencing
drone_icon.png (relative path, both files live in install/drone_bringup/share).
Pycollada produces a file whose structure RViz2's Ogre Collada loader is
known to parse correctly.
"""
from pathlib import Path
import numpy as np
import collada
from collada import source, geometry, material, scene

HERE = Path("/mnt/c/CORTEXIS/Drone_new_method/install/drone_bringup/share/drone_bringup/drone_icon")
OUT = HERE / "drone_icon.dae"

mesh = collada.Collada()

image = material.CImage("drone_tex", "drone_icon.png")
surface = material.Surface("drone_surf", image)
sampler = material.Sampler2D("drone_samp", surface)
map_tex = material.Map(sampler, "UVSET0")

effect = material.Effect(
    "drone_fx",
    [surface, sampler],
    "lambert",
    emission=(0, 0, 0, 1),
    diffuse=map_tex,
    transparent=map_tex,
    transparency=1.0,
)
mat = material.Material("drone_mat", "drone_mat", effect)
mesh.effects.append(effect)
mesh.materials.append(mat)
mesh.images.append(image)

vert_src = source.FloatSource(
    "quad-pos", np.array([-0.5, -0.5, 0, 0.5, -0.5, 0, 0.5, 0.5, 0, -0.5, 0.5, 0]), ("X", "Y", "Z")
)
norm_src = source.FloatSource(
    "quad-norm", np.array([0, 0, 1] * 4), ("X", "Y", "Z")
)
uv_src = source.FloatSource(
    "quad-uv", np.array([0, 0, 1, 0, 1, 1, 0, 1]), ("S", "T")
)

geom = geometry.Geometry(mesh, "quad", "quad", [vert_src, norm_src, uv_src])
input_list = source.InputList()
input_list.addInput(0, "VERTEX",   "#quad-pos")
input_list.addInput(0, "NORMAL",   "#quad-norm")
input_list.addInput(1, "TEXCOORD", "#quad-uv", "0")

indices = np.array([0, 0, 1, 1, 2, 2,   0, 0, 2, 2, 3, 3])
triset = geom.createTriangleSet(indices, input_list, "drone")
geom.primitives.append(triset)
mesh.geometries.append(geom)

matnode = scene.MaterialNode("drone", mat, inputs=[("UVSET0", "TEXCOORD", "0")])
geomnode = scene.GeometryNode(geom, [matnode])
node = scene.Node("drone_icon_node", children=[geomnode])
myscene = scene.Scene("scene", [node])
mesh.scenes.append(myscene)
mesh.scene = myscene

mesh.write(OUT.as_posix())
print(f"wrote {OUT}")
