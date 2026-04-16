#!/usr/bin/env python3
"""Generates simulation/models/drone_icon/drone_icon_embed.dae — a self-
contained Collada 1.4.1 file with the PNG texture base64-embedded into
<library_images><image><init_from>. This bypasses RViz2/Ogre's external
resource resolver entirely.
"""
from __future__ import annotations

import base64
from pathlib import Path

HERE = Path("/mnt/c/CORTEXIS/Drone_new_method/simulation/models/drone_icon")
PNG = HERE / "drone_icon.png"
OUT = HERE / "drone_icon_embed.dae"

b64 = base64.b64encode(PNG.read_bytes()).decode("ascii")
data_uri = f"data:image/png;base64,{b64}"

dae = f"""<?xml version="1.0" encoding="UTF-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset>
    <unit name="meter" meter="1"/>
    <up_axis>Z_UP</up_axis>
  </asset>
  <library_images>
    <image id="drone_tex" name="drone_tex">
      <init_from>{data_uri}</init_from>
    </image>
  </library_images>
  <library_effects>
    <effect id="drone_fx">
      <profile_COMMON>
        <newparam sid="drone_surf">
          <surface type="2D"><init_from>drone_tex</init_from></surface>
        </newparam>
        <newparam sid="drone_samp">
          <sampler2D><source>drone_surf</source></sampler2D>
        </newparam>
        <technique sid="common">
          <lambert>
            <emission><color>0 0 0 1</color></emission>
            <diffuse><texture texture="drone_samp" texcoord="UVSET0"/></diffuse>
            <transparent opaque="A_ONE"><texture texture="drone_samp" texcoord="UVSET0"/></transparent>
            <transparency><float>1.0</float></transparency>
          </lambert>
        </technique>
      </profile_COMMON>
    </effect>
  </library_effects>
  <library_materials>
    <material id="drone_mat" name="drone_mat">
      <instance_effect url="#drone_fx"/>
    </material>
  </library_materials>
  <library_geometries>
    <geometry id="quad" name="quad">
      <mesh>
        <source id="quad-pos">
          <float_array id="quad-pos-a" count="12">-0.5 -0.5 0  0.5 -0.5 0  0.5 0.5 0  -0.5 0.5 0</float_array>
          <technique_common>
            <accessor source="#quad-pos-a" count="4" stride="3">
              <param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>
            </accessor>
          </technique_common>
        </source>
        <source id="quad-norm">
          <float_array id="quad-norm-a" count="12">0 0 1  0 0 1  0 0 1  0 0 1</float_array>
          <technique_common>
            <accessor source="#quad-norm-a" count="4" stride="3">
              <param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>
            </accessor>
          </technique_common>
        </source>
        <source id="quad-uv">
          <float_array id="quad-uv-a" count="8">0 0  1 0  1 1  0 1</float_array>
          <technique_common>
            <accessor source="#quad-uv-a" count="4" stride="2">
              <param name="S" type="float"/><param name="T" type="float"/>
            </accessor>
          </technique_common>
        </source>
        <vertices id="quad-v">
          <input semantic="POSITION" source="#quad-pos"/>
          <input semantic="NORMAL"   source="#quad-norm"/>
        </vertices>
        <triangles material="drone" count="2">
          <input semantic="VERTEX"   source="#quad-v"  offset="0"/>
          <input semantic="TEXCOORD" source="#quad-uv" offset="1" set="0"/>
          <p>0 0  1 1  2 2   0 0  2 2  3 3</p>
        </triangles>
      </mesh>
    </geometry>
  </library_geometries>
  <library_visual_scenes>
    <visual_scene id="scene">
      <node id="drone_icon_node">
        <instance_geometry url="#quad">
          <bind_material>
            <technique_common>
              <instance_material symbol="drone" target="#drone_mat">
                <bind_vertex_input semantic="UVSET0" input_semantic="TEXCOORD" input_set="0"/>
              </instance_material>
            </technique_common>
          </bind_material>
        </instance_geometry>
      </node>
    </visual_scene>
  </library_visual_scenes>
  <scene><instance_visual_scene url="#scene"/></scene>
</COLLADA>
"""

OUT.write_text(dae, encoding="utf-8")
print(f"wrote {OUT} ({OUT.stat().st_size} bytes, PNG {len(b64)//1024}KB embedded)")
