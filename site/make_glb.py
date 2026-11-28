#!/usr/bin/env python3
"""Make the web copy of the robot model: site/assets/holodex.glb.

Starts from description/holodex_description/meshes/holodex_full.glb (made by build_meshes.py), decimates the
parts that are mostly hidden, drops colours (the viewer sets materials by node name) and normals (computed in the
browser with a crease angle). Needs trimesh and fast-simplification.
"""
import os
import fast_simplification as fs
import numpy as np
import trimesh

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, "description", "holodex_description", "meshes", "holodex_full.glb")
OUT = os.path.join(ROOT, "site", "assets", "holodex.glb")
KEEP = {"base_black", "base_dark_grey", "base_orange", "base_aluminium", "base_pcb_blue", "base_steel"}   # visible shell

s = trimesh.load(SRC)
out = trimesh.Scene()
for node in s.graph.nodes_geometry:
    T, g = s.graph[node]
    m = s.geometry[g].copy()
    m.apply_transform(T)
    m.merge_vertices()
    tgt = 10**9 if node in KEEP else (6000 if node.startswith("base_") else (1200 if node.startswith("wheel_") else 200))
    if len(m.faces) > tgt:
        v, f = fs.simplify(m.vertices.astype(np.float32), m.faces.astype(np.int32), target_reduction=1 - tgt / len(m.faces), agg=5)
        m = trimesh.Trimesh(v, f, process=False)
    m.visual = trimesh.visual.ColorVisuals(m)
    out.add_geometry(m, node_name=node, geom_name=node)
out.export(OUT, include_normals=False)
print(OUT, os.path.getsize(OUT) // 1024, "kB")
