#!/usr/bin/env python3
"""Build the HoloDex visual meshes used by URDF / MJCF / SDF.

Sources
  * Fusion 360 export of the original chassis (one STL per group, world mm):
      perfil, motor, eixo, encoder, tb6600, suporte_motor, para_choque (rear), front_bump (front)
    (exported by `tools/fusion_export_chassis.py` running inside Fusion).
  * CadQuery models of the Nov/2026 upgrade (hardware/upgrade-2026-11/cad):
      ACM panels, battery, electronics bay, sensors, LED strip, charge port,
      125 mm mecanum wheels and couplers.

Output (meters, base_link frame = chassis centre at wheel-axle height, FLU)
  meshes/visual/base_<material>.stl   one mesh per material for base_link
  meshes/visual/wheel_<fl|fr|rl|rr>_<material>.stl   hub/plates/coupler, wheel frame
  meshes/visual/roller.stl            one roller (axis +Z), reused 56x
  meshes/holodex_full.glb             coloured preview of the whole robot
  config/mesh_manifest.json           materials (rgba) and file list

Usage
  python3 build_meshes.py --fusion <dir with Fusion STLs> [--out <pkg dir>]
"""
import argparse, json, math, os, sys
import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
REPO = os.path.abspath(os.path.join(PKG, "..", ".."))
CAD = os.path.join(REPO, "hardware", "upgrade-2026-11", "cad")

# base_link origin in the Fusion/CAD frame (mm): centre between the 4 wheel axles, at axle height
BASE_ORIGIN_MM = np.array([217.825, 98.305, 15.32])

MATERIALS = {   # name: rgba
    "aluminium":   [0.78, 0.79, 0.81, 1.0],
    "black":       [0.06, 0.06, 0.07, 1.0],
    "dark_grey":   [0.20, 0.21, 0.23, 1.0],
    "steel":       [0.60, 0.61, 0.64, 1.0],
    "orange":      [0.95, 0.45, 0.10, 1.0],
    "pcb_green":   [0.08, 0.36, 0.19, 1.0],
    "pcb_blue":    [0.06, 0.30, 0.72, 1.0],
    "red":         [0.78, 0.12, 0.10, 1.0],
    "yellow":      [0.95, 0.80, 0.10, 1.0],
    "white":       [0.93, 0.93, 0.90, 1.0],
    "gold":        [0.85, 0.68, 0.25, 1.0],
    "led":         [0.30, 0.75, 1.00, 1.0],
    "diffuser":    [0.97, 0.98, 1.00, 0.6],
}

FUSION_GROUPS = {  # Fusion export -> material, target faces after decimation
    "perfil": ("aluminium", 9000),
    "motor": ("black", 24000),
    "eixo": ("steel", 500),
    "encoder": ("pcb_green", 8000),
    "tb6600": ("red", 20000),
    "suporte_motor": ("orange", 2600),
    "para_choque": ("dark_grey", 400),
}


def classify(rgba):
    r, g, b = rgba[:3]
    a = rgba[3] if len(rgba) > 3 else 1.0
    if a < 0.7 and min(r, g, b) > 0.8:
        return "diffuser"
    mx, mn = max(r, g, b), min(r, g, b)
    if mx - mn < 0.08:                      # greys
        if mx < 0.13: return "black"
        if mx < 0.40: return "dark_grey"
        if mx < 0.70: return "steel"
        if mx < 0.88: return "aluminium"
        return "white"
    if r > 0.8 and g > 0.6 and b < 0.4: return "yellow" if g > 0.72 else "gold"
    if r > 0.8 and 0.3 < g < 0.6: return "orange"
    if r > 0.6 and g < 0.3: return "red"
    if b > 0.6 and g > 0.55: return "led"
    if b > r and b > g: return "pcb_blue"
    if g > r and g > b: return "pcb_green"
    return "dark_grey"


def cq_to_trimesh(shape, tol=0.08, ang=0.3):
    import cadquery as cq
    vals = shape.vals() if hasattr(shape, "vals") else [shape]
    comp = vals[0] if len(vals) == 1 else cq.Compound.makeCompound(vals)
    v, f = comp.tessellate(tol, ang)
    if not f:
        return None
    return trimesh.Trimesh(np.array([(p.x, p.y, p.z) for p in v]), np.array(f), process=True)


def decimate(m, target):
    if len(m.faces) <= target:
        return m
    try:
        return m.simplify_quadric_decimation(percent=1.0 - target / len(m.faces), aggression=7)
    except Exception:
        try:
            return m.simplify_quadric_decimation(face_count=target)
        except Exception:
            return m


def front_bumper(rear, acm=3.0):
    m = rear.copy()
    R = trimesh.transformations.rotation_matrix(np.pi, [0, 0, 1], [BASE_ORIGIN_MM[0], BASE_ORIGIN_MM[1], 0])
    m.apply_transform(R)
    m.apply_translation([acm, 0, 0])
    return m


def to_base(m):
    m = m.copy()
    m.apply_translation(-BASE_ORIGIN_MM)
    m.apply_scale(0.001)
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fusion", required=True, help="dir with the Fusion STL export (mm, world frame)")
    ap.add_argument("--out", default=PKG)
    a = ap.parse_args()
    sys.path.insert(0, CAD)
    sys.argv = [sys.argv[0], os.path.join(a.out, "build")]   # upgrade.py reads OUT from argv
    import upgrade as U
    import models as M

    vis = os.path.join(a.out, "meshes", "visual")
    os.makedirs(vis, exist_ok=True)
    groups = {k: [] for k in MATERIALS}

    # ---- original chassis from Fusion
    for name, (mat, target) in FUSION_GROUPS.items():
        p = os.path.join(a.fusion, name + ".stl")
        if not os.path.exists(p):
            print("missing", p); continue
        m = trimesh.load(p)
        m.merge_vertices()
        m = decimate(m, target)
        groups[mat].append(to_base(m))
        print(f"fusion {name:14s} -> {mat:10s} {len(m.faces)} faces")
        if name == "para_choque":
            # front bumper: the design's own front_bump (exported from Fusion, already 3 mm out for the front ACM);
            # if that export is missing, fall back to the rear bumper rotated 180 deg about the vertical axis
            fp = os.path.join(a.fusion, "front_bump.stl")
            front = trimesh.load(fp) if os.path.exists(fp) else front_bumper(m)
            front.merge_vertices()
            groups[mat].append(to_base(front))
            front.export(os.path.join(REPO, "hardware", "upgrade-2026-11", "para_choque_frontal.stl"))
            print("front bumper:", "Fusion front_bump" if os.path.exists(fp) else "rotated rear bumper", front.bounds[:, 0].round(1))

    # ---- upgrade parts (CadQuery), base_link
    sources = [U.battery(), U.electronics_bay("opi"), U.sensors(), U.top_screwed_and_bottom(),
               U.side_panels(), U.front_and_button(), U.charge_port(), U.led_strip_internal()]
    for parts in sources:
        for pn, sh, col in parts:
            if sh is None or pn.startswith(("smd_", "silk", "mod_txt")) or "_txt" in pn:
                continue
            rgba = list(M.COL[col].toTuple()) if isinstance(col, str) else list(col.toTuple())
            tm = cq_to_trimesh(sh)
            if tm is None:
                continue
            groups[classify(rgba)].append(to_base(tm))

    manifest = {"base": {}, "wheels": {}, "roller": "roller.stl", "materials": MATERIALS,
                "base_origin_mm": BASE_ORIGIN_MM.tolist()}
    for mat, lst in groups.items():
        if not lst:
            continue
        m = trimesh.util.concatenate(lst)
        for _ in range(4):                      # keep every visual mesh light for RViz / Gazebo
            if len(m.faces) <= 30000: break
            m = decimate(m, 30000)
        fn = f"base_{mat}.stl"
        m.export(os.path.join(vis, fn))
        manifest["base"][mat] = fn
        print(f"base_{mat}: {len(m.faces)} faces")

    # ---- wheels (hub, side plates, cap, coupler) in the wheel frame: centred, base-aligned axes
    wparts = U.wheels_and_couplers()
    geo = {}
    for nm in ("FL", "FR", "RL", "RR"):
        x, side = U.AXLES[nm]
        yc = U.params[f"wheel_{nm}"]["y_center"]
        centre = np.array([x, yc, U.AXLE_Z])
        geo[nm.lower()] = dict(x_mm=x, y_mm=yc, hand=U.params[f"wheel_{nm}"]["hand"])
        geo_r = geo[nm.lower()]
        wg = {}
        rollers = []
        for pn, sh, col in wparts:
            if pn.startswith(nm + "_wheel_roller") and "rings" not in pn:
                tm = cq_to_trimesh(sh, tol=0.2, ang=0.5)
                tm.apply_translation(-centre); tm.apply_scale(0.001)
                c = tm.center_mass if tm.is_volume else tm.centroid
                _, vecs = np.linalg.eigh(np.cov((tm.vertices - c).T))
                ax = vecs[:, -1]                       # longest extent = roller axis
                if ax[np.argmax(np.abs(ax))] < 0: ax = -ax
                rollers.append(dict(pos=np.round(c, 5).tolist(), axis=np.round(ax, 5).tolist()))
                continue
            if not pn.startswith(nm + "_") or "roller" in pn:
                continue
            rgba = list(M.COL[col].toTuple()) if isinstance(col, str) else list(col.toTuple())
            tm = cq_to_trimesh(sh)
            if tm is None:
                continue
            tm.apply_translation(-centre)
            tm.apply_scale(0.001)
            wg.setdefault(classify(rgba), []).append(tm)
        geo_r["rollers"] = rollers
        manifest["wheels"][nm.lower()] = {}
        for mat, lst in wg.items():
            fn = f"wheel_{nm.lower()}_{mat}.stl"
            decimate(trimesh.util.concatenate(lst), 6000).export(os.path.join(vis, fn))
            manifest["wheels"][nm.lower()][mat] = fn
    manifest["wheel_geometry"] = geo

    # ---- one roller (barrel 54 mm long, Ø20 middle / Ø11 ends), axis +Z, metres
    rmax, rend, half = 10.0, 5.5, 27.0
    zs = np.linspace(-half, half, 29)
    prof = [(rend + (rmax - rend) * (1 - (z / half) ** 2), z) for z in zs]
    ring = [(0.0, -half)] + prof + [(0.0, half)]
    roller = trimesh.creation.revolve(np.array(ring), sections=28)
    roller.apply_scale(0.001)
    roller.export(os.path.join(vis, "roller.stl"))

    # ---- coloured GLB preview (base + wheels with rollers)
    scene = trimesh.Scene()
    for mat, fn in manifest["base"].items():
        m = trimesh.load(os.path.join(vis, fn))
        m.visual.face_colors = (np.array(MATERIALS[mat]) * 255).astype(np.uint8)
        scene.add_geometry(m, node_name="base_" + mat)
    for nm in ("FL", "FR", "RL", "RR"):
        g = geo[nm.lower()]
        off = (np.array([g["x_mm"], g["y_mm"], U.AXLE_Z]) - BASE_ORIGIN_MM) * 0.001
        for mat, fn in manifest["wheels"][nm.lower()].items():
            m = trimesh.load(os.path.join(vis, fn)); m.apply_translation(off)
            m.visual.face_colors = (np.array(MATERIALS[mat]) * 255).astype(np.uint8)
            scene.add_geometry(m, node_name=f"wheel_{nm}_{mat}")
        for pn, sh, col in wparts:
            if pn.startswith(nm + "_wheel_roller") and "rings" not in pn:
                tm = cq_to_trimesh(sh, tol=0.15, ang=0.4)
                tm.apply_translation(-BASE_ORIGIN_MM); tm.apply_scale(0.001)
                tm.visual.face_colors = (np.array(MATERIALS["black"]) * 255).astype(np.uint8)
                scene.add_geometry(tm, node_name=f"{nm}_{pn}")
    scene.export(os.path.join(a.out, "meshes", "holodex_full.glb"))
    os.makedirs(os.path.join(a.out, "config"), exist_ok=True)
    json.dump(manifest, open(os.path.join(a.out, "config", "mesh_manifest.json"), "w"), indent=1)
    print("done")


if __name__ == "__main__":
    main()
