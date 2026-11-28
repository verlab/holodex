"""Photorealistic-ish lab scene for the HoloDex Genesis demos.

Everything is procedural (no downloads): PBR textures are generated with numpy the first time and cached in
sim/genesis/assets/cache/. The props are textured GLB meshes (UV-mapped boxes, cylinders and cones) so they render
with real textures in the Genesis rasterizer, and also in the ray tracer when it is available.

Layout (metres, world frame; the robot drives inside x ∈ [-0.5, 1.6], y ∈ [-0.6, 1.2]):
  room 10 × 8 m, concrete floor with saw-cut joints, painted walls with baseboards, a door and a whiteboard,
  pallet with cardboard boxes, a steel shelf, a desk, traffic cones and a concrete pillar.
"""
import os

import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFilter

import genesis as gs

HERE = os.path.dirname(os.path.abspath(__file__))
CACHE = os.path.join(HERE, "assets", "cache")
RNG = np.random.default_rng(7)


# ------------------------------------------------------------------ procedural textures
def _noise(size, octaves=6, persistence=0.55, seed=0):
    """Fractal value noise in [0, 1], tileable."""
    rng = np.random.default_rng(seed)
    out = np.zeros((size, size))
    amp, total = 1.0, 0.0
    for o in range(octaves):
        n = 4 * 2 ** o
        grid = rng.random((n, n))
        img = Image.fromarray((grid * 255).astype(np.uint8)).resize((size, size), Image.BICUBIC)
        out += amp * np.asarray(img, float) / 255
        total += amp
        amp *= persistence
    out /= total
    return (out - out.min()) / (out.max() - out.min() + 1e-9)


def _save(name, arr):
    os.makedirs(CACHE, exist_ok=True)
    p = os.path.join(CACHE, name)
    Image.fromarray(np.clip(arr, 0, 255).astype(np.uint8)).save(p)
    return p


def tex_concrete(size=1024):
    p = os.path.join(CACHE, "concrete.png")
    if os.path.exists(p):
        return p
    base = _noise(size, 7, 0.6, 1)
    fine = _noise(size, 3, 0.5, 2)
    stains = _noise(size, 4, 0.7, 3) ** 3
    v = 168 + 26 * (base - 0.5) + 14 * (fine - 0.5) - 40 * stains
    speck = RNG.random((size, size))
    v -= 30 * (speck > 0.996)
    v += 25 * (speck < 0.003)
    img = np.stack([v * 0.98, v * 0.97, v * 0.94], -1)
    # saw-cut joint along two edges (tile = 2 m -> joints every 2 m)
    img[:3, :] *= 0.55
    img[:, :3] *= 0.55
    return _save("concrete.png", img)


def tex_wall(size=512):
    p = os.path.join(CACHE, "wall.png")
    if os.path.exists(p):
        return p
    n = _noise(size, 5, 0.5, 11)
    v = 226 + 8 * (n - 0.5)
    return _save("wall.png", np.stack([v, v * 0.985, v * 0.955], -1))


def tex_cardboard(size=512, label=True, seed=21):
    name = f"cardboard_{seed}.png"
    p = os.path.join(CACHE, name)
    if os.path.exists(p):
        return p
    n = _noise(size, 6, 0.55, seed)
    fib = np.asarray(Image.fromarray((RNG.random((size, size // 8)) * 255).astype(np.uint8)).resize((size, size)), float) / 255
    v = 0.78 + 0.08 * (n - 0.5) + 0.05 * (fib - 0.5)
    img = np.stack([196 * v, 150 * v, 98 * v], -1)
    im = Image.fromarray(img.astype(np.uint8))
    d = ImageDraw.Draw(im)
    d.rectangle([0, size * 0.46, size, size * 0.54], fill=(176, 140, 92))             # packing tape
    if label:
        d.rectangle([size * 0.08, size * 0.12, size * 0.40, size * 0.30], fill=(238, 236, 228))
        for k in range(4):
            y = size * (0.15 + 0.035 * k)
            d.line([size * 0.11, y, size * (0.37 - 0.05 * (k % 2)), y], fill=(60, 60, 60), width=3)
        d.text((size * 0.62, size * 0.72), "THIS SIDE UP", fill=(70, 50, 35))
        d.polygon([(size * .70, size * .62), (size * .74, size * .55), (size * .78, size * .62)], outline=(70, 50, 35), width=3)
    im = im.filter(ImageFilter.GaussianBlur(0.6))
    return _save(name, np.asarray(im))


def tex_wood(size=512, seed=31, tint=(170, 120, 72)):
    name = f"wood_{seed}.png"
    p = os.path.join(CACHE, name)
    if os.path.exists(p):
        return p
    y, x = np.mgrid[0:size, 0:size] / size
    warp = _noise(size, 4, 0.5, seed)
    rings = np.sin((x * 3 + warp * 2.5) * 2 * np.pi * 6) * 0.5 + 0.5
    grain = _noise(size, 6, 0.6, seed + 1)
    v = 0.75 + 0.15 * rings + 0.12 * (grain - 0.5)
    img = np.stack([tint[0] * v, tint[1] * v, tint[2] * v], -1)
    return _save(name, img)


def tex_whiteboard(size=512):
    p = os.path.join(CACHE, "whiteboard.png")
    if os.path.exists(p):
        return p
    im = Image.new("RGB", (size * 2, size), (244, 245, 247))
    d = ImageDraw.Draw(im)
    # a mecanum IK sketch, as found on any robotics lab whiteboard
    d.rectangle([140, 140, 420, 360], outline=(30, 60, 160), width=6)
    for cx, cy in [(140, 140), (420, 140), (140, 360), (420, 360)]:
        d.rounded_rectangle([cx - 35, cy - 55, cx + 35, cy + 55], radius=12, outline=(30, 30, 30), width=6)
    d.line([280, 250, 280, 120], fill=(200, 40, 40), width=6)
    d.line([280, 250, 400, 250], fill=(40, 140, 60), width=6)
    for k, txt in enumerate(["w_FL = (vx - vy - K wz)/r", "w_FR = (vx + vy + K wz)/r", "w_RL = (vx + vy - K wz)/r",
                             "w_RR = (vx - vy + K wz)/r", "K = lx + ly = 0.407 m"]):
        d.text((560, 150 + 50 * k), txt, fill=(30, 60, 160) if k < 4 else (200, 40, 40))
    im = im.resize((size * 2, size))
    return _save("whiteboard.png", np.asarray(im.filter(ImageFilter.GaussianBlur(0.8))))


def tex_cone(size=256):
    p = os.path.join(CACHE, "cone.png")
    if os.path.exists(p):
        return p
    img = np.zeros((size, size, 3))
    img[:] = (235, 90, 20)
    v = np.linspace(0, 1, size)[:, None]
    band = (v > 0.35) & (v < 0.55)
    img[band[:, 0]] = (240, 240, 235)
    return _save("cone.png", img * (0.93 + 0.07 * _noise(size, 4, 0.5, 41))[..., None])


# ------------------------------------------------------------------ textured meshes
def _uv_box(sx, sy, sz, tex, uv_scale=1.0):
    """Box with per-face UVs (each face shows the whole texture, scaled by its size when uv_scale>0)."""
    hx, hy, hz = sx / 2, sy / 2, sz / 2
    faces_def = [  # (normal axis, sign, u axis, v axis)
        ((hx, 0, 0), (0, 1, 0), (0, 0, 1)), ((-hx, 0, 0), (0, -1, 0), (0, 0, 1)),
        ((0, hy, 0), (-1, 0, 0), (0, 0, 1)), ((0, -hy, 0), (1, 0, 0), (0, 0, 1)),
        ((0, 0, hz), (1, 0, 0), (0, 1, 0)), ((0, 0, -hz), (1, 0, 0), (0, -1, 0)),
    ]
    V, F, UV = [], [], []
    half = np.array([hx, hy, hz])
    for c, u, w in faces_def:
        c, u, w = np.array(c, float), np.array(u, float), np.array(w, float)
        hu, hw = abs(u @ half), abs(w @ half)
        su = (2 * hu * uv_scale) if uv_scale else 1.0
        sw = (2 * hw * uv_scale) if uv_scale else 1.0
        b = len(V)
        for a, bb in [(-1, -1), (1, -1), (1, 1), (-1, 1)]:
            V.append(c + a * hu * u + bb * hw * w)
            UV.append(((a + 1) / 2 * su, (bb + 1) / 2 * sw))
        F += [[b, b + 1, b + 2], [b, b + 2, b + 3]]
    m = trimesh.Trimesh(np.array(V), np.array(F), process=False)
    m.visual = trimesh.visual.TextureVisuals(uv=np.array(UV), image=Image.open(tex))
    return m


def _uv_revolve(profile, tex, sections=48):
    """Surface of revolution around z with cylindrical UVs (u = angle, v = height)."""
    prof = np.asarray(profile, float)
    n = len(prof)
    V, UV, F = [], [], []
    for i in range(sections + 1):
        a = 2 * np.pi * i / sections
        for j, (r, z) in enumerate(prof):
            V.append((r * np.cos(a), r * np.sin(a), z))
            UV.append((i / sections, j / (n - 1)))
    for i in range(sections):
        for j in range(n - 1):
            p0, p1 = i * n + j, (i + 1) * n + j
            F += [[p0, p1, p1 + 1], [p0, p1 + 1, p0 + 1]]
    m = trimesh.Trimesh(np.array(V), np.array(F), process=False)
    m.visual = trimesh.visual.TextureVisuals(uv=np.array(UV), image=Image.open(tex))
    return m


# glTF is Y-up and Genesis converts (X, Y, Z) -> (X, -Z, Y) on load, so store Z-up meshes rotated -90 deg about X
_ZUP_TO_GLTF = trimesh.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0])


def _glb(name, mesh):
    os.makedirs(CACHE, exist_ok=True)
    p = os.path.join(CACHE, name + ".glb")
    m = mesh.copy()
    m.apply_transform(_ZUP_TO_GLTF)
    m.export(p)
    return p


# ------------------------------------------------------------------ scene building
def add_lab(scene, collide=True):
    """Add floor, walls and props to a gs.Scene (before scene.build())."""
    conc, wall, wood, wood_dark = tex_concrete(), tex_wall(), tex_wood(), tex_wood(seed=33, tint=(120, 78, 45))
    boxes = [tex_cardboard(seed=s, label=(s % 2 == 1)) for s in (21, 22, 23)]

    scene.add_entity(gs.morphs.Plane(plane_size=(10, 8), tile_size=(2, 2)),
                     surface=gs.surfaces.Rough(diffuse_texture=gs.textures.ImageTexture(image_path=conc), roughness=0.55))

    def mesh(name, m, pos, surf=None, fixed=True, euler=(0, 0, 0)):
        p = _glb(name, m)
        return scene.add_entity(gs.morphs.Mesh(file=p, pos=pos, euler=euler, fixed=fixed, collision=collide, convexify=True),
                                surface=surf or gs.surfaces.Default(roughness=0.8))

    # walls 10 x 8 m, 2.6 m high, with dark baseboards
    W, D, H = 10.0, 8.0, 3.2
    for name, size, pos in [("wall_n", (W, 0.12, H), (0, D / 2, H / 2)), ("wall_s", (W, 0.12, H), (0, -D / 2, H / 2)),
                            ("wall_e", (0.12, D, H), (W / 2, 0, H / 2)), ("wall_w", (0.12, D, H), (-W / 2, 0, H / 2))]:
        mesh(name, _uv_box(*size, wall, uv_scale=0.4), pos, gs.surfaces.Default(roughness=0.9))
    for name, size, pos in [("base_n", (W, 0.02, 0.1), (0, D / 2 - 0.07, 0.05)), ("base_s", (W, 0.02, 0.1), (0, -D / 2 + 0.07, 0.05)),
                            ("base_e", (0.02, D, 0.1), (W / 2 - 0.07, 0, 0.05)), ("base_w", (0.02, D, 0.1), (-W / 2 + 0.07, 0, 0.05))]:
        scene.add_entity(gs.morphs.Box(size=size, pos=pos, fixed=True, collision=False), surface=gs.surfaces.Default(color=(0.22, 0.22, 0.24), roughness=0.6))
    # door (east wall) and whiteboard (north wall)
    mesh("door", _uv_box(0.03, 0.95, 2.1, wood_dark, uv_scale=0), (W / 2 - 0.10, -1.8, 1.05), gs.surfaces.Default(roughness=0.5))
    scene.add_entity(gs.morphs.Box(size=(0.04, 1.07, 2.16), pos=(W / 2 - 0.065, -1.8, 1.08), fixed=True, collision=False),
                     surface=gs.surfaces.Default(color=(0.85, 0.85, 0.83), roughness=0.4))
    mesh("whiteboard", _uv_box(2.4, 0.03, 1.2, tex_whiteboard(), uv_scale=0), (1.0, D / 2 - 0.08, 1.45), gs.surfaces.Default(roughness=0.15))
    scene.add_entity(gs.morphs.Box(size=(2.48, 0.02, 1.28), pos=(1.0, D / 2 - 0.065, 1.45), fixed=True, collision=False),
                     surface=gs.surfaces.Aluminium(roughness=0.35))

    # pallet with cardboard boxes
    px, py = 2.6, 1.4
    for k in range(5):
        mesh(f"pallet_top_{k}", _uv_box(1.2, 0.14, 0.022, wood, uv_scale=1), (px, py - 0.4 + 0.2 * k, 0.133), gs.surfaces.Default(roughness=0.85))
    for k in range(3):
        mesh(f"pallet_block_{k}", _uv_box(1.2, 0.1, 0.1, wood, uv_scale=1), (px, py - 0.4 + 0.4 * k, 0.07), gs.surfaces.Default(roughness=0.85))
    for k, (dx, dy, sx, sy, sz, yaw) in enumerate([(-0.3, -0.2, 0.5, 0.4, 0.4, 3), (0.28, -0.18, 0.45, 0.45, 0.35, -5),
                                                   (-0.25, 0.25, 0.45, 0.35, 0.3, 8), (0.25, 0.22, 0.5, 0.4, 0.45, 0)]):
        mesh(f"box_{k}", _uv_box(sx, sy, sz, boxes[k % 3], uv_scale=0), (px + dx, py + dy, 0.144 + sz / 2),
             gs.surfaces.Default(roughness=0.9), euler=(0, 0, yaw))
    mesh("box_top", _uv_box(0.4, 0.32, 0.28, boxes[1], uv_scale=0), (px - 0.28, py - 0.18, 0.144 + 0.4 + 0.14),
         gs.surfaces.Default(roughness=0.9), euler=(0, 0, 12))
    mesh("box_floor", _uv_box(0.45, 0.35, 0.32, boxes[2], uv_scale=0), (2.2, -1.5, 0.16), gs.surfaces.Default(roughness=0.9), euler=(0, 0, 25))

    # steel shelf (west side) with boxes
    sx0, sy0 = -2.4, 2.4
    steel = gs.surfaces.Iron(roughness=0.45)
    for dx in (-0.9, 0.9):
        for dy in (-0.25, 0.25):
            scene.add_entity(gs.morphs.Box(size=(0.04, 0.04, 1.8), pos=(sx0 + dx, sy0 + dy, 0.9), fixed=True, collision=collide), surface=steel)
    for z in (0.15, 0.75, 1.35):
        scene.add_entity(gs.morphs.Box(size=(1.84, 0.54, 0.025), pos=(sx0, sy0, z), fixed=True, collision=collide),
                         surface=gs.surfaces.Default(color=(0.28, 0.38, 0.55), roughness=0.5, metallic=0.4))
    for k, (dx, z, s) in enumerate([(-0.5, 0.75, 0.35), (0.1, 0.75, 0.3), (0.55, 1.35, 0.32), (-0.4, 1.35, 0.28)]):
        mesh(f"shelf_box_{k}", _uv_box(s * 1.2, s, s, boxes[k % 3], uv_scale=0), (sx0 + dx, sy0, z + 0.0125 + s / 2), gs.surfaces.Default(roughness=0.9))

    # desk (south-west) and a concrete pillar
    dx0, dy0 = -2.6, -2.2
    mesh("desk_top", _uv_box(1.6, 0.8, 0.035, wood, uv_scale=0.6), (dx0, dy0, 0.74), gs.surfaces.Default(roughness=0.4))
    for ox in (-0.75, 0.75):
        for oy in (-0.35, 0.35):
            scene.add_entity(gs.morphs.Box(size=(0.04, 0.04, 0.72), pos=(dx0 + ox, dy0 + oy, 0.36), fixed=True, collision=collide),
                             surface=gs.surfaces.Default(color=(0.12, 0.12, 0.13), roughness=0.4, metallic=0.6))
    mesh("pillar", _uv_revolve([(0.0, 0.0), (0.2, 0.0), (0.2, H), (0.0, H)], conc), (-1.4, 0.9, 0), gs.surfaces.Default(roughness=0.8))

    # traffic cones
    cone_prof = [(0.0, 0.0), (0.17, 0.0), (0.17, 0.025), (0.13, 0.03), (0.035, 0.46), (0.0, 0.47)]
    cone_mesh = _uv_revolve(cone_prof, tex_cone())
    for k, (x, y) in enumerate([(1.9, -0.6), (2.1, 0.2), (-0.9, -1.4)]):
        scene.add_entity(gs.morphs.Mesh(file=_glb("cone", cone_mesh), pos=(x, y, 0), fixed=True, collision=collide, convexify=True),
                         surface=gs.surfaces.Plastic(roughness=0.4))


def lab_vis_options():
    return gs.options.VisOptions(
        show_world_frame=False,
        shadow=True,
        plane_reflection=True,
        background_color=(0.30, 0.31, 0.33),     # dark ceiling void above the 3.2 m walls
        ambient_light=(0.10, 0.10, 0.11),
        lights=[
            {"type": "directional", "dir": (-0.55, 0.65, -0.85), "color": (1.0, 0.96, 0.9), "intensity": 6.5},
            {"type": "point", "pos": (0.5, 0.0, 2.9), "color": (1.0, 0.98, 0.95), "intensity": 8.0},
            {"type": "point", "pos": (-2.5, 2.0, 2.9), "color": (1.0, 0.98, 0.95), "intensity": 5.0},
            {"type": "point", "pos": (2.5, -2.0, 2.9), "color": (1.0, 0.98, 0.95), "intensity": 5.0},
        ],
    )
