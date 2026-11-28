"""Shared sensor helpers and video HUD for the MuJoCo, Genesis and Gazebo demos.

Every demo video has the same layout: main view, a status panel (command, pose), an IMU panel (BNO086) and three
sensor insets along the bottom: Orbbec RGB, Orbbec depth and a top view of the Livox Mid-360 point cloud.
"""
import math

import numpy as np
import yaml
import os

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, "..", "description", "holodex_description", "config", "holodex.yaml")
SENSORS = yaml.safe_load(open(CONFIG))["sensors"]
DEPTH_RANGE = (SENSORS["camera_link"]["range"][0], 4.0)      # colour scale of the depth inset


# ------------------------------------------------------------------ Livox Mid-360 scan pattern
def mid360_directions(scan_idx=0, n_az=None, n_el=None):
    """Unit ray directions (N, 3) in livox_frame. 360° x (-7°..+56°); the azimuth grid is shifted every scan, a cheap
    stand-in for the non-repetitive rosette of the real sensor."""
    lv = SENSORS["livox_frame"]
    n_az = n_az or lv["samples"] // 2
    n_el = n_el or lv["lines"]
    el = np.linspace(lv["vertical_fov"][0], lv["vertical_fov"][1], n_el)
    az = np.linspace(-math.pi, math.pi, n_az, endpoint=False) + (scan_idx * 0.618034 % 1.0) * 2 * math.pi / n_az
    A, E = np.meshgrid(az, el)
    E = E + (np.arange(n_az)[None, :] % 4) * (el[1] - el[0]) / 4          # stagger lines between neighbours
    d = np.stack([np.cos(E) * np.cos(A), np.cos(E) * np.sin(A), np.sin(E)], -1)
    return d.reshape(-1, 3)


# ------------------------------------------------------------------ images
def _cmap(x, name="turbo"):
    import matplotlib
    return (matplotlib.colormaps[name](np.clip(x, 0, 1))[..., :3] * 255).astype(np.uint8)


def depth_to_rgb(depth):
    """Orbbec-style depth image: turbo over the sensor range, black where out of range (< 0.6 m or > 8 m)."""
    d = np.asarray(depth, float)
    valid = (d > SENSORS["camera_link"]["range"][0]) & (d < SENSORS["camera_link"]["range"][1])
    rgb = _cmap((d - DEPTH_RANGE[0]) / (DEPTH_RANGE[1] - DEPTH_RANGE[0]))
    rgb[~valid] = 0
    return rgb


def lidar_bev(points, size=(320, 240), half_range=4.0):
    """Top view of a point cloud given in base_link (x forward = up in the image). Colour = height."""
    from PIL import Image, ImageDraw
    w, h = size
    s = (h / 2) / half_range
    im = Image.new("RGB", (w, h), (8, 10, 14))
    d = ImageDraw.Draw(im)
    cx, cy = w / 2, h / 2
    for r in range(1, int(half_range * 1.6) + 1):
        d.ellipse([cx - r * s, cy - r * s, cx + r * s, cy + r * s], outline=(38, 44, 54))
    d.line([cx, 0, cx, h], fill=(30, 34, 42)); d.line([0, cy, w, cy], fill=(30, 34, 42))
    if points is not None and len(points):
        p = np.asarray(points)[:, :3]
        u = (cx - p[:, 1] * s).astype(int)
        v = (cy - p[:, 0] * s).astype(int)
        ok = (u >= 0) & (u < w) & (v >= 0) & (v < h)
        col = _cmap((p[ok, 2] + 0.0) / 1.6)
        a = np.asarray(im).copy()
        a[v[ok], u[ok]] = col
        a[np.clip(v[ok] + 1, 0, h - 1), u[ok]] = col
        im = Image.fromarray(a)
        d = ImageDraw.Draw(im)
    # robot footprint (0.49 x 0.29 m body, wheels at +-0.215) and heading
    L, W = 0.245 * s, 0.215 * s
    d.rectangle([cx - W, cy - L, cx + W, cy + L], outline=(255, 140, 40), width=2)
    d.polygon([(cx, cy - L - 8), (cx - 6, cy - L + 2), (cx + 6, cy - L + 2)], fill=(255, 140, 40))
    return np.asarray(im)


# ------------------------------------------------------------------ HUD
_FONTS = {}


def _font(size, mono=False):
    from PIL import ImageFont
    key = (size, mono)
    if key not in _FONTS:
        for n in (["DejaVuSansMono.ttf", "Menlo.ttc", "Consolas.ttf"] if mono else ["DejaVuSans.ttf", "Helvetica.ttc", "Arial.ttf"]):
            try:
                _FONTS[key] = ImageFont.truetype(n, size)
                break
            except OSError:
                continue
        else:
            _FONTS[key] = ImageFont.load_default()
    return _FONTS[key]


def compose(main, sim_name, label, cmd, pose, t, rgb=None, depth=None, lidar=None, imu=None):
    """Frame = main view + status + IMU panel + sensor insets.

    cmd = (vx, vy, wz); pose = (x, y, yaw); rgb/depth images; lidar = points (N,3) in base_link;
    imu = dict(gyro=(3,), accel=(3,), yaw=rad) from the BNO086.
    """
    from PIL import Image, ImageDraw
    im = Image.fromarray(np.ascontiguousarray(main[..., :3]))
    s = im.width / 1280
    d = ImageDraw.Draw(im, "RGBA")
    f1, f2, f3 = _font(int(26 * s)), _font(int(19 * s), True), _font(int(16 * s))
    title = f"HoloDex · {sim_name} · {label}"
    d.rounded_rectangle([16 * s, 16 * s, max(540 * s, 48 * s + d.textlength(title, font=f1)), 124 * s], radius=10 * s, fill=(10, 14, 20, 180))
    d.text((32 * s, 26 * s), title, fill=(255, 255, 255), font=f1)
    d.text((32 * s, 64 * s), f"cmd_vel vx {cmd[0]:+.2f}  vy {cmd[1]:+.2f}  wz {cmd[2]:+.2f}", fill=(150, 220, 255), font=f2)
    d.text((32 * s, 92 * s), f"pose    x {pose[0]:+.2f}  y {pose[1]:+.2f}  yaw {math.degrees(pose[2]):+4.0f}°", fill=(200, 255, 170), font=f2)
    # IMU panel (top right)
    x0 = im.width - 330 * s
    d.rounded_rectangle([x0, 16 * s, im.width - 16 * s, 152 * s], radius=10 * s, fill=(10, 14, 20, 180))
    d.text((x0 + 14 * s, 24 * s), f"IMU BNO086 (imu_link)   t {t:4.1f} s", fill=(255, 255, 255), font=f3)
    if imu is not None:
        g, a = imu["gyro"], imu["accel"]
        d.text((x0 + 14 * s, 52 * s), f"gyro  {g[0]:+5.2f} {g[1]:+5.2f} {g[2]:+5.2f}", fill=(255, 210, 120), font=f2)
        d.text((x0 + 14 * s, 80 * s), f"accel {a[0]:+5.1f} {a[1]:+5.1f} {a[2]:+5.1f}", fill=(255, 170, 200), font=f2)
        d.text((x0 + 14 * s, 108 * s), f"yaw   {math.degrees(imu['yaw']):+6.1f}°  (game RV)", fill=(200, 255, 170), font=f2)
    # sensor insets
    insets = [(rgb, "Orbbec RGB"), (depth, "Orbbec depth 0.6–4 m"), (lidar_bev(lidar) if lidar is not None else None, "Mid-360 (top view, 4 m)")]
    insets = [(i, c) for i, c in insets if i is not None]
    w, h = int(300 * s), int(225 * s)
    gap = int(14 * s)
    for k, (img, cap) in enumerate(insets):
        xk = im.width - (w + gap) * (len(insets) - k) - int(6 * s)
        yk = im.height - h - gap
        d.rectangle([xk - 3, yk - int(28 * s), xk + w + 2, yk + h + 2], fill=(10, 14, 20, 210))
        d.text((xk + 6, yk - int(25 * s)), cap, fill=(255, 255, 255), font=f3)
        im.paste(Image.fromarray(np.ascontiguousarray(img[..., :3])).resize((w, h), Image.BILINEAR), (xk, yk))
    return np.asarray(im)
