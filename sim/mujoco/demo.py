#!/usr/bin/env python3
"""Scripted HoloDex demo in MuJoCo: forward, strafe, diagonal, spin in place and a figure-8
while spinning. Optionally records a video and saves a trajectory plot / CSV.

  python3 demo.py                         # headless run, prints tracking error
  python3 demo.py --record demo.mp4       # offscreen render (MUJOCO_GL=egl on Linux)
  python3 demo.py --viewer                # interactive viewer (needs a display)
"""
import argparse, csv, math, os, sys, time
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from holodex_mujoco import HolodexSim  # noqa: E402
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from demo_profile import SEGMENTS, command  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--record", help="output .mp4")
    ap.add_argument("--camera", default="chase", choices=["chase", "top", "orbbec"])
    ap.add_argument("--viewer", action="store_true")
    ap.add_argument("--pip", action="store_true", help="picture-in-picture of the onboard Orbbec camera")
    ap.add_argument("--csv", help="write t, cmd, ground truth, wheel odometry")
    ap.add_argument("--plot", help="write trajectory plot (.png)")
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    a = ap.parse_args()

    sim = HolodexSim()
    T = sum(s[0] for s in SEGMENTS)
    dt, fps = 0.02, 30
    rows, frames = [], []
    renderer = writer = viewer = None
    if a.record:
        import mujoco, imageio
        renderer = mujoco.Renderer(sim.model, a.height, a.width)
        pip_r = mujoco.Renderer(sim.model, 288, 384) if a.pip else None
        writer = imageio.get_writer(a.record, fps=fps, codec="libx264", quality=8, macro_block_size=8,
                                    ffmpeg_params=["-preset", "veryfast"])
    if a.viewer:
        import mujoco.viewer
        viewer = mujoco.viewer.launch_passive(sim.model, sim.data)

    next_frame, wall = 0.0, time.time()
    while sim.time < T:
        (vx, vy, wz), label = command(sim.time)
        sim.set_cmd(vx, vy, wz)
        sim.step(dt)
        gt, tw = sim.pose(), sim.body_twist()
        rows.append([sim.time, vx, vy, wz, *gt, tw.vx, tw.vy, tw.wz, *sim.odom])
        if writer is not None and sim.time >= next_frame:
            renderer.update_scene(sim.data, camera=a.camera)
            img = renderer.render()
            inset = None
            if pip_r is not None:
                pip_r.update_scene(sim.data, camera="orbbec")
                inset = pip_r.render()
            writer.append_data(overlay(img, label, vx, vy, wz, gt, inset))
            next_frame += 1.0 / fps
        if viewer is not None:
            viewer.sync()
            time.sleep(max(0.0, sim.time - (time.time() - wall)))
            if not viewer.is_running():
                break
    if writer is not None:
        writer.close()
        print("video:", a.record)

    R = np.array(rows)
    err = np.linalg.norm(R[:, 4:6] - R[:, 10:12], axis=1)
    print(f"simulated {sim.time:.1f} s | final ground truth x={R[-1,4]:.2f} y={R[-1,5]:.2f} yaw={math.degrees(R[-1,6]):.1f} deg"
          f" | wheel-odometry drift {err[-1]*100:.1f} cm (max {err.max()*100:.1f} cm)")
    if a.csv:
        with open(a.csv, "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(["t", "cmd_vx", "cmd_vy", "cmd_wz", "gt_x", "gt_y", "gt_yaw", "gt_vx", "gt_vy", "gt_wz", "odom_x", "odom_y", "odom_yaw"])
            w.writerows(np.round(R, 5).tolist())
    if a.plot:
        plot(R, a.plot)


def overlay(img, label, vx, vy, wz, gt, inset=None):
    from PIL import Image, ImageDraw
    im = Image.fromarray(img)
    if inset is not None:   # onboard Orbbec RGB, picture-in-picture
        w, h = inset.shape[1], inset.shape[0]
        x0, y0 = im.width - w - 20, im.height - h - 20
        ImageDraw.Draw(im).rectangle([x0 - 3, y0 - 3, x0 + w + 2, y0 + h + 2], fill=(10, 14, 20))
        im.paste(Image.fromarray(inset), (x0, y0))
    d = ImageDraw.Draw(im, "RGBA")
    s = im.width / 1280
    f1, f2 = _font(int(26 * s)), _font(int(20 * s), mono=True)
    d.rounded_rectangle([16 * s, 16 * s, max(560 * s, 48 * s + d.textlength(f"HoloDex · MuJoCo · {label}", font=f1)), 128 * s], radius=10 * s, fill=(10, 14, 20, 175))
    d.text((32 * s, 26 * s), f"HoloDex · MuJoCo · {label}", fill=(255, 255, 255), font=f1)
    d.text((32 * s, 66 * s), f"cmd_vel vx {vx:+.2f}  vy {vy:+.2f}  wz {wz:+.2f}", fill=(150, 220, 255), font=f2)
    d.text((32 * s, 94 * s), f"pose    x {gt[0]:+.2f}  y {gt[1]:+.2f}  yaw {math.degrees(gt[2]):+4.0f}°", fill=(200, 255, 170), font=f2)
    if inset is not None:
        d.text((im.width - inset.shape[1] - 16, im.height - inset.shape[0] - 46), "Orbbec RGB (onboard)", fill=(30, 30, 30), font=f2)
    return np.asarray(im)


_FONTS = {}


def _font(size, mono=False):
    from PIL import ImageFont
    key = (size, mono)
    if key not in _FONTS:
        names = ["DejaVuSansMono.ttf", "Menlo.ttc", "Consolas.ttf"] if mono else ["DejaVuSans.ttf", "Helvetica.ttc", "Arial.ttf"]
        for n in names:
            try:
                _FONTS[key] = ImageFont.truetype(n, size); break
            except OSError:
                continue
        else:
            _FONTS[key] = ImageFont.load_default()
    return _FONTS[key]


def plot(R, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(12, 5))
    ax[0].plot(R[:, 4], R[:, 5], label="ground truth", lw=2)
    ax[0].plot(R[:, 10], R[:, 11], "--", label="wheel odometry (firmware FK)")
    ax[0].set_aspect("equal"); ax[0].grid(alpha=.3); ax[0].legend(); ax[0].set_xlabel("x [m]"); ax[0].set_ylabel("y [m]")
    ax[0].set_title("Trajectory")
    for i, (n, c) in enumerate([("vx", "C0"), ("vy", "C1"), ("wz", "C2")]):
        ax[1].plot(R[:, 0], R[:, 1 + i], c, alpha=.45, lw=1, label=f"cmd {n}")
        ax[1].plot(R[:, 0], R[:, 7 + i], c, lw=1.5, label=f"actual {n}")
    ax[1].grid(alpha=.3); ax[1].legend(ncol=3, fontsize=8); ax[1].set_xlabel("t [s]"); ax[1].set_title("Command tracking (body frame)")
    fig.tight_layout(); fig.savefig(out, dpi=130)
    print("plot:", out)


if __name__ == "__main__":
    main()
