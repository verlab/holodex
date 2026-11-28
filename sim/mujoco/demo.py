#!/usr/bin/env python3
"""Scripted HoloDex demo in MuJoCo: forward, strafe, diagonal, spin in place and a figure-8.
Optionally records a video with every sensor (Orbbec RGB + depth, Mid-360 point cloud drawn in the scene and
in a top view, BNO086 IMU) and saves a trajectory plot / CSV.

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
from hud import compose, depth_to_rgb  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--record", help="output .mp4")
    ap.add_argument("--camera", default="chase", choices=["chase", "top", "orbbec"])
    ap.add_argument("--viewer", action="store_true")
    ap.add_argument("--no-sensors", action="store_true", help="video without the sensor insets / LiDAR points")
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
        from holodex_mujoco import OrbbecRenderer
        renderer = mujoco.Renderer(sim.model, a.height, a.width, max_geom=20000)
        orbbec = None if a.no_sensors else OrbbecRenderer(sim, 320, 240)
        scan, next_scan = None, 0.0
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
            rgb = depth = pts_base = imu = None
            if orbbec is not None:
                if sim.time >= next_scan:                 # Mid-360 at 10 Hz
                    scan, next_scan = sim.lidar_scan(), next_scan + 0.1
                    scan_world = sim.lidar_world(scan)
                draw_points(renderer.scene, scan_world[::3])
                rgb, dep = orbbec.render()
                depth = depth_to_rgb(dep)
                pts_base = sim.livox_to_base(scan)
                q, g, acc = sim.imu()
                imu = dict(gyro=g, accel=acc, yaw=math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2)))
            img = renderer.render()
            writer.append_data(compose(img, "MuJoCo", label, (vx, vy, wz), gt, sim.time, rgb, depth, pts_base, imu))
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


def draw_points(scn, pts, radius=0.012):
    """Add the LiDAR hits to the MuJoCo scene as small spheres coloured by height."""
    import mujoco
    import matplotlib
    cmap = matplotlib.colormaps["turbo"]
    eye = np.eye(3).ravel()
    for p in pts:
        if scn.ngeom >= scn.maxgeom:
            break
        c = cmap(min(1.0, max(0.0, p[2] / 1.4)))
        mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE, np.array([radius, 0, 0]),
                            np.asarray(p, float), eye, np.array([c[0], c[1], c[2], 1.0], np.float32))
        scn.ngeom += 1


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
