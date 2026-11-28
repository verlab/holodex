#!/usr/bin/env python3
"""HoloDex in Genesis (genesis-world).

Loads the same MJCF used by MuJoCo (description/holodex_description/mjcf/holodex.xml, 56 passive
rollers) and drives it with the firmware inverse kinematics, inside a textured lab (lab_scene.py).

  python3 demo.py                                  # scripted demo, prints tracking
  python3 demo.py --record genesis_demo.mp4        # cinematic follow camera + onboard Orbbec RGB/depth insets
  python3 demo.py --record out.mp4 --renderer raytracer --backend gpu   # path-traced (needs CUDA + LuisaRender)
  python3 demo.py --n-envs 64 --parallel           # batched random-command rollouts (RL / data generation)
  python3 demo.py --viewer                         # interactive viewer (needs a display)

Use --backend gpu on a CUDA / Metal machine; the default (cpu) works everywhere.
"""
import argparse, math, os, sys, time
import numpy as np
import genesis as gs

HERE = os.path.dirname(os.path.abspath(__file__))
MJCF = os.path.abspath(os.path.join(HERE, "..", "..", "description", "holodex_description", "mjcf", "holodex.xml"))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
from demo_profile import SEGMENTS, command  # noqa: E402  (same profile as the MuJoCo and Gazebo demos)
from hud import SENSORS, compose, depth_to_rgb  # noqa: E402

WHEEL_JOINTS = ["fl_wheel_joint", "fr_wheel_joint", "rl_wheel_joint", "rr_wheel_joint"]
R, K = 0.0625, 0.192 + 0.215       # wheel radius, lx + ly (config/holodex.yaml)
MAX_W, MAX_DW = 25.0, 50.0         # firmware limits [rad/s], [rad/s^2]
Z0 = R + 0.004
# sensor poses in base_link, from config/holodex.yaml
ORBBEC_XYZ = tuple(SENSORS["camera_link"]["xyz"])
ORBBEC_VFOV = math.degrees(SENSORS["camera_link"]["vertical_fov"])
LIVOX = SENSORS["livox_frame"]
# Genesis' ray caster has no self-exclusion and the Mid-360 optical centre sits inside its own collision cylinder, so
# the simulated rays start 1 cm above the cylinder (3.1 cm above the real optical centre).
LIVOX_RAY_ORIGIN = (LIVOX["xyz"][0], LIVOX["xyz"][1], 0.196)
IMU = SENSORS["imu_link"]


def ik(vx, vy, wz):
    """Firmware inverse kinematics; works on scalars or batched arrays."""
    k = K * wz
    return np.stack([vx - vy - k, vx + vy + k, vx + vy - k, vx - vy + k], axis=-1) / R


def build(n_envs, viewer, record, backend, scene_kind="lab", renderer="rasterizer", res=(1280, 720), dt=0.002):
    gs.init(backend=getattr(gs, backend), logging_level="warning")   # cpu, gpu, cuda, metal, amdgpu
    kw = {}
    if renderer == "raytracer":
        kw["renderer"] = gs.renderers.RayTracer(
            env_surface=gs.surfaces.Emission(emissive_texture=gs.textures.ColorTexture(color=(0.9, 0.9, 0.92))),
            env_radius=30.0, lights=[{"pos": (0.5, 0.0, 2.4), "radius": 0.4, "color": (12.0, 11.8, 11.5)},
                                     {"pos": (-2.5, 2.0, 2.4), "radius": 0.4, "color": (8.0, 8.0, 8.0)}])
    if scene_kind == "lab":
        from lab_scene import add_lab, lab_vis_options
        vis = lab_vis_options()
    else:
        vis = gs.options.VisOptions(show_world_frame=False, ambient_light=(0.35, 0.35, 0.35))
    scene = gs.Scene(
        sim_options=gs.options.SimOptions(dt=dt),
        rigid_options=gs.options.RigidOptions(enable_self_collision=False),
        viewer_options=gs.options.ViewerOptions(camera_pos=(-1.5, -1.5, 1.2), camera_lookat=(0.4, 0.3, 0.1), refresh_rate=60),
        vis_options=vis, show_viewer=viewer, **kw)
    if scene_kind == "lab":
        add_lab(scene, collide=n_envs <= 1)
    else:
        scene.add_entity(gs.morphs.Plane(), surface=gs.surfaces.Default(color=(0.8, 0.8, 0.78)))
    robot = scene.add_entity(gs.morphs.MJCF(file=MJCF, pos=(0, 0, Z0)), surface=gs.surfaces.Default(roughness=0.45))
    base_idx = robot.get_link("base_link").idx_local
    sensors = dict(
        # Livox Mid-360: 360 deg x (-7..+56 deg), 32 lines, 0.1-40 m, 2 cm noise
        lidar=scene.add_sensor(gs.sensors.Lidar(
            entity_idx=robot.idx, link_idx_local=base_idx, pos_offset=LIVOX_RAY_ORIGIN,
            pattern=gs.sensors.SphericalPattern(fov=(360.0, tuple(math.degrees(v) for v in LIVOX["vertical_fov"])),
                                                n_points=(LIVOX["samples"] // 2, LIVOX["lines"])),
            min_range=LIVOX["range"][0], max_range=LIVOX["range"][1], noise=0.02, return_world_frame=False)),
        # BNO086 at imu_link
        imu=scene.add_sensor(gs.sensors.IMU(
            entity_idx=robot.idx, link_idx_local=base_idx, pos_offset=tuple(IMU["xyz"]),
            gyro_noise=(IMU["gyro_noise"],) * 3, gyro_bias=(IMU["gyro_bias"],) * 3, acc_noise=(IMU["accel_noise"],) * 3)),
    ) if n_envs <= 1 else {}
    cams = None
    if record:
        main = scene.add_camera(res=res, pos=(-1.4, -1.2, 0.9), lookat=(0, 0, 0.1), fov=42, GUI=False,
                                debug=True)   # debug=True: also draws the LiDAR points (debug markers)
        onboard = scene.add_camera(res=(640, 480), pos=(0.3, 0, 0.2), lookat=(1, 0, 0.2), fov=ORBBEC_VFOV, GUI=False,
                                   near=0.05, far=20.0)
        cams = (main, onboard)
    scene.build(n_envs=n_envs) if n_envs > 1 else scene.build()
    idx = [robot.get_joint(n).dofs_idx_local[0] for n in WHEEL_JOINTS]
    robot.set_dofs_kv(np.full(4, 4.0), idx)
    robot.set_dofs_force_range(np.full(4, -3.0), np.full(4, 3.0), idx)
    if cams is not None:
        # OpenGL camera frame: looks along -z, y up. camera_link looks along +x of base_link, z up.
        T = np.eye(4)
        T[:3, :3] = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]], float)   # columns: cam x, y, z in base_link
        T[:3, 3] = ORBBEC_XYZ
        cams[1].attach(robot.get_link("base_link"), T)
    robot.hdx_sensors = sensors
    return scene, robot, cams, idx


def read_sensors(robot):
    """Mid-360 points in base_link (N, 3) and BNO086 readings (gyro, accel, game-rotation-vector yaw)."""
    pts, dist = robot.hdx_sensors["lidar"].read()
    pts, dist = to_np(pts).reshape(-1, 3), to_np(dist).reshape(-1)
    # no-hit rays come back at max range (+ noise) with zero points: drop them
    ok = (dist > LIVOX["range"][0]) & (dist < LIVOX["range"][1] - 0.5) & (np.linalg.norm(pts, axis=1) > LIVOX["range"][0])
    pts = pts[ok] + np.asarray(LIVOX_RAY_ORIGIN)
    acc, gyro, _ = robot.hdx_sensors["imu"].read()
    q = to_np(robot.get_quat()).ravel()
    return pts, dict(gyro=to_np(gyro).ravel(), accel=to_np(acc).ravel(), yaw=float(yaw_of(q)[0]))


def to_world(robot, pts):
    q = to_np(robot.get_quat()).ravel()
    w, x, y, z = q
    Rm = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                   [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                   [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    return pts @ Rm.T + to_np(robot.get_pos()).ravel()


def to_np(x):
    return x.cpu().numpy() if hasattr(x, "cpu") else np.asarray(x)


def yaw_of(q):
    q = np.atleast_2d(q)
    return np.arctan2(2 * (q[:, 0] * q[:, 3] + q[:, 1] * q[:, 2]), 1 - 2 * (q[:, 2] ** 2 + q[:, 3] ** 2))


class FollowCam:
    """Cinematic third-person camera: damped position, slow orbit around the robot."""

    def __init__(self, dist=1.75, height=0.72, az0=math.radians(-135)):
        self.dist, self.height, self.az0 = dist, height, az0
        self.target = None

    def pose(self, t, p):
        p = np.array([p[0], p[1], 0.10])
        self.target = p if self.target is None else self.target + 0.08 * (p - self.target)
        az = self.az0 + math.radians(28) * math.sin(2 * math.pi * t / 24.5) + math.radians(10) * t / 24.5
        d = self.dist * (1 + 0.08 * math.sin(2 * math.pi * t / 12))
        eye = self.target + np.array([d * math.cos(az), d * math.sin(az), self.height])
        return eye, self.target


def scripted(a):
    scene, robot, cams, idx = build(1, a.viewer, a.record, a.backend, a.scene, a.renderer, (a.width, a.height))
    print(f"robot mass {float(to_np(robot.get_mass())):.2f} kg, {robot.n_dofs} dofs ({robot.n_dofs - 10} roller joints)")
    dt_ctrl, n_sub = 0.02, 10
    T = sum(s[0] for s in SEGMENTS)
    w_target = np.zeros(4)
    t, frames, next_frame, wall = 0.0, 0, 0.0, time.time()
    writer, follow = None, FollowCam()
    next_scan, pts = 0.0, None
    if cams is not None:
        import imageio
        writer = imageio.get_writer(a.record, fps=30, codec="libx264", quality=9, macro_block_size=8,
                                    ffmpeg_params=["-preset", "veryfast"])
    log = []
    while t < T - 1e-9:
        (vx, vy, wz), label = command(t)
        goal = np.clip(ik(vx, vy, wz), -MAX_W, MAX_W)
        w_target += np.clip(goal - w_target, -MAX_DW * dt_ctrl, MAX_DW * dt_ctrl)
        robot.control_dofs_velocity(w_target, idx)
        for _ in range(n_sub):
            scene.step()
        t += dt_ctrl
        p = to_np(robot.get_pos()).ravel()
        yaw = float(yaw_of(to_np(robot.get_quat()))[0])
        log.append([t, vx, vy, wz, p[0], p[1], yaw])
        if cams is not None and t >= next_frame:
            main, onboard = cams
            if t >= next_scan:                       # Mid-360 at 10 Hz
                pts, _ = read_sensors(robot)
                scene.clear_debug_objects()
                pw = to_world(robot, pts[::3])
                cols = (__import__("matplotlib").colormaps["turbo"](np.clip(pw[:, 2] / 1.4, 0, 1)))
                for lo in np.arange(0, 1.0, 0.25):           # a few colour bins (one instanced mesh each)
                    sel = (np.clip(pw[:, 2] / 1.4, 0, 1) >= lo) & (np.clip(pw[:, 2] / 1.4, 0, 1) < lo + 0.25 + 1e-9)
                    if sel.any():
                        c = cols[sel][0]
                        scene.draw_debug_spheres(pw[sel], radius=0.010, color=(c[0], c[1], c[2], 1.0))
                next_scan += 0.1
            _, imu = read_sensors(robot)
            eye, look = follow.pose(t, p)
            main.set_pose(pos=eye, lookat=look)
            onboard.move_to_attach()
            img = main.render(rgb=True, antialiasing=True)[0]
            ob = onboard.render(rgb=True, depth=True)
            writer.append_data(compose(img, "Genesis", label, (vx, vy, wz), (p[0], p[1], yaw), t,
                                       ob[0], depth_to_rgb(ob[1]), pts, imu))
            frames += 1
            next_frame += 1 / 30
            if frames % 60 == 0:
                print(f"  frame {frames}  t={t:.1f}s  ({time.time() - wall:.0f}s wall)", flush=True)
    if writer is not None:
        writer.close()
        print("video:", a.record, f"({frames} frames)")
    L = np.array(log)
    print(f"simulated {t:.1f} s in {time.time() - wall:.0f} s | final x={L[-1,4]:.2f} y={L[-1,5]:.2f} yaw={math.degrees(L[-1,6]):.1f} deg")
    if a.csv:
        np.savetxt(a.csv, L, delimiter=",", header="t,cmd_vx,cmd_vy,cmd_wz,gt_x,gt_y,gt_yaw", comments="", fmt="%.5f")


def parallel(a):
    """Batched rollouts with random holonomic commands, e.g. to collect odometry-learning data."""
    n = a.n_envs
    scene, robot, _, idx = build(n, False, None, a.backend, "plain")
    rng = np.random.default_rng(0)
    steps, n_sub = int(a.seconds / 0.02), 10
    cmd = np.zeros((n, 3))
    t0 = time.time()
    for k in range(steps):
        if k % 50 == 0:   # new random command every second
            cmd = rng.uniform([-0.4, -0.3, -1.0], [0.4, 0.3, 1.0], size=(n, 3))
        robot.control_dofs_velocity(np.clip(ik(cmd[:, 0], cmd[:, 1], cmd[:, 2]), -MAX_W, MAX_W), idx)
        for _ in range(n_sub):
            scene.step()
    el = time.time() - t0
    p = to_np(robot.get_pos())
    print(f"{n} envs x {a.seconds:.0f} s simulated in {el:.1f} s -> {n * a.seconds / el:.1f}x real time aggregate")
    print("final xy spread [m]:", np.round(p[:, :2].std(0), 2))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--record", help="output .mp4 (main view + onboard Orbbec RGB/depth)")
    ap.add_argument("--csv")
    ap.add_argument("--viewer", action="store_true")
    ap.add_argument("--scene", default="lab", choices=["lab", "plain"])
    ap.add_argument("--renderer", default="rasterizer", choices=["rasterizer", "raytracer"],
                    help="raytracer = path tracing with LuisaRender (NVIDIA GPU only)")
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--parallel", action="store_true")
    ap.add_argument("--n-envs", type=int, default=16)
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--backend", default="cpu", choices=["cpu", "gpu"])
    a = ap.parse_args()
    parallel(a) if a.parallel else scripted(a)


if __name__ == "__main__":
    main()
