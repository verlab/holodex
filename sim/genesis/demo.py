#!/usr/bin/env python3
"""HoloDex in Genesis (genesis-world).

Loads the same MJCF used by MuJoCo (description/holodex_description/mjcf/holodex.xml, 56 passive
rollers) and drives it with the firmware inverse kinematics.

  python3 demo.py                                  # scripted demo, prints tracking
  python3 demo.py --record genesis_demo.mp4        # + follow-camera video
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
from demo_profile import SEGMENTS, command  # noqa: E402  (same profile as the MuJoCo and Gazebo demos)

WHEEL_JOINTS = ["fl_wheel_joint", "fr_wheel_joint", "rl_wheel_joint", "rr_wheel_joint"]
R, K = 0.0625, 0.192 + 0.215       # wheel radius, lx + ly (config/holodex.yaml)
MAX_W, MAX_DW = 25.0, 50.0         # firmware limits [rad/s], [rad/s^2]
Z0 = R + 0.004


def ik(vx, vy, wz):
    """Firmware inverse kinematics; works on scalars or batched arrays."""
    k = K * wz
    return np.stack([vx - vy - k, vx + vy + k, vx + vy - k, vx - vy + k], axis=-1) / R


def build(n_envs, viewer, record, backend):
    gs.init(backend=gs.gpu if backend == "gpu" else gs.cpu, logging_level="warning")
    scene = gs.Scene(
        sim_options=gs.options.SimOptions(dt=0.002),
        rigid_options=gs.options.RigidOptions(enable_self_collision=False),
        viewer_options=gs.options.ViewerOptions(camera_pos=(-1.5, -1.5, 1.2), camera_lookat=(0.4, 0.3, 0.1), refresh_rate=60),
        vis_options=gs.options.VisOptions(show_world_frame=False, ambient_light=(0.35, 0.35, 0.35)),
        show_viewer=viewer,
    )
    scene.add_entity(gs.morphs.Plane(), surface=gs.surfaces.Default(color=(0.8, 0.8, 0.78)))
    for pos, size in [((2.2, 0.9, 0.2), (0.4, 0.4, 0.4)), ((2.0, -1.2, 0.25), (0.5, 0.5, 0.5))]:
        scene.add_entity(gs.morphs.Box(pos=pos, size=size, fixed=True), surface=gs.surfaces.Default(color=(0.75, 0.55, 0.3)))
    robot = scene.add_entity(gs.morphs.MJCF(file=MJCF, pos=(0, 0, Z0)))
    cam = scene.add_camera(res=(1280, 720), pos=(-1.4, -1.2, 0.9), lookat=(0, 0, 0.1), fov=45, GUI=False) if record else None
    scene.build(n_envs=n_envs) if n_envs > 1 else scene.build()
    idx = [robot.get_joint(n).dofs_idx_local[0] for n in WHEEL_JOINTS]
    robot.set_dofs_kv(np.full(4, 4.0), idx)
    robot.set_dofs_force_range(np.full(4, -3.0), np.full(4, 3.0), idx)
    return scene, robot, cam, idx


def to_np(x):
    return x.cpu().numpy() if hasattr(x, "cpu") else np.asarray(x)


def yaw_of(q):
    q = np.atleast_2d(q)
    return np.arctan2(2 * (q[:, 0] * q[:, 3] + q[:, 1] * q[:, 2]), 1 - 2 * (q[:, 2] ** 2 + q[:, 3] ** 2))


def scripted(a):
    scene, robot, cam, idx = build(1, a.viewer, a.record, a.backend)
    print(f"robot mass {float(to_np(robot.get_mass())):.2f} kg, {robot.n_dofs} dofs ({robot.n_dofs - 10} roller joints)")
    dt_ctrl, n_sub = 0.02, 10
    T = sum(s[0] for s in SEGMENTS)
    w_target = np.zeros(4)
    t, frames, next_frame, wall = 0.0, 0, 0.0, time.time()
    if cam is not None:
        cam.start_recording(save_to_filename=a.record, fps=30)
    log = []
    while t < T:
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
        if cam is not None and t >= next_frame:
            cam.set_pose(pos=(p[0] - 1.4, p[1] - 1.2, 0.9), lookat=(p[0], p[1], 0.08))
            cam.render()
            frames += 1
            next_frame += 1 / 30
    if cam is not None:
        cam.stop_recording()
        print("video:", a.record, f"({frames} frames)")
    L = np.array(log)
    print(f"simulated {t:.1f} s in {time.time() - wall:.0f} s | final x={L[-1,4]:.2f} y={L[-1,5]:.2f} yaw={math.degrees(L[-1,6]):.1f} deg")
    if a.csv:
        np.savetxt(a.csv, L, delimiter=",", header="t,cmd_vx,cmd_vy,cmd_wz,gt_x,gt_y,gt_yaw", comments="", fmt="%.5f")


def parallel(a):
    """Batched rollouts with random holonomic commands, e.g. to collect odometry-learning data."""
    n = a.n_envs
    scene, robot, _, idx = build(n, False, None, a.backend)
    rng = np.random.default_rng(0)
    steps, n_sub, dt_ctrl = int(a.seconds / 0.02), 10, 0.02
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
    ap.add_argument("--record")
    ap.add_argument("--csv")
    ap.add_argument("--viewer", action="store_true")
    ap.add_argument("--parallel", action="store_true")
    ap.add_argument("--n-envs", type=int, default=16)
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--backend", default="cpu", choices=["cpu", "gpu"])
    a = ap.parse_args()
    parallel(a) if a.parallel else scripted(a)


if __name__ == "__main__":
    main()
