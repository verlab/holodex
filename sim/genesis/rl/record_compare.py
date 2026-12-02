#!/usr/bin/env python3
"""Side-by-side video: today's robot (firmware IK only) vs the RL teacher, same physics, battery CoM off by +3 cm.

Both robots get the same command sequence (strafe left ~2 m, then forward). Arrows show the commanded heading
(green) and each robot's actual heading; trails show the path.

  python sim/genesis/rl/record_compare.py --policy runs/teacher/last.pt --out docs/media/teacher_vs_ik.mp4
"""
import argparse
import math
import os
import sys

import cv2
import imageio
import numpy as np
import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from holodex_env import PRIV, EnvCfg, HolodexEnv  # noqa: E402
from train_teacher import ActorCritic  # noqa: E402

# ~2 m of strafe = the real robot's worst case (up to pi/3 heading error), then straight ahead
SEGMENTS = [(7.0, (0.0, 0.3, 0.0), "strafe left 0.3 m/s"), (3.0, (0.3, 0.0, 0.0), "forward 0.3 m/s")]
COL = {0: (1.0, 0.45, 0.1), 1: (0.15, 0.45, 1.0)}           # IK orange, teacher blue (RGB 0-1)
NAMES = {0: "Firmware IK (today)", 1: "RL teacher"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", required=True)
    ap.add_argument("--out", default="teacher_vs_ik.mp4")
    ap.add_argument("--backend", default="cpu")
    ap.add_argument("--com-x", type=float, default=0.03, help="battery CoM error [m]")
    ap.add_argument("--friction", type=float, default=0.7)
    ap.add_argument("--fps", type=int, default=25)
    a = ap.parse_args()
    # fixed physics: every range collapsed to one value, identical for both robots
    cfg = EnvCfg(dt=0.002, episode_s=1e4, friction_surface=(a.friction,) * 2, friction_wheel=(1.0, 1.0),
                 com_shift_x=(a.com_x,) * 2, roller_rolling_friction=(5e-3, 5e-3), com_shift_y=(0.0, 0.0), payload_kg=(0.0, 0.0), motor_torque=(3.0, 3.0))
    env = HolodexEnv(2, cfg, backend=a.backend, camera_res=(1280, 720), env_spacing=(-2.4, 0.0))   # IK on top, teacher below
    ck = torch.load(a.policy, map_location=env.dev)
    env.cfg.action_scale = ck.get("action_scale", 5.0)
    ac = ActorCritic(ck["n_in"], ck["n_act"]).to(env.dev)
    ac.load_state_dict(ck["model"])
    off = np.asarray(env.scene.envs_offset)                   # render-only offset of each env
    obs, priv = env.reset()
    env.cmd_steps = 10 ** 9
    writer = imageio.get_writer(a.out, fps=a.fps, codec="libx264", quality=8, macro_block_size=8)
    every = round(1 / (a.fps * cfg.ctrl_dt))
    trail = {0: [], 1: []}
    eye = None
    k = 0
    for dur, cmd, label in SEGMENTS:
        env.cmd[:] = torch.tensor(cmd, device=env.dev)
        for _ in range(round(dur / cfg.ctrl_dt)):
            with torch.no_grad():
                act = ac.dist(torch.cat([obs, priv[:, :ck["n_in"] - env.num_obs]], -1)).mean   # v2: no pos_err
            act[0] = 0.0                                      # env 0 = firmware IK only
            obs, priv, *_ = env.step(act)
            k += 1
            if k % every:
                continue
            pos = env.robot.get_pos().cpu().numpy() + off
            yaw = env.yaw().cpu().numpy()
            herr = np.degrees(priv[:, PRIV["heading_err"]][:, 0].cpu().numpy())
            env.scene.clear_debug_objects()
            for i in (0, 1):
                trail[i].append(pos[i].copy())
                c = COL[i]
                env.scene.draw_debug_spheres(np.array(trail[i][::2]) * [1, 1, 0] + [0, 0, 0.005], radius=0.012,
                                             color=(*c, 0.9))
                top = pos[i] + [0, 0, 0.25]
                env.scene.draw_debug_arrow(top, (0.45, 0.0, 0.0), radius=0.008, color=(0.1, 0.8, 0.2, 0.9))
                env.scene.draw_debug_arrow(top, (0.45 * math.cos(yaw[i]), 0.45 * math.sin(yaw[i]), 0.0),
                                           radius=0.012, color=(*c, 1.0))
            mid = pos.mean(0)
            want = mid + np.array([-1.2, 0.0, 6.0])           # almost top-down, robot front = screen up
            eye = want if eye is None else eye + 0.1 * (want - eye)
            env.cam.set_pose(pos=eye - off[0], lookat=mid - off[0], up=(1.0, 0.0, 0.0))   # the camera adds env 0's offset itself
            img = np.ascontiguousarray(env.cam.render(rgb=True)[0])
            t = k * cfg.ctrl_dt
            cv2.rectangle(img, (0, 0), (1280, 92), (255, 255, 255), -1)
            cv2.putText(img, f"t = {t:4.1f} s   command: {label}   battery CoM +{a.com_x * 100:.0f} cm   "
                        f"green = commanded heading", (16, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (30, 30, 30), 2)
            for i in (0, 1):
                rgb = tuple(int(255 * v) for v in COL[i])  
                cv2.putText(img, f"{NAMES[i]}: heading error {herr[i]:+5.1f} deg", (16 + 620 * i, 72),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.75, rgb, 2)
            writer.append_data(img)
    writer.close()
    print(f"video: {a.out}  final heading error IK {herr[0]:+.1f} deg, teacher {herr[1]:+.1f} deg")


if __name__ == "__main__":
    main()
