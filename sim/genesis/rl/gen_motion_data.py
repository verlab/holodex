#!/usr/bin/env python3
"""Stage-1 data for the motion encoder: robots drive random commands among random obstacles and record what the
onboard depth camera sees, with the true body motion.

Drivers: the firmware IK plus a small random residual (OU noise, so wheels slip and lag like a learned policy
would make them), or a teacher checkpoint (--teacher) with the same noise on top. Physics randomized as in training.

Per shard, for every capture t and env n: clean depth (fp16, the sensor model is applied at training time), episode
id (pairs never cross a reset), cumulative body twist summed per control step (label = difference / steps), scene type,
camera tilt, and the 16-step proprio obs window (for a later fused encoder).

  python sim/genesis/rl/gen_motion_data.py --backend cuda --n-envs 1024 --shards 20 --out runs/motion_data
  python sim/genesis/rl/gen_motion_data.py ... --pitch 10 10 --out runs/motion_data_p10     # one fixed tilt
"""
import argparse
import dataclasses
import math
import os
import sys
import time

import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from depth_env import DepthCfg, DepthEnv  # noqa: E402
from holodex_env import EnvCfg  # noqa: E402
from train_student import push  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", default="cpu")
    ap.add_argument("--renderer", default="batch", choices=["batch", "raster"])
    ap.add_argument("--dt", type=float, default=0.005)
    ap.add_argument("--n-envs", type=int, default=1024)
    ap.add_argument("--res", type=int, nargs=2, default=(128, 96))
    ap.add_argument("--pitch", type=float, nargs=2, default=(0.0, 0.0), help="camera tilt range, deg down")
    ap.add_argument("--shards", type=int, default=20)
    ap.add_argument("--caps", type=int, default=32, help="captures per shard (x n-envs frames)")
    ap.add_argument("--residual", type=float, default=0.2, help="std of the OU residual action")
    ap.add_argument("--teacher", default="")
    ap.add_argument("--hist", type=int, default=16)
    ap.add_argument("--out", required=True)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    dcfg = DepthCfg(res=tuple(a.res), renderer=a.renderer, noise=False, pitch=tuple(math.radians(p) for p in a.pitch))
    env = DepthEnv(a.n_envs, EnvCfg(dt=a.dt), dcfg, backend=a.backend, seed=a.seed)
    dev, N = env.dev, env.n
    teacher = None
    if a.teacher:
        from train_teacher import ActorCritic
        tk = torch.load(a.teacher, map_location=dev)
        teacher = ActorCritic(tk["n_in"], tk["n_act"]).to(dev).eval()
        teacher.load_state_dict(tk["model"])
    obs, priv = env.reset()
    env.step_count[:] = torch.randint(0, env.max_steps, (N,), device=dev)   # desync the resets
    hist = obs[:, None].repeat(1, a.hist, 1)
    noise = torch.zeros(N, 4, device=dev)
    meta = dict(every=env.every, ctrl_dt=env.cfg.ctrl_dt, res=dcfg.res, dcfg=dataclasses.asdict(dcfg),
                teacher=a.teacher, residual=a.residual)
    t0 = time.time()
    for s in range(a.shards):
        rec = {k: [] for k in ("depth", "ep", "cum", "scene", "pitch", "obs")}
        while len(rec["depth"]) < a.caps:
            noise = 0.9 * noise + math.sqrt(1 - 0.81) * a.residual * torch.randn_like(noise)
            with torch.no_grad():
                act = noise if teacher is None else teacher.dist(torch.cat([obs, priv], -1)).mean + noise
            obs, priv, _, done, _ = env.step(act)
            hist = push(hist, obs, done)
            if env.since_cap == 0:                              # captured this step
                i = env._slot(0)
                for k, v in (("depth", env.frames[i]), ("ep", env.frame_ep[i]), ("cum", env.frame_cum[i]),
                             ("scene", env.scene_type), ("pitch", env.cam_pitch), ("obs", hist.half())):
                    rec[k].append(v.clone().cpu())
        path = os.path.join(a.out, f"shard_{a.seed:02d}_{s:04d}.pt")
        torch.save({**{k: torch.stack(v) for k, v in rec.items()}, "meta": meta}, path)
        print(f"{path}: {a.caps} x {N} frames, {(s + 1) * a.caps * N / (time.time() - t0):,.0f} frames/s", flush=True)


if __name__ == "__main__":
    main()
