#!/usr/bin/env python3
"""Which sensor tells the students the physics step? (train_gap.py: strafe error 10 cm at 5 ms, 44 cm at 2 ms.)
  1. STAT: the Kalman controller strafes; per sensor channel, mean |time average| and std over time, for two slips.
  2. SWAP: the student strafes with one sensor group replaced by its ideal value; end |e|.
Run once per --dt and compare.

  python sim/genesis/rl/dt_probe.py --dt 0.002 --policy s14:runs/s14_res/last.pt
"""
import argparse
import os
import sys

import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import classical  # noqa: E402
from check_dt import load_policy  # noqa: E402
from holodex_env import PRIV, EnvCfg, HolodexEnv  # noqa: E402
from train_student import ODOM_PRESETS  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--backend", default="cuda")
ap.add_argument("--n-envs", type=int, default=2048)
ap.add_argument("--dt", type=float, required=True)
ap.add_argument("--kf", default="runs/classical/kf.pt")
ap.add_argument("--policy", action="append", default=[], metavar="TAG:CKPT")
a = ap.parse_args()
env = HolodexEnv(a.n_envs, EnvCfg(dt=a.dt, pos_err_max=3.0, rolling_per_env=True, roller_rolling_friction=(5e-3,) * 2,
                                  friction_surface=(0.4, 1.2), com_shift_y=(0.0, 0.0), payload_kg=(0.0, 0.0)), backend=a.backend, seed=0)
env.cmd_steps = 10 ** 9
ar, dev, NOM = torch.arange(env.n, device=env.dev), env.dev, dict(ODOM_PRESETS["gicp_v2"])
NAMES = "gyro_x gyro_y gyro_z acc_x acc_y acc_z grav_x grav_y grav_z w_fl w_fr w_rl w_rr".split()


def start(slip):
    env.cfg.roller_rolling_friction = (slip, slip)
    torch.manual_seed(7)
    env.reset_idx(ar)
    env.cmd[:] = torch.tensor((0.0, 0.3, 0.0), device=dev)
    return env.observe()


with torch.no_grad():
    for slip in (5e-4, 5e-3):
        obs, priv = start(slip)
        act = classical.load(a.kf, env, NOM)
        xs = []
        for t in range(300):
            obs, priv, *_ = env.step(act(obs, priv))
            if t >= 150:
                xs.append(torch.cat([obs[:, 3:12], obs[:, 12:16]], -1))
        x = torch.stack(xs)
        mean, std = x.mean(0), x.std(0)
        print(f"STAT dt {a.dt} slip {slip:.0e} " + " ".join(
            f"{n}:{mean[:, i].mean():.3f}/{std[:, i].mean():.4f}" for i, n in enumerate(NAMES)), flush=True)
    ideal = dict(none=lambda o: None,
                 accel=lambda o: o[:, 6:9].copy_(torch.tensor((0.0, 0.0, 9.81), device=dev).expand(len(o), 3)),
                 gyro_xy=lambda o: o[:, 3:5].zero_(),
                 gravity=lambda o: o[:, 9:12].copy_(torch.tensor((0.0, 0.0, -9.81), device=dev).expand(len(o), 3)),
                 wheels=lambda o: o[:, 12:16].copy_(env.wheel_target),
                 all4=lambda o: [ideal[k](o) for k in ("accel", "gyro_xy", "gravity", "wheels")])
    grp = ar % len(ideal)
    for p in a.policy:
        tag, ck = p.split(":")
        obs, priv = start(5e-3)
        act = load_policy(ck, env, NOM)
        for t in range(500):
            o = obs.clone()
            for i, f in enumerate(ideal.values()):
                part = o.clone()
                f(part)
                o = torch.where((grp == i)[:, None], part, o)
            obs, priv, *_ = env.step(act(o, priv))
        e = 100 * priv[:, PRIV["pos_err"]].norm(dim=-1)
        print(f"SWAP dt {a.dt} {tag} " + " ".join(f"{k}:{e[grp == i].mean():.1f}" for i, k in enumerate(ideal)), flush=True)
