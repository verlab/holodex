#!/usr/bin/env python3
"""Why does a policy win in training and lose in odom_stress? Changes one thing at a time between the two: commands, odometry,
physics. Prints, per controller: reward/s (the PPO fine-tuning reward), mean |e| and |e| after 10 s, also split by slip, and the
error along the command (negative = lags behind), then the reward terms.

  python sim/genesis/rl/train_gap.py --policy kf:ctl@runs/classical/kf.pt --policy s14:runs/s14_res/last.pt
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
ap.add_argument("--policy", action="append", default=[], metavar="TAG:CKPT")
ap.add_argument("--dt", type=float, default=0.005, help="physics step; training uses 0.005, odom_stress 0.002")
ap.add_argument("--global-rolling", action="store_true", help="slip set on the rollers as in odom_stress, not per robot on the floor")
ap.add_argument("--cases", default="", help="comma-separated indices of CASES")
a = ap.parse_args()
TRAIN = dict(friction_surface=(0.3, 1.2), com_shift_y=(-0.02, 0.02), payload_kg=(0.0, 2.0), roller_rolling_friction=(1e-4, 7e-3))
EVAL = dict(friction_surface=(0.4, 1.2), com_shift_y=(0.0, 0.0), payload_kg=(0.0, 0.0), roller_rolling_friction=(5e-3, 5e-3))
cfg = EnvCfg(dt=a.dt, pos_err_max=3.0, rolling_per_env=not a.global_rolling, rolling_log=True, **TRAIN)
cfg.reward_scales.update(heading=1.0, position_far=5.0, action_rate=-0.3)
env = HolodexEnv(a.n_envs, cfg, backend=a.backend, seed=0)
ar, dev = torch.arange(env.n, device=env.dev), env.dev
NOM = dict(ODOM_PRESETS["gicp_v2"])
MIX = dict(NOM, mix=True)
STRAFE = (0.0, 0.3, 0.0)
CASES = [("train: cmd 3 s, mix", TRAIN, MIX, None, 150), ("cmd 10 s, mix", TRAIN, MIX, None, 10 ** 9),
         ("strafe 10 s, mix", TRAIN, MIX, STRAFE, 10 ** 9), ("cmd 3 s, nominal", TRAIN, NOM, None, 150),
         ("strafe 10 s, nominal", TRAIN, NOM, STRAFE, 10 ** 9), ("eval: strafe, nominal, 5e-3", EVAL, NOM, STRAFE, 10 ** 9)]
CASES = [CASES[int(i)] for i in a.cases.split(",")] if a.cases else CASES
tags = [p.split(":")[0] for p in a.policy]
group = ar % len(tags)
for name, phys, odom, cmd, every in CASES:
    for k, v in phys.items():
        setattr(env.cfg, k, v)
    torch.manual_seed(7)
    env._resample_rolling()                                  # only acts with --global-rolling
    env.reset_idx(ar)
    env.cmd_steps = every
    if cmd:
        env.cmd[:] = torch.tensor(cmd, device=dev)
    acts = []
    for p in a.policy:
        ck = p.split(":")[1]
        if ck.startswith("ctl@"):
            acts.append(classical.load(ck[4:], env, odom))
        else:
            acts.append(load_policy(ck, env, None if odom.get("mix") else odom))
    slip = (env.rolling if a.global_rolling else env.rolling[:, 0]) * env.friction.mean(-1)
    hi = slip > 2.5e-3
    obs, priv = env.observe()
    tot, rew, terms = torch.zeros(env.n, device=dev), torch.zeros(env.n, device=dev), {}
    with torch.no_grad():
        for t in range(500):
            act = torch.stack([f(obs, priv) for f in acts], 1)[ar, group]
            obs, priv, r, done, info = env.step(act)
            tot += 100 * priv[:, PRIV["pos_err"]].norm(dim=-1) / 500
            rew += r / 10
            for k, v in info["rew_terms"].items():
                terms[k] = terms.get(k, 0) + v / (1 if v.dim() else 1) * torch.ones(env.n, device=dev) / 500
    e = 100 * priv[:, PRIV["pos_err"]]
    u = env.cmd[:, :2] / env.cmd[:, :2].norm(dim=-1, keepdim=True).clamp(min=1e-6)
    along = (e * u).sum(-1)
    for i, tag in enumerate(tags):
        m = group == i
        f = lambda x, s: x[m & s].mean().item()  # noqa: E731
        al = torch.ones_like(m)
        print(f"GAP dt {a.dt} {'global' if a.global_rolling else 'per-robot'} {name:28s} {tag:9s} rew/s {f(rew, al):6.3f} (hi {f(rew, hi):6.3f} lo {f(rew, ~hi):6.3f}) mean|e| {f(tot, al):5.1f} "
              f"end|e| {f(e.norm(dim=-1), al):5.1f} (hi {f(e.norm(dim=-1), hi):5.1f} lo {f(e.norm(dim=-1), ~hi):5.1f}) along {f(along, al):6.1f} | "
              + " ".join(f"{k}:{f(v, al):.3g}" for k, v in terms.items()), flush=True)
print("GAPDONE")
