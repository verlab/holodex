#!/usr/bin/env python3
"""Does a controller adapt to the wheels? Position error after 5 s for several slips (roller rolling friction), ~1 min.

Teacher v4 looked good at 5e-3, the only slip in odom_stress, and was bad everywhere else (2026-12-12). Run this
before distilling a teacher. 0.3 m/s of strafe is physically reachable up to ~7e-3.

  python sim/genesis/rl/slip_sweep.py --policy v4:runs/teacher4_bb8/model_00400.pt --policy v7:runs/teacher7/last.pt
Then the reference jumps 20 cm (left or right) and 3 s later the error is measured again: v7 tracked well but never came back.
Prints per slip: error cm / heading deg > error cm after the jump; last line = SCORE tag mean worst-strafe mean-after-jump | change of the wheel command per step (smoothness).
"""
import argparse
import os
import sys

import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from check_dt import load_policy  # noqa: E402
from holodex_env import PRIV, EnvCfg, HolodexEnv  # noqa: E402

CMDS = dict(strafe_l=(0, 0.3, 0), strafe_r=(0, -0.3, 0), fwd=(0.3, 0, 0), turn=(0.3, 0, 0.6), stand=(0, 0, 0))

ap = argparse.ArgumentParser()
ap.add_argument("--backend", default="cuda")
ap.add_argument("--n-envs", type=int, default=1024)
ap.add_argument("--policy", action="append", default=[], metavar="TAG:CKPT")
ap.add_argument("--slips", default="1e-4,5e-4,2e-3,3.5e-3,5e-3,7e-3")
a = ap.parse_args()
env = HolodexEnv(a.n_envs, EnvCfg(dt=0.005, roller_rolling_friction=(5e-3,) * 2, pos_err_max=1e9,
                                  friction_surface=(0.4, 1.2), com_shift_y=(0.0, 0.0), payload_kg=(0.0, 0.0)),
                 backend=a.backend, seed=0)
env.cmd_steps = 10 ** 9
ar = torch.arange(env.n, device=env.dev)
pol = dict(ik=load_policy("", env))
scales = set()
for p in a.policy:
    tag, ck = p.split(":")
    pol[tag] = load_policy(ck, env)
    scales.add(env.cfg.action_scale)
assert len(scales) <= 1, scales
group, score, rough = ar % len(pol), {t: [] for t in pol}, {t: [] for t in pol}
for r in map(float, a.slips.split(",")):
    env.cfg.roller_rolling_friction = (r, r)
    env._resample_rolling()
    out = {t: "" for t in pol}
    for name, cmd in CMDS.items():
        torch.manual_seed(5)
        env.reset_idx(ar)
        env.cmd[:] = torch.tensor(cmd, dtype=torch.float32, device=env.dev)
        for f in pol.values():
            f.reset()
        obs, priv = env.observe()
        da, prev = torch.zeros(env.n, device=env.dev), None
        with torch.no_grad():
            for k in range(400):
                act = torch.stack([f(obs, priv) for f in pol.values()], 1)[ar, group].clamp(-1, 1)
                if 100 <= k < 250:                       # steady part: how much the wheel command changes per 20 ms step
                    da += (act - prev).abs().mean(-1) * env.cfg.action_scale / 150
                prev = act
                obs, priv, *_ = env.step(act)
                if k == 249:
                    e, h = 100 * priv[:, PRIV["pos_err"]].norm(dim=-1), 57.2958 * priv[:, PRIV["heading_err"]][:, 0].abs()
                    env.pos_ref[:, 1] += torch.where(ar // len(pol) % 2 == 0, 0.2, -0.2)
                    obs, priv = env.observe()
        ej = 100 * priv[:, PRIV["pos_err"]].norm(dim=-1)
        for i, t in enumerate(pol):
            m = e[group == i].mean().item()
            j = ej[group == i].mean().item()
            out[t] += f" {name} {m:5.1f}/{h[group == i].mean().item():4.1f}>{j:4.1f}"
            rough[t].append(da[group == i].mean().item())
            score[t].append((m, name.startswith("strafe"), j))
    for t in pol:
        print(f"SLIP {r:.1e} {t:8s}{out[t]}", flush=True)
for t, v in score.items():
    print(f"SCORE {t} {sum(x for x, _, _ in v) / len(v):.1f} {max(x for x, s, _ in v if s):.1f} "
          f"{sum(j for _, _, j in v) / len(v):.1f} | change per step {sum(rough[t]) / len(rough[t]):.2f} rad/s", flush=True)
