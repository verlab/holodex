#!/usr/bin/env python3
"""The Kalman controller inside Odom(kf=...) must drive like the standalone one, also after a partial reset.
  python sim/genesis/rl/test_kf_feats.py --kf runs/classical/kf.pt"""
import argparse
import os
import sys

import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import classical  # noqa: E402
from holodex_env import PRIV, EnvCfg, HolodexEnv  # noqa: E402
from train_student import ODOM_PRESETS, Odom  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--kf", required=True)
ap.add_argument("--backend", default="cuda")
ap.add_argument("--n-envs", type=int, default=1200)
a = ap.parse_args()
env = HolodexEnv(a.n_envs, EnvCfg(dt=0.005, roller_rolling_friction=(5e-4, 5e-3), rolling_per_env=True, pos_err_max=1e9,
                                  payload_kg=(0.0, 0.0)), backend=a.backend, seed=0)
env.cmd_steps, env.max_steps = 10 ** 9, 10 ** 9
kw, ar = ODOM_PRESETS["gicp_v2"], torch.arange(env.n, device=env.dev)
alone = classical.load(a.kf, env, kw)
emb = Odom(**kw, mem=True, kf=a.kf)
g = ar % 3                                                   # 0 standalone, 1 and 2 embedded (all restarted through `done` after 3 s of driving)
none = torch.zeros(env.n, dtype=torch.bool, device=env.dev)


def run(cmd, steps, done):
    env.cmd[:] = torch.tensor(cmd, device=env.dev)
    obs, priv = env.observe()
    for k in range(steps):
        f = emb(obs, priv, done if k == 0 else none)
        assert f.shape[1] == 21 + emb.out_dim and torch.isfinite(f).all()
        obs, priv, *_ = env.step(torch.where((g == 0)[:, None], alone(obs, priv), f[:, -4:]))
    e = 100 * priv[:, PRIV["pos_err"]].norm(dim=-1)
    return e, f


with torch.no_grad():
    env.reset()
    run((0.0, 0.3, 0.5), 150, none)
    env.reset_idx(ar)
    alone.reset()
    emb_done = torch.ones_like(none)
    e, f = run((0.0, 0.3, 0.0), 500, emb_done)
m = [e[g == i].mean().item() for i in range(3)]
se = e.std().item() / (env.n / 3) ** 0.5
print("strafe 10 s, error cm: standalone %.2f, embedded %.2f and %.2f, restarted through done (standard error %.2f)" % (*m, se))
est = (f[:, 32:34] / 10 - env.observe()[1][:, PRIV["pos_err"]]).norm(dim=-1)      # one control step apart
print("estimate vs true position error: %.1f cm" % (100 * est[g > 0].mean().item()))
assert abs(m[0] - (m[1] + m[2]) / 2) < 5 * se, "embedded filter drives differently"
print("KFFEATS OK")
