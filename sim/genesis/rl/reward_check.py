#!/usr/bin/env python3
"""Do the teachers earn the reward they were trained for, and is that reward J? Mean action of each policy, same disturbances and robots drawn as in
training (robot chain); prints the reward per episode of 20 s, its terms and the mean errors.
usage: reward_check.py OUT_TXT TAG:CKPT [TAG:CKPT ...]"""
import sys

import torch

from holodex_env import EnvCfg, HolodexEnv
from train_teacher import ActorCritic, TrueState

PER = 512
pols = [x.split(":") for x in sys.argv[2:]]
cfg = EnvCfg(dt=0.005, pos_err_max=1.0, ref_jump_p=0.5, rolling_per_env=True, rolling_log=True, roller_rolling_friction=(1e-4, 2e-3), patch_rate=0.15,
             push_rate=0.1, clean_prob=0.2, robot_chain=True, motor_kv=40.0, priv_inflight=True)
cfg.reward_scales.update(heading=1.0, position_far=5.0, action_rate=-0.3)
aligned = dict(cfg.reward_scales, heading_far=5.0, track_lin_fine=0.0)
env = HolodexEnv(PER * len(pols), cfg, backend="cuda", seed=5)
env.cfg.action_scale = 10.0
acs = []
for tag, p in pols:
    ck = torch.load(p, map_location=env.dev, weights_only=False)
    ac = ActorCritic(ck["n_in"], ck["n_act"], TrueState(env.IK) if ck.get("base") else None).to(env.dev)
    ac.load_state_dict(ck["model"])
    acs.append((ac, ck["n_in"]))
sums, n = {}, 1000
obs, priv = env.reset()
with torch.no_grad():
    for t in range(n):
        x = torch.cat([obs, priv], -1)
        raw = torch.cat([ac.dist(x[i * PER:(i + 1) * PER, :k]).mean for i, (ac, k) in enumerate(acs)])
        act = raw.clamp(-1, 1)
        obs, priv, _, _, info = env.step(act)
        terms = dict(info["rew_terms"], abs_h=-info["rew_terms"]["heading_far"], abs_e=-info["rew_terms"]["position_far"],
                     sat=(raw.abs() > 1).float().mean(-1), raw=raw.abs().mean(-1))      # sat: share of wheels past the clip
        for k, v in terms.items():
            sums[k] = sums.get(k, 0) + v.view(len(pols), PER) / n
f = open(sys.argv[1], "w")
for i, (tag, _) in enumerate(pols):
    m = {k: v[i].mean().item() for k, v in sums.items()}
    tot = lambda s: 20 * sum(s.get(k, 0.0) * v[i] for k, v in sums.items())  # noqa: E731
    a, b = tot(cfg.reward_scales), tot(aligned)
    line = (f"{tag:6s} reward {a.mean():.2f} +- {a.std() / PER ** 0.5:.2f} | aligned {b.mean():.2f} | |e| {100 * m['abs_e']:.2f} cm |h| {57.3 * m['abs_h']:.2f} deg"
            f" J-like {100 * (m['abs_e'] + m['abs_h']):.2f} | " + " ".join(f"{k} {v:.3f}" for k, v in m.items() if k not in ("abs_e", "abs_h")))
    print(line, file=f, flush=True)
print("REWARDCHECKDONE", file=f, flush=True)
