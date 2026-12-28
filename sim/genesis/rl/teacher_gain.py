#!/usr/bin/env python3
"""Static feedback gain of a teacher's mean action (tensors only, no simulation): finite differences on the true heading and position errors around
the nominal state, all other inputs held. Printed per command (4 directions, turning, stopped) with the largest gain an integrator controlled
at 50 Hz tolerates for each delay.   usage: teacher_gain.py CKPT [CKPT ...]"""
import math
import os
import sys

import torch

import train_teacher as tt
from holodex_env import IK, PRIV

N_OBS = tt.N_OBS
ik = torch.tensor(IK)
fk = torch.linalg.pinv(ik)
CMDS = [(0.25, 0, 0), (0, 0.25, 0), (-0.25, 0, 0), (0, -0.25, 0), (0, 0, 0.5), (0, 0, 0)]
print("limit [1/s] for delays of 0..6 steps:", [round(2 * math.sin(math.pi / (2 * (2 * d + 1))) / 0.02, 1) for d in range(7)])
for path in sys.argv[1:]:
    ck = torch.load(path, map_location="cpu", weights_only=False)
    n, s = ck["n_in"], ck["action_scale"]
    ac = tt.ActorCritic(n, ck["n_act"], tt.TrueState(ik) if ck.get("base") else None, ck.get("std_max", 1.0))
    ac.load_state_dict(ck["model"])
    for delay in ((0, 3, 4) if ck.get("priv_inflight") else (None,)):
        rows, h0 = [], N_OBS + PRIV["heading_err"].start
        p0 = N_OBS + PRIV["pos_err"].start
        for cmd in CMDS:
            c = torch.tensor(cmd, dtype=torch.float32)
            x = ac.norm.mean.clone().float()
            x[:3], x[3:6], x[12:16], x[20] = c, torch.tensor([0, 0, cmd[2]]), ik @ c, 0
            x[h0], x[N_OBS + PRIV["twist"].start:N_OBS + PRIV["twist"].stop], x[p0:p0 + 2] = 0, c, 0
            if n > 40:                                                  # in-flight block: the nominal command everywhere
                x[-37:-5] = torch.cat([ik @ c / 6.4 if i < delay else torch.zeros(4) for i in range(8)])
                x[-5:-1], x[-1] = ik @ c / 6.4, delay / 8

            def twist(dh=0.0, dx=0.0, dy=0.0):
                y = x.clone()
                y[h0] += dh
                y[20] += dh                                             # the BNO heading the policy also sees
                y[p0] += dx
                y[p0 + 1] += dy
                with torch.no_grad():
                    return fk @ (s * ac.dist(y[None]).mean[0].clamp(-1, 1))

            rows.append([-(twist(h)[2] - twist(-h)[2]).item() / (2 * h) for h in (0.01, 0.05)]
                        + [-(twist(0, e)[0] - twist(0, -e)[0]).item() / (2 * e) for e in (0.04,)]
                        + [-(twist(0, 0, e)[1] - twist(0, 0, -e)[1]).item() / (2 * e) for e in (0.04,)])
        r = torch.tensor(rows)
        f = lambda v: " ".join(f"{a:5.1f}" for a in v.tolist())  # noqa: E731
        print(f"{os.path.basename(path)} std {ac.std().mean().item():.2f}" + (f" delay {delay}" if delay is not None else ""),
              f"| heading 0.6 deg: {f(r[:, 0])} | 3 deg: {f(r[:, 1])} | x, y 4 cm (mean): {r[:, 2].mean():.1f} {r[:, 3].mean():.1f}")
