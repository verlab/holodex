#!/usr/bin/env python3
"""DAgger distillation of the privileged teacher into a student that only sees real-robot observations.

All students get the same input, the last H observations (cmd, IMU, wheel speeds, last action, BNO086 yaw),
so the ablation only changes the architecture:  mlp = A (windowed MLP), gru = B, tf = C (causal Transformer).
The student drives (DAgger); the teacher's mean action on the same state is the label. Early on the teacher still
drives a fraction beta of the steps, annealed to 0.

  python sim/genesis/rl/train_student.py --backend cuda --arch tf --teacher runs/teacher2b/model_00200.pt \
      --n-envs 8192 --iters 400 --out runs/student_tf
"""
import argparse
import csv
import os
import sys
import time

import torch
import torch.nn as nn

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from holodex_env import PRIV, EnvCfg, HolodexEnv  # noqa: E402
from train_teacher import ActorCritic, Normalizer, mlp  # noqa: E402


class Student(nn.Module):
    def __init__(self, arch, n_obs, n_act, hist, d=128):
        super().__init__()
        self.arch, self.norm = arch, Normalizer(n_obs)
        if arch == "mlp":
            self.net = mlp(n_obs * hist, n_act, (512, 256, 128))
        elif arch == "gru":
            self.gru = nn.GRU(n_obs, d, batch_first=True)
            self.head = mlp(d, n_act, (128,))
        elif arch == "tf":
            self.inp = nn.Linear(n_obs, d)
            self.pos = nn.Parameter(torch.zeros(hist, d))
            layer = nn.TransformerEncoderLayer(d, 4, 2 * d, dropout=0.0, batch_first=True, norm_first=True)
            self.tf = nn.TransformerEncoder(layer, 2, enable_nested_tensor=False)
            self.head = mlp(d, n_act, (128,))
            # causal, so the deployed model can stream with a KV cache and give the same answer
            self.register_buffer("mask", nn.Transformer.generate_square_subsequent_mask(hist))
        else:
            raise ValueError(arch)

    def forward(self, h):                                   # h: (B, H, n_obs), oldest first
        x = self.norm(h)
        if self.arch == "mlp":
            return self.net(x.flatten(1))
        if self.arch == "gru":
            return self.head(self.gru(x)[0][:, -1])
        z = self.tf(self.inp(x) + self.pos, mask=self.mask, is_causal=True)
        return self.head(z[:, -1])


def push(hist, obs, done):
    """Slide the window; a reset env restarts its window filled with its first observation."""
    new = torch.cat([hist[:, 1:], obs[:, None]], 1)
    return torch.where(done[:, None, None], obs[:, None].expand_as(hist), new)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--arch", choices=["mlp", "gru", "tf"], required=True)
    ap.add_argument("--teacher", required=True)
    ap.add_argument("--backend", default="cpu")
    ap.add_argument("--dt", type=float, default=0.005)
    ap.add_argument("--n-envs", type=int, default=4096)
    ap.add_argument("--steps", type=int, default=24)
    ap.add_argument("--hist", type=int, default=16, help="observation window (50 Hz steps)")
    ap.add_argument("--iters", type=int, default=400)
    ap.add_argument("--beta-iters", type=int, default=50, help="teacher-drives fraction goes 1 -> 0 over these")
    ap.add_argument("--lr", type=float, default=5e-4)
    ap.add_argument("--out", required=True)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--save-every", type=int, default=50)
    ap.add_argument("--n-mb", type=int, default=8, help="minibatches per epoch (raise for gru/tf: VRAM)")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    env = HolodexEnv(a.n_envs, EnvCfg(dt=a.dt), backend=a.backend, seed=a.seed)
    dev, N, T, H, n_obs = env.dev, env.n, a.steps, a.hist, env.num_obs
    tk = torch.load(a.teacher, map_location=dev)
    teacher = ActorCritic(tk["n_in"], tk["n_act"]).to(dev)
    teacher.load_state_dict(tk["model"])
    teacher.eval()
    st = Student(a.arch, n_obs, env.num_actions, H).to(dev)
    opt = torch.optim.Adam(st.parameters(), lr=a.lr)
    print(f"student {a.arch}: {sum(p.numel() for p in st.parameters()):,} params, window {H}")

    def save(path, it):
        torch.save(dict(model=st.state_dict(), arch=a.arch, hist=H, n_obs=n_obs, n_act=env.num_actions, iter=it,
                        teacher=a.teacher, dt=a.dt), path)

    obs, priv = env.reset()
    env.step_count[:] = torch.randint(0, env.max_steps, (N,), device=dev)  # desync, as in the teacher run
    hist = obs[:, None].expand(N, H, n_obs).clone()
    ep_rew = torch.zeros(N, device=dev)
    buf_h = torch.zeros(T, N, H, n_obs, device=dev)
    buf_y = torch.zeros(T, N, env.num_actions, device=dev)
    log_f = open(os.path.join(a.out, "log.csv"), "w", newline="")
    log = csv.writer(log_f)
    log.writerow(["iter", "wall_s", "beta", "loss", "act_gap", "ep_rew", "ep_end_heading_err", "fell"])
    t_start = time.time()
    for it in range(a.iters):
        t0 = time.time()
        beta = max(0.0, 1.0 - it / a.beta_iters)
        st.eval()
        ep_stats = torch.zeros(4, device=dev)               # n_done, sum rew, sum |head|, fell
        gap = torch.zeros((), device=dev)
        with torch.no_grad():
            for t in range(T):
                y = teacher.dist(torch.cat([obs, priv], -1)).mean.clamp(-1, 1)   # the env clamps too
                s = st(hist)
                act = torch.where(torch.rand(N, 1, device=dev) < beta, y, s)
                buf_h[t], buf_y[t] = hist, y
                gap += (s - y).abs().mean()
                head = priv[:, PRIV["heading_err"]][:, 0].abs()
                obs, priv, rew, done, info = env.step(act)
                ep_rew += rew
                df = done.float()
                ep_stats += torch.stack([df.sum(), (ep_rew * df).sum(), (head * df).sum(), info["fell"].float().sum()])
                ep_rew.masked_fill_(done, 0.0)
                hist = push(hist, obs, done)
        # ------------------------------------------------------------ supervised update on this rollout
        st.train()
        st.norm.update(buf_h.flatten(0, 2))
        xh, xy = buf_h.flatten(0, 1), buf_y.flatten(0, 1)
        for _ in range(2):
            for mb in torch.randperm(xh.shape[0], device=dev).chunk(a.n_mb):
                loss = ((st(xh[mb]) - xy[mb]) ** 2).mean()
                opt.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(st.parameters(), 1.0)
                opt.step()
        n_done, s_rew, s_head, fell = ep_stats.tolist()
        r, h = (s_rew / n_done, s_head / n_done) if n_done else (float("nan"),) * 2
        row = [it, round(time.time() - t_start), round(beta, 3), loss.item(), gap.item() / T, r, h, int(fell)]
        log.writerow(row)
        log_f.flush()
        if it % 10 == 0:
            print(f"it {it:4d} | {T * N / (time.time() - t0):,.0f} st/s | beta {beta:.2f} loss {row[3]:.4f} "
                  f"gap {row[4]:.3f} | ep_rew {r:6.2f} |head| {h:.4f} fell {int(fell)}", flush=True)
        if it % a.save_every == 0:
            save(os.path.join(a.out, f"model_{it:05d}.pt"), it)
        save(os.path.join(a.out, "last.pt"), it)


if __name__ == "__main__":
    main()
