#!/usr/bin/env python3
"""DAgger distillation of the privileged teacher into a student that only sees real-robot observations.

All students get the same input, the last H observations (cmd, IMU, wheel speeds, last action, BNO086 yaw),
so the ablation only changes the architecture:  mlp = A (windowed MLP), gru = B, tf = C (causal Transformer).
Two more, which add an input:
  * tf --odom: C + ideal odometry, the true body twist with noise and latency (stand-in for Mid-360 ICP). No camera;
    the upper bound D is compared against.
  * tfd = D: C + the depth motion token. Each 50 Hz step's token is proj(proprio) + proj(latest motion token) + an
    embedding of the frame's age (control steps since capture; one bucket for "no valid pair"). The encoder comes from
    train_motion.py, frozen for --freeze-enc iters, then fine-tuned with the auxiliary twist NLL kept.
The student drives (DAgger); the teacher's mean action on the same state is the label. Early on the teacher still
drives a fraction beta of the steps, annealed to 0.

  python sim/genesis/rl/train_student.py --backend cuda --arch tf --teacher runs/teacher2b/model_00200.pt \
      --n-envs 8192 --iters 400 --out runs/student_tf
  python sim/genesis/rl/train_student.py ... --arch tf --odom --out runs/student_odom
  python sim/genesis/rl/train_student.py ... --arch tfd --motion runs/motion/last.pt --n-envs 1024 --out runs/student_d
"""
import argparse
import csv
import math
import os
import sys
import time

import torch
import torch.nn as nn

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from holodex_env import PRIV, EnvCfg, HolodexEnv  # noqa: E402
from train_teacher import ActorCritic, Normalizer, mlp  # noqa: E402

TOKEN, MAX_AGE = 128, 15        # motion token size (train_motion.TOKEN); age bucket MAX_AGE = no valid depth pair


class Student(nn.Module):
    def __init__(self, arch, n_obs, n_act, hist, d=128):
        super().__init__()
        self.arch, self.n_obs, self.norm = arch, n_obs, Normalizer(n_obs)
        if arch == "mlp":
            self.net = mlp(n_obs * hist, n_act, (512, 256, 128))
        elif arch == "gru":
            self.gru = nn.GRU(n_obs, d, batch_first=True)
            self.head = mlp(d, n_act, (128,))
        elif arch in ("tf", "tfd"):
            self.inp = nn.Linear(n_obs, d)
            if arch == "tfd":                               # h carries [obs, token, age] per step
                self.tok, self.age = nn.Linear(TOKEN, d), nn.Embedding(MAX_AGE + 1, d)
            self.pos = nn.Parameter(torch.zeros(hist, d))
            layer = nn.TransformerEncoderLayer(d, 4, 2 * d, dropout=0.0, batch_first=True, norm_first=True)
            self.tf = nn.TransformerEncoder(layer, 2, enable_nested_tensor=False)
            self.head = mlp(d, n_act, (128,))
            # causal, so the deployed model can stream with a KV cache and give the same answer
            self.register_buffer("mask", nn.Transformer.generate_square_subsequent_mask(hist))
        else:
            raise ValueError(arch)

    def forward(self, h):                                   # h: (B, H, n_obs [+ TOKEN + 1]), oldest first
        x = self.norm(h[..., :self.n_obs])
        if self.arch == "mlp":
            return self.net(x.flatten(1))
        if self.arch == "gru":
            return self.head(self.gru(x)[0][:, -1])
        e = self.inp(x) + self.pos
        if self.arch == "tfd":
            e = e + self.tok(h[..., self.n_obs:-1]) + self.age(h[..., -1].long())
        z = self.tf(e, mask=self.mask, is_causal=True)
        return self.head(z[:, -1])


def push(hist, obs, done):
    """Slide the window; a reset env restarts its window filled with its first observation."""
    new = torch.cat([hist[:, 1:], obs[:, None]], 1)
    return torch.where(done[:, None, None], obs[:, None].expand_as(hist), new)


class Odom:
    """obs + external odometry, delayed and noisy (the bound for D). twist only (default): the true body twist.
    pose=True also gives what a scan-matching odometry (small_gicp on the Orbbec/Mid-360) lets the robot compute: heading
    error and position error vs the commanded reference, plus a valid flag. Modelled: update rate (sample and hold),
    latency, white noise, a slow random-walk drift of the pose, and tracking loss (valid 0, values zeroed for
    lost_s seconds, then a jump of the pose offset: the re-localized map is not the old one)."""

    def __init__(self, delay, noise, pose=False, hz=50.0, pose_noise=0.005, drift=0.0, lost_p=0.0, lost_s=(0.5, 3.0),
                 jump=0.02, ctrl_dt=0.02):
        self.delay, self.noise, self.pose, self.ring = int(delay), noise, pose, None
        self.every = max(1, round(1.0 / (hz * ctrl_dt)))     # shortcut: 30 Hz rounds to every 2 steps = 25 Hz
        self.pose_noise, self.drift, self.lost_p, self.jump, self.dt = pose_noise, drift, lost_p, jump, ctrl_dt
        self.lost_steps = tuple(round(s / ctrl_dt) for s in lost_s)
        self.dim = 3 + 4 * pose
        self.k = 0

    def __call__(self, obs, priv, done):
        tw = priv[:, PRIV["twist"]]
        if not self.pose:
            self.ring = tw[:, None].repeat(1, self.delay + 1, 1) if self.ring is None else push(self.ring, tw, done)
            return torch.cat([obs, self.ring[:, 0] + self.noise * torch.randn_like(tw)], -1)
        n, dev = len(obs), obs.device
        if self.ring is None:
            self.off = torch.zeros(n, 3, device=dev)            # drift of (heading, pos x, pos y)
            self.lost = torch.zeros(n, dtype=torch.long, device=dev)
            self.held = torch.zeros(n, self.dim, device=dev)
        self.off[done], self.lost[done] = 0.0, 0
        self.off += self.drift * math.sqrt(self.dt) * torch.randn_like(self.off)
        start = (self.lost == 0) & (torch.rand(n, device=dev) < self.lost_p * self.dt)   # lost_p: events per second
        self.lost[start] = torch.randint(*self.lost_steps, (int(start.sum()),), device=dev)
        back = self.lost == 1
        self.off[back] += self.jump * torch.randn(int(back.sum()), 3, device=dev)
        self.lost = (self.lost - 1).clamp(min=0)
        pose = torch.cat([priv[:, PRIV["heading_err"]], priv[:, PRIV["pos_err"]]], -1) + self.off
        x = torch.cat([tw, pose], -1)
        self.ring = x[:, None].repeat(1, self.delay + 1, 1) if self.ring is None else push(self.ring, x, done)
        y = self.ring[:, 0] + torch.cat([self.noise * torch.randn_like(tw), self.pose_noise * torch.randn_like(pose)], -1)
        ok = self.lost == 0
        y = torch.cat([torch.where(ok[:, None], y, 0.0), ok[:, None].float()], -1)
        upd = done | (self.k % self.every == 0) | ~ok         # loss shows at once (the tracker reports it)
        self.held = torch.where(upd[:, None], y, self.held)
        self.k += 1
        return torch.cat([obs, self.held], -1)


class DepthFeat:
    """obs + motion token of the newest delivered depth pair + its age (DepthEnv). The token is recomputed only
    when a new frame is delivered; envs without a valid pair get a zero token and age bucket MAX_AGE."""

    def __init__(self, env, motion, chunk=1024):
        from train_motion import enc_input
        self.env, self.motion, self.chunk, self.key, self.enc_input = env, motion, chunk, None, enc_input

    def x(self, cur, prev):
        return self.enc_input(cur, prev, self.env.dcfg.range[0])

    def __call__(self, obs, priv, done):
        cur, prev, lab, valid, age = self.env.motion_pair()
        key = (self.env.n_cap, age - self.env.since_cap)
        if key != self.key:
            with torch.no_grad():
                self.tok = torch.cat([self.motion(self.x(c, p))[0] for c, p in zip(cur.split(self.chunk),
                                                                                  prev.split(self.chunk))])
            self.key = key
        self.last = cur, prev, lab, valid
        a = torch.where(valid, min(age, MAX_AGE - 1), MAX_AGE).float()
        return torch.cat([obs, self.tok * valid[:, None], a[:, None]], -1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--arch", choices=["mlp", "gru", "tf", "tfd"], required=True)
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
    ap.add_argument("--n-mb", type=int, default=8, help="minibatches per epoch (raise for gru/tf: VRAM; tfd ~32)")
    ap.add_argument("--odom", action="store_true", help="C + ideal odometry baseline (with --arch tf)")
    ap.add_argument("--odom-delay", type=int, default=2, help="control steps (2 = 40 ms)")
    ap.add_argument("--odom-noise", type=float, default=0.02, help="std, m/s and rad/s")
    ap.add_argument("--odom-pose", action="store_true", help="odometry also gives heading/position error + valid flag")
    ap.add_argument("--odom-hz", type=float, default=50.0)
    ap.add_argument("--odom-pose-noise", type=float, default=0.005, help="std, rad and m")
    ap.add_argument("--odom-drift", type=float, default=0.0, help="pose random walk, rad and m per sqrt(s)")
    ap.add_argument("--odom-lost", type=float, default=0.0, help="tracking-loss events per second")
    ap.add_argument("--motion", default="", help="tfd: stage-1 motion encoder checkpoint (train_motion.py)")
    ap.add_argument("--freeze-enc", type=int, default=50, help="tfd: encoder frozen for these iters")
    ap.add_argument("--aux-w", type=float, default=0.1, help="tfd: weight of the auxiliary twist NLL")
    ap.add_argument("--enc-lr", type=float, default=1e-4)
    ap.add_argument("--renderer", default="batch", choices=["batch", "raster"])
    ap.add_argument("--pitch", type=float, nargs=2, default=(0.0, 0.0), help="tfd: camera tilt range, deg down")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    assert (a.arch == "tfd") == bool(a.motion) and not (a.odom and a.arch != "tf"), "tfd needs --motion; --odom is tf"

    nodone = torch.zeros(a.n_envs, dtype=torch.bool)
    motion = dcfg = None
    if a.arch == "tfd":
        import math
        from depth_env import DepthCfg, DepthEnv
        from train_motion import load_motion, nll
        motion, mck = load_motion(a.motion, "cpu")
        dcfg = DepthCfg(res=tuple(mck["res"]), pair_gap=mck["gap"], renderer=a.renderer,
                        pitch=tuple(math.radians(p) for p in a.pitch))
        env = DepthEnv(a.n_envs, EnvCfg(dt=a.dt), dcfg, backend=a.backend, seed=a.seed)
        assert env.every == mck["every"], "capture period differs from the motion encoder's data"
        motion = motion.to(env.dev)                     # stays in eval(): BatchNorm statistics frozen
        feat = DepthFeat(env, motion)
    else:
        env = HolodexEnv(a.n_envs, EnvCfg(dt=a.dt), backend=a.backend, seed=a.seed)
        okw = dict(delay=a.odom_delay, noise=a.odom_noise)
        if a.odom_pose:
            okw.update(pose=True, hz=a.odom_hz, pose_noise=a.odom_pose_noise, drift=a.odom_drift, lost_p=a.odom_lost)
        feat = Odom(**okw) if a.odom else (lambda obs, priv, done: obs)
    dev, N, T, H = env.dev, env.n, a.steps, a.hist
    n_obs = env.num_obs + (feat.dim if a.odom else 0)                   # normalized part; tfd appends token + age after it
    tk = torch.load(a.teacher, map_location=dev)
    teacher = ActorCritic(tk["n_in"], tk["n_act"]).to(dev)
    teacher.load_state_dict(tk["model"])
    teacher.eval()
    env.cfg.action_scale = tk.get("action_scale", 5.0)         # the student acts in the teacher's action units
    st = Student(a.arch, n_obs, env.num_actions, H).to(dev)
    groups = [dict(params=st.parameters())] + ([dict(params=motion.parameters(), lr=a.enc_lr)] if motion else [])
    opt = torch.optim.Adam(groups, lr=a.lr)
    print(f"student {a.arch}: {sum(p.numel() for p in st.parameters()):,} params, window {H}")

    def save(path, it):
        torch.save(dict(model=st.state_dict(), arch=a.arch, hist=H, n_obs=n_obs, n_act=env.num_actions, iter=it,
                        teacher=a.teacher, dt=a.dt, action_scale=env.cfg.action_scale,
                        odom=okw if a.odom else None,
                        motion=dict(model=motion.state_dict(), ckpt=a.motion, dcfg=dcfg.__dict__) if motion else None),
                   path)

    obs, priv = env.reset()
    env.step_count[:] = torch.randint(0, env.max_steps, (N,), device=dev)  # desync, as in the teacher run
    f = feat(obs, priv, nodone.to(dev))
    hist = f[:, None].expand(N, H, f.shape[-1]).clone()
    ep_rew = torch.zeros(N, device=dev)
    buf_h = torch.zeros(T, N, H, f.shape[-1], device=dev)
    buf_y = torch.zeros(T, N, env.num_actions, device=dev)
    if motion is not None:   # the delivered pair behind each window's newest token, for the aux loss / fine-tuning
        buf_p = torch.zeros(T, N, 2, *env.frames.shape[-2:], device=dev, dtype=torch.float16)
        buf_l, buf_v = torch.zeros(T, N, 3, device=dev), torch.zeros(T, N, dtype=torch.bool, device=dev)
    log_f = open(os.path.join(a.out, "log.csv"), "w", newline="")
    log = csv.writer(log_f)
    log.writerow(["iter", "wall_s", "beta", "loss", "act_gap", "ep_rew", "ep_end_heading_err", "fell"])
    t_start = time.time()
    for it in range(a.iters):
        t0 = time.time()
        beta = max(0.0, 1.0 - it / a.beta_iters)
        st.eval()
        if motion is not None and it == a.freeze_enc:
            print(f"it {it}: motion encoder unfrozen (aux twist loss on)", flush=True)
        ep_stats = torch.zeros(4, device=dev)               # n_done, sum rew, sum |head|, fell
        gap = torch.zeros((), device=dev)
        with torch.no_grad():
            for t in range(T):
                y = teacher.dist(torch.cat([obs, priv], -1)).mean.clamp(-1, 1)   # the env clamps too
                s = st(hist)
                act = torch.where(torch.rand(N, 1, device=dev) < beta, y, s)
                buf_h[t], buf_y[t] = hist, y
                if motion is not None:
                    cur, prev, buf_l[t], buf_v[t] = feat.last
                    buf_p[t] = torch.stack([cur, prev], 1)
                gap += (s - y).abs().mean()
                head = priv[:, PRIV["heading_err"]][:, 0].abs()
                obs, priv, rew, done, info = env.step(act)
                ep_rew += rew
                df = done.float()
                ep_stats += torch.stack([df.sum(), (ep_rew * df).sum(), (head * df).sum(), info["fell"].float().sum()])
                ep_rew.masked_fill_(done, 0.0)
                hist = push(hist, feat(obs, priv, done), done)
        # ------------------------------------------------------------ supervised update on this rollout
        st.train()
        st.norm.update(buf_h[..., :n_obs].flatten(0, 2))
        xh, xy = buf_h.flatten(0, 1), buf_y.flatten(0, 1)
        tune = motion is not None and it >= a.freeze_enc
        if tune:
            xp, xl, xv = buf_p.flatten(0, 1), buf_l.flatten(0, 1), buf_v.flatten(0, 1)
        for _ in range(2):
            for mb in torch.randperm(xh.shape[0], device=dev).chunk(a.n_mb):
                h = xh[mb]
                aux = torch.zeros((), device=dev)
                if tune:   # newest token with grad; older ones in the window stay as rolled out (truncated backprop)
                    v = xv[mb]
                    tok, mu, lv = motion(feat.x(xp[mb, 0], xp[mb, 1]))
                    h = h.clone()
                    h[:, -1, n_obs:-1] = tok * v[:, None]
                    if v.any():
                        aux = nll(mu[v], lv[v], xl[mb][v])
                loss = ((st(h) - xy[mb]) ** 2).mean() + a.aux_w * aux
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
