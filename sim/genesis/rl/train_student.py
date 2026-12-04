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


# Calibrated from gicp_sim.py (robot's exact small_gicp VGICP pipeline at 20 Hz on noisy Astra depth), then inflated
# ~1.3-1.5x to stay conservative against unmodelled real-world effects (IR multipath, dark/reflective surfaces, dynamic
# objects, Orange Pi latency). Legacy Odom defaults keep older checkpoints reproducible.
ODOM_PRESETS = dict(
    gicp=dict(
        pose=True, hz=20.0, delay=4,                     # 20 Hz (exact 2/3-step cadence), 80 ms latency
        noise=0.06,                                      # informative twist noise [m/s, rad/s] (measured 0.04-0.06)
        pose_noise=0.002, yaw_noise=0.002,               # rest white noise (measured 0.5-1 mm / 0.5 mrad)
        speed_pos_noise=0.015, speed_yaw_noise=0.005,    # moving noise slope (0.3 m/s -> +4.5 mm / +1.5 mrad)
        drift=0.0,                                       # no time drift at rest
        drift_pos_m=0.020, drift_yaw_m=0.004, drift_yaw_rad=0.015,   # distance/rotation drift (measured ~1 cm/m)
        degen_p=0.55, degen_pos_noise=0.025, degen_yaw_noise=0.008,  # sliding/featureless mode (55% of episodes)
        degen_twist_noise=0.35, degen_drift_pos=0.050, degen_drift_yaw=0.080,
        reject_p=0.04,                                   # single-frame rejection rate while moving (measured 1-2%)
        lost_p=0.015,                                    # baseline translating LOST [/s] (unmodelled occlusions)
        lost_w_thresh=0.6, lost_w_rate=0.35,             # rotation-driven LOST (~0.58/s at 1 rad/s -> ~75% time LOST)
        lost_min_s=0.8, lost_max_s=5.5, lost_recover_rad=0.45,       # recovers on heading return within ~26 deg or cap
        jump=0.0, jump_pos=0.12, jump_yaw=0.06,          # relocalization jump (2D median ~14 cm, yaw ~45 mrad)
        jump_tail_p=0.15, jump_tail_mult=3.5,            # heavy tail (p90 ~40-50 cm / 150-175 mrad)
    ),
    # Calibrated from gicp_sim.py --v2 at voxel_resolution=0.08 m (fixed max_corr_dist, base_link twist + dt_good,
    # IMU yaw guess, SE(2) planar projection, keyframe_delta_rot=5 deg), inflated ~1.4-2x for real-world margin.
    gicp_v2=dict(
        pose=True, hz=20.0, delay=4,                     # 20 Hz, 80 ms Orange Pi latency margin
        noise=0.08,                                      # informative twist noise (measured 0.058-0.078 m/s)
        pose_noise=0.0015, yaw_noise=0.0015,             # rest white noise (measured 0.7-2.2 mm / 0.5-0.8 mrad)
        speed_pos_noise=0.008, speed_yaw_noise=0.003,    # moving noise slope (0.3 m/s -> ~4 mm; measured 3.4 mm)
        drift=0.0,                                       # no time drift at rest
        drift_pos_m=0.010, drift_yaw_m=0.003, drift_yaw_rad=0.010,   # ~2x margin over measured 0.4 cm/m
        degen_p=0.30, degen_pos_noise=0.020, degen_yaw_noise=0.006,  # 30% featureless wall/floor episodes
        degen_twist_noise=0.35, degen_drift_pos=0.050, degen_drift_yaw=0.080,
        reject_p=0.02,                                   # 2% moving single-frame rejections
        lost_p=0.008,                                    # ~0.5/min baseline translating LOST (occlusions)
        lost_w_thresh=0.7, lost_w_rate=0.05,             # ~12-20% time LOST at 1-2 rad/s (~3x measured 3.6-5.9%)
        lost_min_s=0.7, lost_max_s=2.5, lost_recover_rad=0.55,
        jump=0.0, jump_pos=0.06, jump_yaw=0.03,          # relocalization jump (p90 ~20 cm / 85 mrad)
        jump_tail_p=0.15, jump_tail_mult=3.0,
    ),
    # Perfect-odometry upper bound: 50 Hz, 0 delay, 0 noise, 0 drift, 0 loss (separates odom errors from DAgger/policy gap).
    ideal=dict(
        pose=True, hz=50.0, delay=0, noise=0.0, pose_noise=0.0, yaw_noise=0.0,
        drift=0.0, lost_p=0.0, jump=0.0,
    ),
)


class Odom:
    """obs + external odometry, delayed and noisy (the bound for D). twist only (default): the true body twist.
    pose=True also gives what scan-matching odometry (small_gicp on Orbbec) lets the robot compute: heading error and
    position error vs the commanded reference, plus a valid flag. Supports both legacy time-based drift/loss and the
    gicp_sim-calibrated model (distance/rotation drift, speed-dependent and degenerate-axis noise, single-frame
    rejections, rotation-driven LOST with heading-return recovery, and heavy-tailed relocalization jumps)."""

    def __init__(self, delay, noise, pose=False, hz=50.0, pose_noise=0.005, drift=0.0, lost_p=0.0, lost_s=(0.5, 3.0),
                 jump=0.02, ctrl_dt=0.02, yaw_noise=None, speed_pos_noise=0.0, speed_yaw_noise=0.0,
                 drift_pos_m=0.0, drift_yaw_m=0.0, drift_yaw_rad=0.0,
                 degen_p=0.0, degen_pos_noise=0.0, degen_yaw_noise=0.0, degen_twist_noise=0.0,
                 degen_drift_pos=0.0, degen_drift_yaw=0.0, reject_p=0.0,
                 lost_w_thresh=0.7, lost_w_rate=0.0, lost_min_s=0.8, lost_max_s=5.0, lost_recover_rad=0.52,
                 jump_pos=None, jump_yaw=None, jump_tail_p=0.0, jump_tail_mult=3.0):
        self.delay, self.noise, self.pose, self.ring = int(round(delay)), float(noise), bool(pose), None
        self.hz, self.dt = float(hz), float(ctrl_dt)
        self.every = max(1, round(1.0 / (self.hz * self.dt)))        # kept for inspection; cadence uses exact floor
        self.pose_noise = float(pose_noise)
        self.yaw_noise = self.pose_noise if yaw_noise is None else float(yaw_noise)
        self.speed_pos_noise, self.speed_yaw_noise = float(speed_pos_noise), float(speed_yaw_noise)
        self.drift = float(drift)
        self.drift_pos_m, self.drift_yaw_m, self.drift_yaw_rad = float(drift_pos_m), float(drift_yaw_m), float(drift_yaw_rad)
        self.degen_p = float(degen_p)
        self.degen_pos_noise, self.degen_yaw_noise = float(degen_pos_noise), float(degen_yaw_noise)
        self.degen_twist_noise = float(degen_twist_noise)
        self.degen_drift_pos, self.degen_drift_yaw = float(degen_drift_pos), float(degen_drift_yaw)
        self.reject_p = float(reject_p)
        self.lost_p, self.lost_steps = float(lost_p), tuple(round(s / self.dt) for s in lost_s)
        self.lost_w_thresh, self.lost_w_rate = float(lost_w_thresh), float(lost_w_rate)
        self.lost_min_steps = max(1, round(float(lost_min_s) / self.dt))
        self.lost_max_steps = max(self.lost_min_steps + 1, round(float(lost_max_s) / self.dt))
        self.lost_recover_rad = float(lost_recover_rad)
        self.jump = float(jump)
        self.jump_pos = self.jump if jump_pos is None else float(jump_pos)
        self.jump_yaw = self.jump if jump_yaw is None else float(jump_yaw)
        self.jump_tail_p, self.jump_tail_mult = float(jump_tail_p), float(jump_tail_mult)
        self.dim = 3 + 4 * self.pose
        self.k = 0

    def _sample_degen(self, n, dev):
        degen = torch.rand(n, device=dev) < self.degen_p
        ang = 2 * math.pi * torch.rand(n, device=dev)
        return degen, torch.stack([torch.cos(ang), torch.sin(ang)], -1)

    def __call__(self, obs, priv, done):
        tw = priv[:, PRIV["twist"]]
        if not self.pose:
            self.ring = tw[:, None].repeat(1, self.delay + 1, 1) if self.ring is None else push(self.ring, tw, done)
            return torch.cat([obs, self.ring[:, 0] + self.noise * torch.randn_like(tw)], -1)
        n, dev = len(obs), obs.device
        if self.ring is None:
            self.off = torch.zeros(n, 3, device=dev)            # drift of (heading, pos x, pos y)
            self.lost = torch.zeros(n, dtype=torch.long, device=dev)
            self.lost_rot = torch.zeros(n, dtype=torch.bool, device=dev)
            self.lost_dyaw = torch.zeros(n, device=dev)
            self.lost_age = torch.zeros(n, dtype=torch.long, device=dev)
            self.rej = torch.zeros(n, dtype=torch.bool, device=dev)
            self.degen, self.degen_dir = self._sample_degen(n, dev)
            self.held = torch.zeros(n, self.dim, device=dev)
        # Reset done envs (fully masked, no host sync)
        if self.degen_p > 0.0:
            nd, ndir = self._sample_degen(n, dev)
            self.degen = torch.where(done, nd, self.degen)
            self.degen_dir = torch.where(done[:, None], ndir, self.degen_dir)
        self.off = torch.where(done[:, None], 0.0, self.off)
        self.lost = torch.where(done, 0, self.lost)
        self.lost_rot = self.lost_rot & ~done
        self.lost_dyaw = torch.where(done, 0.0, self.lost_dyaw)
        self.lost_age = torch.where(done, 0, self.lost_age)
        self.rej = self.rej & ~done

        v_mag = tw[:, :2].norm(dim=-1)
        w_abs = tw[:, 2].abs()
        move = ((v_mag / 0.15) + (w_abs / 0.30)).clamp(max=1.0)

        # Drift: legacy time random walk + distance/rotation random walk (0 at rest and on reset step)
        active = (~done).float()
        if self.drift > 0.0:
            self.off = self.off + (self.drift * math.sqrt(self.dt)) * active[:, None] * torch.randn_like(self.off)
        if self.drift_pos_m > 0.0 or self.drift_yaw_m > 0.0 or self.drift_yaw_rad > 0.0 or self.degen_drift_pos > 0.0 or self.degen_drift_yaw > 0.0:
            ds = v_mag * self.dt * active
            dth = w_abs * self.dt * active
            s_pos = torch.where(self.degen, self.degen_drift_pos, self.drift_pos_m)
            s_yaw_m = torch.where(self.degen, self.degen_drift_yaw, self.drift_yaw_m)
            dyaw = torch.sqrt(s_yaw_m.square() * ds + (self.drift_yaw_rad ** 2) * dth) * torch.randn(n, device=dev)
            dpos = (s_pos * torch.sqrt(ds))[:, None] * torch.randn(n, 2, device=dev)
            self.off = self.off + torch.cat([dyaw[:, None], dpos], -1)

        # Tracking loss state machine: advance active LOST, relocalize (with jump), then trigger new LOST
        in_lost = self.lost > 0
        self.lost_age = torch.where(in_lost, self.lost_age + 1, 0)
        self.lost_dyaw = torch.where(in_lost, self.lost_dyaw + tw[:, 2] * self.dt, 0.0)
        dy_wrap = torch.remainder(self.lost_dyaw + math.pi, 2 * math.pi) - math.pi
        rot_back = in_lost & self.lost_rot & (self.lost_age >= self.lost_min_steps) & (dy_wrap.abs() < self.lost_recover_rad)
        self.lost = torch.where(rot_back, 0, (self.lost - 1).clamp(min=0))
        back = in_lost & (self.lost == 0)
        self.lost_rot = self.lost_rot & (self.lost > 0)
        if self.jump_pos > 0.0 or self.jump_yaw > 0.0:
            mult = torch.where(torch.rand(n, device=dev) < self.jump_tail_p, self.jump_tail_mult, 1.0) if self.jump_tail_p > 0.0 else 1.0
            j = torch.cat([(self.jump_yaw * mult * torch.randn(n, device=dev))[:, None],
                           (self.jump_pos * (mult[:, None] if torch.is_tensor(mult) else mult)) * torch.randn(n, 2, device=dev)], -1)
            self.off = self.off + torch.where(back[:, None], j, 0.0)

        not_lost = (self.lost == 0) & ~back & ~done
        start_rot = torch.zeros(n, dtype=torch.bool, device=dev)
        if self.lost_w_rate > 0.0:
            p_rot = torch.where(w_abs > self.lost_w_thresh,
                                self.lost_w_rate * (w_abs / max(self.lost_w_thresh, 1e-6)) * self.dt, 0.0)
            start_rot = not_lost & (torch.rand(n, device=dev) < p_rot)
            self.lost = torch.where(start_rot, self.lost_max_steps, self.lost)
            self.lost_rot = self.lost_rot | start_rot
            self.lost_age = torch.where(start_rot, 0, self.lost_age)
            self.lost_dyaw = torch.where(start_rot, 0.0, self.lost_dyaw)
        if self.lost_p > 0.0:
            start_rand = not_lost & ~start_rot & (torch.rand(n, device=dev) < self.lost_p * self.dt)
            dur = torch.randint(*self.lost_steps, (n,), device=dev)
            self.lost = torch.where(start_rand, dur, self.lost)
            self.lost_rot = self.lost_rot & ~start_rand
            self.lost_age = torch.where(start_rand, 0, self.lost_age)
            self.lost_dyaw = torch.where(start_rand, 0.0, self.lost_dyaw)

        pose = torch.cat([priv[:, PRIV["heading_err"]], priv[:, PRIV["pos_err"]]], -1) + self.off
        x = torch.cat([tw, pose], -1)
        self.ring = x[:, None].repeat(1, self.delay + 1, 1) if self.ring is None else push(self.ring, x, done)

        # Measurement noise (white + speed-dependent + degenerate sliding axis)
        tw_sig = self.noise + torch.where(self.degen, self.degen_twist_noise * move, 0.0)
        yaw_sig = self.yaw_noise + self.speed_yaw_noise * v_mag + torch.where(self.degen, self.degen_yaw_noise * move, 0.0)
        pos_sig = self.pose_noise + self.speed_pos_noise * v_mag
        n_tw = tw_sig[:, None] * torch.randn_like(tw)
        n_yaw = (yaw_sig * torch.randn(n, device=dev))[:, None]
        n_pos = pos_sig[:, None] * torch.randn(n, 2, device=dev)
        if self.degen_pos_noise > 0.0:
            n_pos = n_pos + (torch.where(self.degen, self.degen_pos_noise * move, 0.0)[:, None]
                             * torch.randn(n, 1, device=dev) * self.degen_dir)
        y = self.ring[:, 0] + torch.cat([n_tw, n_yaw, n_pos], -1)

        # Exact fractional cadence (e.g. 20 Hz = 2/3-step alternation at 50 Hz) + single-frame rejections
        due = (self.k == 0) or (math.floor(self.k * self.hz * self.dt + 1e-9)
                                > math.floor((self.k - 1) * self.hz * self.dt + 1e-9))
        if due and self.reject_p > 0.0:
            self.rej = (self.lost == 0) & ~done & (torch.rand(n, device=dev) < self.reject_p * move)
        ok = (self.lost == 0) & ~self.rej
        y = torch.cat([torch.where(ok[:, None], y, 0.0), ok[:, None].float()], -1)
        upd = done | due | ~ok                                  # loss/rejection shows at once (tracker reports it)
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
    ap.add_argument("--act-delay", default="0,0", help="loop latency range [ms] 'lo,hi', sampled per episode (20 ms steps)")
    ap.add_argument("--resume", action="store_true", help="resume weights/iter/(opt) from <out>/last.pt")
    ap.add_argument("--n-mb", type=int, default=8, help="minibatches per epoch (raise for gru/tf: VRAM; tfd ~32)")
    ap.add_argument("--odom", action="store_true", help="add external odometry (with --arch mlp/gru/tf)")
    ap.add_argument("--odom-preset", choices=sorted(ODOM_PRESETS), default="",
                    help="calibrated odometry preset (implies --odom --odom-pose; --odom-* flags override if set)")
    ap.add_argument("--odom-delay", type=int, default=None, help="control steps (2 = 40 ms; preset overrides)")
    ap.add_argument("--odom-noise", type=float, default=None, help="std, m/s and rad/s")
    ap.add_argument("--odom-pose", action="store_true", help="odometry also gives heading/position error + valid flag")
    ap.add_argument("--odom-hz", type=float, default=None)
    ap.add_argument("--odom-pose-noise", type=float, default=None, help="std, rad and m")
    ap.add_argument("--odom-drift", type=float, default=None, help="legacy pose random walk, rad and m per sqrt(s)")
    ap.add_argument("--odom-lost", type=float, default=None, help="baseline tracking-loss events per second")
    ap.add_argument("--motion", default="", help="tfd: stage-1 motion encoder checkpoint (train_motion.py)")
    ap.add_argument("--freeze-enc", type=int, default=50, help="tfd: encoder frozen for these iters")
    ap.add_argument("--aux-w", type=float, default=0.1, help="tfd: weight of the auxiliary twist NLL")
    ap.add_argument("--enc-lr", type=float, default=1e-4)
    ap.add_argument("--renderer", default="batch", choices=["batch", "raster"])
    ap.add_argument("--pitch", type=float, nargs=2, default=(0.0, 0.0), help="tfd: camera tilt range, deg down")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    a.act_delay = tuple(round(float(x) / 20) for x in a.act_delay.split(","))
    if a.odom_preset:
        a.odom = a.odom_pose = True
    assert (a.arch == "tfd") == bool(a.motion) and not (a.odom and a.arch == "tfd"), "tfd needs --motion; --odom is mlp/gru/tf"

    nodone = torch.zeros(a.n_envs, dtype=torch.bool)
    motion = dcfg = None
    if a.arch == "tfd":
        import math
        from depth_env import DepthCfg, DepthEnv
        from train_motion import load_motion, nll, proprio_prior
        motion, mck = load_motion(a.motion, "cpu")
        dcfg = DepthCfg(res=tuple(mck["res"]), pair_gap=mck["gap"], renderer=a.renderer,
                        pitch=tuple(math.radians(p) for p in a.pitch))
        env = DepthEnv(a.n_envs, EnvCfg(dt=a.dt, act_delay=a.act_delay), dcfg, backend=a.backend, seed=a.seed)
        assert env.every == mck["every"], "capture period differs from the motion encoder's data"
        motion = motion.to(env.dev)                     # stays in eval(): BatchNorm statistics frozen
        feat = DepthFeat(env, motion)
    else:
        env = HolodexEnv(a.n_envs, EnvCfg(dt=a.dt, act_delay=a.act_delay), backend=a.backend, seed=a.seed)
        if a.odom_preset:
            okw = dict(ODOM_PRESETS[a.odom_preset])
            for arg, key in ((a.odom_delay, "delay"), (a.odom_noise, "noise"), (a.odom_hz, "hz"),
                             (a.odom_pose_noise, "pose_noise"), (a.odom_drift, "drift"), (a.odom_lost, "lost_p")):
                if arg is not None:
                    okw[key] = arg
        else:
            okw = dict(delay=2 if a.odom_delay is None else a.odom_delay,
                       noise=0.02 if a.odom_noise is None else a.odom_noise)
            if a.odom_pose:
                okw.update(pose=True, hz=50.0 if a.odom_hz is None else a.odom_hz,
                           pose_noise=0.005 if a.odom_pose_noise is None else a.odom_pose_noise,
                           drift=0.0 if a.odom_drift is None else a.odom_drift,
                           lost_p=0.0 if a.odom_lost is None else a.odom_lost)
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
    start_it = 0
    last_path = os.path.join(a.out, "last.pt")
    if a.resume and os.path.exists(last_path):
        rk = torch.load(last_path, map_location=dev)
        st.load_state_dict(rk["model"])
        if motion is not None and rk.get("motion"):
            motion.load_state_dict(rk["motion"]["model"])
        if rk.get("opt"):
            opt.load_state_dict(rk["opt"])
        start_it = int(rk["iter"]) + 1
        print(f"resumed {last_path} from iter {start_it}", flush=True)
    print(f"student {a.arch}: {sum(p.numel() for p in st.parameters()):,} params, window {H}")

    def save(path, it):
        torch.save(dict(model=st.state_dict(), opt=opt.state_dict(), arch=a.arch, hist=H, n_obs=n_obs,
                        n_act=env.num_actions, iter=it, teacher=a.teacher, dt=a.dt, action_scale=env.cfg.action_scale,
                        act_delay=a.act_delay,
                        odom=okw if a.odom else None,
                        motion=dict(model=motion.state_dict(), ckpt=a.motion, dcfg=dcfg.__dict__,
                                    res=mck["res"], s2d=mck.get("s2d", 0), prior=mck.get("prior", False),
                                    every=mck["every"], gap=mck["gap"]) if motion else None),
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
    log_path = os.path.join(a.out, "log.csv")
    appending = start_it > 0 and os.path.exists(log_path)
    log_f = open(log_path, "a" if appending else "w", newline="")
    log = csv.writer(log_f)
    if not appending:
        log.writerow(["iter", "wall_s", "beta", "loss", "act_gap", "ep_rew", "ep_end_heading_err", "fell"])
    t_start = time.time()
    for it in range(start_it, a.iters):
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
                    pr = proprio_prior(h[..., :n_obs], dcfg.pair_gap * env.every) if motion.n_prior else None
                    tok, mu, lv = motion(feat.x(xp[mb, 0], xp[mb, 1]), pr)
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
