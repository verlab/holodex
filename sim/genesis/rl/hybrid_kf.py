#!/usr/bin/env python3
"""Hybrid estimator: the tuned Kalman controller (classical.Strong, e.g. kf4) plus a small recurrent network that, every
control step, scales the filter's noises: how much to trust this GICP heading, position and velocity reading
(r_h, r_p, r_v) and how fast position and slip may drift (q_e, q_s). The filter's structure, gains, gate and controller
stay. A network output of 0 is the classical filter exactly, which is where training starts.

Why: the Kalman is near optimal when the noises are as tuned, and the students only tie it. Where it loses is when the
odometry stops behaving like its noise model (moving object, person, turns where GICP misses rotation, slip patches). A
network can notice that from the history of innovations; the filter then does what it already does well.

Training is supervised, not RL. The filter is made of differentiable tensor operations, so the network is trained by
backpropagation through it (truncated every --window steps) on the simulator's true heading and position error, in
J units (100 x cm-or-rad, as odom_stress). The robots are driven by this same filter, so the data follow the deployed loop.
The network sees only what the robot has: the readings, their innovations, the filter's trust and uncertainty.
Same robots, odometry faults and scenarios as classical.py tunes on; half the robots get random commands instead.

  python sim/genesis/rl/hybrid_kf.py --kf runs/classical/kf4.pt --odom-mix-v 4 --rolling 1e-4 2e-3 \
      --env robot_chain=1 motor_kv=40 --out runs/akf1.pt
Evaluate like the Kalman: odom_stress.py --policies-only --policy akf1:ctl@runs/akf1.pt

Adaptation (2026-12-21): --detune F draws, per robot and episode, every noise of the filter (q_e, q_s, p_s, r_p, r_v, r_h)
times a factor log-uniform in 1/F..F, and the slip priors (s0x, s0y) times e^(+-detune_slip): the network never knows
how wrong its filter is and has to tell it from the innovations. A mis-tuned filter for the evaluation:
  python sim/genesis/rl/hybrid_kf.py detune runs/classical/kf4.pt runs/classical/kf4_rhi.pt --r 4 --q 0.25
(works for kind kf, akfc and akf: only the gains change, the network stays).
"""
import argparse
import math
import os
import sys
import time

import torch
import torch.nn as nn

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import classical  # noqa: E402
import pid_baseline as pb  # noqa: E402
from classical import PARAMS, W_ACT, Strong, wrap  # noqa: E402

N_FEAT = 23
N_OUT = 5                                                   # log multipliers of r_h^2, r_p^2, r_v^2, q_e^2, q_s^2
LOG_MAX = 3.0                                               # multipliers within e^-3..e^3 (x0.05..x20)
NOISES, SLIPS = ("q_e", "q_s", "p_s", "r_p", "r_v", "r_h"), ("s0x", "s0y")


class AdaptNet(nn.Module):
    def __init__(self, d=64):
        super().__init__()
        self.d = d
        self.cell = nn.GRUCell(N_FEAT, d)
        self.head = nn.Sequential(nn.Linear(d, d), nn.Tanh(), nn.Linear(d, N_OUT))
        nn.init.zeros_(self.head[-1].weight)                # starts as the classical filter
        nn.init.zeros_(self.head[-1].bias)

    def forward(self, f, h):
        h = self.cell(f, h)
        return LOG_MAX * torch.tanh(self.head(h) / LOG_MAX), h


class Adaptive(Strong):
    """Strong with AdaptNet choosing the noise multipliers. Same call as Strong; z is the last log multipliers."""

    def __init__(self, env, k, odom_kw, net):
        self.net = net
        super().__init__(env, k, odom_kw, online=True)

    def reset(self):
        super().reset()
        self.h = torch.zeros(self.env.n, self.net.d, device=self.env.dev)
        self.z = torch.zeros(self.env.n, N_OUT, device=self.env.dev)

    def restart(self, done):
        super().restart(done)
        self.h = torch.where(done[:, None], 0.0, self.h)
        if self._mq is not None:
            self._mq = torch.where(done[:, None], 1.0, self._mq)

    def detach(self):
        """Cut the graph (truncated backpropagation): every tensor of the filter's state."""
        for k, v in vars(self).items():
            if torch.is_tensor(v) and v.requires_grad:
                setattr(self, k, v.detach())

    def _adapt(self, obs, msg, u, new, nu_h, nu_p, u_old):
        p, nf = self.p, new.float()
        sd = torch.diagonal(self.P, dim1=1, dim2=2).clamp(min=1e-12).sqrt()
        pp = 0.5 * (sd[:, 0] ** 2 + sd[:, 1] ** 2)
        # innovations in units of their expected size (0 without a new reading), and of the velocity reading
        ih = nu_h / (self.Ph[:, 0, 0] + p["r_h"] ** 2).sqrt() * nf
        ip = nu_p / (pp + p["r_p"] ** 2).sqrt()[:, None] * nf[:, None]
        iv = (msg[:, :2] - u_old * self.x[:, 2:]) / p["r_v"][:, None] * nf[:, None]
        f = torch.cat([nf[:, None], ih[:, None], ip, iv, msg[:, 6:7],
                       self.mh[:, None] / 5, self.mp[:, None] / 5, self.rh[:, None] / 3, self.rp[:, None] / 3,
                       10 * self.Ph[:, 0, 0].clamp(min=0).sqrt()[:, None],
                       obs[:, 5:6], obs[:, :3], u, 10 * sd[:, :2], sd[:, 2:]], -1)
        f = (f / 3).clamp(-3.0, 3.0)
        self.z, self.h = self.net(f, self.h)
        return self.z.exp()


def load_adaptive(d, env, odom_kw):
    net = AdaptNet(d.get("d", 64)).to(env.dev)
    net.load_state_dict(d["net"])
    net.eval().requires_grad_(False)
    return Adaptive(env, d["k"].to(env.dev).expand(env.n, -1), odom_kw, net)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--kf", required=True, help="tuned Kalman controller (classical.py --kind kf): its gains stay fixed")
    ap.add_argument("--backend", default="cuda")
    ap.add_argument("--n-envs", type=int, default=4096)
    ap.add_argument("--iters", type=int, default=300, help="episodes (all robots redrawn each)")
    ap.add_argument("--seconds", type=float, default=10.0, help="episode length")
    ap.add_argument("--window", type=int, default=25, help="[control steps] truncated backpropagation")
    ap.add_argument("--d", type=int, default=64, help="GRU width")
    ap.add_argument("--lr", type=float, default=1e-3)
    ap.add_argument("--z-l2", type=float, default=1e-3, help="pull towards the classical filter (log multipliers^2)")
    ap.add_argument("--final-w", type=float, default=4.0, help="extra weight of the last second (J is the end error)")
    ap.add_argument("--rolling", type=float, nargs=2, default=(1e-4, 7e-3))
    ap.add_argument("--env", nargs="*", default=[], metavar="KEY=V[,V]", help="EnvCfg fields, e.g. robot_chain=1")
    ap.add_argument("--odom-mix-v", type=int, default=4, choices=(2, 3, 4), help="as in train_student.py")
    ap.add_argument("--detune", type=float, default=1.0, help="filter noises x 1/F..F per robot and episode (1: off)")
    ap.add_argument("--detune-slip", type=float, default=0.0, help="slip priors x e^(+-this) per robot and episode")
    ap.add_argument("--eval-every", type=int, default=25)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", required=True, help="also <out>.last while training; resumes from it")
    a = ap.parse_args()
    from holodex_env import PRIV, EnvCfg, HolodexEnv
    from train_student import ODOM_PRESETS
    cfg = EnvCfg(dt=0.005, roller_rolling_friction=tuple(a.rolling), rolling_per_env=True,
                 pos_err_max=1e9, friction_surface=(0.4, 1.2), com_shift_x=(-0.03, 0.03),
                 com_shift_y=(0.0, 0.0), payload_kg=(0.0, 0.0), action_scale=W_ACT)
    env = HolodexEnv(a.n_envs, cfg.override(a.env), backend=a.backend, seed=a.seed)
    n, dev, ar = env.n, env.dev, torch.arange(env.n, device=env.dev)
    odom_kw = dict(ODOM_PRESETS["gicp_v2"], mix=True, mix_v=a.odom_mix_v)
    kd = torch.load(a.kf, map_location=dev)
    assert kd["kind"] == "kf", "start from a tuned Kalman (kind kf)"
    k = kd["k"].to(dev).expand(n, -1)
    names = list(PARAMS["strong"])
    lim = torch.zeros(len(names), device=dev)
    lim[[names.index(q) for q in NOISES]] = math.log(a.detune)
    lim[[names.index(q) for q in SLIPS]] = a.detune_slip

    def gains(seed):
        """the filter of each robot this episode: the tuned one, mis-tuned at random with --detune."""
        if not lim.any():
            return k
        g = torch.Generator(device=dev).manual_seed(seed)
        return k * (lim * (2 * torch.rand(n, len(names), device=dev, generator=g) - 1)).exp()
    net = AdaptNet(a.d).to(dev)
    opt = torch.optim.Adam(net.parameters(), lr=a.lr)
    it0, last = 0, a.out + ".last"
    if os.path.exists(last):
        ck = torch.load(last, map_location=dev)
        net.load_state_dict(ck["net"])
        opt.load_state_dict(ck["opt"])
        it0 = ck["it"] + 1
        print(f"resumed at {it0}", flush=True)

    # scenario commands (as classical.py) for the even robots; the odd ones keep the env's random commands
    S, T = len(pb.SCEN), int(a.seconds / env.cfg.ctrl_dt)
    cmds = torch.zeros(T, S, 3, device=dev)
    for i, legs in enumerate(pb.SCEN.values()):
        legs = legs if isinstance(legs, list) else [(a.seconds, legs)]
        t0 = 0
        for j, (sec, c) in enumerate(legs):
            t1 = T if j == len(legs) - 1 else t0 + int(sec / env.cfg.ctrl_dt)
            cmds[t0:t1, i] = env.fit_cmd(torch.tensor([c], device=dev))[0]
            t0 = t1
    sc_rob, scen = ar % 2 == 0, (ar // 2) % S
    last_s = T - int(1.0 / env.cfg.ctrl_dt)

    def episode(seed, train, use_net=True):
        """-> mean J at the end (scenario robots, random-command robots), mean loss."""
        torch.manual_seed(seed)
        env.reset_idx(ar)
        kk = gains(seed)
        f = Adaptive(env, kk, odom_kw, net) if use_net else Strong(env, kk, odom_kw)
        obs, priv = env.observe()
        loss, tot, cnt = 0.0, 0.0, 0
        for t in range(T):
            env.cmd[sc_rob] = cmds[t, scen[sc_rob]]
            obs[sc_rob, :3] = env.cmd[sc_rob]
            with torch.set_grad_enabled(train):
                act = f(obs, priv)
                if train:
                    ep = 100 * (f.x[:, :2] - priv[:, PRIV["pos_err"]]).norm(dim=-1)
                    eh = 100 * wrap(f.eh - priv[:, PRIV["heading_err"]][:, 0]).abs()
                    w = 1.0 + a.final_w * (t >= last_s)
                    loss = loss + w * (nn.functional.smooth_l1_loss(ep, torch.zeros_like(ep))
                                       + nn.functional.smooth_l1_loss(eh, torch.zeros_like(eh))) \
                        + a.z_l2 * (f.z ** 2).sum(-1).mean()
            obs, priv, _, done, info = env.step(act.detach())
            if done.any():
                f.restart(done)
            if train and ((t + 1) % a.window == 0 or t == T - 1):
                opt.zero_grad(set_to_none=True)
                (loss / a.window).backward()
                nn.utils.clip_grad_norm_(net.parameters(), 1.0)
                opt.step()
                tot, cnt = tot + float(loss.detach()) / a.window, cnt + 1
                loss = 0.0
                f.detach()
        j = 100 * priv[:, PRIV["pos_err"]].norm(dim=-1) + 100 * priv[:, PRIV["heading_err"]][:, 0].abs()
        j = j.clamp(max=1e3)
        return j[sc_rob].mean().item(), j[~sc_rob].mean().item(), tot / max(cnt, 1)

    with torch.no_grad():
        base = [episode(10 ** 6 + s, False, False)[:2] for s in range(2)]
    jb = [sum(b[i] for b in base) / 2 for i in range(2)]
    print(f"AKF kf alone: J scenarios {jb[0]:.2f} random {jb[1]:.2f}", flush=True)
    best = None
    for it in range(it0, a.iters):
        t0 = time.time()
        js, jr, l = episode(1000 + it, True)
        print(f"AKF it {it:4d} loss {l:.3f} J scenarios {js:.2f} random {jr:.2f} |z| {net.head[-1].weight.abs().mean():.2e} "
              f"({time.time() - t0:.0f} s)", flush=True)
        if (it + 1) % a.eval_every == 0 or it == a.iters - 1:
            with torch.no_grad():
                ev = [episode(10 ** 6 + s, False)[:2] for s in range(2)]
            je = [sum(e[i] for e in ev) / 2 for i in range(2)]
            print(f"AKF eval it {it}: J scenarios {je[0]:.2f} random {je[1]:.2f} (kf alone {jb[0]:.2f} {jb[1]:.2f})", flush=True)
            torch.save(dict(net=net.state_dict(), opt=opt.state_dict(), it=it), last)
            if best is None or sum(je) < best:
                best = sum(je)
                os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
                torch.save(dict(kind="akf", k=kd["k"], names=list(PARAMS["strong"]), net=net.state_dict(), d=a.d,
                                kf=a.kf, it=it, J=je), a.out)
                print(f"AKF saved {a.out} (it {it})", flush=True)
    print("AKFDONE", flush=True)


def detune():
    """detune IN OUT --r R --q Q [--slip S]: the controller of IN with every measurement noise (r_p, r_v, r_h) x R,
    process noise and initial slip std (q_e, q_s, p_s) x Q and slip priors (s0x, s0y) x S; the rest (network) kept."""
    ap = argparse.ArgumentParser(prog="hybrid_kf.py detune")
    ap.add_argument("inp")
    ap.add_argument("out")
    ap.add_argument("--r", type=float, default=1.0)
    ap.add_argument("--q", type=float, default=1.0)
    ap.add_argument("--slip", type=float, default=1.0)
    a = ap.parse_args(sys.argv[2:])
    d = torch.load(a.inp, map_location="cpu")
    names = list(PARAMS["akfc" if d["kind"] == "akfc" else "strong"])
    k = d["k"].clone().reshape(-1)
    for q in names:
        f = a.r if q in ("r_p", "r_v", "r_h") else a.q if q in ("q_e", "q_s", "p_s") else a.slip if q in SLIPS else 1.0
        k[names.index(q)] *= f
    d["k"], d["detuned"] = k.reshape(d["k"].shape), dict(r=a.r, q=a.q, slip=a.slip, base=a.inp)
    torch.save(d, a.out)
    print("DETUNED", a.out, " ".join(f"{q}={v:.3g}" for q, v in zip(names, k.tolist())))


if __name__ == "__main__":
    detune() if sys.argv[1:2] == ["detune"] else main()
