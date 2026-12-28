#!/usr/bin/env python3
"""PPO teacher for HolodexEnv: the policy sees obs + privileged state (friction, payload, CoM, torque, heading error,
true twist). Students are distilled from it later (DAgger), see project plan.

Plain torch, no RL library (the ROCm venv can't take rsl_rl's deps safely; this also runs unchanged on Colab).

  python sim/genesis/rl/train_teacher.py --backend amdgpu --dt 0.005 --n-envs 4096 --hours 9 --out runs/teacher
  python sim/genesis/rl/train_teacher.py ... --resume runs/teacher/last.pt     # continue (e.g. Colab on Drive)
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


class Normalizer(nn.Module):
    """Running mean/std of the inputs (saved with the policy, frozen at deploy). floor: smallest std used. Gravity z
    barely changes in simulation (std ~5e-6 m/s^2), so without a floor any rounding or tilt saturates that input."""

    def __init__(self, n, floor=0.0):
        super().__init__()
        self.floor = floor
        self.register_buffer("mean", torch.zeros(n))
        self.register_buffer("var", torch.ones(n))
        self.register_buffer("count", torch.tensor(1e-4))

    def update(self, x):
        m, v, k = x.mean(0), x.var(0, unbiased=False), x.shape[0]
        d, tot = m - self.mean, self.count + k
        self.mean += d * k / tot
        self.var = (self.var * self.count + v * k + d * d * self.count * k / tot) / tot
        self.count = tot

    def forward(self, x):
        return ((x - self.mean) / (self.var.sqrt().clamp(min=self.floor) + 1e-6)).clamp(-5, 5)


def mlp(i, o, hidden=(512, 256, 128)):
    layers = []
    for h in hidden:
        layers += [nn.Linear(i, h), nn.ELU()]
        i = h
    return nn.Sequential(*layers, nn.Linear(i, o))


N_OBS = HolodexEnv.num_obs


class TrueState:
    """Stateless control law on the true errors (gains of kf4, without integral and yaw observer), as the starting point of a
    residual teacher (--base). kp_h, kd_h, kp_p: gains; eff: nominal traction (forward, sideways, turn)."""

    def __init__(self, IK, kp_h=4.13, kd_h=0.12, kp_p=0.83, eff=(0.98, 0.92, 1.0)):
        self.IK, self.kp_h, self.kd_h, self.kp_p, self.eff = IK, kp_h, kd_h, kp_p, eff

    def __call__(self, x):
        cmd, p = x[:, :3], x[:, N_OBS:]
        h, e, wz = p[:, PRIV["heading_err"]][:, 0], p[:, PRIV["pos_err"]], p[:, PRIV["twist"]][:, 2]
        c, s = torch.cos(h), torch.sin(h)
        ref = torch.stack([c * cmd[:, 0] + s * cmd[:, 1], -s * cmd[:, 0] + c * cmd[:, 1]], -1)
        fb = self.kp_p * e
        v = (ref - fb * (0.6 / fb.norm(dim=-1, keepdim=True).clamp(min=0.6))) / fb.new_tensor(self.eff[:2])
        w = (cmd[:, 2] - (self.kp_h * h + self.kd_h * (wz - cmd[:, 2])).clamp(-2.0, 2.0)) / self.eff[2]
        return ((torch.cat([v, w[:, None]], -1) - cmd) @ self.IK.T / 10.0).clamp(-1, 1)


class ActorCritic(nn.Module):
    def __init__(self, n_in, n_act, base=None, std_max=1.0):
        """base: callable x -> action, the network's output is added to it (TrueState)."""
        super().__init__()
        self.base, self.std_max = base, std_max
        self.norm = Normalizer(n_in)
        self.actor, self.critic = mlp(n_in, n_act), mlp(n_in, 1)
        self.log_std = nn.Parameter(torch.full((n_act,), -0.5))

    def dist(self, x):
        mu = self.actor(self.norm(x))
        return torch.distributions.Normal(mu if self.base is None else mu + self.base(x), self.std())

    def std(self):
        # actions are clamped to [-1, 1] by the env: a wider std costs nothing, so entropy alone would inflate it
        return self.log_std.clamp(max=math.log(self.std_max)).exp()

    def value(self, x):
        return self.critic(self.norm(x))[:, 0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", default="cpu")
    ap.add_argument("--dt", type=float, default=0.005)
    ap.add_argument("--n-envs", type=int, default=4096)
    ap.add_argument("--steps", type=int, default=24, help="rollout length per env")
    ap.add_argument("--iters", type=int, default=10 ** 9)
    ap.add_argument("--hours", type=float, default=1e9, help="stop after this wall time")
    ap.add_argument("--out", default="runs/teacher")
    ap.add_argument("--resume", default="")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--save-every", type=int, default=50)
    ap.add_argument("--action-scale", type=float, default=5.0, help="rad/s per unit of residual action (saved in ckpt)")
    ap.add_argument("--act-delay", default="0,0", help="loop latency range [ms] 'lo,hi', sampled per episode (20 ms steps)")
    ap.add_argument("--rolling", type=float, nargs=2, default=None, help="roller rolling friction range (slip), log-uniform")
    ap.add_argument("--rolling-per-env", action="store_true", help="each robot draws its own slip (EnvCfg.rolling_per_env)")
    ap.add_argument("--rolling-resample", type=float, default=10.0, help="[s], one value for all robots")
    ap.add_argument("--pos-err-max", type=float, default=0.25, help="[m] the position reference is dragged along beyond this")
    ap.add_argument("--ref-jump", type=float, default=0.0, help="chance per command that the position reference jumps <=30 cm")
    ap.add_argument("--patch-rate", type=float, default=0.0, help="friction patches per second per robot")
    ap.add_argument("--push-rate", type=float, default=0.0, help="velocity kicks per second per robot")
    ap.add_argument("--clean-prob", type=float, default=0.0, help="share of episodes with no slip (needs --rolling-per-env)")
    ap.add_argument("--reward", nargs="*", default=[], help="reward scale overrides, e.g. heading=1.0")
    ap.add_argument("--env", nargs="*", default=[], metavar="KEY=V[,V]",
                    help="any other EnvCfg field, e.g. tug_rate=0.1 tug_f=5,25 priv_wrench=1 (a comma makes a tuple)")
    ap.add_argument("--std-max", type=float, default=1.0, help="largest exploration std [action units]; at 1.0 every teacher from teacher8 on "
                    "ended with its std stuck there")
    ap.add_argument("--base", action="store_true", help="the network corrects the control law TrueState, starting at zero; from --resume "
                    "only the critic and the input normalizer are kept")
    ap.add_argument("--fresh-actor", action="store_true", help="as --base without the law: from --resume only the critic and the normalizer "
                    "are kept, the actor starts at the open loop (zero action)")
    ap.add_argument("--sat-w", type=float, default=0.0, help="weight of mean(relu(|mean action| - 1)^2): past the clip every sample is the same "
                    "action, so PPO has no gradient to come back (teachers up to v12 ended with nearly every wheel there)")
    a = ap.parse_args()
    gamma, lam, clip, epochs, n_mb, ent_coef, kl_target = 0.99, 0.95, 0.2, 5, 4, 0.001, 0.01

    os.makedirs(a.out, exist_ok=True)
    a.act_delay = tuple(round(float(x) / 20) for x in a.act_delay.split(","))
    cfg = EnvCfg(dt=a.dt, action_scale=a.action_scale, act_delay=a.act_delay, rolling_resample_s=a.rolling_resample,
                 rolling_per_env=a.rolling_per_env, pos_err_max=a.pos_err_max, ref_jump_p=a.ref_jump,
                 patch_rate=a.patch_rate, push_rate=a.push_rate, clean_prob=a.clean_prob,
                 **(dict(roller_rolling_friction=tuple(a.rolling), rolling_log=True) if a.rolling else {}))
    cfg.reward_scales.update({k: float(v) for k, v in (kv.split("=") for kv in a.reward)})
    for kv in a.env:
        k, v = kv.split("=")
        assert hasattr(cfg, k), f"EnvCfg has no {k}"
        setattr(cfg, k, tuple(float(x) for x in v.split(",")) if "," in v else type(getattr(cfg, k))(float(v)))
    print("reward scales", cfg.reward_scales, "action_scale", cfg.action_scale)
    env = HolodexEnv(a.n_envs, cfg, backend=a.backend, seed=a.seed)
    dev, N, T = env.dev, env.n, a.steps
    n_in = env.num_obs + env.num_privileged
    ac = ActorCritic(n_in, env.num_actions, TrueState(env.IK) if a.base else None, a.std_max).to(dev)
    assert not a.base or a.action_scale == 10.0
    opt = torch.optim.Adam(ac.parameters(), lr=1e-3)
    lr, it0, total = 1e-3, 0, 0
    if a.resume:
        ck = torch.load(a.resume, map_location=dev)
        if ck["n_in"] < n_in:      # 2026-12-16: wider privileged vector (priv_wrench): new inputs start at zero weight
            k = n_in - ck["n_in"]
            m = dict(ck["model"])
            for net in ("actor", "critic"):
                w = m[f"{net}.0.weight"]
                m[f"{net}.0.weight"] = torch.cat([w, w.new_zeros(w.shape[0], k)], 1)
            m["norm.mean"] = torch.cat([m["norm.mean"], m["norm.mean"].new_zeros(k)])
            m["norm.var"] = torch.cat([m["norm.var"], m["norm.var"].new_ones(k)])
            ac.load_state_dict(m)                          # fresh Adam state: its moments have the old shapes
            print(f"expanded {a.resume}: n_in {ck['n_in']} -> {n_in} (new inputs zero-weighted)")
        else:
            ac.load_state_dict(ck["model"]), opt.load_state_dict(ck["opt"])
        lr, it0, total = ck["lr"], ck["iter"] + 1, ck["total_steps"]
        with torch.no_grad():
            ac.log_std.clamp_(max=math.log(a.std_max))
        if (a.base and not ck.get("base")) or (a.fresh_actor and not ck.get("fresh_actor")):
            for m in ac.actor:
                if isinstance(m, nn.Linear):
                    m.reset_parameters()
            opt, lr = torch.optim.Adam(ac.parameters(), lr=1e-3), 1e-3
        print(f"resumed {a.resume} at iter {it0}, {total:.3g} steps")

    def save(path, it):
        torch.save(dict(model=ac.state_dict(), opt=opt.state_dict(), lr=lr, iter=it, total_steps=total,
                        n_in=n_in, n_act=env.num_actions, dt=a.dt,
                        action_scale=a.action_scale, act_delay=a.act_delay, priv_wrench=cfg.priv_wrench,
                        priv_inflight=cfg.priv_inflight, base=a.base, std_max=a.std_max, fresh_actor=a.fresh_actor), path)

    if (a.base and not (a.resume and ck.get("base"))) or (a.fresh_actor and not ck.get("fresh_actor")):
        nn.init.zeros_(ac.actor[-1].weight), nn.init.zeros_(ac.actor[-1].bias)

    buf = {k: torch.zeros(T, N, *s, device=dev) for k, s in
           dict(x=(n_in,), act=(env.num_actions,), mu=(env.num_actions,), logp=(), val=(), rew=(), done=()).items()}
    obs, priv = env.reset()
    # desync episodes so command switches / resets don't hit all envs at once
    env.step_count[:] = torch.randint(0, env.max_steps, (N,), device=dev)
    x = torch.cat([obs, priv], -1)
    ep_rew, ep_len = torch.zeros(N, device=dev), torch.zeros(N, device=dev)
    log_f = open(os.path.join(a.out, "log.csv"), "a", newline="")
    log = csv.writer(log_f)
    t_start = time.time()
    for it in range(it0, a.iters):
        t0 = time.time()
        ep_stats = torch.zeros(5, device=dev)                  # n_done, sum rew, sum len, sum |head|, fell
        terms_sum = {}
        # ---------------------------------------------------------------- rollout
        with torch.no_grad():
            for t in range(T):
                d = ac.dist(x)
                act = d.sample()
                v = ac.value(x)
                head = x[:, env.num_obs + PRIV["heading_err"].start].abs()  # before step (pre-reset)
                obs, priv, rew, done, info = env.step(act)
                # time-out is not a real terminal: bootstrap with the current value
                rew = rew + gamma * v * info["time_out"].float()
                buf["x"][t], buf["act"][t], buf["mu"][t], buf["logp"][t] = x, act, d.mean, d.log_prob(act).sum(-1)
                buf["val"][t], buf["rew"][t], buf["done"][t] = v, rew, done.float()
                # episode stats stay on the GPU (no .item()/bool indexing): every host sync stalls the kernel queue
                for k, val in info["rew_terms"].items():
                    terms_sum[k] = terms_sum.get(k, 0.0) + val.mean()
                ep_rew += rew
                ep_len += 1
                df = done.float()
                ep_stats += torch.stack([df.sum(), (ep_rew * df).sum(), (ep_len * df).sum(), (head * df).sum(),
                                         info["fell"].float().sum()])
                ep_rew.masked_fill_(done, 0.0), ep_len.masked_fill_(done, 0.0)
                x = torch.cat([obs, priv], -1)
            last_v = ac.value(x)
            # GAE
            adv = torch.zeros_like(buf["rew"])
            gae = torch.zeros(N, device=dev)
            for t in reversed(range(T)):
                nv = last_v if t == T - 1 else buf["val"][t + 1]
                nd = 1.0 - buf["done"][t]
                delta = buf["rew"][t] + gamma * nv * nd - buf["val"][t]
                gae = delta + gamma * lam * nd * gae
                adv[t] = gae
            ret = adv + buf["val"]
        t_roll = time.time() - t0
        # ---------------------------------------------------------------- update
        flat = {k: v.flatten(0, 1) for k, v in buf.items()}
        old_std = ac.std().detach().clone()
        adv_f, ret_f = adv.flatten(), ret.flatten()
        adv_f = (adv_f - adv_f.mean()) / (adv_f.std() + 1e-8)
        M = adv_f.shape[0]
        for _ in range(epochs):
            perm = torch.randperm(M, device=dev)
            for mb in perm.chunk(n_mb):
                d = ac.dist(flat["x"][mb])
                logp = d.log_prob(flat["act"][mb]).sum(-1)
                ratio = (logp - flat["logp"][mb]).exp()
                a_mb = adv_f[mb]
                pg = -torch.min(ratio * a_mb, ratio.clamp(1 - clip, 1 + clip) * a_mb).mean()
                v = ac.value(flat["x"][mb])
                v_old = flat["val"][mb]
                v_clip = v_old + (v - v_old).clamp(-clip, clip)
                vf = torch.max((v - ret_f[mb]) ** 2, (v_clip - ret_f[mb]) ** 2).mean()
                ent = d.entropy().sum(-1).mean()
                loss = pg + 1.0 * vf - ent_coef * ent
                if a.sat_w:
                    loss = loss + a.sat_w * ((d.mean.abs() - 1.0).clamp(min=0.0) ** 2).mean()
                opt.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(ac.parameters(), 1.0)
                opt.step()
                with torch.no_grad():                      # adaptive lr on the KL (as rsl_rl)
                    old = torch.distributions.Normal(flat["mu"][mb], old_std)
                    kl = torch.distributions.kl_divergence(old, d).sum(-1).mean().item()
                    lr = max(1e-5, lr / 1.5) if kl > 2 * kl_target else min(1e-2, lr * 1.5) if kl < kl_target / 2 else lr
                    for g in opt.param_groups:
                        g["lr"] = lr
        with torch.no_grad():                              # after the update: stored log-probs must match the norm used
            ac.norm.update(flat["x"])
        total += T * N
        # ---------------------------------------------------------------- log
        dt_it = time.time() - t0
        n_done, s_rew, s_len, s_head, fell = ep_stats.tolist()
        r, l, h = (s_rew / n_done, s_len / n_done, s_head / n_done) if n_done else (float("nan"),) * 3
        fell = int(fell)
        terms = {k: v.item() / T for k, v in terms_sum.items()}
        row = [it, total, round(time.time() - t_start), r, l, h, fell, vf.item(), kl, lr, ac.std().mean().item(),
               *[terms[k] for k in sorted(terms)]]
        if it == 0 and not a.resume:
            log.writerow(["iter", "steps", "wall_s", "ep_rew", "ep_len", "ep_end_heading_err", "fell", "value_loss",
                          "kl", "lr", "action_std", *sorted(terms)])
        log.writerow(row)
        log_f.flush()
        if it % 10 == 0:
            print(f"it {it:5d} | {total:.3g} steps | {T * N / dt_it:,.0f} st/s (roll {t_roll / dt_it:.0%}) | "
                  f"ep_rew {r:7.3f} len {l:5.0f} |head| {h:.3f} fell {fell} | track_lin {terms['track_lin']:.3f} "
                  f"heading {terms['heading']:.3f} | std {ac.std().mean():.3f} lr {lr:.1e}", flush=True)
        if it % a.save_every == 0:
            save(os.path.join(a.out, f"model_{it:05d}.pt"), it)
        save(os.path.join(a.out, "last.pt"), it)
        if time.time() - t_start > a.hours * 3600:
            print(f"time budget reached at iter {it}")
            break


if __name__ == "__main__":
    main()
