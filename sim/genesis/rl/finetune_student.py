#!/usr/bin/env python3
"""PPO fine-tuning of a distilled student, with a privileged critic.

Why: imitation copies what the teacher does with the exact state. A student that only estimates it needs a different
policy (trust odometry when it is good, dead-reckon when it is gone), which imitation averages away: s11 stalled at
loss ~0.2 (2026-12-13). Here the student is paid for the true error, with its own sensors.

Same sensors, robots and slips as the distillation run, all read from its checkpoint. The critic (training only) starts
from the teacher's, which must have been trained on the same reward. Output loads like any student (check_dt.load_policy).

  python sim/genesis/rl/finetune_student.py --init runs/s11_mixmem/last.pt --teacher runs/teacher9/model_01200.pt \
      --reward heading=1.0 position_far=5.0 action_rate=-0.3 --iters 600 --out runs/s12_ft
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
from train_student import VIBRATION, Hist, Odom, Student, Tilt  # noqa: E402
from train_teacher import ActorCritic  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--init", required=True, help="distilled student (odometry student, no camera)")
    ap.add_argument("--teacher", required=True, help="its critic is the starting point")
    ap.add_argument("--out", required=True, help="resumes from <out>/last.pt if it exists")
    ap.add_argument("--backend", default="cuda")
    ap.add_argument("--dt", type=float, default=0.005)
    ap.add_argument("--n-envs", type=int, default=8192)
    ap.add_argument("--steps", type=int, default=24)
    ap.add_argument("--iters", type=int, default=600)
    ap.add_argument("--critic-iters", type=int, default=5, help="critic only, before the policy moves")
    ap.add_argument("--epochs", type=int, default=2)
    ap.add_argument("--n-mb", type=int, default=16)
    ap.add_argument("--part", type=int, default=1024, help="windows per backward pass (VRAM only)")
    ap.add_argument("--lr", type=float, default=1e-4)
    ap.add_argument("--kl", type=float, default=0.01)
    ap.add_argument("--std", type=float, default=0.2, help="initial exploration, in action units")
    ap.add_argument("--rolling", type=float, nargs=2, default=(1e-4, 7e-3))
    ap.add_argument("--ref-jump", type=float, default=0.2)
    ap.add_argument("--pos-err-max", type=float, default=1.0)
    ap.add_argument("--reward", nargs="*", default=[])
    ap.add_argument("--residual", action="store_true", help="learn a correction added to the Kalman controller's action, "
                    "starting at zero (= that controller); --init must be a --kf student")
    ap.add_argument("--drop-vibration", action="store_true", help="hide the channels in VIBRATION (default: as in --init)")
    ap.add_argument("--gz-noise", type=float, default=None, help="as in train_student.py (default: as in --init)")
    ap.add_argument("--cmd-hold", type=float, default=0.0, help="EnvCfg.cmd_hold_prob")
    ap.add_argument("--cmd-full", type=float, default=0.0, help="EnvCfg.cmd_full_prob")
    ap.add_argument("--patch-rate", type=float, default=0.0, help="EnvCfg.patch_rate (mid-episode friction patches)")
    ap.add_argument("--push-rate", type=float, default=0.0, help="EnvCfg.push_rate")
    ap.add_argument("--clean-prob", type=float, default=0.0, help="EnvCfg.clean_prob (no-slip episodes)")
    ap.add_argument("--res-l2", type=float, default=0.0,
                    help="--residual: weight of mean(correction^2) in the policy loss, so the student leaves the "
                         "Kalman controller alone unless correcting pays (2026-12-15, s18)")
    ap.add_argument("--res-l2-calm", action="store_true",
                    help="--res-l2 only where nothing needs correcting (HolodexEnv.calm() and Odom calm): follow the "
                         "Kalman controller when all is well, correct freely otherwise (2026-12-16, s20)")
    ap.add_argument("--env", nargs="*", default=[], metavar="KEY=V[,V]",
                    help="any other EnvCfg field, e.g. tug_rate=0.1 tug_f=5,30 (a comma makes a tuple)")
    ap.add_argument("--odom-mix-v", type=int, default=None, choices=(2, 3, 4),
                    help="odometry quality draw (train_student.MIX/MIX3); 3 = real spin failures incl. silent GICP "
                         "divergence (2026-12-18); 4 = 3 + a moving object dragging the pose. Default: as in --init")
    ap.add_argument("--kf", default="", help="other gains for the Kalman controller under the student (classical.py)")
    ap.add_argument("--save-every", type=int, default=50)
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()
    assert a.res_l2 == 0.0 or a.residual, "--res-l2 needs --residual"
    assert not a.res_l2_calm or a.res_l2 > 0, "--res-l2-calm needs --res-l2"
    gamma, lam, clip = 0.99, 0.95, 0.2
    os.makedirs(a.out, exist_ok=True)
    last = os.path.join(a.out, "last.pt")
    resume = os.path.exists(last)

    cfg = EnvCfg(dt=a.dt, pos_err_max=a.pos_err_max, ref_jump_p=a.ref_jump, rolling_per_env=True, rolling_log=True,
                 cmd_hold_prob=a.cmd_hold, cmd_full_prob=a.cmd_full,
                 patch_rate=a.patch_rate, push_rate=a.push_rate, clean_prob=a.clean_prob,
                 roller_rolling_friction=tuple(a.rolling))
    cfg.reward_scales.update({k: float(v) for k, v in (kv.split("=") for kv in a.reward)})
    cfg.override(a.env)
    tk = torch.load(a.teacher, map_location="cpu")
    cfg.priv_wrench = bool(tk.get("priv_wrench", False))     # the critic's inputs follow the teacher (teacher11: wrench)
    cfg.priv_inflight = bool(tk.get("priv_inflight", False))
    env = HolodexEnv(a.n_envs, cfg, backend=a.backend, seed=a.seed)
    dev, N, T = env.dev, env.n, a.steps
    assert tk["n_in"] == env.num_obs + env.num_privileged, (tk["n_in"], env.num_obs, env.num_privileged)
    ck = torch.load(last if resume else a.init, map_location=dev)
    assert ck.get("odom") and not ck.get("motion"), "odometry students only"
    env.cfg.action_scale = ck["action_scale"]
    if a.drop_vibration:
        ck["drop"] = list(VIBRATION)
    if a.gz_noise is not None:
        ck["gz_noise"] = a.gz_noise
    st = Student(ck["arch"], ck["n_obs"], ck["n_act"], ck["hist"], ck["d"], ck["layers"], ck["std_floor"],
                 ck.get("residual", False), ck.get("drop", ())).to(dev)
    st.load_state_dict(ck["model"])                           # its normalizer stays frozen
    if a.residual and not st.residual:
        assert not resume and ck["arch"] == "tf" and ck["odom"].get("kf"), "--residual needs a new run from a tf --kf student"
        assert ck["action_scale"] == 10.0, "classical.W_ACT"
        st.residual = ck["residual"] = True
        nn.init.zeros_(st.head[-1].weight), nn.init.zeros_(st.head[-1].bias)
    log_std = nn.Parameter(torch.full((ck["n_act"],), a.std, device=dev).log())
    assert tk["action_scale"] == ck["action_scale"]
    ac = ActorCritic(tk["n_in"], tk["n_act"]).to(dev)         # only norm + critic are used
    ac.load_state_dict(tk["model"])
    opt = torch.optim.Adam([*st.parameters(), log_std], lr=a.lr)
    opt_v = torch.optim.Adam(ac.critic.parameters(), lr=5e-4)
    lr, it0 = a.lr, 0
    if resume:
        p = ck["ppo"]
        log_std.data.copy_(p["log_std"]), ac.load_state_dict(p["critic"]), opt.load_state_dict(p["opt"])
        opt_v.load_state_dict(p["opt_v"])
        lr, it0 = p["lr"], ck["iter"] + 1
        print(f"resumed {last} from iter {it0}", flush=True)
    if a.odom_mix_v is not None:
        assert ck["odom"].get("mix"), "--odom-mix-v needs a student trained with --odom-mix"
        ck["odom"] = dict(ck["odom"], mix_v=a.odom_mix_v)    # saved with the checkpoint (evaluations: mix=False)
    if a.kf:
        assert ck["odom"].get("kf"), "--kf needs a student with a Kalman controller"
        ck["odom"] = dict(ck["odom"], kf=a.kf)
    meta = {k: v for k, v in ck.items() if k not in ("model", "opt", "ppo", "iter")}

    def save(path, it, full=True):
        torch.save({**meta, "model": st.state_dict(), "iter": it, "init": a.init, **(dict(ppo=dict(
            log_std=log_std.data, critic=ac.state_dict(), opt=opt.state_dict(), opt_v=opt_v.state_dict(), lr=lr))
            if full else {})}, path + ".tmp")
        os.replace(path + ".tmp", path)

    obs, priv = env.reset()
    env.step_count[:] = torch.randint(0, env.max_steps, (N,), device=dev)
    nodone = torch.zeros(N, dtype=torch.bool, device=dev)
    feat, tilt = Odom(**ck["odom"]), Tilt(env, ck.get("tilt", 0.0), gz_noise=ck.get("gz_noise", 0.0))
    L = ck.get("long", 0)
    window = Hist(ck["hist"] - L, L, ck.get("stride", 10))
    hist = window(feat(tilt(obs), priv, nodone)).half()       # the policy always sees what the buffer stores
    H, F = hist.shape[1:]
    mean = lambda h: torch.cat([st(x.float()) for x in h.split(a.part * 2)])  # noqa: E731
    bh = torch.zeros(T, N, H, F, device=dev, dtype=torch.float16)
    bx = torch.zeros(T, N, tk["n_in"], device=dev)
    ba, bm = torch.zeros(T, N, 4, device=dev), torch.zeros(T, N, 4, device=dev)
    br, bd, bv, bc = (torch.zeros(T, N, device=dev) for _ in range(4))

    def odom_calm():
        """Odometry the Kalman controller can trust: tracking not lost, not blind, no yaw-scale error (degenerate
        geometry stays: it is part of the nominal gicp_v2 odometry)."""
        ok = torch.ones(N, dtype=torch.bool, device=dev)
        if torch.is_tensor(getattr(feat, "lost", None)):
            ok &= feat.lost == 0
        if torch.is_tensor(getattr(feat, "blind", None)):
            ok &= ~feat.blind
        if torch.is_tensor(getattr(feat, "obj_v", None)):
            ok &= feat.obj_v == 0
        ys = getattr(feat, "yaw_scale", 0.0)
        return ok & (ys == 0) if torch.is_tensor(ys) else ok & (ys == 0.0)
    new_log = not (resume and os.path.exists(os.path.join(a.out, "log.csv")))
    log_f = open(os.path.join(a.out, "log.csv"), "w" if new_log else "a", newline="")
    log = csv.writer(log_f)
    if new_log:
        log.writerow(["iter", "wall_s", "rew_per_s", "pos_err_cm", "heading_deg", "fell", "value_loss", "kl", "lr",
                      "std", "mean_change_rad_s", "correction_abs"])
    t_start = time.time()
    for it in range(it0, a.iters):
        t0 = time.time()
        std = log_std.detach().exp().clamp(0.05, 0.5)
        stat = torch.zeros(6, device=dev)                     # reward, |e|, |heading|, fell, change of the mean action, |correction|
        with torch.no_grad():
            for t in range(T):
                x = torch.cat([obs, priv], -1)
                mu, v = mean(hist), ac.value(x)
                act = mu + std * torch.randn_like(mu)
                bh[t], bx[t], ba[t], bm[t], bv[t] = hist, x, act, mu, v
                if a.res_l2_calm:
                    bc[t] = (env.calm() & odom_calm()).float()
                obs, priv, rew, done, info = env.step(act)
                stat += torch.stack([rew.mean() / env.cfg.ctrl_dt, 100 * priv[:, PRIV["pos_err"]].norm(dim=-1).mean(),
                                     57.2958 * priv[:, PRIV["heading_err"]].abs().mean(), info["fell"].float().sum() * T,
                                     (mu.clamp(-1, 1) - bm[t - 1].clamp(-1, 1)).abs().mean() * env.cfg.action_scale
                                     * T / (T - 1) if t else stat.new_zeros(()),
                                     (mu - hist[:, -1, st.n_obs - 4:st.n_obs].float()).abs().mean() if st.residual
                                     else stat.new_zeros(())]) / T
                br[t] = rew + gamma * v * info["time_out"].float()     # a time-out is not a real end
                bd[t] = done.float()
                hist = window(feat(tilt(obs, done), priv, done), done).half()
            nv, gae, adv = ac.value(torch.cat([obs, priv], -1)), torch.zeros(N, device=dev), torch.zeros_like(br)
            for t in reversed(range(T)):
                nd = 1.0 - bd[t]
                gae = br[t] + gamma * nv * nd - bv[t] + gamma * lam * nd * gae
                adv[t], nv = gae, bv[t]
            ret = (adv + bv).flatten()
            adv = adv.flatten()
            adv = (adv - adv.mean()) / (adv.std() + 1e-8)
        fh, fx, fa, fm = bh.flatten(0, 1), bx.flatten(0, 1), ba.flatten(0, 1), bm.flatten(0, 1)
        fc = bc.flatten()
        logp0 = torch.distributions.Normal(fm, std).log_prob(fa).sum(-1)
        for _ in range(5):                                    # critic: cheap MLP, large minibatches
            for mb in torch.randperm(len(fx), device=dev).chunk(4):
                vf = ((ac.value(fx[mb]) - ret[mb]) ** 2).mean()
                opt_v.zero_grad()
                vf.backward()
                nn.utils.clip_grad_norm_(ac.critic.parameters(), 1.0)
                opt_v.step()
        kls = []
        if it >= a.critic_iters:
            for _ in range(a.epochs):
                for mb in torch.randperm(len(fh), device=dev).chunk(a.n_mb):
                    opt.zero_grad()
                    kl = torch.zeros((), device=dev)
                    for part in mb.split(a.part):
                        h = fh[part].float()
                        mu_p = st(h)
                        d = torch.distributions.Normal(mu_p, log_std.exp().clamp(0.05, 0.5))
                        ratio = (d.log_prob(fa[part]).sum(-1) - logp0[part]).exp()
                        pg = -torch.min(ratio * adv[part], ratio.clamp(1 - clip, 1 + clip) * adv[part]).sum() / len(mb)
                        if a.res_l2:
                            corr = mu_p - h[:, -1, st.n_obs - 4:st.n_obs]
                            c2 = (corr ** 2).sum(-1)
                            pg = pg + a.res_l2 * ((c2 * fc[part]) if a.res_l2_calm else c2).sum() / len(mb)
                        pg.backward()
                        with torch.no_grad():
                            kl += torch.distributions.kl_divergence(torch.distributions.Normal(fm[part], std), d).sum() / len(mb)
                    nn.utils.clip_grad_norm_([*st.parameters(), log_std], 1.0)
                    opt.step()
                    k = kl.item()
                    kls.append(k)
                    lr = max(1e-5, lr / 1.5) if k > 2 * a.kl else min(1e-3, lr * 1.5) if k < a.kl / 2 else lr
                    for g in opt.param_groups:
                        g["lr"] = lr
        s = stat.tolist()
        row = [it, round(time.time() - t_start), *s[:3], int(s[3]), vf.item(), sum(kls) / max(len(kls), 1), lr,
               std.mean().item(), s[4], s[5]]
        log.writerow(row)
        log_f.flush()
        if it % 10 == 0:
            print(f"it {it:4d} | {time.time() - t0:.1f} s | rew/s {s[0]:6.3f} |e| {s[1]:5.1f} cm |head| {s[2]:.2f} deg "
                  f"fell {int(s[3])} | vf {row[6]:.3f} kl {row[7]:.4f} lr {lr:.1e} std {row[9]:.3f} change {s[4]:.2f} "
                  f"corr {s[5]:.3f}" + (f" calm {fc.mean():.2f}" if a.res_l2_calm else ""), flush=True)
        if it % a.save_every == 0:
            save(os.path.join(a.out, f"model_{it:05d}.pt"), it, full=False)
        save(last, it)


if __name__ == "__main__":
    main()
