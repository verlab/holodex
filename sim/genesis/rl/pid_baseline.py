#!/usr/bin/env python3
"""Classical baseline: firmware IK + heading/position PID fed by the BNO086 model and small_gicp odometry (Odom preset).

The real HoloDex used a hand-tuned heading PID on the IMU, with small_gicp correcting the pose; a gain set stable on one
floor / battery placement went unstable on another. Here every env runs its own gain set (random search, same sets in
every condition), so one process per condition gives, for free:
  * the best PID per condition (oracle retune), * the cross table (gains tuned on condition A run on condition B),
  * the best single fixed gain set over all conditions (strongest deployable PID).
A learned policy runs through the same scenarios and conditions with --policy, for a like-for-like comparison.

Controller (50 Hz, ctrl_dt), corrections added to the command before the IK (as a residual action):
  heading = BNO yaw + offset to small_gicp (offset updated while gicp is valid, held while LOST)
  wz += -(Kp_h e_h + Ki_h int e_h + Kd_h (gyro_z - cmd_wz))
  v  += -(Kp_p e_p + Ki_p int e_p)        (e_p = last valid gicp position error, body frame; integral only when valid)

  python sim/genesis/rl/pid_baseline.py --backend cuda --floor 0.8 --com-x 0.0 --out runs/pid/f0.8_c+0.00.pt
  python sim/genesis/rl/pid_baseline.py --backend cuda --floor 0.8 --com-x 0.0 --policy runs/student6_tf_gicp_h32/last.pt \
      --out runs/pid/pol_tfh32_f0.8_c+0.00.pt
  python sim/genesis/rl/pid_baseline.py --analyze runs/pid
"""
import argparse
import glob
import math
import os
import sys

import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

SECONDS = 10.0
SCEN = dict(forward=(0.3, 0.0, 0.0), strafe_l=(0.0, 0.3, 0.0), strafe_r=(0.0, -0.3, 0.0), diagonal=(0.25, 0.25, 0.0),
            spin=(0.0, 0.0, 1.0), fwd_turn_l=(0.3, 0.0, 1.0), fwd_turn_r=(0.3, 0.0, -1.0), stand=(0.0, 0.0, 0.0),
            square=[(2.0, (0.0, 0.3, 0.0)), (2.0, (0.3, 0.0, 0.0)), (2.0, (0.0, -0.3, 0.0)), (2.0, (-0.3, 0.0, 0.0))])
# gain search ranges (log-uniform where marked); set 0 = all zero = IK only
RANGES = dict(kp_h=(0.3, 10.0, True), ki_h=(0.0, 5.0, False), kd_h=(0.0, 0.5, False),
              kp_p=(0.0, 4.0, False), ki_p=(0.0, 1.5, False), kv_p=(0.0, 1.5, False))
# correction authority [m/s, rad/s]. v1 used 0.2 / 1.0: with ~50% lateral roller slip under plain IK that capped the
# strafe command at 0.5 m/s (~0.24 achieved), an unfair limit next to the policies' 10 rad/s residual. Now ~policy-sized.
V_MAX, W_MAX = 0.6, 2.0


def sample_gains(g, dev):
    gen = torch.Generator().manual_seed(1234)                      # identical sets in every condition
    cols = []
    for lo, hi, log in RANGES.values():
        u = torch.rand(g, generator=gen)
        cols.append(torch.exp(math.log(lo) + u * (math.log(hi) - math.log(lo))) if log else lo + u * (hi - lo))
    k = torch.stack(cols, -1)
    k[0] = 0.0
    return k.to(dev)


class PID:
    def __init__(self, env, k, odom_kw):
        self.env, self.k, self.odom_kw = env, k, odom_kw
        self.reset()

    def reset(self):
        from train_student import Odom
        n, dev = self.env.n, self.env.dev
        self.odom = Odom(**self.odom_kw)
        self.off = torch.zeros(n, device=dev)           # gicp heading - BNO heading
        self.ih = torch.zeros(n, device=dev)
        self.ep = torch.zeros(n, 2, device=dev)
        self.ip = torch.zeros(n, 2, device=dev)
        self.tw = torch.zeros(n, 2, device=dev)
        self.nodone = torch.zeros(n, dtype=torch.bool, device=dev)

    def __call__(self, obs, priv):
        env, k, dt = self.env, self.k, self.env.cfg.ctrl_dt
        f = self.odom(obs, priv, self.nodone)
        cmd, gz, yaw_bno = obs[:, 0:3], obs[:, 5], obs[:, 20]
        valid = f[:, 27] > 0.5
        self.off = torch.where(valid, f[:, 24] - yaw_bno, self.off)
        eh = yaw_bno + self.off
        eh = torch.remainder(eh + math.pi, 2 * math.pi) - math.pi
        self.ih = (self.ih + eh * dt).clamp(-0.5, 0.5)
        self.ep = torch.where(valid[:, None], f[:, 25:27], self.ep)
        self.ip = torch.where(valid[:, None], (self.ip + self.ep * dt).clamp(-0.3, 0.3), self.ip)
        # velocity loop on the gicp twist (held while invalid): makes up for steady roller slip the position loop lags on
        self.tw = torch.where(valid[:, None], f[:, 21:23], self.tw)
        wz = -(k[:, 0] * eh + k[:, 1] * self.ih + k[:, 2] * (gz - cmd[:, 2]))
        v = -(k[:, 3, None] * self.ep + k[:, 4, None] * self.ip) + k[:, 5, None] * (cmd[:, :2] - self.tw)
        corr = torch.cat([v.clamp(-V_MAX, V_MAX), wz.clamp(-W_MAX, W_MAX)[:, None]], -1)
        return (corr @ env.IK.T) / env.cfg.action_scale


def run(a):
    from check_dt import load_policy
    from holodex_env import PRIV, EnvCfg, HolodexEnv
    from train_student import ODOM_PRESETS
    ecfg = EnvCfg(dt=a.dt, roller_rolling_friction=(a.rolling,) * 2, pos_err_max=1e9,
                  friction_surface=(a.floor,) * 2, com_shift_x=(a.com_x,) * 2, com_shift_y=(0.0, 0.0),
                  payload_kg=(0.0, 0.0), act_delay=(round(a.act_delay / 20),) * 2)
    env = HolodexEnv(a.n_envs, ecfg, backend=a.backend, seed=0)
    odom_kw = dict(ODOM_PRESETS[a.preset])
    if a.policy:
        act = load_policy(a.policy, env, odom_kw)
        gains = None
    else:
        env.cfg.action_scale = 10.0                  # wide residual authority; the PID clamps its own correction
        gains = sample_gains(a.n_gains, env.dev)
        k = gains[torch.arange(env.n, device=env.dev) % a.n_gains]
        act = PID(env, k, odom_kw)
    res = {}
    for name, legs in SCEN.items():
        legs = legs if isinstance(legs, list) else [(a.seconds, legs)]
        torch.manual_seed(1)
        env.reset_idx(torch.arange(env.n, device=env.dev))
        env.cmd_steps = 10 ** 9
        act.reset()
        obs, priv = env.observe()
        fell = torch.zeros(env.n, dtype=torch.bool, device=env.dev)
        werr2, verr2, cnt, t = torch.zeros(env.n, device=env.dev), torch.zeros(env.n, device=env.dev), 0, 0
        for sec, cmd in legs:
            env.cmd[:] = torch.tensor(cmd, device=env.dev)
            c = env.cmd[0]
            sec = sec * a.seconds / SECONDS if isinstance(SCEN[name], list) else sec
            for _ in range(max(1, int(sec / env.cfg.ctrl_dt))):
                with torch.no_grad():
                    obs, priv, _, done, info = env.step(act(obs, priv))
                fell |= info["fell"]
                t += 1
                if t * env.cfg.ctrl_dt < 1.0:                       # skip the start-up ramp
                    continue
                tw = priv[:, PRIV["twist"]]
                werr2 += (tw[:, 2] - c[2]) ** 2                      # yaw-rate wobble ("looking side to side")
                verr2 += ((tw[:, :2] - c[:2]) ** 2).sum(-1)
                cnt += 1
        res[name] = dict(e=priv[:, PRIV["pos_err"]].norm(dim=-1).cpu(), h=priv[:, PRIV["heading_err"]][:, 0].abs().cpu(),
                         w_rms=(werr2 / cnt).sqrt().cpu(), v_rms=(verr2 / cnt).sqrt().cpu(), fell=fell.cpu())
        print(f"{name:10s} done", flush=True)
    os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
    torch.save(dict(res=res, gains=None if gains is None else gains.cpu(), n_gains=a.n_gains, policy=a.policy,
                    floor=a.floor, com_x=a.com_x, act_delay=a.act_delay, preset=a.preset, rolling=a.rolling), a.out)
    print("saved", a.out)


def cost(r, idx=None):
    """J per env: mean over scenarios of |e| [cm] + 100 |head| [rad] (1 cm ~ 10 mrad) + 10 w_rms [rad/s] (wobble)."""
    js = [100 * v["e"] + 100 * v["h"] + 10 * v["w_rms"] for v in r.values()]
    return torch.stack(js).mean(0)


def analyze(folder):
    pid = {(d["floor"], d["com_x"]): d for d in map(torch.load, sorted(glob.glob(f"{folder}/f*.pt")))}
    if not pid:
        print("no PID results in", folder); return
    conds = sorted(pid)
    G = next(iter(pid.values()))["n_gains"]
    gains = next(iter(pid.values()))["gains"]

    def per_gain(d):                       # [G] mean cost of each gain set (over its repeats); a fall costs 1e3
        j = cost(d["res"]) + 1e3 * torch.stack([v["fell"].float() for v in d["res"].values()]).amax(0)
        return torch.zeros(G).index_add_(0, torch.arange(len(j)) % G, j) / (len(j) // G)

    J = torch.stack([per_gain(pid[c]) for c in conds])     # [C, G]
    name = lambda c: f"floor {c[0]:.1f} / CoM {c[1]*100:+.0f} cm"  # noqa: E731
    best = J.argmin(1)
    robust = J.max(0).values.argmin()                       # best worst-case single gain set
    nom = conds.index(min(conds, key=lambda c: (abs(c[0] - 0.8), abs(c[1]))))
    print(f"J = mean over 9 scenarios of |e|[cm] + 100|head|[rad] + 10 wobble[rad/s]; {G} gain sets; set 0 = IK only")
    print("gains (" + ' '.join(RANGES) + "):")
    for i, c in enumerate(conds):
        print(f"  best on {name(c):24s} set {best[i]:3d}  {' '.join(f'{x:5.2f}' for x in gains[best[i]].tolist())}")
    print(f"  robust (min worst case)          set {robust:3d}  {' '.join(f'{x:5.2f}' for x in gains[robust].tolist())}")
    print("\ncross table: rows = gains tuned on, cols = run on (J, lower is better)")
    print(f"{'':26s}" + "".join(f"{c[0]:.1f}/{c[1]*100:+.0f}".rjust(9) for c in conds))
    for i, c in enumerate(conds):
        print(f"{'tuned ' + name(c):26s}" + "".join(f"{J[j, best[i]]:9.1f}" for j in range(len(conds))))
    rows = [("IK only (set 0)", J[:, 0]), ("PID retuned per condition", J[torch.arange(len(conds)), best]),
            ("PID tuned on nominal", J[:, best[nom]]), ("PID robust single gain", J[:, robust])]
    pols = {}
    for f in sorted(glob.glob(f"{folder}/pol_*.pt")):
        d = torch.load(f)
        tag = os.path.basename(f).split("_f")[0][4:]
        pols.setdefault(tag, {})[(d["floor"], d["com_x"])] = cost(d["res"]).mean()
    for tag, m in pols.items():
        rows.append((f"policy {tag}", torch.tensor([m.get(c, float("nan")) for c in conds])))
    print(f"\nsummary (J per condition)  {'':4s}" + "".join(f"{c[0]:.1f}/{c[1]*100:+.0f}".rjust(9) for c in conds)
          + "     mean    worst")
    for lab, v in rows:
        print(f"{lab:31s}" + "".join(f"{x:9.1f}" for x in v.tolist()) + f"{v.nanmean():9.1f}{v.nan_to_num(-1).max():9.1f}")

    def scen_row(d, sel):
        return "  ".join(f"{k}:{(100 * v['e'][sel]).mean():.0f}/{v['h'][sel].mean():.3f}/{v['w_rms'][sel].mean():.2f}"
                         for k, v in d.items())
    print("\nper scenario on each condition, |e| cm / |head| rad / wobble rad/s (robust PID vs nominal-tuned PID):")
    for c in conds:
        d = pid[c]["res"]
        n = len(next(iter(d.values()))["e"])
        for lab, gi in (("robust", robust), ("nominal-tuned", best[nom])):
            print(f"  {name(c)} {lab:13s} {scen_row(d, torch.arange(n) % G == gi)}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", default="cuda")
    ap.add_argument("--dt", type=float, default=0.002)
    ap.add_argument("--n-envs", type=int, default=1024)
    ap.add_argument("--seconds", type=float, default=SECONDS, help="per scenario (square legs scale with it)")
    ap.add_argument("--n-gains", type=int, default=256)
    ap.add_argument("--floor", type=float, default=0.8, help="friction_surface multiplier (sliding and rolling)")
    ap.add_argument("--rolling", type=float, default=5e-3, help="roller rolling friction coef [m] (check_dt value)")
    ap.add_argument("--com-x", type=float, default=0.0)
    ap.add_argument("--act-delay", type=float, default=0.0, help="loop latency [ms] (20 ms steps)")
    ap.add_argument("--preset", default="gicp_v2")
    ap.add_argument("--policy", default="", help="run a student/teacher instead of the PID grid")
    ap.add_argument("--out", default="")
    ap.add_argument("--analyze", default="", help="folder with the .pt results")
    a = ap.parse_args()
    if a.analyze:
        analyze(a.analyze)
    else:
        run(a)


if __name__ == "__main__":
    main()
