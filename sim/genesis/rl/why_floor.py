#!/usr/bin/env python3
"""Why is a learned residual better than a tuned Kalman on some floors? Error, slip estimate and command over time.

Every controller runs the same courses on the same floors. First an open-loop pass on the same robots (same seed) gives the
true slip efficiency of each robot (body speed / speed the wheels would give), then the controllers run:
  kf4, kf2, ...  as tuned        kf4+ , kf2+ ...  the same filter told that efficiency from the start (oracle prior,
  uncertainty 0.02): if it closes the gap, the gap is knowing the floor; if not, it is the control law.
Printed per floor, course and controller: mean |e| [cm] in 0-1, 1-3, 3-10 s and at the end, the signed error along the
motion at the end (negative: behind), the filter's own efficiency estimate at 0.5, 2 and 9 s against the true one, and,
for the students, the size of the network's correction along the motion [cm/s] in the same windows.

  python sim/genesis/rl/why_floor.py --floors 5e-4,2e-3 --ctl kf4:F.pt --ctl kf4+:F.pt --policy s23:runs/s23/last.pt --out x.pt
"""
import argparse
import os
import sys

import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import classical  # noqa: E402
import pid_baseline as pb  # noqa: E402

COURSES = ("forward", "strafe_l", "strafe_r", "diagonal")       # one constant command each: the slip has one value


def cell(f, name):
    """Variable `name` of the closure f (the students' Odom lives there, see check_dt.load_policy)."""
    return dict(zip(f.__code__.co_freevars, f.__closure__))[name].cell_contents


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--backend", default="cuda")
    ap.add_argument("--n-envs", type=int, default=2048)
    ap.add_argument("--floors", default="5e-4,1e-3,2e-3,4e-3,6e-3", help="roller rolling friction")
    ap.add_argument("--ctl", action="append", default=[], metavar="TAG[+]:FILE")
    ap.add_argument("--policy", action="append", default=[], metavar="TAG:CKPT")
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--seed", type=int, default=61)
    ap.add_argument("--env", nargs="*", default=[])
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    from check_dt import load_policy
    from holodex_env import PRIV, EnvCfg, HolodexEnv
    from train_student import ODOM_PRESETS
    cfg = EnvCfg(dt=0.002, roller_rolling_friction=(5e-3,) * 2, pos_err_max=1e9, friction_surface=(0.4, 1.2),
                 com_shift_x=(-0.03, 0.03), com_shift_y=(0.0, 0.0), payload_kg=(0.0, 0.0))
    env = HolodexEnv(a.n_envs, cfg.override(a.env), backend=a.backend, seed=0)
    n, dev, ar, T = env.n, env.dev, torch.arange(env.n, device=env.dev), int(a.seconds / env.cfg.ctrl_dt)
    FK, kw = torch.linalg.pinv(env.IK), ODOM_PRESETS["gicp_v2"]
    names, acts = [], []
    for c in a.ctl:
        t, f = c.split(":")
        names.append(t)
        acts.append(classical.load(f, env, kw))
    for c in a.policy:
        t, f = c.split(":")
        names.append(t)
        acts.append(load_policy(f, env, kw))
    assert env.cfg.action_scale == classical.W_ACT
    G = len(acts)
    grp = ar % G
    i0x, i0y, ips = (list(classical.PARAMS["strong"]).index(q) for q in ("s0x", "s0y", "p_s"))

    def start(ci, course):
        torch.manual_seed(1000 * a.seed + ci)
        env.reset_idx(ar)
        env.cmd_steps = 10 ** 9
        env.cmd[:] = env.fit_cmd(torch.tensor([pb.SCEN[course]], device=dev))
        return env.observe()

    res = {}
    for fl in a.floors.split(","):
        env.cfg.roller_rolling_friction = (float(fl),) * 2
        env._resample_rolling()
        for ci, course in enumerate(COURSES):
            zero = torch.zeros(n, 4, device=dev)
            obs, priv = start(ci, course)
            tw, wh = torch.zeros(n, 2, device=dev), torch.zeros(n, 2, device=dev)
            with torch.no_grad():
                for t in range(T):
                    obs, priv, *_ = env.step(zero)
                    if t >= 50:                                       # after the ramp
                        tw += priv[:, PRIV["twist"]][:, :2]
                        wh += (obs[:, 12:16] @ FK.T)[:, :2]
            d = env.cmd[:, :2] / env.cmd[:, :2].norm(dim=-1, keepdim=True)      # unit vector of the motion (body axes)
            moves = d.abs() > 0.1
            eff = torch.where(moves, tw / torch.where(moves, wh, torch.ones_like(wh)), torch.ones_like(wh)).clamp(0.2, 1.3)
            for t, f in zip(names, acts):
                if t.endswith("+"):                                     # oracle prior, only on the axes that move
                    if not hasattr(f, "k0"):
                        f.k0 = {q: f.p[q].clone() for q in ("s0x", "s0y", "p_s")}
                    f.p["s0x"] = torch.where(moves[:, 0], eff[:, 0], f.k0["s0x"])
                    f.p["s0y"] = torch.where(moves[:, 1], eff[:, 1], f.k0["s0y"])
                    f.p["p_s"] = torch.full_like(f.k0["p_s"], 0.02)
            obs, priv = start(ci, course)
            for f in acts:
                f.reset()
            E, L, S, R, V = [], [], [], [], []
            sat = torch.zeros(n, device=dev)                         # share of the 2nd half with a wheel at the robot's limit
            ct, cw = torch.zeros(n, 3, device=dev), torch.zeros(n, 3, device=dev)      # closed loop: body twist, wheel twist
            with torch.no_grad():
                for t in range(T):
                    al = [f(obs, priv) for f in acts]
                    act = torch.stack(al, 1)[ar, grp]
                    s, r = [], []
                    for f, x in zip(acts, al):
                        if isinstance(f, classical.Strong):
                            s.append(f.x[:, 2:].clone())
                            r.append(torch.zeros(n, device=dev))
                        else:
                            od, win = cell(f, "feat"), cell(f, "window")    # its Kalman; the last 4 inputs are that one's action
                            s.append(od.filt.x[:, 2:].clone())
                            r.append(((x - win.short[:, -1, -4:]) * classical.W_ACT @ FK.T)[:, :2].mul(d).sum(-1))
                    S.append((torch.stack(s, 1)[ar, grp] * d.abs()).sum(-1) / d.abs().sum(-1))
                    R.append(torch.stack(r, 1)[ar, grp])
                    obs, priv, *_ = env.step(act)
                    if t >= T // 2:
                        sat += (env.fw.abs().amax(-1) > 0.98 * env.cfg.wheel_lim).float() / (T - T // 2)
                        ct += priv[:, PRIV["twist"]][:, :3] / (T - T // 2)
                        cw += (obs[:, 12:16] @ FK.T)[:, :3] / (T - T // 2)
                    e = priv[:, PRIV["pos_err"]]
                    E.append(100 * e.norm(dim=-1))
                    L.append(100 * (e * d).sum(-1))
                    V.append((obs[:, 12:16] @ FK.T)[:, :2].mul(d).sum(-1) / env.cmd[:, :2].norm(dim=-1))
            E, L, S, R, V = (torch.stack(q).cpu() for q in (E, L, S, R, V))
            true = ((eff * d.abs()).sum(-1) / d.abs().sum(-1)).cpu()
            for i, t in enumerate(names):
                q = grp == i
                ce = (ct / cw)[q, :2].median(0).values
                oe = eff[q]
                print(f"AXES {fl:5s} {course:8s} {t:6s} open loop x {oe[:, 0].mean():.3f} sd {oe[:, 0].std():.3f} y {oe[:, 1].mean():.3f} "
                      f"sd {oe[:, 1].std():.3f} | at wheel limit {sat[q].mean():.2f} | closed x {ce[0]:.3f} y {ce[1]:.3f} | wheel twist {cw[q].mean(0).tolist()} body {ct[q].mean(0).tolist()}")
                g = grp.cpu() == i
                w = lambda q, lo, hi: q[int(lo * 50):int(hi * 50), g].mean().item()  # noqa: E731
                at = lambda q, s: q[min(int(s * 50), T - 1), g].mean().item()  # noqa: E731
                print(f"WHY {fl:5s} {course:8s} {t:6s} true {true[g].mean():.3f} | e {w(E, 0, 1):5.1f} {w(E, 1, 3):5.1f} "
                      f"{w(E, 3, a.seconds):5.1f} end {at(E, 99):5.1f} along {at(L, 99):6.1f} | "
                      f"s-true {(S[25, g] - true[g]).mean():6.3f} {(S[min(100, T - 1), g] - true[g]).mean():6.3f} "
                      f"{(S[min(450, T - 1), g] - true[g]).mean():6.3f} "
                      f"sd {(S[min(450, T - 1), g] - true[g]).std():.3f} | net {100 * w(R, 0, 1):5.1f} {100 * w(R, 1, 3):5.1f} "
                      f"{100 * w(R, 3, a.seconds):5.1f} | wheel/cmd {w(V, .5, 1):.2f} {w(V, 1, 3):.2f} {w(V, 3, a.seconds):.2f}", flush=True)
            res[fl, course] = dict(E=E, L=L, S=S, R=R, V=V, true=true, grp=grp.cpu(), names=names)
        torch.save(res, a.out)
    print("WHYDONE", flush=True)


if __name__ == "__main__":
    main()
