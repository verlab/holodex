#!/usr/bin/env python3
"""Why do some residual policies end ~20 cm off when the odometry is absent for the whole run, and the Kalman filters ~2 cm?
Records the true position error in the start frame, the estimate of the filter each controller carries, and the correction of the
network as a body twist, on closed and open courses. Interventions on the correction (TAG@MODE): rot = only its yaw part,
trans = only its translation, off = none (the filter alone, through the same code).

  python blind_diag.py --ctl kf2:F.pt --student s25:runs/s25/last.pt --student s25@rot:runs/s25/last.pt --out r.pt
"""
import argparse
import os
import sys

import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
V = 0.25
F, B, L, R, Z = (V, 0., 0.), (-V, 0., 0.), (0., V, 0.), (0., -V, 0.), (0., 0., 0.)
COURSES = dict(square=[(4, F), (4, L), (4, B), (4, R)], square_mirror=[(4, F), (4, R), (4, B), (4, L)], square_back=[(4, B), (4, L), (4, F), (4, R)],
               corner=[(8, F), (8, L)], left_right=[(8, L), (8, R)], left=[(16, L)], right=[(16, R)], fwd=[(16, F)], back=[(16, B)], stand=[(16, Z)])
LEVELS = dict(blind=(5e-4, 0.0), blind_mid=(2e-3, 0.0), late=(5e-4, 4.0))       # floor (rolling friction [m]), seconds of good odometry first


def cell(f, name):
    return f.__closure__[f.__code__.co_freevars.index(name)]


def main(a):
    import classical
    from check_dt import load_policy
    from holodex_env import PRIV, EnvCfg, HolodexEnv
    from train_student import ODOM_PRESETS
    env = HolodexEnv(a.n_envs, EnvCfg(dt=0.002, pos_err_max=1e9, friction_surface=(0.4, 1.2), com_shift_x=(-0.03, 0.03), com_shift_y=(0.0, 0.0),
                                      payload_kg=(0.0, 0.0)).override(a.env), backend=a.backend, seed=0)
    n, dev, ar = env.n, env.dev, torch.arange(env.n, device=env.dev)
    ctl = [x.split(":") for x in a.ctl]
    stu = [x.split(":") for x in a.student]
    tags = [t for t, _ in ctl + stu]
    G, S, dt = len(tags), len(COURSES), env.cfg.ctrl_dt
    m = n // (G * S)
    assert m >= 8, m
    who, course = ar % G, (ar // G) % S
    cmds = torch.stack([torch.cat([torch.tensor([c], device=dev).expand(round(s / dt), 3) for s, c in legs]) for legs in COURSES.values()], 1)
    FK = torch.linalg.pinv(env.IK)
    good, blind = ODOM_PRESETS["gicp_v2"], {**ODOM_PRESETS["gicp_v2"], "lost_p": 1e3, "lost_s": (100.0, 200.0)}
    out = {}
    for lev in a.levels.split(","):
        fl, t0 = LEVELS[lev]
        kw = {**good, "sched": [(t0, blind)]} if t0 else blind
        env.cfg.roller_rolling_friction = (fl, fl)
        env._resample_rolling()
        acts, nets = [], []
        for _, p in ctl:
            acts.append(classical.load(p, env, kw)); nets.append(None)
        for t, p in stu:
            f, mode = load_policy(p, env, kw), t.partition("@")[2]
            st, y = cell(f, "st").cell_contents, {}
            assert st.residual

            def forward(h, st=st, y=y, mode=mode, plain=st.forward):
                kf = h[:, -1, st.n_obs - 4:st.n_obs]
                r = plain(h) - kf
                c = r @ FK.T
                r = {"": r, "rot": c[:, 2:] * env.IK[:, 2], "trans": c[:, :2] @ env.IK[:, :2].T, "off": 0 * r}[mode]
                y["r"] = r
                return kf + r
            st.forward = forward
            acts.append(f); nets.append(y)
        torch.manual_seed(1000 * a.seed)
        env.reset_idx(ar)
        env.cmd_steps = 10 ** 9
        env.cmd[:] = cmds[0, course]
        for f in acts:
            f.reset()
        obs, priv = env.observe()
        E, H, X, Y = [], [], [], []
        for t in range(len(cmds)):
            env.cmd[:] = cmds[t, course]
            obs[:, :3] = env.cmd
            with torch.no_grad():
                u = torch.stack([f(obs, priv) for f in acts], 1)[ar, who]
                filt = [f if y is None else cell(f, "feat").cell_contents.filt for f, y in zip(acts, nets)]
                xh = torch.stack([k.x[:, :2] for k in filt], 1)[ar, who]
                eh = torch.stack([k.eh for k in filt], 1)[ar, who]
                r = torch.stack([torch.zeros(n, 4, device=dev) if y is None else y["r"] for y in nets], 1)[ar, who]
                h = priv[:, PRIV["heading_err"]][:, 0].clone()
                e = priv[:, PRIV["pos_err"]].clone()
                if t % 5 == 0:
                    rot = lambda q, v: torch.stack([q.cos() * v[:, 0] - q.sin() * v[:, 1], q.sin() * v[:, 0] + q.cos() * v[:, 1]], -1)  # noqa: E731
                    E.append(rot(h, e).cpu()); X.append(rot(eh, xh).cpu()); H.append(torch.stack([h, eh], -1).cpu())
                    Y.append((env.cfg.action_scale * r @ FK.T).cpu())
                obs, priv, _, _, _ = env.step(u)
        h = priv[:, PRIV["heading_err"]][:, 0]
        E.append(rot(h, priv[:, PRIV["pos_err"]]).cpu())
        E, X, H, Y = (torch.stack(q) for q in (E, X, H, Y))
        for i, c in enumerate(COURSES):
            for j, g in enumerate(tags):
                s = ((course == i) & (who == j) & (ar < G * S * m)).cpu()
                q = out[lev, c, g] = dict(err=100 * E[:, s], est=100 * X[:, s], head=57.2958 * H[:, s], res=Y[:, s])
                f = q["err"][-1]
                print(f"BLIND {lev:9s} {c:13s} {g:10s} end {f.norm(dim=-1).mean():5.1f} cm (x {f[:, 0].mean():+6.1f} y {f[:, 1].mean():+6.1f}) filter thinks "
                      f"x {q['est'][-1, :, 0].mean():+6.1f} y {q['est'][-1, :, 1].mean():+6.1f} | path {q['err'][:-1].norm(dim=-1).mean():5.1f} | heading "
                      f"{q['head'][-1, :, 0].mean():+5.1f} sd {q['head'][-1, :, 0].std():4.1f} deg | mean correction cm/s,cm/s,deg/s "
                      + " ".join(f"{v:+5.2f}" for v in (q["res"].mean((0, 1)) * torch.tensor([100, 100, 57.2958])).tolist()), flush=True)
        torch.save(out, a.out)
    print("BLINDDONE", flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ctl", action="append", default=[], metavar="TAG:FILE")
    ap.add_argument("--student", action="append", default=[], metavar="TAG[@MODE]:CKPT")
    ap.add_argument("--levels", default="blind,blind_mid,late")
    ap.add_argument("--n-envs", type=int, default=4560)
    ap.add_argument("--seed", type=int, default=101)
    ap.add_argument("--backend", default="cuda")
    ap.add_argument("--env", nargs="*", default=[])
    ap.add_argument("--out", required=True)
    main(ap.parse_args())
