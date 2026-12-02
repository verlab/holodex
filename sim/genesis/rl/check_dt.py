#!/usr/bin/env python3
"""Physics fidelity vs step size: does dt=5 ms keep the failure modes we train against?

Runs the IK-only robot (zero residual), or a trained teacher with --policy, on a few fixed commands across n
randomized envs and prints, per scenario, the mean achieved velocity and the heading error after 3 s plus its regression slope on the CoM offset.
Run once per dt and compare (one process per dt: gs.init is global).

  python sim/genesis/rl/check_dt.py --backend amdgpu --dt 0.002
  python sim/genesis/rl/check_dt.py --backend amdgpu --dt 0.002 --policy runs/teacher/last.pt   # teacher vs IK
"""
import argparse
import os
import sys

import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from holodex_env import PRIV, EnvCfg, HolodexEnv  # noqa: E402

SCENARIOS = dict(forward=(0.3, 0.0, 0.0), strafe=(0.0, 0.3, 0.0), diagonal=(0.25, 0.25, 0.0), spin=(0.0, 0.0, 1.0),
                 stand=(0.0, 0.0, 0.0))


def slope(y, x):
    x = x - x.mean()
    return ((x * (y - y.mean())).sum() / (x * x).sum()).item()


def load_policy(path, env):
    """act(obs, priv) -> action for a teacher or student checkpoint ('' = IK only); act.reset() clears a student's window."""
    if not path:
        zero = torch.zeros(env.n, 4, device=env.dev)
        act = lambda obs, priv: zero  # noqa: E731
    elif "arch" in (ck := torch.load(path, map_location=env.dev)):    # distilled student: sees only the obs window
        from train_student import Student, push
        st = Student(ck["arch"], ck["n_obs"], ck["n_act"], ck["hist"]).to(env.dev).eval()
        st.load_state_dict(ck["model"])
        nodone = torch.zeros(env.n, dtype=torch.bool, device=env.dev)
        hist = None

        def act(obs, priv):
            nonlocal hist
            hist = obs[:, None].repeat(1, ck["hist"], 1) if act.fresh else push(hist, obs, nodone)
            act.fresh = False
            return st(hist)
    else:
        from train_teacher import ActorCritic
        ac = ActorCritic(ck["n_in"], ck["n_act"]).to(env.dev)
        ac.load_state_dict(ck["model"])
        n_priv = ck["n_in"] - env.num_obs                    # v2 teachers predate pos_err (appended last)
        act = lambda obs, priv: ac.dist(torch.cat([obs, priv[:, :n_priv]], -1)).mean  # noqa: E731

    def reset():
        act.fresh = True
    act.reset = reset
    reset()
    return act


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", default="cpu")
    ap.add_argument("--dt", type=float, default=0.002)
    ap.add_argument("--n-envs", type=int, default=1024)
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--policy", default="", help="teacher checkpoint (deterministic mean action)")
    a = ap.parse_args()
    # rolling friction fixed (randomized globally during training) so runs stay comparable
    env = HolodexEnv(a.n_envs, EnvCfg(dt=a.dt, roller_rolling_friction=(5e-3, 5e-3), pos_err_max=1e9), backend=a.backend, seed=0)
    act = load_policy(a.policy, env)
    steps = int(a.seconds / env.cfg.ctrl_dt)
    print(f"dt={a.dt} n={env.n} {a.seconds:.0f}s per scenario ({a.policy or 'IK only'})")
    print(f"{'scenario':9s} {'vx':>6s} {'vy':>6s} {'wz':>6s} | {'|head| mean':>11s} {'max':>6s} "
          f"{'d head/d com_x':>15s} {'d head/d com_y':>15s} {'|v err|':>8s} {'|pos err|':>9s}  fell")
    for name, cmd in SCENARIOS.items():
        torch.manual_seed(1)                       # same randomization draw for every dt
        env.reset_idx(torch.arange(env.n, device=env.dev))
        env.cmd_steps = 10 ** 9
        env.cmd[:] = torch.tensor(cmd, device=env.dev)
        tw, fell = [], 0
        act.reset()                                        # fresh student window per scenario
        obs, priv = env.observe()
        for k in range(steps):
            with torch.no_grad():
                obs, priv, _, done, info = env.step(act(obs, priv))
            fell += int(info["fell"].sum())
            if k >= steps - 50:
                tw.append(priv[:, PRIV["twist"]])
        tw = torch.stack(tw).mean(0)                       # per-env twist over the last 1 s
        v_err = (tw[:, :2] - torch.tensor(cmd[:2], device=env.dev)).norm(dim=-1).mean()   # stand: drift speed
        tw = tw.mean(0)
        h = priv[:, PRIV["heading_err"]][:, 0]
        com = priv[:, PRIV["com_offset"]]
        pe = priv[:, PRIV["pos_err"]].norm(dim=-1).mean()   # [m] after 3 s vs where the command leads
        print(f"{name:9s} {tw[0]:6.3f} {tw[1]:6.3f} {tw[2]:6.3f} | {h.abs().mean():11.3f} {h.abs().max():6.3f} "
              f"{slope(h, com[:, 0]):15.2f} {slope(h, com[:, 1]):15.2f} {v_err:8.3f} {pe:9.3f}  {fell}")


if __name__ == "__main__":
    main()
