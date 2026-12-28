#!/usr/bin/env python3
"""Physics fidelity vs step size: does dt=5 ms keep the failure modes we train against?

Runs the IK-only robot (zero residual), or a teacher/student with --policy, on fixed commands across n randomized
envs and prints, per scenario, the mean achieved velocity and heading error at the end (plus its regression slope on
the CoM offset), and the position error vs where the command leads: signed mean (x forward, y left, body frame) shows a
shared bias such as creeping backwards; |e| is the spread. square = closing error of a 4-leg square.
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

# name -> constant command for --seconds, or a list of (seconds, command) legs
SCENARIOS = dict(forward=(0.3, 0.0, 0.0), strafe_l=(0.0, 0.3, 0.0), strafe_r=(0.0, -0.3, 0.0),
                 diagonal=(0.25, 0.25, 0.0), spin=(0.0, 0.0, 1.0), fwd_turn_l=(0.3, 0.0, 1.0),
                 fwd_turn_r=(0.3, 0.0, -1.0), stand=(0.0, 0.0, 0.0),
                 # 0.6 m legs left, forward, right, back: should end where it started (pos err = closing error)
                 square=[(2.0, (0.0, 0.3, 0.0)), (2.0, (0.3, 0.0, 0.0)), (2.0, (0.0, -0.3, 0.0)), (2.0, (-0.3, 0.0, 0.0))])


def slope(y, x):
    x = x - x.mean()
    return ((x * (y - y.mean())).sum() / (x * x).sum()).item()


def load_policy(path, env, odom=None):
    """act(obs, priv) -> action for a teacher or student checkpoint ('' = IK only); act.reset() clears a student's window."""
    if not path:
        zero = torch.zeros(env.n, 4, device=env.dev)
        act = lambda obs, priv: zero  # noqa: E731
    elif "arch" in (ck := torch.load(path, map_location=env.dev)):    # distilled student: sees only the obs window
        env.cfg.action_scale = ck.get("action_scale", 5.0)
        from train_student import DepthFeat, Hist, Odom, Student
        motion = None
        if ck.get("motion"):
            from train_motion import MotionNet, load_motion
            m = ck["motion"]
            if "res" in m:
                motion = MotionNet(tuple(m["res"]), m.get("s2d", 0), m.get("prior", False)).to(env.dev).eval()
            else:
                motion, _ = load_motion(m["ckpt"], env.dev)
            motion.load_state_dict(m["model"])
            motion.eval()
        st = Student(ck["arch"], ck["n_obs"], ck["n_act"], ck["hist"], ck.get("d", 128), ck.get("layers", 2),
                     ck.get("std_floor", 0.0), ck.get("residual", False),
                     ck.get("drop", ())).to(env.dev).eval()
        st.load_state_dict(ck["model"])
        nodone = torch.zeros(env.n, dtype=torch.bool, device=env.dev)
        window = None

        def act(obs, priv):
            nonlocal window, feat
            if act.fresh:
                if motion is not None:
                    feat = DepthFeat(env, motion)
                elif ck.get("odom"):
                    feat = Odom(**{**ck["odom"], **(dict(odom, mix=False) if odom else {})})
                else:
                    feat = lambda o, p, d: o  # noqa: E731
                window = Hist(ck["hist"] - ck.get("long", 0), ck.get("long", 0), ck.get("stride", 10))
            act.fresh = False
            return st(window(feat(obs, priv, nodone)))
        feat = None
    else:
        from train_teacher import ActorCritic, TrueState
        env.cfg.action_scale = ck.get("action_scale", 5.0)     # v4 widened it; older teachers used 5
        ac = ActorCritic(ck["n_in"], ck["n_act"], TrueState(env.IK) if ck.get("base") else None).to(env.dev)
        ac.load_state_dict(ck["model"])
        n_priv = ck["n_in"] - env.num_obs                    # v2 teachers predate pos_err (appended last)
        pad = lambda p: torch.nn.functional.pad(p, (0, max(0, n_priv - p.shape[1])))  # delay teacher, no-delay env  # noqa: E731
        act = lambda obs, priv: ac.dist(torch.cat([obs, pad(priv)[:, :n_priv]], -1)).mean  # noqa: E731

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
    ap.add_argument("--com-x", type=float, default=None, help="fix the CoM x offset [m] (teleop uses 0.03)")
    ap.add_argument("--policy", default="", help="teacher checkpoint (deterministic mean action)")
    ap.add_argument("--act-delay", type=float, default=0.0, help="loop latency [ms] (20 ms steps)")
    ap.add_argument("--odom", action="append", default=[], metavar="K=V",
                    help="override the student's odometry model, e.g. preset=gicp or lost_p=0.2 drift=0.02")
    a = ap.parse_args()
    # rolling friction fixed (randomized globally during training) so runs stay comparable
    ecfg = EnvCfg(dt=a.dt, roller_rolling_friction=(5e-3, 5e-3), pos_err_max=1e9, act_delay=(round(a.act_delay / 20),) * 2,
                  **({} if a.com_x is None else dict(com_shift_x=(a.com_x,) * 2, com_shift_y=(0.0, 0.0))))
    ck_meta = torch.load(a.policy, map_location="cpu") if a.policy else None
    if ck_meta and ck_meta.get("motion"):
        from depth_env import DepthCfg, DepthEnv
        dc = dict(ck_meta["motion"]["dcfg"])
        dc["renderer"] = "batch" if a.backend == "cuda" else "raster"
        env = DepthEnv(a.n_envs, ecfg, DepthCfg(**dc), backend=a.backend, seed=0)
    else:
        env = HolodexEnv(a.n_envs, ecfg, backend=a.backend, seed=0)
    odom_ovr = {}
    if a.odom:
        from train_student import ODOM_PRESETS
        for kv in a.odom:
            k, v = kv.split("=", 1)
            if k == "preset":
                odom_ovr.update(ODOM_PRESETS[v])
            else:
                odom_ovr[k] = float(v)
    act = load_policy(a.policy, env, odom_ovr)
    print(f"dt={a.dt} n={env.n} {a.seconds:.0f}s per scenario ({a.policy or 'IK only'})"
          + ("" if a.com_x is None else f", CoM x fixed at {a.com_x:+.3f} m") + (f", odom {a.odom}" if a.odom else ""))
    print(f"{'scenario':10s} {'vx':>6s} {'vy':>6s} {'wz':>6s} | {'|head| mean':>11s} {'max':>6s} "
          f"{'d head/d com_x':>15s} {'d head/d com_y':>15s} {'|v err|':>8s} | pos err {'x':>6s} {'y':>6s} {'|e|':>6s}  fell")
    for name, legs in SCENARIOS.items():
        legs = legs if isinstance(legs, list) else [(a.seconds, legs)]
        torch.manual_seed(1)                       # same randomization draw for every dt
        env.reset_idx(torch.arange(env.n, device=env.dev))
        env.cmd_steps = 10 ** 9
        tw, fell = [], 0
        act.reset()                                        # fresh student window per scenario
        obs, priv = env.observe()
        for sec, cmd in legs:
            env.cmd[:] = torch.tensor(cmd, device=env.dev)
            steps = int(sec / env.cfg.ctrl_dt)
            tw = []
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
        pe = priv[:, PRIV["pos_err"]]                        # [m] body frame, at the end vs where the command leads
        print(f"{name:10s} {tw[0]:6.3f} {tw[1]:6.3f} {tw[2]:6.3f} | {h.abs().mean():11.3f} {h.abs().max():6.3f} "
              f"{slope(h, com[:, 0]):15.2f} {slope(h, com[:, 1]):15.2f} {v_err:8.3f} |        {pe[:, 0].mean():+6.3f} {pe[:, 1].mean():+6.3f} {pe.norm(dim=-1).mean():6.3f}  {fell}")


if __name__ == "__main__":
    main()
