#!/usr/bin/env python3
"""Record what the simulator feeds and gets from the controllers, for replay_check.py on the robot computer.

Runs the evaluation's way (odom_stress.py --policies-only, check_dt.load_policy): a student drives n robots with
gicp_v2 odometry; the Kalman baseline (classical.load) runs alongside on the same observations. Per step and robot:
the command applied, obs, the true pose/references, each controller's held odometry message and its delay, the
student's 48 features and both actions. Needs Genesis (bb8 docker, --backend cpu is enough):

  python hwlab/runtime/record_sim.py --student runs/s17/last.pt --kf runs/classical/kf.pt --out rec_s17.pt
"""
import argparse
import os
import sys

import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "sim", "genesis", "rl"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--student", required=True)
    ap.add_argument("--kf", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--n-envs", type=int, default=4)
    ap.add_argument("--steps", type=int, default=600)
    ap.add_argument("--backend", default="cpu")
    ap.add_argument("--seed", type=int, default=7)
    a = ap.parse_args()
    import classical
    from holodex_env import IK, EnvCfg, HolodexEnv
    from train_student import ODOM_PRESETS, Hist, Odom, Student

    torch.manual_seed(a.seed)
    env = HolodexEnv(a.n_envs, EnvCfg(dt=0.005, pos_err_max=1e9, cmd_full_prob=0.4, cmd_resample_s=2.0),
                     backend=a.backend, seed=a.seed)
    kw = dict(ODOM_PRESETS["gicp_v2"])
    ck = torch.load(a.student, map_location=env.dev, weights_only=False)
    st = Student(ck["arch"], ck["n_obs"], ck["n_act"], ck["hist"], ck.get("d", 128), ck.get("layers", 2),
                 ck.get("std_floor", 0.0), ck.get("residual", False), ck.get("drop", ())).to(env.dev).eval()
    st.load_state_dict(ck["model"])
    odom_kw = {**ck["odom"], **dict(kw, mix=False), "kf": a.kf}
    feat = Odom(**odom_kw)
    window = Hist(ck["hist"] - ck.get("long", 0), ck.get("long", 0), ck.get("stride", 10))
    kfc = classical.load(a.kf, env, kw)
    env.cfg.action_scale = ck["action_scale"]
    nodone = torch.zeros(env.n, dtype=torch.bool, device=env.dev)
    obs, priv = env.reset()
    rec = {k: [] for k in ("cmd_applied", "obs", "priv", "yaw", "pos", "heading_ref", "pos_ref", "yaw_est",
                           "st_held", "st_delay", "st_feats", "st_action", "kf_held", "kf_delay", "kf_action")}
    with torch.inference_mode():
        for k in range(a.steps):
            f = feat(obs, priv, nodone)
            a_st = st(window(f))
            a_kf = kfc(obs, priv)
            rec["obs"].append(obs.clone()), rec["priv"].append(priv.clone())
            rec["yaw"].append(env.yaw().clone()), rec["pos"].append(env.robot.get_pos()[:, :2].clone())
            rec["heading_ref"].append(env.heading_ref.clone()), rec["pos_ref"].append(env.pos_ref.clone())
            rec["yaw_est"].append(env.yaw_est.clone())
            rec["st_held"].append(feat.held.clone()), rec["st_feats"].append(f.clone())
            rec["st_delay"].append(torch.as_tensor(feat.delay).expand(env.n).clone())
            rec["st_action"].append(a_st.clone())
            rec["kf_held"].append(kfc.odom.held.clone())
            rec["kf_delay"].append(torch.as_tensor(kfc.odom.delay).expand(env.n).clone())
            rec["kf_action"].append(a_kf.clone())
            rec["cmd_applied"].append(env.cmd.clone())
            obs, priv, _, done, _ = env.step(a_st)
            assert not done.any(), "episode ended: lower --steps"
    out = {k: torch.stack(v, 1).cpu() for k, v in rec.items()}         # (n, T, ...)
    out.update(IK=torch.tensor(IK), action_scale=ck["action_scale"], ctrl_dt=env.cfg.ctrl_dt, student=a.student,
               kf=a.kf, odom_kw=odom_kw)
    torch.save(out, a.out)
    print(f"saved {a.out}: {a.n_envs} robots x {a.steps} steps")


if __name__ == "__main__":
    main()
