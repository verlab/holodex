#!/usr/bin/env python3
"""Floor calibration: before a run the robot strafes left, right and drives forward, and its own Kalman filter (wide prior,
nominal odometry, no ground truth) estimates the slip efficiency (x, y) from which the run starts.
Used by odom_stress.py (+cal) and classical.py (--cal). Run as a script it compares variants of the maneuver against the
true efficiency (body speed / speed the wheels would give, on the same legs; for scoring only):

  python sim/genesis/rl/floor_cal.py --ctl runs/classical/kf4.pt --floors 5e-4,2e-3 --seeds 71,72 --out x.pt

Spec "sec,settle,qs,both": seconds per leg; seconds after which the position error is forgotten (what was lost while
starting is not slip); process noise of the slip during the calibration (-1: as tuned); 1 = sy is the mean of both strafes."""
import argparse
import os
import sys

import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
LEGS = ((0.0, 0.25, 0.0), (0.0, -0.25, 0.0), (0.25, 0.0, 0.0))
SD, SD_AFTER = 0.25, 0.04                                 # slip std: during the calibration; at the start of the run (at most)
OLD = "3,0,-1,0"                                            # queue kfbest, 2026-12-23
VARIANTS = dict(old=OLD, settle="3,1,-1,0", hold="3,1,0.003,0", both="3,1,0.003,1", long="6,1,0.003,1")


def calibrate(env, f, odom_kw, seed, spec=OLD):
    """-> estimated (x, y) efficiency [n, 2], true one [n, 2]. The robots are those that seed draws, and they start as in
    the run that follows with the same seed; the sensor noise is another one. f (classical.Strong) is left as it was."""
    from holodex_env import PRIV
    sec, settle, qs, both = (float(v) for v in spec.split(","))
    dt, ar = env.cfg.ctrl_dt, torch.arange(env.n, device=env.dev)
    torch.manual_seed(seed)
    env.reset_idx(ar)
    torch.manual_seed(10 ** 8 + seed)
    env.cmd_steps = 10 ** 9
    keep, kw0 = dict(f.p), f.odom_kw
    f.p["p_s"], f.odom_kw = torch.full_like(f.p["p_s"], SD), odom_kw
    if qs >= 0:
        f.p["q_s"] = torch.full_like(f.p["q_s"], qs)
    f.reset()
    P0 = torch.diag(torch.tensor([0.05 ** 2, 0.05 ** 2, 0.2 * SD ** 2, SD ** 2], device=env.dev))
    est, true = [], []
    with torch.no_grad():
        obs, priv = env.observe()
        for cmd in LEGS:
            env.cmd[:] = env.fit_cmd(torch.tensor([cmd], device=env.dev))
            obs[:, :3] = env.cmd
            xs, tw, wh = [], 0.0, 0.0
            for t in range(int(sec / dt)):
                if settle > 0 and t == int(settle / dt):
                    f.P = P0.expand(env.n, 4, 4).clone()
                obs, priv, *_ = env.step(f(obs, priv))
                xs.append(f.x[:, 2:].clone())
                if t * dt >= 1.0:                           # after the ramp
                    tw, wh = tw + priv[:, PRIV["twist"]][:, :2], wh + (obs[:, 12:16] @ f.FK.T)[:, :2]
            est.append(torch.stack(xs[-int(1.0 / dt):]).mean(0))
            true.append(tw / wh)
    f.p, f.odom_kw = keep, kw0
    y = (est[0][:, 1] + est[1][:, 1]) / 2 if both else est[1][:, 1]
    return torch.stack([est[2][:, 0], y], -1), torch.stack([true[2][:, 0], (true[0][:, 1] + true[1][:, 1]) / 2], -1)


def main():
    import classical
    from holodex_env import EnvCfg, HolodexEnv
    from train_student import ODOM_PRESETS
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--backend", default="cuda")
    ap.add_argument("--n-envs", type=int, default=2048)
    ap.add_argument("--ctl", required=True)
    ap.add_argument("--floors", default="5e-4,1e-3,2e-3,2.5e-3")
    ap.add_argument("--seeds", default="71,72")
    ap.add_argument("--env", nargs="*", default=[])
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    cfg = EnvCfg(dt=0.002, roller_rolling_friction=(5e-3,) * 2, pos_err_max=1e9, friction_surface=(0.4, 1.2),
                 com_shift_x=(-0.03, 0.03), com_shift_y=(0.0, 0.0), payload_kg=(0.0, 0.0))
    env = HolodexEnv(a.n_envs, cfg.override(a.env), backend=a.backend, seed=0)
    kw = ODOM_PRESETS["gicp_v2"]
    f, res, score = classical.load(a.ctl, env, kw), {}, {}
    for fl in a.floors.split(","):
        env.cfg.roller_rolling_friction = (float(fl),) * 2
        env._resample_rolling()
        for v, spec in VARIANTS.items():
            for s in a.seeds.split(","):
                est, true = calibrate(env, f, kw, 1000 * int(s), spec)
                e = est - true
                rms = e.square().mean(0).sqrt()
                res[fl, v, s] = est.cpu(), true.cpu()
                score.setdefault(v, []).append(rms.max().item())
                print(f"VAR {fl:6s} {v:6s} {s} true x {true[:, 0].mean():.3f} y {true[:, 1].mean():.3f} (sd {true[:, 0].std():.3f} "
                      f"{true[:, 1].std():.3f}) | bias x {e[:, 0].mean():+.3f} y {e[:, 1].mean():+.3f} | sd x {e[:, 0].std():.3f} "
                      f"y {e[:, 1].std():.3f} | rms x {rms[0]:.3f} y {rms[1]:.3f}", flush=True)
        torch.save(res, a.out)
    for v, r in score.items():
        print(f"WORST {v:6s} {max(r):.4f} spec {VARIANTS[v]}")
    lim = min(max(r) for r in score.values()) + 0.003      # rule fixed beforehand: the first (shortest) within 0.003 of the best
    v = next(v for v, r in score.items() if max(r) <= lim)
    print(f"BEST {v} {VARIANTS[v]}\nFLOORCALDONE", flush=True)


if __name__ == "__main__":
    main()
