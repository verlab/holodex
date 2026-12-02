#!/usr/bin/env python3
"""Self-check of HolodexEnv: shapes, randomization really applied, physics sanity, reset path.

  python sim/genesis/rl/test_env.py                 # CPU, 16 envs
  python sim/genesis/rl/test_env.py --backend amdgpu --n-envs 256
"""
import argparse
import os
import sys
import time

import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from holodex_env import PRIV, EnvCfg, HolodexEnv  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", default="cpu")
    ap.add_argument("--n-envs", type=int, default=16)
    ap.add_argument("--dt", type=float, default=0.002)
    a = ap.parse_args()
    env = HolodexEnv(a.n_envs, EnvCfg(dt=a.dt), backend=a.backend)
    n = env.n
    obs, priv = env.reset()
    assert obs.shape == (n, env.num_obs) and priv.shape == (n, env.num_privileged), (obs.shape, priv.shape)

    # randomization reached the solver (per env, not shared)
    mass = env.solver.get_links_mass([env.base.idx])[:, 0]
    assert torch.allclose(mass, env.base_mass0 + env.payload_m[:, 0], atol=1e-4), "payload mass not applied"
    assert env.payload_m.std() > 0 and env.friction.std() > 0, "randomization identical across envs"
    fr = env.solver.get_geoms_friction_ratio()
    assert fr.std() > 0, "roller friction ratio not applied"

    # at rest: ~+9.81 on the accelerometer z, no motion
    zero = torch.zeros(n, 4, device=env.dev)
    env.cmd[:] = 0.0
    for _ in range(25):
        obs, priv, *_ = env.step(zero)
    acc_z = obs[:, 8].mean().item()
    assert abs(acc_z - 9.81) < 0.5, f"accel z at rest = {acc_z:.2f}"
    assert priv[:, PRIV["twist"]].abs().max() < 0.05, "robot moves with zero command"

    # forward command, zero residual (= firmware IK only): it should move forward, slower on low friction
    env.cmd_steps = 10 ** 9                       # no command resampling during the check
    env.cmd[:] = torch.tensor([0.3, 0.0, 0.0], device=env.dev)
    vx = []
    t0 = time.time()
    for k in range(100):                          # 2 s
        obs, priv, rew, done, info = env.step(zero)
        assert torch.isfinite(obs).all() and torch.isfinite(rew).all()
        if k >= 50:
            vx.append(priv[:, PRIV["twist"]][:, 0])
    el = time.time() - t0
    vx = torch.stack(vx).mean(0)
    print(f"vx tracking (cmd 0.30): mean {vx.mean():.3f}  min {vx.min():.3f}  max {vx.max():.3f} m/s")
    corr = torch.corrcoef(torch.stack([vx, env.friction.min(1).values]))[0, 1].item()
    print(f"corr(vx, min wheel friction) = {corr:+.2f}   reward/step mean {rew.mean():.4f}")
    assert vx.mean() > 0.15, "robot does not follow a forward command"
    pe = priv[:, PRIV["pos_err"]]                 # IK lags the command (ramp + slip): behind, not sideways
    print(f"pos_err after 2 s forward: x {pe[:, 0].mean():+.3f}  |y| {pe[:, 1].abs().mean():.3f} m")
    assert (pe[:, 0] < 0).all() and pe[:, 0].mean() > -0.25 and pe[:, 1].abs().mean() < 0.02, "pos_err wrong"

    # stepper torque limit is per env/wheel and falls with speed
    lo, hi = env.robot.get_dofs_force_range(env.wheel_dofs)
    assert (hi > 0).all() and hi.std() > 0 and (hi <= env.torque0 + 1e-5).all(), "motor torque limit not applied"

    # strafe with zero residual: heading error must follow the CoM x offset (the real robot's failure mode)
    env.reset_idx(torch.arange(n, device=env.dev))
    env.cmd_steps = 10 ** 9
    env.cmd[:] = torch.tensor([0.0, 0.3, 0.0], device=env.dev)
    b0 = env.gyro_b.clone()
    for _ in range(100):                          # 2 s, 0.6 m
        obs, priv, *_ = env.step(zero)
    h = priv[:, PRIV["heading_err"]][:, 0]
    cx = priv[:, PRIV["com_offset"]][:, 0]
    corr_h = torch.corrcoef(torch.stack([h, cx]))[0, 1].item()
    print(f"strafe 0.6 m: |heading err| max {h.abs().max():.3f} rad, corr(heading err, CoM x) = {corr_h:+.2f}")
    assert abs(corr_h) > 0.5, "strafe yaw does not follow the CoM offset"
    yaw_gap = (obs[:, -1] - h).abs().max().item()               # BNO086 yaw obs vs true heading error
    print(f"BNO086 yaw obs vs true heading err after 2 s: max gap {yaw_gap:.4f} rad")
    assert yaw_gap < 0.02, "yaw observation does not track the heading"
    assert (env.gyro_b - b0).abs().max() > 0, "gyro bias does not drift"

    # reset path: force the timeout on half of the envs
    env.step_count[: n // 2] = env.max_steps - 1
    _, _, _, done, info = env.step(zero)
    assert done[: n // 2].all() and not done[n // 2:].any() and info["time_out"][: n // 2].all()
    assert (env.step_count[: n // 2] == 0).all()
    print(f"OK  ({n} envs, {100 * n / el:.0f} env-steps/s during the forward check)")


if __name__ == "__main__":
    main()
