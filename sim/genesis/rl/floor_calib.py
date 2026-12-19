#!/usr/bin/env python3
"""Which floor makes the simulator slip like the robot? Open loop, steady state, every robot of the batch with its own
roller parameters (rolling friction, bearing damping and frictionloss, sliding friction), centred battery, no payload.

Efficiency = true displacement / wheel odometry, the same quantity as on the robot (OptiTrack / sent wheel speeds):
  2026-12-18 at 0.25 m/s: forward 1.00, strafe 0.977 +- 0.005; 2026-12-15 at 0.35 m/s, other spots: strafe 0.88-0.93.
Printed twice: against the commanded wheel speed (a stepper follows it exactly; this is what the robot's number means)
and against the simulated wheel speed (leaves out the lag of the simulated motor under load).

  python sim/genesis/rl/floor_calib.py
"""
import argparse
import itertools
import os
import sys

import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from holodex_env import FLOOR_ROLLING, R, EnvCfg, HolodexEnv  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--backend", default="cuda")
ap.add_argument("--dt", type=float, default=0.002)
ap.add_argument("--kv", type=float, default=0.0, help="velocity gain of the simulated motors (0 = the env's)")
ap.add_argument("--sol", default="", help="contact: timeconst,dampratio,dmin,dmax,width,mid,power (empty = Genesis')")
ap.add_argument("--rolling", default="0,1e-4,2e-4,5e-4,1e-3,2e-3,5e-3")
ap.add_argument("--damping", default="0,2e-5,2e-4")
ap.add_argument("--floss", default="0,1e-4")
ap.add_argument("--friction", default="0.4,0.8,1.2")
a = ap.parse_args()
num = lambda s: [float(x) for x in s.split(",")]  # noqa: E731
grid = torch.tensor(list(itertools.product(num(a.rolling), num(a.damping), num(a.floss), num(a.friction))))
env = HolodexEnv(len(grid), EnvCfg(dt=a.dt, episode_s=1e5, pos_err_max=1e9, rolling_per_env=True,
                                   roller_rolling_friction=(1e-4, 5e-3), friction_surface=(1.0, 1.0),
                                   friction_wheel=(1.0, 1.0), com_shift_x=(0.0, 0.0), com_shift_y=(0.0, 0.0),
                                   payload_kg=(0.0, 0.0), motor_torque=(3.0, 3.0)), backend=a.backend, seed=0)
env.cmd_steps = 10 ** 9
grid = grid.to(env.dev)
ar, rb = torch.arange(env.n, device=env.dev), env.robot
if a.kv:
    rb.set_dofs_kv(torch.full((4,), a.kv), env.wheel_dofs)
geoms = [env.floor.geoms[0].idx, *env.roller_geoms]
if a.sol:
    env.solver.set_sol_params(num(a.sol), geoms_idx=geoms)
print("FLOOR contact", [round(x, 4) for x in env.solver.get_sol_params(geoms_idx=geoms[:1]).flatten()[:7].tolist()])
CMDS = dict(fwd25=(0.25, 0, 0), strafe25=(0, 0.25, 0), strafe35=(0, 0.35, 0), strafe10=(0, 0.1, 0), spin=(0, 0, 0.5))
out = {}
for name, cmd in CMDS.items():
    env.reset_idx(ar)
    links = [x for w in env.roller_links for x in w]
    rb.set_friction_ratio(grid[:, 3:4].repeat(1, 56), links, envs_idx=ar)
    env.solver.set_geoms_friction_ratio(grid[:, :1] * grid[:, 3:4] / FLOOR_ROLLING, [env.floor.geoms[0].idx], envs_idx=ar)
    rb.set_dofs_damping(grid[:, 1:2].repeat(1, 56), env.roller_dofs, envs_idx=ar)
    rb.set_dofs_frictionloss(grid[:, 2:3].repeat(1, 56), env.roller_dofs, envs_idx=ar)
    env.cmd[:] = torch.tensor(cmd, dtype=torch.float32, device=env.dev)
    zero, odo, true, y0 = torch.zeros(env.n, 4, device=env.dev), 0.0, 0.0, None
    for k in range(200):
        env.step(zero)
        if k < 50:                                              # ramp
            continue
        v, yaw = rb.get_vel(), env.yaw()
        c, s = torch.cos(yaw), torch.sin(yaw)
        true = true + torch.stack([c * v[:, 0] + s * v[:, 1], -s * v[:, 0] + c * v[:, 1], rb.get_ang()[:, 2]], -1) / 150
        w = rb.get_dofs_velocity(env.wheel_dofs)
        odo = odo + w @ torch.linalg.pinv(env.IK).T / 150
    i = max(range(3), key=lambda j: abs(cmd[j]))
    out[name] = (true[:, i] / cmd[i], true[:, i] / odo[:, i], true[:, 2])
print("FLOOR rolling damping floss friction | " + " ".join(f"{n}:cmd/wheel" for n in CMDS) + " | yaw rate strafe25 [deg/s]")
for j, p in enumerate(grid.tolist()):
    print("FLOOR %.0e %.0e %.0e %.1f | " % tuple(p) + " ".join(f"{q[0][j]:.3f}/{q[1][j]:.3f}" for q in out.values())
          + f" | {57.2958 * out['strafe25'][2][j]:+.2f}", flush=True)
print("FLOORDONE")
