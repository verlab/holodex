#!/usr/bin/env python3
"""Does the simulator behave like the robot? The floor course of 2026-12-18 (1 m squares at 0.25 m/s, OptiTrack in the
GICP role) in the simulator, with the robot's real chain between controller and wheels, scored by the same function as
the logs of the real runs (--real).

What the plain environment leaves out and this adds (all per robot, so every condition shares one batch):
  IMU age    fw 2.3.4 sent 24 samples at a time: a packet every 112 ms, held in between ("batch"); fw 2.3.5 sends each one
             at once, ~10 ms old ("fresh"). Gyro, acceleration, gravity and the BNO yaw all age.
  act delay  d control steps between the command being sent and the wheels following it
  limits     run.py's --wheel-max (the 4 wheels scaled together) and then the firmware ramp, ACC 30000 = 29.5 rad/s^2
  wheel_vel  the robot reads back the pulses of the firmware (3 steps after sending; later if d > 2), not the true wheel speed
Condition "trained" = none of it: the environment every policy was trained in.

  python sim/genesis/rl/real_replay.py --kf runs/classical/kf.pt --student s23:runs/s23/last.pt --out runs/real_replay/r.pt
  python sim/genesis/rl/real_replay.py --real robot_data/2026-12-18_tarde/holodex_runs

Lab day (docs/protocolo_lab.md): several --student, --delays/--imu/--robot-only keep only those conditions, a level rrX is
the evaluation floor with roller rolling friction X [m], muX the whole floor with friction coefficient X (soapy tarp), --odom obj_v=0.05 is run.py's --odom-bias. The EFF lines (open
loop: distance really covered / commanded, forward and sideways) place a real floor on the simulated scale; --real prints
the same for the ik runs.
"""
import argparse
import glob
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
DT, LAP, T0 = 0.02, 16.0, 1.0                  # [s] control step, one square, rest before the first side
SNAKE_HZ, RAMP = 1.27, 30000 * 2 * math.pi / 6400   # yaw oscillation of s23 on the robot; ACC 30000 [rad/s^2]
SIDES = ((0.25, 0.0, 0.0), (0.0, 0.25, 0.0), (-0.25, 0.0, 0.0), (0.0, -0.25, 0.0))


def plan(laps, rest):
    return [(T0, (0.0, 0.0, 0.0))] + [(LAP / 4, c) for _ in range(laps) for c in SIDES] + [(rest, (0.0, 0.0, 0.0))]


def metrics(err, yaw, lim, laps):
    """err [m], yaw [rad], lim (bool): (T, n), one row per control step from the start of the run.
    The yaw band 0.5-3 Hz is the snaking; it comes from the true yaw, so a stale gyro does not hide it."""
    i0, i1 = round(T0 / DT), round((T0 + laps * LAP) / DT)
    e, y = 100 * err[i0:i1], np.degrees(yaw[i0:i1])
    t = np.arange(len(e)) * DT % (LAP / 4)
    f = np.fft.rfftfreq(len(y), DT)
    tr = np.linspace(0, 1, len(y))[:, None]
    Y = np.abs(np.fft.rfft(y - (y[:1] + (y[-1:] - y[:1]) * tr), axis=0)) ** 2
    band = (f >= 0.5) & (f <= 3.0)
    return dict(mean=e.mean(0), corner=e[t < 0.6].mean(0), side=e[t >= 1.0].mean(0), max=e.max(0),
                yaw_max=np.abs(y).max(0), yaw_end=y[-1], osc=np.sqrt(2 * Y[band].sum(0)) / len(y),
                osc_hz=f[band][Y[band].argmax(0)], lim=100 * lim[i0:i1].mean(0), final=100 * err[-1],
                over=100 * err[i1:i1 + round(0.5 / DT)].max(0))


def efficiency(pos, yaw):
    """Open loop, first lap: body-frame distance covered / commanded, (forward legs, sideways legs), first second of each
    leg left out. pos: (T, n, 2) [m] in the start frame, yaw: (T, n) [rad]."""
    d, h = np.diff(pos, axis=0), yaw[:-1]
    body = np.cos(h) * d[..., 0] + np.sin(h) * d[..., 1], -np.sin(h) * d[..., 0] + np.cos(h) * d[..., 1]
    out = [[], []]
    for i, c in enumerate(SIDES):
        ax = 0 if c[0] else 1
        a, b = round((T0 + i * LAP / 4 + 1.0) / DT), round((T0 + (i + 1) * LAP / 4) / DT)
        out[ax].append(body[ax][a:b].sum(0) / (c[ax] * (b - a) * DT))
    return tuple(np.mean(x, 0) for x in out)


def yaw_link(sent, yaw):
    """Lag [ms] and gain at SNAKE_HZ from the wheel command (FL FR RL RR, after the firmware ramp) to the true yaw rate."""
    s, F = np.zeros(4), []
    for w in sent:
        s = s + np.clip(w - s, -RAMP * DT, RAMP * DT)
        F.append(s)
    c = np.array(F) @ np.array([-1.0, 1.0, -1.0, 1.0]) * 0.0625 / 4 / 0.385
    t = np.arange(len(c)) * DT
    k = np.hanning(len(c)) * np.exp(-2j * math.pi * SNAKE_HZ * t)
    h = (np.gradient(np.unwrap(yaw), DT) * k).sum() / (c * k).sum()
    return -np.angle(h) / (2 * math.pi * SNAKE_HZ) * 1e3, abs(h)


COLS = ("mean", "corner", "side", "max", "over", "final", "yaw_max", "yaw_end", "osc", "osc_hz", "lim")


def real(root):
    """One line per square run on the robot: all its laps, and its first lap alone. An aborted run is said to be so and scored
    only on the laps it completed (none: no numbers)."""
    print("REAL " + " ".join(COLS))
    for d in sorted(glob.glob(os.path.join(root, "*_sq*"))):
        if "_dry" in d or not os.path.exists(os.path.join(d, "meta.json")):
            continue
        with open(os.path.join(d, "meta.json")) as f:
            pl = json.load(f)["plan"]
        with open(os.path.join(d, "steps.jsonl")) as f:
            R = [json.loads(x) for x in f if x.endswith("}\n")]      # power cut: the last line may be incomplete
        laps = round(sum(s for s, c in pl if any(c)) / LAP)
        if laps < 1 or not any(c[0] for _, c in pl):                 # not the square (block F: only sideways)
            continue
        if len(R) < math.ceil(sum(s for s, _ in pl) / DT - 1e-6):
            laps = min(laps, int(max(0.0, len(R) * DT - T0 - 0.5) // LAP))
            print(f"REAL {os.path.basename(d)} ABORTED at {len(R) * DT:.1f} of {sum(s for s, _ in pl):.1f} s, complete laps: {laps}")
        if laps < 1:
            continue
        cmd = np.array([r["cmd"] for r in R])
        ref = np.vstack([np.zeros((1, 2)), np.cumsum(cmd[:-1, :2] * DT, 0)])       # no turns in this course
        T = np.array([[r["truth"][k] for k in ("x", "y", "yaw")] if r["truth"] and r["truth"]["valid"]
                      else [np.nan] * 3 for r in R])
        if np.isnan(T[:, 0]).all():
            print(f"REAL {os.path.basename(d)} no truth")
            continue
        for c in range(3):
            ok = ~np.isnan(T[:, c])
            T[:, c] = np.interp(np.arange(len(T)), np.flatnonzero(ok), T[ok, c])
        err, yaw = np.linalg.norm(T[:, :2] - ref, axis=1)[:, None], T[:, 2:]
        lim = np.array([max(map(abs, r["wheel_target"])) > 6.4 for r in R])[:, None]
        for n in sorted({laps, 1}, reverse=True):
            m = metrics(err, yaw, lim, n)
            print(f"REAL {os.path.basename(d)} laps {n}: " + " ".join(f"{k} {m[k][0]:.1f}" for k in COLS))
        if "_ik" in os.path.basename(d):
            f, s = efficiency(T[:, None, :2], yaw)
            print(f"EFF {os.path.basename(d)} forward {f[0]:.3f} sideways {s[0]:.3f}")


def sim(a):
    import torch
    import classical
    import holodex_env as H
    from check_dt import load_policy
    from odom_stress import LEVELS2
    from train_student import ODOM_PRESETS
    kw = dict(ODOM_PRESETS[a.gicp]) if a.gicp else {**ODOM_PRESETS["gicp_v2"], **dict.fromkeys(("drift_pos_m", "drift_yaw_m", "drift_yaw_rad", "degen_p", "reject_p",
                                                      "lost_p", "lost_w_rate"), 0.0)}   # MocapOdom: rate, delay, noise only
    kw.update((k, float(v)) for k, v in (x.split("=") for x in a.odom))
    if a.blind:                                              # run.py --odom none: no reading at all, valid = 0 from the start
        kw.update(lost_p=1e3, lost_s=(1e3, 2e3))
    studs = [s.split(":") for s in a.student]
    ds, imus = [int(x) for x in a.delays.split(",")], a.imu.split(",")
    trained = dict(ctl="", imu="none", d=0, lim=1e9, ramp=50.0)
    robot = lambda ctl, imu, d, lim=6.4: dict(ctl=ctl, imu=imu, d=d, lim=lim, ramp=30000 * 2 * math.pi / 6400)  # noqa: E731
    cond = [robot("ik", "fresh", d) for d in ds if d not in (2, 6) or a.robot_only]
    cond += [] if a.robot_only else [dict(robot("ik", "fresh", d), sine=3.0) for d in ds if d not in (2, 6)]     # yaw sine: wheels -> yaw rate, as in lag_real.py
    for c in ("kf", *(t for t, _ in studs)):
        cond += ([] if a.robot_only else [dict(trained, ctl=c)]) + [robot(c, i, d) for i in imus for d in ds]
    G = len(cond)
    env = H.HolodexEnv(G * a.per, H.EnvCfg(dt=0.002, episode_s=1e5, roller_rolling_friction=(5e-3,) * 2, pos_err_max=1e9,
                                         friction_surface=(0.4, 1.2), com_shift_x=(-0.03, 0.03), com_shift_y=(0.0, 0.0),
                                         payload_kg=(0.0, 0.0)).override(a.env), backend=a.backend, seed=0)
    n, dev = env.n, env.dev
    ar = torch.arange(n, device=dev)
    g = ar % G
    ctl = ["ik", "kf", *(t for t, _ in studs)]
    acts = [load_policy("", env), classical.load(a.kf, env, kw)]
    assert env.cfg.action_scale == 10.0
    for _, ck in studs:
        acts.append(load_policy(ck, env, kw))
        assert env.cfg.action_scale == 10.0
    scale = env.cfg.action_scale
    assert scale == 10.0
    col = lambda f, t=torch.float32: torch.tensor([f(c) for c in cond], device=dev, dtype=t)[g]  # noqa: E731
    who = col(lambda c: ctl.index(c["ctl"]), torch.long)
    batch, none = col(lambda c: c["imu"] == "batch", torch.bool), col(lambda c: c["imu"] == "none", torch.bool)
    d, lim, ramp = col(lambda c: c["d"], torch.long), col(lambda c: c["lim"])[:, None], col(lambda c: c["ramp"])[:, None]
    sine = col(lambda c: c.get("sine", 0.0))[:, None] * torch.tensor([-1.0, 1.0, -1.0, 1.0], device=dev)
    H.MAX_DW = 1e9                                          # the ramp is applied here, after the wheel limit
    phys0 = {k: getattr(env.cfg, k) for v in LEVELS2.values() if len(v) > 2 for k in v[2] if k != "tilt"}
    legs = plan(a.laps, a.rest)
    cmds = torch.tensor([c for s, c in legs for _ in range(round(s / DT))], device=dev)
    res = {}
    print("SIM level ctl imu d limit | " + " ".join(COLS) + " (median [p10 p90] over robots)")
    for lev in a.levels.split(","):
        ph = dict(roller_rolling_friction=(float(lev[2:]),) * 2) if lev.startswith("rr") else \
            dict(friction_surface=(float(lev[2:]),) * 2) if lev.startswith("mu") else LEVELS2[lev][2] if len(LEVELS2[lev]) > 2 else {}
        for k, v in {**phys0, **ph}.items():
            setattr(env.cfg, k, v)
        env._resample_rolling()
        torch.manual_seed(1000 * a.seed)
        env.reset_idx(ar)
        env.cmd_steps = 10 ** 9
        for f in acts:
            f.reset()
        env.cmd[:] = cmds[0]
        obs, priv = env.observe()
        imu = lambda o: torch.cat([o[:, 3:12], env.yaw_est[:, None]], -1)  # noqa: E731
        hist = imu(obs)[None].repeat(10, 1, 1)               # newest first
        phase = 0.112 * torch.rand(n, device=dev)
        tgt, fw, act = torch.zeros(n, 4, device=dev), torch.zeros(n, 4, device=dev), torch.zeros(n, 4, device=dev)
        sent, pulses = torch.zeros(9, n, 4, device=dev), torch.zeros(3, n, 4, device=dev)
        E, Y, L, P, W = [], [], [], [], []
        p0, h0 = env.robot.get_pos()[:, :2].clone(), env.heading_ref.clone()
        c0, s0 = torch.cos(h0), torch.sin(h0)
        fell = torch.zeros(n, dtype=torch.bool, device=dev)
        for k, cmd in enumerate(cmds):
            e = priv[:, H.PRIV["pos_err"]].norm(dim=-1)
            q = env.robot.get_pos()[:, :2] - p0
            P.append(torch.stack([c0 * q[:, 0] + s0 * q[:, 1], -s0 * q[:, 0] + c0 * q[:, 1]], -1).cpu())
            E.append(e.cpu())
            Y.append(priv[:, H.PRIV["heading_err"]][:, 0].cpu())
            # --- what the controller on the robot sees
            age = torch.where(batch, torch.remainder(k * DT - phase, 0.112) + 0.006, 0.010) * ~none / DT
            i = age.long()
            m = torch.lerp(hist[i, ar], hist[(i + 1).clamp(max=9), ar], (age - i)[:, None])
            o = obs.clone()
            o[:, 3:12], o[:, 20] = m[:, :9], H.wrap(m[:, 9] - env.heading_ref)
            o[:, 12:16] = torch.where(none[:, None], obs[:, 12:16], pulses[(2 - d).clamp(min=0), ar])
            o[:, 16:20] = act
            with torch.no_grad():
                act = torch.stack([f(o, priv) for f in acts], 1)[ar, who].clamp(-1.0, 1.0)
            # --- run.py's target and wheel limit, then the firmware
            env.cmd[:] = cmd
            ikw = env.cmd @ env.IK.T
            goal = (ikw + scale * act + sine * math.sin(2 * math.pi * SNAKE_HZ * k * DT)).clamp(-H.MAX_W, H.MAX_W)
            tgt = tgt + (goal - tgt).clamp(-50.0 * DT, 50.0 * DT)
            peak = tgt.abs().amax(-1, keepdim=True)
            L.append((peak[:, 0] > 6.4).cpu())
            sent = torch.cat([(tgt * (lim / peak.clamp(min=1e-6)).clamp(max=1.0))[None], sent[:-1]])
            W.append(sent[0].cpu())
            fw = fw + (sent[d, ar] - fw).clamp(-ramp * DT, ramp * DT)
            pulses = torch.cat([fw[None], pulses[:-1]])
            env.cfg.action_scale = 100.0                     # wheel speeds go in as they are: cmd IK + 100 * u = fw
            obs, priv, _, _, info = env.step((fw - ikw) / 100.0)
            env.cfg.action_scale = scale
            fell |= info["fell"]
            hist = torch.cat([imu(obs)[None], hist[:-1]])
        E, Y, L = (torch.stack(x).numpy() for x in (E, Y, L))
        res[lev] = dict(cond=cond, err=E, yaw=Y, lim=L, pos=torch.stack(P).numpy(), sent=torch.stack(W).numpy(), fell=fell.cpu().numpy())
        for j, c in enumerate(cond):
            if "sine" in c:
                q = np.array([yaw_link(res[lev]["sent"][50:, i], Y[50:, i]) for i in range(j, n, G)])
                print(f"LINK {lev} d {c['d']} wheels -> yaw rate at {SNAKE_HZ} Hz: lag {np.median(q[:, 0]):.0f} ms gain "
                      f"{np.median(q[:, 1]):.2f}", flush=True)
        for j, c in enumerate(cond):
            if c["ctl"] == "ik" and "sine" not in c:
                f, s = (np.percentile(x, (50, 10, 90)) for x in efficiency(res[lev]["pos"][:, j::G], Y[:, j::G]))
                print(f"EFF {lev} d {c['d']} forward {f[0]:.3f} [{f[1]:.3f} {f[2]:.3f}] sideways {s[0]:.3f} [{s[1]:.3f} {s[2]:.3f}]", flush=True)
        for laps in sorted({a.laps, 1}, reverse=True):
            M = metrics(E, Y, L, laps)
            for j, c in enumerate(cond):
                sl = slice(j, None, G)
                q = {x: np.percentile(M[x][sl], (50, 10, 90)) for x in COLS}
                print(f"SIM {lev} {c['ctl']} imu {c['imu']} d {c['d']} lim {'on' if c['lim'] < 100 else 'off'} laps {laps} | "
                      + " ".join(f"{x} {q[x][0]:.1f} [{q[x][1]:.1f} {q[x][2]:.1f}]" for x in COLS)
                      + f" fell {int(res[lev]['fell'][sl].sum())}", flush=True)
        os.makedirs(os.path.dirname(a.out), exist_ok=True)
        torch.save(res, a.out)
    print("REALREPLAYDONE", flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--real", default="", help="folder with the robot's runs: print their numbers and stop")
    ap.add_argument("--kf")
    ap.add_argument("--student", action="append", default=[], help="TAG:CKPT, repeatable")
    ap.add_argument("--delays", default="0,1,2,3,4,5,6", help="motor delays [control steps]; the robot is at ~3.4")
    ap.add_argument("--imu", default="fresh,batch")
    ap.add_argument("--robot-only", action="store_true", help="skip the yaw sine and the 'trained' conditions")
    ap.add_argument("--gicp", default="", help="full odometry model instead of the OptiTrack-like one: gicp_v2, gicp_v3")
    ap.add_argument("--odom", nargs="*", default=[], metavar="KEY=V", help="odometry fields on top of the OptiTrack-like one")
    ap.add_argument("--blind", action="store_true", help="no odometry at all, only wheels and IMU (run.py --odom none)")
    ap.add_argument("--levels", default="clean,low_slip")
    ap.add_argument("--per", type=int, default=80, help="robots per condition")
    ap.add_argument("--laps", type=int, default=3)
    ap.add_argument("--rest", type=float, default=1.5)
    ap.add_argument("--seed", type=int, default=51)
    ap.add_argument("--env", nargs="*", default=[], metavar="KEY=V[,V]", help="EnvCfg fields, e.g. motor_kv=40")
    ap.add_argument("--backend", default="cuda")
    ap.add_argument("--out")
    args = ap.parse_args()
    real(args.real) if args.real else sim(args)
