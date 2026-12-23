#!/usr/bin/env python3
"""PID vs policies, with the PID tuned and scored on DIFFERENT robots, as the external odometry degrades.

Why: pid_baseline.py ran each of its 256 gain sets on 4 envs and picked the winner on those same envs, reusing the same
odometry luck in every scenario and condition, so the reported PID error was optimistic (2026-12-11).

One env batch, physics drawn per robot: floor 0.4-1.2, CoM x +-3 cm. Every scenario uses its own seed.
  tune (per odometry level): 256 gain sets x n/256 robots -> best 16 x n/16 robots (new seed) -> best one
  eval (new seeds): IK, teacher, students and PID, all on the same draws. Away from the nominal level the PID runs twice:
  gains tuned on nominal ("pid_nom") and re-tuned on that level ("pid_ret"), half of the robots each.
Levels: nominal (gicp_v2, what both were tuned/trained on), all_bad (the robust6 stress of 2026-12-03, unchanged),
drop50 (gicp_v2, tracking lost ~50% of the time in 0.5-3 s gaps), blind (no odometry at all; the BNO086 yaw stays).

  python sim/genesis/rl/odom_stress.py --teacher runs/teacher4_bb8/model_00400.pt \
      --policy s7v2:runs/student7_tf_gicp_v2/last.pt --out runs/odom_stress2/r.pt
"""
import argparse
import os
import sys

import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import classical  # noqa: E402
import pid_baseline as pb  # noqa: E402

ALL_BAD = dict(lost_w_thresh=0.4, lost_w_rate=0.7, jump_pos=0.25, jump_yaw=0.12, jump_tail_p=0.3, degen_p=1.0,
               drift_pos_m=0.04, drift_yaw_m=0.008, drift_yaw_rad=0.03, degen_drift_pos=0.1, degen_drift_yaw=0.16,
               hz=10.0, delay=8, reject_p=0.15)
LEVELS = dict(nominal=("gicp_v2", {}), all_bad=("gicp", ALL_BAD),
              drop50=("gicp_v2", dict(lost_p=0.6, lost_s=(0.5, 3.0))),
              blind=("gicp_v2", dict(lost_p=1e3, lost_s=(100.0, 200.0))))
GOOD, BAD = ("gicp_v2", {}), ("gicp", ALL_BAD)
# added 2026-12-12 for the adaptive students; a third entry changes the physics
LEVELS2 = dict(**LEVELS,
               switch=("gicp_v2", dict(sched=[(3.0, BAD), (6.0, GOOD)])),      # good -> all_bad -> good
               yaw_scale=("gicp_v2", dict(yaw_scale=0.28)),                    # small_gicp missing 28% of every turn
               moving_obj=("gicp_v2", dict(obj_v=0.05)),                       # bias NOT in any training
               tilt=("gicp_v2", {}, dict(tilt=1.0)),      # 1 deg of IMU mounting tilt + 1 deg of floor slope
               mid_slip=("gicp_v2", {}, dict(roller_rolling_friction=(2e-3, 2e-3))),
               low_slip=("gicp_v2", {}, dict(roller_rolling_friction=(5e-4, 5e-4))),   # closer to commercial wheels
               low_slip_bad=("gicp", ALL_BAD, dict(roller_rolling_friction=(5e-4, 5e-4))))
# added 2026-12-15. clean = a robot that needs no correction: uniform high grip, no rolling friction (no slip-induced
# yaw), battery centred, no payload, nominal odometry. patch/push = mid-episode disturbances (EnvCfg.patch_*/push_*).
CLEAN = dict(roller_rolling_friction=(0.0, 0.0), friction_surface=(1.2, 1.2), friction_wheel=(1.0, 1.0),
             com_shift_x=(0.0, 0.0))
PATCH = dict(patch_rate=0.3)                  # ~3 patches per 10 s run, friction x0.1-0.4 on 1-4 wheels for 0.3-1.5 s
PUSH = dict(push_rate=0.2)                    # ~2 kicks per 10 s run, 5-20 cm/s and up to 0.5 rad/s
LEVELS3 = dict(clean=("gicp_v2", {}, CLEAN), patch=("gicp_v2", {}, PATCH), push=("gicp_v2", {}, PUSH),
               patch_push=("gicp_v2", {}, {**PATCH, **PUSH}), clean_patch=("gicp_v2", {}, {**CLEAN, **PATCH}))
LEVELS2.update(LEVELS3)
# added 2026-12-15 evening: the lab tests (rope, soapy floor, pushes, weight on one side) and a few more, most of them
# harder than any training range, so they measure adaptation and not memory. Robot ~14.8 kg: traction ~60-80 N.
SOAP = dict(friction_surface=(0.12, 0.25))                     # soapy tarp: whole floor, below the training range (0.3)
PUDDLE = dict(patch_rate=0.3, patch_s=(2.0, 5.0), patch_factor=(0.05, 0.2))       # long soapy spots under 1-4 wheels
BUMPS = dict(patch_rate=1.5, patch_s=(0.08, 0.25), patch_factor=(0.0, 0.05))      # objects under the wheels: one or
                                                                                  # more wheels lose the floor briefly
PUSH_HARD = dict(push_rate=0.3, push_v=(0.2, 0.5), push_w=1.5)                   # a shove / a collision
ROPE = dict(tug_rate=0.25, tug_f=(10.0, 40.0), tug_s=(1.0, 4.0))                  # someone pulls a rope for 1-4 s
DRAG = dict(drag_c=(15.0, 40.0))                                                  # cable/chain dragged: 5-14 N at 0.35 m/s
SIDE_LOAD = dict(payload_kg=(3.0, 4.0), payload_x=(-0.05, 0.05), payload_y=(0.10, 0.12))   # weight on one side (> 2 kg)
WEAK = dict(weak_wheel_p=1.0, weak_factor=(0.2, 0.4))                             # one motor at 20-40% torque
LEVELS4 = dict(soap=("gicp_v2", {}, SOAP), puddle=("gicp_v2", {}, PUDDLE), bumps=("gicp_v2", {}, BUMPS),
               push_hard=("gicp_v2", {}, PUSH_HARD), rope=("gicp_v2", {}, ROPE), drag=("gicp_v2", {}, DRAG),
               side_load=("gicp_v2", {}, SIDE_LOAD), weak_wheel=("gicp_v2", {}, WEAK),
               soap_rope=("gicp_v2", {}, {**SOAP, **ROPE}),
               chaos=("gicp_v2", {}, {**PUDDLE, **PUSH_HARD, **ROPE, **SIDE_LOAD}),
               chaos_bad=("gicp", ALL_BAD, {**PUDDLE, **PUSH_HARD, **ROPE, **SIDE_LOAD}))
LEVELS2.update(LEVELS4)
# added 2026-12-18: the real spin failure (gicp_v3): rotation-LOST from 0.3 rad/s, half of the losses silent (valid
# stays 1, the yaw error stays); spin_silent: every loss silent. Held out: no student was trained with silent losses.
LEVELS2.update(spin_fail=("gicp_v3", {}), spin_silent=("gicp_v3", dict(silent_p=1.0)))
# 2026-12-20: someone crosses the view: the pose is dragged 60 cm in 2 s and stays there (on the robot: 0.3-0.9 m)
LEVELS2.update(person=("gicp_v2", dict(sched=[(4.0, ("gicp_v2", dict(obj_v=0.3))), (6.0, GOOD)])))
# 2026-12-21: robots and sensors OUTSIDE every training and tuning range, to measure how the filters adapt (none of them
# was tuned or trained here). GICP noise x3-4, GICP at 7 Hz with 200 ms latency, slip 3x above the range, IMU 50-70 ms
# old (range 5-30), motors 7-8 steps late (range 2-6), gyro scale 5% off (range 2%), and all of them at once.
NOISY = dict(noise=0.25, pose_noise=0.006, yaw_noise=0.006, speed_pos_noise=0.03, speed_yaw_noise=0.012)
SHIFT = dict(roller_rolling_friction=(6e-3, 6e-3), imu_age=(0.05, 0.07), gyro_scale=(0.95, 0.95))
LEVELS2.update(gicp_noisy=("gicp_v2", NOISY), gicp_slow=("gicp_v2", dict(hz=7.0, delay=10)),
               hi_slip=("gicp_v2", {}, dict(roller_rolling_friction=(6e-3, 6e-3))),
               late_imu=("gicp_v2", {}, dict(imu_age=(0.05, 0.07))), late_motor=("gicp_v2", {}, dict(motor_delay=(7, 8))),
               gyro_off=("gicp_v2", {}, dict(gyro_scale=(0.95, 0.95))), shift_all=("gicp_v2", NOISY, SHIFT))
# 2026-12-23: more points on the floor axis (with --env roller_rolling_friction=5e-4,5e-4: nominal 5e-4, mid_slip 2e-3, hi_slip 6e-3)
LEVELS2.update(fl25=("gicp_v2", {}, dict(roller_rolling_friction=(2.5e-3, 2.5e-3))), fl3=("gicp_v2", {}, dict(roller_rolling_friction=(3e-3, 3e-3))))
LEVELS2.update(fl1=("gicp_v2", {}, dict(roller_rolling_friction=(1e-3, 1e-3))), fl4=("gicp_v2", {}, dict(roller_rolling_friction=(4e-3, 4e-3))))
# 2026-12-18: the course run on the real robot (OptiTrack room), for the sim-vs-real table: 1 m legs at 0.25 m/s
# (forward, left, back, right) and one 360 deg spin at 0.5 rad/s, each followed by 1 s at rest. Opt-in (--scen):
# adding them to the default set would change every "all" average.
LAB_SCEN = dict(lab_square=[(4.0, (0.25, 0.0, 0.0)), (4.0, (0.0, 0.25, 0.0)), (4.0, (-0.25, 0.0, 0.0)),
                            (4.0, (0.0, -0.25, 0.0)), (1.0, (0.0, 0.0, 0.0))],
                lab_spin=[(12.566, (0.0, 0.0, 0.5)), (1.0, (0.0, 0.0, 0.0))])
# floor calibration before the run (--policy TAG:ctl@FILE+cal, or +cal2e-3: calibrated on another floor): left, right, forward, 0.75 m each. The filter itself, with a
# wide prior and nominal odometry, estimates the slip; the run then starts from that estimate. No ground truth is used.
CAL_LEGS = [(3.0, (0.0, 0.25, 0.0)), (3.0, (0.0, -0.25, 0.0)), (3.0, (0.25, 0.0, 0.0))]
CAL_SD, CAL_SD_AFTER = 0.25, 0.04                         # slip std: during the calibration; at the start of the run (at most)
ALL_SCEN = {**pb.SCEN, **LAB_SCEN}
SCEN = list(pb.SCEN)


def run(a):
    global SCEN
    if a.scen:
        SCEN = a.scen.split(",")
        assert all(x in ALL_SCEN for x in SCEN), SCEN
    from check_dt import load_policy
    from holodex_env import PRIV, EnvCfg, HolodexEnv
    from train_student import ODOM_PRESETS, Tilt
    pw = bool(a.teacher and torch.load(a.teacher, map_location="cpu").get("priv_wrench", False))   # teacher11
    cfg = EnvCfg(dt=0.002, roller_rolling_friction=(5e-3,) * 2, pos_err_max=1e9,
                                      friction_surface=(0.4, 1.2), com_shift_x=(-0.03, 0.03), com_shift_y=(0.0, 0.0),
                                      payload_kg=(0.0, 0.0), priv_wrench=pw)
    env = HolodexEnv(a.n_envs, cfg.override(a.env), backend=a.backend, seed=0)
    n, ar = env.n, torch.arange(env.n, device=env.dev)
    g = pb.sample_gains(256, env.dev)
    os.makedirs(os.path.dirname(a.out), exist_ok=True)

    def calibrate(seed, cals):
        """Slip efficiency (x, y) of every robot of this seed, [n, 2], estimated by the first +cal filter while it drives."""
        torch.manual_seed(seed)
        env.reset_idx(ar)                                  # same robots as the run that follows ...
        torch.manual_seed(10 ** 8 + seed)                  # ... but other sensor noise
        env.cmd_steps = 10 ** 9
        f = cals[0]
        keep, kw0 = dict(f.p), f.odom_kw
        f.p["p_s"], f.odom_kw = torch.full_like(f.p["p_s"], CAL_SD), params("gicp_v2", {})
        f.reset()
        obs, priv = env.observe()
        est, k1 = [], int(1.0 / env.cfg.ctrl_dt)
        with torch.no_grad():
            for sec, cmd in CAL_LEGS:
                env.cmd[:] = env.fit_cmd(torch.tensor([cmd], device=env.dev))
                xs = []
                for _ in range(int(sec / env.cfg.ctrl_dt)):
                    obs, priv, *_ = env.step(f(obs, priv))
                    xs.append(f.x[:, 2:].clone())
                est.append(torch.stack(xs[-k1:]).mean(0))
        f.p, f.odom_kw = keep, kw0
        return torch.stack([est[2][:, 0], est[1][:, 1]], -1)

    def roll(act, base):
        """-> {scenario: (|e| cm, |head| deg, fell, path mean |e| cm, path max |e| cm, yaw oscillation deg rms in 0.5-3 Hz)}
        per robot; e, head at the end."""
        out = {}
        for i, name in enumerate(SCEN):
            legs = ALL_SCEN[name] if isinstance(ALL_SCEN[name], list) else [(10.0, ALL_SCEN[name])]
            cal_all(act, 1000 * base + i)
            torch.manual_seed(1000 * base + i)
            env.reset_idx(ar)
            env.cmd_steps = 10 ** 9
            act.reset()
            obs, priv = env.observe()
            fell = torch.zeros(n, dtype=torch.bool, device=env.dev)
            esum, emax, k = torch.zeros(n, device=env.dev), torch.zeros(n, device=env.dev), 0
            hh = []
            for sec, cmd in legs:
                env.cmd[:] = env.fit_cmd(torch.tensor([cmd], device=env.dev))
                for _ in range(int(sec / env.cfg.ctrl_dt)):
                    with torch.no_grad():
                        obs, priv, _, _, info = env.step(act(obs, priv))
                    fell |= info["fell"]
                    e = priv[:, PRIV["pos_err"]].norm(dim=-1)
                    hh.append(priv[:, PRIV["heading_err"]][:, 0].clone())
                    esum, emax, k = esum + e, torch.maximum(emax, e), k + 1
            y = 57.2958 * torch.stack(hh)                      # without its straight line, as metrics() of real_replay.py
            y = y - (y[:1] + (y[-1:] - y[:1]) * torch.linspace(0, 1, len(y), device=env.dev)[:, None])
            f = torch.fft.rfftfreq(len(y), env.cfg.ctrl_dt, device=env.dev)
            osc = (2 * torch.fft.rfft(y, dim=0)[(f >= 0.5) & (f <= 3.0)].abs().square().sum(0)).sqrt() / len(y)
            out[name] = (100 * priv[:, PRIV["pos_err"]].norm(dim=-1).cpu(),
                         57.2958 * priv[:, PRIV["heading_err"]][:, 0].abs().cpu(), fell.cpu(),
                         100 * esum.cpu() / k, 100 * emax.cpu(), osc.cpu())
        return out

    def cal_all(act, seed):
        cal_of = {}
        for f in getattr(act, "acts", []):
            if getattr(f, "cal", None) is not None:
                cal_of.setdefault(f.cal, []).append(f)
        for fl, cals in cal_of.items():
            roll0 = env.cfg.roller_rolling_friction
            if fl > 0:
                env.cfg.roller_rolling_friction = (fl, fl)
                env._resample_rolling()
            sl = calibrate(seed, cals)
            if fl > 0:
                env.cfg.roller_rolling_friction = roll0
                env._resample_rolling()
            print(f"CAL floor {fl if fl > 0 else roll0[0]} sx {sl[:, 0].mean():.3f} sy {sl[:, 1].mean():.3f} "
                  f"sd {sl[:, 0].std():.3f} {sl[:, 1].std():.3f}", flush=True)
            for f in cals:
                f.p["s0x"], f.p["s0y"] = sl[:, 0], sl[:, 1]
                f.p["p_s"] = f.p["p_s"].clamp(max=CAL_SD_AFTER)

    def roll_batch(act, base):
        """Same output as roll(), every course at once on different robots: 9x fewer steps. Robot i: controller i % G,
        course (i // G) % S; the robots left over are not used. Each course is read at its own end."""
        G, S, dt = len(act.acts), len(SCEN), env.cfg.ctrl_dt
        m = n // (G * S)
        assert m > 0, "more robots, or fewer controllers"
        scen = (ar // G) % S
        cmds, ends = [], []
        for name in SCEN:
            legs = ALL_SCEN[name] if isinstance(ALL_SCEN[name], list) else [(10.0, ALL_SCEN[name])]
            c = torch.cat([env.fit_cmd(torch.tensor([cmd], device=env.dev)).expand(int(sec / dt), 3) for sec, cmd in legs])
            cmds.append(c)
            ends.append(len(c))
        T = max(ends)
        cmds = torch.stack([torch.cat([c, c[-1:].expand(T - len(c), 3)]) for c in cmds], 1)          # [T, S, 3]
        cal_all(act, 1000 * base)
        torch.manual_seed(1000 * base)
        env.reset_idx(ar)
        env.cmd_steps = 10 ** 9
        env.cmd[:] = cmds[0, scen]
        act.reset()
        obs, priv = env.observe()
        fell, E, H, F = torch.zeros(n, dtype=torch.bool, device=env.dev), [], [], []
        for t in range(T):
            env.cmd[:] = cmds[t, scen]
            obs[:, :3] = env.cmd
            with torch.no_grad():
                obs, priv, _, _, info = env.step(act(obs, priv))
            fell |= info["fell"]
            E.append(priv[:, PRIV["pos_err"]].norm(dim=-1))
            H.append(priv[:, PRIV["heading_err"]][:, 0].clone())
            F.append(fell.clone())
        E, H, F, out = torch.stack(E), torch.stack(H), torch.stack(F), {}
        for i, name in enumerate(SCEN):
            g, k = (scen == i) & (ar < G * S * m), ends[i]
            e, y = 100 * E[:k, g], 57.2958 * H[:k, g]
            h = y[-1].abs()
            y = y - (y[:1] + (y[-1:] - y[:1]) * torch.linspace(0, 1, k, device=env.dev)[:, None])
            f = torch.fft.rfftfreq(k, dt, device=env.dev)
            osc = (2 * torch.fft.rfft(y, dim=0)[(f >= 0.5) & (f <= 3.0)].abs().square().sum(0)).sqrt() / k
            out[name] = tuple(x.cpu() for x in (e[-1], h, F[k - 1, g], e.mean(0), e.amax(0), osc))
        return out

    def pid(gid, kw):
        env.cfg.action_scale = 10.0
        return pb.PID(env, g[gid], kw)

    def J(r):                        # cm + 100 rad, as pid_baseline without the wobble term; a fall costs 1e3
        return sum(e + h / 0.572958 + 1e3 * f for e, h, f, *_ in r.values()) / len(r)

    def show(lev, tag, r, sl=slice(None)):
        c = {s: (r[s][0][sl].mean().item(), r[s][1][sl].mean().item()) for s in SCEN}
        av = lambda ss: tuple(sum(c[s][i] for s in ss) / len(ss) for i in (0, 1))  # noqa: E731
        print(f"RES {lev:8s} {tag:8s} " + " ".join(f"{s}:{x[0]:.1f}/{x[1]:.1f}" for s, x in c.items())
              + (" | strafe %.1f/%.1f" % av(["strafe_l", "strafe_r"]) if "strafe_l" in SCEN and "strafe_r" in SCEN
                 else " |") + " all %.1f/%.1f" % av(SCEN)
              + f" J {J(r)[sl].mean():.1f} fell {sum(int(r[s][2][sl].sum()) for s in SCEN)}", flush=True)
        # error along the run (mean/max): the final error flatters open loop on closed courses (errors cancel)
        print(f"OSC {lev:8s} {tag:8s} " + " ".join(f"{s}:{r[s][5][sl].mean():.2f}" for s in SCEN), flush=True)
        print(f"PATH {lev:8s} {tag:8s} " + " ".join(f"{s}:{r[s][3][sl].mean():.1f}/{r[s][4][sl].mean():.1f}" for s in SCEN),
              flush=True)

    res, best = {}, {}

    def tune(lev, kw):
        gid = ar % 256
        j = torch.zeros(256).index_add_(0, gid.cpu(), J(roll(pid(gid, kw), 1))) / (n // 256)
        top = j.argsort()[:16]
        gid = top.to(env.dev)[ar % 16]
        j2 = torch.zeros(16).index_add_(0, ar.cpu() % 16, J(roll(pid(gid, kw), 2))) / (n // 16)
        best[lev] = int(top[j2.argmin()])
        print(f"TUNE {lev}: set {best[lev]} gains {[round(x, 2) for x in g[best[lev]].tolist()]} "
              f"J stage1 {j[best[lev]]:.1f} stage2 {j2.min():.1f}; set 125: stage1 {j[125]:.1f}", flush=True)

    def params(preset, ovr):
        kw = {**ODOM_PRESETS[preset], **ovr}
        if "sched" in kw:
            kw["sched"] = [(t, params(*c)) for t, c in kw["sched"]]
        return kw

    phys_keys = {k for v in LEVELS2.values() if len(v) > 2 for k in v[2] if k != "tilt"}
    phys0 = {k: getattr(env.cfg, k) for k in phys_keys}      # restored before every level
    for lev, (preset, ovr, *phys) in (LEVELS2 if a.policies_only else LEVELS).items():
        if a.levels and lev not in a.levels.split(","):
            continue
        kw = params(preset, ovr)
        if a.policies_only:                     # every controller in one batch, robots interleaved
            for k, v in {**phys0, **{k: v for k, v in (phys[0] if phys else {}).items() if k != "tilt"}}.items():
                setattr(env.cfg, k, v)
            env._resample_rolling()
            tags, acts, scales = ["ik"], [load_policy("", env)], []
            if a.teacher:
                tags.append("teacher")
                acts.append(load_policy(a.teacher, env))
                scales.append(env.cfg.action_scale)
            n_priv = len(acts)
            for p in a.policy:
                tag, ck = p.split(":")
                tags.append(tag)
                ck, _, cal = ck.partition("+cal")          # +cal: on the floor of the run; +cal2e-3: on another floor
                cal = None if "+cal" not in p else float(cal or -1)
                acts.append(classical.load(ck[4:], env, kw) if ck.startswith("ctl@") else load_policy(ck, env, kw))
                acts[-1].cal = cal
                scales.append(env.cfg.action_scale)
            assert len(set(scales)) == 1, scales
            group = ar % len(acts)

            deg = (phys[0] if phys else {}).get("tilt", 0.0)
            tilt = [None]

            def act(obs, priv):
                o = tilt[0](obs) if deg else obs    # students only; the teacher is the clean upper bound
                return torch.stack([f(o if i >= n_priv else obs, priv) for i, f in enumerate(acts)], 1)[ar, group]

            def reset():
                tilt[0] = Tilt(env, deg, exact=True)
                for f in acts:
                    f.reset()
            act.reset, act.acts = reset, acts
            r = (roll_batch if a.batch else roll)(act, a.seed_base)
            for i, tag in enumerate(tags):
                res[lev, tag] = {s: tuple(x[i::len(acts)] for x in v) for s, v in r.items()}
                show(lev, tag, res[lev, tag])
            torch.save(dict(res=res), a.out)
            continue
        tune(lev, kw)
        if lev == "nominal":
            for tag, ck in (("ik", ""), ("teacher", a.teacher)):
                res[lev, tag] = roll(load_policy(ck, env), 3)
                show(lev, tag, res[lev, tag])
            res[lev, "pid_nom"] = roll(pid(torch.full_like(ar, best[lev]), kw), 3)
            show(lev, "pid_nom", res[lev, "pid_nom"])
        else:
            gid = torch.where(ar < n // 2, best["nominal"], best[lev])
            r = res[lev, "pid_half"] = roll(pid(gid, kw), 3)
            show(lev, "pid_nom", r, slice(0, n // 2))
            show(lev, "pid_ret", r, slice(n // 2, None))
        for p in a.policy:
            tag, ck = p.split(":")
            res[lev, tag] = roll(load_policy(ck, env, kw), 3)
            show(lev, tag, res[lev, tag])
        os.makedirs(os.path.dirname(a.out), exist_ok=True)
        torch.save(dict(res=res, best=best, gains=g.cpu()), a.out)
    print("ODOMSTRESS2DONE", flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--backend", default="cuda")
    ap.add_argument("--n-envs", type=int, default=2048, help="multiple of 256")
    ap.add_argument("--teacher", default="")
    ap.add_argument("--policy", action="append", default=[], metavar="TAG:CKPT",
                    help="student checkpoint, or ctl@FILE saved by classical.py (with --policies-only)")
    ap.add_argument("--policies-only", action="store_true", help="no PID; adds the LEVELS2 conditions")
    ap.add_argument("--batch", action="store_true", help="--policies-only: all courses at once, on different robots")
    ap.add_argument("--scen", default="", help="comma list of scenarios instead of the default set (e.g. "
                    "lab_square,lab_spin: the real-robot course)")
    ap.add_argument("--levels", default="", help="comma-separated subset")
    ap.add_argument("--seed-base", type=int, default=3, help="--policies-only draws; use a new one for a final check")
    ap.add_argument("--env", nargs="*", default=[], metavar="KEY=V[,V]", help="EnvCfg fields, e.g. robot_chain=1")
    ap.add_argument("--out", required=True)
    run(ap.parse_args())
