#!/usr/bin/env python3
"""Equivalence of the robot runtime with the simulator, on the robot computer (no Genesis, no hardware).

Replays a record_sim.py recording through hwlab.runtime.core and reports the largest differences:
  ik        runtime IK (simstub constants) vs holodex_env.IK
  refs      heading_ref / pos_ref integrated from the applied commands
  obs       the 21 observations rebuilt from their parts (command convention, yaw_obs)
  msg       odometry message built from the true pose and the references (delay 0) vs the true one in priv
  feats     the student's 48 inputs (RealOdom: memory + Kalman features) from the simulator's held messages
  student   the student's action through the full Engine (window, network, clamp) vs the simulator's
  kf        the Kalman baseline's action vs the simulator's
plus the time of one full Engine.step (student and kf), the control step's budget being 20 ms.

  python -m hwlab.runtime.replay_check --rec rec_s17.pt --student runs/s17/last.pt --kf runs/classical/kf.pt
"""
import argparse
import json
import os
import statistics
import sys
import time

import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", ".."))
from hwlab.runtime import core  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rec", required=True)
    ap.add_argument("--student", required=True)
    ap.add_argument("--kf", required=True)
    ap.add_argument("--threads", type=int, default=1)
    ap.add_argument("--onnx", action="store_true", help="student network in onnxruntime (as run.py by default)")
    a = ap.parse_args()
    torch.set_num_threads(a.threads)
    R = torch.load(a.rec, map_location="cpu", weights_only=False)
    n, T = R["obs"].shape[:2]
    mx = dict(ik=(core.IK - R["IK"].float()).abs().max().item())
    for k in ("refs_h", "refs_p", "obs", "msg", "feats", "student", "kf"):
        mx[k] = 0.0
    t_st, t_kf, worst = [], [], {}

    def upd(key, diff, i, k):
        if diff > mx[key]:
            mx[key], worst[key] = diff, (i, k)

    for i in range(n):
        g = lambda key, k: R[key][i:i + 1, k]  # noqa: E731
        refs = core.Refs()
        rodom = core.RealOdom(R["odom_kw"], a.kf)
        eng = core.Engine(core.StudentController(a.student, a.kf, onnx=a.onnx))
        eng_kf = core.Engine(core.KFController(a.kf))
        eng.reset(g("obs", 0)[0, :3]), eng_kf.reset(g("obs", 0)[0, :3])
        nodone = torch.zeros(1, dtype=torch.bool)
        for k in range(T):
            obs = g("obs", k)
            if k > 0:
                refs.advance(g("cmd_applied", k - 1))
            upd("refs_h", (core.wrap(refs.h - R["heading_ref"][i, k])).abs().item(), i, k)
            upd("refs_p", (refs.p - g("pos_ref", k)).abs().max().item(), i, k)
            cmd_obs = g("obs", 0)[:, :3] if k == 0 else g("cmd_applied", k - 1)
            ob = core.build_obs(cmd_obs, obs[:, 3:6], obs[:, 6:9], obs[:, 9:12], obs[:, 12:16], obs[:, 16:20],
                                R["yaw_est"][i:i + 1, k], refs.h)
            upd("obs", (ob - obs).abs().max().item(), i, k)
            pv = g("priv", k)
            m = core.make_msg(g("pos", k)[0, 0].item(), g("pos", k)[0, 1].item(), R["yaw"][i, k].item(), pv[:, 13:16],
                              refs.h, refs.p)
            truth = torch.cat([pv[:, 13:16], pv[:, 12:13], pv[:, 17:19]], -1)
            upd("msg", (m[:, :6] - truth).abs().max().item(), i, k)
            with torch.inference_mode():
                f = rodom(obs, g("st_held", k), R["st_delay"][i, k].item(), nodone)
            upd("feats", (f - g("st_feats", k)).abs().max().item(), i, k)
            # the full engine, fed the recorded sensors and the simulator's held messages
            sens = dict(gyro=obs[0, 3:6].tolist(), accel=obs[0, 6:9].tolist(), gravity=obs[0, 9:12].tolist(),
                        wheel_vel=obs[0, 12:16].tolist(), yaw_est=R["yaw_est"][i, k].item())
            nxt = g("cmd_applied", k)[0].tolist()
            eng.inject(g("st_held", k), R["st_delay"][i, k].item())
            t0 = time.perf_counter()
            o = eng.step(sens, nxt)
            t_st.append(time.perf_counter() - t0)
            upd("student", (o["raw_action"] - g("st_action", k)).abs().max().item(), i, k)
            eng_kf.inject(g("kf_held", k), R["kf_delay"][i, k].item())
            eng_kf.action = g("obs", k)[:, 16:20].clone()        # the robot was driven by the student
            t0 = time.perf_counter()
            o = eng_kf.step(sens, nxt)
            t_kf.append(time.perf_counter() - t0)
            upd("kf", (o["raw_action"] - g("kf_action", k)).abs().max().item(), i, k)
    ms = lambda v: dict(median=round(1e3 * statistics.median(v), 3), p99=round(1e3 * sorted(v)[int(0.99 * len(v))], 3),  # noqa: E731
                        max=round(1e3 * max(v), 3))
    res = dict(robots=n, steps=T, max_abs_diff={k: float(f"{v:.3g}") for k, v in mx.items()}, worst=worst,
               step_ms_student=ms(t_st[10:]), step_ms_kf=ms(t_kf[10:]), threads=a.threads, onnx=a.onnx, torch=torch.__version__)
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
