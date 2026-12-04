#!/usr/bin/env python3
"""Per-step CPU latency of an exported student (export_students.py) on the robot computer, batch 1, onnxruntime.

One control step = new observation pushed into the window (numpy shift) + one session run; for gru_step the carried
hidden state goes in and out; for tfd every `every`-th step also runs the motion CNN on a fresh depth pair (the
frame-delivery step, the worst case) and writes [obs, token, age] into the window. The loop is paced at --hz (50 Hz
control, the real cadence: caches and DVFS see the same idle gaps as on the robot); --hz 0 runs back to back.

Prints one JSON line: median/p95/p99/max of the step [ms] (and of the policy and CNN parts for tfd), process CPU%
(user+sys over wall, incl. ORT worker threads) and RSS (current and peak), the cores the process ran on.

  python bench_policy.py --model onnx/student7_tf_gicp_v2 --threads 1 --steps 2000
  python bench_policy.py --model onnx/student6_gru_gicp --graph gru_step --threads 4
"""
import argparse
import json
import os
import resource
import time

import numpy as np
import onnxruntime as ort


def session(path, threads, spin):
    so = ort.SessionOptions()
    so.intra_op_num_threads = threads
    so.inter_op_num_threads = 1
    so.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
    so.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
    so.add_session_config_entry("session.intra_op.allow_spinning", "1" if spin else "0")
    return ort.InferenceSession(path, so, providers=["CPUExecutionProvider"])


def pct(x):
    x = np.asarray(x) * 1e3
    return dict(med=float(np.median(x)), p95=float(np.percentile(x, 95)), p99=float(np.percentile(x, 99)),
                max=float(x.max()), mean=float(x.mean()))


def status(key):
    with open("/proc/self/status") as f:
        for line in f:
            if line.startswith(key):
                return int(line.split()[1]) / 1024.0      # MB
    return float("nan")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True, help="dir from export_students.py (holds export_report.json one up)")
    ap.add_argument("--graph", default="policy", choices=["policy", "gru_step"])
    ap.add_argument("--threads", type=int, default=1)
    ap.add_argument("--steps", type=int, default=2000)
    ap.add_argument("--warmup", type=int, default=200)
    ap.add_argument("--hz", type=float, default=50.0)
    ap.add_argument("--no-spin", action="store_true", help="ORT intra-op threads block instead of spin-waiting")
    ap.add_argument("--tag", default="")
    a = ap.parse_args()

    name = os.path.basename(os.path.normpath(a.model))
    with open(os.path.join(os.path.dirname(os.path.normpath(a.model)), "export_report.json")) as f:
        meta = json.load(f)[name]
    H, n, n_in = meta["hist"], meta["n_obs"], meta["n_in"]
    rng = np.random.default_rng(0)
    obs = (rng.standard_normal((256, n)) * 2.0).astype(np.float32)      # cycled; values don't change the cost
    pol = session(os.path.join(a.model, a.graph + ".onnx"), a.threads, not a.no_spin)
    tfd = meta["arch"] == "tfd"
    if tfd:
        mot = session(os.path.join(a.model, "motion.onnx"), a.threads, not a.no_spin)
        h_, w_ = meta["depth_res"]
        depth = (rng.random((8, 1, h_, w_)) * 7.4 + 0.6).astype(np.float32)
        depth[rng.random(depth.shape) < 0.05] = 0.0
        token, age = np.zeros(128, np.float32), 15.0
    win = np.zeros((1, H, n_in), np.float32)
    hid = np.zeros((1, 1, meta.get("d", 128)), np.float32)

    def step(k):
        nonlocal hid, token, age
        t0 = time.perf_counter()
        tc = 0.0
        o = obs[k % len(obs)]
        if a.graph == "gru_step":
            act, hid = pol.run(None, {"obs": o[None], "h": hid})
            return time.perf_counter() - t0, None, None
        if tfd:
            if k % meta["every"] == 0:                     # a depth frame was delivered: new motion token
                c = time.perf_counter()
                token = mot.run(None, {"cur": depth[k % 8], "prev": depth[(k + 2) % 8]})[0][0]
                tc = time.perf_counter() - c
                age = 1.0
            else:
                age = min(age + 1.0, 14.0)
        win[0, :-1] = win[0, 1:]                           # push(): slide the window, newest last
        win[0, -1, :n] = o
        if tfd:
            win[0, -1, n:-1] = token
            win[0, -1, -1] = age
        tp = time.perf_counter()
        act = pol.run(None, {"win": win})[0]
        t1 = time.perf_counter()
        return t1 - t0, t1 - tp, (tc if tfd and k % meta["every"] == 0 else None)

    for k in range(a.warmup):
        step(k)
    lat, pl, cnn = [], [], []
    period = 1.0 / a.hz if a.hz > 0 else 0.0
    ru0, w0 = resource.getrusage(resource.RUSAGE_SELF), time.perf_counter()
    nxt = w0
    cpus = set()
    for k in range(a.steps):
        if period:
            nxt += period
        s, p, c = step(k)
        lat.append(s)
        if p is not None:
            pl.append(p)
        if c is not None:
            cnn.append(c)
        if k % 100 == 0:
            with open("/proc/self/stat") as f:
                cpus.add(int(f.read().rsplit(")", 1)[1].split()[37]))
        if period:
            d = nxt - time.perf_counter()
            if d > 0:
                time.sleep(d)
            else:
                nxt = time.perf_counter()                  # overran the period: don't try to catch up
    w1, ru1 = time.perf_counter(), resource.getrusage(resource.RUSAGE_SELF)
    cpu = (ru1.ru_utime - ru0.ru_utime + ru1.ru_stime - ru0.ru_stime) / (w1 - w0) * 100.0
    out = dict(model=name, arch=meta["arch"], hist=H, graph=a.graph, threads=a.threads, spin=not a.no_spin,
               hz=a.hz, steps=a.steps, tag=a.tag, step=pct(lat), cpu_pct=cpu, rss_mb=status("VmRSS"),
               hwm_mb=status("VmHWM"), cpus=sorted(cpus), affinity=sorted(os.sched_getaffinity(0)),
               overruns=int(sum(x > period for x in lat)) if period else None)
    if tfd:
        out.update(policy=pct(pl), cnn=pct(cnn), step_frame=pct([lat[i] for i in range(0, a.steps, meta["every"])]))
    print(json.dumps(out), flush=True)


if __name__ == "__main__":
    main()
