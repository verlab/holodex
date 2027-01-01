#!/usr/bin/env python3
"""Rehearsal of the lab day without robot, camera or network: every distinct command of lab_block.py goes through run.py in real
time, with a fake P4 and fake odometry (the arithmetic robot of floor_slip_check.py: it checks the code, not the control), then
the recorded runs go through imu_scale.py, analyze_runs.py and real_replay.py --real.

  python -m hwlab.runtime.rehearsal --jobs 1          # Orange Pi (~15 min); nothing moves, the serial port is not opened

Not covered: the serial link, the real IMU, OptiTrack, camera, GICP node, bag recording, gicp_up.sh, go_home.py."""
import argparse
import builtins
import concurrent.futures as cf
import glob
import json
import math
import os
import subprocess
import sys
import tempfile
import threading
import time
from types import SimpleNamespace as NS

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, REPO)
from hwlab.runtime import lab_block  # noqa: E402

GZ, YAW = 0.990, 0.985                                  # what the fake IMU reads of a true turn; imu_scale must give 1/these


def one(argv, lose):
    """Child process: run.py with the hardware replaced"""
    from hwlab.runtime import floor_slip_check as F, run, sources
    lock = threading.RLock()

    class World(F.World):
        def advance(self):
            with lock:
                return super().advance()

    class P4(F.FakeP4):
        def __init__(self, *a):
            super().__init__(*a)
            self.w, self.on, self.h = World(), True, [0.0, 0.0]
            threading.Thread(target=self.stream, daemon=True).start()

        def turned(self):
            (_, _, h), (_, _, r) = self.w.advance()
            self.h = [self.h[0] + math.remainder(h - self.h[1], 2 * math.pi), h]
            return self.h[0], r

        def imu_latest(self):
            with lock:
                h, r = self.turned()
            t = time.time()
            return dict(G=(t, [0.0, 0.0, GZ * r]), A=(t, [0.0, 0.0, 9.81]), Q=(t, [0.0, 0.0, math.sin(YAW * h / 2), math.cos(YAW * h / 2)]))

        def stream(self):
            while self.on:
                x, t = self.imu_latest(), time.time()
                for f in list(self.imu_listeners):
                    f(t, [(k, int(t * 1e6) % 2 ** 32, v[1]) for k, v in x.items()])
                time.sleep(0.005)

        def close(self):
            self.on = False
    sources.P4, sources.MocapOdom, sources.GicpOdom = P4, F.FakeOdom, F.FakeOdom
    run.Bag = lambda d: NS(ready=lambda: True, close=lambda: None)
    F.World.lose, builtins.input = lose, lambda q: "y"
    sys.argv = ["run", *argv]
    return run.main()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--jobs", type=int, default=1, help="runs at the same time (more than 1: --cpu -1, times mean nothing)")
    ap.add_argument("--one", default="", help=argparse.SUPPRESS)
    a = ap.parse_args()
    if a.one:
        x = json.loads(a.one)
        sys.exit(one(x["argv"], x["lose"]))
    out = tempfile.mkdtemp(prefix="rehearsal_")
    cal, scale = os.path.join(out, "calib.json"), os.path.join(out, "imu_scale.json")
    with open(cal, "w") as f:
        json.dump(dict(rb_id=1, rb_yaw_deg=0.0, rb_offset=[0.0, 0.0], mark=[0.0, 0.0, 0.0], rb_ref=None), f)

    def block(b, reps=1, own=(), other=()):
        A = NS(block=b, rb_id=1, bounds=0.0, calib=cal, imu_scale="" if b in ("imu", "gauge") else scale, slip_own=own, slip_other=other)
        return [(r[0], lab_block.command(*r, A)[3:]) for r in lab_block.runs(b, reps, "lab")]

    def go(x, lose=(9e9, 9e9)):
        tag, argv = x
        argv = argv + ["--out", out] + (["--cpu", "-1"] if a.jobs > 1 else [])
        p = subprocess.run([sys.executable, "-m", "hwlab.runtime.rehearsal", "--one", json.dumps(dict(argv=argv, lose=lose))],
                           cwd=REPO, capture_output=True, text=True)
        d = glob.glob(os.path.join(out, f"*_{tag}"))
        rows = [json.loads(s) for s in open(os.path.join(d[0], "steps.jsonl"))] if d else []
        ms = sorted(r["ctl_ms"] for r in rows) or [float("nan")]
        print(f"{'ok  ' if p.returncode == 0 else 'rc ' + str(p.returncode)} {tag:26s} {len(rows):5d} steps, controller median {ms[len(ms) // 2]:.1f}, "
              f"p99 {ms[int(.99 * len(ms))]:.1f} ms, whole periods missed {rows[-1]['overruns'] if rows else '-'}", flush=True)
        if p.returncode:
            print("     " + "\n     ".join((p.stdout + p.stderr).strip().splitlines()[-6:]))
        return p.returncode

    def tool(name, *cmd):
        p = subprocess.run([sys.executable, *cmd], cwd=REPO, capture_output=True, text=True)
        print(f"--- {name}: rc {p.returncode}\n" + "\n".join((p.stdout + p.stderr).strip().splitlines()[-40:]), flush=True)
        return p.returncode

    bad = []
    with cf.ThreadPoolExecutor(a.jobs) as ex:
        def batch(X):
            bad.extend(x[0] for x, rc in zip(X, ex.map(go, X)) if rc)
        batch(block("imu") + block("gauge"))
        if tool("imu_scale", "-m", "hwlab.runtime.imu_scale", *sorted(glob.glob(out + "/*_imu_*")), "--out", scale):
            sys.exit("REHEARSAL FAILED: no IMU scale")
        k = json.load(open(scale))
        if abs(k["gyro_z"] * GZ - 1) > 0.003 or abs(k["yaw"] * YAW - 1) > 0.003:
            bad.append(f"imu_scale wrong: {k['gyro_z']}, {k['yaw']}")
        batch([x for b in ("A", "B", "G", "H", "C", "D", "slip") for x in block(b)])
        slip = glob.glob(out + "/*_slip_*/floor_slip.json")
        batch(block("F", 1, slip, slip) if slip else [])
        # a pose lost for good in the first lap: the run must stop by itself and still go through the analysis
        lost = [(t + "lost", v[:v.index("--tag") + 1] + [t + "lost"] + v[v.index("--tag") + 2:]) for t, v in block("B")[:1] + block("G")[:1]]
        for x, rc in zip(lost, ex.map(lambda x: go(x, (6.0, 9e9)), lost)):
            if rc != 2:
                bad.append(x[0] + " did not abort")
    sq = sorted(glob.glob(out + "/*_sq*"))
    bad += ["analyze_runs"] * bool(tool("analyze_runs", "-m", "hwlab.runtime.analyze_runs", *sq))
    bad += ["real_replay"] * bool(tool("real_replay --real", "sim/genesis/rl/real_replay.py", "--real", out))
    print("runs in", out)
    print("REHEARSAL FAILED: " + ", ".join(bad) if bad else "REHEARSALOK")
    return bool(bad)


if __name__ == "__main__":
    sys.exit(main())
