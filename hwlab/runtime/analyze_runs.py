#!/usr/bin/env python3
"""Error of runtime runs against OptiTrack, with the simulator's metrics (odom_stress.py RES and PATH lines).

  python -m hwlab.runtime.analyze_runs ~/holodex_runs/20261218_*          # one line per run, then one per group

Reference: the commands of steps.jsonl integrated as in core.Refs (start frame). Truth: the logged OptiTrack pose.
Per run: final position [cm] and heading [deg] error, mean/max position error along the run, the same for the
odometry given to the controller (its error against the truth, only while valid), share of steps with valid odometry.
Runs are grouped by controller + checkpoint + plan + odometry source + firmware ramp + Kalman file + IMU mode + IMU scale + bias + tag
(without its _rN). Aborted runs (shorter than the
plan) are listed and left OUT of the group averages, and counted. Standard library only.
"""
import json
import math
import os
import re
import statistics as st
import sys

DT = 0.02


def wrap(a):
    return math.remainder(a, 2 * math.pi)


def load(run):
    with open(os.path.join(run, "meta.json")) as f:
        meta = json.load(f)
    rows = []
    with open(os.path.join(run, "steps.jsonl")) as f:
        for line in f:
            try:
                rows.append(json.loads(line))
            except json.JSONDecodeError:        # cut power: last line incomplete
                break
    return meta, rows


def analyze(run):
    meta, rows = load(run)
    plan, a = meta["plan"], meta["args"]
    want = math.ceil(sum(d for d, _ in plan) / DT - 1e-6)
    ref, x, y, h = [], 0.0, 0.0, 0.0
    for r in rows:                              # reference at the START of step k: commands of the steps before it
        ref.append((x, y, h))
        vx, vy, wz = r["cmd"]
        x += (math.cos(h) * vx - math.sin(h) * vy) * DT
        y += (math.sin(h) * vx + math.cos(h) * vy) * DT
        h += wz * DT
    pe, he, oe, stale, last_t = [], [], [], 0, None
    for r, (rx, ry, rh) in zip(rows, ref):
        t = r.get("truth")
        if not t or not t["valid"] or (last_t is not None and t["t"] == last_t):
            stale += 1                          # lost or repeated frame: no new truth at this step
            continue
        last_t = t["t"]
        pe.append((r["k"], 100 * math.hypot(t["x"] - rx, t["y"] - ry)))
        he.append((r["k"], math.degrees(abs(wrap(t["yaw"] - rh)))))
    by_k = {r["k"]: (r, q) for r, q in zip(rows, ref)}
    for r in rows:                              # a fresh reading: its pose error (body frame) is relative to ref[k - delay]
        k0 = r["k"] - r["delay"]
        if not r["n_read"] or r["msg"][6] < 0.5 or k0 not in by_k:
            continue
        old, (rx, ry, rh) = by_k[k0]
        t = old.get("truth")
        if not t or not t["valid"]:
            continue
        yaw = rh + r["msg"][3]
        ex, ey = r["msg"][4:6]
        ox, oy = rx + math.cos(yaw) * ex - math.sin(yaw) * ey, ry + math.sin(yaw) * ex + math.cos(yaw) * ey
        oe.append((100 * math.hypot(ox - t["x"], oy - t["y"]), math.degrees(abs(wrap(yaw - t["yaw"])))))
    n = len(rows)
    out = dict(run=os.path.basename(os.path.normpath(run)), done=n >= want, steps=n, want=want,
               key=(a["controller"], os.path.basename(os.path.dirname(a["ckpt"])) if a["ckpt"] else "-", a["plan"],
                    a["odom"], str(a.get("fw_acc")), "dry" if a["dry_run"] else "real",
                    os.path.basename(a["kf"]) if a["controller"] == "kf" else "-", "batch" if a.get("imu_batch") else "fresh",
                    "imu scaled" if meta.get("imu_scale") else "imu raw",
                    "bias " + a.get("odom_bias", "0,0"), re.sub(r"_?r\d+$", "", a.get("tag", "")),
                    *(["slip of " + meta["floor_slip"]["floor"]] if meta.get("floor_slip") else [])),
               truth=1 - stale / max(n, 1), valid=sum(r["msg"][6] > 0.5 for r in rows) / max(n, 1))
    if pe and n - pe[-1][0] <= 25:              # the final error needs truth within the last 0.5 s
        out.update(pos=pe[-1][1], head=he[-1][1])
    if pe:
        out.update(mean=st.fmean(v for _, v in pe), max=max(v for _, v in pe), hmax=max(v for _, v in he))
    if oe:
        out.update(opos=st.fmean(v for v, _ in oe), omax=max(v for v, _ in oe), oyaw=max(v for _, v in oe))
    if rows:
        out.update(ctl=max(r["ctl_ms"] for r in rows), over=rows[-1]["overruns"],
                   delay=1e3 * DT * st.median([r["delay"] for r in rows]))
    return out


def main():
    runs = [r for r in sys.argv[1:] if os.path.exists(os.path.join(r, "steps.jsonl"))
            and os.path.exists(os.path.join(r, "meta.json"))]
    if not runs:
        sys.exit(__doc__)
    f = lambda d, k: f"{d[k]:6.1f}" if k in d else "     -"  # noqa: E731
    groups = {}
    print("run | final cm/deg | path mean/max cm, max deg | odometry mean/max cm, max deg | truth% valid% | delay ms, ctl max ms, overruns")
    for d in map(analyze, sorted(runs)):
        groups.setdefault(d["key"], []).append(d)
        print(f"{d['run']} |{f(d, 'pos')}/{f(d, 'head')} |{f(d, 'mean')}/{f(d, 'max')}{f(d, 'hmax')} |{f(d, 'opos')}/"
              f"{f(d, 'omax')}{f(d, 'oyaw')} | {100 * d['truth']:.0f} {100 * d['valid']:.0f} |{f(d, 'delay')}{f(d, 'ctl')} "
              f"{d.get('over', '-')}" + ("" if d["done"] else f"  ABORTED at {d['steps'] * DT:.1f} of {d['want'] * DT:.1f} s"))
    print("\ngroup (completed runs): mean +- std between runs")
    for key, ds in sorted(groups.items()):
        ok = [d for d in ds if d["done"]]
        cells = []
        for k, unit in (("pos", "cm final"), ("head", "deg final"), ("mean", "cm path"), ("max", "cm max")):
            v = [d[k] for d in ok if k in d]
            cells.append(f"{st.fmean(v):.1f}+-{st.stdev(v) if len(v) > 1 else float('nan'):.1f} {unit} (n={len(v)})" if v else f"- {unit}")
        print(f"{' '.join(key)}: {len(ok)} of {len(ds)} completed | " + " | ".join(cells))


if __name__ == "__main__":
    main()
