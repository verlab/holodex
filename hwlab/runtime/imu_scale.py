#!/usr/bin/env python3
"""Scale of the BNO086's gyro and of its yaw, from turns on the spot recorded with OptiTrack as truth.

  python -m hwlab.runtime.lab_block imu --calib ~/holodex_runs/calib_mocap.json      # THE ROBOT TURNS: 3 turns each way, twice
  python -m hwlab.runtime.imu_scale ~/holodex_runs/*_imu_* --out ~/holodex_runs/imu_scale.json

run.py --imu-scale FILE then multiplies the gyro (robot z) and the yaw by these factors, before any controller sees them: the
same for all of them. Per run: factor = angle turned by OptiTrack / angle turned by the IMU, between the still ends (median).
Refused unless both directions are there and every run agrees with the mean within 0.3% (the range the predictions assume).
The gyro is integrated over every sample of imu.csv: steps.jsonl keeps one in two (one in eleven with firmware 2.3.4), and the
chassis vibration then costs up to 1%. Works on corrected runs too: the correction of the yaw is taken out first (imu.csv is
always raw). Standard library only."""
import argparse
import json
import math
import os
import statistics as st
import sys
import time

DT, TOL = 0.02, 0.003
wrap = lambda a: math.remainder(a, 2 * math.pi)  # noqa: E731


def gyro_turn(run, axes):
    """Angle [rad] about the robot's z from every gyro sample; the rest offset comes from the still first second."""
    a = axes.split(",")[2].strip()
    col, sign, t, w = 3 + "xyz".index(a[-1]), -1.0 if a.startswith("-") else 1.0, [], []
    with open(os.path.join(run, "imu.csv")) as f:
        for x in f:
            c = x.strip().split(",")
            if len(c) >= 6 and c[1] == "G" and abs(float(c[col])) < 10:          # 1003 deg/s came once: a corrupted sample
                t.append(int(c[2]) * 1e-6)
                w.append(sign * float(c[col]))
    if len(t) < 500:
        raise ValueError("too few gyro samples in imu.csv")
    dt = [(y - x) % (2 ** 32 * 1e-6) for x, y in zip(t, t[1:])]
    if st.median(dt) > 0.012 or sum(d for d in dt if d > 0.05) > 1.0:            # ENABLE alone takes 0.45 s, standing still
        raise ValueError("gyro samples missing")
    rest = st.fmean(w[:round(1 / st.median(dt))])
    return sum((x + y) / 2 * d - rest * d for x, y, d in zip(w, w[1:], dt))


def measure(run):
    """-> dict(run, turn [deg], gyro_z, yaw): factors that make the IMU agree with OptiTrack"""
    with open(os.path.join(run, "meta.json")) as f:
        meta = json.load(f)
    with open(os.path.join(run, "steps.jsonl")) as f:
        rows = [json.loads(x) for x in f if x.endswith("}\n")]
    if len(rows) < math.ceil(sum(d for d, _ in meta["plan"]) / DT - 1e-6):
        raise ValueError("aborted run")
    was = meta.get("imu_scale") or dict(yaw=1.0)
    moving = [i for i, r in enumerate(rows) if any(r["cmd"])]
    a, b = moving[0], moving[-1] + 1
    if any(r["cmd"][0] or r["cmd"][1] for r in rows):
        raise ValueError("not a turn on the spot")
    if a < 25 or len(rows) - b < 50:
        raise ValueError("needs 0.5 s still before the turn and 1 s after it")
    h, yaw, prev = 0.0, [], None            # obs: ..., gyro 3:6, ..., 20 = wrap(IMU yaw - integrated command)
    for r in rows:
        w = r["obs"][20] + h
        yaw.append(w if prev is None else yaw[-1] + wrap(w - prev))
        prev, h = w, h + r["cmd"][2] * DT
    ends = slice(0, a), slice(b + 25, len(rows))     # 0.5 s to stop
    turn = st.median(yaw[ends[1]]) - st.median(yaw[ends[0]])
    gyro = gyro_turn(run, meta["args"].get("imu_axes", "x,y,z"))

    def truth(s):
        v = [r["truth"]["yaw"] for r in rows[s] if r["truth"] and r["truth"]["valid"]]
        if len(v) < 10:
            raise ValueError("OptiTrack lost at an end")
        return v[0] + st.median(wrap(x - v[0]) for x in v)
    d = truth(ends[1]) - truth(ends[0])
    d += 2 * math.pi * round((turn - d) / (2 * math.pi))      # whole turns from the IMU (a few % off at most)
    if abs(d) < math.pi:
        raise ValueError("less than half a turn")
    return dict(run=os.path.basename(os.path.normpath(run)), turn=math.degrees(d), gyro_z=d / gyro,
                yaw=d / (turn / was["yaw"]))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    M = []
    for r in sorted(a.runs):
        try:
            M.append(measure(r))
            print("{run}: turned {turn:+.1f} deg, gyro x{gyro_z:.4f}, yaw x{yaw:.4f}".format(**M[-1]))
        except (ValueError, OSError, KeyError, IndexError) as e:
            print(f"{r}: left out ({e})")
    if not M:
        sys.exit("no usable run")
    out = {k: round(st.fmean(m[k] for m in M), 5) for k in ("gyro_z", "yaw")}
    off = {k: max(abs(m[k] / out[k] - 1) for m in M) for k in out}
    print(f"mean: gyro x{out['gyro_z']:.4f}, yaw x{out['yaw']:.4f}; worst run off by {100 * off['gyro_z']:.2f}% and {100 * off['yaw']:.2f}%")
    bad = []
    if not (any(m["turn"] > 0 for m in M) and any(m["turn"] < 0 for m in M)):
        bad.append("both directions are needed")
    if max(off.values()) > TOL:
        bad.append(f"the runs disagree by more than {100 * TOL}%")
    if any(abs(v - 1) > 0.05 for v in out.values()):
        bad.append("more than 5% off: something else is wrong")
    if bad:
        sys.exit("NOT written: " + "; ".join(bad))
    if a.out:
        with open(os.path.expanduser(a.out), "w") as f:
            json.dump(dict(out, made=time.strftime("%Y-%m-%d %H:%M:%S"), runs=M), f, indent=1)
        print("written:", a.out)


if __name__ == "__main__":
    main()
