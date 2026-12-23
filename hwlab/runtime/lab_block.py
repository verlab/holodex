#!/usr/bin/env python3
"""Runs one block of the lab protocol (docs/protocolo_lab.md): the controllers in a fixed, shuffled order, one run.py each.

  python -m hwlab.runtime.lab_block A --list                    # the order, nothing else
  python -m hwlab.runtime.lab_block A --calib ~/holodex_runs/calib_mocap.json
  python -m hwlab.runtime.lab_block B --floor eva --calib ...   # --floor names the floor in the run's folder
  python -m hwlab.runtime.lab_block A --from 7 --calib ...      # go on from run 7

Before every run it waits for Enter (robot back on the mark); run.py then asks again before ENABLE. A run that aborts is
kept and is NOT repeated by itself: it is a result. Blocks: imu (open loop, 3 turns on the spot each way: gives the IMU scale,
see imu_scale.py; every other block but gauge then needs --imu-scale), gauge (open loop, measures the floor), A (IMU delay), B (floor),
G (real GICP in the loop, OptiTrack as truth,
everything recorded; a new, empty GICP map before every run; needs "source /opt/ros/humble/setup.bash" first),
C (false odometry drift), D (weight on one side, without kf2). kf2, the Kalman tuned on slippery floors, runs only in B."""
import argparse
import os
import random
import shlex
import subprocess
import sys

M = os.path.expanduser("~/holodex_models/runs")
KF = {"kf4": "kf4", "kf2": "kf2", "s23": "kf", "s25": "kf2"}      # each student with the Kalman it was trained on
LAP = "4:0.25,0,0;4:0,0.25,0;4:-0.25,0,0;4:0,-0.25,0"
TURN = {"ccw": "2:0,0,0;37.7:0,0,0.5;4:0,0,0", "cw": "2:0,0,0;37.7:0,0,-0.5;4:0,0,0"}   # block imu: 3 turns
BIAS = ("0.05,0", "0,0.05", "-0.05,0", "0,-0.05", "0.035,0.035")  # block C: one direction per round, the same for all


def runs(block, reps, floor):
    """-> [(tag, controller, laps, extra arguments)]: every round has each condition once, in a new order (fixed seed)"""
    if block == "imu":
        return [(f"imu_{d}_r{r + 1}", "ik", 0, ()) for r in range(reps) for d in TURN]
    conds = dict(gauge=[("ik", ())], B=[(c, ()) for c in ("ik", "kf4", "kf2", "s23", "s25")], C=[(c, ()) for c in ("kf4", "s23", "s25")],
                 A=[("ik", ())] + [(c, x) for c in ("kf4", "s23", "s25") for x in ((), ("--imu-batch",))])
    conds["D"], conds["G"] = [x for x in conds["B"] if x[0] != "kf2"], conds["C"]   # kf2: only the floor question
    rng, out = random.Random("holodex " + block + floor), []
    for r in range(reps):
        cs = list(conds[block])
        rng.shuffle(cs)
        for c, x in cs:
            x = x + ("--odom-bias=" + BIAS[r % len(BIAS)],) if block == "C" else x
            mode = "_batch" if "--imu-batch" in x else ""
            out.append((f"sq{block}_{floor}_{c}{mode}_r{r + 1}", c, 3 if block == "A" else 1, x))
    return out


def command(tag, c, laps, extra, a):
    plan = TURN[tag.split("_")[1]] if a.block == "imu" else "1:0,0,0;" + ";".join([LAP] * laps) + ";4:0,0,0"
    cmd = [sys.executable, "-m", "hwlab.runtime.run", "--controller", dict(ik="ik", kf4="kf", kf2="kf").get(c, "student"),
           *(("--odom", "gicp", "--truth", "optitrack", "--record") if a.block == "G" else ("--odom", "optitrack")), "--rb-id", str(a.rb_id), "--bounds", str(a.bounds or (2.1 if a.block in "CG" else 1.9)), "--plan", plan, "--tag", tag, *extra]
    if c in KF:
        cmd += ["--kf", f"{M}/classical/{KF[c]}.pt"]
    if c.startswith("s"):
        cmd += ["--ckpt", f"{M}/{c}/last.pt"]
    if a.imu_scale and a.block != "imu":                          # the scale is measured on the raw IMU
        cmd += ["--imu-scale", a.imu_scale]
    return cmd + (["--calib", a.calib] if a.calib else [])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("block", choices=("imu", "gauge", "A", "B", "G", "C", "D"))
    ap.add_argument("--floor", default="lab")
    ap.add_argument("--reps", type=int, default=0, help="rounds; default 5 (gauge: 3, imu: 2)")
    ap.add_argument("--from", dest="first", type=int, default=1)
    ap.add_argument("--calib", default="")
    ap.add_argument("--imu-scale", default="", help="imu_scale.py's json, the same for every controller")
    ap.add_argument("--rb-id", type=int, default=1)
    ap.add_argument("--bounds", type=float, default=0.0, help="[m] default 1.9; blocks G and C 2.1 (the students stray up to 50 cm in sim)")
    ap.add_argument("--auto-home", action="store_true", help="after Enter the robot drives itself back to the mark (go_home.py)")
    ap.add_argument("--list", action="store_true")
    a = ap.parse_args()
    R = runs(a.block, a.reps or dict(gauge=3, imu=2).get(a.block, 5), a.floor)
    if a.list:
        for i, r in enumerate(R, 1):
            print(f"{i:3d} {r[0]:32s} {shlex.join(command(*r, a)[1:])}")
        return
    if not a.calib:
        ap.error("--calib is needed to run")
    if not a.imu_scale and a.block not in ("imu", "gauge"):
        ap.error("--imu-scale is needed to run: the predictions are for a corrected IMU (block imu, then imu_scale.py)")
    for i, r in enumerate(R[a.first - 1:], a.first):
        ask = "THE ROBOT WILL DRIVE BACK TO THE MARK. Floor free, hand on the switch?" if a.auto_home else "robot on the mark, floor free?"
        if input(f"\n[{i}/{len(R)}] {r[0]}: {ask} Enter = go on, q = stop: ").strip().lower() == "q":
            return print(f"to go on later: --from {i}")
        if a.auto_home and subprocess.run([sys.executable, "-m", "hwlab.runtime.go_home", "--calib", a.calib, "--rb-id", str(a.rb_id)]).returncode:
            if input("put the robot on the mark by hand. Enter = go on, q = stop: ").strip().lower() == "q":
                return print(f"to go on later: --from {i}")
        if a.block == "G" and subprocess.run(["bash", os.path.join(os.path.dirname(os.path.abspath(__file__)), "gicp_up.sh")]).returncode:
            return print(f"GICP not up: nothing was run. Fix it and go on with --from {i}")
        rc = subprocess.run(command(*r, a)).returncode
        print(f"[{i}/{len(R)}] {r[0]}: " + ("ok" if rc == 0 else f"ABORTED or refused (code {rc}): write down why"))


if __name__ == "__main__":
    main()
