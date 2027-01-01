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
H (no odometry at all, only wheels and IMU; OptiTrack as truth), C (false odometry drift), D (weight on one side, without kf2). kf2, the Kalman tuned on slippery floors, runs only in B.
Optional, after all the others: slip (THE ROBOT MOVES 1.5 m left, back, 1.5 m forward, back: measures the floor, floor_slip.py) and
F (kf4 as it is, starting from the slip measured on this floor, and from the one measured on the other floor; 1.5 m left and back):
  python -m hwlab.runtime.lab_block slip --floor lab --calib ... --imu-scale ...         # and again with --floor eva on the mat
  python -m hwlab.runtime.lab_block F --floor eva --slip-own ~/holodex_runs/*_slip_eva_r*/floor_slip.json \\
      --slip-other ~/holodex_runs/*_slip_lab_r*/floor_slip.json --calib ... --imu-scale ...     # round n uses the n-th file"""
import argparse
import os
import random
import shlex
import subprocess
import sys

M = os.path.expanduser("~/holodex_models/runs")
KF = {"kf4": "kf4", "kf2": "kf2", "kf0": "kf", "s23": "kf", "s25": "kf2", "s28": "kf4"}      # each student with the Kalman it was trained on
LAP = "4:0.25,0,0;4:0,0.25,0;4:-0.25,0,0;4:0,-0.25,0"
TURN = {"ccw": "2:0,0,0;37.7:0,0,0.5;4:0,0,0", "cw": "2:0,0,0;37.7:0,0,-0.5;4:0,0,0"}   # block imu: 3 turns
STRAFE = "1:0,0,0;6:0,0.25,0;6:0,-0.25,0;4:0,0,0"                        # block F
BIAS = ("0.05,0", "0,0.05", "-0.05,0", "0,-0.05", "0.035,0.035")  # block C: one direction per round, the same for all


def runs(block, reps, floor):
    """-> [(tag, controller, laps, extra arguments)]: every round has each condition once, in a new order (fixed seed)"""
    if block == "imu":
        return [(f"imu_{d}_r{r + 1}", "ik", 0, ()) for r in range(reps) for d in TURN]
    if block == "slip":
        return [(f"slip_{floor}_r{r + 1}", "kf4", 0, ("--measure-floor", floor, "--measure-back")) for r in range(reps)]
    conds = dict(gauge=[("ik", ())], B=[(c, ()) for c in ("ik", "kf4", "kf2", "s23", "s25")], C=[(c, ()) for c in ("kf4", "s23", "s25")],
                 A=[("ik", ())] + [(c, x) for c in ("kf4", "s23", "s25") for x in ((), ("--imu-batch",))] + [("kf0", ("--imu-batch",))])   # kf0: s23's Kalman, tuned without delays
    conds["F"] = [("kf4", ()), ("kf4", ("--slip", "own")), ("kf4", ("--slip", "other"))]
    conds["D"], conds["G"] = [x for x in conds["B"] if x[0] != "kf2"], conds["C"] + [("s28", ())]   # kf2: only the floor question; s28: only GICP
    conds["H"] = [(c, ()) for c in ("kf4", "s28", "kf0", "s23")]                     # two Kalman filters, each with the student built on it
    rng, out = random.Random("holodex " + block + floor), []
    for r in range(reps):
        cs = list(conds[block])
        rng.shuffle(cs)
        for c, x in cs:
            x = x + ("--odom-bias=" + BIAS[r % len(BIAS)],) if block == "C" else x
            mode = "_batch" if "--imu-batch" in x else "_cal-" + x[1] if "--slip" in x else ""
            out.append((f"sq{block}_{floor}_{c}{mode}_r{r + 1}", c, 3 if block == "A" else 1, x))
    return out


def command(tag, c, laps, extra, a):
    if "--slip" in extra:                                         # own / other -> the file of this round
        F = a.slip_own if extra[1] == "own" else a.slip_other
        extra = ("--slip", F[(int(tag.rsplit("_r", 1)[1]) - 1) % len(F)] if F else f"<--slip-{extra[1]}>")
    plan = STRAFE if a.block == "F" else TURN[tag.split("_")[1]] if a.block == "imu" else "1:0,0,0;" + ";".join([LAP] * laps) + ";4:0,0,0"
    cmd = [sys.executable, "-m", "hwlab.runtime.run", "--controller", dict(ik="ik", kf4="kf", kf2="kf", kf0="kf").get(c, "student"),
           *(("--odom", "gicp", "--truth", "optitrack", "--record") if a.block == "G" else ("--odom", "none", "--truth", "optitrack") if a.block == "H" else ("--odom", "optitrack")), "--rb-id", str(a.rb_id), "--bounds", str(a.bounds or (2.1 if a.block in "CGH" else 1.9)), *(() if a.block == "slip" else ("--plan", plan)), "--tag", tag, *extra]
    if c in KF:
        cmd += ["--kf", f"{M}/classical/{KF[c]}.pt"]
    if c.startswith("s"):
        cmd += ["--ckpt", f"{M}/{c}/last.pt"]
    if a.imu_scale and a.block != "imu":                          # the scale is measured on the raw IMU
        cmd += ["--imu-scale", a.imu_scale]
    return cmd + (["--calib", a.calib] if a.calib else [])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("block", choices=("imu", "gauge", "A", "B", "G", "H", "C", "D", "slip", "F"))
    ap.add_argument("--floor", default="lab")
    ap.add_argument("--reps", type=int, default=0, help="rounds; default 5 (gauge and slip: 3, imu: 2)")
    ap.add_argument("--from", dest="first", type=int, default=1)
    ap.add_argument("--calib", default="")
    ap.add_argument("--imu-scale", default="", help="imu_scale.py's json, the same for every controller")
    ap.add_argument("--rb-id", type=int, default=1)
    ap.add_argument("--bounds", type=float, default=0.0, help="[m] default 1.9; blocks G, H and C 2.1 (the students stray up to 50 cm in sim)")
    ap.add_argument("--slip-own", nargs="+", default=[], help="block F: floor_slip.json files measured on this floor")
    ap.add_argument("--slip-other", nargs="+", default=[], help="block F: floor_slip.json files measured on the other floor")
    ap.add_argument("--auto-home", action="store_true", help="after Enter the robot drives itself back to the mark (go_home.py)")
    ap.add_argument("--list", action="store_true")
    a = ap.parse_args()
    R = runs(a.block, a.reps or dict(gauge=3, imu=2, slip=3).get(a.block, 5), a.floor)
    if a.block == "F":
        from hwlab.runtime import floor_slip
        for files, own in ((a.slip_own, True), (a.slip_other, False)):
            for x in files:
                fl = floor_slip.load(x)["floor"]
                if (fl == a.floor) != own:
                    ap.error(f"{x} was measured on '{fl}': wrong for --slip-{'own' if own else 'other'} with --floor {a.floor}")
    if a.list:
        for i, r in enumerate(R, 1):
            print(f"{i:3d} {r[0]:32s} {shlex.join(command(*r, a)[1:])}")
        return
    if not a.calib:
        ap.error("--calib is needed to run")
    if not a.imu_scale and a.block not in ("imu", "gauge"):
        ap.error("--imu-scale is needed to run: the predictions are for a corrected IMU (block imu, then imu_scale.py)")
    if a.block == "F" and not (a.slip_own and a.slip_other):
        ap.error("block F needs --slip-own and --slip-other (block slip, on each floor)")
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
