"""OptiTrack <-> real robot: turns runs of the runtime into ~/holodex_runs/calib_mocap.json, used by run.py --calib.

Repeat it whenever the rigid body is created again in Motive, a marker moves, or Motive is recalibrated. Robot on the
start mark (tape on the floor: where the robot's centre is and where it points), open loop:
  R="python -m hwlab.runtime.run --controller ik --odom none --truth optitrack --rb-id 1"
  $R --bounds 0.9 --tag calfwd  --plan "1:0,0,0;3:0.15,0,0;1.5:0,0,0"          # straight ahead
  $R --bounds 0.9 --tag calspin --plan "1:0,0,0;12.566:0,0,-0.5;1.5:0,0,0"     # one turn in place
  python -m hwlab.runtime.calib_mocap --fwd <run> --spin <run> --tape-mm <distance measured on the floor>

What it finds:
  rb_yaw_deg  robot heading = rigid body yaw - this (direction it really moves when told to go ahead)
  rb_offset   where the rigid body's pivot is seen from the robot's centre of rotation [m], robot axes (needs --spin)
  mark        the start mark in Motive's floor frame (x, y, heading): run.py tells how far from it every run starts
  tape        distance by tape / by OptiTrack: the real-world scale. More than 1% off: recalibrate Motive (wand)
Standard library only."""
import argparse
import json
import math
import os
import statistics as st
import sys
import time


def load(run):
    run = os.path.expanduser(run)
    with open(os.path.join(run, "meta.json")) as f:
        meta = json.load(f)
    with open(os.path.join(run, "steps.jsonl")) as f:
        rows = [json.loads(line) for line in f]
    if meta["args"].get("calib") or not meta.get("truth_origin"):
        raise SystemExit(f"{run}: needs --truth optitrack and no --calib")
    P, last = [], None
    for r in rows:
        t = r.get("truth")
        if t and t["valid"] and t["t"] != last:
            P.append((r["t"], t["x"], t["y"], t["yaw"], r["cmd"]))
            last = t["t"]
    if len(P) < 100:
        raise SystemExit(f"{run}: only {len(P)} OptiTrack poses")
    return meta, P


def rot(a, x, y):
    return math.cos(a) * x - math.sin(a) * y, math.sin(a) * x + math.cos(a) * y


def forward(P):
    """-> (distance [m], direction - mean yaw [rad], yaw change [rad], max sideways [m])"""
    mov = [p for p in P if any(p[4])]
    a, b = [p for p in P if p[0] < mov[0][0]], [p for p in P if p[0] > mov[-1][0] + 0.5]
    if len(a) < 10 or len(b) < 10:
        raise SystemExit("forward run: needs 1 s at rest before and 1.5 s after")
    m = [[st.mean(q[i] for q in s) for i in (1, 2, 3)] for s in (a, b)]
    dx, dy = m[1][0] - m[0][0], m[1][1] - m[0][1]
    d = math.hypot(dx, dy)
    side = max(abs(-dy * (p[1] - m[0][0]) + dx * (p[2] - m[0][1])) / d for p in mov)
    return d, math.atan2(dy, dx) - (m[0][2] + m[1][2]) / 2, m[1][2] - m[0][2], side


def spin(P):
    """p = c + R(yaw) o, least squares -> (o in the run's body axes, rms [m], turned [rad])"""
    q = [p for p in P if any(p[4])]
    n = len(q)
    C, S = [math.cos(p[3]) for p in q], [math.sin(p[3]) for p in q]
    X, Y = [p[1] for p in q], [p[2] for p in q]
    mc, ms, mx, my = sum(C) / n, sum(S) / n, sum(X) / n, sum(Y) / n      # c eliminated by centring
    den = sum((c - mc) ** 2 + (s - ms) ** 2 for c, s in zip(C, S))
    ox = sum((c - mc) * (x - mx) + (s - ms) * (y - my) for c, s, x, y in zip(C, S, X, Y)) / den
    oy = sum((c - mc) * (y - my) - (s - ms) * (x - mx) for c, s, x, y in zip(C, S, X, Y)) / den
    cx, cy = mx - (mc * ox - ms * oy), my - (ms * ox + mc * oy)
    rms = math.sqrt(sum((x - cx - c * ox + s * oy) ** 2 + (y - cy - s * ox - c * oy) ** 2
                        for c, s, x, y in zip(C, S, X, Y)) / n)
    turned = sum(math.remainder(b[3] - a[3], 2 * math.pi) for a, b in zip(q, q[1:]))
    return (ox, oy), rms, turned


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fwd", required=True)
    ap.add_argument("--spin", default="")
    ap.add_argument("--tape-mm", type=float, default=0.0)
    ap.add_argument("--out", default=os.path.expanduser("~/holodex_runs/calib_mocap.json"))
    a = ap.parse_args()
    meta, P = load(a.fwd)
    d, phi, dyaw, side = forward(P)
    off_run = math.radians(meta["args"]["rb_yaw_deg"])
    off = math.remainder(off_run - phi, 2 * math.pi)
    print(f"forward: {1e3 * d:.1f} mm, yaw change {math.degrees(dyaw):+.2f} deg, sideways {1e3 * side:.1f} mm -> "
          f"rb_yaw_deg {math.degrees(off):+.2f}")
    if d < 0.3 or abs(dyaw) > math.radians(2):
        raise SystemExit("NOT saved: the forward run must go at least 0.3 m and turn less than 2 deg")
    cal = dict(made=time.strftime("%Y-%m-%d %H:%M:%S"), rb_id=meta["args"]["rb_id"],
               rb_ref=(meta.get("rb_ref") or {}).get("made"), rb_yaw_deg=math.degrees(off),
               rb_offset=[0.0, 0.0], offset_measured=False, fwd=os.path.basename(os.path.normpath(a.fwd)), fwd_mm=1e3 * d)
    if a.spin:
        ms, Q = load(a.spin)
        o, rms, turned = spin(Q)
        print(f"spin: turned {math.degrees(turned):+.1f} deg, circle fit rms {1e3 * rms:.1f} mm")
        if abs(turned) < math.radians(180):
            raise SystemExit("NOT saved: the spin must be at least half a turn")
        if rms > 0.02:
            print("WARNING: the robot drifted while turning; the offset is only good to about that rms")
        o = rot(off - math.radians(ms["args"]["rb_yaw_deg"]), *o)
        cal.update(rb_offset=list(o), offset_measured=True, spin=os.path.basename(os.path.normpath(a.spin)), spin_rms_mm=1e3 * rms)
        print(f"rb_offset: pivot {1e3 * o[0]:+.1f} mm ahead, {1e3 * o[1]:+.1f} mm left of the centre of rotation")
    x, y, h = meta["truth_origin"]
    h += off_run - off
    ox, oy = rot(h, *cal["rb_offset"])
    cal["mark"] = [x - ox, y - oy, math.remainder(h, 2 * math.pi)]
    print(f"start mark in Motive's floor frame: x {cal['mark'][0]:+.3f} y {cal['mark'][1]:+.3f} m, heading {math.degrees(cal['mark'][2]):+.1f} deg")
    if a.tape_mm:
        k = a.tape_mm / (1e3 * d)
        cal.update(tape_mm=a.tape_mm, scale=k)
        print(f"tape {a.tape_mm:.0f} mm / OptiTrack {1e3 * d:.1f} mm = {k:.4f}" + ("" if abs(k - 1) < 0.01 else "  <-- MORE THAN 1%: check the tape, then recalibrate Motive"))
    with open(a.out, "w") as f:
        json.dump(cal, f, indent=1)
    os.sync()
    print("[calib]", a.out)


if __name__ == "__main__":
    sys.exit(main())
