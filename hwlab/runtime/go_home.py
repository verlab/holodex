#!/usr/bin/env python3
"""Drives the robot back to the start mark between two runs, on the OptiTrack alone (no IMU, no controller under test).

  python -m hwlab.runtime.go_home --calib ~/holodex_runs/calib_mocap.json --dry-run    # only says how far the mark is
  python -m hwlab.runtime.go_home --calib ~/holodex_runs/calib_mocap.json              # operator at the switch

Straight line to the mark at up to 0.12 m/s while turning to its heading, then stops, measures at rest and corrects again
if needed. Refuses to start more than 0.8 m or 45 deg away (put it back by hand). Stops the motors if the OptiTrack is lost
for 0.25 s, the P4 for 0.3 s, the robot gets 0.15 m farther than it started, or after 30 s.
Exit code 0 = on the mark (1.5 cm, 1 deg), 2 = not: place it by hand."""
import argparse
import json
import math
import os
import signal
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", ".."))
from hwlab.runtime import simstub, sources  # noqa: E402

DT, V_MAX, W_MAX, ACC, KP = 0.02, 0.12, 0.4, 0.3, 1.5     # [s], [m/s], [rad/s], [m/s^2] (and rad/s^2 x3), [1/s]
FAR, FAR_DEG, WORSE, LOST_S, TIMEOUT = 0.8, 45.0, 0.15, 0.25, 30.0
AIM, OK = (0.007, math.radians(0.5)), (0.015, math.radians(1.0))       # stop driving / accept, measured at rest


class Abort(Exception):
    pass


def error(p, mark):
    """Mark seen from the robot: (ahead, left) [m], heading to turn [rad]"""
    dx, dy, c, s = mark[0] - p["x"], mark[1] - p["y"], math.cos(p["yaw"]), math.sin(p["yaw"])
    return c * dx + s * dy, -s * dx + c * dy, math.remainder(mark[2] - p["yaw"], 2 * math.pi)


def drive(pose, send, mark, alive=lambda: True, clock=time.time, sleep=time.sleep):
    """pose() -> dict(t, x, y, yaw, valid) in Motive's floor frame; send(wheel speeds FL FR RL RR). -> error at rest"""
    good = lambda e, tol: math.hypot(e[0], e[1]) < tol[0] and abs(e[2]) < tol[1]  # noqa: E731
    t0, v, last, first, rest_t = clock(), [0.0] * 3, None, None, None
    try:
        while True:
            now, p = clock(), pose()
            if p and p["valid"]:
                last = p
            if last is None or now - last["t"] > LOST_S:
                raise Abort("OptiTrack lost")
            if not alive():
                raise Abort("P4 silent or Ctrl-C")
            e = error(last, mark)
            d = math.hypot(e[0], e[1])
            if first is None:
                first = d
                if d > FAR or abs(e[2]) > math.radians(FAR_DEG):
                    raise Abort(f"too far: {100 * d:.0f} cm, {math.degrees(e[2]):+.0f} deg")
            if d > first + WORSE:
                raise Abort("moving away from the mark")
            if now - t0 > TIMEOUT:
                raise Abort("timeout")
            if rest_t is None and good(e, AIM):
                rest_t = now
            if rest_t is not None:                          # stand still, then judge
                goal = [0.0] * 3
                if now - rest_t > 0.8:
                    if good(e, OK):
                        return e
                    rest_t = None
            else:
                k = min(KP, V_MAX / max(d, 1e-9))
                goal = [k * e[0], k * e[1], max(-W_MAX, min(W_MAX, KP * e[2]))]
            v = [a + max(-m * DT, min(m * DT, g - a)) for a, g, m in zip(v, goal, (ACC, ACC, 3 * ACC))]
            send([sum(a * b for a, b in zip(row, v)) for row in simstub.IK])
            sleep(DT)
    finally:
        send([0.0] * 4)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--calib", required=True)
    ap.add_argument("--port", default="/dev/holodex-p4")
    ap.add_argument("--mocap", default="150.164.212.163")
    ap.add_argument("--rb-id", type=int, default=1)
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--out", default=os.path.expanduser("~/holodex_runs/home"))
    a = ap.parse_args()
    with open(os.path.expanduser(a.calib)) as f:
        cal = json.load(f)
    if cal["rb_id"] != a.rb_id:
        ap.error(f"{a.calib} is for rigid body {cal['rb_id']}")
    stop = dict(flag=False)
    for sg in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sg, lambda *_: stop.update(flag=True))
    os.makedirs(a.out, exist_ok=True)
    mocap = p4 = None
    enabled, rc = False, 2
    try:
        mocap = sources.MocapOdom(a.mocap, a.rb_id, cal["rb_yaw_deg"], rb_offset=tuple(cal["rb_offset"]))
        mocap.start()
        if cal.get("rb_ref") != (mocap.fit.ref or {}).get("made"):
            raise Abort("the calibration is for another marker pattern: repeat calib_mocap.py")
        x, y, h = mocap.origin
        e = error(dict(x=x, y=y, yaw=h), cal["mark"])
        say = lambda e: f"{100 * math.hypot(e[0], e[1]):.1f} cm, {math.degrees(e[2]):+.1f} deg"  # noqa: E731
        print(f"[home] mark {say(e)} away")
        if math.hypot(e[0], e[1]) < OK[0] and abs(e[2]) < OK[1]:
            rc = 0
        elif not a.dry_run:
            if math.hypot(e[0], e[1]) > FAR or abs(e[2]) > math.radians(FAR_DEG):
                raise Abort("too far")
            p4 = sources.P4(a.port, os.path.join(a.out, time.strftime("%Y%m%d_%H%M%S") + "_link.csv"), False)
            r = p4.request(f"ACC {sources.FW_MAX_ACC}")
            if r is None or not r.startswith("ACK"):
                raise Abort(f"ACC refused: {r}")
            enabled = True                                  # even if the answer is lost: STOP + DISABLE at the end
            if p4.request("ENABLE") is None:
                raise Abort("ENABLE not acknowledged")

            def alive():
                p4.poll_status()
                return not stop["flag"] and time.time() - p4.last_reply_t < 0.3
            e = drive(mocap.raw, lambda w: p4.send("W " + " ".join(f"{q:.4f}" for q in sources.wheels_to_fw(w))), cal["mark"], alive)
            print(f"[home] on the mark: {say(e)}")
            rc = 0
    except (Abort, RuntimeError) as err:
        print(f"[home] STOPPED: {err}. Place the robot by hand.")
    finally:
        if p4:
            if enabled:
                for c in ("STOP", "DISABLE"):
                    if p4.request(c) is None:
                        print(f"[!!] {c} not acknowledged: CUT THE POWER")
            p4.close()
        if mocap:
            mocap.close()
    return rc


if __name__ == "__main__":
    sys.exit(main())
