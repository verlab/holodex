#!/usr/bin/env python3
"""Open-loop motion trials of the HoloDex (wifi_test firmware) recorded with OptiTrack ground truth.

  python3 hwlab/run_trials.py --robot <esp ip> --mocap <motive ip> --rb-id 1 --plan calib  --out runs/hwlab/day1
  python3 hwlab/run_trials.py --robot <esp ip> --mocap <motive ip> --rb-id 1 --plan phase1 --out runs/hwlab/day1
  python3 hwlab/run_trials.py ... --plan latency
  python3 hwlab/run_trials.py --list-plans

Each run makes <out>/<plan>_<time>/ with:
  meta.json     arguments, firmware CFG / WIFI replies, NatNet server info, the plan
  trials.jsonl  one line per trial: command, timing, start/end rigid-body pose, step counters, abort reason
  mocap.csv     every frame of the rigid body (host time, frame, x, y, z, yaw, valid, err), Z-up planar
  imu.csv       with --imu: BNO086 samples (host time, ESP32 time [us], G gyro / A accel / Q quaternion, values)
  link.csv      every UDP command and reply (client.py format; STATUS lines carry the step counters)
Then:  python3 hwlab/analyze.py <run dir> [<run dir> ...]

Trials go out and back (+ then -), so the robot stays near its start. Safety: STOP if the rigid body leaves
--bounds (half-width around the arena origin, m), if tracking is lost for > --lost-ms during motion, or on
Ctrl-C. Before a trial whose nominal end is outside the bounds the operator is asked to re-centre the robot.
"""
import argparse
import csv
import json
import math
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "firmware", "wifi_test"))
sys.path.insert(0, HERE)
import client as fw  # noqa: E402  (Link, twist_wheels, WHEEL_ACC, emergency)
from natnet import NatNetClient  # noqa: E402

# ---------------------------------------------------------------------------------------------------------
# Plans: (name, vx, vy, wz, distance [m or rad], ramp). Out-and-back pairs keep the robot in place.

def pair(name, vx, vy, wz, dist, ramp=True, reps=1):
    out = []
    for r in range(reps):
        out.append((f"{name}+_r{r}", vx, vy, wz, dist, ramp))
        out.append((f"{name}-_r{r}", -vx, -vy, -wz, dist, ramp))
    return out


def plan_smoke():
    return (pair("x0.15", 0.15, 0, 0, 0.5) + pair("y0.15", 0, 0.15, 0, 0.5)
            + pair("w0.5", 0, 0, 0.5, math.pi / 2))


def plan_calib():
    # straight runs at low speed -> rigid-body yaw offset; full spins -> rigid-body position offset
    return pair("x0.10", 0.10, 0, 0, 1.0, reps=2) + pair("w0.5", 0, 0, 0.5, 2 * math.pi, reps=1)


def plan_phase1(reps=3):
    p = []
    for v in (0.1, 0.2, 0.3):
        p += pair(f"x{v:.2f}", v, 0, 0, 1.0, reps=reps)
        p += pair(f"y{v:.2f}", 0, v, 0, 1.0, reps=reps)
    for w in (0.3, 0.6, 1.0):
        p += pair(f"w{w:.2f}", 0, 0, w, 2 * math.pi, reps=reps)
    for v in (0.1, 0.2):
        p += pair(f"d{v:.2f}", v / math.sqrt(2), v / math.sqrt(2), 0, 1.0, reps=reps)
    return p


def plan_latency(reps=5):
    # unramped steps: the firmware's own ramp (max_acc) is modelled by analyze.py when fitting the delay
    p = []
    return (pair("step_x0.15", 0.15, 0, 0, 0.3, ramp=False, reps=reps)
            + pair("step_y0.15", 0, 0.15, 0, 0.3, ramp=False, reps=reps))


PLANS = dict(smoke=plan_smoke, calib=plan_calib, phase1=plan_phase1, latency=plan_latency)


# ---------------------------------------------------------------------------------------------------------
class MocapLog:
    def __init__(self, path, rb_id):
        self.rb_id = rb_id
        self.f = open(path, "w", newline="")
        self.w = csv.writer(self.f)
        self.w.writerow(["host_time_s", "frame", "x", "y", "z", "yaw", "valid", "err_m"])
        self.lock = threading.Lock()
        self.buf = []

    def on_frame(self, s):
        if s["id"] != self.rb_id:
            return
        with self.lock:
            self.buf.append((f"{s['t']:.6f}", s["frame"], f"{s['x']:.5f}", f"{s['y']:.5f}", f"{s['z']:.5f}",
                             f"{s['yaw']:.6f}", int(s["valid"]), f"{s['err']:.6f}"))
            if len(self.buf) >= 60:
                self.w.writerows(self.buf); self.buf.clear(); self.f.flush()

    def close(self):
        with self.lock:
            self.w.writerows(self.buf); self.buf.clear()
        self.f.close()


class ImuLog:
    def __init__(self, path):
        self.f = open(path, "w", newline="")
        self.w = csv.writer(self.f)
        self.w.writerow(["host_time_s", "esp_us", "kind", "x", "y", "z", "w"])
        self.n = 0

    def on_imu(self, t, samples):                   # called from the Link's receive thread only
        self.n += len(samples)
        self.w.writerows([f"{t:.6f}", us, k, *v] for k, us, v in samples)
        self.f.flush()

    def close(self):
        self.f.close()


def request(link, cmd, tries=4, timeout=0.3):
    """Request with retries (UDP replies can be lost)."""
    for _ in range(tries):
        r = link.request(cmd, timeout=timeout)
        if r is not None:
            return r
    return None


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Abort(Exception):
    pass


class Runner:
    def __init__(self, a, link, mc):
        self.a, self.link, self.mc = a, link, mc

    def pose(self, window=0.3):
        """Mean valid rigid-body pose over `window` s (yaw averaged on the circle)."""
        xs, ys, cs, ss, n = 0.0, 0.0, 0.0, 0.0, 0
        t_end = time.time() + window
        last_frame = None
        while time.time() < t_end:
            s = self.mc.latest(self.a.rb_id)
            if s and s["valid"] and s["frame"] != last_frame and time.time() - s["t"] < 0.1:
                last_frame = s["frame"]
                xs += s["x"]; ys += s["y"]; cs += math.cos(s["yaw"]); ss += math.sin(s["yaw"]); n += 1
            time.sleep(0.004)
        if n == 0:
            return None
        return (xs / n, ys / n, math.atan2(ss, cs))

    def status_pos(self):
        r = request(self.link, "STATUS")
        if r is None:
            return None
        for tok in r[1].split():
            if tok.startswith("pos="):
                return [int(v) for v in tok[4:].split(",")]
        return None

    def check(self, moving):
        s = self.mc.latest(self.a.rb_id)
        now = time.time()
        if s is None or (moving and (now - s["t"] > self.a.lost_ms / 1e3)):
            raise Abort("mocap lost")
        if moving and not s["valid"]:
            self.invalid_since = self.invalid_since or now
            if now - self.invalid_since > self.a.lost_ms / 1e3:
                raise Abort("rigid body invalid")
        else:
            self.invalid_since = None
        if abs(s["x"] - self.a.cx) > self.a.bounds or abs(s["y"] - self.a.cy) > self.a.bounds:
            raise Abort(f"out of bounds ({s['x']:+.2f}, {s['y']:+.2f})")

    def stream(self, w, seconds, ramp):
        """Send W at --rate Hz: client trapezoid (integral = w * seconds) or an unramped step; STATUS every 4th tick.
        Returns (t_first_send, t_zero_send)."""
        peak = max(abs(x) for x in w) or 1.0
        tr = peak / fw.WHEEL_ACC if ramp else 0.0
        total = seconds + tr  # trapezoid: tr up + (seconds - tr) hold + tr down
        period = 1.0 / self.a.rate
        self.invalid_since = None
        t0 = time.time(); nxt = t0; k = 0
        while True:
            t = time.time() - t0
            if t >= total:
                break
            sc = min(1.0, t / tr, (total - t) / tr) if tr > 0 else 1.0
            self.link.send("W " + " ".join(f"{x * sc:.4f}" for x in w))
            if self.link.nacks:
                raise Abort("firmware NACK (motors disabled?)")
            if k % 4 == 0:
                self.link.send("STATUS")
            self.check(moving=True)
            k += 1; nxt += period
            time.sleep(max(0.0, nxt - time.time()))
        t_zero = time.time()
        self.link.send("W 0 0 0 0")
        return t0, t_zero

    def trial(self, spec, idx, n, fout):
        name, vx, vy, wz, dist, ramp = spec
        speed = math.hypot(vx, vy) if (vx or vy) else abs(wz)
        seconds = dist / speed
        a = self.a
        start = self.pose()
        if start is None:
            raise Abort("no valid mocap before trial")
        # nominal end (planar only) -> bounds check / re-centre prompt
        h = start[2] - math.radians(a.rb_yaw_deg)  # robot heading: the rigid body may be rotated on it
        c, s = math.cos(h), math.sin(h)
        ex = start[0] + (c * vx - s * vy) * seconds
        ey = start[1] + (s * vx + c * vy) * seconds
        margin = a.bounds - 0.15
        if max(abs(ex - a.cx), abs(ey - a.cy), abs(start[0] - a.cx), abs(start[1] - a.cy)) > margin:
            if a.no_prompt:
                raise Abort(f"nominal end ({ex:+.2f}, {ey:+.2f}) outside bounds")
            input(f"[{idx + 1}/{n}] {name}: would end at ({ex:+.2f}, {ey:+.2f}) m, outside the arena. "
                  "Re-centre the robot (any heading), then Enter...")
            start = self.pose()
            if start is None:
                raise Abort("no valid mocap before trial")
        pos0 = self.status_pos()
        w = fw.twist_wheels(vx, vy, wz)
        rec = dict(name=name, idx=idx, vx=vx, vy=vy, wz=wz, dist=dist, seconds=seconds, ramp=ramp,
                   wheel_acc=fw.WHEEL_ACC if ramp else None, w_cmd=w, start=start, steps_before=pos0)
        abort = None
        try:
            rec["t_start"], rec["t_zero"] = self.stream(w, seconds, ramp)
            t_settle = time.time() + a.settle
            while time.time() < t_settle:
                self.check(moving=False)
                time.sleep(0.02)
        except Abort as e:
            abort = str(e)
            fw.emergency(self.link)
        except KeyboardInterrupt:
            fw.emergency(self.link)
            rec["aborted"] = "operator"
            fout.write(json.dumps(rec) + "\n"); fout.flush()
            raise
        rec["end"] = self.pose()
        rec["steps_after"] = self.status_pos()
        rec["aborted"] = abort
        fout.write(json.dumps(rec) + "\n"); fout.flush()
        if rec["end"]:
            (x0, y0, h0), (x1, y1, h1) = start, rec["end"]
            dx, dy = x1 - x0, y1 - y0
            fx = math.cos(h0) * dx + math.sin(h0) * dy
            fy = -math.sin(h0) * dx + math.cos(h0) * dy
            print(f"[{idx + 1}/{n}] {name:14s} {seconds:5.2f} s  rb frame: dx {fx:+.3f} dy {fy:+.3f} m  "
                  f"dyaw {math.degrees(wrap(h1 - h0)):+7.2f} deg" + (f"  ABORT: {abort}" if abort else ""))
        else:
            print(f"[{idx + 1}/{n}] {name}: no end pose" + (f"  ABORT: {abort}" if abort else ""))
        if abort:
            raise Abort(abort)
        # 2026-12-15: a leg that did not move turned the next (return) leg into a move to the other side, where
        # there was no room. Translation legs must cover half the distance in the commanded direction, or stop.
        if vx or vy:
            if not rec["end"]:
                raise Abort("no end pose: cannot confirm the leg moved")
            h = start[2] - math.radians(a.rb_yaw_deg)
            ux, uy = (math.cos(h) * vx - math.sin(h) * vy), (math.sin(h) * vx + math.cos(h) * vy)
            un = math.hypot(ux, uy)
            prog = ((rec["end"][0] - start[0]) * ux + (rec["end"][1] - start[1]) * uy) / un
            if prog < 0.5 * dist:
                raise Abort(f"leg covered {prog:+.2f} m of {dist:.2f} m in the commanded direction: stopping "
                            "before the return leg")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", default="192.168.4.1", help="ESP32 IP / hostname, or the P4 serial port (/dev/ttyACM0)")
    ap.add_argument("--port", type=int, default=4210)
    ap.add_argument("--mocap", help="Motive PC IP")
    ap.add_argument("--rb-id", type=int, default=1, help="Motive rigid body streaming ID")
    ap.add_argument("--up", choices=("y", "z"), default="y", help="Motive streaming up axis")
    ap.add_argument("--multicast", default="239.255.42.99", help="'' = unicast only")
    ap.add_argument("--local", default="0.0.0.0", help="local interface IP for multicast")
    ap.add_argument("--natnet-version", default=None, help="force e.g. 3.1 if the handshake fails")
    ap.add_argument("--plan", default="smoke", choices=sorted(PLANS))
    ap.add_argument("--reps", type=int, default=None, help="override repetitions (phase1, latency)")
    ap.add_argument("--pair", default=None, metavar="AXIS,SPEED,DIST",
                    help="instead of --plan: + then - along x, y [m/s, m] or w [rad/s, rad], --reps times (e.g. y,0.35,1.2)")
    ap.add_argument("--step", action="store_true", help="--pair without the client ramp: the firmware ramps at max_acc")
    ap.add_argument("--max-acc", type=int, default=None, metavar="HZ_PER_S",
                    help="set the firmware step acceleration for this run (ACC, firmware >= 1.3.3), restored at the end")
    ap.add_argument("--only", default=None, help="comma list of trial-name prefixes to keep (e.g. y0.30,w1.00)")
    ap.add_argument("--out", default="runs/hwlab")
    ap.add_argument("--rate", type=float, default=25.0, help="command rate [Hz]")
    ap.add_argument("--bounds", type=float, default=2.0, help="arena half-width around (cx, cy) [m]")
    ap.add_argument("--rb-yaw-deg", type=float, default=0.0,
                    help="rigid-body yaw minus robot heading, as in analyze.py (only for the arena check before each trial)")
    ap.add_argument("--cx", type=float, default=0.0)
    ap.add_argument("--cy", type=float, default=0.0)
    ap.add_argument("--lost-ms", type=float, default=250.0)
    ap.add_argument("--settle", type=float, default=1.0, help="wait after the zero command [s]")
    ap.add_argument("--pause", type=float, default=0.5, help="extra pause between trials [s]")
    ap.add_argument("--no-prompt", action="store_true", help="never wait for the operator (abort instead)")
    ap.add_argument("--no-enable", action="store_true", help="don't send ENABLE/DISABLE")
    ap.add_argument("--flip-vy", action="store_true")
    ap.add_argument("--radius", type=float, default=fw.R_WHEEL,
                    help="wheel radius [m] = measured diameter / 2. An error here looks exactly like slip")
    ap.add_argument("--imu", action="store_true", help="record the BNO086 too (firmware >= 1.3)")
    ap.add_argument("--list-plans", action="store_true")
    a = ap.parse_args()

    def build(name):
        fn = PLANS[name]
        return fn(a.reps) if (a.reps and name in ("phase1", "latency")) else fn()

    if a.list_plans:
        for k in sorted(PLANS):
            p = build(k)
            t = sum(d / (math.hypot(vx, vy) if (vx or vy) else abs(wz)) + 3.0 for _, vx, vy, wz, d, _ in p)
            print(f"{k:8s} {len(p):3d} trials  ~{t / 60:.1f} min motion+settle: " + ", ".join(x[0] for x in p[:6])
                  + (" ..." if len(p) > 6 else ""))
        return 0
    if not a.mocap:
        ap.error("--mocap is required")
    fw.FLIP_VY, fw.R_WHEEL = a.flip_vy, a.radius
    print(f"[cfg] wheel radius {a.radius:.4f} m (diameter {200 * a.radius:.1f} cm)")
    acc0 = None
    if a.pair:
        ax, v, d = a.pair.split(",")
        v, d = float(v), float(d)
        if ax not in "xyw" or v <= 0 or d <= 0 or v > (fw.MAX_W if ax == "w" else fw.MAX_V):
            ap.error(f"--pair: axis x, y or w, positive values, up to {fw.MAX_V} m/s or {fw.MAX_W} rad/s")
        name = f"{ax}{v:.2f}" + (f"_acc{a.max_acc}" if a.max_acc else "") + ("_step" if a.step else "")
        plan, a.plan = pair(name, *[v * (ax == k) for k in "xyw"], d, ramp=not a.step, reps=a.reps or 1), "pair"
    else:
        plan = build(a.plan)
    if a.only:
        keep = tuple(a.only.split(","))
        plan = [p for p in plan if p[0].startswith(keep)]

    run = os.path.join(a.out, time.strftime(f"{a.plan}_%Y%m%d_%H%M%S"))
    os.makedirs(run, exist_ok=False)
    mlog = MocapLog(os.path.join(run, "mocap.csv"), a.rb_id)
    ver = tuple(int(v) for v in a.natnet_version.split(".")) if a.natnet_version else None
    mc = NatNetClient(a.mocap, a.local, a.multicast or None, up=a.up, version=ver, on_frame=mlog.on_frame)
    info = mc.connect()
    link = fw.Link(a.robot, a.port, os.path.join(run, "link.csv"))
    meta = dict(args=vars(a), plan=plan, natnet=info, t=time.time())
    rc, ilog = 0, None
    try:
        print(f"[natnet] {info}")
        t_wait = time.time() + 3
        while mc.latest(a.rb_id) is None and time.time() < t_wait:
            time.sleep(0.05)
        if mc.latest(a.rb_id) is None:
            raise Abort(f"no frames for rigid body {a.rb_id} (seen ids: {mc.ids()}, frames {mc.n_frames}, "
                        f"bad {mc.n_bad})")
        for cmd in ("CFG", "WIFI SHOW", "STATUS"):
            r = request(link, cmd)
            meta[cmd.split()[0].lower()] = r[1] if r else None
            print(f"[esp] {r[1] if r else cmd + ': no reply'}")
        if meta["cfg"] is None:
            raise Abort("robot not answering")
        if a.imu:
            ilog = ImuLog(os.path.join(run, "imu.csv"))
            link.on_imu = ilog.on_imu
            r = request(link, "IMU ON")
            meta["imu"] = r[1] if r else None
            if r is None or "ok=1" not in r[1]:
                raise Abort(f"IMU not answering ({meta['imu']}); see client.py imu, or run without --imu")
            time.sleep(0.5)
            if not ilog.n:
                raise Abort("IMU answers but sends no samples")
        with open(os.path.join(run, "meta.json"), "w") as f:
            json.dump(meta, f, indent=1)
        if a.max_acc:
            acc0 = int(meta["cfg"].split("max_acc=")[1].split()[0])
            r = request(link, f"ACC {a.max_acc}")
            if r is None or not r[1].startswith("ACK"):
                raise Abort(f"ACC failed: {r} (firmware older than 1.3.3?)")
            meta["max_acc_run"], meta["max_acc_nvs"] = a.max_acc, acc0
            with open(os.path.join(run, "meta.json"), "w") as f:
                json.dump(meta, f, indent=1)
            print(f"[esp] {r[1]} (was {acc0})")
        if not a.no_enable:
            r = request(link, "ENABLE")
            if r is None or not r[1].startswith("ACK"):
                raise Abort(f"ENABLE failed: {r}")
        runner = Runner(a, link, mc)
        print(f"[run] {run}: {len(plan)} trials")
        with open(os.path.join(run, "trials.jsonl"), "w") as fout:
            for i, spec in enumerate(plan):
                runner.trial(spec, i, len(plan), fout)
                time.sleep(a.pause)
        print("[run] done")
    except Abort as e:
        print(f"[run] ABORTED: {e}")
        rc = 1
    except KeyboardInterrupt:
        print("\n[run] interrupted")
        rc = 1
    finally:
        fw.emergency(link)
        if not a.no_enable:
            request(link, "DISABLE")
        if a.max_acc and acc0:
            r = request(link, f"ACC {acc0}")
            print(f"[esp] {r[1] if r else 'ACC restore: no reply (reboot restores it)'}")
        if ilog:
            request(link, "IMU OFF")
        link.close()
        if ilog:
            ilog.close()
            print(f"[imu] {ilog.n} samples")
        mc.close()
        mlog.close()
        print(f"[run] logs in {run}")
    return rc


if __name__ == "__main__":
    sys.exit(main())
