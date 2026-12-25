#!/usr/bin/env python3
"""Checks of the floor calibration of the runtime (floor_slip.py), with no robot, no network and no Genesis. The robot here
is a few lines of arithmetic with a known slip: it checks the code, it says nothing about real or simulated floors.

  python -m hwlab.runtime.floor_slip_check --kf ~/holodex_models/runs/classical/kf4.pt [--loop]

  measure   the sequence of observations and odometry seen by sim/genesis/rl/floor_cal.calibrate, fed to the runtime's filter
            and Meter: same estimate?
  start     a run started from an estimate: the runtime's filter vs classical.Strong set as odom_stress.cal_all does
  refuse    lost pose, jump, disagreeing strafes, not a number, out of range, refused file: all rejected
  --loop    run.py itself, in real time (~1 min), with a fake P4 and fake odometry: maneuver, a run with --slip, one without,
            operator says no, pose lost for good (GICP + OptiTrack as truth: aborts after 8 s), pose lost for 2 s (refused)"""
import argparse
import builtins
import functools
import glob
import json
import math
import os
import sys
import tempfile
import time
from types import SimpleNamespace as NS

import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", ".."))
from hwlab.runtime import core, floor_slip, simstub, sources  # noqa: E402
import classical  # noqa: E402
import floor_cal  # noqa: E402
from train_student import ODOM_PRESETS  # noqa: E402

JIT = hasattr(torch.jit, "trace")                 # gone in newer torch; the Orange Pi has it (2.14.1)
if not JIT:
    print("NO torch.jit.trace here: only the filter in plain Python is checked, not the compiled one the robot uses")
    core.FastFilter = functools.partial(core.FastFilter, jit=False)
DT, FK = core.CTRL_DT, torch.linalg.pinv(core.IK)


class Plant:
    """What floor_cal.calibrate needs of an environment. eff [n, 2]: true slip efficiency."""

    def __init__(self, eff):
        self.eff, self.n, self.dev = eff, len(eff), torch.device("cpu")
        self.IK, self.cfg, self.cmd = core.IK, NS(ctrl_dt=DT, action_scale=core.W_ACT), torch.zeros(len(eff), 3)

    def reset_idx(self, ar):
        z = lambda k: torch.zeros(self.n, k)  # noqa: E731
        self.w, self.a, self.pose, self.ref, self.tw = z(4), z(4), z(3), z(3), z(3)

    def fit_cmd(self, c):
        return c

    @staticmethod
    def _move(p, v):
        c, s = torch.cos(p[:, 2]), torch.sin(p[:, 2])
        return p + DT * torch.stack([c * v[:, 0] - s * v[:, 1], s * v[:, 0] + c * v[:, 1], v[:, 2]], -1)

    def observe(self):
        e, h = self.pose[:, :2] - self.ref[:, :2], core.wrap(self.pose[:, 2] - self.ref[:, 2])
        c, s = torch.cos(self.pose[:, 2]), torch.sin(self.pose[:, 2])
        z = torch.zeros(self.n, 2)
        obs = torch.cat([self.cmd, z, self.tw[:, 2:], z, z[:, :1] + 9.81, z, z[:, :1] - 9.81, self.w, self.a, h[:, None]], -1)
        priv = torch.zeros(self.n, 19)
        priv[:, 12], priv[:, 13:16] = h, self.tw
        priv[:, 17:19] = torch.stack([c * e[:, 0] + s * e[:, 1], -s * e[:, 0] + c * e[:, 1]], -1)
        return obs, priv

    def step(self, a):
        self.a = a.clamp(-1, 1)
        goal = self.cmd @ self.IK.T + self.cfg.action_scale * self.a
        self.w = self.w + (goal - self.w).clamp(-simstub.MAX_DW * DT, simstub.MAX_DW * DT)
        self.tw = (self.w @ FK.T) * torch.cat([self.eff, torch.full((self.n, 1), 0.8)], -1)
        self.pose, self.ref = self._move(self.pose, self.tw), self._move(self.ref, self.cmd)
        return *self.observe(), None, None, {}


def check_measure(kf):
    eff = torch.tensor([[0.98, 0.92], [0.97, 0.80], [1.0, 0.98], [0.95, 0.62]])
    env, kw, tape = Plant(eff), ODOM_PRESETS["gicp_v2"], []
    f = classical.load(kf, env, kw)
    call = classical.Strong.__call__

    def spy(self, obs, priv, msg=None):
        msg = self.odom(obs, priv, self.nodone)[:, 21:28]
        tape.append((obs.clone(), msg.clone(), int(self.odom.delay)))
        return call(self, obs, priv, msg)
    classical.Strong.__call__ = spy
    try:
        want, _ = floor_cal.calibrate(env, f, kw, 5, floor_slip.SPEC)
    finally:
        classical.Strong.__call__ = call
    worst = 0.0
    for jit in (JIT, False)[not JIT:]:
        for i in range(env.n):
            filt = core.FastFilter(kf, jit=jit, measure=True)
            m = floor_slip.Meter(filt)
            with torch.inference_mode():
                for k, (obs, msg, d) in enumerate(tape):
                    m.before(k, k * DT, [dict(t=k * DT, x=0.0, y=0.0, valid=msg[i, 6].item() > 0.5)])
                    filt(obs[i:i + 1], msg[i:i + 1], d)
                    m.after(k)
            r = m.result()
            worst = max(worst, abs(r["sx"] - want[i, 0].item()), abs(r["sy"] - want[i, 1].item()))
            if jit == JIT:
                print(f"  true {eff[i].tolist()} sim code {[round(v, 4) for v in want[i].tolist()]} runtime {r['sx']:.4f} {r['sy']:.4f} sd {r['sd_x']:.3f} {r['sd_y']:.3f}"
                      + (f" (refused: {'; '.join(r['problems'])})" if r["problems"] else ""))
    print(f"measure: {len(tape)} steps, largest difference {worst:.1e}")
    assert worst < 1e-4
    return tape


def check_start(kf, tape):
    s = (0.97, 0.81)
    env = Plant(torch.ones(1, 2))
    g = classical.load(kf, env, None)
    ps = g.p["p_s"].item()
    g.p["s0x"], g.p["s0y"], g.p["p_s"] = torch.tensor([s[0]]), torch.tensor([s[1]]), g.p["p_s"].clamp(max=floor_cal.SD_AFTER)
    g.reset()
    g.odom = NS(delay=4)
    cal, plain, worst, apart = core.FastFilter(kf, slip=s), core.FastFilter(kf), 0.0, 0.0
    with torch.inference_mode():
        for obs, msg, d in tape:
            a = cal(obs[:1], msg[:1], d)[0]
            worst = max(worst, (a - g(obs[:1], None, msg[:1])).abs().max().item())
            apart = max(apart, (a - plain(obs[:1], msg[:1], d)[0]).abs().max().item())
    print(f"start: p_s {ps:.3f} -> {g.p['p_s'].item():.3f}, action differs from the simulator's code by {worst:.1e} "
          f"(from the uncalibrated filter by {apart:.2f})")
    assert worst < 1e-4 < apart
    assert core.FastFilter(kf).key == kf


def check_refuse(kf, tape):
    def go(valid=lambda t: True, shift=lambda k: 0.0):
        filt = core.FastFilter(kf, measure=True)
        m = floor_slip.Meter(filt)
        with torch.inference_mode():
            for k, (obs, msg, d) in enumerate(tape):
                ok = valid(k * DT)
                m.before(k, k * DT, [dict(t=k * DT, x=0.0, y=shift(k), valid=ok)])
                filt(obs[:1], msg[:1] if ok else torch.zeros(1, 7), d)
                m.after(k)
        return m.result()
    lost, jump = go(lambda t: not 3 < t < 4), go(shift=lambda k: 0.5 * (k > 200))
    short = go(lambda t: not 3 < t < 3.3)
    print("refuse:", lost["problems"], jump["problems"], "| 0.3 s without a pose:", short["problems"] or "accepted")
    assert not lost["ok"] and not jump["ok"] and short["ok"]
    assert not floor_slip.problems(0.98, 0.9, 0.9, 0.9)
    for bad in ((math.nan, 0.9, 0.9, 0.9), (0.98, math.inf, 0.9, 0.9), (0.98, 0.9, 1.0, 0.8), (0.98, 0.2, 0.2, 0.2), (0.98, 0.9, math.nan, 0.9)):
        assert floor_slip.problems(*bad), bad
    with tempfile.TemporaryDirectory() as d:
        info = dict(floor="lab", pose_source="test")
        p = floor_slip.save(d, dict(go(), ok=True), **info)
        assert floor_slip.load(p)["floor"] == "lab"
        for res in (lost, dict(short, sx=math.nan)):
            p = floor_slip.save(d, res, **info)
            try:
                floor_slip.load(p)
            except ValueError:
                continue
            raise AssertionError(f"accepted {p}")


# ---- run.py with fakes
class World:
    """The robot of --loop: W commands in, pose out; time from the wall clock."""
    eff, lose, log = (0.97, 0.80), (9e9, 9e9), []

    def __init__(self):
        self.p, self.w, self.t, self.t0 = Plant(torch.tensor([self.eff])), [0.0] * 4, time.time(), None
        self.p.reset_idx(None)
        World.now = self

    def advance(self):
        while self.t + DT <= time.time():
            self.t += DT
            self.p.w = self.p.w + (torch.tensor([self.w]) - self.p.w).clamp(-simstub.MAX_DW * DT, simstub.MAX_DW * DT)
            self.p.tw = (self.p.w @ FK.T) * torch.tensor([[*self.eff, 0.8]])
            self.p.pose = Plant._move(self.p.pose, self.p.tw)
        return self.p.pose[0].tolist(), self.p.tw[0].tolist()

    def lost(self):
        return self.t0 is not None and self.lose[0] < time.time() - self.t0 < self.lose[1]


class FakeP4:
    def __init__(self, port, log_path, dry):
        self.w, self.imu_listeners, self.dry = World(), [], dry
        World.log = []

    last_reply_t = property(lambda s: time.time())

    def request(self, cmd, timeout=0.5, tries=3):
        World.log.append(cmd)
        if cmd == "ENABLE":
            self.w.t0 = time.time()
        return "ACK " + cmd

    def send(self, cmd):
        World.log.append("W")
        self.w.w = sources.fw_to_wheels([float(v) for v in cmd.split()[1:]])

    def imu_latest(self):
        (_, _, h), (_, _, r) = self.w.advance()
        t = time.time()
        return dict(G=(t, [0.0, 0.0, r]), A=(t, [0.0, 0.0, 9.81]), Q=(t, [0.0, 0.0, math.sin(h / 2), math.cos(h / 2)]))

    def poll_status(self):
        self.w.advance()
        return dict(act_hz=[v * sources.HZ_PER_RAD_S for v in sources.wheels_to_fw(self.w.p.w[0].tolist())])

    def close(self):
        pass


class FakeOdom:
    info, origin, fit, truth_only = {}, (0.0, 0.0, 0.0), NS(ref=None), False

    def __init__(self, *a, **k):
        self.next, self.q, self.last = 0.0, [], time.time()

    def start(self):
        pass

    def on_imu(self, *a):
        pass

    def feed_wheels(self, *a):
        pass

    def poll(self, now):
        if now >= self.next:
            self.next = now + 0.05
            (x, y, h), (vx, vy, wz) = World.now.advance()
            self.q.append(dict(t=now, x=x, y=y, yaw=h, vx=vx, vy=vy, wz=wz, valid=not World.now.lost()))
        out, self.q = [r for r in self.q if now - r["t"] >= 0.08], [r for r in self.q if now - r["t"] < 0.08]
        self.last = out[-1]["t"] if out else self.last
        return out

    def truth(self):
        (x, y, h), _ = World.now.advance()
        return dict(t=time.time(), x=x, y=y, yaw=h, valid=True)

    def age(self, now):
        return now - self.last

    def close(self):
        pass


def check_loop(kf):
    from hwlab.runtime import run
    sources.P4, sources.MocapOdom, sources.GicpOdom = FakeP4, FakeOdom, FakeOdom
    real_input, d = builtins.input, tempfile.mkdtemp(prefix="floor_slip_")
    asked = []

    def go(*args, answer="y", lose=(9e9, 9e9)):
        World.lose = lose
        builtins.input = lambda q: asked.append(q) or answer
        sys.argv = ["run", "--controller", "kf", "--kf", kf, "--cpu", "-1", "--out", d, "--bounds", "1.9", *args]
        t = time.time()
        try:
            rc = run.main()
        except SystemExit as e:
            rc = e.code
        finally:
            builtins.input = real_input
        last = sorted(glob.glob(d + "/*"), key=os.path.getmtime)[-1:] or [""]
        time.sleep(1.1)                                     # run folders are named by the second
        return rc, last[0], time.time() - t, list(World.log)

    rc, r, _, log = go("--measure-floor", "lab", "--measure-back", "--tag", "m")
    f = os.path.join(r, "floor_slip.json")
    m = floor_slip.load(f)
    print(f"loop measure: true {World.eff}, got {m['sx']:.3f} {m['sy']:.3f}, pose from {m['pose_source']}")
    assert rc == 0 and len(asked) == 1 and log[-3:-1] == ["STOP", "DISABLE"]
    assert abs(m["sx"] - 0.97) < 0.03 and abs(m["sy"] - 0.80) < 0.03
    meta = lambda r: json.load(open(os.path.join(r, "meta.json")))  # noqa: E731
    plan = "1:0,0.25,0;1:0,0,0"
    rc, r, *_ = go("--plan", plan, "--slip", f, "--tag", "with")
    first = [json.loads(x) for x in open(os.path.join(r, "steps.jsonl"))]
    assert rc == 0 and meta(r)["floor_slip"]["floor"] == "lab" and meta(r)["floor_slip"]["md5"] == run.md5(f), rc
    rc, r2, *_ = go("--plan", plan, "--tag", "without")
    other = [json.loads(x) for x in open(os.path.join(r2, "steps.jsonl"))]
    assert rc == 0 and meta(r2)["floor_slip"] is None and first[0]["action"] != other[0]["action"]
    rc, r, _, log = go("--measure-floor", "lab", "--tag", "no", answer="")
    assert rc == 2 and "ENABLE" not in log and "W" not in log and not glob.glob(r + "/floor_slip*")
    rc, r, took, log = go("--measure-floor", "lab", "--tag", "gone", "--odom", "gicp", "--truth", "optitrack", lose=(3.0, 9e9))
    n = sum(1 for _ in open(os.path.join(r, "steps.jsonl"))) * DT
    print(f"loop pose lost for good at 3 s: stopped after {n:.1f} s")
    assert rc == 2 and 10.5 < n < 11.7 and log[-3:-1] == ["STOP", "DISABLE"] and not glob.glob(r + "/floor_slip*")
    rc, r, *_ = go("--measure-floor", "lab", "--tag", "gap", "--odom", "gicp", "--truth", "optitrack", lose=(3.0, 5.0))
    assert rc == 2 and glob.glob(r + "/floor_slip_refused.json") and not glob.glob(r + "/floor_slip.json")
    for bad in (["--plan", plan, "--measure-floor", "lab"], [], ["--measure-floor", "lab", "--slip", f], ["--measure-floor", "a b"],
                ["--plan", plan, "--slip", glob.glob(r + "/floor_slip_refused.json")[0]], ["--measure-floor", "lab", "--odom-bias", "0.05,0"],
                ["--plan", plan, "--slip", f, "--controller", "ik"], ["--measure-floor", "lab", "--bounds", "1.5"]):
        assert go(*bad)[0] == 2, bad
    print("loop: ok, runs in", d)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--kf", required=True)
    ap.add_argument("--loop", action="store_true")
    a = ap.parse_args()
    torch.set_num_threads(1)
    kf = os.path.expanduser(a.kf)
    tape = check_measure(kf)
    check_start(kf, tape)
    check_refuse(kf, tape)
    if a.loop:
        check_loop(kf)
    print("FLOORSLIPOK")


if __name__ == "__main__":
    main()
