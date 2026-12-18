"""Lost steps, measured: an AS5600 on one rear wheel (in the IMU's connector, firmware >= 2.3.4) against the pulses the
P4 generated. WHEELS IN THE AIR, operator at the switch. No IMU needed, no controller.

  python -m hwlab.runtime.enc_test --acc 30000 40000 51000 60000

1. RL alone, then RR alone, 2 turns at 2 rad/s: which wheel has the encoder, its direction, and the encoder's own error
   around the turn (off-centre magnet), removed from the rest.
2. For each acceleration, all four wheels in the spin pattern: for each speed, 4 abrupt reversals +v/-v (the firmware
   alone makes the ramp: worse than run.py, which never asks a reversal in one step), then rest. At rest, encoder -
   pulses must be ~0; a stepper that slips lands 7.2 deg away (4 full steps) or a multiple.
Stops before the next acceleration if any rest is off by more than 3.6 deg.

ON THE FLOOR, open loop, straight ahead and back to the start (which wheel and its own error come from a run in the air):
  python -m hwlab.runtime.enc_test --floor 0.6 --from ~/holodex_runs/<air run>_enctest --acc 30000 60000
Every leg starts and stops abruptly at --acc; the run ends at the first leg that loses steps."""
import argparse
import bisect
import json
import math
import os
import statistics
import sys
import threading
import time

DEG_T, DEG_P = 360 / 4096, 360 / 6400               # per encoder tick, per pulse
SPIN = (-1, -1, 1, 1)                               # firmware order FL, RL, FR, RR
SLIP = 7.2
R_WHEEL = 0.0625                                    # [m] effective radius (OptiTrack)


def lut_of(S, w, sign, bins=36):
    """Encoder error [deg] against its own angle, from the slow run: list of `bins` means, mean removed."""
    acc = [[] for _ in range(bins)]
    e0, p0 = S[0][1], S[0][2 + w]
    for s in S:
        acc[int((s[1] % 4096) * bins / 4096)].append(sign * (s[1] - e0) * DEG_T - (s[2 + w] - p0) * DEG_P)
    if not all(acc):
        return None
    m = [statistics.mean(b) for b in acc]
    c = statistics.mean(m)
    return [v - c for v in m]


def err(s, w, sign, lut):
    """encoder - pulses [deg], up to a constant"""
    n = len(lut)
    x = (s[1] % 4096) * n / 4096 - 0.5
    i = math.floor(x)
    f = x - i
    return sign * s[1] * DEG_T - s[2 + w] * DEG_P - ((1 - f) * lut[i % n] + f * lut[(i + 1) % n])


def window(S, t0, t1):
    k = [s[0] for s in S]
    return S[bisect.bisect_left(k, t0):bisect.bisect_right(k, t1)]


def floor_run(a, air, ask, hold, rest, res):
    w, sign, lut = ("RL", "RR").index(air["wheel"]), air["sign"], air["lut"]
    res.update(wheel=air["wheel"], sign=sign, lut=lut)
    for acc in a.acc:
        ask("DISABLE")
        ask(f"ACC {acc}")
        ask("ENABLE")
        _, q = rest()
        e0, p0 = statistics.mean(err(s, w, sign, lut) for s in q), q[-1][2 + w]
        for v in a.floor_v:
            for d in (1, -1):
                hold([d * v / R_WHEEL] * 4, a.floor / v)
                _, q = rest()
                e, x = statistics.mean(err(s, w, sign, lut) for s in q) - e0, (q[-1][2 + w] - p0) * DEG_P / 57.2958 * R_WHEEL
                res["rests"].append(dict(acc=acc, v=d * v, err_deg=round(e, 2), slips=round(e / SLIP), wheel_x=round(x, 3)))
                print(f"ACC {acc} v {d * v:+.2f} m/s: wheel at {x:+.2f} m, encoder - pulses {e:+.2f} deg -> "
                      f"{round(e / SLIP):+d} slips of 7.2 deg")
                if abs(e) > SLIP / 2:
                    raise RuntimeError(f"LOST STEPS at ACC {acc}, {d * v:+.2f} m/s: stopped here")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--acc", type=int, nargs="+", default=[30000, 40000, 51000, 60000])
    ap.add_argument("--speeds", type=float, nargs="+", default=[2.5, 6.0, 11.7], help="[rad/s]")
    ap.add_argument("--floor", type=float, default=0.0, help="[m] length of each leg; 0 = wheels in the air")
    ap.add_argument("--floor-v", type=float, nargs="+", default=[0.15, 0.35, 0.6], help="[m/s]")
    ap.add_argument("--from", dest="src", default="", help="--floor: folder of the run in the air (result.json)")
    ap.add_argument("--port", default="/dev/holodex-p4")
    ap.add_argument("--out", default=os.path.expanduser("~/holodex_runs"))
    ap.add_argument("--yes", action="store_true")
    a = ap.parse_args()
    if a.floor and not a.src:
        ap.error("--floor needs --from")
    if not 0 <= a.floor <= 1.0 or max(a.floor_v) > 0.7:
        ap.error("--floor up to 1 m, --floor-v up to 0.7 m/s")
    air = json.load(open(os.path.join(os.path.expanduser(a.src), "result.json"))) if a.floor else None
    from hwlab.runtime import sources
    run = os.path.join(a.out, time.strftime("%Y%m%d_%H%M%S") + "_enctest")
    os.makedirs(run)
    p4 = sources.P4(a.port, os.path.join(run, "link.csv"), False)
    S, lock, enabled, res = [], threading.Lock(), False, dict(args=vars(a), rests=[])

    def on(_t, smp):
        with lock:
            S.extend((us, *v) for k, us, v in smp if k == "E")
    p4.imu_listeners.append(on)

    def samples():
        with lock:
            return list(S)

    def ask(cmd):
        r = p4.request(cmd)
        if r is None or r.startswith(("NACK", "ERR")):
            raise RuntimeError(f"{cmd}: {r}")
        return r

    def hold(w, seconds):
        """W every 20 ms; -> P4 time [us] at the end"""
        t = time.monotonic()
        for k in range(round(seconds * 50)):
            p4.send("W " + " ".join(f"{v:.4f}" for v in w))
            time.sleep(max(0.0, t + 0.02 * (k + 1) - time.monotonic()))
        return int(ask("STATUS").split()[1])

    def rest():
        """0.6 s stopped -> the samples of its last 0.25 s (waits for them: the stream comes in packets of 24)"""
        t1 = hold((0, 0, 0, 0), 0.6)
        t_end = time.time() + 1.0
        while time.time() < t_end and not (S and S[-1][0] >= t1):
            time.sleep(0.01)
        q = window(samples(), t1 - 250000, t1)
        if len(q) < 20:
            raise RuntimeError(f"only {len(q)} encoder samples at rest (wire loose?)")
        return t1, q

    rc = 0
    try:
        r = ask("IMU ON")
        print(r)
        if "enc_ch=" not in r or "enc_ch=-1" in r:
            raise RuntimeError("no AS5600 on the bus (firmware >= 2.3.4, encoder in the IMU's connector)")
        t_end = time.time() + 2
        while len(S) < 24 and time.time() < t_end:
            time.sleep(0.02)
        if not S:
            raise RuntimeError("no encoder samples")
        st = int(samples()[-1][4])
        print("magnet:", "ok" if st == 32 else f"PROBLEM status {st} (32 detected, 16 too weak, 8 too strong)")
        if not st & 32:
            raise RuntimeError("the AS5600 sees no magnet")
        if not a.yes and input(
                f"ENABLE motors, {'robot ON THE FLOOR' if a.floor else 'wheels in the air'}, operator at the switch? [y/N] ").strip().lower() != "y":
            raise RuntimeError("operator said no")
        ask(f"ACC {a.acc[0]}")
        enabled = True
        ask("ENABLE")
        if a.floor:
            floor_run(a, air, ask, hold, rest, res)
            return rc
        turn, best = {}, None
        for w, m in ((0, 1), (1, 3)):                      # RL = M1, RR = M3
            t0, _ = rest()
            hold([2.0 if i == m else 0 for i in range(4)], 2 * math.pi)
            t1, _ = rest()
            q = window(samples(), t0, t1)
            turn[w] = (q[-1][1] - q[0][1], q[-1][2 + w] - q[0][2 + w], q)
            print(f"{('RL', 'RR')[w]} alone: pulses {turn[w][1] * DEG_P:+.1f} deg, encoder {turn[w][0] * DEG_T:+.1f} deg")
        best = max(turn, key=lambda w: abs(turn[w][0]))
        de, dp, q = turn[best]
        if abs(de) < 1000 or abs(turn[1 - best][0]) > 200:
            raise RuntimeError("cannot tell which wheel has the encoder")
        sign = 1 if de * dp > 0 else -1
        lut = lut_of(q, best, sign)
        if lut is None:
            raise RuntimeError("the slow run did not cover a whole turn")
        name = ("RL", "RR")[best]
        res.update(wheel=name, sign=sign, lut=lut, ratio=abs(de * DEG_T / (dp * DEG_P)))
        print(f"encoder on {name}, sign {sign:+d}, turns ratio {res['ratio']:.4f}, own error {max(lut) - min(lut):.1f} deg p-p")
        for n, acc in enumerate(a.acc):
            ask("DISABLE")
            ask(f"ACC {acc}")
            ask("ENABLE")
            _, q = rest()
            e0, worst = statistics.mean(err(s, best, sign, lut) for s in q), 0.0
            for v in a.speeds:
                for k in range(4):
                    hold([SPIN[i] * v * (-1) ** k for i in range(4)], 0.6)
                _, q = rest()
                e = statistics.mean(err(s, best, sign, lut) for s in q) - e0
                worst = max(worst, abs(e))
                res["rests"].append(dict(acc=acc, v=v, err_deg=round(e, 2), slips=round(e / SLIP)))
                print(f"ACC {acc} v {v:5.1f} rad/s: encoder - pulses {e:+.2f} deg -> {round(e / SLIP):+d} slips of 7.2 deg")
            if worst > SLIP / 2:
                print(f"LOST STEPS at ACC {acc}: not going higher")
                break
    except (RuntimeError, KeyboardInterrupt) as e:
        print(f"[abort] {e!r}")
        rc = 2
    finally:
        if enabled:
            for c in ("STOP", "DISABLE"):
                if p4.request(c) is None:
                    print(f"[!!] {c} not acknowledged: CUT THE POWER")
        p4.request("IMU OFF")
        p4.close()
        with open(os.path.join(run, "enc.jsonl"), "w") as f:
            f.writelines(json.dumps(s) + "\n" for s in samples())
        with open(os.path.join(run, "result.json"), "w") as f:
            json.dump(res, f, indent=1)
        os.sync()               # the Orange Pi commits to the card only every 10 min: the main switch lost a run (2026-12-18)
        print("[log]", run)
    return rc


if __name__ == "__main__":
    sys.exit(main())
