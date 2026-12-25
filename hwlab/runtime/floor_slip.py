"""Floor calibration on the robot: how much of the wheel motion reaches the floor (slip efficiency, forward and strafe),
measured by the Kalman filter itself in a short maneuver and used as its starting value in later runs. Same maneuver and
arithmetic as sim/genesis/rl/floor_cal.py, variant "long" (constants imported from there); floor_slip_check.py compares.

  # THE ROBOT MOVES: 1.5 m to the left and back, then 1.5 m forward (--measure-back: and back). Bounds, aborts, "y" as in any run
  python -m hwlab.runtime.run --controller kf --kf ~/holodex_models/runs/classical/kf4.pt --odom optitrack \\
      --calib ~/holodex_runs/calib_mocap.json --imu-scale ~/holodex_runs/imu_scale.json --bounds 1.9 --measure-floor lab
  # a later run starts from it, on this floor or, on purpose, on another one
  python -m hwlab.runtime.run --controller kf --kf ... --slip ~/holodex_runs/<that run>/floor_slip.json --plan ...

Without --slip the filter starts from its tuned values, as always. The estimate is only the start: the filter goes on
estimating during the run. A measurement that is not trusted is written as floor_slip_refused.json, which --slip rejects."""
import json
import math
import os
import re
import time

from . import simstub

simstub.install()
import floor_cal  # noqa: E402  (sim/genesis/rl)

SPEC = floor_cal.VARIANTS["long"]
SEC, SETTLE, QS, BOTH = (float(v) for v in SPEC.split(","))
assert BOTH == 1
DT = 0.02
LEG, FORGET, AVG = int(SEC / DT), int(SETTLE / DT), int(1.0 / DT)      # [steps]
RANGE = dict(sx=(0.8, 1.15), sy=(0.4, 1.15))   # sim 0.95-0.99 and 0.49-0.94 (floors 0 to 6e-3); robot 1.00 and 0.88-0.98
MAX_SPLIT = 0.15                               # strafe left vs right
MAX_GAP_S = 0.5                                # longest time without a valid pose while measuring

MAX_JUMP = 0.10                                # [m] between two valid poses, beyond what 0.5 m/s explains


def plan(back=False):
    return [(SEC, c) for c in floor_cal.LEGS] + ([(SEC, tuple(-v for v in floor_cal.LEGS[-1]))] if back else []) + [(1.0, (0.0,) * 3)]


def problems(sx, sy, left=None, right=None):
    """Why these numbers cannot be a floor (empty = fine)"""
    out = [f"{k} {v:.3f} outside {RANGE[k]}" for k, v in (("sx", sx), ("sy", sy)) if not (RANGE[k][0] <= v <= RANGE[k][1])]
    if left is not None and not abs(left - right) <= MAX_SPLIT:        # "not <=": also catches nan
        out.append(f"strafe left {left:.3f} and right {right:.3f} disagree")
    return out


class Meter:
    """Around every control step k of the maneuver: before(k, ...), engine step, after(k). filt: core.FastFilter(measure=True)"""

    def __init__(self, filt):
        self.filt, self.xs, self.legs, self.bad = filt, [], [], []
        self.last_ok, self.gap, self.prev = None, 0.0, None

    def before(self, k, now, readings):
        i, t = divmod(k, LEG)
        if i >= len(floor_cal.LEGS):
            return
        for r in readings:                              # the filter's own re-anchoring is no sign: with kf4 it happens all the time
            if r["valid"]:
                p, q = self.prev, r
                if p and math.hypot(q["x"] - p["x"], q["y"] - p["y"]) > MAX_JUMP + 0.5 * (q["t"] - p["t"]):
                    self.bad.append(f"the pose jumped in leg {i + 1}")
                self.prev = r
        if t == FORGET:
            self.filt.forget()
            self.last_ok = now
        if t >= FORGET:
            if any(r["valid"] for r in readings):
                self.last_ok = now
            self.gap = max(self.gap, now - self.last_ok)

    def after(self, k):
        i, t = divmod(k, LEG)
        if i >= len(floor_cal.LEGS):
            return
        if t >= LEG - AVG:
            self.xs.append(self.filt.get("x")[0, 2:].tolist())
        if t == LEG - 1:
            P = self.filt.get("P")[0]
            self.legs.append([sum(x[j] for x in self.xs) / len(self.xs) for j in (0, 1)] + [math.sqrt(max(P[j, j].item(), 0.0)) for j in (2, 3)])
            self.xs = []

    def result(self):
        """-> dict(ok, problems, sx, sy, sd_x, sd_y, ...). sd: what the filter believes; in simulation the real spread of the
        long maneuver was 0.02 (x) and 0.03 (y) up to a rolling friction of 2.5e-3."""
        if len(self.legs) < 3:
            return dict(ok=False, problems=["the maneuver did not finish"])
        left, right, fwd = self.legs
        r = dict(sx=fwd[0], sy=(left[1] + right[1]) / 2, sd_x=fwd[2], sd_y=math.hypot(left[3], right[3]) / 2,
                 sy_left=left[1], sy_right=right[1], longest_gap_s=round(self.gap, 3), spec=SPEC)
        bad = list(dict.fromkeys(self.bad)) + problems(r["sx"], r["sy"], left[1], right[1])
        if self.gap > MAX_GAP_S:
            bad.append(f"no valid pose for {self.gap:.1f} s while measuring")
        return dict(r, ok=not bad, problems=bad)


def save(run, res, **info):
    """Writes <run>/floor_slip.json, or floor_slip_refused.json. -> path"""
    path = os.path.join(run, "floor_slip.json" if res["ok"] else "floor_slip_refused.json")
    clean = {k: None if isinstance(v, float) and not math.isfinite(v) else v for k, v in res.items()}
    with open(path, "w") as f:
        json.dump(dict(clean, made=time.strftime("%Y-%m-%d %H:%M:%S"), t=time.time(), **info), f, indent=1)
    return path


def load(path):
    with open(os.path.expanduser(path)) as f:
        d = json.load(f)
    try:
        bad = [] if d["ok"] is True else ["it was refused when measured"]
        bad += problems(float(d["sx"]), float(d["sy"]))
        d["floor"], d["made"], d["pose_source"]
    except (KeyError, TypeError, ValueError) as e:
        bad = [f"not a floor calibration ({e!r})"]
    if bad:
        raise ValueError(f"{path}: " + "; ".join(bad))
    return d


def label(s):
    if not re.fullmatch(r"[A-Za-z0-9-]+", s):
        raise ValueError(f"floor name {s!r}: letters, digits and - only")
    return s
