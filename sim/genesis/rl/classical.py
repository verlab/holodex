#!/usr/bin/env python3
"""The strongest classical controllers we can build, tuned like the students are trained (one setting for everything).

  pid   the old cascade of pid_baseline.py (follows every GICP reading, assumes no slip), re-tuned here
  pidff "strong PID": heading from the BNO086, slowly corrected by GICP; jumps rejected; position held by dead reckoning
        when GICP is lost; FIXED slip compensation (feedforward); yaw disturbance observer on the gyro
  kf    pidff + slip estimated online: a Kalman filter on [position error (2), slip efficiency (2)]. With the wheel
        speeds known the model is linear:  v_body = diag(s) FK(wheels),  e' = v_body - R(-e_h) cmd - w x e
Both estimate the odometry's quality from the size of its surprises (innovations) and trust it less when they grow.
Delayed readings are compared with the estimate of the instant they were taken (on the robot: the message timestamp).

Tuning: cross-entropy search, 8192 robots in parallel, every gain set on all 9 scenarios with different robots: slip
1e-4..7e-3 and odometry quality (Odom mix) per robot, i.e. the distribution the students train on. The scenarios are the
ones of the evaluation (the students train on random commands), which favours the classical side.
The evaluation is odom_stress.py --policies-only --policy kf:ctl@runs/classical/kf.pt (its levels are not used here).

  python sim/genesis/rl/classical.py --kind kf --backend cuda --out runs/classical/kf.pt
"""
import argparse
import math
import os
import sys
import time

import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import floor_cal  # noqa: E402
import pid_baseline as pb  # noqa: E402

RING = 12                                                   # [control steps] history kept for delayed readings
W_ACT = 10.0                                                # [rad/s] wheel correction authority, same as the policies
# name: (start value, search std in log space)
PARAMS = dict(
    pid=dict(kp_h=(2.5, 0.7), ki_h=(1.0, 0.9), kd_h=(0.2, 0.7), kp_p=(2.5, 0.6), ki_p=(0.5, 0.9), kv_p=(0.1, 1.0)),
    strong=dict(kp_h=(4.0, 0.5), ki_h=(0.5, 0.9), kd_h=(0.1, 0.7), kp_p=(2.0, 0.5), ki_p=(0.1, 0.9),
                s0x=(0.9, 0.08), s0y=(0.6, 0.25), sw=(0.75, 0.15),          # slip efficiency: forward, strafe, yaw
                dob=(3.0, 0.7),                                           # yaw disturbance observer [rad/s]
                q_e=(0.03, 0.7), q_s=(0.1, 0.8), p_s=(0.25, 0.4),           # process noise; initial slip std
                r_p=(0.02, 0.7), r_v=(0.15, 0.6), r_h=(0.01, 0.8), gate=(3.0, 0.3)))
# classical adaptive Kalman (InnovAdaptive): strong + rate of the innovation averages, smallest multiplier, process gain
PARAMS["akfc"] = dict(**PARAMS["strong"], a_r=(0.05, 0.6), lo=(0.3, 0.5), qg=(1.0, 0.8))



def wrap(a):
    return torch.remainder(a + math.pi, 2 * math.pi) - math.pi


class Strong:
    """act(obs, priv) -> residual action. k: (n, len(PARAMS['strong'])), one gain set per robot. priv only feeds Odom."""

    def __init__(self, env, k, odom_kw, online=True):
        self.env, self.odom_kw, self.online = env, odom_kw, online
        self.p = dict(zip(PARAMS["strong"], k.T))
        self.FK = torch.linalg.pinv(env.IK)                  # wheel speeds -> body twist without slip
        self.reset()

    def reset(self):
        from train_student import Odom
        n, dev, p = self.env.n, self.env.dev, self.p
        self.fresh = torch.ones(n, dtype=torch.bool, device=dev)         # robots whose history starts now
        z = lambda *s: torch.zeros(n, *s, device=dev)  # noqa: E731
        self.ar = torch.arange(n, device=dev)
        self.odom = Odom(**self.odom_kw) if self.odom_kw is not None else None     # None: the caller passes msg
        self.nodone = torch.zeros(n, dtype=torch.bool, device=dev)
        self.last = None                                    # last odometry message, to notice a new one
        # heading: BNO error + b, b' = k w (gyro scale error); prior of the sensor: 2% scale, small drift
        self.b, self.kg, self.Ph = z(), z(), torch.diag_embed(torch.tensor([1e-8, 0.012 ** 2], device=dev).expand(n, 2)).clone()
        self.x = torch.cat([z(2), torch.stack([p["s0x"], p["s0y"]], -1)], -1)
        ps = (p["p_s"] if self.online else torch.zeros_like(p["p_s"])) ** 2
        self.P = torch.diag_embed(torch.stack([torch.full_like(ps, 1e-6), torch.full_like(ps, 1e-6), 0.2 * ps, ps], -1))
        self.ps_max = torch.stack([0.2 * ps, ps], -1)
        # offsets of the odometry after a jump (constant in the body frame, as the simulated jumps; on the robot: world), its running surprise (1 = as expected), consecutive rejections
        self.oh, self.op, self.mh, self.mp, self.rh, self.rp = z(), z(2), z() + 1, z() + 1, z(), z()
        self.ih, self.ip, self.dw = z(), z(2), z()
        self.hist = None                                    # (bno, b, ex, ey, ux, uy), newest first
        self._mq = None
        self.start = {k: getattr(self, k).clone() for k in ("b", "kg", "Ph", "x", "P", "oh", "op", "mh", "mp", "rh", "rp",
                                                            "ih", "ip", "dw")}

    def restart(self, done):
        """Back to the initial state for the robots in done (training; reset() is for all of them)."""
        for k, v0 in self.start.items():
            v = getattr(self, k)
            setattr(self, k, torch.where(done.view(-1, *[1] * (v.dim() - 1)), v0, v))
        self.fresh = self.fresh | done

    FEATS = 16

    def feats(self, a):
        """What the filter knows, scaled to O(1), for a student: position error, slip efficiency, their std, heading error,
        yaw disturbance, surprise of the odometry, and the action the controller would take."""
        sd = torch.diagonal(self.P, dim1=1, dim2=2).clamp(min=0).sqrt()
        return torch.cat([10 * self.x[:, :2], self.x[:, 2:], 10 * sd[:, :2], sd[:, 2:], 10 * self.eh[:, None],
                          self.dw[:, None], self.mh[:, None] / 5, self.mp[:, None] / 5, a.clamp(-1, 1)], -1)

    def _past(self):
        d = self.odom.delay
        d = d if torch.is_tensor(d) else torch.full_like(self.ar, d)
        return self.hist[self.ar, d.clamp(max=RING - 1)]

    def __call__(self, obs, priv, msg=None):
        env, p, dt = self.env, self.p, self.env.cfg.ctrl_dt
        if msg is None:
            msg = self.odom(obs, priv, self.nodone)[:, 21:28]
        # msg: twist (3), heading error, position error (2), valid
        cmd, gz, bno = obs[:, :3], obs[:, 5], obs[:, 20]
        u = obs[:, 12:16] @ self.FK.T                         # twist the wheels would give without slip
        n = len(obs)

        # ---- predict
        self.b = self.b + self.kg * gz * dt
        a = gz * dt
        P = self.Ph
        p01 = P[:, 0, 1] + a * P[:, 1, 1]
        p00 = P[:, 0, 0] + a * (P[:, 0, 1] + p01) + (1e-3 ** 2) * dt
        self.Ph = torch.stack([torch.stack([p00, p01], -1), torch.stack([p01, P[:, 1, 1]], -1)], 1)
        eh = wrap(bno + self.b)
        c, s = torch.cos(eh), torch.sin(eh)
        ref = torch.stack([c * cmd[:, 0] + s * cmd[:, 1], -s * cmd[:, 0] + c * cmd[:, 1]], -1)   # command in body axes
        F = torch.eye(4, device=obs.device).repeat(n, 1, 1)
        F[:, 0, 1], F[:, 1, 0], F[:, 0, 2], F[:, 1, 3] = a, -a, u[:, 0] * dt, u[:, 1] * dt
        x = (F @ self.x[..., None])[..., 0]
        self.x = torch.cat([x[:, :2] - ref * dt, x[:, 2:]], -1)
        mq = (1.0, 1.0) if self._mq is None else self._mq.unbind(-1)  # learned process-noise scaling, previous step
        qe = p["q_e"] ** 2 * (0.02 + u[:, :2].norm(dim=-1)) * dt * mq[0]
        qs = p["q_s"] ** 2 * dt * self.online * mq[1]
        self.P = F @ self.P @ F.mT + torch.diag_embed(torch.stack([qe, qe, 0.2 * qs, qs], -1))
        # an axis that is not moving tells nothing about its slip: never less certain than at the start
        over = (self.ps_max / torch.diagonal(self.P, dim1=1, dim2=2)[:, 2:].clamp(min=1e-12)).clamp(max=1.0).sqrt()
        sc = torch.cat([torch.ones_like(over), over], -1)
        self.P = sc[:, :, None] * self.P * sc[:, None, :]

        now = torch.stack([bno, self.b, self.x[:, 0], self.x[:, 1], u[:, 0], u[:, 1]], -1)
        hist = now[:, None].repeat(1, RING, 1)
        if self.hist is not None:
            hist = torch.where(self.fresh[:, None, None], hist, torch.cat([now[:, None], self.hist[:, :-1]], 1))
        self.hist = hist

        # ---- correct with a new, valid odometry message
        new = (msg[:, 6] > 0.5) & (torch.ones_like(self.nodone) if self.last is None else (msg != self.last).any(-1) | self.fresh)
        self.fresh = torch.zeros_like(self.fresh)
        self.last = msg
        old = self._past()
        nu_h, nu_p = wrap(msg[:, 3] - self.oh - old[:, 0] - old[:, 1]), msg[:, 4:6] - self.op - old[:, 2:4]
        # learned scaling of the noises (hybrid_kf.Adaptive), from this step's readings and their innovations
        mul = self._adapt(obs, msg, u, new, nu_h, nu_p, old[:, 4:6])
        self._mq = None if mul is None else mul[:, 3:]
        mr = (1.0, 1.0, 1.0) if mul is None else (mul[:, 0], mul[:, 1], mul[:, 2])
        self._fix_heading(new, nu_h, p, mr[0])
        self._fix_position(new, nu_p, msg[:, :2], old[:, 4:6], p, mr[1], mr[2])

        # ---- control
        eh = self.eh = wrap(bno + self.b)
        e, eff = self.x[:, :2], self.x[:, 2:].clamp(0.2, 1.3)
        self.ih = (self.ih + eh * dt).clamp(-0.5, 0.5)
        self.ip = (self.ip + e * dt).clamp(-0.3, 0.3)
        w_fk = u[:, 2]
        self.dw = self.dw + (p["dob"] * dt).clamp(max=1.0) * (gz - p["sw"] * w_fk - self.dw)   # yaw caused by slip
        w = cmd[:, 2] - (p["kp_h"] * eh + p["ki_h"] * self.ih + p["kd_h"] * (gz - cmd[:, 2])).clamp(-pb.W_MAX, pb.W_MAX)
        w = (w - self.dw) / p["sw"]
        fb = p["kp_p"][:, None] * e + p["ki_p"][:, None] * self.ip
        v = (ref - fb * (pb.V_MAX / fb.norm(dim=-1, keepdim=True).clamp(min=pb.V_MAX))) / eff
        # wheel correction over the firmware IK; when it does not fit, heading comes first and translation shrinks
        turn = (w - cmd[:, 2])[:, None] * env.IK[:, 2]
        turn = turn.clamp(-W_ACT, W_ACT)
        move = (v - cmd[:, :2]) @ env.IK[:, :2].T
        room = ((W_ACT - torch.sign(move) * turn) / move.abs().clamp(min=1e-6)).amin(-1, keepdim=True).clamp(0.0, 1.0)
        return (turn + room * move) / env.cfg.action_scale

    @staticmethod
    def _trust(new, nis, m, rej, gate):
        """-> accept, re-anchor, surprise, consecutive rejections. nis: innovation^2 / expected, 1 on average."""
        ok = new & (nis / m < gate ** 2)
        m = torch.where(new, m + 0.1 * (nis.clamp(max=25.0) - m), m).clamp(1.0, 25.0)
        rej = torch.where(ok, 0.0, rej + new.float())
        move_frame = rej >= 3                               # the odometry jumped and stayed there: use it from there on
        return ok, move_frame, m, rej * ~move_frame

    def _adapt(self, obs, msg, u, new, nu_h, nu_p, u_old):
        """-> (n, 5) multipliers of r_h^2, r_p^2, r_v^2, q_e^2, q_s^2 (the last two from the next step on), or None:
        the classical filter, all 1."""
        return None

    def _fix_heading(self, new, nu, p, mr=1.0):
        P, r = self.Ph, p["r_h"] ** 2 * mr
        ok, jump, m, self.rh = self._trust(new, nu ** 2 / (P[:, 0, 0] + r), self.mh, self.rh, p["gate"])
        K = P[:, :, 0] / (P[:, 0, 0] + r * self.mh)[:, None] * ok[:, None]
        self.mh = m
        self.b, self.kg = self.b + K[:, 0] * nu, self.kg + K[:, 1] * nu
        self.Ph = P - K[:, :, None] * P[:, None, 0, :]
        self.oh = torch.where(jump, self.oh + nu, self.oh)

    def _fix_position(self, new, nu, tw, u_old, p, mr=1.0, mv=1.0):
        P, rp = self.P, p["r_p"] ** 2 * mr
        pp = 0.5 * (P[:, 0, 0] + P[:, 1, 1])
        ok, jump, m, self.rp = self._trust(new, 0.5 * (nu ** 2).sum(-1) / (pp + rp), self.mp, self.rp, p["gate"])
        # four independent scalar readings, one after the other: position x, y, then velocity x, y (seen through slip)
        y0 = self.x[:, 1].clone()                             # the x reading also moves y a little
        self._scalar(ok, 0, None, nu[:, 0], rp * self.mp)
        self._scalar(ok, 1, None, nu[:, 1] - (self.x[:, 1] - y0), rp * self.mp)
        if self.online:
            for i in (0, 1):
                self._scalar(new, 2 + i, u_old[:, i], tw[:, i] - u_old[:, i] * self.x[:, 2 + i],
                             p["r_v"] ** 2 * mv * self.mp)
        self.x = torch.cat([self.x[:, :2], self.x[:, 2:].clamp(0.15, 1.3)], -1)
        self.mp = m
        self.op = torch.where(jump[:, None], self.op + nu, self.op)

    def _scalar(self, ok, i, h, nu, r):
        """Kalman update with a reading of state i (times h). ok masks robots without a reading. Position innovations
        are delayed ones, taken before this call, so x is not used here."""
        g = self.P[:, :, i] * (1.0 if h is None else h[:, None])
        S = g[:, i] * (1.0 if h is None else h) + r
        K = g / S[:, None] * ok[:, None]
        self.x = self.x + K * nu[:, None]
        self.P = self.P - K[:, :, None] * g[:, None, :]


class InnovAdaptive(Strong):
    """Classical adaptive Kalman, the baseline of the hybrid (hybrid_kf.py): same filter, the noises re-estimated online
    from the innovations by covariance matching (Mehra 1970; Sage-Husa / Mohamed-Schwarz 1999 style), no learning.
    Per channel (heading, position, velocity) a running mean c of innovation^2 / expected (1 when the noises are right):
      R <- (c S - H P H') / R  times R  (the measurement noise that explains the innovations), within lo..20
      q_e, q_s <- 1 + qg (c - 1) for position / velocity, within lo..20 (innovations too big: the model drifts more)
    a_r (rate of the running means), lo and qg are tuned with the rest (classical.py --kind akfc).
    kf4 already inflates R by its own surprise (mh, mp, >= 1); this adds shrinking and the process noise."""

    def __init__(self, env, k, odom_kw, online=True):
        self.ex = dict(zip(PARAMS["akfc"], k.T))
        super().__init__(env, k[:, :len(PARAMS["strong"])], odom_kw, online)

    def reset(self):
        super().reset()
        self.ch, self.cp, self.cv = (torch.ones(self.env.n, device=self.env.dev) for _ in range(3))
        self.start.update(ch=self.ch.clone(), cp=self.cp.clone(), cv=self.cv.clone())

    def _adapt(self, obs, msg, u, new, nu_h, nu_p, u_old):
        p, ex, nf = self.p, self.ex, new.float()
        a, lo = ex["a_r"].clamp(max=1.0) * nf, ex["lo"].clamp(max=1.0)
        hh, Rh = self.Ph[:, 0, 0], p["r_h"] ** 2
        pp, Rp = 0.5 * (self.P[:, 0, 0] + self.P[:, 1, 1]), p["r_p"] ** 2
        vv = 0.5 * sum(u_old[:, i] ** 2 * self.P[:, 2 + i, 2 + i] for i in (0, 1))
        Rv = p["r_v"] ** 2 * self.mp
        nis_v = 0.5 * sum((msg[:, i] - u_old[:, i] * self.x[:, 2 + i]) ** 2 for i in (0, 1)) / (vv + Rv)
        self.ch = self.ch + a * ((nu_h ** 2 / (hh + Rh)).clamp(max=25.0) - self.ch)
        self.cp = self.cp + a * ((0.5 * (nu_p ** 2).sum(-1) / (pp + Rp)).clamp(max=25.0) - self.cp)
        self.cv = self.cv + a * (nis_v.clamp(max=25.0) - self.cv)
        cl = lambda m: torch.maximum(torch.minimum(m, torch.full_like(m, 20.0)), lo)  # noqa: E731
        mh = cl((self.ch * (hh + Rh) - hh) / Rh)
        mp = cl((self.cp * (pp + Rp) - pp) / Rp)
        mv = cl((self.cv * (vv + Rv) - vv) / Rv)
        return torch.stack([mh, mp, mv, cl(1 + ex["qg"] * (self.cp - 1)), cl(1 + ex["qg"] * (self.cv - 1))], -1)


def make(env, kind, k, odom_kw):
    if kind == "pid":
        return pb.PID(env, k, odom_kw)
    if kind == "akf":
        raise ValueError("akf needs its network: classical.load(path)")
    if kind == "akfc":
        return InnovAdaptive(env, k, odom_kw)
    return Strong(env, k, odom_kw, online=kind == "kf")


def load(path, env, odom_kw):
    """Controller saved by this script, same gains on every robot."""
    d = torch.load(path, map_location=env.dev)
    env.cfg.action_scale = W_ACT
    if d["kind"] == "akf":                                  # Kalman with learned noise scaling, hybrid_kf.py
        from hybrid_kf import load_adaptive
        return load_adaptive(d, env, odom_kw)
    f = make(env, d["kind"], d["k"].to(env.dev).expand(env.n, -1), odom_kw)
    f.tuned_cal = d.get("cal")                              # tuned to start from a floor calibration with this spec
    return f


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--kind", choices=["pid", "pidff", "kf", "akfc"], required=True)
    ap.add_argument("--backend", default="cuda")
    ap.add_argument("--n-envs", type=int, default=8192)
    ap.add_argument("--sets", type=int, default=128, help="gain sets per generation")
    ap.add_argument("--gens", type=int, default=12)
    ap.add_argument("--rolling", type=float, nargs=2, default=(1e-4, 7e-3))
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--init", default="", help="start the search from these gains instead of the defaults")
    ap.add_argument("--env", nargs="*", default=[], metavar="KEY=V[,V]", help="EnvCfg fields, e.g. robot_chain=1")
    ap.add_argument("--odom-mix-v", type=int, default=2, choices=(2, 3, 4), help="as in train_student.py")
    ap.add_argument("--cal", default="", help="every run starts from a floor calibration, spec as in floor_cal.py")
    ap.add_argument("--cal-ctl", default="", help="controller that drives the calibration (the same for every gain set)")
    ap.add_argument("--metric", choices=["end", "path"], default="end",
                    help="end: J, cm + 100 rad at the end; path: position error averaged along the course [cm]")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    assert not a.cal or (a.cal_ctl and a.kind == "kf"), "--cal needs --cal-ctl and --kind kf"
    from holodex_env import PRIV, EnvCfg, HolodexEnv
    from train_student import ODOM_PRESETS
    cfg = EnvCfg(dt=0.005, roller_rolling_friction=tuple(a.rolling), rolling_per_env=True,
                                      pos_err_max=1e9, friction_surface=(0.4, 1.2), com_shift_x=(-0.03, 0.03),
                                      com_shift_y=(0.0, 0.0), payload_kg=(0.0, 0.0), action_scale=W_ACT)
    env = HolodexEnv(a.n_envs, cfg.override(a.env), backend=a.backend, seed=a.seed)
    env.cmd_steps = 10 ** 9
    n, dev, ar = env.n, env.dev, torch.arange(env.n, device=env.dev)
    odom_kw = dict(ODOM_PRESETS["gicp_v2"], mix=True, mix_v=a.odom_mix_v)
    calf = load(a.cal_ctl, env, ODOM_PRESETS["gicp_v2"]) if a.cal else None
    spec = PARAMS[{"pid": "pid", "akfc": "akfc"}.get(a.kind, "strong")]
    mu = torch.tensor([math.log(v) for v, _ in spec.values()], device=dev)
    if a.init:                                          # a shorter set (kf -> akfc) keeps the defaults of the rest
        k0 = torch.load(a.init, map_location=dev)["k"].to(dev).flatten().log()
        mu[:len(k0)] = k0
    sd0 = torch.tensor([s for _, s in spec.values()], device=dev)
    sd = sd0.clone()
    # commands per scenario and control step: every scenario runs at once, on different robots
    S, T = len(pb.SCEN), int(a.seconds / env.cfg.ctrl_dt)
    cmds = torch.zeros(T, S, 3, device=dev)
    for i, legs in enumerate(pb.SCEN.values()):
        legs = legs if isinstance(legs, list) else [(a.seconds, legs)]
        t0 = 0
        for j, (sec, c) in enumerate(legs):
            t1 = T if j == len(legs) - 1 else t0 + int(sec / env.cfg.ctrl_dt)
            cmds[t0:t1, i] = env.fit_cmd(torch.tensor([c], device=dev))[0]
            t0 = t1

    def score(k, seed):
        """Mean J (cm + 100 rad at the end, as odom_stress) of each gain set, [len(k)]. Robots are redrawn per call."""
        G = len(k)
        seed = seed + 10 ** 7 * a.seed                       # without a.seed every --seed ran the same search
        if calf:
            sl, tr = floor_cal.calibrate(env, calf, ODOM_PRESETS["gicp_v2"], seed, a.cal)
            print(f"CAL bias {(sl - tr).mean(0).tolist()} sd {(sl - tr).std(0).tolist()}", flush=True)
        torch.manual_seed(seed)
        scen = ar % S
        gid = (ar // S) % G
        env.reset_idx(ar)
        act = make(env, a.kind, k[gid], odom_kw)
        if calf:
            act.p["s0x"], act.p["s0y"] = sl[:, 0], sl[:, 1]
            act.reset()
        env.cmd[:] = cmds[0, scen]
        obs, priv = env.observe()
        fell, path = torch.zeros(n, dtype=torch.bool, device=dev), torch.zeros(n, device=dev)
        with torch.no_grad():
            for t in range(T):
                env.cmd[:] = cmds[t, scen]
                obs[:, :3] = env.cmd
                obs, priv, _, _, info = env.step(act(obs, priv))
                fell |= info["fell"]
                path += 100 * priv[:, PRIV["pos_err"]].norm(dim=-1) / T
        if a.metric == "path":
            j = path + 1e3 * fell
        else:
            j = 100 * priv[:, PRIV["pos_err"]].norm(dim=-1) + 100 * priv[:, PRIV["heading_err"]][:, 0].abs() + 1e3 * fell
        assert torch.isfinite(j).all(), "controller diverged to nan"
        j = j.clamp(max=1e3)
        cell = gid * S + scen                                 # mean per (set, scenario), then over scenarios
        m = torch.zeros(G * S, device=dev).index_add_(0, cell, j) / torch.bincount(cell, minlength=G * S).clamp(min=1)
        return m.view(G, S)

    base = score(mu.exp()[None], 10 ** 6).mean().item()
    print(f"CEM {a.kind} start J {base:.1f}", flush=True)
    for g in range(a.gens):
        t0 = time.time()
        z = torch.randn(a.sets, len(mu), device=dev)
        z[0] = 0.0
        k = (mu + sd * z)
        J = score(k.exp(), 1000 + g).mean(-1)
        top = J.argsort()[:a.sets // 6]
        mu = 0.3 * mu + 0.7 * k[top].mean(0)
        sd = torch.maximum(0.3 * sd + 0.7 * k[top].std(0), 0.1 * sd0)     # floor: J is noisy, do not collapse early
        print(f"CEM {a.kind} gen {g:2d} J centre {J[0]:.1f} elite {J[top].mean():.1f} median {J.median():.1f} "
              f"({time.time() - t0:.0f} s) " + " ".join(f"{q}={v:.3g}" for q, v in zip(spec, mu.exp().tolist())), flush=True)
    # final choice among the centre and the last elites, on new robots, 16 x more robots each
    cand = torch.cat([mu[None], k[top[:7]]])
    J = (score(cand.exp(), 5000) + score(cand.exp(), 5001)).mean(-1) / 2
    best = int(J.argmin())
    final = score(cand[best].exp()[None], 6000)[0]             # reported on robots that did not choose it
    os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
    torch.save(dict(kind=a.kind, k=cand[best].exp().cpu(), names=list(spec), J=final.mean().item(), metric=a.metric, cal=a.cal or None), a.out)
    print(f"CEM {a.kind} done, candidate {best} J {final.mean():.1f} | "
          + " ".join(f"{s}:{v:.1f}" for s, v in zip(pb.SCEN, final.tolist())))
    print("GAINS " + " ".join(f"{q}={v:.3g}" for q, v in zip(spec, cand[best].exp().tolist())))
    print("CEMDONE", flush=True)


if __name__ == "__main__":
    main()
