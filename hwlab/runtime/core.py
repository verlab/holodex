"""Pure control-step logic of the robot runtime: no serial port, no network, no clock. Same tensors as the simulator.

One control step k (CTRL_DT = 20 ms), in the simulator's order (holodex_env.step/observe):
  1. the references advance with the command applied during the last step:
       pos_ref += R(heading_ref) cmd_xy dt;  heading_ref += cmd_wz dt
  2. obs (21) = [cmd of the last step, gyro, accel, gravity, wheel_vel, last action, wrap(yaw_est - heading_ref)]
     (at k = 0: the first command, references at 0, action 0: the simulator's reset observation)
  3. odometry message (7) = [twist (body), heading error, position error (body), valid], held until a new reading;
     a reading taken d steps ago is compared with the references of that step (the simulator's delayed ring)
  4. controller -> residual action a in [-1, 1] (x action_scale rad/s per wheel over the IK)
  5. goal = clamp(IK @ cmd_k + action_scale * a, +-MAX_W); wheel_target ramps at MAX_DW (the simulated firmware)
Wheel order everywhere here: FL, FR, RL, RR, + = rolls forward (sim). Mapping to the firmware's motors: run.py.
"""
import math
import os
from types import SimpleNamespace as NS

import torch

from . import simstub

simstub.install()
import floor_cal  # noqa: E402  (sim/genesis/rl)
from classical import W_ACT, Strong  # noqa: E402
from train_student import Hist, Student  # noqa: E402

CTRL_DT = 0.02
IK = torch.tensor(simstub.IK, dtype=torch.float32)
RING = 16                                     # [steps] references kept for delayed odometry (sim MAX_DELAY = 8)


def wrap(a):
    return torch.remainder(a + math.pi, 2 * math.pi) - math.pi


class Refs:
    """heading_ref / pos_ref integrated from the command, as holodex_env.step; ring of past values (index 0 = now)."""

    def __init__(self):
        self.h = torch.zeros(1)
        self.p = torch.zeros(1, 2)
        self.ring = [(self.h.clone(), self.p.clone())]

    def advance(self, cmd):
        """cmd (1, 3): the command applied during the step that just ended."""
        ch, sh = torch.cos(self.h), torch.sin(self.h)
        self.p = self.p + torch.stack([ch * cmd[:, 0] - sh * cmd[:, 1], sh * cmd[:, 0] + ch * cmd[:, 1]], -1) * CTRL_DT
        self.h = self.h + cmd[:, 2] * CTRL_DT
        self.ring = [(self.h.clone(), self.p.clone())] + self.ring[:RING - 1]

    def at(self, d):
        return self.ring[min(max(int(d), 0), len(self.ring) - 1)]


def build_obs(cmd, gyro, accel, gravity, wheel_vel, action, yaw_est, h_ref):
    """All (1, n) float32 tensors except yaw_est, h_ref (1,). The simulator's observe() layout."""
    return torch.cat([cmd, gyro, accel, gravity, wheel_vel, action, wrap(yaw_est - h_ref)[:, None]], -1)


def make_msg(x, y, yaw, twist, h_ref, p_ref, valid=True):
    """Odometry reading in the start frame -> the 7-vector the simulator's Odom holds.
    x, y, yaw: pose; twist (1, 3) body (vx, vy, wz); h_ref (1,), p_ref (1, 2): references at the reading's step."""
    if not valid:
        return torch.zeros(1, 7)
    yaw_t = torch.tensor([yaw], dtype=torch.float32)
    e = torch.tensor([[x, y]], dtype=torch.float32) - p_ref
    cy, sy = torch.cos(yaw_t), torch.sin(yaw_t)
    pos_err = torch.stack([cy * e[:, 0] + sy * e[:, 1], -sy * e[:, 0] + cy * e[:, 1]], -1)
    return torch.cat([twist, wrap(yaw_t - h_ref)[:, None], pos_err, torch.ones(1, 1)], -1)


def _kf_filter(kf_path, slip=None, measure=False):
    d = torch.load(kf_path, map_location="cpu", weights_only=False)
    robot = NS(n=1, dev=torch.device("cpu"), IK=IK.clone(), cfg=NS(ctrl_dt=CTRL_DT, action_scale=W_ACT))
    f = Strong(robot, d["k"].float().expand(1, -1), None, online=d["kind"] == "kf")
    if slip or measure:                       # floor calibration (floor_slip.py); without it the filter is as tuned
        if d["kind"] != "kf":
            raise ValueError(f"{kf_path}: a floor calibration needs a filter that estimates the slip")
        p = f.p
        if measure:                           # as floor_cal.calibrate: wide prior, slip nearly constant
            p["p_s"], p["q_s"] = torch.full_like(p["p_s"], floor_cal.SD), torch.full_like(p["q_s"], float(floor_cal.VARIANTS["long"].split(",")[2]))
        else:                                 # as odom_stress.cal_all
            p["s0x"], p["s0y"] = torch.tensor([float(slip[0])]), torch.tensor([float(slip[1])])
            p["p_s"] = p["p_s"].clamp(max=floor_cal.SD_AFTER)
        f.reset()
    f.odom = NS(delay=4)                      # Strong._past reads odom.delay: the age of the newest reading
    return f


_TRACED = {}                                     # kf.pt path (and floor calibration) -> compiled filter step (shared by every controller)


class FastFilter:
    """classical.Strong for one robot, compiled: its own __call__ + feats run through torch.jit.trace with the state as
    inputs and outputs. Same arithmetic, but no Python (and no GIL) between its ~300 small operations, which compete
    with the serial and ROS threads on the Orange Pi. The first step runs in Python (it creates the history)."""

    def __init__(self, kf_path, jit=True, slip=None, measure=False):
        """slip: (forward, strafe) efficiency to start from, instead of the tuned one; measure: settings of the maneuver
        that measures it. Both are constants of the compiled step, hence part of the key."""
        assert not (slip and measure)
        self.filt, self.jit = _kf_filter(kf_path, slip, measure), jit
        self.key = (kf_path, tuple(slip) if slip else None, measure) if slip or measure else kf_path
        self.filt.online = int(self.filt.online)         # the tracer has no Tensor * bool
        self.names = [*self.filt.start, "hist", "last", "fresh"]
        self.state = None

    def get(self, name):
        return self.state[self.names.index(name)]

    def forget(self):
        """Position error and slip uncertain again, as floor_cal.calibrate does after the start of each leg."""
        sd = floor_cal.SD
        self.filt.P = torch.diag(torch.tensor([0.05 ** 2, 0.05 ** 2, 0.2 * sd ** 2, sd ** 2])).expand(1, 4, 4).clone()
        self.state[self.names.index("P")] = self.filt.P.clone()

    def _python(self, obs, held, delay):
        self.filt.odom.delay = delay
        a = self.filt(obs, None, held)
        return a, self.filt.feats(a)

    def _pure(self, obs, held, delay, *state):
        for n, v in zip(self.names, state):
            setattr(self.filt, n, v.clone())             # clone: the filter writes in place
        a, f = self._python(obs, held, delay)
        return (a, f, *(getattr(self.filt, n).clone() for n in self.names))

    def __call__(self, obs, held, delay):
        """-> action (1, 4), features (1, 16)"""
        delay = torch.full((1,), int(delay), dtype=torch.long)
        if self.state is None or not self.jit:
            out = self._python(obs, held, delay)
            self.state = [getattr(self.filt, n).clone() for n in self.names]
            return out
        if self.key not in _TRACED:
            import warnings
            with warnings.catch_warnings():
                warnings.simplefilter("ignore")          # len(obs) = 1 becomes a constant: meant
                _TRACED[self.key] = torch.jit.trace(self._pure, (obs, held, delay, *self.state), check_trace=False)
        a, f, *self.state = _TRACED[self.key](obs, held, delay, *self.state)
        return a, f


class RealOdom:
    """The memory and Kalman-feature tail of train_student.Odom (mem=True, kf=...), fed with a real message instead
    of the simulated one. Line for line the same arithmetic; replay_check.py compares it with the simulator's."""

    def __init__(self, ck_odom, kf_path):
        assert ck_odom.get("pose") and ck_odom.get("mem"), "students with pose + mem odometry only"
        self.kf = kf_path if ck_odom.get("kf") else None
        self.dt, self.filt = CTRL_DT, None
        self.m_off = self.m_ep = self.m_age = None

    def __call__(self, obs, held, delay, done):
        if self.m_off is None:
            self.m_off, self.m_ep, self.m_age = torch.zeros(1), torch.zeros(1, 2), torch.zeros(1)
        valid, bno, keep = held[:, 6] > 0.5, obs[:, 20], ~done
        self.m_off = torch.where(valid, wrap(held[:, 3] - bno), self.m_off * keep)
        self.m_ep = torch.where(valid[:, None], held[:, 4:6], self.m_ep * keep[:, None])
        self.m_age = torch.where(valid, 0.0, self.m_age * keep + self.dt)
        out = torch.cat([obs, held, wrap(bno + self.m_off)[:, None], self.m_ep,
                         (self.m_age / 5.0).clamp(max=1.0)[:, None]], -1)
        if not self.kf:
            return out
        if self.filt is None:
            self.filt = FastFilter(self.kf)
        assert not done.any(), "one run = one filter: make a new controller instead of restarting"
        return torch.cat([out, self.filt(obs, held, delay)[1]], -1)


class KFController:
    """classical.py's tuned Kalman controller (runs/classical/kf.pt): the baseline."""
    action_scale = W_ACT

    def __init__(self, kf_path, slip=None, measure=False):
        self.filt = FastFilter(kf_path, slip=slip, measure=measure)

    def __call__(self, obs, held, delay):
        a = self.filt(obs, held, delay)[0]
        return dict(action=a, kf_action=a)


class IKController:
    """Open loop: the IK of the command, no correction (the simulator's `ik` row). Odometry is only logged."""
    action_scale = W_ACT

    def __call__(self, obs, held, delay):
        return dict(action=torch.zeros(1, 4))


class StudentController:
    """A distilled residual student (finetune_student.py), as check_dt.load_policy runs it in the evaluation.
    onnx=True: the network (not the features) runs in onnxruntime, exported from the checkpoint at load and cached
    next to it (<ckpt>.<md5>.onnx); refused if it differs from torch by more than 1e-4 on random windows."""

    def __init__(self, ck_path, kf_path, onnx=False):
        ck = torch.load(ck_path, map_location="cpu", weights_only=False)
        assert ck.get("odom") and not ck.get("motion"), "odometry students only"
        want = ck["odom"].get("kf")                 # the student corrects THIS Kalman; another one runs, but it is not the trained system
        if want and os.path.basename(want) != os.path.basename(kf_path):
            raise ValueError(f"{ck_path} was trained on {os.path.basename(want)}, not {os.path.basename(kf_path)}: pass --kf .../{os.path.basename(want)}")
        self.ck, self.action_scale = ck, ck.get("action_scale", 5.0)
        self.st = Student(ck["arch"], ck["n_obs"], ck["n_act"], ck["hist"], ck.get("d", 128), ck.get("layers", 2),
                          ck.get("std_floor", 0.0), ck.get("residual", False), ck.get("drop", ())).eval()
        self.st.load_state_dict(ck["model"])
        self.odom = RealOdom(ck["odom"], kf_path)
        self.window = Hist(ck["hist"] - ck.get("long", 0), ck.get("long", 0), ck.get("stride", 10))
        self.nodone = torch.zeros(1, dtype=torch.bool)
        self.sess = self._onnx(ck_path) if onnx else None

    def _onnx(self, ck_path):
        import hashlib

        import onnxruntime as ort
        with open(ck_path, "rb") as fh:
            h = hashlib.md5(fh.read()).hexdigest()[:12]
        path = f"{ck_path}.{h}.onnx"
        H = self.ck["hist"]
        win = torch.randn(1, H, self.ck["n_obs"])
        if not os.path.exists(path):
            torch.onnx.export(self.st, (win,), path + ".tmp", input_names=["win"], output_names=["action"],
                              opset_version=17, dynamo=False, do_constant_folding=True)
            os.replace(path + ".tmp", path)
        so = ort.SessionOptions()
        so.intra_op_num_threads, so.inter_op_num_threads = 1, 1
        so.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
        so.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        sess = ort.InferenceSession(path, so, providers=["CPUExecutionProvider"])
        g = torch.Generator().manual_seed(0)
        with torch.inference_mode():
            for _ in range(5):
                w = torch.randn(1, H, self.ck["n_obs"], generator=g)
                d = (torch.from_numpy(sess.run(None, {"win": w.numpy()})[0]) - self.st(w)).abs().max().item()
                assert d < 1e-4, f"ONNX export differs from torch by {d:.2e}: delete {path} and retry, or run without --onnx"
        self.onnx_path = path
        return sess

    def __call__(self, obs, held, delay):
        f = self.odom(obs, held, delay, self.nodone)
        w = self.window(f)
        if self.sess is not None:
            a = torch.from_numpy(self.sess.run(None, {"win": w.float().numpy()})[0])
        else:
            a = self.st(w)
        return dict(action=a, kf_action=f[:, -4:] if self.odom.kf else None, feats=f)


class Engine:
    """Steps 1-5 above for one robot. step() -> dict with obs, msg, action, goal, wheel_target, ..."""

    def __init__(self, controller):
        self.ctl = controller
        self.scale = controller.action_scale

    def reset(self, cmd0):
        self.refs, self.k = Refs(), 0
        self.cmd_prev = torch.as_tensor(cmd0, dtype=torch.float32).view(1, 3)
        self.action = torch.zeros(1, 4)                       # last applied (clamped) residual action
        self.wheel_target = torch.zeros(1, 4)
        self.held, self.delay = torch.zeros(1, 7), 0         # no reading yet: valid = 0
        self.pending = None

    def odom_reading(self, sample, age_steps):
        """sample: dict(x, y, yaw, vx, vy, wz, valid) in the start frame, taken age_steps control steps before the
        observation of the coming step() (0 = at it). Replaces the held message at that step()."""
        self.pending = (sample, max(0, min(int(age_steps), RING - 1)))

    def inject(self, held, delay):
        """Replay: hold an already-built 7-vector (the simulator's) from the coming step on."""
        self.pending = ("held", held, int(delay))

    def _take_reading(self):
        if self.pending[0] == "held":
            _, self.held, self.delay = self.pending
            self.pending = None
            return
        sample, d = self.pending
        self.pending = None
        h, p = self.refs.at(d)
        tw = torch.tensor([[sample["vx"], sample["vy"], sample["wz"]]], dtype=torch.float32)
        self.held = make_msg(sample["x"], sample["y"], sample["yaw"], tw, h, p, sample.get("valid", True))
        self.delay = d

    @torch.inference_mode()
    def step(self, sens, cmd_next):
        """sens: dict gyro, accel, gravity (3), wheel_vel (4, sim order/sign), yaw_est (BNO yaw since reset) [floats].
        cmd_next: the command for the coming step. Call odom_reading() before, when a reading arrived."""
        if self.k > 0:
            self.refs.advance(self.cmd_prev)
        if self.pending is not None:                        # after the advance: ring index 0 = this step
            self._take_reading()
        t = lambda v: torch.tensor([v], dtype=torch.float32)  # noqa: E731
        obs = build_obs(self.cmd_prev, t(sens["gyro"]), t(sens["accel"]), t(sens["gravity"]), t(sens["wheel_vel"]),
                        self.action, torch.tensor([sens["yaw_est"]], dtype=torch.float32), self.refs.h)
        out = self.ctl(obs, self.held, self.delay)
        a = out["action"].clamp(-1.0, 1.0)
        cmd = torch.as_tensor(cmd_next, dtype=torch.float32).view(1, 3)
        goal = (cmd @ IK.T + self.scale * a).clamp(-simstub.MAX_W, simstub.MAX_W)
        dw = simstub.MAX_DW * CTRL_DT
        self.wheel_target = self.wheel_target + (goal - self.wheel_target).clamp(-dw, dw)
        self.action, self.cmd_prev = a, cmd
        self.k += 1
        return dict(obs=obs, msg=self.held, delay=self.delay, action=a, raw_action=out["action"],
                    kf_action=out.get("kf_action"), goal=goal, wheel_target=self.wheel_target.clone(),
                    feats=out.get("feats"))
