#!/usr/bin/env python3
"""How much is left to win over the tuned Kalman? odom_stress.py with variants of a ctl@ controller, no new tuning:
  ctl@kf4.pt#oracle   same controller and gains, but fed the TRUE position and heading error at every step (slip is still
                      estimated). No estimator, learned or not, can be expected to do better with these gains.
  ctl@kf4.pt#kg0.05   prior std of the gyro scale state (Ph[1,1]) set to 0.05; the filter's fixed value is 0.012.
Same arguments as odom_stress.py."""
import os
import runpy
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import classical  # noqa: E402
from holodex_env import PRIV  # noqa: E402


class Oracle(classical.Strong):
    def __call__(self, obs, priv, msg=None):
        self.truth = priv[:, PRIV["heading_err"]][:, 0], priv[:, PRIV["pos_err"]], obs[:, 20]
        return super().__call__(obs, priv, msg)

    def _fix_position(self, *a, **k):                       # last step of the estimation, right before the control law
        super()._fix_position(*a, **k)
        h, e, bno = self.truth
        self.b = classical.wrap(h - bno)
        self.x = self.x.clone()
        self.x[:, :2] = e


class Scale(classical.Strong):
    kg_std = 0.012

    def reset(self):
        super().reset()
        self.Ph[:, 1, 1] = self.kg_std ** 2
        self.start["Ph"] = self.Ph.clone()


load0 = classical.load


def load(path, env, odom_kw):
    if "#" not in path:
        return load0(path, env, odom_kw)
    path, var = path.split("#")
    cls = Oracle if var == "oracle" else type("Scale", (Scale,), dict(kg_std=float(var[2:])))
    strong, classical.Strong = classical.Strong, cls
    try:
        return load0(path, env, odom_kw)
    finally:
        classical.Strong = strong


classical.load = load
runpy.run_path(os.path.join(os.path.dirname(os.path.abspath(__file__)), "odom_stress.py"), run_name="__main__")
