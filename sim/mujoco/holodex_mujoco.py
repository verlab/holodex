"""HoloDex MuJoCo simulation core.

The robot model is generated from description/holodex_description/config/holodex.yaml and
has 14 passive rollers per wheel, so the omnidirectional motion comes from contact physics,
not from a kinematic shortcut. Wheel commands go through the same inverse kinematics the
ESP32-P4 firmware runs (firmware/esp32_firmware/main/mecanum_kinematics.cpp), and the
encoders are quantised like the AS5600 (4096 ticks/rev) so the odometry stack sees
firmware-like data.
"""
import math
import os
from dataclasses import dataclass

import mujoco
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
SCENE = os.path.join(HERE, "scene.xml")
CONFIG = os.path.join(REPO, "description", "holodex_description", "config", "holodex.yaml")
WHEELS = ("fl", "fr", "rl", "rr")          # firmware order (WheelVelocities / wheel/ticks)
TICKS_PER_REV = 4096


@dataclass
class Twist:
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0


class HolodexSim:
    def __init__(self, scene: str = SCENE, config: str = CONFIG):
        cfg = yaml.safe_load(open(config))
        self.r = cfg["wheels"]["radius"]
        self.k = cfg["kinematics"]["lx"] + cfg["kinematics"]["ly"]
        self.max_w = cfg["wheels"]["limits"]["max_velocity"]
        self.max_dw = cfg["wheels"]["limits"]["max_acceleration"]
        self.model = mujoco.MjModel.from_xml_path(scene)
        self.data = mujoco.MjData(self.model)
        self.act = [self.model.actuator(w).id for w in WHEELS]
        self.qadr = [self.model.jnt_qposadr[self.model.joint(f"{w}_wheel_joint").id] for w in WHEELS]
        self.vadr = [self.model.jnt_dofadr[self.model.joint(f"{w}_wheel_joint").id] for w in WHEELS]
        self.imu_site = self.model.site("imu").id
        self.cmd = Twist()
        self.wheel_target = np.zeros(4)
        self.odom = np.zeros(3)             # x, y, yaw integrated from the encoders (firmware FK)
        self._last_q = None
        self.reset()

    # ------------------------------------------------------------------ kinematics (firmware)
    def inverse_kinematics(self, t: Twist) -> np.ndarray:
        k = self.k * t.wz
        return np.array([t.vx - t.vy - k, t.vx + t.vy + k, t.vx + t.vy - k, t.vx - t.vy + k]) / self.r

    def forward_kinematics(self, w: np.ndarray) -> Twist:
        fl, fr, rl, rr = w
        q = self.r / 4.0
        return Twist(q * (fl + fr + rl + rr), q * (-fl + fr + rl - rr), q / self.k * (-fl + fr - rl + rr))

    # ------------------------------------------------------------------ simulation
    def reset(self, x=0.0, y=0.0, yaw=0.0):
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[0:2] = x, y
        self.data.qpos[3:7] = math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)
        mujoco.mj_forward(self.model, self.data)
        self.wheel_target[:] = 0
        self.odom[:] = x, y, yaw
        self._last_q = self.wheel_angles()
        for _ in range(200):                 # let it settle on the rollers
            mujoco.mj_step(self.model, self.data)
        self._last_q = self.wheel_angles()

    def set_cmd(self, vx=0.0, vy=0.0, wz=0.0):
        self.cmd = Twist(vx, vy, wz)

    def step(self, dt: float = 0.02):
        """Advance `dt` seconds: ramp wheel targets (firmware accel limit), physics, odometry."""
        n = max(1, int(round(dt / self.model.opt.timestep)))
        h = n * self.model.opt.timestep
        goal = np.clip(self.inverse_kinematics(self.cmd), -self.max_w, self.max_w)
        self.wheel_target += np.clip(goal - self.wheel_target, -self.max_dw * h, self.max_dw * h)
        self.data.ctrl[self.act] = self.wheel_target
        for _ in range(n):
            mujoco.mj_step(self.model, self.data)
        self._update_odom(h)

    def _update_odom(self, h):
        q = self.wheel_angles()
        dq = q - self._last_q
        self._last_q = q
        t = self.forward_kinematics(dq / h)
        yaw = self.odom[2]
        self.odom += np.array([(t.vx * math.cos(yaw) - t.vy * math.sin(yaw)) * h,
                               (t.vx * math.sin(yaw) + t.vy * math.cos(yaw)) * h, t.wz * h])

    # ------------------------------------------------------------------ state / sensors
    @property
    def time(self):
        return self.data.time

    def pose(self):
        """Ground-truth (x, y, yaw) of base_link."""
        w, x, y, z = self.data.qpos[3:7]
        return np.array([self.data.qpos[0], self.data.qpos[1], math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))])

    def body_twist(self) -> Twist:
        """Ground-truth twist expressed in base_link."""
        yaw = self.pose()[2]
        vx, vy = self.data.qvel[0:2]
        c, s = math.cos(yaw), math.sin(yaw)
        return Twist(c * vx + s * vy, -s * vx + c * vy, self.data.qvel[5])

    def wheel_angles(self):
        return self.data.qpos[self.qadr].copy()

    def wheel_velocities(self):
        return self.data.qvel[self.vadr].copy()

    def wheel_ticks(self):
        """Accumulated encoder ticks, firmware layout [fl, fr, rl, rr]."""
        return np.floor(self.wheel_angles() / (2 * math.pi) * TICKS_PER_REV).astype(np.int64)

    def imu(self):
        """(quat wxyz, gyro rad/s, accel m/s^2) at the BMI160 site."""
        s = self.data.sensordata
        g = self.model.sensor("imu_gyro").adr[0]
        a = self.model.sensor("imu_accel").adr[0]
        q = self.model.sensor("imu_quat").adr[0]
        return s[q:q + 4].copy(), s[g:g + 3].copy(), s[a:a + 3].copy()
