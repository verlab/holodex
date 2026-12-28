"""Batched Genesis RL environment: track holonomic velocity commands and hold heading under randomized physics.

Teacher–student setup:
  * obs        — what the real robot has: command, BNO086 gyro/accel, gravity from the fused quaternion,
                 wheel velocities from the encoders, last action. Single step; students stack history themselves.
  * privileged — what only the simulator knows (layout in PRIV): friction per wheel, payload mass, CoM offset,
                 motor torque per wheel, heading error, true body twist.

Action: residual wheel velocities over the firmware IK, in [-1, 1] x action_scale [rad/s]. Zero action = today's
robot. The result goes through the firmware limits (velocity clip + acceleration ramp) like the ESP32 does.

What is randomized, and why (failure modes of the real robot, see docs in the PR):
  * surface / per-wheel friction — sliding grip and rolling resistance of the rollers. Genesis takes
    max(friction_a, friction_b) per contact, so the floor is set to the minimum (0.01) and the surface is modelled
    by scaling the rollers' friction.
  * load-dependent roller rolling friction — CoM offset -> front/rear imbalance -> yaw while strafing.
  * CoM: battery placement error (+ optional payload).
  * stepper torque: speed-dependent limit per wheel; past it the wheel lags the command (lost steps).
  * gyro: bias random walk + scale error (the IMU drift that made the heading PID unreliable).

All tensors live on gs.device, shape (n_envs, ...). Done envs are reset inside step().
"""
import math
import os
import sys
from dataclasses import dataclass, field

import genesis as gs
import genesis.utils.geom as gu
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from demo import K, MAX_DW, MAX_W, MJCF, R, WHEEL_JOINTS, Z0  # noqa: E402  (robot constants from holodex.yaml)

WHEELS = ("fl", "fr", "rl", "rr")
# privileged vector layout
PRIV = dict(friction=slice(0, 4), payload_kg=slice(4, 5), com_offset=slice(5, 8), torque=slice(8, 12),
            heading_err=slice(12, 13), twist=slice(13, 16), rolling=slice(16, 17), pos_err=slice(17, 19))


@dataclass
class EnvCfg:
    dt: float = 0.002                  # physics step [s]; 0.005 is ~2.4x faster, fidelity not yet checked
    ctrl_dt: float = 0.02              # policy period [s] (firmware control loop, 50 Hz)
    episode_s: float = 20.0
    # commands, resampled every cmd_resample_s; within the motion supervisor limits
    cmd_vx: float = 0.4
    cmd_vy: float = 0.3
    cmd_wz: float = 1.0
    cmd_resample_s: float = 3.0
    cmd_zero_prob: float = 0.2         # share of "stand still" commands (v2 at 0.1 crept ~6 mm/s standing)
    cmd_hold_prob: float = 0.0         # chance that a resample keeps the command: errors build up over longer runs
    cmd_full_prob: float = 0.0         # share of fast commands along axes and diagonals (each axis -1, 0 or 1 x 50-100%)
    action_scale: float = 5.0          # rad/s per unit of residual action
    # loop latency (IMU -> Orange Pi -> serial -> ESP32), as a delay of the residual action in control steps, sampled
    # per episode. (0, 0) = none (what every policy so far was trained with). Unmeasured; the real stack is likely 1-4.
    act_delay: tuple = (0, 0)
    # the robot's chain between controller and wheels, and the age of its sensors, as measured on the floor on 2026-12-18
    # (real_replay.py reproduces the robot with it). Off by default: every policy up to s23 was trained without it.
    robot_chain: bool = False
    priv_inflight: bool = False       # robot_chain: the teacher also sees its delay and the wheel commands not applied yet (2026-12-28)
    motor_delay: tuple = (2, 6)        # [control steps] from sending the wheel command to the motors, per episode (robot ~4)
    imu_batch_p: float = 0.4           # share of episodes with the IMU in packets of 112 ms (fw 2.3.4)
    imu_age: tuple = (0.005, 0.03)     # [s] age of the IMU in the others (fw 2.3.5: ~0.01)
    wheel_lim: float = 6.4             # [rad/s] the 4 wheels scaled together (run.py --wheel-max)
    fw_ramp: float = 29.45             # [rad/s^2] ACC 30000 of the firmware
    cmd_wheel: float = 4.0             # [rad/s] commands that need more than this are scaled down: room to correct slip
    # --- domain randomization, sampled at every reset
    friction_surface: tuple = (0.3, 1.2)   # multiplies roller sliding AND rolling friction, same for the 4 wheels
    friction_wheel: tuple = (0.8, 1.2)     # extra per-wheel factor (worn / dirty rollers)
    # rolling friction is load dependent, so CoM offset -> front/rear imbalance -> yaw while strafing (as on the real
    # robot). 1e-2: ~4 mm CoM shift gives 0.27 rad yaw per 2 m of strafe, forward unaffected. Uncalibrated, so
    # randomized; Genesis only has a global setter -> one value for all envs, resampled every rolling_resample_s.
    roller_rolling_friction: tuple = (2e-3, 1e-2)  # [m] torque = coef x normal force; (0, 0) = off
    rolling_resample_s: float = 10.0
    # one value per robot, redrawn at reset: the rollers' coefficient is set to 0 and the floor carries it, because
    # Genesis' per-env friction ratio also scales rolling friction (contact = max of the pair). Half the robots draw
    # log-uniform from the range, half uniform from its upper part (the slippery wheels log-uniform rarely gives).
    rolling_per_env: bool = False
    rolling_log: bool = False              # log-uniform draw, for ranges that reach near-zero slip (good wheels)
    roller_frictionloss: tuple = (1e-4, 1e-4)  # [N m] bearing friction per roller (MJCF default; barely matters)
    roller_damping: tuple = (2e-4, 2e-4)       # [N m s/rad] per roller (MJCF default)
    com_shift_x: tuple = (-0.03, 0.03)     # battery placement error [m]
    com_shift_y: tuple = (-0.02, 0.02)
    payload_kg: tuple = (0.0, 2.0)         # optional point payload on the top plate
    payload_x: tuple = (-0.20, 0.20)
    payload_y: tuple = (-0.10, 0.10)
    payload_z: tuple = (0.00, 0.12)
    # NEMA 23 + TB6600: torque at standstill per wheel, falling linearly to torque_at_max_w x that at MAX_W
    # shortcut: a real stepper that loses sync drops torque abruptly; here it just saturates. Upgrade if the new
    # (stiffer) wheels show stall cascades.
    motor_torque: tuple = (2.0, 3.5)       # [N m]
    torque_at_max_w: float = 0.5
    # velocity gain of the simulated motors [N m s/rad]. 4 lets the wheels lag the command by 2-4% while strafing, which a
    # stepper does not do; 40 follows it (floor_calib.py, 2026-12-19). Default = what every policy up to s25 was trained with.
    motor_kv: float = 4.0
    # sensor noise (BNO086 values from holodex.yaml; encoder noise is a guess)
    gyro_noise: float = 0.003
    gyro_bias: float = 0.0005              # initial bias std [rad/s]
    gyro_bias_walk: float = 2e-4           # bias random walk [rad/s/sqrt(s)] (drift at rest and moving)
    gyro_scale: tuple = (0.98, 1.02)
    accel_noise: float = 0.02
    wheel_vel_noise: float = 0.05
    tilt_limit: float = 0.5                # rad; beyond this the episode terminates
    reward_scales: dict = field(default_factory=lambda: dict(
        track_lin=1.0, track_lin_fine=0.5, track_ang=0.5, heading=0.5, position=0.5, action_rate=-0.01,
        action_l2=-0.001))
    track_sigma_lin: float = 0.02          # (m/s)^2
    track_sigma_ang: float = 0.1           # (rad/s)^2
    heading_sigma: float = 0.005           # rad^2 (e^-1 at ~0.07 rad; 0.05 gave no gradient below ~0.02 rad)
    # v2 tracked heading but let velocity slip: strafe at 0.24 of 0.3 m/s, a few cm/s backwards, creep at rest.
    # So track the position the command asks for too (pos_ref, integrated like heading_ref), plus a narrow speed term.
    track_sigma_lin_fine: float = 0.001    # (m/s)^2, e^-1 at ~3 cm/s
    pos_sigma: float = 0.0025              # m^2, e^-1 at 5 cm
    pos_err_max: float = 0.25              # [m] pos_ref is dragged along beyond this: a big slip stays recoverable
    # teacher v7 did not come back from a 20 cm offset (2026-12-13): the term above is flat there and nothing in training
    # put the robot away from its reference. reward "position_far" = -|e| [m], and the reference jumps now and then.
    ref_jump_p: float = 0.0                # chance per command resample that pos_ref jumps, uniform direction
    ref_jump_max: float = 0.3              # [m] jump length, uniform from 0
    # mid-episode disturbances (2026-12-15), both off by default so every earlier run is unchanged.
    # patch: a sheet of paper / dusty spot under some wheels -> their roller friction x patch_factor for patch_s.
    # Time-based, not spatial: each wheel joins an event with p 0.5 (at least one), a stand-in for crossing a strip.
    patch_rate: float = 0.0                # events per second per robot
    patch_s: tuple = (0.3, 1.5)            # [s] duration
    patch_factor: tuple = (0.1, 0.4)       # multiplies the affected wheels' friction
    # push: an instant body-velocity kick (bump, cable snag), world frame, uniform direction
    push_rate: float = 0.0                 # events per second per robot
    push_v: tuple = (0.05, 0.2)            # [m/s] planar speed added
    push_w: float = 0.5                    # [rad/s] yaw rate added, uniform in +-
    # share of episodes on a robot that needs no correction: top of friction_surface on every wheel, no rolling
    # friction (needs rolling_per_env), battery centred, no payload
    clean_prob: float = 0.0
    # 2026-12-16 (teacher11): append the rope/drag wrench to the privileged vector (4 values, after everything else, so
    # older teachers keep their slice): rope force in the body frame /20 N (2), its yaw torque /5 N m, drag coef /20.
    priv_wrench: bool = False
    # 2026-12-15, the lab tests planned with the advisor (rope, soapy floor, pushes, weight on one side), off by default.
    # tug: someone pulls a rope tied to the edge of the top plate -> constant horizontal world force for tug_s, applied
    # at a point of the plate rim, so it also twists the robot. Not in PRIV (the teacher only sees its effect).
    tug_rate: float = 0.0                  # events per second per robot
    tug_f: tuple = (5.0, 30.0)             # [N]
    tug_s: tuple = (1.0, 4.0)              # [s]
    tug_arm: tuple = (0.0, 0.20)           # [m] attachment point: uniform angle, this distance from the centre
    # drag: a cable / chain dragged on the floor for the whole episode, F = -drag_c * planar velocity
    drag_c: tuple = (0.0, 0.0)             # [N s/m]
    # weak wheel: one motor much weaker (loose coupling, bad driver current) -> it loses steps under load (in PRIV)
    weak_wheel_p: float = 0.0              # chance per episode
    weak_factor: tuple = (0.2, 0.5)        # multiplies that wheel's torque

    def override(self, pairs):
        """["tug_rate=0.1", "tug_f=5,30"]: any field from the command line; a comma makes a tuple."""
        for k, v in (kv.split("=") for kv in pairs):
            assert hasattr(self, k), f"EnvCfg has no {k}"
            setattr(self, k, tuple(float(x) for x in v.split(",")) if "," in v else type(getattr(self, k))(float(v)))
        return self


def wrap(a):
    return torch.remainder(a + math.pi, 2 * math.pi) - math.pi


FLOOR_ROLLING = 0.015                  # [m] floor coefficient with rolling_per_env; its ratio (<= 1) sets the rest
IK = [[c / R for c in row] for row in ((1, -1, -K), (1, 1, K), (1, 1, -K), (1, -1, K))]  # wheel_w = IK @ (vx, vy, wz)
DELAY_MAX = 4                          # [control steps] largest act_delay; fixes the size of the in-flight priv block


class HolodexEnv:
    num_obs = 3 + 3 + 3 + 3 + 4 + 4 + 1  # cmd, gyro, accel, gravity, wheel vel, last action, BNO086 yaw - heading ref
    num_privileged = 19                # see PRIV
    num_actions = 4

    def __init__(self, n_envs: int, cfg: EnvCfg = EnvCfg(), backend: str = "cpu", seed: int = 0,
                 camera_res=None, env_spacing=(0.0, 0.0), viewer=False):
        """camera_res=(w, h) adds self.cam (debug drawing on) for videos; env_spacing only offsets the rendering;
        viewer=True opens Genesis' interactive window (teleop.py)."""
        self.cfg, self.n = cfg, n_envs
        gs.init(backend=getattr(gs, backend), logging_level="warning", seed=seed)
        rolling = max(cfg.roller_rolling_friction) > 0
        self.scene = gs.Scene(**{**dict(
            sim_options=gs.options.SimOptions(dt=cfg.dt),
            rigid_options=gs.options.RigidOptions(enable_self_collision=False, batch_links_info=True,
                                                batch_dofs_info=True, enable_rolling_friction=rolling,
                                                enable_torsional_friction=rolling),   # rolling requires torsional
            vis_options=gs.options.VisOptions(show_world_frame=False), show_viewer=viewer,
            viewer_options=gs.options.ViewerOptions(camera_pos=(-2.0, -2.5, 1.8), camera_lookat=(-0.6, 0.0, 0.1),
                                                    refresh_rate=30)), **self._scene_opts()})
        self.floor = self.scene.add_entity(gs.morphs.Plane(), material=gs.materials.Rigid(
            friction=0.01, **(dict(friction_rolling=FLOOR_ROLLING) if cfg.rolling_per_env else {})))
        self.robot = self.scene.add_entity(gs.morphs.MJCF(file=MJCF, pos=(0, 0, Z0)))
        self.cam = self.scene.add_camera(res=camera_res, fov=40, GUI=False, debug=True) if camera_res else None
        self._add_entities()
        self.scene.build(n_envs=n_envs, env_spacing=env_spacing, n_envs_per_row=1)   # envs in a column along x
        rb, self.dev = self.robot, gs.device
        self.wheel_dofs = [rb.get_joint(j).dofs_idx_local[0] for j in WHEEL_JOINTS]
        rb.set_dofs_kv(torch.full((4,), float(cfg.motor_kv)), self.wheel_dofs)   # 4 = demo.py / MuJoCo actuators
        self.base = rb.get_link("base_link")
        self.roller_links = [[l.idx_local for l in rb.links if l.name.startswith(f"{w}_roller")] for w in WHEELS]
        assert all(len(r) == 14 for r in self.roller_links), "expected 14 rollers per wheel"
        self.roller_dofs = [rb.get_joint(f"{w}_roller_{i:02d}_joint").dofs_idx_local[0] for w in WHEELS for i in range(14)]
        self.roller_geoms = [g.idx for w in self.roller_links for l in w for g in rb.links[l].geoms]
        self.rolling_steps = max(1, int(cfg.rolling_resample_s / cfg.ctrl_dt))
        self.rolling, self.global_step = 0.0, 0
        self.rolling_on = rolling              # built with rolling friction: 0 can then be set too
        self.n_sub = max(1, round(cfg.ctrl_dt / cfg.dt))
        self.max_steps = int(cfg.episode_s / cfg.ctrl_dt)
        self.cmd_steps = int(cfg.cmd_resample_s / cfg.ctrl_dt)

        self.solver = self.scene.sim.rigid_solver
        self.base_mass0 = self.solver.get_links_mass([self.base.idx])[0, 0].item()
        self.base_com0 = self.solver.get_links_COM([self.base.idx])[0, 0].clone()
        self.qpos0 = rb.get_qpos()[0].clone()
        # firmware IK as a matrix: wheel_w = IK @ (vx, vy, wz)
        self.IK = torch.tensor(IK, device=self.dev, dtype=gs.tc_float)

        z = lambda *s: torch.zeros(n_envs, *s, device=self.dev, dtype=gs.tc_float)  # noqa: E731
        self.cmd, self.action, self.last_action, self.wheel_target = z(3), z(4), z(4), z(4)
        self.friction, self.payload_m, self.com_offset, self.torque0 = z(4), z(1), z(3), z(4)
        self.gyro_b, self.gyro_k = z(3), z(1)
        self.last_vel, self.acc_w, self.heading_ref, self.yaw_est = z(3), z(3), z(), z()
        self.yaw_prev = z()
        self.pos_ref = z(2)
        self.patch_mul = torch.ones(n_envs, 4, device=self.dev, dtype=gs.tc_float)
        self.patch_left = torch.zeros(n_envs, dtype=torch.long, device=self.dev)
        self.tug_left = torch.zeros(n_envs, dtype=torch.long, device=self.dev)
        self.tug_F, self.tug_p, self.drag = z(2), z(2), z(1)       # world force, body-frame lever, drag coefficient
        self.wrench = None                                         # (force, torque) per env, held over the substeps
        self.weak = torch.zeros(n_envs, dtype=torch.bool, device=self.dev)         # one wheel weakened (weak_wheel_p)
        self.since_push = torch.full((n_envs,), 10 ** 6, dtype=torch.long, device=self.dev)  # control steps
        assert cfg.act_delay[1] <= DELAY_MAX, f"act_delay up to {DELAY_MAX} steps"
        self.act_buf = z(DELAY_MAX + 1, 4)                         # past actions, newest first
        self.act_k = torch.zeros(n_envs, dtype=torch.long, device=self.dev)
        # with latency the teacher also gets the actions still in flight (+ the delay), appended after PRIV so older
        # teachers keep their slice; without latency the privileged vector is unchanged
        self.n_delay = int(cfg.act_delay[1])
        if cfg.robot_chain:
            assert cfg.act_delay[1] == 0 and cfg.motor_delay[1] <= 8, "use motor_delay (up to 8 steps) instead of act_delay"
            self.m_k = torch.zeros(n_envs, dtype=torch.long, device=self.dev)
            self.sent, self.pulses = (torch.zeros(k, n_envs, 4, device=self.dev) for k in (9, 3))     # newest first
            self.fw, self.imu_hist = z(4), torch.zeros(9, n_envs, 10, device=self.dev)      # older than imu_now
            self.imu_now, self.imu_new = z(10), torch.ones(n_envs, dtype=torch.bool, device=self.dev)
            self.imu_batch, self.imu_phase = torch.zeros(n_envs, dtype=torch.bool, device=self.dev), z(1)[:, 0]
            self.imu_lag = z(1)[:, 0]
        self.num_privileged = HolodexEnv.num_privileged + (4 * DELAY_MAX + 1 if self.n_delay else 0) + \
            (4 if cfg.priv_wrench else 0) + (37 if cfg.priv_inflight else 0)
        assert not cfg.priv_inflight or cfg.robot_chain, "priv_inflight needs robot_chain"
        self.step_count = torch.zeros(n_envs, dtype=torch.long, device=self.dev)
        self.g_world = torch.tensor([0.0, 0.0, -9.81], device=self.dev, dtype=gs.tc_float)
        if cfg.rolling_per_env:
            self.rolling = z(1)
            self.solver.set_geoms_friction_rolling(0.0, self.roller_geoms)
        self._post_build()
        self._resample_rolling()
        self.reset_idx(torch.arange(n_envs, device=self.dev))

    # ------------------------------------------------------------------ subclass hooks (depth_env.py); no-ops here
    def _scene_opts(self):
        return {}            # overrides of the gs.Scene kwargs (renderer, vis_options)

    def _add_entities(self):
        pass                 # extra entities / cameras, before scene.build

    def _post_build(self):
        pass                 # extra state, before the first reset_idx

    # ------------------------------------------------------------------ helpers
    def _u(self, rng, *shape):
        lo, hi = rng
        return lo + (hi - lo) * torch.rand(*shape, device=self.dev, dtype=gs.tc_float)

    def _new_cmd(self, k):
        c = self.cfg
        cmd = torch.stack([self._u((-c.cmd_vx, c.cmd_vx), k), self._u((-c.cmd_vy, c.cmd_vy), k),
                           self._u((-c.cmd_wz, c.cmd_wz), k)], -1)
        if c.cmd_full_prob > 0:
            full = torch.randint(-1, 2, (k, 3), device=self.dev) * self._u((0.5, 1.0), k, 1)
            full = full * torch.tensor((c.cmd_vx, c.cmd_vy, c.cmd_wz), device=self.dev)
            cmd = torch.where(torch.rand(k, 1, device=self.dev) < c.cmd_full_prob, full, cmd)
        return self.fit_cmd(cmd * (torch.rand(k, 1, device=self.dev) >= c.cmd_zero_prob))

    def fit_cmd(self, cmd):
        """Commands the wheel limit allows (robot_chain), same direction; unchanged otherwise."""
        if not self.cfg.robot_chain:
            return cmd
        peak = (cmd @ self.IK.T).abs().amax(-1, keepdim=True)
        return cmd * (self.cfg.cmd_wheel / peak.clamp(min=1e-6)).clamp(max=1.0)

    def _sample_cmd(self, envs):
        self.cmd[envs] = self._new_cmd(len(envs))

    def _resample_rolling(self):
        if self.cfg.rolling_per_env:
            return                               # drawn in reset_idx
        lo, hi = self.cfg.roller_rolling_friction
        self.rolling = (math.exp(self._u((math.log(lo), math.log(hi)), 1).item()) if self.cfg.rolling_log
                        else self._u((lo, hi), 1).item())
        if self.rolling > 0 or self.rolling_on:
            self.solver.set_geoms_friction_rolling(self.rolling, self.roller_geoms)

    def yaw(self):
        w, x, y, z = self.robot.get_quat().T
        return torch.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

    # ------------------------------------------------------------------ reset / randomization
    def reset_idx(self, envs):
        if len(envs) == 0:
            return
        c, k, rb = self.cfg, len(envs), self.robot
        rb.set_qpos(self.qpos0.repeat(k, 1), envs_idx=envs, zero_velocity=True)
        # friction: surface factor x per-wheel factor, applied to the 14 rollers of each wheel
        self.friction[envs] = self._u(c.friction_surface, k, 1) * self._u(c.friction_wheel, k, 4)
        clean = (torch.rand(k, 1, device=self.dev) < c.clean_prob) if c.clean_prob > 0 else None
        if clean is not None:
            self.friction[envs] = torch.where(clean, torch.full_like(self.friction[envs], c.friction_surface[1]),
                                              self.friction[envs])
        if c.rolling_per_env:
            lo, hi = c.roller_rolling_friction
            r = torch.where(torch.rand(k, 1, device=self.dev) < 0.5, self._u((max(lo, 0.2 * hi), hi), k, 1),
                            torch.exp(self._u((math.log(lo), math.log(hi)), k, 1)))
            if clean is not None:
                r = torch.where(clean, torch.zeros_like(r), r)
            self.rolling[envs] = r
            # x surface friction, as the global path does through the rollers' ratio (per-wheel factor averaged)
            self.solver.set_geoms_friction_ratio(r * self.friction[envs].mean(-1, keepdim=True) / FLOOR_ROLLING,
                                                 [self.floor.geoms[0].idx], envs_idx=envs)
        links = [l for w in self.roller_links for l in w]
        rb.set_friction_ratio(self.friction[envs].repeat_interleave(14, dim=1), links, envs_idx=envs)
        rb.set_dofs_frictionloss(self._u(c.roller_frictionloss, k, 56), self.roller_dofs, envs_idx=envs)
        rb.set_dofs_damping(self._u(c.roller_damping, k, 56), self.roller_dofs, envs_idx=envs)
        # CoM: battery placement error, plus a point payload -> new base mass and CoM
        # shortcut: payload inertia ignored; add the parallel-axis term if heavy payloads matter
        m = self._u(c.payload_kg, k, 1)
        p = torch.stack([self._u(c.payload_x, k), self._u(c.payload_y, k), self._u(c.payload_z, k)], -1)
        shift = torch.stack([self._u(c.com_shift_x, k), self._u(c.com_shift_y, k), torch.zeros(k, device=self.dev)], -1)
        if clean is not None:
            m, shift = m * ~clean, shift * ~clean
        m0 = self.base_mass0
        com = (m0 * (self.base_com0 + shift) + m * p) / (m0 + m)
        self.solver.set_links_mass(m0 + m, [self.base.idx], envs_idx=envs)
        self.solver.set_links_COM(com[:, None, :], [self.base.idx], envs_idx=envs)
        self.payload_m[envs], self.com_offset[envs] = m, com - self.base_com0
        self.torque0[envs] = self._u(c.motor_torque, k, 4)
        if c.weak_wheel_p > 0:
            weak = torch.rand(k, device=self.dev) < c.weak_wheel_p
            if clean is not None:
                weak &= ~clean[:, 0]
            self.weak[envs] = weak
            onehot = torch.nn.functional.one_hot(torch.randint(0, 4, (k,), device=self.dev), 4).bool() & weak[:, None]
            self.torque0[envs] = torch.where(onehot, self.torque0[envs] * self._u(c.weak_factor, k, 1),
                                             self.torque0[envs])
        if c.drag_c[1] > 0:                  # only then: random draws stay as before when every new term is off
            self.drag[envs] = self._u(c.drag_c, k, 1) * (~clean if clean is not None else 1.0)
        else:
            self.drag[envs] = 0.0
        self.tug_left[envs], self.tug_F[envs] = 0, 0.0
        self.since_push[envs] = 10 ** 6
        self.gyro_b[envs] = c.gyro_bias * torch.randn(k, 3, device=self.dev)
        self.gyro_k[envs] = self._u(c.gyro_scale, k, 1)
        for t in (self.wheel_target, self.action, self.last_action, self.last_vel, self.acc_w, self.heading_ref,
                  self.yaw_est, self.yaw_prev):
            t[envs] = 0.0                    # heading_ref = yaw_est = 0 = yaw of qpos0
        self.pos_ref[envs] = self.qpos0[:2]
        self.patch_mul[envs], self.patch_left[envs] = 1.0, 0     # friction itself was just set above
        self.act_buf[envs] = 0.0
        self.act_k[envs] = torch.randint(int(c.act_delay[0]), int(c.act_delay[1]) + 1, (k,), device=self.dev)
        if c.robot_chain:
            self.m_k[envs] = torch.randint(int(c.motor_delay[0]), int(c.motor_delay[1]) + 1, (k,), device=self.dev)
            self.sent[:, envs], self.pulses[:, envs], self.fw[envs], self.imu_new[envs] = 0.0, 0.0, 0.0, True
            self.imu_batch[envs] = torch.rand(k, device=self.dev) < c.imu_batch_p
            self.imu_phase[envs], self.imu_lag[envs] = self._u((0.0, 0.112), k), self._u(c.imu_age, k)
        self.step_count[envs] = 0
        self._sample_cmd(envs)

    def reset(self):
        self.reset_idx(torch.arange(self.n, device=self.dev))
        return self.observe()

    # ------------------------------------------------------------------ step
    def step(self, action: torch.Tensor):
        c = self.cfg
        self.last_action[:] = self.action
        self.action[:] = action.clamp(-1.0, 1.0)
        self.act_buf = torch.roll(self.act_buf, 1, 1)
        self.act_buf[:, 0] = self.action
        applied = self.act_buf[torch.arange(self.n, device=self.dev), self.act_k]     # action from act_k steps ago
        goal = (self.cmd @ self.IK.T + c.action_scale * applied).clamp(-MAX_W, MAX_W)
        dw = MAX_DW * c.ctrl_dt                                   # firmware acceleration ramp
        self.wheel_target += (goal - self.wheel_target).clamp(-dw, dw)
        wheels = self.wheel_target
        if c.robot_chain:
            peak = wheels.abs().amax(-1, keepdim=True)
            out = wheels * (c.wheel_lim / peak.clamp(min=1e-6)).clamp(max=1.0)
            self.sent = torch.cat([out[None], self.sent[:-1]])
            dw = c.fw_ramp * c.ctrl_dt
            wheels = self.fw = self.fw + (self.sent[self.m_k, torch.arange(self.n, device=self.dev)] - self.fw).clamp(-dw, dw)
            self.pulses = torch.cat([self.fw[None], self.pulses[:-1]])
            self.imu_hist = torch.cat([self.imu_now[None], self.imu_hist[:-1]])
        w_now = self.robot.get_dofs_velocity(self.wheel_dofs).abs().clamp(max=MAX_W)
        tau = self.torque0 * (1 - (1 - c.torque_at_max_w) * w_now / MAX_W)
        self.robot.set_dofs_force_range(-tau, tau, self.wheel_dofs)
        self.robot.control_dofs_velocity(wheels, self.wheel_dofs)
        for i in range(self.n_sub):
            if self.wrench is not None:                           # Genesis clears external forces after each step
                self.solver.apply_links_external_wrench(self.wrench[0], self.wrench[1], [self.base.idx])
            self.scene.step(update_visualizer=i == self.n_sub - 1)   # a viewer only needs the last substep
        self.step_count += 1
        vel_w = self.robot.get_vel()
        self.acc_w = (vel_w - self.last_vel) / c.ctrl_dt          # shortcut: 50 Hz finite difference, BNO086 is 200 Hz
        self.last_vel = vel_w
        # position the command asks for: body-frame cmd rotated by the commanded heading
        ch, sh = torch.cos(self.heading_ref), torch.sin(self.heading_ref)
        self.pos_ref += torch.stack([ch * self.cmd[:, 0] - sh * self.cmd[:, 1],
                                     sh * self.cmd[:, 0] + ch * self.cmd[:, 1]], -1) * c.ctrl_dt
        d = self.pos_ref - self.robot.get_pos()[:, :2]
        self.pos_ref -= d * (1 - c.pos_err_max / d.norm(dim=-1, keepdim=True).clamp(min=c.pos_err_max))
        self.heading_ref += self.cmd[:, 2] * c.ctrl_dt            # heading the command asks for
        self.gyro_b += c.gyro_bias_walk * math.sqrt(c.ctrl_dt) * torch.randn_like(self.gyro_b)
        # BNO086 game rotation vector yaw (no magnetometer): integrated gyro, so it inherits bias and scale error
        # integrate the true yaw change over the step (the BNO integrates at ~400 Hz; Euler on the 50 Hz rate drifted)
        yaw = self.yaw()
        self.yaw_est += self.gyro_k[:, 0] * wrap(yaw - self.yaw_prev) + self.gyro_b[:, 2] * c.ctrl_dt
        self.yaw_prev = yaw
        self.global_step += 1
        if self.global_step % self.rolling_steps == 0:
            self._resample_rolling()
        if c.patch_rate > 0 or c.push_rate > 0 or c.tug_rate > 0 or c.drag_c[1] > 0:
            self._disturb()
        else:
            self.wrench = None

        obs, priv = self.observe()
        rew, terms = self._reward(priv)
        grav = obs[:, 9:12]
        fell = grav[:, :2].norm(dim=-1) > 9.81 * math.sin(c.tilt_limit)
        time_out = self.step_count >= self.max_steps
        done = fell | time_out
        resample = (self.step_count % self.cmd_steps == 0) & ~done
        if c.cmd_hold_prob > 0:
            resample = resample & (torch.rand(self.n, device=self.dev) >= c.cmd_hold_prob)
        self.cmd.copy_(torch.where(resample[:, None], self._new_cmd(self.n), self.cmd))  # masked: no host sync
        if c.ref_jump_p > 0:                                      # after the reward: the robot is not charged this step
            ang, mag = self._u((0.0, 2 * math.pi), self.n), self._u((0.0, c.ref_jump_max), self.n)
            mag = mag * (resample & (torch.rand(self.n, device=self.dev) < c.ref_jump_p))
            self.pos_ref += torch.stack([mag * torch.cos(ang), mag * torch.sin(ang)], -1)
            obs, priv = self.observe()
        envs = done.nonzero().flatten()                           # the one sync left: Genesis setters need indices
        if len(envs):
            self.reset_idx(envs)
            obs, priv = self.observe()                            # first obs of the new episodes
        return obs, priv, rew, done, dict(time_out=time_out, fell=fell, rew_terms=terms)

    def _disturb(self):
        """Friction patches and pushes (EnvCfg.patch_*, push_*). Host syncs only when an event starts or ends."""
        c, n, rb = self.cfg, self.n, self.robot
        if c.patch_rate > 0:
            ending = self.patch_left == 1
            self.patch_left = (self.patch_left - 1).clamp(min=0)
            start = (self.patch_left == 0) & ~ending & (torch.rand(n, device=self.dev) < c.patch_rate * c.ctrl_dt)
            changed = (start | ending).nonzero().flatten()
            if len(changed):
                st = start[changed]
                k = len(changed)
                mask = torch.rand(k, 4, device=self.dev) < 0.5
                mask[torch.arange(k, device=self.dev), torch.randint(0, 4, (k,), device=self.dev)] = True
                mul = torch.where(mask, self._u(c.patch_factor, k, 1), torch.ones(k, 4, device=self.dev))
                self.patch_mul[changed] = torch.where(st[:, None], mul, torch.ones_like(mul))
                steps = (self._u(c.patch_s, k) / c.ctrl_dt).long().clamp(min=2)
                self.patch_left[changed] = torch.where(st, steps, torch.zeros_like(steps))
                links = [l for w in self.roller_links for l in w]
                rb.set_friction_ratio((self.friction[changed] * self.patch_mul[changed]).repeat_interleave(14, dim=1),
                                      links, envs_idx=changed)
        if c.push_rate > 0:
            self.since_push += 1
            hit = (torch.rand(n, device=self.dev) < c.push_rate * c.ctrl_dt).nonzero().flatten()
            self.since_push[hit] = 0
            if len(hit):
                k = len(hit)
                ang, mag = self._u((0.0, 2 * math.pi), k), self._u(c.push_v, k)
                v = rb.get_dofs_velocity(envs_idx=hit)[:, :6].clone()          # free joint: lin xyz, ang xyz (world)
                v[:, 0] += mag * torch.cos(ang)
                v[:, 1] += mag * torch.sin(ang)
                v[:, 5] += self._u((-c.push_w, c.push_w), k)
                rb.set_dofs_velocity(v, dofs_idx_local=list(range(6)), envs_idx=hit)
        if c.tug_rate > 0 or c.drag_c[1] > 0:
            self._wrench()
        else:
            self.wrench = None                                    # a level without them follows one with them

    def calm(self, settle_s=1.0, min_friction=0.3):
        """Robots in the nominal regime, where the Kalman controller is already good: the usual randomized physics,
        but no friction patch, rope pull, push in the last settle_s, weak wheel or floor below min_friction (the old
        training range). Training-only label (finetune_student --res-l2-calm); the policy never sees it."""
        return (self.patch_left == 0) & (self.tug_left == 0) & (self.since_push * self.cfg.ctrl_dt > settle_s) & \
            ~self.weak & (self.friction.mean(-1) >= min_friction)

    def _wrench(self):
        """Rope pull and cable drag (EnvCfg.tug_*, drag_c) as one world wrench on the base, for the next control step."""
        c, n = self.cfg, self.n
        if c.tug_rate > 0:
            self.tug_left = (self.tug_left - 1).clamp(min=0)
            start = (self.tug_left == 0) & (torch.rand(n, device=self.dev) < c.tug_rate * c.ctrl_dt)
            ang, mag = self._u((0.0, 2 * math.pi), n), self._u(c.tug_f, n)
            F = torch.stack([mag * torch.cos(ang), mag * torch.sin(ang)], -1)
            arm_a, arm_r = self._u((0.0, 2 * math.pi), n), self._u(c.tug_arm, n)
            lever = torch.stack([arm_r * torch.cos(arm_a), arm_r * torch.sin(arm_a)], -1)
            self.tug_F = torch.where(start[:, None], F, self.tug_F * (self.tug_left > 0)[:, None])
            self.tug_p = torch.where(start[:, None], lever, self.tug_p)
            steps = (self._u(c.tug_s, n) / c.ctrl_dt).long().clamp(min=1)
            self.tug_left = torch.where(start, steps, self.tug_left)
        v = self.robot.get_vel()[:, :2]
        Fxy = self.tug_F - self.drag * v                          # drag acts at the centre
        yaw = self.yaw()
        cy, sy = torch.cos(yaw), torch.sin(yaw)
        rx = cy * self.tug_p[:, 0] - sy * self.tug_p[:, 1]        # lever in world
        ry = sy * self.tug_p[:, 0] + cy * self.tug_p[:, 1]
        tz = rx * self.tug_F[:, 1] - ry * self.tug_F[:, 0]
        zero = torch.zeros_like(tz)
        force = torch.stack([Fxy[:, 0], Fxy[:, 1], zero], -1)[:, None, :]
        torque = torch.stack([zero, zero, tz], -1)[:, None, :]
        self.wrench = (force, torque)

    def observe(self):
        c = self.cfg
        q = self.robot.get_quat()
        v = gu.inv_transform_by_quat(self.robot.get_vel(), q)
        w = gu.inv_transform_by_quat(self.robot.get_ang(), q)
        twist = torch.cat([v[:, :2], w[:, 2:3]], -1)
        accel = gu.inv_transform_by_quat(self.acc_w - self.g_world, q)  # specific force, +9.81 z at rest
        gravity = gu.inv_transform_by_quat(self.g_world.expand(self.n, 3), q)
        gyro = self.gyro_k * w + self.gyro_b + c.gyro_noise * torch.randn_like(w)
        accel = accel + c.accel_noise * torch.randn_like(accel)
        wheel_vel = self.robot.get_dofs_velocity(self.wheel_dofs)
        if c.robot_chain:                                       # the robot reads back the pulses, 3 steps after sending
            wheel_vel = self.pulses[(2 - self.m_k).clamp(min=0), torch.arange(self.n, device=self.dev)]
        wheel_vel = wheel_vel + c.wheel_vel_noise * torch.randn_like(wheel_vel)
        yaw = self.yaw()
        heading_err = wrap(yaw - self.heading_ref)
        e = self.robot.get_pos()[:, :2] - self.pos_ref                 # position error in the body frame
        cy, sy = torch.cos(yaw), torch.sin(yaw)
        pos_err = torch.stack([cy * e[:, 0] + sy * e[:, 1], -sy * e[:, 0] + cy * e[:, 1]], -1)
        yaw_est = self.yaw_est
        if c.robot_chain:
            m = self._late_imu(torch.cat([gyro, accel, gravity, yaw_est[:, None]], -1))
            gyro, accel, gravity, yaw_est = m[:, :3], m[:, 3:6], m[:, 6:9], m[:, 9]
        yaw_obs = wrap(yaw_est - self.heading_ref)
        obs = torch.cat([self.cmd, gyro, accel, gravity, wheel_vel, self.action, yaw_obs[:, None]], -1)
        # x100: O(1) for the network
        rolling = self.rolling * 100 if c.rolling_per_env else torch.full((self.n, 1), self.rolling * 100, device=self.dev)
        priv = torch.cat([self.friction * self.patch_mul, self.payload_m, self.com_offset, self.torque0, heading_err[:, None], twist,
                          rolling, pos_err], -1)
        if self.n_delay:
            D = DELAY_MAX
            fly = torch.arange(D, device=self.dev)[None] < self.act_k[:, None]       # issued but not yet applied
            priv = torch.cat([priv, (self.act_buf[:, :D] * fly[..., None]).flatten(1), self.act_k[:, None] / D], -1)
        if c.priv_wrench:
            yaw = self.yaw()
            cy, sy = torch.cos(yaw), torch.sin(yaw)
            F = self.tug_F
            fb = torch.stack([cy * F[:, 0] + sy * F[:, 1], -sy * F[:, 0] + cy * F[:, 1]], -1)   # world -> body
            tz = self.tug_p[:, 0] * fb[:, 1] - self.tug_p[:, 1] * fb[:, 0]                   # lever x force, body
            priv = torch.cat([priv, fb / 20.0, tz[:, None] / 5.0, self.drag / 20.0], -1)
        if c.priv_inflight:                                      # the next step applies sent[m_k - 1] of now: slots 0..m_k-1 are in flight
            fly = (torch.arange(8, device=self.dev)[None] < self.m_k[:, None]).float()
            priv = torch.cat([priv, (self.sent[:8].transpose(0, 1) * fly[..., None] / c.wheel_lim).flatten(1),
                              self.fw / c.wheel_lim, self.m_k[:, None] / 8.0], -1)
        return obs, priv

    def _late_imu(self, now):
        """The IMU sample the controller has (robot_chain): packets of 112 ms, or each sample at once."""
        self.imu_now = now
        self.imu_hist = torch.where(self.imu_new[None, :, None], now[None], self.imu_hist)       # new episode
        self.imu_new = torch.zeros_like(self.imu_new)
        dt = self.cfg.ctrl_dt
        age = torch.where(self.imu_batch, torch.remainder(self.global_step * dt - self.imu_phase, 0.112) + 0.006, self.imu_lag) / dt
        i, ar = age.long(), torch.arange(self.n, device=self.dev)
        h = torch.cat([now[None], self.imu_hist])
        return torch.lerp(h[i, ar], h[i + 1, ar], (age - i)[:, None])

    def _reward(self, priv):
        c, s = self.cfg, self.cfg.reward_scales
        twist, h = priv[:, PRIV["twist"]], priv[:, PRIV["heading_err"]][:, 0]
        terms = dict(
            track_lin=torch.exp(-((twist[:, :2] - self.cmd[:, :2]) ** 2).sum(-1) / c.track_sigma_lin),
            track_lin_fine=torch.exp(-((twist[:, :2] - self.cmd[:, :2]) ** 2).sum(-1) / c.track_sigma_lin_fine),
            position=torch.exp(-(priv[:, PRIV["pos_err"]] ** 2).sum(-1) / c.pos_sigma),
            position_far=-priv[:, PRIV["pos_err"]].norm(dim=-1),
            track_ang=torch.exp(-(twist[:, 2] - self.cmd[:, 2]) ** 2 / c.track_sigma_ang),
            heading=torch.exp(-h ** 2 / c.heading_sigma),
            heading_far=-h.abs(),                                 # as position_far: J counts 1 cm and 0.01 rad alike (2026-12-28)
            action_rate=((self.action - self.last_action) ** 2).sum(-1),
            action_l2=(self.action ** 2).sum(-1),
        )
        rew = sum(s.get(k, 0.0) * v for k, v in terms.items()) * c.ctrl_dt
        return rew, terms
