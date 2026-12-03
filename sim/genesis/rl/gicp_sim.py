#!/usr/bin/env python3
"""The robot's scan-matching odometry (pointcloud_odometry: pixel-stride filter + small_gicp VGICP frame-to-submap) run
on simulated Orbbec depth frames, against the sim ground truth. Calibrates the synthetic odometry model (train_student.Odom).

Replicates pointcloud_filter_component.cpp + icp_odometry_component.cpp with config/params.yaml, line by line (see
RobotIcp), using the Python binding of the vendored small_gicp (pointcloud_odometry/third_party/small_gicp, 1.0.1 with
the N_hits patch; build it into the venv with `uv pip install <copy of that dir>`). Depth: DepthEnv at the resolution the
driver publishes (640x480), its sensor_model noise, nominal extrinsic in the pipeline (the sim mount has DepthCfg
jitter). Initial guess: wheel odometry (mecanum FK of the true wheel speeds, blind to roller slip), as /odom/wheel.
The robot is driven by the firmware IK (zero residual), fixed physics as record_compare (CoM +3 cm). Frames at 20 Hz.

  python sim/genesis/rl/gicp_sim.py --backend amdgpu                       # all scenes x motions -> runs/gicp_sim/
  python sim/genesis/rl/gicp_sim.py --scenes room_clutter --motions spin_1 --seconds 5 --n-envs 1   # smoke test
  python sim/genesis/rl/gicp_sim.py --analyze-only                         # re-print tables from runs/gicp_sim/*.npz
"""
import argparse
import glob
import json
import math
import os
import sys
import time

import numpy as np
import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

# ---------------------------------------------------------------------------------------------------- robot parameters
# pointcloud_odometry/config/params.yaml (the launch file loads it: launch/pointcloud_odometry.launch.py:11,50,60)
P = dict(
    stride_u=8, stride_v=8,              # params.yaml:6-7 (README says 11: stale)
    min_range=0.4, max_range=3.8,        # params.yaml:8-9, test on optical z (filter.cpp:162)
    voxel_resolution=0.15,               # params.yaml:24, GaussianVoxelMap leaf (icp.cpp:268)
    keyframe_delta_trans=0.15,           # params.yaml:36
    keyframe_delta_rot=math.radians(8.0),  # params.yaml:37
    num_threads=4,                       # params.yaml:38
    max_iterations=30,                   # params.yaml:39
    # params.yaml:40 max_corr_dist 0.30 (0.50 while LOST, icp.cpp:306-310) goes into setting.max_correspondence_distance,
    # in v1 small_gicp::align(GaussianVoxelMap, ...) ignored it (default 1.0 m). In v2 Registration sets rejector directly.
    max_corr_dist_effective=1.0,
    max_corr_dist_lost=0.50,
    translation_eps=1e-3,
    rotation_eps=math.radians(0.1),
    use_imu_guess=False,
    planar_constraint=False,
    fix_twist=False,
    degen_threshold=0.0,
    gate_base_trans=0.08, gate_base_rot=math.radians(5.0),     # params.yaml:30-31
    gate_lost_trans=0.30, gate_lost_rot=math.radians(25.0),    # params.yaml:32-33
    gate_slip_ratio=0.5,                 # params.yaml:34
    k_neighbors=20,                      # icp.cpp:263
    min_points=40,                       # icp.cpp:225
    inlier_good=0.25, inlier_keyframe=0.35, lost_after=10,     # icp.cpp:360, 432, 378
    guess_max_step=0.10, sample_max_dt=0.10,                   # icp.cpp:204, 157
)
# V2 overrides matching updated pointcloud_odometry/config/params.yaml and icp_odometry_component.cpp
P_V2 = dict(
    max_corr_dist_effective=0.30,
    max_corr_dist_lost=0.50,
    translation_eps=0.005,
    rotation_eps=math.radians(0.5),
    keyframe_delta_rot=math.radians(5.0),
    use_imu_guess=True,
    planar_constraint=True,
    fix_twist=True,
    degen_threshold=2.0,
)
# extrinsic: base_link -> camera_link (holodex.urdf:56, holodex.yaml camera_link), use_tf_extrinsic true (params.yaml:23)
CAM_XYZ = (0.233, 0.0, 0.0996)

SCENES = dict(  # name -> (DepthCfg.scene_p one-hot: clutter, wall, empty), room_p
    room_clutter=((1.0, 0.0, 0.0), 1.0), clutter=((1.0, 0.0, 0.0), 0.0), room=((0.0, 0.0, 1.0), 1.0),
    wall=((0.0, 1.0, 0.0), 0.0), empty=((0.0, 0.0, 1.0), 0.0))


def shuttle(cmd, leg_m=0.6):
    """+cmd / -cmd legs of leg_m metres (bounded: obstacles and walls have no collision)."""
    s = leg_m / math.hypot(cmd[0], cmd[1])
    return [(s, cmd), (s, tuple(-c for c in cmd))]


MOTIONS = {  # name -> list of (seconds, cmd), repeated to fill --seconds; "seq80" = record_compare's sequence
    "stand": [(1.0, (0.0, 0.0, 0.0))],
    "fwd_0.3": shuttle((0.3, 0.0, 0.0)), "strafe_0.3": shuttle((0.0, 0.3, 0.0)), "diag_0.3": shuttle((0.21, 0.21, 0.0)),
    "spin_1": [(1.0, (0.0, 0.0, 1.0))], "fwdturn_1": [(1.0, (0.3, 0.0, 1.0))],
    "fwd_0.5": shuttle((0.5, 0.0, 0.0)), "strafe_0.5": shuttle((0.0, 0.5, 0.0)),
    "spin_2": [(1.0, (0.0, 0.0, 2.0))], "fwdturn_2": [(1.0, (0.5, 0.0, 2.0))], "spin_3": [(1.0, (0.0, 0.0, 3.0))],
    "fwd_0.8": shuttle((0.8, 0.0, 0.0)), "strafe_0.8": shuttle((0.0, 0.8, 0.0)),
    "seq80": None}


# ---------------------------------------------------------------------------------------------------- SE(3) helpers
def iso(R=None, t=None):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    if t is not None:
        T[:3, 3] = t
    return T


def rotz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def angle(R):
    return math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2)))


def inv(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def quat_to_R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def yaw_of(T):
    return math.atan2(T[1, 0], T[0, 0])


def project_to_se2(T):
    """projectToSE2 (recovery_utils.hpp): z = 0, roll = 0, pitch = 0, keep (x, y, yaw)."""
    return iso(rotz(yaw_of(T)), (T[0, 3], T[1, 3], 0.0))


def compose_wheel_imu_delta(delta_wheel, imu_dyaw):
    """composeWheelImuDelta (recovery_utils.hpp): wheel body translation + IMU yaw rotation."""
    return iso(rotz(imu_dyaw), delta_wheel[:3, 3])


def integrate_imu_yaw_delta(buf_t, buf_w, t_from, t_to, max_gap=0.10):
    """integrateImuYawDelta (recovery_utils.hpp): trapezoidal integration of base_link wz over [t_from, t_to]."""
    if not buf_t or t_to < t_from:
        return None
    if abs(t_to - t_from) < 1e-9:
        return 0.0
    if buf_t[0] > t_from + max_gap or buf_t[-1] < t_to - max_gap:
        return None
    import bisect

    def sample_at(t):
        if t <= buf_t[0]:
            return buf_w[0]
        if t >= buf_t[-1]:
            return buf_w[-1]
        idx = bisect.bisect_left(buf_t, t)
        if idx == 0:
            return buf_w[0]
        t0_, t1_ = buf_t[idx - 1], buf_t[idx]
        if t1_ - t0_ <= 1e-12:
            return buf_w[idx]
        alpha = (t - t0_) / (t1_ - t0_)
        return buf_w[idx - 1] + alpha * (buf_w[idx] - buf_w[idx - 1])

    s = 0.0
    prev_t, prev_w = t_from, sample_at(t_from)
    idx = bisect.bisect_right(buf_t, t_from)
    n = len(buf_t)
    while idx < n and buf_t[idx] < t_to:
        dt_seg = buf_t[idx] - prev_t
        if dt_seg > max_gap:
            return None
        if dt_seg > 0.0:
            s += 0.5 * (prev_w + buf_w[idx]) * dt_seg
            prev_t, prev_w = buf_t[idx], buf_w[idx]
        idx += 1
    tail_dt = t_to - prev_t
    if tail_dt > max_gap:
        return None
    s += 0.5 * (prev_w + sample_at(t_to)) * tail_dt
    return s if math.isfinite(s) else None


# ---------------------------------------------------------------------------------------------------- the robot pipeline
class RobotIcp:
    """IcpOdometryComponent::cloudCallback (icp_odometry_component.cpp) for one robot, fed with the filtered
    cloud in the optical frame. wheel(t) -> 4x4 wheel-odometry pose; imu_dyaw(t0, t1) -> integrated yaw delta."""

    def __init__(self, T_base_opt, wheel, imu_dyaw=None, relax=False):
        import small_gicp
        self.relax = relax
        self.sg, self.T_base_opt, self.wheel, self.imu_dyaw = small_gicp, T_base_opt, wheel, imu_dyaw
        self.first = True
        self.cur = np.eye(4)
        self.last_kf = np.eye(4)
        self.lost = False
        self.lost_frames = 0
        self.reloc_attempts = 0
        self.anchor = None                  # (icp_pose, ref_pose, stamp) while active (recovery_utils.hpp)
        self.last_good_stamp = 0.0
        self.last_stamp = 0.0
        self.map = None

    def guess(self, t):
        """computeInitialGuess (icp.cpp): (pose, available, dead_reckoning, pred_trans, pred_rot)."""
        use_imu = bool(P["use_imu_guess"]) and self.imu_dyaw is not None
        if self.anchor is not None:          # A) dead-reckoning from the last good frame
            anc_icp, anc_ref, anc_t = self.anchor
            ref = self.wheel(t) if anc_ref is not None else None
            dyaw = self.imu_dyaw(anc_t, t) if (use_imu and anc_t > 0.0) else None
            if ref is not None or dyaw is not None:
                if ref is not None and dyaw is not None:
                    g = anc_icp @ compose_wheel_imu_delta(inv(anc_ref) @ ref, dyaw)
                elif ref is not None:
                    g = anc_icp @ inv(anc_ref) @ ref
                else:
                    g = anc_icp @ compose_wheel_imu_delta(np.eye(4), dyaw)
                if P["planar_constraint"]:
                    g = project_to_se2(g)
                return g, True, True, np.linalg.norm(g[:3, 3] - anc_icp[:3, 3]), \
                    angle(anc_icp[:3, :3].T @ g[:3, :3])
            g = project_to_se2(self.cur) if P["planar_constraint"] else self.cur
            return g, False, False, 0.0, 0.0
        if self.last_stamp > 0.0:            # B) wheel translation + IMU yaw between previous and this frame
            a, b = self.wheel(self.last_stamp), self.wheel(t)
            wheel_ok, d_wheel = False, np.eye(4)
            if a is not None and b is not None:
                d = inv(a) @ b
                if np.linalg.norm(d[:3, 3]) < P["guess_max_step"]:
                    wheel_ok, d_wheel = True, d
            dyaw = self.imu_dyaw(self.last_stamp, t) if use_imu else None
            imu_ok = dyaw is not None and abs(dyaw) < 1.0
            if wheel_ok or imu_ok:
                if wheel_ok and imu_ok:
                    delta = compose_wheel_imu_delta(d_wheel, dyaw)
                elif wheel_ok:
                    delta = d_wheel
                else:
                    delta = compose_wheel_imu_delta(np.eye(4), dyaw)
                g = self.cur @ delta
                if P["planar_constraint"]:
                    g = project_to_se2(g)
                return g, True, False, np.linalg.norm(delta[:3, 3]), angle(delta[:3, :3])
        g = project_to_se2(self.cur) if P["planar_constraint"] else self.cur
        return g, False, False, 0.0, 0.0

    def __call__(self, pts_opt, t):
        """pts_opt (N, 3) filtered optical-frame points; returns a per-frame record (None if skipped)."""
        sg = self.sg
        t0 = time.perf_counter()
        if len(pts_opt) < P["min_points"]:                                    # icp.cpp: frame ignored
            return None
        pts = pts_opt @ self.T_base_opt[:3, :3].T + self.T_base_opt[:3, 3]    # icp.cpp: TF to base_link
        pc = sg.PointCloud(pts.astype(np.float64))
        sg.estimate_normals_covariances(pc, num_neighbors=min(P["k_neighbors"], len(pts) - 1),
                                        num_threads=P["num_threads"])
        rec = dict(t=t, n=len(pts), kf=False)
        if self.first:
            self.map = sg.GaussianVoxelMap(P["voxel_resolution"])
            self.map.insert(pc, np.eye(4))
            self.first = False
            self.last_stamp = self.last_good_stamp = t
            rec.update(pose=self.cur.copy(), good=True, valid=True, lost=False, inl=1.0, iters=0, guess=False,
                       kf=True, ms=1e3 * (time.perf_counter() - t0), H=np.eye(6) * 1e-2, err=0.0, ninl=len(pts),
                       icp_twist=np.zeros(3))
            return rec
        g, avail, dr, pt, pr = self.guess(t)
        if P["planar_constraint"]:
            g = project_to_se2(g)
        align_max_corr = P["max_corr_dist_effective"]
        if self.lost and self.reloc_attempts < 5 and P["max_corr_dist_effective"] < 0.99:
            align_max_corr = P["max_corr_dist_lost"]
            self.reloc_attempts += 1
        res = sg.align(self.map, pc, g, max_correspondence_distance=align_max_corr,
                       num_threads=P["num_threads"], max_iterations=P["max_iterations"],
                       rotation_epsilon=P["rotation_eps"], translation_epsilon=P["translation_eps"])
        T = np.asarray(res.T_target_source)
        solver_ok = bool(res.converged) and np.isfinite(T).all()
        if self.relax:                       # variant (not the robot): accept a finite result that hit max_iterations
            solver_ok = bool(np.isfinite(T).all())
        if P["planar_constraint"] and np.isfinite(T).all():
            T = project_to_se2(T)
        dt = (t - self.last_stamp) if self.last_stamp > 0.0 else 0.033
        if dt <= 0.0:
            dt = 0.033
        dt_good = max((t - self.last_good_stamp) if self.last_good_stamp > 0.0 else dt, 1e-3)
        step_t = np.linalg.norm(T[:3, 3] - self.cur[:3, 3])
        step_r = angle(self.cur[:3, :3].T @ T[:3, :3])
        if avail:
            dev_t, dev_r = np.linalg.norm(T[:3, 3] - g[:3, 3]), angle(g[:3, :3].T @ T[:3, :3])
            sane = dev_t <= (P["gate_lost_trans"] if dr else P["gate_base_trans"]) + P["gate_slip_ratio"] * pt and \
                dev_r <= (P["gate_lost_rot"] if dr else P["gate_base_rot"]) + P["gate_slip_ratio"] * pr
        else:
            mt = 0.30 if self.lost else 0.12
            mr = math.radians(25.0 if self.lost else 15.0)
            sane = step_t <= mt and step_r <= mr
        inl = res.num_inliers / len(pts)
        good = solver_ok and sane and inl >= P["inlier_good"]
        if good:
            self.lost_frames = 0
            if self.lost:
                self.lost = False
                self.reloc_attempts = 0
        else:
            self.lost_frames += 1
            if self.lost_frames > P["lost_after"]:
                if not self.lost:
                    self.lost = True
                    self.reloc_attempts = 0
        if good:
            self.anchor = None
            self.last_good_stamp = t
        elif self.anchor is None and self.last_good_stamp > 0.0:
            ref = self.wheel(self.last_good_stamp)
            if ref is not None or P["use_imu_guess"]:
                self.anchor = (self.cur.copy(), ref, self.last_good_stamp)
        icp_twist = np.zeros(3)
        if good:
            prev = self.cur
            self.cur = T
            if P["fix_twist"]:
                v_body = self.cur[:3, :3].T @ ((self.cur[:3, 3] - prev[:3, 3]) / dt_good)
                wz = wrap(yaw_of(self.cur) - yaw_of(prev)) / dt_good
                icp_twist = np.array([v_body[0], v_body[1], wz])
            else:
                v_odom = (self.cur[:3, 3] - prev[:3, 3]) / dt
                wz = wrap(yaw_of(self.cur) - yaw_of(prev)) / dt
                icp_twist = np.array([v_odom[0], v_odom[1], wz])
        if good and inl > P["inlier_keyframe"]:
            dd = np.linalg.norm(self.cur[:3, 3] - self.last_kf[:3, 3])
            dr_ = angle(self.last_kf[:3, :3].T @ self.cur[:3, :3])
            if dd > P["keyframe_delta_trans"] or dr_ > P["keyframe_delta_rot"]:
                self.map.insert(pc, self.cur)
                self.last_kf = self.cur.copy()
                rec["kf"] = True
        self.last_stamp = t
        rec.update(pose=self.cur.copy(), good=good, valid=good and not self.lost, lost=self.lost, inl=inl,
                   iters=res.iterations, guess=avail, raw=T.copy(), solver_ok=solver_ok, sane=sane,
                   ms=1e3 * (time.perf_counter() - t0), H=np.asarray(res.H), err=res.error, ninl=res.num_inliers,
                   icp_twist=icp_twist)
        # scene informativeness: smallest eigenvalue of the translation x, y block of
        # the GICP Hessian per point; ~0 = the scan slides along some horizontal direction (wall, empty floor)
        Hxy = rec["H"][3:5, 3:5]
        rec["degen"] = float(np.linalg.eigvalsh(Hxy)[0] / max(1, res.num_inliers))
        return rec


def published_cov(rec):
    """publishOdometry covariance (icp.cpp): sigma of (x, y, yaw) the EKF is told."""
    if not rec["valid"]:
        return np.full(3, math.sqrt(1e3))
    H = rec["H"]
    dof = max(1.0, 3.0 * rec["ninl"] - 6.0)
    scale = min(max(rec["err"] / dof, 1.0), 100.0)
    if P["degen_threshold"] > 0.0:
        degen = rec.get("degen", P["degen_threshold"])
        if degen < P["degen_threshold"]:
            degen_scale = 100.0 if degen <= 1e-6 else min((P["degen_threshold"] / degen) ** 2, 100.0)
            scale *= degen_scale
    if not np.isfinite(H).all() or abs(np.linalg.det(H)) <= 1e-6:
        return np.full(3, math.sqrt(min(1e-2 * max(scale, 1.0), 1e3)))
    C = np.linalg.inv(H) * scale
    return np.sqrt([min(max(C[3, 3], 1e-4), 1e3), min(max(C[4, 4], 1e-4), 1e3), min(max(C[2, 2], 1e-3), 1e3)])


def filter_cloud(depth, f, cx, cy):
    """PointcloudFilterComponent::pointCloudCallback (pointcloud_filter_component.cpp:136-176) on an organized 640x480
    depth image (0 = invalid -> NaN in the driver's cloud): every stride-th pixel from (0, 0), z range pass."""
    v = np.arange(0, depth.shape[0], P["stride_v"])
    u = np.arange(0, depth.shape[1], P["stride_u"])
    z = depth[np.ix_(v, u)]
    uu, vv = np.meshgrid(u, v)
    ok = (z >= P["min_range"]) & (z <= P["max_range"])
    z, uu, vv = z[ok], uu[ok], vv[ok]
    return np.stack([(uu + 0.5 - cx) / f * z, (vv + 0.5 - cy) / f * z, z], -1)


# ---------------------------------------------------------------------------------------------------- simulation
def build_env(a):
    from depth_env import DepthCfg, DepthEnv
    from holodex_env import EnvCfg
    # record_compare's fixed physics; ctrl 100 Hz so 20 Hz frames are exactly every 5 steps
    gyro_scale = (0.98, 1.02) if getattr(a, "v2", False) else (1.0, 1.0)
    cfg = EnvCfg(dt=0.002, ctrl_dt=0.01, episode_s=1e5, friction_surface=(0.7, 0.7), friction_wheel=(1.0, 1.0),
                 com_shift_x=(0.03, 0.03), roller_rolling_friction=(5e-3, 5e-3), com_shift_y=(0.0, 0.0),
                 payload_kg=(0.0, 0.0), motor_torque=(3.0, 3.0), gyro_scale=gyro_scale, pos_err_max=1e9)
    # hz tiny: DepthEnv's own fp16 ring capture never fires; frames are rendered here in fp32
    dc = DepthCfg(res=(a.res[0], a.res[1]), hz=1e-3, renderer="raster", jitter_pos=a.jitter_pos,
                  jitter_rot=a.jitter_rot, noise=not getattr(a, "no_noise", False))
    env = DepthEnv(a.n_envs, cfg, dc, backend=a.backend, seed=a.seed)
    env.cmd_steps = 10 ** 9
    return env, dc


def motion_timeline(name, seconds, ctrl_dt):
    if name == "seq80":
        from record_compare import PHASES, GAP
        out = []
        for _, legs in PHASES:
            for sec, cmd in legs:
                out += [cmd(k * ctrl_dt) if callable(cmd) else cmd for k in range(round(sec / ctrl_dt))]
            out += [(0.0, 0.0, 0.0)] * round(GAP / ctrl_dt)
        return out
    out, legs = [], MOTIONS[name]
    while len(out) * ctrl_dt < seconds:
        for sec, cmd in legs:
            out += [cmd] * round(sec / ctrl_dt)
    return out[:round(seconds / ctrl_dt)]


def run_case(env, dc, scene, motion, a, seed):
    from depth_env import sensor_model
    from holodex_env import PRIV
    from demo import K, R
    torch.manual_seed(seed)
    np.random.seed(seed)
    dc.scene_p, dc.room_p = SCENES[scene]
    N, dev, ctrl_dt = env.n, env.dev, env.cfg.ctrl_dt
    env.reset_idx(torch.arange(N, device=dev))
    # wheel FK (mecanum_wheel_odometry_node.cpp:171-187 = pseudo-inverse of the firmware IK)
    FK = torch.linalg.pinv(env.IK).cpu().numpy()
    T_base_opt = iso(t=CAM_XYZ) @ env.T_gl.cpu().numpy() @ np.diag([1.0, -1.0, -1.0, 1.0])  # nominal (TF tree)
    zero = torch.zeros(N, 4, device=dev)
    for _ in range(round(0.5 / ctrl_dt)):                                   # settle; renderers sync on step
        env.cmd[:] = 0.0
        env.step(zero)
    wpose = np.zeros((N, 3))                                                # wheel odom x, y, th
    wbuf = [dict() for _ in range(N)]                                       # t -> 4x4
    imu_t = [[] for _ in range(N)]                                          # 100 Hz BNO086 gyro timestamps
    imu_wz = [[] for _ in range(N)]                                         # 100 Hz BNO086 gyro wz [rad/s]

    def wheel_T(i):
        x, y, th = wpose[i]
        return iso(rotz(th), (x, y, 0.0))

    icps = [RobotIcp(
        T_base_opt,
        (lambda t, i=i: min_dt_lookup(wbuf[i], t)),
        imu_dyaw=(lambda t0_, t1_, i=i: integrate_imu_yaw_delta(imu_t[i], imu_wz[i], t0_, t1_, P["sample_max_dt"])),
        relax=a.relax,
    ) for i in range(N)]
    tl = motion_timeline(motion, a.seconds, ctrl_dt)
    if a.max_s:
        tl = tl[:round(a.max_s / ctrl_dt)]
    every = round(1.0 / (a.hz * ctrl_dt))
    rows = [[] for _ in range(N)]
    cam = env.depth_cam
    t_render = 0.0
    for k, cmd in enumerate(tl):
        env.cmd[:] = torch.tensor(cmd, device=dev)
        obs, priv, *_ = env.step(zero)
        t = (k + 1) * ctrl_dt
        t_key = round(t, 4)
        wv = env.robot.get_dofs_velocity(env.wheel_dofs).cpu().numpy()   # true wheel speeds (encoders)
        tw = wv @ FK.T                                                      # body vx, vy, wz
        th = wpose[:, 2]
        wpose[:, 0] += (tw[:, 0] * np.cos(th) - tw[:, 1] * np.sin(th)) * ctrl_dt
        wpose[:, 1] += (tw[:, 0] * np.sin(th) + tw[:, 1] * np.cos(th)) * ctrl_dt
        wpose[:, 2] += tw[:, 2] * ctrl_dt
        wz_imu = obs[:, 5].cpu().numpy()                                    # BNO086 gyro_z (scale + bias + noise)
        for i in range(N):
            wbuf[i][t_key] = wheel_T(i)
            imu_t[i].append(t_key)
            imu_wz[i].append(float(wz_imu[i]))
        if (k + 1) % every:
            continue
        tr = time.perf_counter()
        d = env.render_depth()
        if dc.noise:
            d = sensor_model(d, dc)
        d = d.cpu().numpy()
        t_render += time.perf_counter() - tr
        pos, quat = env.base.get_pos().cpu().numpy(), env.base.get_quat().cpu().numpy()
        twist = priv[:, PRIV["twist"]].cpu().numpy()
        for i in range(N):
            gt = iso(quat_to_R(quat[i]), pos[i])
            fpts = filter_cloud(d[i], cam.f, cam.cx, cam.cy)
            rec = icps[i](fpts, round(t, 4))
            if rec is None:
                rows[i].append(dict(t=t, gt=gt, skipped=True, n=len(fpts), cmd=cmd, twist=twist[i]))
                continue
            rec.update(gt=gt, skipped=False, cmd=cmd, twist=twist[i], sig=published_cov(rec), wheel=wheel_T(i))
            rows[i].append(rec)
    return rows, t_render


def min_dt_lookup(buf, t):
    """findClosestSample (icp.cpp:150-158): the wheel buffer is sampled on the control grid, so the exact key exists."""
    T = buf.get(round(t, 4))
    if T is None and buf:
        kk = min(buf, key=lambda s: abs(s - t))
        T = buf[kk] if abs(kk - t) <= P["sample_max_dt"] else None
    return T


def pack(rows):
    """Per-env records -> arrays (saved to npz)."""
    out = {}
    for i, r in enumerate(rows):
        f = r
        out[f"e{i}_t"] = np.array([x["t"] for x in f])
        out[f"e{i}_n"] = np.array([x["n"] for x in f])
        out[f"e{i}_skipped"] = np.array([x["skipped"] for x in f])
        out[f"e{i}_gt"] = np.stack([x["gt"] for x in f])
        out[f"e{i}_cmd"] = np.array([x["cmd"] for x in f])
        out[f"e{i}_twist"] = np.stack([x["twist"] for x in f])
        nan4 = np.full((4, 4), np.nan)
        out[f"e{i}_pose"] = np.stack([x.get("pose", nan4) for x in f])
        out[f"e{i}_raw"] = np.stack([x.get("raw", x.get("pose", nan4)) for x in f])
        out[f"e{i}_wheel"] = np.stack([x.get("wheel", nan4) for x in f])
        for k_ in ("good", "valid", "lost", "kf", "guess", "solver_ok", "sane"):
            out[f"e{i}_{k_}"] = np.array([bool(x.get(k_, False)) for x in f])
        for k_ in ("inl", "iters", "ms", "degen"):
            out[f"e{i}_{k_}"] = np.array([float(x.get(k_, np.nan)) for x in f])
        out[f"e{i}_sig"] = np.stack([x.get("sig", np.full(3, np.nan)) for x in f])
        out[f"e{i}_icp_twist"] = np.stack([x.get("icp_twist", np.full(3, np.nan)) for x in f])
    return out


# ---------------------------------------------------------------------------------------------------- analysis
def planar(T0inv, T):
    """(x, y, yaw) of T relative to T0 (the start pose)."""
    M = T0inv @ T
    return np.array([M[0, 3], M[1, 3], yaw_of(M)])


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def analyze_env(z, i, hz):
    t, gt, pose, skipped = z[f"e{i}_t"], z[f"e{i}_gt"], z[f"e{i}_pose"], z[f"e{i}_skipped"]
    good, valid, lost, kf = z[f"e{i}_good"], z[f"e{i}_valid"], z[f"e{i}_lost"], z[f"e{i}_kf"]
    use = ~skipped
    if use.sum() < 3:
        return None
    idx = np.nonzero(use)[0]
    i0 = idx[0]
    G0 = inv(gt[i0])
    g = np.stack([planar(G0, gt[j]) for j in idx])            # ground truth (x, y, yaw) in the start frame
    p = np.stack([planar(np.eye(4), pose[j]) for j in idx])  # published ICP pose (held when rejected)
    e = p - g
    e[:, 2] = wrap(e[:, 2])
    # error in the start frame; rotate the position error into the body frame for twist-like comparisons
    dist = np.sum(np.linalg.norm(np.diff(g[:, :2], axis=0), axis=1))
    turn = np.sum(np.abs(wrap(np.diff(g[:, 2]))))
    # per-frame relative pose error (consecutive published frames both accepted)
    rt, rr = [], []
    for a_, b_ in zip(idx[:-1], idx[1:]):
        if not (good[a_] and good[b_]) or b_ - a_ != 1:
            continue
        dg = inv(gt[a_]) @ gt[b_]
        dp = inv(pose[a_]) @ pose[b_]
        E = inv(dg) @ dp
        rt.append(np.linalg.norm(E[:2, 3]))
        rr.append(abs(yaw_of(E)))
    rt, rr = np.array(rt), np.array(rr)
    # time correlation of the absolute error: structure function D(tau) = <(e(t+tau) - e(t))^2>,
    # white sigma^2 and random walk q^2: D = 2 sigma^2 + q^2 tau
    dt = 1.0 / hz
    taus = np.unique(np.round(np.geomspace(1, max(2, len(e) // 4), 12)).astype(int))
    D = np.array([[np.mean((e[k:, c] - e[:-k, c]) ** 2) for c in range(3)] for k in taus])   # (T, 3)
    A = np.stack([np.full(len(taus), 2.0), taus * dt], -1)
    fit = np.linalg.lstsq(A, D, rcond=None)[0]                 # rows sigma^2, q^2; columns x, y, yaw
    sig_w = np.sqrt(np.clip(fit[0], 0, None))
    q = np.sqrt(np.clip(fit[1], 0, None))
    sig_w_pos, q_pos = float(np.hypot(sig_w[0], sig_w[1]) / math.sqrt(2)), float(np.hypot(q[0], q[1]) / math.sqrt(2))
    # lag-1 autocorrelation of the per-frame increment of the error (white pose noise -> -0.5, random walk -> 0)
    de = np.diff(e, axis=0)
    ac1 = [float(np.corrcoef(de[1:, c], de[:-1, c])[0, 1]) if de[:, c].std() > 0 else np.nan for c in range(3)]
    # tracking: rejected frames, LOST episodes
    n = len(idx)
    lost_ev = int(np.sum(np.diff(lost[idx].astype(int)) == 1) + lost[idx][0])
    lost_s = float(lost[idx].sum() * dt)
    spikes = int(np.sum((rt > 0.02) | (rr > 0.02)))
    big = int(np.sum((rt > 0.05) | (rr > 0.05)))
    # covariance consistency: |error| / published sigma at accepted frames is not meaningful for an odometry pose
    # (the error is accumulated); compare the per-frame step error with sqrt(2) x sigma instead
    ms = z[f"e{i}_ms"][idx][1:]
    # rejected frames: why (robot criteria, icp.cpp:360), and was the raw small_gicp result actually right?
    rej = idx[1:][~good[idx[1:]]]
    nc = float(np.mean(~z[f"e{i}_solver_ok"][rej])) if len(rej) else np.nan
    gate = float(np.mean(~z[f"e{i}_sane"][rej])) if len(rej) else np.nan
    lowinl = float(np.mean(z[f"e{i}_inl"][rej] < P["inlier_good"])) if len(rej) else np.nan
    raw = z[f"e{i}_raw"]
    fr, last = [], np.eye(4)
    for j in idx:
        Ej = inv(G0 @ gt[j])
        if good[j]:
            last = Ej @ pose[j]
        else:
            D_ = inv(last) @ (Ej @ raw[j])           # error change vs the last accepted frame
            fr.append(np.linalg.norm(D_[:2, 3]) < 0.02 and abs(yaw_of(D_)) < 0.02)
    false_rej = float(np.mean(fr)) if fr else np.nan
    # twist error vs true body twist (vx, vy, wz) on accepted frames (after first frame)
    gt_tw = z[f"e{i}_twist"]
    tw_key = f"e{i}_icp_twist"
    tw_v_err, tw_w_err = [], []
    if tw_key in z:
        icp_tw = z[tw_key]
        for j in idx[1:]:
            if good[j] and np.isfinite(icp_tw[j]).all():
                tw_v_err.append(np.linalg.norm(icp_tw[j, :2] - gt_tw[j, :2]))
                tw_w_err.append(abs(icp_tw[j, 2] - gt_tw[j, 2]))
    else:
        # reconstruct v1 buggy twist: odom-frame (curr - prev) / dt_frame (without rotating to base_link or dt_good)
        prev_good_pose = pose[idx[0]]
        prev_t = t[idx[0]]
        for j in idx[1:]:
            dt_f = max(t[j] - prev_t, 1e-3)
            if good[j]:
                v_odom = (pose[j, :2, 3] - prev_good_pose[:2, 3]) / dt_f
                wz = wrap(yaw_of(pose[j]) - yaw_of(prev_good_pose)) / dt_f
                tw_v_err.append(np.linalg.norm(v_odom - gt_tw[j, :2]))
                tw_w_err.append(abs(wz - gt_tw[j, 2]))
                prev_good_pose = pose[j]
            prev_t = t[j]
    tw_v_rms = float(np.sqrt(np.mean(np.square(tw_v_err)))) if tw_v_err else np.nan
    tw_w_rms = float(np.sqrt(np.mean(np.square(tw_w_err)))) if tw_w_err else np.nan
    return dict(
        n=n, skipped=int(skipped.sum()), pts=float(np.mean(z[f"e{i}_n"])), dur=float(t[idx[-1]] - t[i0]),
        dist=float(dist), turn=float(turn), keyframes=int(kf.sum()),
        rel_t_rms=float(np.sqrt(np.mean(rt ** 2))) if len(rt) else np.nan, rel_t_p95=float(np.percentile(rt, 95)) if len(rt) else np.nan,
        rel_r_rms=float(np.sqrt(np.mean(rr ** 2))) if len(rr) else np.nan, rel_r_p95=float(np.percentile(rr, 95)) if len(rr) else np.nan,
        tw_v_rms=tw_v_rms, tw_w_rms=tw_w_rms,
        end_pos=float(np.linalg.norm(e[-1, :2])), end_yaw=float(abs(e[-1, 2])),
        max_pos=float(np.max(np.linalg.norm(e[:, :2], axis=1))), max_yaw=float(np.max(np.abs(e[:, 2]))),
        pos_per_m=float(np.linalg.norm(e[-1, :2]) / dist) if dist > 0.05 else np.nan,
        yaw_per_m=float(abs(e[-1, 2]) / dist) if dist > 0.05 else np.nan,
        yaw_per_rad=float(abs(e[-1, 2]) / turn) if turn > 0.5 else np.nan,
        sig_w_pos=sig_w_pos, sig_w_yaw=float(sig_w[2]), q_pos=q_pos, q_yaw=float(q[2]),
        ac1_pos=float(np.nanmean(ac1[:2])), ac1_yaw=ac1[2],
        rejected=float(1 - good[idx].mean()), nc=nc, gate=gate, lowinl=lowinl, false_rej=false_rej,
        degen=float(np.nanmean(z[f"e{i}_degen"][idx][1:])), invalid=float(1 - valid[idx].mean()), lost_events=lost_ev, lost_s=lost_s,
        spikes=spikes, big=big, ms_mean=float(np.mean(ms)), ms_p95=float(np.percentile(ms, 95)),
        inl=float(np.nanmean(z[f"e{i}_inl"][idx][1:])), guess=float(np.mean(z[f"e{i}_guess"][idx][1:])),
        e_series=e, t_series=t[idx] - t[i0])


COLS = [("dist", "m", 1, "{:5.1f}"), ("turn", "rad", 1, "{:5.1f}"), ("pts", "pts", 1, "{:5.0f}"),
        ("rel_t_rms", "rel mm", 1e3, "{:6.1f}"), ("rel_t_p95", "p95", 1e3, "{:5.1f}"),
        ("rel_r_rms", "rel mrad", 1e3, "{:8.1f}"), ("rel_r_p95", "p95", 1e3, "{:6.1f}"),
        ("end_pos", "end cm", 1e2, "{:6.1f}"), ("end_yaw", "end mrad", 1e3, "{:8.0f}"),
        ("pos_per_m", "cm/m", 1e2, "{:5.1f}"), ("yaw_per_rad", "mrad/rad", 1e3, "{:8.1f}"),
        ("sig_w_pos", "sw mm", 1e3, "{:5.1f}"), ("q_pos", "q mm/rts", 1e3, "{:8.1f}"),
        ("sig_w_yaw", "sw mrad", 1e3, "{:7.1f}"), ("q_yaw", "q mrad/rts", 1e3, "{:10.1f}"),
        ("degen", "degen", 1, "{:5.0f}"),
        ("rejected", "rej %", 100, "{:5.1f}"), ("nc", "nc %", 100, "{:4.0f}"), ("gate", "gate%", 100, "{:5.0f}"),
        ("lowinl", "inl%", 100, "{:4.0f}"), ("false_rej", "fRej%", 100, "{:5.0f}"), ("lost_events", "LOST", 1, "{:4.1f}"), ("lost_s", "lost s", 1, "{:6.1f}"),
        ("big", "spk>5", 1, "{:5.1f}"), ("tw_v_rms", "twV cm/s", 1e2, "{:8.1f}"),
        ("tw_w_rms", "twW mrad/s", 1e3, "{:10.0f}"), ("ms_mean", "ms", 1, "{:5.1f}")]


def table(results, out=sys.stdout):
    hdr = f"{'scene':13s} {'motion':11s} " + " ".join(f"{h:>{len(f.format(0))}s}" for _, h, _, f in COLS)
    print(hdr, file=out)
    for (scene, motion), envs in results.items():
        envs = [e for e in envs if e]
        if not envs:
            continue
        vals = []
        for k, _, s, f in COLS:
            v = np.array([e[k] for e in envs], dtype=float)
            vals.append(f.format(np.nanmean(v) * s) if np.isfinite(v).any() else f.format(np.nan))
        print(f"{scene:13s} {motion:11s} " + " ".join(vals), file=out)


GROUPS = dict(trans=["fwd_0.3", "strafe_0.3", "diag_0.3", "fwd_0.5", "strafe_0.5"], fast=["fwd_0.8", "strafe_0.8"],
              seq=["seq80"], rot1=["spin_1", "fwdturn_1"], rot2=["spin_2", "fwdturn_2", "spin_3"], stand=["stand"])
SCENE_GROUPS = (("room_clutter", "room", "clutter"), ("wall", "empty"))


def group_summary(results, out=sys.stdout):
    """Medians over envs per (scene group, motion group); LOST / spike rates pooled over time."""
    print(f"{'scenes':22s} {'motion':6s}  n relT_rms  p95 relR_rms  p95 | cm/m mrad/m mrad/rad | end_cm end_mrad | "
          f"ac1p  ac1y | rej% LOST/min lost% spk5/min | twV twW | ms mean/p95", file=out)
    for sg in SCENE_GROUPS:
        for gname, ms in GROUPS.items():
            E = [e for (s_, m), envs in results.items() if s_ in sg and m in ms for e in envs if e]
            if not E:
                continue
            f = lambda k, s=1.0: np.nanmedian([e[k] for e in E]) * s  # noqa: E731
            dur = sum(e["dur"] for e in E)
            print(f"{'+'.join(sg):22s} {gname:6s} {len(E):2d} {f('rel_t_rms', 1e3):8.1f} {f('rel_t_p95', 1e3):4.0f} "
                  f"{f('rel_r_rms', 1e3):8.1f} {f('rel_r_p95', 1e3):4.0f} | {f('pos_per_m', 1e2):4.1f} {f('yaw_per_m', 1e3):6.1f} "
                  f"{f('yaw_per_rad', 1e3):8.1f} | {f('end_pos', 1e2):6.1f} {f('end_yaw', 1e3):8.0f} | {f('ac1_pos'):5.2f} "
                  f"{f('ac1_yaw'):5.2f} | {100 * np.mean([e['rejected'] for e in E]):4.1f} "
                  f"{60 * sum(e['lost_events'] for e in E) / dur:8.2f} {100 * sum(e['lost_s'] for e in E) / dur:5.1f} "
                  f"{60 * sum(e['big'] for e in E) / dur:8.1f} | {f('tw_v_rms', 1e2):4.1f} {f('tw_w_rms', 1e3):4.0f} | "
                  f"{np.mean([e['ms_mean'] for e in E]):.1f}/{np.mean([e['ms_p95'] for e in E]):.1f}", file=out)


def analyze_dir(out_dir, hz):
    results = {}
    for fn in sorted(glob.glob(os.path.join(out_dir, "*.npz"))):
        z = np.load(fn)
        meta = json.loads(str(z["meta"]))
        res = [analyze_env(z, i, hz) for i in range(meta["n_envs"])]
        results[(meta["scene"], meta["motion"])] = res
    return results


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", default="cpu")
    ap.add_argument("--n-envs", type=int, default=3, help="independent random layouts per scene")
    ap.add_argument("--scenes", nargs="+", default=list(SCENES))
    ap.add_argument("--motions", nargs="+", default=list(MOTIONS))
    ap.add_argument("--seconds", type=float, default=20.0, help="per motion (seq80 has its own length)")
    ap.add_argument("--hz", type=float, default=20.0, help="frames fed to the odometry")
    ap.add_argument("--res", type=int, nargs=2, default=(640, 480), help="driver depth resolution")
    ap.add_argument("--jitter-pos", type=float, default=0.003, help="sim mount error vs the nominal TF [m]")
    ap.add_argument("--jitter-rot", type=float, default=0.01, help="[rad]")
    ap.add_argument("--no-noise", action="store_true", help="clean depth (sensor_model off)")
    ap.add_argument("--v2", action="store_true",
                    help="use updated v2 robot pipeline (max_corr_dist=0.30, eps=5mm/0.5deg, IMU yaw guess, kf_rot=5deg, SE(2), fixed twist)")
    ap.add_argument("--relax", action="store_true",
                    help="variant, not the robot: accept non-converged (max_iterations) results if finite")
    ap.add_argument("--set", action="append", default=[], metavar="K=V",
                    help="variant, not the robot: override a pipeline parameter of P, e.g. voxel_resolution=0.05")
    ap.add_argument("--max-s", type=float, default=0.0, help="cut each case (smoke test)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default="runs/gicp_sim")
    ap.add_argument("--resume", action="store_true",
                    help="skip (scene, motion) pairs whose output .npz already exists and loads cleanly")
    ap.add_argument("--analyze-only", action="store_true")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    if a.v2:
        P.update(P_V2)
    for kv in a.set:
        k, v = kv.split("=")
        assert k in P, k
        if isinstance(P[k], bool):
            P[k] = v.lower() in ("1", "true", "yes")
        else:
            P[k] = type(P[k])(float(v))
    if not a.analyze_only:
        def is_valid_npz(path, expected_envs):
            if not os.path.exists(path):
                return False
            try:
                with np.load(path) as zf:
                    meta = json.loads(str(zf["meta"]))
                    if meta.get("n_envs") != expected_envs:
                        return False
                    for i in range(expected_envs):
                        _ = zf[f"e{i}_pose"].shape
                return True
            except Exception:
                return False

        todo = []
        for si, scene in enumerate(a.scenes):
            for mi, motion in enumerate(a.motions):
                out_path = os.path.join(a.out, f"{scene}__{motion}.npz")
                if a.resume and is_valid_npz(out_path, a.n_envs):
                    print(f"[resume] skipping {scene}__{motion}.npz", flush=True)
                    continue
                todo.append((si, scene, mi, motion, out_path))
        if todo:
            env, dc = build_env(a)
            for si, scene, mi, motion, out_path in todo:
                t0 = time.time()
                rows, t_render = run_case(env, dc, scene, motion, a, seed=a.seed * 1000 + 37 * si + mi)
                z = pack(rows)
                z["meta"] = json.dumps(dict(scene=scene, motion=motion, n_envs=env.n, hz=a.hz, res=list(a.res),
                                            params=P, jitter=[a.jitter_pos, a.jitter_rot]))
                tmp_path = out_path[:-4] + ".tmp.npz"
                np.savez_compressed(tmp_path, **z)
                os.replace(tmp_path, out_path)
                with np.load(out_path) as zf:
                    res = [analyze_env(zf, i, a.hz) for i in range(env.n)]
                table({(scene, motion): res})
                print(f"  ({time.time() - t0:.0f} s wall, render {t_render:.0f} s)", flush=True)
    results = analyze_dir(a.out, a.hz)
    with open(os.path.join(a.out, "table.txt"), "w") as f:
        table(results, f)
        group_summary(results, f)
    print("\n=== all cases (mean over envs) ===")
    table(results)
    print()
    group_summary(results)


if __name__ == "__main__":
    main()
