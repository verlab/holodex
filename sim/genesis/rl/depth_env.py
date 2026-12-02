"""HolodexEnv plus the onboard Orbbec Astra Pro depth camera and a per-env cluttered indoor scene (student D).

Why: the steppers are open-loop, so the encoders are blind to roller slip; how the scene moves in the depth image
shows the real displacement. A flat floor looks the same standing or driving, so the scene needs structure.

  * Obstacles: a pool of K fixed, visual-only entities (boxes, chair/people legs, people, walls) built once with fixed
    sizes; every reset re-places them per env (set_base_links_pos/quat with envs_idx) or hides them under the floor.
    Size variety comes from the subset each env shows. Fixed rigid entities, not kinematic ones: BatchRenderer leaves
    kinematic entities out. No collision: they cost no physics, but the robot can drive through them (see report).
  * Scene types per env: clutter, one wall, empty floor (depth uninformative: the network must learn to tell).
  * Room: with room_p, 4 walls of a random rectangle (room_size) around the robot, on top of the scene type. The
    first CUDA samples without it were half invalid (nothing within range above the horizon) and the rest flat floor.
    The walls are room_wall_len long whatever the room size: past the corners they hide behind the crossing wall.
  * Camera: mounted like demo.py (camera_link on base_link), rendered every `every` control steps for all envs at
    once. renderer="batch" is Genesis' BatchRenderer (gs_madrona, CUDA + Linux only, UNTESTED here); "raster" is the
    normal rasterizer with split_envs (one render per env: CPU tests only).
  * Sensor model (sensor_model): range limits, depth-squared noise, disparity quantization, dropout, holes at depth
    jumps (IR shadow). Invalid pixels are 0. Mount tilt (cfg pitch, per env) plus a small mount jitter at reset.

Frames go into a ring (newest captured first). The policy sees them `latency` control steps after capture;
motion_pair() returns the newest delivered frame, the one `pair_gap` captures before it, the true body twist averaged
over that interval (the motion encoder label), validity, and the age of the frame in control steps.
"""
import math
import os
import sys
from dataclasses import dataclass

import genesis as gs
import genesis.utils.geom as gu
import numpy as np
import torch
import torch.nn.functional as F

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from holodex_env import PRIV, EnvCfg, HolodexEnv  # noqa: E402
from demo import ORBBEC_VFOV, ORBBEC_XYZ  # noqa: E402

SCENES = ("clutter", "wall", "empty")
KINDS = ("box", "leg", "person", "wall")
HIDE_Z = -10.0                         # under the floor plane: occluded by it


@dataclass
class DepthCfg:
    res: tuple = (128, 96)             # (w, h); 64x48 .. 160x120. 4:3 like the Astra (vertical fov from holodex.yaml)
    hz: float = 15.0                   # capture rate, rounded to whole control steps (15 -> every 3 = 16.7 Hz)
    latency: int = 1                   # control steps between capture and the policy seeing the frame (< every)
    pair_gap: int = 2                  # motion pair = newest delivered frame and the one pair_gap captures earlier
    renderer: str = "batch"            # "batch" (Madrona, CUDA) or "raster" (per-env loop, CPU tests)
    noise: bool = True                 # apply sensor_model in the env; the data generator stores clean depth instead
    # obstacle pool (sizes drawn once at build, seeded)
    n_box: int = 12
    n_leg: int = 12
    n_person: int = 4
    n_wall: int = 3
    box_xy: tuple = (0.2, 1.0)         # [m] side
    box_z: tuple = (0.15, 1.2)
    leg_r: tuple = (0.01, 0.03)        # chair / table / people legs
    leg_h: tuple = (0.4, 1.0)
    person_r: tuple = (0.12, 0.22)
    person_h: tuple = (1.5, 1.85)
    wall_len: tuple = (2.0, 6.0)
    wall_thick: float = 0.1
    wall_h: float = 2.5
    scene_p: tuple = (0.8, 0.1, 0.1)   # clutter, single wall, empty
    room_p: float = 0.8                # share of envs inside a closed room (indoors is the target)
    room_size: tuple = (3.0, 10.0)     # [m] side lengths, drawn independently
    room_wall_len: float = 10.5        # >= max room side + thickness
    active_p: tuple = (0.2, 0.9)       # clutter: per-env share of the pool shown
    place_r: tuple = (0.8, 5.0)        # [m] distance of the obstacle (wall: its near face) from the robot centre
    keepout: float = 0.8               # [m] min robot-centre-to-footprint distance; robot half-diagonal is ~0.38 m
    # sensor model (Astra-like)
    range: tuple = (0.6, 8.0)          # [m] outside -> invalid
    noise_a: float = 5e-4              # [m] std = noise_a + noise_k d^2 (~2.5 mm at 1 m, 3 cm at 4 m)
    noise_k: float = 2e-3
    disp_quant: float = 3e-3           # [1/m] inverse-depth step (1/8 px subpixel, f 570 px, 75 mm baseline)
    drop_p: float = 0.03               # max share of random invalid pixels (per frame uniform in [0, drop_p])
    edge_rel: float = 0.1              # |2nd difference of 1/d| > edge_rel / d -> hole (IR shadow, mixed pixels)
    edge_px: int = 1                   # holes dilated by this many pixels
    # mount tilt, down positive [rad], per env at reset; (0, 0) = horizontal like demo.py. The tilt is adjustable on
    # the robot: generate stage-1 data at fixed tilts (or a range, split by tilt) to pick the one for strafe
    pitch: tuple = (0.0, 0.0)
    jitter_pos: float = 0.003          # [m] std of the mount pose error, per env at reset
    jitter_rot: float = 0.01           # [rad]


def wall_mask(kinds):
    return torch.tensor([k == "wall" for k in kinds])


def footprint_dist(xy, yaw, half):
    """Distance from the origin to boxes (centre xy, yaw, half extents) in the plane; cylinders pass their
    bounding square (conservative)."""
    c, s = torch.cos(yaw), torch.sin(yaw)
    px, py = -(c * xy[..., 0] + s * xy[..., 1]), -(-s * xy[..., 0] + c * xy[..., 1])   # origin in the box frame
    q = torch.stack([px.abs(), py.abs()], -1) - half
    return q.clamp(min=0).norm(dim=-1)


def place_obstacles(half, is_wall, k, c: DepthCfg, dev):
    """Per-env layout around a robot at the origin: xy (k, K, 2), yaw (k, K), active (k, K), scene type (k,)."""
    K = len(half)
    u = lambda lo, hi, *s: lo + (hi - lo) * torch.rand(*s, device=dev)   # noqa: E731
    th, yaw = u(-math.pi, math.pi, k, K), u(-math.pi, math.pi, k, K)
    r = u(*c.place_r, k, K)
    yaw = torch.where(is_wall, th, yaw)                    # a wall faces the robot, its near face at r
    r = torch.where(is_wall, r + half[:, 0], r)
    xy = torch.stack([r * torch.cos(th), r * torch.sin(th)], -1)
    scene = torch.multinomial(torch.tensor(c.scene_p, device=dev), k, replacement=True)
    active = torch.rand(k, K, device=dev) < u(*c.active_p, k, 1)
    walls = is_wall.nonzero().flatten()
    one_wall = torch.zeros(k, K, dtype=torch.bool, device=dev)
    if len(walls):
        one_wall[torch.arange(k, device=dev), walls[torch.randint(len(walls), (k,), device=dev)]] = True
    active = torch.where((scene == 0)[:, None], active, (scene == 1)[:, None] & one_wall)
    active &= footprint_dist(xy, yaw, half) > c.keepout   # rejected rather than resampled: never on the robot
    return xy, yaw, active, scene


def place_room(k, c: DepthCfg, dev):
    """Walls of a random rectangular room with the robot (origin) inside at least keepout from each wall:
    xy (k, 4, 2), yaw (k, 4), active (k, 4). Wall order: +x, -x, +y, -y sides of the room frame."""
    u = lambda lo, hi, *s: lo + (hi - lo) * torch.rand(*s, device=dev)   # noqa: E731
    size = u(*c.room_size, k, 2)                                         # (W along room x, L along room y)
    off = (torch.rand(k, 2, device=dev) * 2 - 1) * (size / 2 - c.keepout - c.wall_thick)   # robot in the room frame
    rot = u(-math.pi, math.pi, k)
    t = c.wall_thick / 2
    hx, hy = size[:, 0] / 2 + t, size[:, 1] / 2 + t
    z = torch.zeros_like(hx)
    centre = torch.stack([torch.stack([hx, z], -1), torch.stack([-hx, z], -1),
                          torch.stack([z, hy], -1), torch.stack([z, -hy], -1)], 1) - off[:, None]
    cr, sr = torch.cos(rot)[:, None], torch.sin(rot)[:, None]
    xy = torch.stack([cr * centre[..., 0] - sr * centre[..., 1], sr * centre[..., 0] + cr * centre[..., 1]], -1)
    yaw = rot[:, None] + torch.tensor([0.0, 0.0, math.pi / 2, math.pi / 2], device=dev)   # wall box is thin along x
    return xy, yaw, torch.rand(k, device=dev) < c.room_p


def sensor_model(d, c: DepthCfg):
    """Clean plane depth (B, H, W) [m] -> Astra-like depth, 0 = invalid."""
    valid = (d > c.range[0]) & (d < c.range[1])
    # a plane is affine in inverse depth, so its second difference is ~0 even at grazing angles (the floor);
    # a depth discontinuity is not
    inv = 1.0 / d.clamp(min=0.05)
    t = c.edge_rel * inv
    dx = (inv[..., :, 2:] - 2 * inv[..., :, 1:-1] + inv[..., :, :-2]).abs() > t[..., :, 1:-1]
    dy = (inv[..., 2:, :] - 2 * inv[..., 1:-1, :] + inv[..., :-2, :]).abs() > t[..., 1:-1, :]
    edge = F.pad(dx, (1, 1)) | F.pad(dy, (0, 0, 1, 1))
    if c.edge_px:
        edge = F.max_pool2d(edge[:, None].float(), 2 * c.edge_px + 1, 1, c.edge_px)[:, 0] > 0
    drop = torch.rand_like(d) < c.drop_p * torch.rand(d.shape[0], 1, 1, device=d.device)
    dn = d + (c.noise_a + c.noise_k * d * d) * torch.randn_like(d)
    inv = torch.round(1.0 / dn.clamp(min=1e-3) / c.disp_quant) * c.disp_quant
    dn = 1.0 / inv.clamp(min=c.disp_quant)
    valid &= ~edge & ~drop & (dn > c.range[0]) & (dn < c.range[1])
    return torch.where(valid, dn, torch.zeros_like(dn))


class DepthEnv(HolodexEnv):
    def __init__(self, n_envs, cfg: EnvCfg = EnvCfg(), dcfg: DepthCfg = DepthCfg(), backend="cpu", seed=0, **kw):
        self.dcfg, self.seed = dcfg, seed
        self.every = max(1, round(1.0 / (dcfg.hz * cfg.ctrl_dt)))
        assert dcfg.latency < self.every, "latency must be shorter than the capture period"
        super().__init__(n_envs, cfg, backend=backend, seed=seed, **kw)

    # ------------------------------------------------------------------ build hooks
    def _scene_opts(self):
        vis = gs.options.VisOptions(show_world_frame=False, split_envs=self.dcfg.renderer == "raster")
        if self.dcfg.renderer == "batch":
            # use_rasterizer: depth is plane distance already, and it is the cheaper Madrona path
            return dict(vis_options=vis, renderer=gs.renderers.BatchRenderer(use_rasterizer=True))
        return dict(vis_options=vis)

    def _add_entities(self):
        c, rng = self.dcfg, np.random.default_rng(self.seed)
        self.obst, kinds, half, z = [], [], [], []

        def add(kind, morph, hx, hy, hz):
            self.obst.append(self.scene.add_entity(morph))
            kinds.append(kind)
            half.append((hx, hy))
            z.append(hz)

        common = dict(pos=(0.0, 0.0, HIDE_Z), fixed=True, collision=False)
        for _ in range(c.n_box):
            sx, sy, sz = rng.uniform(*c.box_xy), rng.uniform(*c.box_xy), rng.uniform(*c.box_z)
            add("box", gs.morphs.Box(size=(sx, sy, sz), **common), sx / 2, sy / 2, sz / 2)
        for n, kind, rr, hh in ((c.n_leg, "leg", c.leg_r, c.leg_h), (c.n_person, "person", c.person_r, c.person_h)):
            for _ in range(n):
                r, h = rng.uniform(*rr), rng.uniform(*hh)
                add(kind, gs.morphs.Cylinder(radius=r, height=h, **common), r, r, h / 2)
        for _ in range(c.n_wall):
            ln = rng.uniform(*c.wall_len)
            add("wall", gs.morphs.Box(size=(c.wall_thick, ln, c.wall_h), **common), c.wall_thick / 2, ln / 2, c.wall_h / 2)
        self.obst_kind, self._half, self._z = kinds, half, z
        self.room = [self.scene.add_entity(gs.morphs.Box(size=(c.wall_thick, c.room_wall_len, c.wall_h), **common))
                     for _ in range(4)]
        w, h = c.res
        self.depth_cam = self.scene.add_camera(res=(w, h), fov=ORBBEC_VFOV, near=0.05, far=c.range[1] + 2.0, GUI=False)
        if c.renderer == "batch":
            self.scene.add_light(pos=(0.0, 0.0, 3.0), dir=(0.0, 0.0, -1.0), directional=True, castshadow=False)

    def _post_build(self):
        c, N, dev = self.dcfg, self.n, self.dev
        self.obst_links = [e.base_link_idx for e in self.obst]
        self.room_links = [e.base_link_idx for e in self.room]
        self.in_room = torch.zeros(N, device=dev, dtype=torch.bool)
        self.obst_half = torch.tensor(self._half, device=dev, dtype=gs.tc_float)
        self.obst_z = torch.tensor(self._z, device=dev, dtype=gs.tc_float)
        self.obst_wall = wall_mask(self.obst_kind).to(dev)
        # OpenGL camera frame: looks along -z, y up; camera_link looks along +x of base_link (as demo.py)
        self.T_gl = torch.eye(4, device=dev)
        self.T_gl[:3, :3] = torch.tensor([[0, 0, -1], [-1, 0, 0], [0, 1, 0]], dtype=torch.float32, device=dev)
        self.T_off = torch.eye(4, device=dev).repeat(N, 1, 1)
        self.cam_pitch = torch.zeros(N, device=dev)
        w, h = c.res
        F_ = c.pair_gap + 2                                   # newest may be undelivered (latency) -> one extra
        self.frames = torch.zeros(F_, N, h, w, device=dev, dtype=torch.float16)
        self.frame_ep = torch.full((F_, N), -1, device=dev, dtype=torch.long)
        self.frame_cum = torch.zeros(F_, N, 3, device=dev)
        self.cum_twist = torch.zeros(N, 3, device=dev)
        self.ep = torch.zeros(N, device=dev, dtype=torch.long)
        self.scene_type = torch.zeros(N, device=dev, dtype=torch.long)
        self.n_cap, self.since_cap = 0, 0

    # ------------------------------------------------------------------ reset / step
    def reset_idx(self, envs):
        super().reset_idx(envs)
        if len(envs) == 0:
            return
        c, k = self.dcfg, len(envs)
        xy, yaw, active, self.scene_type[envs] = place_obstacles(self.obst_half, self.obst_wall, k, c, self.dev)
        xy = xy + self.qpos0[:2]
        pos = torch.cat([xy, self.obst_z.expand(k, -1)[..., None]], -1)
        pos = torch.where(active[..., None], pos, torch.tensor([0.0, 0.0, HIDE_Z], device=self.dev))
        quat = torch.stack([torch.cos(yaw / 2), torch.zeros_like(yaw), torch.zeros_like(yaw), torch.sin(yaw / 2)], -1)
        self.solver.set_base_links_pos(pos, self.obst_links, envs_idx=envs)
        self.solver.set_base_links_quat(quat, self.obst_links, envs_idx=envs)
        rxy, ryaw, self.in_room[envs] = place_room(k, c, self.dev)
        rpos = torch.cat([rxy + self.qpos0[:2], torch.full((k, 4, 1), c.wall_h / 2, device=self.dev)], -1)
        rpos = torch.where(self.in_room[envs][:, None, None], rpos, torch.tensor([0.0, 0.0, HIDE_Z], device=self.dev))
        rquat = torch.stack([torch.cos(ryaw / 2), torch.zeros_like(ryaw), torch.zeros_like(ryaw), torch.sin(ryaw / 2)], -1)
        self.solver.set_base_links_pos(rpos, self.room_links, envs_idx=envs)
        self.solver.set_base_links_quat(rquat, self.room_links, envs_idx=envs)
        # camera_link in base_link: holodex.yaml xyz, tilted down by pitch (+y rotation), plus the mount error
        self.cam_pitch[envs] = pitch = self._u(c.pitch, k)
        rpy = c.jitter_rot * torch.randn(k, 3, device=self.dev)
        rpy[:, 1] += pitch
        xyz = torch.tensor(ORBBEC_XYZ, device=self.dev) + c.jitter_pos * torch.randn(k, 3, device=self.dev)
        self.T_off[envs] = gu.trans_quat_to_T(xyz, gu.xyz_to_quat(rpy, rpy=True)) @ self.T_gl
        self.ep[envs] += 1
        self.cum_twist[envs] = 0.0

    def step(self, action):
        out = super().step(action)
        self.cum_twist += out[1][:, PRIV["twist"]]          # reset envs add their first twist; their pairs are invalid
        self.since_cap += 1
        if self.global_step % self.every == 0:
            self._capture()
        return out

    def render_depth(self):
        """Clean plane depth (N, H, W) [m] from every env's onboard camera."""
        T = gu.trans_quat_to_T(self.base.get_pos(), self.base.get_quat()) @ self.T_off
        self.depth_cam.set_pose(transform=T)
        d = self.depth_cam.render(rgb=False, depth=True)[1]
        return torch.as_tensor(d, device=self.dev, dtype=torch.float32).reshape(self.n, *self.frames.shape[-2:])

    def _capture(self):
        d = self.render_depth()
        if self.dcfg.noise:
            d = sensor_model(d, self.dcfg)
        i = self.n_cap % len(self.frames)
        self.frames[i] = d.half()
        # an env reset in this very step may render before its new poses reach the geoms: never pair that frame
        self.frame_ep[i] = torch.where(self.step_count == 0, -1, self.ep)
        self.frame_cum[i] = self.cum_twist
        self.n_cap += 1
        self.since_cap = 0

    def _slot(self, j):
        return (self.n_cap - 1 - j) % len(self.frames)       # j captures back from the newest

    def motion_pair(self):
        """Newest delivered frame and the one pair_gap captures earlier: (cur, prev) (N, H, W) fp16 [m, 0 = invalid],
        true twist averaged over the interval (N, 3), valid (N,), age of cur in control steps (int)."""
        o = int(self.since_cap < self.dcfg.latency)          # the newest capture is still in flight
        a, b = self._slot(o), self._slot(o + self.dcfg.pair_gap)
        # both frames from the current episode (a pair from before a reset would describe the old motion)
        valid = (self.frame_ep[a] == self.ep) & (self.frame_ep[b] == self.ep)
        if self.n_cap < o + self.dcfg.pair_gap + 1:
            valid = torch.zeros_like(valid)
        label = (self.frame_cum[a] - self.frame_cum[b]) / (self.dcfg.pair_gap * self.every)
        return self.frames[a], self.frames[b], label, valid, self.since_cap + o * self.every
