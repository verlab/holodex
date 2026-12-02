#!/usr/bin/env python3
"""Self-check of depth_env.py: obstacle placement never on the robot, sensor model, tilt, motion pairs and labels.

  python sim/genesis/rl/test_depth.py                     # CPU, rasterizer, 8 envs
"""
import argparse
import math
import os
import sys

import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from depth_env import DepthCfg, DepthEnv, footprint_dist, place_obstacles, place_room, sensor_model  # noqa: E402
from holodex_env import PRIV, EnvCfg  # noqa: E402


def check_placement():
    c = DepthCfg()
    K = 20
    half = torch.rand(K, 2) * torch.tensor([1.0, 3.0]) + 0.01
    is_wall = torch.arange(K) >= 17
    xy, yaw, active, scene = place_obstacles(half, is_wall, 20000, c, "cpu")
    # independent check: points on a grid over each active footprint are all beyond keepout
    g = torch.linspace(-1, 1, 21)
    u = torch.stack(torch.meshgrid(g, g, indexing="ij"), -1).reshape(-1, 2)            # (P, 2) in [-1, 1]^2
    loc = u[None, None] * half[None, :, None]                                       # (1, K, P, 2)
    cs, sn = torch.cos(yaw)[..., None], torch.sin(yaw)[..., None]
    wx = xy[..., 0:1] + cs * loc[..., 0] - sn * loc[..., 1]
    wy = xy[..., 1:2] + sn * loc[..., 0] + cs * loc[..., 1]
    dmin = torch.hypot(wx, wy).min(-1).values                                      # (n, K)
    assert (dmin[active] > c.keepout - 1e-4).all(), dmin[active].min()
    assert torch.allclose(footprint_dist(torch.tensor([[2.0, 0.0]]), torch.zeros(1), torch.tensor([[0.5, 1.0]])),
                          torch.tensor([1.5]))
    assert not active[scene == 2].any(), "empty scene has obstacles"
    w = active[scene == 1]
    assert (w.sum(-1) <= 1).all() and not w[:, ~is_wall].any(), "wall scene must show one wall only"
    share = [(scene == i).float().mean().item() for i in range(3)]
    print(f"placement ok: min footprint dist {dmin[active].min():.3f} m (keepout {c.keepout}), "
          f"{active[scene == 0].float().mean():.2f} of pool shown in clutter, scene shares {share}")


def check_room():
    c = DepthCfg()
    xy, yaw, on = place_room(5000, c, "cpu")
    half = torch.tensor([c.wall_thick / 2, c.room_wall_len / 2])
    d = footprint_dist(xy, yaw, half.expand(*yaw.shape, 2))                       # robot to each wall's slab
    assert (d > c.keepout - 1e-4).all() and (d < c.room_size[1]).all(), (d.min(), d.max())
    # robot inside: opposite walls on opposite sides (their centres' midpoint is the room centre)
    gap = (xy[:, 0] - xy[:, 1]).norm(dim=-1) - c.wall_thick, (xy[:, 2] - xy[:, 3]).norm(dim=-1) - c.wall_thick
    for g in gap:
        assert (g > c.room_size[0] - 1e-3).all() and (g < c.room_size[1] + 1e-3).all()
    print(f"room ok: wall dist {d.min():.2f}..{d.max():.2f} m, share in room {on.float().mean():.2f}")


def check_sensor():
    c = DepthCfg(drop_p=0.0)
    d = torch.linspace(0.1, 12.0, 96)[None, None].repeat(4, 72, 1)        # smooth ramp along x
    out = sensor_model(d, c)
    out_of_range = (d < c.range[0] - 0.05) | (d > c.range[1] + 0.3)
    assert (out[out_of_range] == 0).all(), "out-of-range pixels must be invalid"
    inr = (d > 1.0) & (d < 7.0)
    assert (out[inr] > 0).float().mean() > 0.95, "valid range mostly kept"
    one = torch.full((1, 200, 200), 1.0)
    e = (sensor_model(one, c) - one)[0]
    std = e.std().item()
    assert 0.0015 < std < 0.004, std
    step = torch.full((1, 72, 96), 3.0)
    step[:, :, 48:] = 1.5                                                    # foreground edge -> holes along it
    hole = sensor_model(step, c)[0] == 0
    assert hole[:, 46:50].all() and not hole[:, :40].any()
    c2 = DepthCfg(drop_p=0.2)
    drop = (sensor_model(torch.full((64, 72, 96), 2.0), c2) == 0).float().mean().item()
    assert 0.05 < drop < 0.15, drop
    print(f"sensor ok: noise std at 1 m {std * 1000:.2f} mm, edge holes, drop share {drop:.3f}")


def check_env(backend, n):
    c = DepthCfg(renderer="raster", res=(64, 48), scene_p=(0.0, 0.0, 1.0), room_p=0.0, pitch=(0.0, math.radians(25)))
    env = DepthEnv(n, EnvCfg(dt=0.005), c, backend=backend)
    d = d0 = env.render_depth()
    assert d.shape == (n, 48, 64)
    # empty floor: tilting down shows more floor (pixels nearer than far)
    floor = (d < c.range[1]).float().mean((1, 2))
    r = torch.corrcoef(torch.stack([floor.cpu(), env.cam_pitch.cpu()]))[0, 1].item()
    assert r > 0.9, r
    print(f"tilt ok: corr(pitch, floor share) = {r:.3f}")
    # a reset moves the obstacles and the robot; the next render must already see that
    env.dcfg.scene_p = (1.0, 0.0, 0.0)
    env.reset_idx(torch.arange(n, device=env.dev))
    d1 = env.render_depth()
    assert ((d - d1).abs().amax((1, 2)) > 0.1).all(), "render did not follow the reset"
    # drive forward: pairs become valid and the label is the twist averaged over the interval
    env.cmd_steps = 10 ** 9
    act = torch.zeros(n, 4, device=env.dev)
    tw = []
    for k in range(40):
        env.cmd[:] = torch.tensor([0.3, 0.0, 0.0], device=env.dev)
        _, priv, _, done, _ = env.step(act)
        assert not done.any()
        tw.append(priv[:, PRIV["twist"]])
        cur, prev, lab, valid, age = env.motion_pair()
        if k < 3:
            assert not valid.any(), "pair valid before two captures"
    assert valid.all()
    j = env.n_cap - 1 - (age - env.since_cap) // env.every         # index of the delivered capture
    last = env.every * (j + 1) - 1                                   # step index of that capture in tw
    want = torch.stack(tw[last - env.every * c.pair_gap + 1: last + 1]).mean(0)
    assert torch.allclose(lab, want, atol=1e-5), (lab, want)
    assert lab[:, 0].mean() > 0.1, lab
    # a reset invalidates that env's pair until two new frames arrive
    env.reset_idx(torch.tensor([0], device=env.dev))
    assert not env.motion_pair()[3][0] and env.motion_pair()[3][1:].all()
    print(f"pairs ok: label vx {lab[:, 0].mean():.3f} m/s at 0.3 cmd, age {age} steps, captures every {env.every}")
    # a room fills the upper half that the open floor leaves invalid
    env.dcfg.room_p = 1.0
    env.reset_idx(torch.arange(n, device=env.dev))
    env.step(torch.zeros(n, 4, device=env.dev))           # renderers sync entity poses on step, not on reset
    up = (env.render_depth()[:, :24] < c.range[1]).float().mean().item()
    up0 = (d0[:, :24] < c.range[1]).float().mean().item()
    assert up > up0 + 0.2, (up, up0)          # walls beyond 8 m or above the ray stay invalid
    print(f"room ok: {up:.2f} of the upper half within range (open floor: {up0:.2f})")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", default="cpu")
    ap.add_argument("--n-envs", type=int, default=8)
    a = ap.parse_args()
    torch.manual_seed(0)
    check_placement()
    check_room()
    check_sensor()
    check_env(a.backend, a.n_envs)
    print("all depth checks passed")


if __name__ == "__main__":
    main()
