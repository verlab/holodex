#!/usr/bin/env python3
"""Side-by-side video of two controllers (firmware IK, RL teacher or distilled student), same physics, battery CoM off by
+3 cm, same command sequence in one continuous session (no resets, so the error accumulates).

Default sequence: 3 squares (0.6 m legs), 3 figure-eights at fixed heading (holonomic, tests strafe), forward/back twice,
with 1 s of zero command between phases. Gray dots = the commanded path (command integrated at the commanded heading),
green arrows = commanded heading, colored arrows/trails = each robot. At the end of each phase it prints each robot's
position and heading error vs that reference. Robot A is on the left, B on the right; '' = firmware IK only.

  python sim/genesis/rl/record_compare.py --backend amdgpu --a "" --b runs/student4_tf/last.pt --out docs/media/ik_vs_student.mp4
  python sim/genesis/rl/record_compare.py --backend amdgpu --a runs/teacher4/model_00400.pt --b runs/student4_tf/last.pt \
      --out docs/media/teacher_vs_student.mp4
"""
import argparse
import math
import os
import sys

import cv2
import imageio
import numpy as np
import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from check_dt import load_policy  # noqa: E402
from holodex_env import PRIV, EnvCfg, HolodexEnv  # noqa: E402

R8, W8 = 0.6, 0.5       # figure-eight: x = R sin wt, y = (R/2) sin 2wt -> 1.2 x 0.6 m, period 4 pi s
SQUARE = [(2.0, (0.0, 0.3, 0.0)), (2.0, (0.3, 0.0, 0.0)), (2.0, (0.0, -0.3, 0.0)), (2.0, (-0.3, 0.0, 0.0))]  # = check_dt
FWD_BACK = [(3.0, (0.3, 0.0, 0.0)), (1.0, (0.0, 0.0, 0.0)), (3.0, (-0.3, 0.0, 0.0))]
# phase name -> legs of (seconds, command); a command is (vx, vy, wz) body frame, or a function of the leg's time t
PHASES = [("3 squares", SQUARE * 3),
          ("3 figure-eights", [(3 * 2 * math.pi / W8, lambda t: (R8 * W8 * math.cos(W8 * t), R8 * W8 * math.cos(2 * W8 * t), 0.0))]),
          ("forward / back x2", FWD_BACK + [(1.0, (0.0, 0.0, 0.0))] + FWD_BACK)]
GAP = 1.0               # [s] zero command between phases
COLORS = dict(ik=(1.0, 0.45, 0.1), teacher=(0.15, 0.45, 1.0), student=(0.1, 0.7, 0.25))   # RGB 0-1
STUDENT_LETTER = dict(mlp="A", gru="B", tf="C", tfd="D")
FOV = 40.0              # vertical, as HolodexEnv's camera


def describe(path, ck=None):
    """(name, color) for the overlay."""
    if not path:
        return "Firmware IK (today)", COLORS["ik"]
    ck = torch.load(path, map_location="cpu") if ck is None else ck
    run = os.path.basename(os.path.dirname(path))
    if "arch" in ck:
        return f"Student {STUDENT_LETTER.get(ck['arch'], '?')} ({run})", COLORS["student"]
    return f"RL teacher ({run})", COLORS["teacher"]


def render_depth_pip(depth_hw, d_range, size=(256, 192), label="Orbbec depth"):
    """Colormapped depth frame (RGB uint8) with invalid pixels (0) in black and a crisp label bar."""
    d = depth_hw.float().cpu().numpy()
    d_min, d_max = d_range
    valid = d > 0
    norm = np.clip((d_max - d) / max(d_max - d_min, 1e-3), 0.0, 1.0)
    bgr = cv2.applyColorMap((norm * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
    bgr[~valid] = 0
    rgb = cv2.resize(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), size, interpolation=cv2.INTER_NEAREST)
    w, h = size
    bar_h = 22
    out = np.full((h + bar_h + 4, w + 4, 3), 220, dtype=np.uint8)
    out[2:2 + bar_h, 2:2 + w] = (25, 25, 25)
    cv2.putText(out, label, (8, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (240, 240, 240), 1, cv2.LINE_AA)
    out[2 + bar_h:2 + bar_h + h, 2:2 + w] = rgb
    return out


def make_depth_env(n_envs, cfg, dcfg, backend, seed=0):
    """DepthEnv with per-env top-down pane cameras and shadowless overhead lighting (depth rendering unaffected)."""
    from depth_env import DepthEnv

    class _DepthCompareEnv(DepthEnv):
        def _scene_opts(self):
            opts = super()._scene_opts()
            vis = opts["vis_options"]
            vis.shadow = False
            vis.ambient_light = (0.35, 0.35, 0.35)
            return opts

        def _add_entities(self):
            super()._add_entities()
            self.pane_cams = [
                self.scene.add_camera(res=(640, 720), fov=FOV, GUI=False, debug=True, env_idx=i)
                for i in range(self.n)
            ]

    return _DepthCompareEnv(n_envs, cfg, dcfg, backend=backend, seed=seed, camera_res=None, env_spacing=(14.0, 0.0))


def timeline(ctrl_dt):
    """Per control step: (phase index or -1 for a gap, phase name, command). Phases end with a 1 s gap."""
    out = []
    for p, (name, legs) in enumerate(PHASES):
        for sec, cmd in legs:
            for k in range(round(sec / ctrl_dt)):
                out.append((p, name, cmd(k * ctrl_dt) if callable(cmd) else cmd))
        out += [(-1, "stop", (0.0, 0.0, 0.0))] * round(GAP / ctrl_dt)
    return out


def ref_path(tl, ctrl_dt):
    """Commanded path, integrated as holodex_env does for pos_ref (wz = 0 here, but keep the heading for generality)."""
    pos, hd, pts = np.zeros(2), 0.0, [np.zeros(2)]
    for _, _, (vx, vy, wz) in tl:
        pos = pos + ctrl_dt * np.array([math.cos(hd) * vx - math.sin(hd) * vy, math.sin(hd) * vx + math.cos(hd) * vy])
        hd += wz * ctrl_dt
        pts.append(pos)
    return np.array(pts)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--a", default="", help="left robot checkpoint (teacher or student); '' = firmware IK only")
    ap.add_argument("--b", required=True, help="right robot checkpoint; '' = firmware IK only")
    ap.add_argument("--out", default="compare.mp4")
    ap.add_argument("--backend", default="cpu")
    ap.add_argument("--com-x", type=float, default=0.03, help="battery CoM error [m]")
    ap.add_argument("--friction", type=float, default=0.7)
    ap.add_argument("--fps", type=int, default=25)
    ap.add_argument("--max-s", type=float, default=1e9, help="stop after this many simulated seconds (smoke test)")
    a = ap.parse_args()
    # fixed physics: every range collapsed to one value, identical for both robots; pos_ref never dragged
    cfg = EnvCfg(dt=0.002, episode_s=1e4, friction_surface=(a.friction,) * 2, friction_wheel=(1.0, 1.0),
                 com_shift_x=(a.com_x,) * 2, roller_rolling_friction=(5e-3, 5e-3), com_shift_y=(0.0, 0.0),
                 payload_kg=(0.0, 0.0), motor_torque=(3.0, 3.0), gyro_scale=(1.01, 1.01), pos_err_max=1e9)
    cks = [torch.load(p, map_location="cpu") if p else None for p in (a.a, a.b)]
    tfd_envs = [i for i, ck in enumerate(cks) if ck and ck.get("motion")]
    if tfd_envs:
        from depth_env import DepthCfg
        dc = dict(cks[tfd_envs[0]]["motion"]["dcfg"])
        for i in tfd_envs[1:]:
            dc2 = cks[i]["motion"]["dcfg"]
            for k in ("res", "hz", "latency", "pair_gap", "range"):
                assert dc[k] == dc2[k], f"A and B have incompatible DepthCfg.{k}: {dc[k]} vs {dc2[k]}"
        # raster + split_envs keeps each env's cluttered room isolated and supports debug=True pane cameras;
        # batch (gs_madrona) is CUDA-only and does not render debug overlays
        dc["renderer"] = "raster"
        dc["scene_p"] = (1.0, 0.0, 0.0)
        dc["room_p"] = 1.0
        dc["room_size"] = (6.5, 6.5)
        dc["room_wall_len"] = max(7.0, 6.5 + dc.get("wall_thick", 0.1) + 0.4)
        env = make_depth_env(2, cfg, DepthCfg(**dc), backend=a.backend)
    else:
        env = HolodexEnv(2, cfg, backend=a.backend, camera_res=(1280, 720), env_spacing=(3.0, 0.0))   # A left, B right
    scales, acts = [], []
    for path in (a.a, a.b):
        acts.append(load_policy(path, env))           # sets env.cfg.action_scale from the checkpoint
        if path:
            scales.append(env.cfg.action_scale)
    # one scene = one action_scale; IK sends zero residual so its scale is irrelevant
    assert len(set(scales)) <= 1, f"A and B were trained with different action_scale {scales}"
    env.cfg.action_scale = scales[0] if scales else 5.0
    names, cols = zip(*(describe(p, ck) for p, ck in zip((a.a, a.b), cks)))

    tl = timeline(cfg.ctrl_dt)
    ref = ref_path(tl, cfg.ctrl_dt)
    eight = [i for i, (p, *_) in enumerate(tl) if p == 1]
    assert np.linalg.norm(ref[eight[-1] + 1] - ref[eight[0]]) < 0.01, "figure-eight command does not close"

    off = np.asarray(env.scene.envs_offset)                   # render-only offset of each env
    q0 = env.qpos0[:2].cpu().numpy()
    if tfd_envs:
        box = ref + q0                                        # shared local-frame box so both 640x720 panes match 1:1
    else:
        box = np.concatenate([ref + q0 + off[i, :2] for i in (0, 1)])   # frame the whole commanded path from the start
    obs, priv = env.reset()
    env.cmd_steps = 10 ** 9
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    writer = imageio.get_writer(a.out, fps=a.fps, codec="libx264", quality=8, macro_block_size=8)
    every = round(1 / (a.fps * cfg.ctrl_dt))
    trail, rtrail = {0: [], 1: []}, {0: [], 1: []}
    tan = math.tan(math.radians(FOV / 2))
    valid_cnt, steps_run = [0, 0], 0

    def draw_robot_debug(i, pos_i, yaw_i, href_i):
        c = cols[i]
        env.scene.draw_debug_spheres(np.array(rtrail[i][::3]), radius=0.008, color=(0.55, 0.55, 0.55, 0.9) if tfd_envs else (0.35, 0.35, 0.35, 0.8))
        env.scene.draw_debug_spheres(np.array(trail[i][::2]) * [1, 1, 0] + [0, 0, 0.006], radius=0.012,
                                     color=(*c, 0.9))
        top = pos_i + [0, 0, 0.25]
        env.scene.draw_debug_arrow(top, (0.35 * math.cos(href_i), 0.35 * math.sin(href_i), 0.0), radius=0.008,
                                   color=(0.1, 0.8, 0.2, 0.9))
        env.scene.draw_debug_arrow(top, (0.35 * math.cos(yaw_i), 0.35 * math.sin(yaw_i), 0.0),
                                   radius=0.012, color=(*c, 1.0))

    for k, (p, phase, cmd) in enumerate(tl):
        if k * cfg.ctrl_dt >= a.max_s:
            break
        env.cmd[:] = torch.tensor(cmd, device=env.dev)
        obs[:, :3] = env.cmd                                  # obs carries the command: no one-step lag on changes
        if tfd_envs:
            _, _, _, valid, _ = env.motion_pair()
            for i in tfd_envs:
                valid_cnt[i] += int(valid[i])
        steps_run += 1
        with torch.no_grad():
            ua, ub = acts[0](obs, priv), acts[1](obs, priv)   # both on the full batch: a student's window stays consistent
            act = torch.stack([ua[0], ub[1]])
            obs, priv, *_ = env.step(act)
        herr = np.degrees(priv[:, PRIV["heading_err"]][:, 0].cpu().numpy())
        perr = 100 * priv[:, PRIV["pos_err"]].norm(dim=-1).cpu().numpy()
        if p >= 0 and k + 1 < len(tl) and tl[k + 1][0] != p:
            print(f"t={(k + 1) * cfg.ctrl_dt:5.1f}s end of {phase:18s} " + "   ".join(
                f"{names[i]}: |e| {perr[i]:5.1f} cm, heading {herr[i]:+6.1f} deg" for i in (0, 1)), flush=True)
        if (k + 1) % every:
            continue
        yaw = env.yaw().cpu().numpy()
        href = env.heading_ref.cpu().numpy()
        if tfd_envs:
            pos = env.robot.get_pos().cpu().numpy()           # split_envs renders each env in its own local frame
            pref = env.pos_ref.cpu().numpy()
            for i in (0, 1):
                trail[i].append(pos[i].copy())
                rtrail[i].append([*pref[i], 0.003])
            box = np.concatenate([box, pos[:, :2]])
            lo, hi = box.min(0) - 0.85, box.max(0) + 0.85
            mid = np.array([*(lo + hi) / 2, 0.0])
            mid[1] += 0.08 * (hi - lo)[1]                     # room for the text band at top & depth PiP at bottom-right
            h = max((hi - lo)[1] * 1.18 / 2 / tan, (hi - lo)[0] / 2 / (tan * 640 / 720))
            panes = []
            for i in (0, 1):
                env.scene.clear_debug_objects()
                draw_robot_debug(i, pos[i], yaw[i], href[i])
                env.pane_cams[i].set_pose(pos=mid + [0, 0, h], lookat=mid, up=(0.0, 1.0, 0.0))
                panes.append(env.pane_cams[i].render(rgb=True)[0])
            img = np.ascontiguousarray(np.concatenate(panes, axis=1))
            cv2.line(img, (640, 92), (640, 720), (220, 220, 220), 2)
            dw, dh = env.dcfg.res
            for i in tfd_envs:
                pip = render_depth_pip(env.frames[env._slot(0)][i], env.dcfg.range, (256, 192),
                                       f"Orbbec depth ({dw}x{dh})")
                x1, y1 = 640 * (i + 1) - 10, 720 - 10
                img[y1 - pip.shape[0]:y1, x1 - pip.shape[1]:x1] = pip
        else:
            pos = env.robot.get_pos().cpu().numpy() + off
            pref = env.pos_ref.cpu().numpy() + off[:, :2]
            env.scene.clear_debug_objects()
            for i in (0, 1):
                trail[i].append(pos[i].copy())
                rtrail[i].append([*pref[i], 0.003])
                draw_robot_debug(i, pos[i], yaw[i], href[i])
            box = np.concatenate([box, pos[:, :2]])           # grows only: zooms out if a robot drifts off the path
            lo, hi = box.min(0) - 0.45, box.max(0) + 0.45
            mid = np.array([*(lo + hi) / 2, 0.0])
            mid[1] += 0.06 * (hi - lo)[1]                     # room for the text band at the top
            h = max((hi - lo)[1] * 1.15 / 2 / tan, (hi - lo)[0] / 2 / (tan * 16 / 9))
            # pure top-down, robot front (+x) = screen right, left (+y) = screen up
            env.cam.set_pose(pos=mid + [0, 0, h] - off[0], lookat=mid - off[0], up=(0.0, 1.0, 0.0))   # the camera adds env 0's offset itself
            img = np.ascontiguousarray(env.cam.render(rgb=True)[0])
        t = (k + 1) * cfg.ctrl_dt
        cv2.rectangle(img, (0, 0), (1280, 92), (255, 255, 255), -1)
        cv2.putText(img, f"t = {t:4.1f} s   {phase}   cmd vx {cmd[0]:+.2f} vy {cmd[1]:+.2f} m/s wz {cmd[2]:+.1f}   "
                    f"CoM +{a.com_x * 100:.0f} cm   gray = commanded path", (16, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (30, 30, 30), 2)
        for i in (0, 1):
            rgb = tuple(int(255 * v) for v in cols[i])
            cv2.putText(img, f"{'AB'[i]}: {names[i]}", (16 + 640 * i, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, rgb, 2)
            cv2.putText(img, f"heading err {herr[i]:+5.1f} deg   pos err {perr[i]:5.1f} cm", (16 + 640 * i, 84),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, rgb, 2)
        writer.append_data(img)
    writer.close()
    if tfd_envs:
        print("depth valid pairs: " + ", ".join(
            f"{'AB'[i]} {valid_cnt[i]}/{steps_run} ({100 * valid_cnt[i] / max(steps_run, 1):.1f}%)" for i in tfd_envs),
            flush=True)
    print(f"video: {a.out}  ({len(tl) * cfg.ctrl_dt:.1f} s sequence)")


if __name__ == "__main__":
    main()
