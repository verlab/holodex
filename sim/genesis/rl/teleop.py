#!/usr/bin/env python3
"""Drive HoloDex with the keyboard in Genesis' live viewer: the firmware IK and an RL policy side by side, same
command, same physics (battery CoM off by --com-x, as in the video).

  python sim/genesis/rl/teleop.py --policy runs/teacher2b/model_00200.pt        (teacher or student checkpoint)

On this PC run it in WSL (WSLg) with GALLIUM_DRIVER=d3d12 (runs/teleop.sh): the Windows viewer crashes in OpenGL
(0xC0000005, also demo.py --viewer), and WSL's default llvmpipe renders on the CPU at ~10 fps. Click the window first.

Keys (viewer window focused), held down like a gamepad, combinable (e.g. up + left = diagonal):
  arrows  forward / back / strafe      Q / E   rotate left / right
  + / -   faster / slower              B       reset both robots
Mouse: drag to orbit, scroll to zoom. I shows Genesis' own key help.
Robot nearest the camera start = firmware IK (today), the other = the policy.
"""
import argparse
import os
import sys
import time

import genesis as gs
import torch
from genesis.vis.keybindings import Key, KeyAction, Keybind

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from check_dt import load_policy  # noqa: E402
from holodex_env import PRIV, EnvCfg, HolodexEnv  # noqa: E402

AXES = {Key.UP: (0, 1), Key.DOWN: (0, -1), Key.LEFT: (1, 1), Key.RIGHT: (1, -1), Key.Q: (2, 1), Key.E: (2, -1)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", required=True)
    ap.add_argument("--backend", default="cpu")
    ap.add_argument("--dt", type=float, default=0.005, help="physics step; 0.002 = training fidelity, slower")
    ap.add_argument("--com-x", type=float, default=0.03, help="battery CoM error [m]")
    ap.add_argument("--friction", type=float, default=0.7)
    ap.add_argument("--debug-keys", action="store_true", help="print every key event the window receives")
    a = ap.parse_args()
    cfg = EnvCfg(dt=a.dt, episode_s=1e4, friction_surface=(a.friction,) * 2, friction_wheel=(1.0, 1.0),
                 com_shift_x=(a.com_x,) * 2, com_shift_y=(0.0, 0.0), roller_rolling_friction=(5e-3, 5e-3),
                 payload_kg=(0.0, 0.0), motor_torque=(3.0, 3.0))
    env = HolodexEnv(2, cfg, backend=a.backend, env_spacing=(0.0, 1.2), viewer=True)
    act = load_policy(a.policy, env)
    held = {}                                                   # key -> (axis, sign) while pressed
    st = dict(v=0.3, w=1.0, reset=False)

    def speed(d):
        st["v"] = min(cfg.cmd_vx, max(0.05, st["v"] + 0.05 * d))  # stay inside the trained command range
        st["w"] = min(cfg.cmd_wz, max(0.2, st["w"] + 0.2 * d))
        print(f"\nspeed {st['v']:.2f} m/s, {st['w']:.1f} rad/s")

    binds = [Keybind(f"drive_{k.name}_{act_.name}", k, act_, callback=f, allow_overload=True)
             for k, ax in AXES.items()
             for act_, f in ((KeyAction.PRESS, lambda k=k, ax=ax: held.__setitem__(k, ax)),
                             (KeyAction.RELEASE, lambda k=k: held.pop(k, None)))]
    binds += [Keybind("faster", Key.EQUAL, KeyAction.PRESS, callback=speed, args=(1,), allow_overload=True),
              Keybind("faster_kp", Key.NUM_ADD, KeyAction.PRESS, callback=speed, args=(1,), allow_overload=True),
              Keybind("slower", Key.MINUS, KeyAction.PRESS, callback=speed, args=(-1,), allow_overload=True),
              Keybind("slower_kp", Key.NUM_SUBTRACT, KeyAction.PRESS, callback=speed, args=(-1,), allow_overload=True),
              Keybind("reset_robots", Key.B, KeyAction.PRESS, callback=lambda: st.__setitem__("reset", True),
                      allow_overload=True)]
    env.scene.viewer.register_keybinds(*binds)
    if a.debug_keys:
        env.scene.viewer._pyrender_viewer.push_handlers(on_key_press=lambda s, m: print(f"\nkey {s:#x} mods {m}"))
    print(__doc__)

    obs, priv = env.reset()
    env.cmd_steps = 10 ** 9                                     # the keyboard owns the command
    t_next, k = time.perf_counter(), 0
    while True:
        if st["reset"]:
            obs, priv = env.reset()
            act.reset()
            st["reset"] = False
        cmd = [0.0, 0.0, 0.0]
        for ax, sign in list(held.values()):
            cmd[ax] += sign
        lim = (st["v"], min(st["v"], cfg.cmd_vy), st["w"])
        env.cmd[:] = torch.tensor([max(-1.0, min(1.0, c)) * m for c, m in zip(cmd, lim)], device=env.dev)
        with torch.no_grad():
            u = act(obs, priv)
        u[0] = 0.0                                              # env 0 = firmware IK only
        try:
            obs, priv, *_ = env.step(u)
        except gs.GenesisException:                             # window closed
            break
        k += 1
        if k % 10 == 0:
            h = torch.rad2deg(priv[:, PRIV["heading_err"]][:, 0]).tolist()
            print(f"\rcmd vx {env.cmd[0, 0]:+.2f} vy {env.cmd[0, 1]:+.2f} wz {env.cmd[0, 2]:+.1f} | heading error  "
                  f"IK {h[0]:+6.1f} deg   policy {h[1]:+6.1f} deg   ", end="", flush=True)
        t_next += cfg.ctrl_dt                                   # real time; if the CPU can't keep up it just runs slower
        time.sleep(max(0.0, t_next - time.perf_counter()))
        t_next = max(t_next, time.perf_counter() - 0.1)


if __name__ == "__main__":
    main()
