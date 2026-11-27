#!/usr/bin/env python3
"""Drive HoloDex in the MuJoCo viewer with the keyboard.

  python3 teleop.py            (macOS: mjpython teleop.py)

Keys (viewer window focused):
  I / K   forward / backward          J / L   strafe left / right
  U / O   rotate left / right         SPACE   stop
  + / -   speed up / slow down        R       reset pose
Every key sets a velocity that stays until another key or SPACE, like a gamepad latch.
"""
import os, sys, time
import mujoco.viewer

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from holodex_mujoco import HolodexSim  # noqa: E402

KEYS = {ord("I"): (1, 0, 0), ord("K"): (-1, 0, 0), ord("J"): (0, 1, 0), ord("L"): (0, -1, 0),
        ord("U"): (0, 0, 1), ord("O"): (0, 0, -1), ord(" "): (0, 0, 0)}


def main():
    sim = HolodexSim()
    state = {"cmd": (0, 0, 0), "v": 0.3, "w": 1.0, "reset": False}

    def on_key(k):
        if k in KEYS:
            state["cmd"] = KEYS[k]
        elif k in (ord("="), ord("+"), 334):
            state["v"] = min(1.2, state["v"] + 0.1); state["w"] = min(3.0, state["w"] + 0.3)
        elif k in (ord("-"), 333):
            state["v"] = max(0.1, state["v"] - 0.1); state["w"] = max(0.3, state["w"] - 0.3)
        elif k == ord("R"):
            state["reset"] = True
        print(f"\rcmd {state['cmd']}  v={state['v']:.1f} m/s  w={state['w']:.1f} rad/s   ", end="", flush=True)

    print(__doc__)
    with mujoco.viewer.launch_passive(sim.model, sim.data, key_callback=on_key) as v:
        v.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        v.cam.trackbodyid = sim.model.body("base_link").id
        v.cam.distance, v.cam.elevation = 2.0, -25
        t0 = time.time()
        while v.is_running():
            if state["reset"]:
                sim.reset(); state["reset"] = False; t0 = time.time()
            cx, cy, cw = state["cmd"]
            sim.set_cmd(cx * state["v"], cy * state["v"], cw * state["w"])
            sim.step(0.02)
            v.sync()
            lag = sim.time - (time.time() - t0)
            if lag > 0:
                time.sleep(lag)


if __name__ == "__main__":
    main()
