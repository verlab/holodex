# Tutorial — HoloDex in Genesis

[Genesis](https://genesis-embodied-ai.github.io/) loads the same MJCF as MuJoCo (56 passive rollers, CAD meshes)
and can run many copies of the robot in parallel on CPU or GPU — useful for reinforcement learning, controller
search or generating odometry datasets.

![Genesis demo](media/genesis_demo.gif)

Video: [`media/genesis_demo.mp4`](media/genesis_demo.mp4)

## 1. Install

```bash
python3 -m venv ~/venvs/holodex-genesis && source ~/venvs/holodex-genesis/bin/activate
pip install torch                   # CPU wheel is fine; CUDA build on NVIDIA, default wheel on Apple silicon (Metal)
pip install -r sim/genesis/requirements.txt
```

Tested with genesis-world 1.4 and PyTorch 2.x (CPU backend). The first build of a scene compiles the kernels
(~1 min); later runs reuse the cache.

## 2. Scripted demo

```bash
python3 sim/genesis/demo.py                              # same command profile as the MuJoCo and Gazebo demos
python3 sim/genesis/demo.py --record genesis_demo.mp4    # follow camera, 1280x720
python3 sim/genesis/demo.py --viewer                     # interactive window
python3 sim/genesis/demo.py --backend gpu                # CUDA / Metal
```

## 3. Parallel environments

```bash
python3 sim/genesis/demo.py --parallel --n-envs 64 --seconds 5
```

Every environment receives a new random holonomic command each second (`vx ∈ ±0.4`, `vy ∈ ±0.3`, `wz ∈ ±1.0`)
through the firmware IK. Inside your own code:

```python
import sys; sys.path.insert(0, "sim/genesis")
from demo import build, ik
scene, robot, _, idx = build(n_envs=256, viewer=False, record=None, backend="gpu")
robot.control_dofs_velocity(ik(vx, vy, wz), idx)     # vx, vy, wz: arrays of shape (256,)
scene.step()
robot.get_pos(), robot.get_quat(), robot.get_dofs_velocity(idx)
```

## 4. Notes

* Wheel velocity control uses Genesis' PD (`set_dofs_kv`, gain 4 N·m·s/rad, ±3 N·m), the same values as the MuJoCo
  velocity actuators.
* Genesis warns that some visual meshes are not watertight; they are visual-only (`contype=conaffinity=0`) and the
  inertia comes from the `<inertial>` tags, so the warning is harmless (`robot.get_mass()` = 14.82 kg).
* On CPU one robot runs at ~4× real time; 16 parallel robots reach 6.8× real time aggregate on the same CPU. On GPU, throughput grows almost linearly with `n_envs`.
