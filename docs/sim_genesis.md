# Tutorial — HoloDex in Genesis

[Genesis](https://genesis-embodied-ai.github.io/) loads the same MJCF as MuJoCo (56 passive rollers, CAD meshes)
and can run many copies of the robot in parallel on CPU or GPU — useful for reinforcement learning, controller
search or generating odometry datasets.

![Genesis demo](media/genesis_demo.gif)

Video: [`media/genesis_demo.mp4`](media/genesis_demo.mp4) — follow camera in a textured lab, with the onboard
Orbbec Astra Pro (RGB + depth, 0.6–4 m colour scale) rendered from `camera_link`, the Mid-360 point cloud (in the
scene and in a top view) and the BNO086 readings.

![Genesis lab frame](media/genesis_lab_frame.png)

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

### The lab scene

`lab_scene.py` builds a 10 × 8 m lab around the robot: polished concrete floor with saw-cut joints, painted walls
with baseboards, a door, a whiteboard, a pallet of cardboard boxes, a steel shelf, a desk, a concrete pillar and
traffic cones. All textures are generated procedurally the first time (cached in `sim/genesis/assets/cache/`), so
nothing is downloaded. Lighting: one shadow-casting directional light, three ceiling point lights and floor
reflections. Use `--scene plain` for the bare floor.

### Sensors

All built in `demo.build()` with Genesis' native sensors, at the poses of `holodex.yaml`:

| Sensor | Genesis | Read |
|---|---|---|
| Livox Mid-360 | `gs.sensors.Lidar` + `SphericalPattern` 360° × (−7°…+56°), 450 × 32 rays, 0.1–40 m, 2 cm noise | `read_sensors(robot)` → points in `base_link` |
| BNO086 | `gs.sensors.IMU` at `imu_link` with the gyro/accel noise and bias of the YAML | `read_sensors(robot)` → gyro, accel, yaw |
| Orbbec Astra Pro | camera attached to `base_link` at `camera_link` (below) | `orbbec.render(rgb=True, depth=True)` |

Genesis' ray caster has no self-exclusion and the Mid-360 optical centre is inside its own collision cylinder, so the
simulated rays start 3 cm higher (1 cm above the cylinder). The main video camera is created with `debug=True` so
the LiDAR hits, drawn as debug spheres, appear in it but not in the onboard camera.

### Onboard camera

A second camera is attached to `base_link` at the `camera_link` pose (60° × 49.5°, 640 × 480) and rendered every
frame with RGB and depth, like the Orbbec. In your own code:

```python
scene, robot, (main_cam, orbbec), idx = build(1, False, True, "cpu")
orbbec.move_to_attach()
rgb, depth = orbbec.render(rgb=True, depth=True)[:2]      # depth in metres
```

### Photorealistic rendering (NVIDIA GPU)

The default renderer is Genesis' rasterizer (works on CPU and Apple silicon, ~0.35 s/frame for both cameras at
720p on CPU). On a Linux machine with an NVIDIA GPU and Genesis' LuisaRender ray tracer installed, the same demo can
be path-traced:

```bash
python3 sim/genesis/demo.py --record genesis_rt.mp4 --renderer raytracer --backend gpu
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

## 4. Throughput benchmark (RL)

```bash
python3 sim/genesis/bench.py                                        # CPU sweep 1..256 envs
python3 sim/genesis/bench.py --backend gpu --envs 256 1024 4096 8192
python3 sim/genesis/bench.py --dt 0.005                             # coarser physics step
```

Control steps per second (policy at 50 Hz) vs number of robots, one process per point; results are appended to
`sim/genesis/bench_results.csv`. `upright` is the share of robots still on their wheels (sanity check for coarse `dt`).
Reference, i5-12400F (CPU, 6C/12T): ~370 steps/s at `dt=0.002` saturated from 16 envs (~75 h per 10^8 steps),
~880 steps/s at `dt=0.005`.
AMD RX 7600 (`--backend amdgpu`, ROCm 7.2 in WSL2, GPU overclocked to 3 GHz), 4096 envs: ~1,750 steps/s at
`dt=0.002`, ~4,100 steps/s at `dt=0.005` (~7 h per 10^8 steps).

## 5. Notes

* Wheel velocity control uses Genesis' PD (`set_dofs_kv`, gain 4 N·m·s/rad, ±3 N·m), the same values as the MuJoCo
  velocity actuators.
* Genesis warns that some visual meshes are not watertight; they are visual-only (`contype=conaffinity=0`) and the
  inertia comes from the `<inertial>` tags, so the warning is harmless (`robot.get_mass()` = 14.82 kg).
* On CPU one robot runs at ~4× real time; 16 parallel robots reach 6.8× real time aggregate on the same CPU. On GPU, throughput grows almost linearly with `n_envs`.
