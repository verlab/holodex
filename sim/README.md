# HoloDex simulation

Three simulators, one robot model. All of them load models generated from
[`description/holodex_description/config/holodex.yaml`](../description/holodex_description/config/holodex.yaml)
(see [docs/robot_description.md](../docs/robot_description.md)), every wheel has **14 passive rollers**,
and the wheels are driven with the **same inverse kinematics and limits as the ESP32-P4 firmware**.

| | [MuJoCo](mujoco/) | [Genesis](genesis/) | [Gazebo Harmonic](gazebo/) |
|---|---|---|---|
| Best for | fast iteration, controller tuning, ROS 2 bridge without Gazebo | batched / GPU rollouts, RL, dataset generation | full ROS 2 stack with simulated Orbbec + Mid-360 |
| Model | `mjcf/holodex.xml` | same MJCF | `models/holodex/model.sdf` |
| Physics | MuJoCo 3.x, 2 ms, elliptic cones | Genesis rigid solver, 2 ms | DART, 1 ms |
| Sensors | BNO086 IMU, Orbbec RGB-D, Mid-360 LiDAR (ray-cast), encoders | BNO086 IMU, Orbbec RGB-D, Mid-360 LiDAR (native sensors), textured lab | BNO086 IMU, Orbbec RGB-D, Mid-360 GPU LiDAR, encoders |
| ROS 2 | `ros2_bridge.py` (firmware topics) | — | `holodex_gazebo` package (ros_gz bridge + firmware emulator) |
| Speed (CPU, this robot) | ~10× real time | ~4× real time (1 env), 6.8× aggregate with 16 envs | ~0.9× real time (~0.4× with all sensors rendering) |
| Tutorial | [docs/sim_mujoco.md](../docs/sim_mujoco.md) | [docs/sim_genesis.md](../docs/sim_genesis.md) | [docs/sim_gazebo.md](../docs/sim_gazebo.md) |

Every demo video shows all the robot's sensors with the same layout: Orbbec RGB and depth, a top view of the
Mid-360 point cloud and the BNO086 readings. The demos of the three simulators replay the same command sequence
([`demo_profile.py`](demo_profile.py)): forward, strafe, diagonal, spin, strafe and a holonomic figure-8.

| MuJoCo | Gazebo Harmonic | Genesis |
|---|---|---|
| ![MuJoCo](../docs/media/mujoco_demo.gif) | ![Gazebo](../docs/media/gazebo_demo.gif) | ![Genesis](../docs/media/genesis_demo.gif) |

Full videos: [`docs/media/`](../docs/media/).

### How close are they?

Achieved / commanded velocity on the demo profile (ground truth, body frame):

| | forward 0.4 m/s | strafe 0.3 m/s | spin 1 rad/s | final pose after 24.5 s |
|---|---|---|---|---|
| MuJoCo | 99 % | 83 % | 94 % | (0.57, 0.61) m, 156° |
| Genesis | 99 % | 95 % | 99 % | (0.46, 0.71) m, 169° |
| Gazebo (DART) | 100 % | 95 % | 99 % | (0.45, 0.67) m, 172° |

Forward motion agrees everywhere; lateral slip depends on the contact model (MuJoCo's soft contacts slip more).
Calibrate the roller friction in `holodex.yaml` / the generator against a strafe test on the real robot before
trusting absolute slip numbers.

## Install

```bash
pip install -r sim/requirements.txt            # MuJoCo demos and the model generator
pip install genesis-world torch                # Genesis (CPU wheel is enough; use CUDA/Metal torch for GPU)
sudo apt install ros-humble-ros-gzharmonic     # Gazebo Harmonic + ros_gz on Ubuntu 22.04 (see docs/sim_gazebo.md)
```

## Quick start

```bash
# MuJoCo: interactive viewer with keyboard driving (macOS: use mjpython)
python3 sim/mujoco/teleop.py

# MuJoCo: scripted demo with video + plot
MUJOCO_GL=egl python3 sim/mujoco/demo.py --record demo.mp4 --pip --plot tracking.png

# Genesis: scripted demo / 64 parallel environments
python3 sim/genesis/demo.py --record genesis.mp4
python3 sim/genesis/demo.py --parallel --n-envs 64

# Gazebo: whole ROS 2 interface of the real robot
colcon build --packages-up-to holodex_gazebo && source install/setup.bash
ros2 launch holodex_gazebo sim.launch.py
```
