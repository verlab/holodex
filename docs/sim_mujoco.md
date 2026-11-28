# Tutorial — HoloDex in MuJoCo

MuJoCo is the quickest way to try controllers and the odometry pipeline on the HoloDex. The model
([`description/holodex_description/mjcf/holodex.xml`](../description/holodex_description/mjcf/holodex.xml))
has the real CAD meshes, 14.8 kg of mass and 56 passive rollers, so strafing and slip come from contact
physics.

![MuJoCo demo](media/mujoco_demo.gif)

Video: [`media/mujoco_demo.mp4`](media/mujoco_demo.mp4)

## 1. Install

```bash
python3 -m venv ~/venvs/holodex-sim && source ~/venvs/holodex-sim/bin/activate
pip install -r sim/requirements.txt
```

Tested with MuJoCo 3.3 / 4.0 on Ubuntu 22.04 and macOS (Apple silicon).

## 2. Look at the robot

```bash
python3 -m mujoco.viewer --mjcf sim/mujoco/scene.xml
```

In the viewer: **Ctrl + right-drag** to apply forces, `Tab` for the side panels, and in *Rendering → Geom groups*
toggle group 3 to show the collision shapes (chassis box, sensor shapes, rollers).

## 3. Drive it with the keyboard

```bash
python3 sim/mujoco/teleop.py          # macOS: mjpython sim/mujoco/teleop.py
```

| Key | Motion |
|---|---|
| `I` / `K` | forward / backward |
| `J` / `L` | strafe left / right |
| `U` / `O` | rotate left / right |
| `Space` | stop |
| `+` / `-` | faster / slower |
| `R` | reset |

## 4. Scripted demo, video and plots

```bash
python3 sim/mujoco/demo.py                                   # prints final pose and odometry drift
MUJOCO_GL=egl python3 sim/mujoco/demo.py --record demo.mp4 --plot tracking.png --csv log.csv
```

* `--camera chase|top|orbbec` picks the main view. The video shows every sensor: the Mid-360 hits drawn in the scene
  (coloured by height) and in a top view, the Orbbec RGB and depth images and the BNO086 readings
  (`--no-sensors` for the plain view).
* On a headless Linux machine use `MUJOCO_GL=egl` (GPU) or `MUJOCO_GL=osmesa` (CPU).
* The CSV has the command, the ground truth and the wheel odometry (firmware forward kinematics) every 20 ms.

![tracking](media/mujoco_demo_tracking.png)

What the plot shows: forward motion is tracked almost perfectly; strafing reaches about 80 % of the command because
the rollers slip sideways (as on the real robot), and the yaw rate shows the typical small oscillation of mecanum
wheels when the contact moves from one roller to the next. The wheel odometry therefore over-estimates lateral
motion — exactly the drift the ICP / EKF stack has to correct.

## 5. Use it from Python

```python
import sys; sys.path.insert(0, "sim/mujoco")
from holodex_mujoco import HolodexSim

sim = HolodexSim()
sim.set_cmd(vx=0.3, vy=0.0, wz=0.5)      # body twist, as /cmd_vel
for _ in range(100):
    sim.step(0.02)                        # 20 ms (firmware control period)
print(sim.pose(), sim.odom, sim.wheel_ticks(), sim.imu())
scan = sim.lidar_scan()                   # (N, 4) Mid-360 points in livox_frame: x y z intensity
from holodex_mujoco import OrbbecRenderer
rgb, depth = OrbbecRenderer(sim).render() # needs MUJOCO_GL=egl/osmesa without a display
```

The Mid-360 is ray-cast with `mj_multiRay` (32 lines × 450 azimuths, grid shifted every scan as a stand-in for the
real rosette pattern, 2 cm noise); rays see the world, not the robot.

`HolodexSim` applies the firmware IK, the 25 rad/s speed limit and the 50 rad/s² ramp, and quantises the encoders to
4096 ticks/rev like the AS5600.

## 6. Connect the ROS 2 stack

`ros2_bridge.py` runs the simulator behind the same topics as the ESP32-P4 micro-ROS node:

| Topic | Type | Notes |
|---|---|---|
| `/cmd_vel` (sub) | `geometry_msgs/Twist` | 0.5 s watchdog |
| `/wheel/ticks` | `std_msgs/Int32MultiArray` | `[fl, fr, rl, rr, t_us]`, 4096 ticks/rev |
| `/joint_states` | `sensor_msgs/JointState` | `fl_wheel_joint` … |
| `/imu/data_raw` | `sensor_msgs/Imu` | BNO086 gyro + accel (noise + bias), frame `imu_link` |
| `/imu/bno086` | `sensor_msgs/Imu` | same + game-rotation-vector orientation |
| `/livox/points` | `sensor_msgs/PointCloud2` | Mid-360, 10 Hz, frame `livox_frame`, x y z intensity |
| `/camera/color/image_raw`, `/camera/depth/image_raw` | `sensor_msgs/Image` | Orbbec, frame `camera_link` (`--camera-rate`, default 10 Hz) |
| `/odom/raw` | `nav_msgs/Odometry` | firmware wheel odometry |
| `/odom/ground_truth` | `nav_msgs/Odometry` | for evaluation |
| `/clock` | `rosgraph_msgs/Clock` | run the rest with `use_sim_time:=true` |

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
python3 sim/mujoco/ros2_bridge.py --viewer
ros2 launch holodex_description display.launch.py gui:=false use_sim_time:=true
ros2 launch mecanum_wheel_odometry <your launch> use_sim_time:=true   # consumes /wheel/ticks
ros2 run teleop_twist_keyboard teleop_twist_keyboard                  # Shift+J / Shift+L strafe
```

Set the wheel odometry to the new geometry (`wheel_radius 0.0625`, `track_width 0.430`, `wheel_base 0.384`)
when it runs against the simulator — see [robot_description.md](robot_description.md#geometry-the-rest-of-the-stack-still-has-to-adopt).

## 7. Change the robot

Edit `description/holodex_description/config/holodex.yaml` (masses, sensor poses, motor limits…) and run
`python3 description/holodex_description/scripts/generate_models.py`. Contact parameters of the rollers
(friction, `solref`, damping) are in the `roller` default class written by the generator.
