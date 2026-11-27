# Tutorial — HoloDex in Gazebo Harmonic

The `holodex_gazebo` package runs the HoloDex in Gazebo Harmonic (gz-sim 8) with the **same ROS 2 interface as
the real robot**, so `holodex_bringup`, the ICP odometry, the EKF and Nav2 can be tested without hardware.

![Gazebo demo](media/gazebo_demo.gif)

Video: [`media/gazebo_demo.mp4`](media/gazebo_demo.mp4) (overview camera + Orbbec RGB and depth, Mid-360 top view and
BNO086 readings, all read from the Gazebo sensor topics)

## What is simulated

| Real robot | Simulation | ROS 2 topic |
|---|---|---|
| ESP32-P4 + 4× NEMA 23 | `MecanumDrive` system on the wheel joints (same IK as the firmware), 56 passive rollers in DART | `/cmd_vel` |
| AS5600 encoders | `firmware_emulator.py` (4096 ticks/rev, firmware message layout) | `/wheel/ticks`, `/joint_states` |
| firmware wheel odometry | `firmware_emulator.py` | `/odom/raw` |
| BNO086 | IMU sensor at `imu_link`, 200 Hz, gyro/accel noise and bias from `holodex.yaml` | `/imu/data_raw` |
| Orbbec Astra Pro | RGB-D camera, 640×480 @ 30 Hz, 60°, 0.6–8 m | `/camera/color/image_raw`, `/camera/depth/image_raw`, `/camera/depth/points` |
| Livox Mid-360 | GPU LiDAR, 360° × (−7°…+56°), 32 lines, 10 Hz | `/livox/points` |
| — | ground truth | `/odom/ground_truth` (+ TF `odom → base_footprint` if `ground_truth_tf:=true`) |

## 1. Install (Ubuntu 22.04 + ROS 2 Humble)

```bash
sudo curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
  | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt update && sudo apt install gz-harmonic ros-humble-ros-gzharmonic ros-humble-teleop-twist-keyboard
```

On macOS or any distro without packages, Gazebo also installs from conda-forge:
`micromamba create -n gz -c conda-forge gz-sim8 python` (this is how the demo video was rendered).

## 2. Build

```bash
cd ~/ros2_ws/src/holodex          # this repository
colcon build --packages-up-to holodex_gazebo
source install/setup.bash
```

## 3. Run

```bash
ros2 launch holodex_gazebo sim.launch.py                       # Gazebo GUI + RViz
ros2 run teleop_twist_keyboard teleop_twist_keyboard           # Shift+J / Shift+L strafe
```

Launch arguments:

| Argument | Default | |
|---|---|---|
| `world` | `worlds/holodex_lab.sdf` | any SDF world; the robot is included as `model://holodex` |
| `headless` | `false` | `true` runs the server only, with headless rendering for the sensors |
| `rviz` | `true` | RViz with the robot, TF, LiDAR and depth clouds |
| `ground_truth_tf` | `true` | publish `odom → base_footprint` from ground truth; set `false` when the EKF of `holodex_bringup` provides it |

### Run the real perception / odometry stack against the simulator

```bash
ros2 launch holodex_gazebo sim.launch.py ground_truth_tf:=false
ros2 launch holodex_bringup <odometry or navigation launch> use_sim_time:=true
```

Update `mecanum_wheel_odometry/config/params.yaml` to the 125 mm wheels first (see
[robot_description.md](robot_description.md#geometry-the-rest-of-the-stack-still-has-to-adopt)).

## 4. Without ROS (gz-transport only)

```bash
export GZ_SIM_RESOURCE_PATH=$PWD/sim/gazebo/holodex_gazebo/models:$PWD/description
gz sim -r sim/gazebo/holodex_gazebo/worlds/holodex_lab.sdf                 # GUI
gz topic -t /cmd_vel -m gz.msgs.Twist -p 'linear: {y: 0.3}'                # strafe left
python3 sim/gazebo/scripts/gz_demo.py --record gazebo_demo.mp4 --csv log.csv  # scripted demo (same profile as MuJoCo)
```

`gz_demo.py` needs the Gazebo Python bindings (`gz.transport13`, `gz.msgs10`), `numpy`, `imageio[ffmpeg]` and
`pillow`. For a headless machine start the server with `gz sim -s -r --headless-rendering ...`.

## 5. Notes

* The model file is generated: edit `description/holodex_description/config/holodex.yaml` and run
  `generate_models.py`, never `model.sdf` by hand.
* Meshes are referenced as `model://holodex_description/meshes/...`; the launch file adds the right folders to
  `GZ_SIM_RESOURCE_PATH`.
* With 56 roller links the DART solver runs at ~0.9× real time on a laptop CPU; rendering the camera, the LiDAR and
  the overview camera at the same time brings it to ~0.4×. Everything is stamped with `/clock`, so the ROS nodes do
  not care.
* The IMU accelerometer in Gazebo is noisy: with 56 mesh rollers DART's contacts make the chassis vibrate, giving
  ±10 m/s² (1 σ) on z while driving (the mean is right, 9.8 m/s²; the gyro is clean). Low-pass it (≈ 20 Hz) before use,
  as the BNO086 does internally. Switching DART to the Bullet collision detector halves the vibration but runs ~15×
  slower, so it is not the default. MuJoCo and Genesis do not show this.
* `gz_frame_id` triggers an "element not defined in SDF" warning on older sdformat versions; it is used by
  gz-sensors 8 to set the frame ids (`camera_link`, `livox_frame`, `imu_link`) and is harmless.
