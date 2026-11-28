# HoloDex robot description

`description/holodex_description` is the ROS 2 package that describes the HoloDex after the
November 2026 hardware upgrade: 125 mm mecanum wheels, Tattu 6S 22 Ah battery, Orbbec Astra Pro + Livox
Mid-360, closed ACM body and the 3D-printed electronics case. The meshes come from the Fusion 360
design and from the CadQuery models in [`hardware/upgrade-2026-11/cad`](../hardware/upgrade-2026-11/cad).

![HoloDex model](media/holodex_render.png)

## One source of truth

Every model of the robot is generated from a single YAML file, so the URDF, the MuJoCo/Genesis MJCF
and the Gazebo SDF can never drift apart:

```mermaid
flowchart LR
    F["Fusion 360<br>Holodex design<br>(chassis STLs)"] --> B
    C["CadQuery upgrade parts<br>hardware/upgrade-2026-11/cad"] --> B
    B["scripts/build_meshes.py"] --> M["meshes/visual/*.stl<br>config/mesh_manifest.json<br>(roller poses from CAD)"]
    Y["config/holodex.yaml<br>masses · wheels · sensors · limits"] --> G
    M --> G["scripts/generate_models.py"]
    G --> U["urdf/holodex.urdf.xacro<br>urdf/holodex.urdf"]
    G --> J["mjcf/holodex.xml<br>(MuJoCo + Genesis)"]
    G --> S["sim/gazebo/.../model.sdf<br>(Gazebo Harmonic)"]
```

| File | What it is |
|---|---|
| `config/holodex.yaml` | **Edit this.** Masses, wheel geometry, joint limits (from the firmware), sensor poses and FOVs. |
| `config/mesh_manifest.json` | Generated: mesh files per material and the pose of each of the 56 rollers, measured on the CAD. |
| `meshes/visual/` | Generated: binary STL in metres, `base_link` frame, one file per material (colours come from the manifest). |
| `meshes/holodex_full.glb` | Generated: coloured preview of the whole robot for web viewers / Blender. |
| `urdf/holodex.urdf.xacro` | Generated xacro (arg `mesh_root`). `urdf/holodex.urdf` is the same, already expanded. |
| `mjcf/holodex.xml` | Generated MuJoCo model with 14 passive rollers per wheel; Genesis loads the same file. |
| `launch/display.launch.py` | RViz + robot_state_publisher (+ joint sliders). |

Regenerate after changing the YAML:

```bash
python3 description/holodex_description/scripts/generate_models.py
```

Rebuild the meshes only when the CAD changes (needs `cadquery trimesh fast-simplification`, and the
STL export of the original chassis made from Fusion — see the script header):

```bash
python3 description/holodex_description/scripts/build_meshes.py --fusion <dir with perfil.stl motor.stl ...>
python3 description/holodex_description/scripts/generate_models.py
```

## Frames

`base_link` is the centre of the four wheel axles, at axle height (as in the previous URDF), x forward,
y left, z up (REP-103). `base_footprint` is on the floor, 62.5 mm below.

| Frame | Parent | xyz [m] | Notes |
|---|---|---|---|
| `base_footprint` | — | — | floor projection of `base_link` |
| `base_link` | `base_footprint` | 0, 0, 0.0625 | wheel-axle centre |
| `fl/fr/rl/rr_wheel_link` | `base_link` | ±0.192, ±0.215, 0 | continuous joints `fl_wheel_joint` … `rr_wheel_joint`, axis +y |
| `camera_link` | `base_link` | 0.233, 0, 0.0996 | Orbbec Astra Pro front face, lens height. The driver adds its optical frames below it. |
| `livox_frame` | `base_link` | 0.005, 0, 0.165 | Livox Mid-360 optical centre (default frame of `livox_ros_driver2`). M12 connector faces backwards. |
| `imu_link` | `base_link` | −0.0168, 0, 0.0488 | **BNO086** (main IMU) on a printed bracket in the T-slot of the upper central cross-member, 17 mm behind the robot centre, on the yaw axis line. x forward, z up. |
| `bmi160_link` | `base_link` | −0.099, −0.060, −0.034 | BMI160 on the carrier board (legacy, **approximate**). |

### Sensors

| Sensor | Frame | Simulated in | Model |
|---|---|---|---|
| Orbbec Astra Pro | `camera_link` | MuJoCo, Genesis, Gazebo | RGB 640×480 + depth 0.6–8 m, 60° × 49.5° |
| Livox Mid-360 | `livox_frame` | MuJoCo, Genesis, Gazebo | 360° × (−7°…+56°), 32 lines, 0.1–40 m, 10 Hz, 2 cm noise |
| BNO086 | `imu_link` | MuJoCo, Genesis, Gazebo | gyro + accelerometer at 200 Hz with noise/bias, fused orientation (game rotation vector) |

The BNO086 sits exactly where the robot centre is blocked by the upper aluminium cross-member (x 213–233 mm,
z 56–76 mm in CAD), so it hangs from the member's rear T-slot, between the battery (top at 52 mm) and the top plate.
![BNO086 placement](media/imu_bno086_placement.png)

Use the **game rotation vector** (no magnetometer): the four steppers and the battery cables are a few centimetres
away. Its noise parameters (`gyro_noise`, `accel_noise`, `gyro_bias`) are in `holodex.yaml`.

The joint names are the ones the firmware publishes on `/joint_states`
(`firmware/esp32_firmware/main/micro_ros_bridge.cpp`), so `robot_state_publisher` animates the wheels of the
real robot and of every simulator without remapping.

Positive rotation of every wheel joint drives the robot forward.

## Wheels and rollers

The wheels are 125 mm mecanum wheels with 14 barrel rollers each. The roller hand is chosen so that the robot
obeys the firmware kinematics (`firmware/esp32_firmware/main/mecanum_kinematics.cpp`):

```
FL = (vx − vy − K·wz) / r      FR = (vx + vy + K·wz) / r
RL = (vx + vy − K·wz) / r      RR = (vx − vy + K·wz) / r        K = lx + ly = 0.192 + 0.215 m, r = 0.0625 m
```

Seen from above, the axes of the rollers touching the floor form an **O** (FL and RR rollers along
x = −y, FR and RL along x = y). This was checked in MuJoCo: a pure `vy` command moves the robot to +y and a
pure `wz` command turns it without translation. Mount the physical wheels the same way.

In the URDF the rollers are only visuals fixed to the wheel (enough for TF/RViz). In MJCF and SDF every roller
is a separate body with a passive hinge and a convex mesh collider, so the sideways motion comes from contact
physics, not from a kinematic shortcut.

## Inertial parameters

| Body | Mass | Source |
|---|---|---|
| `base_link` | 12.9 kg | frame, 4× NEMA 23, 4× TB6600, 6S 22 Ah battery (~2.6 kg), ACM, case, sensors — estimate, weigh the robot to refine |
| each wheel | 0.48 kg | hub, side plates, coupler (0.31 kg) + 14 rollers × 12 g |
| **total** | **14.8 kg** | |

## Geometry the rest of the stack still has to adopt

The firmware and the wheel odometry still use the geometry of the old wheels. They are **not** changed in
this branch so the robot keeps working until the new wheels are mounted:

| Parameter | Old value (firmware `main.cpp`, `mecanum_wheel_odometry/config/params.yaml`) | New (this description) |
|---|---|---|
| wheel radius | 0.050 m | **0.0625 m** |
| track width (2·ly) | 0.390 m | **0.430 m** |
| wheel base (2·lx) | 0.380 m | **0.384 m** |

When the 125 mm wheels are installed, change `MecanumKinematics kinematics(0.0625f, 0.430f, 0.384f)` in
`firmware/esp32_firmware/main/main.cpp` and the three values in `mecanum_wheel_odometry/config/params.yaml`.
`holodex_bringup/urdf/holodex.urdf` (used by `rsp.launch.py`) can then be replaced by
`description/holodex_description/urdf/holodex.urdf`.

## View it

```bash
colcon build --packages-select holodex_description
source install/setup.bash
ros2 launch holodex_description display.launch.py
```

Without ROS, open `meshes/holodex_full.glb` in any glTF viewer, or run the MuJoCo viewer
(`python3 -m mujoco.viewer --mjcf sim/mujoco/scene.xml`).
