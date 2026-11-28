# HoloDex — MuJoCo

| File | |
|---|---|
| `scene.xml` | lab scene (floor, crates, walls) including the generated robot MJCF |
| `holodex_mujoco.py` | `HolodexSim`: firmware IK + limits, encoder ticks, IMU, wheel odometry |
| `teleop.py` | keyboard driving in the MuJoCo viewer |
| `demo.py` | scripted demo, video (`--record`, `--pip`), plot and CSV |
| `ros2_bridge.py` | same ROS 2 topics as the ESP32-P4 firmware (`/cmd_vel`, `/wheel/ticks`, `/imu/data_raw`, …) |

Tutorial: [docs/sim_mujoco.md](../../docs/sim_mujoco.md)
