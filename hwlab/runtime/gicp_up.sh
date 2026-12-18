#!/usr/bin/env bash
# Camera + GICP for the runtime's --odom gicp (Orange Pi), in tmux session `gicp`: Astra driver (window cam), the static
# TFs (tf: camera 24 cm ahead / 17 cm above the floor = 11 cm above base_link; IMU 3.5 cm behind the centre, measured
# 2026-12-18) and pointcloud_odometry with params_lab.yaml (6.5 m range, stride 8; window icp). NO p4_bridge: run.py
# owns the P4 serial and publishes /imu/data and /odom/wheel itself.
#   bash ~/holodex/hwlab/runtime/gicp_up.sh            # camera on (only if it is not) and GICP with an empty map
#   bash ~/holodex/hwlab/runtime/gicp_up.sh            # again, before every run: new GICP, the camera is NOT touched
# The camera stays on all day: on 2026-12-18 the 5 V glitched (camera off the USB, P4 reset) only when it was switched
# on or off. Stop everything with: tmux kill-session -t gicp
set -u
S=gicp
PARAMS=${PARAMS:-$HOME/holodex/pointcloud_odometry/config/params_lab.yaml}
CPUS=${CPUS:-0-5}                              # cores 6 and 7 are run.py's (helper threads and the 50 Hz loop)
# depth only. use_uvc_camera:=false: with enable_color:=false alone the driver still ran the colour sensor (MJPEG, 30 Hz)
CAM=${CAM:-use_uvc_camera:=false enable_point_cloud:=true enable_colored_point_cloud:=false enable_color:=false enable_ir:=false}
ENV="source /opt/ros/humble/setup.bash; source $HOME/orb/orbbec_ws/install/setup.bash; source $HOME/ros2_ws/install/setup.bash"
once() { bash -c "$ENV; timeout $1 ros2 topic echo --no-daemon --once $2 $3 --field header" >/dev/null 2>&1; }
cam_alive() { pgrep -x astra_camera_no >/dev/null && ! grep -q onDeviceDisconnected /tmp/gicp_cam.log && once 5 /camera/depth/camera_info sensor_msgs/msg/CameraInfo; }
gone() { for _ in $(seq 60); do pgrep -f "$1" >/dev/null || return 0; sleep 0.2; done; echo "$1 does not stop"; return 1; }

if cam_alive; then
  echo "camera already on: kept"
else
  ok=0
  for try in 1 2 3; do
    tmux kill-session -t =$S 2>/dev/null; gone "[a]stra_camera_node" || exit 1
    : > /tmp/gicp_cam.log
    tmux new-session -d -s $S -n cam "bash -c '$ENV; taskset -c $CPUS ros2 launch astra_camera astra_pro.launch.xml $CAM 2>&1 | tee /tmp/gicp_cam.log'"
    if once 20 /camera/depth/camera_info sensor_msgs/msg/CameraInfo; then
      sleep 5                                  # the drops came within 1-3 s of the first frames: let it settle
      if cam_alive; then ok=1; echo "camera on (try $try)"; break; fi
    fi
    echo "camera try $try failed"
  done
  [ $ok = 1 ] || { echo "NO CAMERA: check lsusb, the projector and the 5 V"; exit 1; }
  tmux new-window -d -t $S -n tf "bash -c '$ENV; ros2 run tf2_ros static_transform_publisher --x 0.24 --y 0 --z 0.11 --frame-id base_link --child-frame-id camera_link & ros2 run tf2_ros static_transform_publisher --x -0.035 --y 0 --z 0.0 --frame-id base_link --child-frame-id imu_link; wait'"
fi
tmux kill-window -t $S:icp 2>/dev/null; gone "[c]omponent_container_mt" || exit 1
tmux new-window -d -t $S -n icp "bash -c '$ENV; taskset -c $CPUS ros2 launch pointcloud_odometry pointcloud_odometry.launch.py params_file:=$PARAMS 2>&1 | tee /tmp/gicp_icp.log'"
if once 20 /icp/odom nav_msgs/msg/Odometry; then
  echo "GICP up (it tracks only once run.py publishes /imu/data and /odom/wheel)"
else
  echo "no /icp/odom: check 'tmux attach -t $S'"; exit 1
fi
