#!/usr/bin/env bash
# Camera + GICP for the runtime's --odom gicp (Orange Pi). Starts tmux session `gicp`: Astra driver, the static TFs
# (camera 24 cm ahead / 17 cm above the floor = 11 cm above base_link; IMU 3.5 cm behind the centre, measured
# 2026-12-18) and pointcloud_odometry with params_lab.yaml (6.5 m range, stride 8). NO p4_bridge: run.py owns the P4 serial and publishes
# /imu/data and /odom/wheel itself. Stop with: tmux kill-session -t gicp
#   bash ~/holodex/hwlab/runtime/gicp_up.sh            # then wait for /icp/odom (the script checks it)
set -u
S=gicp
PARAMS=${PARAMS:-$HOME/holodex/pointcloud_odometry/config/params_lab.yaml}
CPUS=${CPUS:-0-5}                              # cores 6 and 7 are run.py's (helper threads and the 50 Hz loop)
# depth only: colour (MJPEG decode) and IR are not used by the GICP and slow the control loop down (shared memory)
CAM=${CAM:-uvc_vendor_id:=11205 uvc_product_id:=1281 enable_point_cloud:=true enable_colored_point_cloud:=false enable_color:=false enable_ir:=false}
ENV="source /opt/ros/humble/setup.bash; source $HOME/orb/orbbec_ws/install/setup.bash; source $HOME/ros2_ws/install/setup.bash"
if tmux has-session -t =$S 2>/dev/null; then echo "tmux session $S already running"; exit 1; fi
if tmux has-session -t =load 2>/dev/null; then echo "WARNING: tmux session 'load' is up (old test stack, maybe p4_bridge on the serial)"; fi
tmux new-session -d -s $S -n cam "bash -c '$ENV; taskset -c $CPUS ros2 launch astra_camera astra_pro.launch.xml $CAM 2>&1 | tee /tmp/gicp_cam.log'"
tmux new-window -t $S -n tf "bash -c '$ENV; ros2 run tf2_ros static_transform_publisher --x 0.24 --y 0 --z 0.11 --frame-id base_link --child-frame-id camera_link & ros2 run tf2_ros static_transform_publisher --x -0.035 --y 0 --z 0.0 --frame-id base_link --child-frame-id imu_link; wait'"
sleep 6
tmux new-window -t $S -n icp "bash -c '$ENV; taskset -c $CPUS ros2 launch pointcloud_odometry pointcloud_odometry.launch.py params_file:=$PARAMS 2>&1 | tee /tmp/gicp_icp.log'"
echo "waiting for /icp/odom ..."
bash -c "$ENV; timeout 20 ros2 topic echo --no-daemon --once /icp/odom nav_msgs/msg/Odometry --field header" \
  && echo "GICP up (it tracks only once run.py publishes /imu/data and /odom/wheel)" \
  || echo "no /icp/odom yet: check 'tmux attach -t $S' (camera enumerated? projector on? wait 10 s after power-on)"
