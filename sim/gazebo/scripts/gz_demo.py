#!/usr/bin/env python3
"""Scripted HoloDex demo in Gazebo Harmonic using gz-transport only (no ROS needed).

Start the world first (headless or with GUI), then run this script:
  gz sim -r sim/gazebo/holodex_gazebo/worlds/holodex_lab.sdf        # GUI
  gz sim -s -r --headless-rendering sim/gazebo/holodex_gazebo/worlds/holodex_lab.sdf   # server only
  python3 sim/gazebo/scripts/gz_demo.py [--record demo.mp4] [--csv log.csv]

The command profile is the same as sim/mujoco/demo.py so the simulators can be compared. The video shows every
sensor of the model: Orbbec RGB + depth, Livox Mid-360 point cloud (top view) and the BNO086 IMU.
"""
import argparse, csv, math, os, sys, threading, time
import numpy as np
from gz.transport13 import Node
from gz.msgs10.twist_pb2 import Twist
from gz.msgs10.odometry_pb2 import Odometry
from gz.msgs10.image_pb2 import Image
from gz.msgs10.world_control_pb2 import WorldControl
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.imu_pb2 import IMU
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
from demo_profile import SEGMENTS, command  # noqa: E402
from hud import SENSORS, compose, depth_to_rgb  # noqa: E402

class State:
    def __init__(self):
        self.lock = threading.Lock()
        self.t = 0.0
        self.gt = None
        self.wheel = None
        self.frame = None
        self.frame_t = -1.0
        self.onboard = None
        self.depth = None
        self.cloud = None
        self.imu = None


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", default="holodex_lab")
    ap.add_argument("--record", help="output .mp4 from the /overview camera")
    ap.add_argument("--csv")
    ap.add_argument("--step", action="store_true", help="drive the world clock in lock-step (server started paused)")
    a = ap.parse_args()

    st, node = State(), Node()

    def on_gt(m: Odometry):
        with st.lock:
            st.t = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
            st.gt = (m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation),
                     m.twist.linear.x, m.twist.linear.y, m.twist.angular.z)

    def on_wheel(m: Odometry):
        with st.lock:
            st.wheel = (m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation))

    def on_img(m: Image):
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
        with st.lock:
            st.frame, st.frame_t = img.copy(), m.header.stamp.sec + m.header.stamp.nsec * 1e-9

    def on_onboard(m: Image):
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
        with st.lock:
            st.onboard = img.copy()

    def on_depth(m: Image):
        dep = np.frombuffer(m.data, np.float32).reshape(m.height, m.width)
        with st.lock:
            st.depth = dep.copy()

    def on_cloud(m: PointCloudPacked):
        off = {f.name: f.offset for f in m.field}
        raw = np.frombuffer(m.data, np.uint8).reshape(-1, m.point_step)
        xyz = np.stack([raw[:, off[k]:off[k] + 4].copy().view(np.float32)[:, 0] for k in "xyz"], -1)
        xyz = xyz[np.isfinite(xyz).all(1) & (np.linalg.norm(xyz, axis=1) > SENSORS["livox_frame"]["range"][0])]
        with st.lock:
            st.cloud = xyz + np.asarray(SENSORS["livox_frame"]["xyz"])        # livox_frame -> base_link

    def on_imu(m: IMU):
        q = m.orientation
        with st.lock:
            st.imu = dict(gyro=np.array([m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z]),
                          accel=np.array([m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z]),
                          yaw=yaw_of(q))

    node.subscribe(Odometry, "/odom/ground_truth", on_gt)
    node.subscribe(Odometry, "/odom/wheels", on_wheel)
    if a.record:
        node.subscribe(Image, "/overview", on_img)
        node.subscribe(Image, "/camera/image", on_onboard)
        node.subscribe(Image, "/camera/depth_image", on_depth)
        node.subscribe(PointCloudPacked, "/livox/points/points", on_cloud)
        node.subscribe(IMU, "/imu", on_imu)
    pub = node.advertise("/cmd_vel", Twist)

    T = sum(s[0] for s in SEGMENTS)
    rows, writer, last_frame = [], None, -1.0
    if a.record:
        import imageio
        writer = imageio.get_writer(a.record, fps=30, codec="libx264", quality=8, macro_block_size=8, ffmpeg_params=["-preset", "veryfast"])
    t_start = None
    while True:
        if a.step:   # advance 20 ms of simulated time, then wait for the result
            req = WorldControl(); req.multi_step = 20
            node.request(f"/world/{a.world}/control", req, WorldControl, Boolean, 5000)
        else:
            time.sleep(0.01)
        with st.lock:
            t, gt, wo, frame, ft, onboard = st.t, st.gt, st.wheel, st.frame, st.frame_t, st.onboard
            depth, cloud, imu = st.depth, st.cloud, st.imu
        if gt is None:
            continue
        if t_start is None or t < t_start:   # first sample, or the world was reset
            t_start, rows = t, []
        rt = t - t_start
        if rt > T:
            break
        (vx, vy, wz), label = command(rt)
        msg = Twist(); msg.linear.x, msg.linear.y, msg.angular.z = vx, vy, wz
        pub.publish(msg)
        rows.append([rt, vx, vy, wz, *gt, *(wo or (0, 0, 0))])
        if writer is not None and frame is not None and ft > last_frame:
            writer.append_data(compose(frame, "Gazebo Harmonic", label, (vx, vy, wz), gt[:3], rt, onboard,
                                       depth_to_rgb(depth) if depth is not None else None, cloud, imu))
            last_frame = ft
    pub.publish(Twist())
    if writer is not None:
        writer.close(); print("video:", a.record)
    R = np.array(rows)
    print(f"simulated {R[-1,0]:.1f} s | final ground truth x={R[-1,4]:.2f} y={R[-1,5]:.2f} yaw={math.degrees(R[-1,6]):.1f} deg")
    if a.csv:
        with open(a.csv, "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(["t", "cmd_vx", "cmd_vy", "cmd_wz", "gt_x", "gt_y", "gt_yaw", "gt_vx", "gt_vy", "gt_wz", "odom_x", "odom_y", "odom_yaw"])
            w.writerows(np.round(R, 5).tolist())


if __name__ == "__main__":
    main()
