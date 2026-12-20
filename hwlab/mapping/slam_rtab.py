"""Feeds the frames of slam_compare.py to RTAB-Map (rtabmap_ros humble), one at a time, and saves its trajectory.
Depth only (no color was recorded), so loops come from ICP proximity, not from images.  python3 slam_rtab.py <seq>"""
import subprocess
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

sys.path.insert(0, "/w")
import slam_compare as S  # noqa: E402

seq = sys.argv[1]
d = S.Data(seq)
cal = "_cal" if sys.argv[2:] == ["cal"] else ""
if cal:
    S.use_calibration()
db = f"/w/out/{seq}_rtab{cal}.db"
ICP = {"Reg/Strategy": "1", "Reg/Force3DoF": "true", "Icp/VoxelSize": "0.05", "Icp/PointToPlane": "true", "Icp/PointToPlaneK": "20",
       "Icp/MaxCorrespondenceDistance": "0.2", "Icp/MaxTranslation": "0.4", "Icp/CorrespondenceRatio": "0.2", "Icp/Iterations": "30"}
ODO = {**ICP, "OdomF2M/ScanSubtractRadius": "0.05", "OdomF2M/ScanMaxSize": "20000", "Odom/ResetCountdown": "1", "Odom/ScanKeyFrameThr": "0.8"}
MAP = {**ICP, "RGBD/ProximityBySpace": "true", "RGBD/ProximityMaxGraphDepth": "0", "RGBD/ProximityPathMaxNeighbors": "1",
       "RGBD/NeighborLinkRefining": "true", "RGBD/LinearUpdate": "0.05", "RGBD/AngularUpdate": "0.05", "Rtabmap/DetectionRate": "0",
       "Mem/NotLinkedNodesKept": "false", "Mem/STMSize": "10", "RGBD/OptimizeMaxError": "3.0"}
ros = ["frame_id:=base_link", "odom_frame_id:=odom", "wait_for_transform:=1.0", "topic_queue_size:=200", "sync_queue_size:=200", "qos:=1",
       "qos_scan:=1", "qos_odom:=1"]
arg = lambda P, extra: ["--ros-args", *sum((["-p", x] for x in ros + extra), []), *sum((["-p", f"{k}:='{v}'"] for k, v in P.items()), [])]  # noqa: E731
log = open(f"/w/log/rtab_{seq}{cal}_nodes.log", "w")
pr = [subprocess.Popen(["ros2", "run", "rtabmap_odom", "icp_odometry", *arg(ODO, ["guess_frame_id:=wheel_odom", "publish_null_when_lost:=false"])],
                       stdout=log, stderr=log),
      subprocess.Popen(["ros2", "run", "rtabmap_slam", "rtabmap", "-d", *arg(MAP, ["subscribe_depth:=false", "subscribe_rgb:=false",
                        "subscribe_scan_cloud:=true", "approx_sync:=false", f"database_path:={db}"])], stdout=log, stderr=log)]
rclpy.init()
n = rclpy.create_node("feeder")
got = {}
n.create_subscription(Odometry, "/odom", lambda m: got.__setitem__(round(Time.from_msg(m.header.stamp).nanoseconds * 1e-9, 3), m.pose.pose), 100)
pub, br, sb = n.create_publisher(PointCloud2, "/scan_cloud", 100), TransformBroadcaster(n), StaticTransformBroadcaster(n)
t_end = time.time() + 40
while pub.get_subscription_count() < 2 and time.time() < t_end:
    rclpy.spin_once(n, timeout_sec=.1)
print("subscribers", pub.get_subscription_count(), flush=True)
time.sleep(1)
F = [PointField(name=c, offset=4 * i, datatype=7, count=1) for i, c in enumerate("xyz")]
P, est, miss = np.zeros((len(d.order), 3)), np.zeros(3), 0
for k, i in enumerate(d.order):
    t = 1000.0 + round(k / 15.0, 3)
    st = Time(nanoseconds=int(round(t * 1000)) * 1000000).to_msg()
    q = d.dr[i]
    T = TransformStamped()
    T.header.stamp, T.header.frame_id, T.child_frame_id = st, "wheel_odom", "base_link"
    T.transform.translation.x, T.transform.translation.y = float(q[0]), float(q[1])
    T.transform.rotation.z, T.transform.rotation.w = float(np.sin(q[2] / 2)), float(np.cos(q[2] / 2))
    br.sendTransform(T)
    p = S.tf(S.TBO, d.cloud(i, 4)).astype(np.float32)    # already in base_link
    m = PointCloud2(height=1, width=len(p), fields=F, is_bigendian=False, point_step=12, row_step=12 * len(p), is_dense=True)
    m.header.stamp, m.header.frame_id, m.data = st, "base_link", p.tobytes()
    pub.publish(m)
    e = time.time() + 3
    while round(t, 3) not in got and time.time() < e:
        rclpy.spin_once(n, timeout_sec=.02)
    if round(t, 3) in got:
        o = got[round(t, 3)]
        est = np.array([o.position.x, o.position.y, 2 * np.arctan2(o.orientation.z, o.orientation.w)])
    else:
        miss += 1
        est = S.mul(est, S.rel(d.dr[d.order[k - 1]], q)) if k else est
        if miss > 60 and miss > .5 * (k + 1):
            print("no odometry from RTAB-Map, stopping")
            break
    P[k] = est
    time.sleep(.03)
print("frames without odometry", miss, "of", len(P), flush=True)
np.save(f"/w/out/{seq}_rtab_odom{cal}.npy", P)
time.sleep(5)
for x in pr:
    subprocess.run(["pkill", "-INT", "-P", str(x.pid)])
for x in pr:
    x.wait(timeout=60)
r = subprocess.run(["rtabmap-export", "--poses", "--poses_format", "10", "--output", f"{seq}_rtab{cal}", "--output_dir", "/w/out", db], capture_output=True, text=True)
print((r.stdout + r.stderr)[-900:])
G = np.loadtxt(f"/w/out/{seq}_rtab{cal}_poses.txt")
k = np.round((G[:, 0] - 1000.0) * 15).astype(int)
G = np.c_[G[:, 1:3], 2 * np.arctan2(G[:, 6], G[:, 7])]
C = np.array([S.mul(g, S.rel(P[j], np.zeros(3))) for g, j in zip(G, k)])     # graph correction, held between nodes
Q = np.array([S.mul(C[max(np.searchsorted(k, j, "right") - 1, 0)], P[j]) for j in range(len(P))])
np.save(f"/w/out/{seq}_rtab{cal}.npy", Q)
print("RTABDONE", seq, "nodes", len(k))
