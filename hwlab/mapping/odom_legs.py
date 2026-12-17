"""Drive legs through p4_bridge and compare wheel odometry, GICP, IMU yaw and OptiTrack per leg.

  python3 odom_legs.py --motive 150.164.212.163 "frente:0.2,0,0:5.0" "giro:0,0,0.3:20.94"
Each leg is name:vx,vy,wz:seconds, followed by 2.5 s of zero command to settle. Prints one line per leg and,
with --log, appends a JSON line per leg.
"""
import argparse
import json
import math
import os
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from natnet import NatNetClient  # noqa: E402


def pose(m):
    p, q = m.pose.pose.position, m.pose.pose.orientation
    return p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def rel(a, b):
    """b relative to a, in a's frame: (dx, dy, dyaw_deg)."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    c, s = math.cos(a[2]), math.sin(a[2])
    return c * dx + s * dy, -s * dx + c * dy, math.degrees((b[2] - a[2] + math.pi) % (2 * math.pi) - math.pi)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("legs", nargs="+")
    ap.add_argument("--motive", default="150.164.212.163")
    ap.add_argument("--log", default=None)
    a = ap.parse_args()

    rclpy.init()
    n = rclpy.create_node("odom_legs")
    S = {"wheel": None, "icp": None, "imu_yaw": 0.0, "imu_t": None, "icp_turns": 0.0}

    def on_imu(m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if S["imu_t"] is not None:
            S["imu_yaw"] += m.angular_velocity.z * (t - S["imu_t"])
        S["imu_t"] = t

    n.create_subscription(Odometry, "/odom/wheel", lambda m: S.__setitem__("wheel", pose(m)), 20)
    n.create_subscription(Odometry, "/icp/odom", lambda m: S.__setitem__("icp", pose(m)), 20)
    n.create_subscription(Imu, "/imu/data", on_imu, 200)
    pub = n.create_publisher(Twist, "/holodex/cmd", 10)
    threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()

    mc = NatNetClient(a.motive)
    mc.connect()
    t0 = time.time()
    while (S["wheel"] is None or S["icp"] is None or not mc.ids()) and time.time() - t0 < 10:
        time.sleep(0.1)
    if S["wheel"] is None or S["icp"] is None or not mc.ids():
        sys.exit(f"missing: wheel={S['wheel'] is not None} icp={S['icp'] is not None} motive={bool(mc.ids())}")
    rb = mc.ids()[0]

    def mocap():
        s = mc.latest(rb)
        return (s["x"], s["y"], s["yaw"]), s["valid"], time.time() - s["t"]

    def send(vx, vy, wz, T):
        m = Twist()
        m.linear.x, m.linear.y, m.angular.z = vx, vy, wz
        t = time.time()
        while time.time() - t < T:
            pub.publish(m)
            time.sleep(0.05)

    for leg in a.legs:
        name, cmd, T = leg.split(":")
        vx, vy, wz = (float(v) for v in cmd.split(","))
        w0, i0, y0, (m0, _, _) = S["wheel"], S["icp"], S["imu_yaw"], mocap()
        n_inv = [0]
        stop = threading.Event()

        def watch():
            while not stop.is_set():
                n_inv[0] += not mocap()[1]
                time.sleep(0.02)

        th = threading.Thread(target=watch, daemon=True)
        th.start()
        send(vx, vy, wz, float(T))
        send(0.0, 0.0, 0.0, 2.5)
        stop.set()
        w1, i1, y1, (m1, valid, age) = S["wheel"], S["icp"], S["imu_yaw"], mocap()
        W, I, M = rel(w0, w1), rel(i0, i1), rel(m0, m1)
        # yaw over a full turn wraps: report the unwrapped IMU yaw and the GICP/wheel/mocap wrapped deltas
        r = dict(leg=name, cmd=[vx, vy, wz, float(T)], wheel=W, icp=I, imu_dyaw=math.degrees(y1 - y0), mocap=M,
                 dist=dict(wheel=math.hypot(*W[:2]), icp=math.hypot(*I[:2]), mocap=math.hypot(*M[:2])),
                 mocap_valid=valid, mocap_age_ms=age * 1e3, mocap_invalid_samples=n_inv[0])
        d = r["dist"]
        print(f"{name}: dist rodas {d['wheel']:.3f} GICP {d['icp']:.3f} OptiTrack {d['mocap']:.3f} m | "
              f"yaw rodas {W[2]:+.1f} GICP {I[2]:+.1f} IMU {r['imu_dyaw']:+.1f} OptiTrack {M[2]:+.1f} deg | "
              f"GICP no ref. do robo dx {I[0]:+.3f} dy {I[1]:+.3f} | mocap age {age*1e3:.0f} ms inval {n_inv[0]}",
              flush=True)
        if a.log:
            with open(a.log, "a") as f:
                f.write(json.dumps(r) + "\n")
    mc.close()
    os._exit(0)


if __name__ == "__main__":
    main()
