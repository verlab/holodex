#!/usr/bin/env python3
"""Scripted HoloDex demo in Gazebo Harmonic using gz-transport only (no ROS needed).

Start the world first (headless or with GUI), then run this script:
  gz sim -r sim/gazebo/holodex_gazebo/worlds/holodex_lab.sdf        # GUI
  gz sim -s -r --headless-rendering sim/gazebo/holodex_gazebo/worlds/holodex_lab.sdf   # server only
  python3 sim/gazebo/scripts/gz_demo.py [--record demo.mp4] [--csv log.csv]

The command profile is the same as sim/mujoco/demo.py so the simulators can be compared.
"""
import argparse, csv, math, os, sys, threading, time
import numpy as np
from gz.transport13 import Node
from gz.msgs10.twist_pb2 import Twist
from gz.msgs10.odometry_pb2 import Odometry
from gz.msgs10.image_pb2 import Image
from gz.msgs10.world_control_pb2 import WorldControl
from gz.msgs10.boolean_pb2 import Boolean

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
from demo_profile import SEGMENTS, command  # noqa: E402

class State:
    def __init__(self):
        self.lock = threading.Lock()
        self.t = 0.0
        self.gt = None
        self.wheel = None
        self.frame = None
        self.frame_t = -1.0
        self.onboard = None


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

    node.subscribe(Odometry, "/odom/ground_truth", on_gt)
    node.subscribe(Odometry, "/odom/wheels", on_wheel)
    if a.record:
        node.subscribe(Image, "/overview", on_img)
        node.subscribe(Image, "/camera/image", on_onboard)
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
            writer.append_data(overlay(frame, label, vx, vy, wz, gt, onboard))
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


def overlay(img, label, vx, vy, wz, gt, inset=None):
    from PIL import Image as PImage, ImageDraw, ImageFont
    im = PImage.fromarray(img)
    if inset is not None:   # onboard Orbbec RGB, picture-in-picture
        w, h = 384, 288
        pip = PImage.fromarray(inset).resize((w, h))
        x0, y0 = im.width - w - 20, im.height - h - 20
        ImageDraw.Draw(im).rectangle([x0 - 3, y0 - 3, x0 + w + 2, y0 + h + 2], fill=(10, 14, 20))
        im.paste(pip, (x0, y0))
    d = ImageDraw.Draw(im, "RGBA")
    try:
        f1, f2 = ImageFont.truetype("DejaVuSans.ttf", 26), ImageFont.truetype("DejaVuSansMono.ttf", 20)
    except OSError:
        f1 = f2 = ImageFont.load_default()
    d.rounded_rectangle([16, 16, max(560, 48 + d.textlength(f"HoloDex · Gazebo Harmonic · {label}", font=f1)), 128], radius=10, fill=(10, 14, 20, 175))
    d.text((32, 26), f"HoloDex · Gazebo Harmonic · {label}", fill=(255, 255, 255), font=f1)
    d.text((32, 66), f"cmd_vel vx {vx:+.2f}  vy {vy:+.2f}  wz {wz:+.2f}", fill=(150, 220, 255), font=f2)
    d.text((32, 94), f"pose    x {gt[0]:+.2f}  y {gt[1]:+.2f}  yaw {math.degrees(gt[2]):+4.0f}°", fill=(200, 255, 170), font=f2)
    if inset is not None:
        d.rounded_rectangle([im.width - 404, im.height - 340, im.width - 170, im.height - 312], radius=6, fill=(10, 14, 20, 175))
        d.text((im.width - 396, im.height - 338), "Orbbec RGB (onboard)", fill=(255, 255, 255), font=f2)
    return np.asarray(im)


if __name__ == "__main__":
    main()
