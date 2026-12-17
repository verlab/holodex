"""ROS 2 bridge that owns the HoloDex P4 serial port.

Publishes /imu/data (sensor_msgs/Imu, frame imu_link) from the firmware IMU stream and /odom/wheel
(nav_msgs/Odometry, odom -> base_link) from the step counters, so the GICP node gets its gyro and wheel
initial guess. Motion comes in on /holodex/cmd (geometry_msgs/Twist): forwarded as `V vx vy wz` at 20 Hz while
the last message is younger than 0.3 s; the firmware's 500 ms watchdog stops the robot if this node dies.
Motors are ENABLEd on the first non-zero command and DISABLEd after 3 s without commands.

  python3 p4_bridge.py  (needs pyserial on PYTHONPATH, e.g. from ~/holodex/.venv)
"""
import math
import re
import threading
import time

import rclpy
import serial
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu

PORT = "/dev/holodex-p4"
R, SPR, L = 0.06, 6400.0, 0.385  # wheel radius [m], steps per rev, lx + ly [m]
TOK = re.compile(r"([GAQ]),(\d+),(-?\d+\.\d{4}),(-?\d+\.\d{4}),(-?\d+\.\d{4})(?:,(-?\d+\.\d{4}))?$")


def fk(d):
    """Step deltas (FL, RL, FR, RR, rolling-forward sense) -> body (dx, dy, dyaw)."""
    w = [x / SPR * 2 * math.pi * R for x in d]
    return (sum(w) / 4, (-w[0] + w[1] + w[2] - w[3]) / 4, (-w[0] - w[1] + w[2] + w[3]) / (4 * L))


class Bridge(Node):
    def __init__(self):
        super().__init__("p4_bridge")
        self.s = serial.Serial(PORT, 115200, timeout=0.02)
        time.sleep(0.3)
        self.s.write(b"\nIMU ON\n")
        self.lock = threading.Lock()
        self.pub_imu = self.create_publisher(Imu, "/imu/data", 50)
        self.pub_odom = self.create_publisher(Odometry, "/odom/wheel", 20)
        self.create_subscription(Twist, "/holodex/cmd", self.on_cmd, 10)
        self.cmd, self.cmd_t, self.enabled, self.last_motion = (0.0, 0.0, 0.0), 0.0, False, 0.0
        self.pos, self.pos_t = None, 0.0
        self.x = self.y = self.th = 0.0
        self.acc = (0.0, 0.0, 9.81)
        self.n_imu = 0
        self.buf = ""
        self.create_timer(0.05, self.tick)
        threading.Thread(target=self.rx, daemon=True).start()

    def write(self, line):
        with self.lock:
            self.s.write((line + "\n").encode())

    def on_cmd(self, m):
        self.cmd, self.cmd_t = (m.linear.x, m.linear.y, m.angular.z), time.time()

    def tick(self):
        now = time.time()
        moving = now - self.cmd_t < 0.3 and any(abs(c) > 1e-6 for c in self.cmd)
        if moving and not self.enabled:
            self.write("ENABLE")
            self.enabled = True
        if now - self.cmd_t < 0.3 and self.enabled:
            self.write("V %.4f %.4f %.4f" % self.cmd)
            self.last_motion = now
        if self.enabled and now - self.last_motion > 3.0:
            self.write("DISABLE")
            self.enabled = False
        self.write("STATUS")

    def rx(self):
        while rclpy.ok():
            self.buf += self.s.read(65536).decode(errors="replace")
            *lines, self.buf = self.buf.split("\n")
            for line in lines:
                if line.startswith("IMUD"):
                    self.on_imu(line)
                elif line.startswith("STATUS"):
                    m = re.search(r"pos=(-?\d+),(-?\d+),(-?\d+),(-?\d+)", line)
                    if m:
                        self.on_pos([int(v) for v in m.groups()])

    def on_imu(self, line):
        stamp = self.get_clock().now().to_msg()
        for tok in line.split()[1:]:
            m = TOK.match(tok)
            if not m:
                continue
            k, v = m.group(1), [float(x) for x in m.groups()[2:] if x is not None]
            if k == "A":
                self.acc = tuple(v)
            elif k == "G":
                msg = Imu()
                msg.header.stamp, msg.header.frame_id = stamp, "imu_link"
                msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = v
                msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = self.acc
                msg.orientation_covariance[0] = -1.0  # orientation not provided (quaternion order unverified)
                self.pub_imu.publish(msg)
                self.n_imu += 1

    def on_pos(self, p):
        now = time.time()
        if self.pos is not None:
            delta = [b - a for a, b in zip(self.pos, p)]
            # 2026-12-17: a STATUS read during a power glitch gave +0.67 m on a 0.5 m backward move. Steps cannot
            # change faster than max_hz (12 kHz default, 40 kHz cap): drop such samples and re-anchor.
            if max(abs(x) for x in delta) > 40000 * max(now - self.pos_t, 0.05) * 1.5:
                self.get_logger().warn(f"step jump {delta} in {now - self.pos_t:.3f} s: ignored, re-anchoring")
                self.pos, self.pos_t = p, now
                return
            dx, dy, dth = fk(delta)
            c, s = math.cos(self.th + dth / 2), math.sin(self.th + dth / 2)
            self.x += c * dx - s * dy
            self.y += s * dx + c * dy
            self.th += dth
        self.pos, self.pos_t = p, now
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = self.get_clock().now().to_msg(), "odom", "base_link"
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.th / 2), math.cos(self.th / 2)
        self.pub_odom.publish(o)


def main():
    rclpy.init()
    n = Bridge()
    try:
        rclpy.spin(n)
    finally:
        n.write("V 0 0 0")
        n.write("IMU OFF")
        n.write("DISABLE")


if __name__ == "__main__":
    main()
