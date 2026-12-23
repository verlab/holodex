"""Hardware side of the runtime: the ESP32-P4 (motors + BNO086), and the odometry sources.

Odometry sources all give readings in the START frame (the robot's pose when the run starts: x forward, y left,
yaw 0), body twist, and the host time the reading was TAKEN (not delivered), so the engine compares it with the
references of that instant. That is what the simulator's delayed Odom does (delay = age in control steps).
"""
import json
import math
import os
import random
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "firmware", "wifi_test"))
sys.path.insert(0, os.path.join(HERE, ".."))
import client as fw  # noqa: E402  (Link: serial/UDP text protocol, IMU stream parsing)

HZ_PER_RAD_S = 6400 / (2 * math.pi)            # firmware spr / 2 pi
FW_MAX_ACC = 30000                             # [step Hz/s] = 29.5 rad/s^2: the highest tested on the floor (2026-12-15, old board).
SIM_ACC = 51000                                # = 50 rad/s^2, the simulated firmware ramp (fw >= 2.3.0 takes up to 100k); untested
# Firmware motor i <- (sim wheel index, sign). Sim wheels: FL, FR, RL, RR, + = rolls forward. Firmware: M0=FL, M1=RL,
# M2=FR, M3=RR. holodex-p4 >= 2.2.0 speaks the rolling-forward sense on the wire (W, cmd_hz/act_hz/pos); the
# electrical sign of each motor is the firmware's NVS "sign" mask (SIGN). Measured on the P4 robot 2026-12-16.
MOTOR_MAP = ((0, +1), (2, +1), (1, +1), (3, +1))
MOTION_CMDS = {"ENABLE", "W", "V", "ACC"}


def wheels_to_fw(w):
    """Sim-order wheel speeds [rad/s] -> firmware W arguments (M0..M3)."""
    return [s * w[i] for i, s in MOTOR_MAP]


def fw_to_wheels(m):
    """Firmware per-motor speeds (M0..M3) [rad/s] -> sim order/sign."""
    w = [0.0] * 4
    for (i, s), v in zip(MOTOR_MAP, m):
        w[i] = s * v
    return w


def quat_yaw(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def gravity_body(q, g=9.81):
    """Game rotation vector (sensor -> world, z up) -> gravity in the sensor frame: R^T (0, 0, -g)."""
    x, y, z, w = q
    return [-g * 2 * (x * z - w * y), -g * 2 * (y * z + w * x), -g * (1 - 2 * (x * x + y * y))]


class P4:
    """The robot's ESP32-P4 over USB (holodex_p4 firmware). dry=True refuses every motion command at this level."""

    def __init__(self, port, log_path, dry):
        self.dry = dry
        self.link = fw.Link(port, 0, log_path)
        self.link.on_imu = self._on_imu
        self.lock = threading.Lock()
        self.imu = {}                                   # kind -> (host time, values)
        self.status, self.status_t, self.status_seq = None, 0.0, None
        self.last_reply_t = time.time()
        self.imu_listeners = []                         # fn(host_t, samples), called from the receive thread

    def _guard(self, cmd):
        if self.dry and cmd.split()[0].upper() in MOTION_CMDS:
            raise RuntimeError(f"dry run: refused '{cmd}'")

    def request(self, cmd, timeout=0.5, tries=3):
        self._guard(cmd)
        for _ in range(tries):
            r = self.link.request(cmd, timeout)
            if r is not None:
                self.last_reply_t = time.time()
                return r[1]
        return None

    def send(self, cmd):
        self._guard(cmd)
        return self.link.send(cmd)

    # -- IMU stream (receive thread)
    def _on_imu(self, t, samples):
        with self.lock:
            for kind, _esp_us, v in samples:
                self.imu[kind] = (t, v)
        for fn in self.imu_listeners:
            fn(t, samples)

    def imu_latest(self):
        with self.lock:
            return dict(self.imu)

    # -- STATUS without blocking the loop: ask now, read the answer next cycle
    def poll_status(self):
        if self.status_seq is not None:
            with self.link.cv:
                r = self.link.replies.pop(self.status_seq, None)
            if r is not None:
                self.status, self.status_t, self.last_reply_t = parse_status(r[1]), r[0], r[0]
        self.status_seq = self.link.send("STATUS")
        return self.status

    def close(self):
        self.link.close()


def parse_status(text):
    d = {}
    for tok in text.split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            d[k] = v
    out = dict(raw=text)
    for k in ("act_hz", "cmd_hz", "pos"):
        if k in d:
            out[k] = [float(x) for x in d[k].split(",")]
    out["en"] = d.get("en") == "1"
    out["stop"] = d.get("stop")
    return out


class ImuFrame:
    """BNO086 axes -> robot axes. axes like 'x,y,z' (identity) or '-y,x,z': robot axis i = signed sensor axis."""

    def __init__(self, axes="x,y,z"):
        self.map = []
        for a in axes.split(","):
            a = a.strip()
            self.map.append(("xyz".index(a[-1]), -1.0 if a.startswith("-") else 1.0))

    def __call__(self, v):
        return [s * v[i] for i, s in self.map]


class ImuScale:
    """Multiplies the gyro (robot z) and the yaw by the factors of imu_scale.py; every controller gets the corrected values.
    The yaw is scaled by its increments, so it also holds over many turns. None = as measured."""

    def __init__(self, cal=None):
        self.gz, self.ky = (cal["gyro_z"], cal["yaw"]) if cal else (1.0, 1.0)
        if not (0.95 < self.gz < 1.05 and 0.95 < self.ky < 1.05):
            raise ValueError("IMU scale more than 5% off: wrong file?")
        self.prev = None

    def gyro(self, g):
        """robot axes"""
        return [g[0], g[1], g[2] * self.gz]

    def yaw(self, raw):
        """raw yaw [rad] -> corrected yaw since the first call, in -pi..pi"""
        self.total = 0.0 if self.prev is None else self.total + self.ky * math.remainder(raw - self.prev, 2 * math.pi)
        self.prev = raw
        return math.remainder(self.total, 2 * math.pi)


class HeldImu:
    """The IMU as fw 2.3.4 delivered it, with any firmware: a new packet every 112 ms, held in between (real_replay.py's
    imu "batch"). latest: function giving kind -> (host time, values). Sample times stay true, so the logs show the age."""
    PERIOD = 0.112

    def __init__(self, latest, clock=time.time):
        self.latest, self.clock, self.next_t, self.held = latest, clock, None, None

    def __call__(self):
        now = self.clock()
        if self.next_t is None or now >= self.next_t:
            self.held = self.latest()
            self.next_t = now + self.PERIOD if self.next_t is None or now - self.next_t > self.PERIOD else self.next_t + self.PERIOD
        return self.held


# ---------------------------------------------------------------------------------------------------------------
# Odometry sources: poll(now) -> list of readings dict(t, x, y, yaw, vx, vy, wz, valid), newest last.

class NoOdom:
    """No external odometry (the 'blind' case): the controllers see valid = 0 throughout."""
    name = "none"

    def start(self):
        pass

    def poll(self, now):
        return []

    def age(self, now):
        return 0.0

    def close(self):
        pass


# gicp_v2 white noise at rest and its speed slope (train_student.ODOM_PRESETS): what --mocap-noise gicp_v2 adds
GICP_V2_NOISE = dict(noise=0.08, pose_noise=0.0015, yaw_noise=0.0015, speed_pos_noise=0.008, speed_yaw_noise=0.003)


REF_PATH = os.path.expanduser("~/holodex_runs/rb_ref.json")


class PlanarFit:
    """Pose on the floor from the rigid body's own markers: least-squares rotation + translation in the floor plane against a
    stored pattern. Motive solves 3 more angles and, with 4 markers in a 10 cm arc, its yaw jumped by 13 deg with the robot
    still (2026-12-18). The pattern is kept in rb_ref.json, so the yaw means the same in every run; it is made again (and
    calib_mocap.py must be repeated) when the markers change."""
    TOL = 0.006                                     # [m] marker distances of the same rigid body

    def __init__(self, rb_id, up="y", path=REF_PATH):
        self.rb_id, self.up, self.path, self.ref = rb_id, up, path, None

    def plane(self, m):
        return [(p[0], p[1]) if self.up == "z" else (p[0], -p[2]) for p in m]

    @staticmethod
    def dists(q):
        return [math.hypot(a[0] - b[0], a[1] - b[1]) for i, a in enumerate(q) for b in q[i + 1:]]

    def load(self, samples):
        """samples: marker lists at rest. Uses the stored pattern if it is this rigid body, else stores a new one."""
        n = max((len(m) for m in samples), default=0)
        S = [self.plane(m) for m in samples if len(m) == n]
        if n < 3 or len(S) < 5:
            return False
        med = lambda v: sorted(v)[len(v) // 2]  # noqa: E731
        q = [(med([s[i][0] for s in S]), med([s[i][1] for s in S])) for i in range(n)]
        try:
            with open(self.path) as f:
                r = json.load(f)
        except (OSError, ValueError):
            r = None
        if r and r["rb_id"] == self.rb_id and len(r["pts"]) == n \
                and max(abs(a - b) for a, b in zip(self.dists(r["pts"]), self.dists(q))) < self.TOL:
            self.ref = r
            return True
        cx, cy = sum(p[0] for p in q) / n, sum(p[1] for p in q) / n
        self.ref = dict(rb_id=self.rb_id, made=time.strftime("%Y-%m-%d %H:%M:%S"), pts=[(x - cx, y - cy) for x, y in q])
        with open(self.path, "w") as f:
            json.dump(self.ref, f)
        print(f"[mocap] new marker pattern stored in {self.path}: run calib_mocap.py again")
        return True

    def __call__(self, markers):
        """-> x, y (centroid), yaw, rms [m]; None if it is not the whole pattern"""
        A = self.ref["pts"]
        if len(markers) != len(A):
            return None
        B, n = self.plane(markers), len(A)
        bx, by = sum(p[0] for p in B) / n, sum(p[1] for p in B) / n
        c = sum(a[0] * (b[0] - bx) + a[1] * (b[1] - by) for a, b in zip(A, B))
        s = sum(a[0] * (b[1] - by) - a[1] * (b[0] - bx) for a, b in zip(A, B))
        h = math.atan2(s, c)
        c, s = math.cos(h), math.sin(h)
        rms = math.sqrt(sum((c * a[0] - s * a[1] - b[0] + bx) ** 2 + (s * a[0] + c * a[1] - b[1] + by) ** 2 for a, b in zip(A, B)) / n)
        return bx, by, h, rms


class MocapOdom:
    """OptiTrack rigid body as the odometry. Degraded on request towards what the camera gives: rate (hz),
    extra delivery delay (delay_ms) and the gicp_v2 white noise. Drift, losses and jumps are not added."""
    name = "optitrack"

    def __init__(self, server, rb_id, rb_yaw_deg=0.0, hz=20.0, delay_ms=0.0, noise=None, local="0.0.0.0",
                 multicast="", up="y", version=None, raw_path=None, seed=0, rb_offset=(0.0, 0.0), bias=(0.0, 0.0)):
        sys.path.insert(0, os.path.join(HERE, ".."))
        from natnet import NatNetClient
        self.rb_id, self.off = rb_id, math.radians(rb_yaw_deg)
        self.fit = PlanarFit(rb_id, up)                  # used once start() has the marker pattern
        self.rb_offset = rb_offset                       # pivot seen from the robot's centre, robot axes (calib_mocap.py)
        self.hz, self.delay, self.noise = hz, delay_ms / 1e3, noise
        self.bias, self.bias_t0 = bias, None             # [m/s], start frame: false drift, as Odom's obj_v (never in truth())
        self.rng = random.Random(seed)
        self.mc = NatNetClient(server, local, multicast or None, up=up, version=version, raw_path=raw_path)
        self.info = self.mc.connect()
        self.origin, self.prev, self.queue, self.next_t, self.last_t = None, None, [], 0.0, None

    def raw(self):
        s = self.mc.latest(self.rb_id)
        if s is None:
            return None
        x, y, yaw, valid = s["x"], s["y"], s["yaw"], bool(s["valid"])
        if self.fit.ref:
            p = self.fit(s["markers"])
            if p is None or p[3] > 0.01:
                valid = False
            else:
                x, y, yaw = p[:3]
        yaw, (ox, oy) = yaw - self.off, self.rb_offset
        c, si = math.cos(yaw), math.sin(yaw)
        return dict(t=s["t"], x=x - c * ox + si * oy, y=y - si * ox - c * oy, yaw=yaw, valid=valid, frame=s["frame"])

    def start(self, window=0.3):
        """Start frame = mean pose over `window` s at rest."""
        M, last, t_end = [], None, time.time() + 0.5        # the marker pattern first (NatNet 2.x sends it)
        while time.time() < t_end:
            s = self.mc.latest(self.rb_id)
            if s and s["valid"] and s["frame"] != last:
                M.append(s.get("markers") or [])
                last = s["frame"]
            time.sleep(0.005)
        self.fit.load(M)
        xs, ys, cs, ss, n, t_end = 0.0, 0.0, 0.0, 0.0, 0, time.time() + window
        while time.time() < t_end:
            s = self.raw()
            if s and s["valid"] and time.time() - s["t"] < 0.1:
                xs, ys, cs, ss, n = xs + s["x"], ys + s["y"], cs + math.cos(s["yaw"]), ss + math.sin(s["yaw"]), n + 1
            time.sleep(0.005)
        if n == 0:
            raise RuntimeError(f"OptiTrack: no valid frames of rigid body {self.rb_id} (ids seen {self.mc.ids()})")
        self.origin = (xs / n, ys / n, math.atan2(ss, cs))
        self.prev, self.queue, self.next_t = None, [], time.time()

    def _local(self, s):
        x0, y0, h0 = self.origin
        c, si = math.cos(h0), math.sin(h0)
        dx, dy = s["x"] - x0, s["y"] - y0
        return c * dx + si * dy, -si * dx + c * dy, math.remainder(s["yaw"] - h0, 2 * math.pi)

    def add_bias(self, r):
        """A false constant drift of the pose since the first poll, and of the measured twist."""
        T, (bx, by), c, s = max(0.0, r["t"] - self.bias_t0), self.bias, math.cos(r["yaw"]), math.sin(r["yaw"])
        r.update(x=r["x"] + bx * T, y=r["y"] + by * T, vx=r["vx"] + c * bx + s * by, vy=r["vy"] - s * bx + c * by)

    def poll(self, now):
        self.bias_t0 = now if self.bias_t0 is None else self.bias_t0
        s = self.raw()
        if s is not None and now >= self.next_t and s["t"] != (self.prev or {}).get("t"):
            self.next_t = max(self.next_t + 1.0 / self.hz, now - 0.5 / self.hz)
            if s["valid"]:
                x, y, yaw = self._local(s)
                vx = vy = wz = 0.0
                if self.prev is not None and s["t"] - self.prev["t"] > 1e-3:
                    dt = s["t"] - self.prev["t"]
                    gx, gy = (x - self.prev["x"]) / dt, (y - self.prev["y"]) / dt
                    ym = self.prev["yaw"] + 0.5 * math.remainder(yaw - self.prev["yaw"], 2 * math.pi)
                    vx, vy = math.cos(ym) * gx + math.sin(ym) * gy, -math.sin(ym) * gx + math.cos(ym) * gy
                    wz = math.remainder(yaw - self.prev["yaw"], 2 * math.pi) / dt
                r = dict(t=s["t"], x=x, y=y, yaw=yaw, vx=vx, vy=vy, wz=wz, valid=True)
                self.prev = dict(t=s["t"], x=x, y=y, yaw=yaw)
                if any(self.bias):
                    self.add_bias(r)
                if self.noise:
                    n, v = self.noise, math.hypot(vx, vy)
                    g = self.rng.gauss
                    r.update(vx=r["vx"] + g(0, n["noise"]), vy=r["vy"] + g(0, n["noise"]), wz=r["wz"] + g(0, n["noise"]),
                             x=r["x"] + g(0, n["pose_noise"] + n["speed_pos_noise"] * v),
                             y=r["y"] + g(0, n["pose_noise"] + n["speed_pos_noise"] * v),
                             yaw=yaw + g(0, n["yaw_noise"] + n["speed_yaw_noise"] * v))
            else:
                r = dict(t=s["t"], x=0.0, y=0.0, yaw=0.0, vx=0.0, vy=0.0, wz=0.0, valid=False)
                self.prev = None
            self.queue.append(r)
        out = [r for r in self.queue if now - r["t"] >= self.delay]
        self.queue = [r for r in self.queue if now - r["t"] < self.delay]
        if out:
            self.last_t = out[-1]["t"]
        return out

    def truth(self):
        """Undegraded pose in the start frame (logging and safety)."""
        s = self.raw()
        if s is None or self.origin is None:
            return None
        x, y, yaw = self._local(s)
        return dict(t=s["t"], x=x, y=y, yaw=yaw, valid=s["valid"])

    def age(self, now):
        s = self.mc.latest(self.rb_id)
        return float("inf") if s is None else now - s["t"]

    def close(self):
        self.mc.close()


class GicpOdom:
    """small_gicp scan matching on the Astra depth (pointcloud_odometry, ROS 2 on the Orange Pi), as the controllers'
    odometry. The runtime owns the P4 serial, so this source also plays the p4_bridge's role for the GICP node:
    it publishes /imu/data (every BNO086 gyro sample, frame imu_link) and /odom/wheel (wheel odometry integrated at
    50 Hz, the initial guess). It reads /icp/odom (nav_msgs/Odometry, odom -> base_link, the camera extrinsic already
    applied through TF): pose, body twist (computeBodyTwist) and the DEPTH FRAME stamp (host clock), which gives the
    delay. valid = 0 when the node marks the measurement invalid (pose covariance = lost_variance, 1e3: frame
    rejected or TRACKING_LOST). The start frame is the mean pose over `window` s at rest, as MocapOdom.
    Needs rclpy (source /opt/ros/humble/setup.bash before running) and the camera + GICP node up (gicp_up.sh)."""
    name = "gicp"
    LOST_COV = 1e2                                  # pose covariance[0] above this = invalid (node uses 1e3)
    R_EFF, L = 0.0625, 0.385                        # effective wheel radius (OptiTrack 2026-12-18 ~0.0626; sim 0.0625)

    def __init__(self, odom_topic="/icp/odom", imu_topic="/imu/data", wheel_topic="/odom/wheel", imu_frame=None):
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.executors import SingleThreadedExecutor
        from sensor_msgs.msg import Imu
        self._Imu, self._Odometry, self.rclpy = Imu, Odometry, rclpy
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node("holodex_runtime")
        self.pub_imu = self.node.create_publisher(Imu, imu_topic, 50)
        self.pub_wheel = self.node.create_publisher(Odometry, wheel_topic, 20)
        self.node.create_subscription(Odometry, odom_topic, self._on_odom, 20)
        self.imu_frame = imu_frame or (lambda v: list(v))
        self.lock = threading.Lock()
        self.msgs, self.last_rx, self.last_acc = [], None, (0.0, 0.0, 9.81)
        self.wx = self.wy = self.wth = 0.0
        self.wt = None
        self.origin, self.last_t, self.n_valid, self.n_invalid = None, None, 0, 0
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()

    # -- inputs the GICP node needs (called from the P4 receive thread and from the control loop)
    def on_imu(self, t, samples):
        for kind, _esp_us, v in samples:
            if kind == "A":
                self.last_acc = tuple(self.imu_frame(v))
            elif kind == "G":
                g = self.imu_frame(v)
                m = self._Imu()
                m.header.stamp = self._stamp(t)
                m.header.frame_id = "imu_link"
                m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = g
                m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = self.last_acc
                m.orientation_covariance[0] = -1.0
                self.pub_imu.publish(m)

    def feed_wheels(self, t, wheel_vel):
        """wheel_vel: sim order FL, FR, RL, RR [rad/s], + = rolls forward."""
        fl, fr, rl, rr = (self.R_EFF * w for w in wheel_vel)
        vx, vy, wz = (fl + fr + rl + rr) / 4, (-fl + fr + rl - rr) / 4, (-fl + fr - rl + rr) / (4 * self.L)
        if self.wt is not None:
            dt = min(max(t - self.wt, 0.0), 0.1)
            th = self.wth + 0.5 * wz * dt
            self.wx += (math.cos(th) * vx - math.sin(th) * vy) * dt
            self.wy += (math.sin(th) * vx + math.cos(th) * vy) * dt
            self.wth += wz * dt
        self.wt = t
        o = self._Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = self._stamp(t), "odom", "base_link"
        o.pose.pose.position.x, o.pose.pose.position.y = self.wx, self.wy
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.wth / 2), math.cos(self.wth / 2)
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = vx, vy, wz
        self.pub_wheel.publish(o)

    def _stamp(self, t):
        from builtin_interfaces.msg import Time
        sec = int(t)
        return Time(sec=sec, nanosec=int((t - sec) * 1e9))

    # -- GICP output
    def _on_odom(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        q = m.pose.pose.orientation
        r = dict(t=t, x=m.pose.pose.position.x, y=m.pose.pose.position.y, yaw=quat_yaw((q.x, q.y, q.z, q.w)),
                 vx=m.twist.twist.linear.x, vy=m.twist.twist.linear.y, wz=m.twist.twist.angular.z,
                 valid=m.pose.covariance[0] < self.LOST_COV)
        with self.lock:
            self.msgs.append(r)
            self.last_rx = time.time()

    def start(self, window=0.5, timeout=5.0):
        """Start frame = mean of the valid poses over `window` s at rest (needs the node publishing)."""
        t_end = time.time() + timeout
        while time.time() < t_end and (self.last_rx is None or time.time() - self.last_rx > 0.3):
            time.sleep(0.02)
        if self.last_rx is None:
            raise RuntimeError("GICP: nothing on /icp/odom (camera + pointcloud_odometry up? gicp_up.sh)")
        with self.lock:
            self.msgs = []
        time.sleep(window)
        with self.lock:
            ok, self.msgs = [r for r in self.msgs if r["valid"]], []
        if not ok:
            raise RuntimeError("GICP: no valid pose at rest (TRACKING_LOST?)")
        n = len(ok)
        self.origin = (sum(r["x"] for r in ok) / n, sum(r["y"] for r in ok) / n,
                       math.atan2(sum(math.sin(r["yaw"]) for r in ok), sum(math.cos(r["yaw"]) for r in ok)))

    def _local(self, r):
        x0, y0, h0 = self.origin
        c, si = math.cos(h0), math.sin(h0)
        dx, dy = r["x"] - x0, r["y"] - y0
        return c * dx + si * dy, -si * dx + c * dy, math.remainder(r["yaw"] - h0, 2 * math.pi)

    def poll(self, now):
        with self.lock:
            msgs, self.msgs = self.msgs, []
        out = []
        for r in msgs:
            if r["valid"]:
                x, y, yaw = self._local(r)
                out.append(dict(r, x=x, y=y, yaw=yaw))
                self.n_valid += 1
            else:
                out.append(dict(t=r["t"], x=0.0, y=0.0, yaw=0.0, vx=0.0, vy=0.0, wz=0.0, valid=False))
                self.n_invalid += 1
        if out:
            self.last_t = out[-1]["t"]
        return out

    def age(self, now):
        return float("inf") if self.last_rx is None else now - self.last_rx

    def close(self):
        try:
            self.ex.shutdown()
            self.node.destroy_node()
            self.rclpy.shutdown()
        except Exception:
            pass
