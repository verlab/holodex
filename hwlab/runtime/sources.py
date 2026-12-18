"""Hardware side of the runtime: the ESP32-P4 (motors + BNO086), and the odometry sources.

Odometry sources all give readings in the START frame (the robot's pose when the run starts: x forward, y left,
yaw 0), body twist, and the host time the reading was TAKEN (not delivered), so the engine compares it with the
references of that instant. That is what the simulator's delayed Odom does (delay = age in control steps).
"""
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


class MocapOdom:
    """OptiTrack rigid body as the odometry. Degraded on request towards what the camera gives: rate (hz),
    extra delivery delay (delay_ms) and the gicp_v2 white noise. Drift, losses and jumps are not added."""
    name = "optitrack"

    def __init__(self, server, rb_id, rb_yaw_deg=0.0, hz=20.0, delay_ms=0.0, noise=None, local="0.0.0.0",
                 multicast="", up="y", version=None, raw_path=None, seed=0):
        sys.path.insert(0, os.path.join(HERE, ".."))
        from natnet import NatNetClient
        self.rb_id, self.off = rb_id, math.radians(rb_yaw_deg)
        self.hz, self.delay, self.noise = hz, delay_ms / 1e3, noise
        self.rng = random.Random(seed)
        self.mc = NatNetClient(server, local, multicast or None, up=up, version=version, raw_path=raw_path)
        self.info = self.mc.connect()
        self.origin, self.prev, self.queue, self.next_t, self.last_t = None, None, [], 0.0, None

    def raw(self):
        s = self.mc.latest(self.rb_id)
        if s is None:
            return None
        return dict(t=s["t"], x=s["x"], y=s["y"], yaw=s["yaw"] - self.off, valid=bool(s["valid"]), frame=s["frame"])

    def start(self, window=0.3):
        """Start frame = mean pose over `window` s at rest."""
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

    def poll(self, now):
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
                if self.noise:
                    n, v = self.noise, math.hypot(vx, vy)
                    g = self.rng.gauss
                    r.update(vx=vx + g(0, n["noise"]), vy=vy + g(0, n["noise"]), wz=wz + g(0, n["noise"]),
                             x=x + g(0, n["pose_noise"] + n["speed_pos_noise"] * v),
                             y=y + g(0, n["pose_noise"] + n["speed_pos_noise"] * v),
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
    """small_gicp scan matching on the Astra depth (~/pointcloud_odometry on the Orange Pi). NOT WIRED YET: the camera
    arrives 2026-12-16. What it must provide (see README): pose (x, y, yaw) in the start frame + body twist + the
    capture timestamp of the depth frame on the host clock, ~20 Hz, valid = 0 when tracking is lost."""
    name = "gicp"

    def __init__(self, *a, **k):
        raise NotImplementedError("GICP source not wired yet (camera arrives 2026-12-16): use --odom optitrack or none")
