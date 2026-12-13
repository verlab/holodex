#!/usr/bin/env python3
"""Fake lab for testing the OptiTrack pipeline at the desk: a fake ESP32 (wifi_test 1.2 UDP protocol) driving a
kinematic mecanum robot with known slip, and a fake Motive streaming the robot's rigid body over NatNet.

  python3 hwlab/fake_lab.py                          # robot 127.0.0.1:4210, Motive 127.0.0.1:1510 (NatNet 4.1)
  python3 hwlab/run_trials.py --robot 127.0.0.1 --mocap 127.0.0.1 --plan smoke --out runs/hwlab/fake
  python3 hwlab/analyze.py runs/hwlab/fake          # should recover the slip values printed at start-up

The slip model is deliberately simple (scale per axis + yaw coupling + cross-track) and the rigid body is
offset from base_link, so analyze.py's calibration and per-axis numbers can be checked against known truth.
"""
import argparse
import math
import random
import socket
import struct
import threading
import time

# Firmware 1.2 constants (src/main.cpp)
R, LX, LY, SPR = 0.06, 0.19, 0.195, 6400.0
L = LX + LY
HZ_PER_RAD = SPR / (2 * math.pi)
MAX_HZ, MAX_ACC = 12000.0, 3000.0     # NVS max_acc on the robot is 3000 step/s^2
KX = (-1, -1, +1, +1)
KY = (+1, -1, +1, -1)
KW = (+1, +1, +1, +1)
FWD = (-1, -1, +1, +1)                # electrical sign of "wheel rolls forward" (M0..M3 = FL, RL, FR, RR)
WD_MS = 500


class FakeRobot:
    def __init__(self, a):
        self.a = a
        self.lock = threading.Lock()
        self.enabled = False
        self.target = [0.0] * 4
        self.hz = [0.0] * 4
        self.acc = [MAX_ACC] * 4
        self.pos = [0.0] * 4
        self.last_motion = None
        self.imu_to = None                    # address that asked for the IMU stream
        self.wd_armed = False
        self.wd_trips = 0
        self.stop_reason = "boot"
        self.pending = []                         # (apply_time, hz list): command latency
        self.x, self.y, self.yaw = a.x0, a.y0, a.yaw0
        self.t0 = time.time()

    def now_us(self):
        return int((time.time() - self.t0) * 1e6)

    def apply(self, hz):
        delta = [abs(h - t) for h, t in zip(hz, self.target)]
        md = max(delta)
        if md < 1:
            self.wd_armed = any(abs(t) >= 1 for t in self.target)
            return
        for i in range(4):
            self.acc[i] = max(MAX_ACC * delta[i] / md, MAX_ACC / 20, 100)
            self.target[i] = hz[i] if abs(hz[i]) >= 1 else 0.0
        self.wd_armed = any(self.target)

    def command(self, hz):
        peak = max(abs(h) for h in hz)
        if peak > MAX_HZ:
            hz = [h * MAX_HZ / peak for h in hz]
        with self.lock:
            self.last_motion = time.time()
            self.pending.append((time.time() + self.a.cmd_delay, hz))
        return hz

    def stop(self, immediate, reason):
        with self.lock:
            self.pending.clear()
            self.target = [0.0] * 4
            if immediate:
                self.hz = [0.0] * 4
            else:
                self.acc = [MAX_ACC] * 4
            self.wd_armed = False
            self.stop_reason = reason

    def step(self, dt):
        a = self.a
        with self.lock:
            now = time.time()
            while self.pending and self.pending[0][0] <= now:
                self.apply(self.pending.pop(0)[1])
            if self.wd_armed and self.last_motion and now - self.last_motion > WD_MS / 1000:
                self.target = [0.0] * 4
                self.acc = [MAX_ACC] * 4
                self.wd_armed = False
                self.wd_trips += 1
                self.stop_reason = "watchdog"
            for i in range(4):
                d = self.target[i] - self.hz[i]
                lim = self.acc[i] * dt
                self.hz[i] += max(-lim, min(lim, d))
                self.pos[i] += self.hz[i] * dt
            # wheel rad/s in the rolling-forward sense -> body twist (standard mecanum FK)
            fl, rl, fr, rr = (FWD[i] * self.hz[i] / HZ_PER_RAD for i in range(4))
            vx = R / 4 * (fl + rl + fr + rr)
            vy = R / 4 * (-fl + rl + fr - rr)
            wz = R / (4 * L) * (-fl - rl + fr + rr)
        # slip model (body frame)
        vx_r = a.eta_x * vx + a.cross_y * vy
        vy_r = a.eta_y * vy + a.cross_x * vx
        wz_r = a.eta_w * wz + a.yaw_per_m_y * vy + a.yaw_per_m_x * vx
        if a.noise and (vx or vy or wz):
            vx_r += random.gauss(0, a.noise); vy_r += random.gauss(0, a.noise); wz_r += random.gauss(0, a.noise)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += (c * vx_r - s * vy_r) * dt
        self.y += (s * vx_r + c * vy_r) * dt
        self.yaw += wz_r * dt

    def run(self):
        dt = 0.002
        nxt = time.time()
        while True:
            self.step(dt)
            nxt += dt
            time.sleep(max(0.0, nxt - time.time()))

    def rigid_body(self):
        """Marker rigid body pose (offset from base_link by rb_dx, rb_dy, rb_dyaw), Z-up planar."""
        a = self.a
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return (self.x + c * a.rb_dx - s * a.rb_dy, self.y + s * a.rb_dx + c * a.rb_dy, self.yaw + a.rb_dyaw)


# ---------------------------------------------------------------------------------------------------------
def esp_server(robot, host, port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    robot.sock = sock
    sock.bind((host, port))
    print(f"[esp] fake wifi_test 1.3 on {host}:{port}")
    while True:
        data, addr = sock.recvfrom(1024)
        toks = data.decode(errors="replace").split()
        pre = ""
        if toks and toks[0].startswith("@"):
            pre = toks[0] + " "
            toks = toks[1:]
        if not toks:
            continue
        cmd, t = toks[0].upper(), robot.now_us()
        rep = None
        if cmd == "PING":
            rep = f"PONG {toks[1] if len(toks) > 1 else 0} {t}"
        elif cmd in ("V", "W"):
            try:
                vals = [float(v) for v in toks[1:]]
            except ValueError:
                vals = []
            if len(vals) != (3 if cmd == "V" else 4):
                rep = f"ERR {cmd} usage"
            elif not robot.enabled:
                rep = f"NACK {cmd} {t} disabled"
            else:
                if cmd == "V":
                    k = HZ_PER_RAD / R
                    hz = [k * (KX[i] * vals[0] + KY[i] * vals[1] + KW[i] * L * vals[2]) for i in range(4)]
                else:
                    hz = [w * HZ_PER_RAD for w in vals]
                hz = robot.command(hz)
                rep = f"ACK {cmd} {t} " + " ".join(f"{h:.0f}" for h in hz)
        elif cmd == "STOP":
            robot.stop(True, "cmd"); rep = f"ACK STOP {t}"
        elif cmd == "ENABLE":
            robot.enabled = True; rep = f"ACK ENABLE {t}"
        elif cmd == "DISABLE":
            robot.stop(True, "disable"); robot.enabled = False; rep = f"ACK DISABLE {t}"
        elif cmd == "STATUS":
            with robot.lock:
                age = -1 if robot.last_motion is None else int((time.time() - robot.last_motion) * 1e3)
                rep = (f"STATUS {t} en={int(robot.enabled)} up_ms={t // 1000} age_ms={age} "
                       f"cmd_hz={','.join(f'{h:.0f}' for h in robot.target)} "
                       f"act_hz={','.join(f'{h:.0f}' for h in robot.hz)} "
                       f"pos={','.join(str(int(p)) for p in robot.pos)} net=STA ip=127.0.0.1 rssi=-50 "
                       f"wd_ms={WD_MS} wd_trips={robot.wd_trips} link_stops=0 stop={robot.stop_reason}")
        elif cmd == "CFG":
            rep = (f"CFG {t} fw=fake-wifi-test 1.3 r={R:.4f} lx={LX:.4f} ly={LY:.4f} spr={SPR:.0f} max_vx=0.350 "
                   f"max_vy=0.350 max_w=1.500 max_hz={MAX_HZ:.0f} max_acc={MAX_ACC:.0f} inv=0,0,0 ms=1,1,1,1 nvs=1")
        elif cmd == "IMU":
            on = len(toks) > 1 and toks[1].upper() == "ON"
            if len(toks) > 1:
                robot.imu_to = addr if on else None
            rep = f"IMU {t} ok=1 addr=0x4A stream={int(robot.imu_to is not None)} gyro=0 acc=0 quat=0 dropped=0 resets=0 i2c=0x4A"
        elif cmd == "WIFI":
            rep = f"WIFI {t} mode=STA ip=127.0.0.1 rssi=-50 ssid=fake user=- pass=set ap_fallback=0 host=holodex-esp.local"
        else:
            rep = f"ERR unknown {toks[0]}"
        if random.random() >= robot.a.loss:
            sock.sendto((pre + rep).encode(), addr)


# ---------------------------------------------------------------------------------------------------------
def frame_packet(frame, rb_id, pos, quat, version, valid=True):
    """Build a NAT_FRAMEOFDATA packet like Motive's (marker set + no legacy markers + one rigid body + tail)."""
    major, minor = version
    sized = major > 4 or (major == 4 and minor >= 1)

    def section(count, body):
        return struct.pack("<i", count) + (struct.pack("<i", len(body)) if sized else b"") + body

    markers = [(pos[0] + dx, pos[1] + 0.02, pos[2] + dz) for dx, dz in ((0.05, 0.0), (-0.05, 0.03), (0, -0.06))]
    mset = b"holodex\0" + struct.pack("<i", len(markers)) + b"".join(struct.pack("<3f", *m) for m in markers)
    mset += b"all\0" + struct.pack("<i", 0)
    rb = struct.pack("<i7f", rb_id, *pos, *quat)
    if 0 < major < 3:
        rb += struct.pack("<i", len(markers)) + b"".join(struct.pack("<3f", *m) for m in markers)
        if major >= 2:
            rb += struct.pack(f"<{len(markers)}i", *range(len(markers))) + struct.pack(f"<{len(markers)}f", *[0.014] * 3)
    rb += struct.pack("<f", 0.0004)
    if (major == 2 and minor >= 6) or major > 2:
        rb += struct.pack("<h", 1 if valid else 0)
    body = struct.pack("<i", frame) + section(2, mset) + section(0, b"") + section(1, rb)
    body += section(0, b"") + section(0, b"")          # skeletons, labeled markers (enough for the parser)
    body += struct.pack("<IIdQQQ", 0, 0, frame / 120.0, 0, 0, 0) + struct.pack("<hi", 0, 0)
    return struct.pack("<HH", 7, len(body) & 0xFFFF) + body


def motive_server(robot, host, port, version, rate, rb_id, dropout):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((host, port))
    sock.settimeout(0.0)
    clients = set()
    print(f"[motive] fake NatNet {version[0]}.{version[1]} on {host}:{port}, rigid body {rb_id} at {rate:.0f} Hz "
          f"(Y-up), unicast to connected clients")
    frame, nxt, drop_until = 0, time.time(), 0.0
    while True:
        try:
            while True:
                data, addr = sock.recvfrom(4096)
                if len(data) >= 4 and struct.unpack_from("<H", data)[0] == 0:
                    info = b"Motive".ljust(256, b"\0") + bytes((3, 1, 0, 0)) + bytes((*version, 0, 0))
                    info += struct.pack("<QHB", 10_000_000, 1511, 0) + bytes((239, 255, 42, 99))
                    sock.sendto(struct.pack("<HH", 1, len(info)) + info, addr)
                    if addr not in clients:
                        print(f"[motive] client {addr}")
                    clients.add(addr)
        except (BlockingIOError, socket.timeout):
            pass
        x, y, yaw = robot.rigid_body()
        z = 0.25
        pos = (x, z, -y)                                      # Z-up -> Motive Y-up (X, Y=z, Z=-y)
        quat = (0.0, math.sin(yaw / 2), 0.0, math.cos(yaw / 2))   # yaw about +Y
        now = time.time()
        if dropout and random.random() < dropout:
            drop_until = now + 0.15
        pkt = frame_packet(frame, rb_id, pos, quat, version, valid=now >= drop_until)
        for c in list(clients):
            sock.sendto(pkt, c)
        frame += 1
        nxt += 1.0 / rate
        time.sleep(max(0.0, nxt - time.time()))


def imu_stream(robot):
    """Packets like the firmware's IMUD: gyro and accel at 200 Hz, quaternion at 100 Hz."""
    k, last, buf, nxt = 0, robot.yaw, [], time.time()
    while True:
        us, yaw = int(time.time() * 1e6), robot.yaw
        buf.append(f"G,{us},0.0000,0.0000,{(yaw - last) / 0.005:.4f}")
        buf.append(f"A,{us},0.0000,0.0000,9.8100")
        if k % 2 == 0:
            buf.append(f"Q,{us},0.0000,0.0000,{math.sin(yaw / 2):.4f},{math.cos(yaw / 2):.4f}")
        last, k = yaw, k + 1
        if len(buf) >= 10:
            if robot.imu_to:
                robot.sock.sendto(("IMUD " + " ".join(buf[:10])).encode(), robot.imu_to)
            del buf[:10]
        nxt += 0.005
        time.sleep(max(0.0, nxt - time.time()))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--esp-port", type=int, default=4210)
    ap.add_argument("--motive-port", type=int, default=1510)
    ap.add_argument("--natnet", default="4.1", help="NatNet version to emit (2.9, 3.1, 4.0, 4.1)")
    ap.add_argument("--rate", type=float, default=120.0)
    ap.add_argument("--rb-id", type=int, default=1)
    # truth to recover
    ap.add_argument("--radius", type=float, default=0.06, help="true wheel radius [m]")
    ap.add_argument("--eta-x", type=float, default=0.98)
    ap.add_argument("--eta-y", type=float, default=0.85)
    ap.add_argument("--eta-w", type=float, default=0.93)
    ap.add_argument("--yaw-per-m-y", type=float, default=math.radians(8), help="rad of yaw per m of strafe")
    ap.add_argument("--yaw-per-m-x", type=float, default=0.0)
    ap.add_argument("--cross-x", type=float, default=0.02, help="vy gained per vx (drift sideways when driving)")
    ap.add_argument("--cross-y", type=float, default=0.0)
    ap.add_argument("--noise", type=float, default=0.002)
    ap.add_argument("--cmd-delay", type=float, default=0.030, help="ESP command latency [s]")
    ap.add_argument("--loss", type=float, default=0.0, help="reply loss probability")
    ap.add_argument("--dropout", type=float, default=0.0, help="per-frame probability of a 150 ms tracking loss")
    ap.add_argument("--rb-dx", type=float, default=0.05)
    ap.add_argument("--rb-dy", type=float, default=-0.03)
    ap.add_argument("--rb-dyaw", type=float, default=math.radians(4))
    ap.add_argument("--x0", type=float, default=0.3)
    ap.add_argument("--y0", type=float, default=-0.2)
    ap.add_argument("--yaw0", type=float, default=math.radians(30))
    a = ap.parse_args()
    global R
    R = a.radius
    ver = tuple(int(v) for v in a.natnet.split("."))
    print(f"[truth] eta_x {a.eta_x} eta_y {a.eta_y} eta_w {a.eta_w} yaw/m strafe {math.degrees(a.yaw_per_m_y):.2f} deg "
          f"cross_x {a.cross_x} delay {a.cmd_delay * 1e3:.0f} ms  rb offset ({a.rb_dx}, {a.rb_dy}) m "
          f"{math.degrees(a.rb_dyaw):.1f} deg")
    robot = FakeRobot(a)
    threading.Thread(target=robot.run, daemon=True).start()
    threading.Thread(target=imu_stream, args=(robot,), daemon=True).start()
    threading.Thread(target=esp_server, args=(robot, a.host, a.esp_port), daemon=True).start()
    threading.Thread(target=motive_server, args=(robot, a.host, a.motive_port, ver, a.rate, a.rb_id, a.dropout),
                     daemon=True).start()
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
