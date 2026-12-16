#!/usr/bin/env python3
"""UDP client for the HoloDex wifi_test firmware (stdlib only).

  python3 client.py ping -n 50
  python3 client.py status
  python3 client.py enable
  python3 client.py vel 0.1 0 0 --seconds 2
  python3 client.py wheels 1 1 1 1 --seconds 2      # rad/s per motor index, raw electrical sense
  python3 client.py square --side 0.4 --speed 0.15
  python3 client.py disable
  python3 client.py wifi set "Lab SSID" "password" [--user login]   # firmware >= 1.2, then: reboot
  python3 client.py imu                             # firmware >= 1.3: is the BNO086 answering?
  python3 client.py imu --seconds 10                # and print its rates and noise
  python3 client.py --radius 0.05 vel 0 0.1 0 --seconds 5   # wheels that are not 12 cm in diameter
  python3 client.py wifi show | wifi clear | reboot

Every command and every reply is logged to a CSV (default wifi_test_<time>.csv):
host_time_s, event (tx/rx/timeout), seq, rtt_ms, esp_us, message.
Ctrl-C during a motion command sends STOP (immediate) before exiting.
"""
import argparse
import csv
import socket
import statistics
import sys
import threading
import time

DEFAULT_HOST = "192.168.4.1"
DEFAULT_PORT = 4210


def parse_imu(tokens):
    """"G,t,x,y,z" gyro [rad/s], "A,..." accel [m/s^2], "Q,t,x,y,z,w" game rotation vector -> (kind, esp_us, values)."""
    out = []
    for k in tokens:
        f = k.split(",")
        out.append((f[0], int(f[1]), [float(v) for v in f[2:]]))
    return out


class Link:
    """UDP to the wifi_test firmware, or USB serial to holodex_p4 when host is a device path (/dev/ttyACM0)."""

    def __init__(self, host, port, csv_path):
        self.addr = (host, port)
        self.ser = None
        self.wlock = threading.Lock()  # main thread and keepalive write to the same port
        if host.startswith("/dev/"):
            import serial  # pyserial; opening the P4's USB-Serial-JTAG port does not reset it
            self.ser = serial.Serial(host, 115200, timeout=0.2)
            self.ser.reset_input_buffer()
        else:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.settimeout(0.2)
        self.seq = 0
        self.sent = {}       # seq -> host send time
        self.replies = {}    # seq -> (host time, text)
        self.cv = threading.Condition()
        self.nacks = 0
        self.f = open(csv_path, "w", newline="")
        self.w = csv.writer(self.f)
        self.w.writerow(["host_time_s", "event", "seq", "rtt_ms", "esp_us", "message"])
        self.csv_lock = threading.Lock()
        self.on_imu = None   # callback(host time, [(kind, esp_us, values)]) for the IMU stream
        self.alive = True
        self.rx = threading.Thread(target=self._rx_loop, daemon=True)
        self.rx.start()
        if self.ser is not None:  # holodex_p4's LED turns red after 2 s without a command
            threading.Thread(target=self._keepalive, daemon=True).start()
        print(f"[log] {csv_path}")

    def _log(self, *row):
        with self.csv_lock:
            self.w.writerow(row)
            self.f.flush()  # an interrupted run keeps its log

    @staticmethod
    def _esp_us(tokens):
        # ACK/NACK <cmd> <t> ...,  PONG <id> <t>,  STATUS/CFG <t> ...
        if not tokens:
            return ""
        idx = {"ACK": 2, "NACK": 2, "PONG": 2, "STATUS": 1, "CFG": 1}.get(tokens[0])
        if idx is not None and len(tokens) > idx and tokens[idx].lstrip("-").isdigit():
            return tokens[idx]
        return ""

    def _recv(self):
        """One datagram or line as text, "" on timeout, None when the link is closed."""
        try:
            if self.ser is not None:
                return self.ser.readline().decode(errors="replace")
            data, _ = self.sock.recvfrom(2048)
            return data.decode(errors="replace")
        except socket.timeout:
            return ""
        except OSError:
            return None

    def _keepalive(self):
        while self.alive:
            time.sleep(1.0)
            try:
                with self.wlock:
                    self.ser.write(b"PING ka\n")  # no sequence number: its PONG is dropped below, not logged
            except Exception:
                break

    def _rx_loop(self):
        while self.alive:
            text = self._recv()
            if text is None:
                break
            text = text.strip()
            if not text:
                continue
            t = time.time()
            if text.startswith("["):                 # holodex_p4 log line
                self._log(f"{t:.6f}", "log", "", "", "", text)
                continue
            tokens = text.split()
            if tokens[:2] == ["PONG", "ka"]:
                continue
            if tokens and tokens[0] == "IMUD":       # 50 packets/s: to the callback, not to this log
                if self.on_imu:
                    self.on_imu(t, parse_imu(tokens[1:]))
                continue
            seq = ""
            if tokens and tokens[0].startswith("@"):
                seq = tokens[0][1:]
                tokens = tokens[1:]
            body = " ".join(tokens)
            rtt = ""
            if seq.isdigit() and int(seq) in self.sent:
                rtt = f"{(t - self.sent[int(seq)]) * 1e3:.2f}"
            self._log(f"{t:.6f}", "rx", seq, rtt, self._esp_us(tokens), body)
            if tokens and tokens[0] == "NACK":
                self.nacks += 1
                print(f"[esp] {body}")
            with self.cv:
                if seq.isdigit():
                    self.replies[int(seq)] = (t, body)
                self.cv.notify_all()

    def send(self, cmd):
        self.seq += 1
        s = self.seq
        t = time.time()
        self.sent[s] = t
        if self.ser is not None:
            with self.wlock:
                self.ser.write(f"@{s} {cmd}\n".encode())
        else:
            self.sock.sendto(f"@{s} {cmd}".encode(), self.addr)
        self._log(f"{t:.6f}", "tx", s, "", "", cmd)
        return s

    def request(self, cmd, timeout=0.5):
        """Send and wait for the reply. Returns (rtt_s, text) or None on timeout."""
        s = self.send(cmd)
        deadline = time.time() + timeout
        with self.cv:
            while s not in self.replies:
                left = deadline - time.time()
                if left <= 0:
                    self._log(f"{time.time():.6f}", "timeout", s, "", "", cmd)
                    return None
                self.cv.wait(left)
            t, text = self.replies[s]
        return t - self.sent[s], text

    def close(self):
        time.sleep(0.2)  # let late acks get logged
        self.alive = False
        self.rx.join(timeout=1)
        if self.ser is not None:
            self.ser.close()
        else:
            self.sock.close()
        self.f.close()


# Inverse kinematics done here and sent as raw W (electrical rad/s per motor), because the firmware's V
# signs (legacy tables + NVS motor_sign/invert) are wrong for the current wiring and the ESP32 cannot be
# reflashed on the robot. Measured 2026-12-04 (one motor at a time, W +1): M0=FL, M1=RL, M2=FR, M3=RR;
# electrical "+" turns the left wheels backward and the right wheels forward.
# Standard mecanum (x forward, y left, wz CCW), wheel speed in the rolling-forward sense:
#   FL = vx - vy - L wz, RL = vx + vy - L wz, FR = vx + vy + L wz, RR = vx - vy + L wz, L = lx + ly.
# If +vy strafes RIGHT on the floor, the rollers are the other handedness: run with --flip-vy.
R_WHEEL, LX, LY = 0.06, 0.19, 0.195
MAX_V, MAX_W, MAX_WHEEL = 0.35, 1.5, 11.0          # m/s, rad/s, wheel rad/s (12000 step/s = 11.8)
FWD = (+1, +1, +1, +1)                              # sign of "wheel forward" per motor M0..M3 on the wire:
# holodex-p4 >= 2.2.0 applies the electrical sign itself (NVS SIGN); the old ESP32 wifi_test robot was (-1, -1, +1, +1)
CORNER = ((1, -1, -1), (1, +1, -1), (1, +1, +1), (1, -1, +1))   # (cx, cy, cw) for M0..M3 = FL, RL, FR, RR
FLIP_VY = False


def twist_wheels(vx, vy, wz):
    """Electrical wheel rad/s for a body twist (clamped)."""
    return [float(x) for x in twist_cmd(vx, vy, wz).split()[1:]]


# The firmware scales each wheel's acceleration by |new - old target| / max over wheels. Re-sending the
# same target (to feed the watchdog) gives delta 0 -> acceleration floors at 100 step/s^2 (~30x slower),
# so the wheels never reach speed and keep coasting after "stop" (measured 2026-12-04: 66% of the steps).
# Workaround without reflashing: the client does the ramp itself (WHEEL_ACC, below the firmware's
# 3000 step/s^2 = 2.95 rad/s^2) and dithers the cruise speed by +-0.2% so the delta is never zero.
WHEEL_ACC = 2.5      # rad/s^2, client-side ramp
DITHER = 0.002


def profile_stream(link, w, seconds, rate):
    """Trapezoid in wheel space whose integral equals w * seconds; ends at exactly zero."""
    peak = max(abs(x) for x in w) or 1.0
    tr = peak / WHEEL_ACC
    hold = max(0.0, seconds - tr)
    total = tr + hold + tr
    period = 1.0 / rate
    t0 = time.time(); nxt = t0; k = 0
    while True:
        t = time.time() - t0
        if t >= total:
            break
        sc = min(1.0, t / tr, (total - t) / tr) if tr > 0 else 1.0
        if sc >= 1.0:
            sc = 1.0 + (DITHER if k % 2 else 0.0)
        link.send("W " + " ".join(f"{x * sc:.4f}" for x in w))
        if link.nacks:
            raise RuntimeError("firmware refused motion (motors disabled? send 'enable' first)")
        k += 1; nxt += period
        time.sleep(max(0.0, nxt - time.time()))
    link.send("W 0 0 0 0")
    time.sleep(0.3)


def twist_cmd(vx, vy, wz):
    vx = max(-MAX_V, min(MAX_V, vx)); vy = max(-MAX_V, min(MAX_V, vy)); wz = max(-MAX_W, min(MAX_W, wz))
    if FLIP_VY:
        vy = -vy
    L = LX + LY
    w = [FWD[i] * (c[0] * vx + c[1] * vy + c[2] * L * wz) / R_WHEEL for i, c in enumerate(CORNER)]
    m = max(abs(x) for x in w)
    if m > MAX_WHEEL:
        w = [x * MAX_WHEEL / m for x in w]
    return "W " + " ".join(f"{x:.4f}" for x in w)


def stream(link, cmd, seconds, rate):
    """Resend a motion command at `rate` Hz for `seconds` (keeps the watchdog fed)."""
    period = 1.0 / rate
    t_end = time.time() + seconds
    nxt = time.time()
    while time.time() < t_end:
        link.send(cmd)
        if link.nacks:
            raise RuntimeError("firmware refused motion (motors disabled? send 'enable' first)")
        nxt += period
        time.sleep(max(0.0, nxt - time.time()))


def ramp_stop(link, rate, hold=0.5):
    """Command zero velocity (ramped stop) and keep sending it for `hold` seconds."""
    stream(link, "V 0 0 0", hold, rate)


def emergency(link):
    for _ in range(3):
        link.send("STOP")
        time.sleep(0.02)
    print("STOP sent")


def cmd_ping(link, a):
    rtts, lost = [], 0
    for i in range(a.n):
        r = link.request(f"PING {i}", timeout=a.timeout)
        if r is None:
            lost += 1
        else:
            rtts.append(r[0] * 1e3)
        time.sleep(a.interval)
    if rtts:
        rtts.sort()
        p95 = rtts[min(len(rtts) - 1, int(0.95 * len(rtts)))]
        print(f"ping {len(rtts)}/{a.n} ok, lost {lost}  rtt ms: min {rtts[0]:.2f}  "
              f"median {statistics.median(rtts):.2f}  mean {statistics.mean(rtts):.2f}  "
              f"p95 {p95:.2f}  max {rtts[-1]:.2f}")
    else:
        print(f"ping: no replies ({lost} lost)")
        return 1
    return 0


def cmd_simple(name):
    def run(link, a):
        r = link.request(name, timeout=a.timeout)
        if r is None:
            print(f"{name}: no reply")
            return 1
        print(f"{r[1]}   (rtt {r[0] * 1e3:.1f} ms)")
        return 0
    return run


def cmd_vel(link, a):
    profile_stream(link, twist_wheels(a.vx, a.vy, a.wz), a.seconds, a.rate)
    return 0


def cmd_wheels(link, a):
    stream(link, f"W {a.w0} {a.w1} {a.w2} {a.w3}", a.seconds, a.rate)
    ramp_stop(link, a.rate)
    return 0


def cmd_square(link, a):
    t_leg = a.side / a.speed
    s = a.speed
    for i, (vx, vy) in enumerate([(s, 0), (0, s), (-s, 0), (0, -s)]):
        print(f"leg {i}: vx={vx} vy={vy} for {t_leg:.2f} s")
        profile_stream(link, twist_wheels(vx, vy, 0.0), t_leg, a.rate)
        time.sleep(a.pause)
    return 0


def _pct(x):
    """%-encode what would break the firmware's whitespace tokenizer (and '%' itself)."""
    return "".join(f"%{ord(c):02X}" if c in " \t\r\n%" else c for c in x)


def cmd_wifi(link, a):
    if a.action == "set":
        if a.ssid is None or a.password is None:
            print("usage: wifi set <ssid> <password|-> [--user login]")
            return 1
        cmd = f"WIFI SET {_pct(a.ssid)} {_pct(a.password)}" + (f" {_pct(a.user)}" if a.user else "")
    else:
        cmd = f"WIFI {a.action.upper()}"
    r = link.request(cmd, timeout=a.timeout)
    if r is None:
        print("wifi: no reply")
        return 1
    print(r[1])
    if a.action != "show" and r[1].startswith("ACK"):
        print("-> takes effect after: client.py reboot")
    return 0 if not r[1].startswith(("NACK", "ERR")) else 1


def cmd_imu(link, a):
    r = link.request("IMU", timeout=a.timeout)
    if r is None or r[1].startswith("ERR"):
        print("imu: no reply" if r is None else f"{r[1]}  (firmware older than 1.3?)")
        return 1
    print(r[1])
    if "ok=1" not in r[1]:
        print("BNO086 not answering. i2c= lists what is on the bus (SDA 21 or 16, SCL 5, mux 0x70); expected 0x4A or 0x4B. "
              "Check 3.3 V, GND, swapped SDA/SCL, and PS0 = PS1 = low (I2C mode).")
        return 1
    if not a.seconds:
        return 0
    data = {"G": [], "A": [], "Q": []}
    link.on_imu = lambda t, smp: [data[k].append((us, v)) for k, us, v in smp if k in data]
    link.request("IMU ON", timeout=a.timeout)
    time.sleep(a.seconds)
    link.request("IMU OFF", timeout=a.timeout)
    for k, name in (("G", "gyro rad/s"), ("A", "accel m/s2"), ("Q", "quaternion")):
        d = data[k]
        if len(d) < 2:
            print(f"{name}: no data")
            continue
        hz = (len(d) - 1) / max(1e-6, (d[-1][0] - d[0][0]) * 1e-6)
        cols = list(zip(*(v for _, v in d)))
        print(f"{name}: {len(d)} samples, {hz:.0f} Hz | mean " + " ".join(f"{statistics.mean(c):+.4f}" for c in cols)
              + " | std " + " ".join(f"{statistics.pstdev(c):.4f}" for c in cols))
    print(link.request("IMU", timeout=a.timeout)[1])
    return 0


def main():
    global FLIP_VY, R_WHEEL
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--host", default=DEFAULT_HOST, help="robot IP, or the P4's serial port (/dev/ttyACM0)")
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument("--csv", default=None, help="CSV log path (default wifi_test_<time>.csv)")
    p.add_argument("--timeout", type=float, default=0.5, help="reply timeout [s]")
    p.add_argument("--rate", type=float, default=25.0, help="motion resend rate [Hz] (20-50)")
    p.add_argument("--flip-vy", action="store_true", help="mirror strafe (if +vy moves right on the floor)")
    p.add_argument("--radius", type=float, default=R_WHEEL, help="wheel radius [m], i.e. measured diameter / 2")
    sub = p.add_subparsers(dest="cmd", required=True)

    sp = sub.add_parser("ping")
    sp.add_argument("-n", type=int, default=20)
    sp.add_argument("--interval", type=float, default=0.05)
    sp.set_defaults(fn=cmd_ping)
    sp = sub.add_parser("wifi", help="lab network credentials (firmware >= 1.2)")
    sp.add_argument("action", choices=("show", "set", "clear"))
    sp.add_argument("ssid", nargs="?")
    sp.add_argument("password", nargs="?", help='"-" for an open network')
    sp.add_argument("--user", default=None, help="WPA2-Enterprise login (PEAP)")
    sp.set_defaults(fn=cmd_wifi)
    sp = sub.add_parser("imu", help="BNO086 state; with --seconds also its rates, mean and noise (firmware >= 1.3)")
    sp.add_argument("--seconds", type=float, default=0.0)
    sp.set_defaults(fn=cmd_imu)
    for name in ("status", "cfg", "enable", "disable", "stop", "reboot"):
        sub.add_parser(name).set_defaults(fn=cmd_simple(name.upper()))

    sp = sub.add_parser("vel", help="body velocity vx [m/s] vy [m/s] wz [rad/s]")
    for k in ("vx", "vy", "wz"):
        sp.add_argument(k, type=float)
    sp.add_argument("--seconds", type=float, required=True)
    sp.set_defaults(fn=cmd_vel)

    sp = sub.add_parser("wheels", help="motor speeds [rad/s] by motor index M0..M3")
    for k in ("w0", "w1", "w2", "w3"):
        sp.add_argument(k, type=float)
    sp.add_argument("--seconds", type=float, required=True)
    sp.set_defaults(fn=cmd_wheels)

    sp = sub.add_parser("square", help="open-loop square: +x, +y, -x, -y")
    sp.add_argument("--side", type=float, default=0.4)
    sp.add_argument("--speed", type=float, default=0.15)
    sp.add_argument("--pause", type=float, default=1.0, help="zero-velocity pause between legs [s]")
    sp.set_defaults(fn=cmd_square)

    a = p.parse_args()
    FLIP_VY, R_WHEEL = a.flip_vy, a.radius
    if not 20.0 <= a.rate <= 50.0:
        p.error("--rate must be within 20-50 Hz")
    csv_path = a.csv or time.strftime("wifi_test_%Y%m%d_%H%M%S.csv")
    link = Link(a.host, a.port, csv_path)
    motion = a.cmd in ("vel", "wheels", "square")
    rc = 1
    try:
        rc = a.fn(link, a)
    except KeyboardInterrupt:
        print("\ninterrupted")
        if motion:
            emergency(link)
    except RuntimeError as e:
        print(f"error: {e}")
        if motion:
            emergency(link)
    finally:
        link.close()
    return rc


if __name__ == "__main__":
    sys.exit(main())
