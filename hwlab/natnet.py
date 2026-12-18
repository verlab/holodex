#!/usr/bin/env python3
"""Minimal OptiTrack NatNet client (stdlib only): rigid-body poses from Motive's frame stream.

Supports NatNet 2.6 to 4.x frame packets (Motive 1.x to 3.x) and both streaming modes:
  * multicast (Motive default, 239.255.42.99:1511): frames on the data socket,
  * unicast: frames sent either to the client's data port (1511) or to its command socket.
Every frame received on either socket goes through the same parser. The client sends NAT_CONNECT to the
server command port (1510) to learn the NatNet version (needed to parse) and, in unicast, keep-alives.

Poses are converted to a Z-up planar frame: x, y [m] on the floor and yaw [rad] about the vertical. Motive
streams Y-up by default (Streaming pane -> Up Axis); pass up="z" if it was switched to Z-up.

Debug on site:
  python3 hwlab/natnet.py --server 192.168.0.10            # print rigid bodies at ~5 Hz
  python3 hwlab/natnet.py --server 192.168.0.10 --raw dump.bin   # also save raw packets (re-parse later)
"""
import argparse
import math
import socket
import struct
import threading
import time

NAT_CONNECT, NAT_SERVERINFO, NAT_REQUEST_MODELDEF, NAT_MODELDEF, NAT_FRAMEOFDATA = 0, 1, 4, 5, 7
NAT_KEEPALIVE = 10
MULTICAST_DEFAULT = "239.255.42.99"
CMD_PORT, DATA_PORT = 1510, 1511


# ---------------------------------------------------------------------------------------------------------
# Parsing (pure functions, also used by the fake server's self-test)

def parse_server_info(payload):
    """sSender_Server: name[256], app version[4], NatNet version[4], (clock u64, data port u16, mcast, group[4])."""
    name = payload[:256].split(b"\0", 1)[0].decode(errors="replace")
    app = tuple(payload[256:260])
    nn = tuple(payload[260:264])
    info = dict(name=name, app_version=app, natnet_version=nn)
    if len(payload) >= 264 + 8 + 2 + 1 + 4:
        clock, port, mc = struct.unpack_from("<QHB", payload, 264)
        group = ".".join(str(b) for b in payload[275:279])
        info.update(clock_hz=clock, data_port=port, multicast=bool(mc), multicast_group=group)
    return info


def _cstring(data, off):
    end = data.index(b"\0", off)
    return data[off:end].decode(errors="replace"), end + 1


def parse_frame(data, version):
    """NAT_FRAMEOFDATA payload (after the 4-byte header) -> (frame_number, [rigid bodies]).

    Each rigid body: dict(id, pos=(x, y, z), quat=(qx, qy, qz, qw), err, valid). Stops after the rigid
    bodies: skeletons, labeled markers, force plates and the timestamp suffix are not needed here.
    """
    major, minor = version[0], version[1]
    sized = major > 4 or (major == 4 and minor >= 1)   # 4.1+: every section has a byte-size field after count
    off = 0
    frame, = struct.unpack_from("<i", data, off); off += 4
    # marker sets
    n, = struct.unpack_from("<i", data, off); off += 4
    if sized:
        off += 4
    for _ in range(n):
        _, off = _cstring(data, off)
        m, = struct.unpack_from("<i", data, off); off += 4
        off += 12 * m
    # legacy unlabeled ("other") markers
    n, = struct.unpack_from("<i", data, off); off += 4
    if sized:
        off += 4
    off += 12 * n
    # rigid bodies
    n, = struct.unpack_from("<i", data, off); off += 4
    if sized:
        off += 4
    bodies = []
    for _ in range(n):
        marks = []
        rid, x, y, z, qx, qy, qz, qw = struct.unpack_from("<i7f", data, off); off += 32
        if 0 < major < 3:  # per-body markers moved to the model description in 3.0
            m, = struct.unpack_from("<i", data, off); off += 4
            marks = [struct.unpack_from("<3f", data, off + 12 * k) for k in range(m)]
            off += 12 * m
            if major >= 2:
                off += 8 * m  # ids + sizes
        err, valid = float("nan"), True
        if major >= 2 or major == 0:
            err, = struct.unpack_from("<f", data, off); off += 4
        if (major == 2 and minor >= 6) or major > 2 or major == 0:
            params, = struct.unpack_from("<h", data, off); off += 2
            valid = bool(params & 0x01)
        bodies.append(dict(id=rid, pos=(x, y, z), quat=(qx, qy, qz, qw), err=err, valid=valid, markers=marks))
    return frame, bodies


def quat_to_R(q):
    qx, qy, qz, qw = q
    return ((1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)),
            (2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)),
            (2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)))


def to_planar(pos, quat, up="y"):
    """Motive pose -> (x, y, z_up, yaw) in a right-handed Z-up frame.

    Y-up (Motive default): floor plane is X-Z. Z-up frame = (X, -Z, Y), i.e. C = [[1,0,0],[0,0,-1],[0,1,0]],
    R_zup = C R C^T. Yaw is the heading of the body's x axis projected on the floor.
    """
    R = quat_to_R(quat)
    if up == "z":
        x, y, z = pos
        r00, r10 = R[0][0], R[1][0]
    else:
        x, y, z = pos[0], -pos[2], pos[1]
        # (C R C^T)[0][0] = R00, (C R C^T)[1][0] = -R20
        r00, r10 = R[0][0], -R[2][0]
    return x, y, z, math.atan2(r10, r00)


# ---------------------------------------------------------------------------------------------------------
class NatNetClient:
    """Background receiver. latest(rb_id) -> newest sample dict or None; on_frame(sample) callback optional.

    sample = dict(t=host time, frame, id, x, y, z, yaw, quat, pos, err, valid, markers)   # markers: NatNet 2.x only
    """

    def __init__(self, server, local="0.0.0.0", multicast=MULTICAST_DEFAULT, cmd_port=CMD_PORT,
                 data_port=DATA_PORT, up="y", version=None, on_frame=None, raw_path=None):
        self.server, self.up, self.on_frame = server, up, on_frame
        self.cmd_addr = (server, cmd_port)
        self.version = tuple(version) if version else None
        self.info = None
        self.multicast = bool(multicast)
        self.lock = threading.Lock()
        self.last = {}
        self.n_frames = 0
        self.n_bad = 0
        self.alive = True
        self.raw = open(raw_path, "wb") if raw_path else None
        self.raw_lock = threading.Lock()

        self.cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.cmd_sock.bind((local, 0))
        self.cmd_sock.settimeout(0.2)
        self.data_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.data_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.data_sock.bind(("", data_port))
        self.data_sock.settimeout(0.2)
        if multicast:
            try:
                mreq = socket.inet_aton(multicast) + socket.inet_aton(local)
                self.data_sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
            except OSError as e:  # no multicast route (e.g. loopback only): unicast still works
                print(f"[natnet] multicast join {multicast} failed ({e}); unicast only")
        self.threads = [threading.Thread(target=self._rx, args=(s,), daemon=True)
                        for s in (self.cmd_sock, self.data_sock)]
        self.threads.append(threading.Thread(target=self._keepalive, daemon=True))
        for th in self.threads:
            th.start()

    # -- protocol
    def _send(self, msg_id, payload=b""):
        self.cmd_sock.sendto(struct.pack("<HH", msg_id, len(payload)) + payload, self.cmd_addr)

    def connect(self, timeout=3.0):
        """NAT_CONNECT -> NAT_SERVERINFO; sets the NatNet version. Returns the server info or None."""
        payload = b"Ping".ljust(256, b"\0") + bytes((4, 1, 0, 0)) + bytes((4, 1, 0, 0))
        t_end = time.time() + timeout
        while time.time() < t_end and self.info is None:
            self._send(NAT_CONNECT, payload)
            time.sleep(0.3)
        return self.info

    def _keepalive(self):
        while self.alive:
            time.sleep(1.0)
            # NatNet 2.x does not say whether it streams multicast or unicast. Keep-alives are harmless in multicast
            # and required in unicast (Motive 1.10 stopped after ~5 s / 305 frames without them, 2026-12-17), so send
            # them unless the server explicitly reports multicast.
            if self.info is not None and not self.info.get("multicast", False):
                try:
                    self._send(NAT_KEEPALIVE)
                except OSError:
                    pass

    def _rx(self, sock):
        while self.alive:
            try:
                data, _ = sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                break
            t = time.time()
            if self.raw:
                with self.raw_lock:
                    self.raw.write(struct.pack("<dI", t, len(data)) + data)
            if len(data) < 4:
                continue
            msg_id, size = struct.unpack_from("<HH", data, 0)
            payload = data[4:]
            if msg_id == NAT_SERVERINFO:
                self.info = parse_server_info(payload)
                if self.version is None:
                    self.version = self.info["natnet_version"]
            elif msg_id == NAT_FRAMEOFDATA:
                if self.version is None:
                    continue  # unknown layout until the server info arrives
                try:
                    frame, bodies = parse_frame(payload, self.version)
                except (struct.error, ValueError):
                    self.n_bad += 1
                    continue
                self.n_frames += 1
                for b in bodies:
                    x, y, z, yaw = to_planar(b["pos"], b["quat"], self.up)
                    s = dict(t=t, frame=frame, id=b["id"], x=x, y=y, z=z, yaw=yaw, quat=b["quat"],
                             pos=b["pos"], err=b["err"], valid=b["valid"],
                             markers=b["markers"])
                    with self.lock:
                        self.last[b["id"]] = s
                    if self.on_frame:
                        self.on_frame(s)

    def latest(self, rb_id):
        with self.lock:
            return self.last.get(rb_id)

    def ids(self):
        with self.lock:
            return sorted(self.last)

    def close(self):
        self.alive = False
        for s in (self.cmd_sock, self.data_sock):
            s.close()
        if self.raw:
            self.raw.close()


def read_raw(path):
    """Iterate (host_time, packet bytes) from a --raw dump."""
    with open(path, "rb") as f:
        while True:
            h = f.read(12)
            if len(h) < 12:
                return
            t, n = struct.unpack("<dI", h)
            yield t, f.read(n)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--server", required=True, help="Motive PC IP")
    ap.add_argument("--local", default="0.0.0.0", help="local interface IP (needed for multicast on multi-NIC)")
    ap.add_argument("--multicast", default=MULTICAST_DEFAULT, help="group, or '' for unicast only")
    ap.add_argument("--up", choices=("y", "z"), default="y")
    ap.add_argument("--version", default=None, help="force NatNet version, e.g. 3.1 (skips handshake need)")
    ap.add_argument("--raw", default=None, help="save raw packets to this file")
    ap.add_argument("--seconds", type=float, default=0, help="0 = until Ctrl-C")
    a = ap.parse_args()
    ver = tuple(int(v) for v in a.version.split(".")) + (0, 0) if a.version else None
    c = NatNetClient(a.server, a.local, a.multicast or None, up=a.up, version=ver, raw_path=a.raw)
    info = c.connect()
    print(f"[natnet] server info: {info}" if info else "[natnet] no server info (is Motive streaming? "
          "try --version 3.1 to parse without the handshake)")
    t0 = time.time()
    try:
        while not a.seconds or time.time() - t0 < a.seconds:
            time.sleep(0.2)
            for i in c.ids():
                s = c.latest(i)
                print(f"frames {c.n_frames:6d} bad {c.n_bad}  rb {i}: x {s['x']:+.3f} y {s['y']:+.3f} "
                      f"z {s['z']:+.3f} yaw {math.degrees(s['yaw']):+7.2f} deg  valid {int(s['valid'])} "
                      f"err {s['err'] * 1e3:.2f} mm  age {(time.time() - s['t']) * 1e3:.0f} ms")
            if not c.ids():
                print(f"frames {c.n_frames} bad {c.n_bad}: no rigid bodies yet")
    except KeyboardInterrupt:
        pass
    c.close()


if __name__ == "__main__":
    main()
