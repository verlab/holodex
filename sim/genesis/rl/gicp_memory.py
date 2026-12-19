#!/usr/bin/env python3
"""Does the robot's GICP get worse after it has seen more places? (report of the operator, 2026-12-19, on an old version:
a standard route closes at the start; after showing the camera more places, the same route closes worse.)

The same pipeline as the node (gicp_sim.RobotIcp), several versions side by side on the same frames:
  old_cam / old   parameters of 2026-11 (v1), camera only / with wheels
  now_cam / now   today's node with params_lab.yaml, camera only / with wheels + gyro (what runs on the robot)
  skip            now, but a keyframe enters the map only if < 60% of its points fall in voxels already mapped
  nolost          now, but no keyframe for 1 s after a rejected frame
  local           now, but the map is only the last 30 keyframes
Sequences: RRRR = the route four times; REER = route, two laps through other places, route; RPR = route, a person comes
close to the camera and leaves, route. R = 1 m square + 360 deg turn. Closure = pose change over one closed route (truth 0).

  python sim/genesis/rl/gicp_memory.py sim --scene 3 --out runs/x          # one synthetic room, all sequences
  python sim/genesis/rl/gicp_memory.py real --bag <dir>/quadrado_20261218a --out runs/x
  python sim/genesis/rl/gicp_memory.py table --out runs/x
"""
import argparse
import csv
import glob
import json
import math
import os
import struct
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gicp_sim as G  # noqa: E402

BASE = dict(G.P, num_threads=1)
LAB = dict(BASE, **G.P_V2, max_range=6.5, voxel_resolution=0.08, keyframe_delta_trans=0.10)
LAB["max_corr_dist_effective"] = 0.20
V = {"old_cam": (BASE, False, ""), "old": (BASE, True, ""), "now_cam": (LAB, False, ""), "now": (LAB, True, ""),
     "skip": (LAB, True, "skip"), "nolost": (LAB, True, "nolost"), "local": (LAB, True, "local")}


class Map:
    """The voxel map behind a policy about what enters it."""

    def __init__(self, sg, res, mode):
        self.sg, self.res, self.mode, self.m = sg, res, mode, sg.GaussianVoxelMap(res)
        self.seen, self.n, self.recent, self.now, self.bad_t = {}, 0, [], 0.0, -1e9

    def insert(self, pc, T):
        if self.mode == "nolost" and self.now - self.bad_t < 1.0:
            return
        if self.mode == "skip":                         # voxels leave after 100 insertions untouched, as in small_gicp
            p = np.asarray(pc.points())[:, :3] @ T[:3, :3].T + T[:3, 3]
            keys = [tuple(k) for k in np.floor(p / self.res).astype(int)]
            if self.n and sum(k in self.seen for k in keys) >= 0.6 * len(keys):
                return
            self.seen.update(dict.fromkeys(keys, self.n))
            self.n += 1
            if self.n % 10 == 0:
                self.seen = {k: i for k, i in self.seen.items() if i + 100 >= self.n}
        if self.mode == "local":
            self.recent = [*self.recent[-29:], (pc, T.copy())]
            self.m = self.sg.GaussianVoxelMap(self.res)
            for q, S in self.recent:
                self.m.insert(q, S)
            return
        self.m.insert(pc, T)


class SG:
    """small_gicp with Map in place of GaussianVoxelMap."""

    def __init__(self, mode):
        import small_gicp
        self.sg, self.mode = small_gicp, mode
        self.PointCloud, self.estimate_normals_covariances = small_gicp.PointCloud, small_gicp.estimate_normals_covariances

    def GaussianVoxelMap(self, res):
        return Map(self.sg, res, self.mode)

    def align(self, m, *a, **k):
        return self.sg.align(m.m, *a, **k)


class Runner:
    def __init__(self, T_base_opt, wheel, dyaw, only=None):
        self.icp, self.log = {}, {}
        for n, (p, aided, mode) in V.items():
            if only and n not in only:
                continue
            x = G.RobotIcp(T_base_opt, wheel if aided else (lambda t: None), imu_dyaw=dyaw if aided else None)
            x.sg = SG(mode)
            self.icp[n], self.log[n] = x, []

    def frame(self, depth, f, cx, cy, t, scale=1):
        for n, x in self.icp.items():
            G.P.clear()
            G.P.update(V[n][0])
            G.P["stride_u"] = G.P["stride_v"] = 8 // scale
            if x.map is not None:
                x.map.now = t
            r = x(G.filter_cloud(depth, f, cx, cy), t)
            if r is not None and not r["good"]:
                x.map.bad_t = t
            T = x.cur
            self.log[n].append((T[0, 3], T[1, 3], G.yaw_of(T), bool(r and r["good"]), x.lost, r["inl"] if r else 0.0))


def rel(a, b):
    """b seen from a, poses (x, y, yaw)."""
    c, s, d = math.cos(a[2]), math.sin(a[2]), (b[0] - a[0], b[1] - a[1])
    return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], G.wrap(b[2] - a[2])])


# ------------------------------------------------------------------------------------------------ synthetic rooms
HZ, DT = 20.0, 0.01
R_ = [(4.0, (0.25, 0, 0)), (4.0, (0, 0.25, 0)), (4.0, (-0.25, 0, 0)), (4.0, (0, -0.25, 0)), (2 * math.pi / 0.5, (0, 0, 0.5)),
      (1.0, (0, 0, 0))]
E1 = [x for _ in range(4) for x in ((4.8, (0.25, 0, 0)), (math.pi, (0, 0, 0.5)))] + [(1.0, (0, 0, 0))]
E2 = [x for _ in range(4) for x in ((4.8, (0, 0.25, 0)), (math.pi, (0, 0, 0.5)))] + [(1.0, (0, 0, 0))]
P_ = [(12.0, (0, 0, 0))]
SEQ = dict(RRRR=[R_] * 4, REER=[R_, E1, E2, R_], RPR=[R_, P_, R_])


def room(rng):
    """(boxes [cx cy yaw hx hy z0 z1], cylinders [cx cy r h]) around the area the robot drives in."""
    x0, x1, y0, y1 = -rng.uniform(1.8, 3.5), rng.uniform(3.0, 5.0), -rng.uniform(1.8, 3.5), rng.uniform(3.0, 5.0)
    B = [(x0, 0, 0, .05, 8, 0, 2.5), (x1, 0, 0, .05, 8, 0, 2.5), (0, y0, 0, 8, .05, 0, 2.5), (0, y1, 0, 8, .05, 0, 2.5)]
    C = []
    while len(B) < 4 + 12 or len(C) < 10:
        p = np.array([rng.uniform(x0, x1), rng.uniform(y0, y1)])
        # keep clear of the corridor -1.4..1.4 m driven by E2 (to -x, +y) and by the square and E1
        if -1.9 < p[0] < 1.9 and -0.9 < p[1] < 1.9:
            continue
        if len(B) < 16:
            h = rng.uniform(0.1, 0.45, 2)
            z0 = rng.choice([0.0, 0.0, 0.6])
            B.append((*p, rng.uniform(0, math.pi), *h, z0, z0 + rng.uniform(0.15, 1.2)))
        else:
            C.append((*p, rng.uniform(0.015, 0.2), rng.uniform(0.4, 1.8)))
    return B, C


def render(T, B, C, rays):
    """Plane depth [m] from the optical pose T; rays (N, 3) with unit optical z."""
    o, d = T[:3, 3], rays @ T[:3, :3].T
    with np.errstate(divide="ignore", invalid="ignore"):
        z = np.full(len(d), np.inf)                     # no floor: the real camera gets no return from it (grazing)
        for cx, cy, a, hx, hy, z0, z1 in B:
            c, s = math.cos(a), math.sin(a)
            ox, oy = c * (o[0] - cx) + s * (o[1] - cy), -s * (o[0] - cx) + c * (o[1] - cy)
            dx, dy = c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]
            lo, hi = np.full(len(d), 1e-3), np.full(len(d), np.inf)
            for oo, dd, l0, l1 in ((ox, dx, -hx, hx), (oy, dy, -hy, hy), (o[2], d[:, 2], z0, z1)):
                dd = np.where(np.abs(dd) < 1e-9, 1e-9, dd)
                a0, a1 = (l0 - oo) / dd, (l1 - oo) / dd
                lo, hi = np.maximum(lo, np.minimum(a0, a1)), np.minimum(hi, np.maximum(a0, a1))
            z = np.where((lo < hi) & (lo > 1e-3), np.minimum(z, lo), z)
        for cx, cy, r, h in C:
            ox, oy = o[0] - cx, o[1] - cy
            aa, bb = d[:, 0] ** 2 + d[:, 1] ** 2, ox * d[:, 0] + oy * d[:, 1]
            q = bb * bb - aa * (ox * ox + oy * oy - r * r)
            t = (-bb - np.sqrt(np.maximum(q, 0))) / aa
            hz = o[2] + t * d[:, 2]
            z = np.where((q > 0) & (t > 1e-3) & (hz < h) & (hz > 0), np.minimum(z, t), z)
    return np.where(np.isfinite(z), z, 99.0)


def run_sim(a):
    import torch
    from depth_env import DepthCfg, sensor_model
    torch.set_num_threads(1)
    dc, W, H, f = DepthCfg(), 320, 240, 285.0             # 640x480 at stride 8 = 320x240 at stride 4
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    rays = np.stack([(u.ravel() + 0.5 - W / 2) / f, (v.ravel() + 0.5 - H / 2) / f, np.ones(W * H)], -1)
    OPT = np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 0, 1.0]])      # optical axes in camera_link
    for si, (name, parts) in enumerate(SEQ.items()):
        rng = np.random.default_rng(1000 + a.scene)                                   # same room in every sequence
        B, C = room(rng)
        j = rng.normal(0, 1, 6) * np.array([.003] * 3 + [.01] * 3)
        Rj = np.eye(3) + np.array([[0, -j[5], j[4]], [j[5], 0, -j[3]], [-j[4], j[3], 0]])
        T_nom = G.iso(t=G.CAM_XYZ) @ OPT
        T_cam = G.iso(np.linalg.qr(Rj)[0] * np.sign(np.diag(np.linalg.qr(Rj)[1])), np.array(G.CAM_XYZ) + j[:3]) @ OPT
        slip = np.array([1 / rng.uniform(0.99, 1.0), 1 / rng.uniform(0.90, 0.98), 1 / rng.uniform(0.99, 1.0)])
        gk, gb = rng.uniform(0.98, 0.995), rng.normal(0, 5e-4)
        rng = np.random.default_rng(10 * a.scene + si)
        torch.manual_seed(10 * a.scene + si)
        cmd, ends = [], [0]
        for legs in parts:
            for sec, c in legs:
                cmd += [c] * round(sec / DT)
            ends.append(len(cmd))
        cmd = np.array(cmd, float)
        # exact angles although the legs are rounded to 10 ms: rescale the turn rate of each part
        for s0, s1 in zip(ends[:-1], ends[1:]):
            w = cmd[s0:s1, 2].sum() * DT
            if w:
                cmd[s0:s1, 2] *= round(w / (2 * math.pi)) * 2 * math.pi / w
        truth, odo, gyro = (np.zeros((len(cmd) + 1, n)) for n in (3, 3, 1))
        odo_cmd = cmd * slip * (1 + 0.02 * rng.normal(0, 1, cmd.shape))
        for X, U in ((truth, cmd), (odo, odo_cmd)):
            X[1:, 2] = np.cumsum(U[:, 2]) * DT
            m = X[:-1, 2] + 0.5 * U[:, 2] * DT
            X[1:, 0] = np.cumsum(np.cos(m) * U[:, 0] - np.sin(m) * U[:, 1]) * DT
            X[1:, 1] = np.cumsum(np.sin(m) * U[:, 0] + np.cos(m) * U[:, 1]) * DT
        gyro[1:, 0] = np.cumsum(gk * cmd[:, 2] + gb + rng.normal(0, 0.003, len(cmd))) * DT
        at = lambda t: min(round(t / DT), len(cmd))  # noqa: E731
        run = Runner(T_nom, lambda t: G.iso(G.rotz(odo[at(t), 2]), (odo[at(t), 0], odo[at(t), 1], 0.0)),
                     lambda t0, t1: gyro[at(t1), 0] - gyro[at(t0), 0])
        step, tr, fe = round(1 / (HZ * DT)), [], []
        pe = ends[1] if name == "RPR" else None
        for k in range(0, len(cmd) + 1, step):
            if k in ends or any(k - step < e <= k for e in ends):
                fe.append(len(tr))
            x, y, th = truth[k]
            C_ = C
            if pe is not None and pe <= k < ends[2]:       # walks in from 3 m, stands at 0.75 m for 5 s, walks away sideways
                s = (k - pe) * DT
                px = 3.0 - min(s, 3.0) * 0.75 + (x + 0.0)
                py = 0.0 if s < 8 else 0.9 * (s - 8)
                C_ = [*C, (px, py - 0.12, 0.09, 1.7), (px, py + 0.12, 0.09, 1.7), (px, py, 0.2, 1.7)]
            d = render(G.iso(G.rotz(th), (x, y, 0.0)) @ T_cam, B, C_, rays).reshape(H, W)
            d = sensor_model(torch.from_numpy(d[None].astype(np.float32)), dc)[0].numpy()
            run.frame(d, f, W / 2, H / 2, round(k * DT, 4) + 1.0, scale=2)
            tr.append((x, y, th))
        save(a, f"sim{a.scene}", name, run, np.array(tr), fe, [len(x) for x in parts])


def save(a, src, name, run, tr, fe, _):
    os.makedirs(a.out, exist_ok=True)
    for n, L in run.log.items():
        L = np.array(L, float)
        est = np.array([rel(L[0], p) for p in L])
        ref = np.array([rel(tr[0], p) for p in tr])
        e = est - ref
        e[:, 2] = np.remainder(e[:, 2] + math.pi, 2 * math.pi) - math.pi
        passes = []
        for s0, s1 in zip(fe[:-1], fe[1:]):
            c, c0 = rel(L[s0], L[s1]), rel(tr[s0], tr[s1])
            passes.append(dict(close_cm=100 * float(np.hypot(*(c - c0)[:2])), close_deg=abs(math.degrees(G.wrap(c[2] - c0[2]))),
                               end_cm=100 * float(np.hypot(*e[s1, :2])), end_deg=abs(math.degrees(e[s1, 2])),
                               max_cm=100 * float(np.hypot(*e[s0:s1 + 1, :2].T).max()),
                               max_deg=math.degrees(np.abs(e[s0:s1 + 1, 2]).max()),
                               bad=100 * float(1 - L[s0:s1 + 1, 3].mean()), inl=100 * float(np.median(L[s0:s1 + 1, 5]))))
        with open(os.path.join(a.out, f"{src}__{name}__{n}.json"), "w") as fh:
            json.dump(dict(src=src, seq=name, ver=n, passes=passes), fh)
        print(src, name, n, " | ".join("close %.1f cm %.1f deg end %.1f cm %.1f deg bad %.0f%%" % (
            p["close_cm"], p["close_deg"], p["end_cm"], p["end_deg"], p["bad"]) for p in passes), flush=True)


# ------------------------------------------------------------------------------------------------ the real recording
def _al(o, k):
    return 4 + ((o - 4 + k - 1) // k) * k


def _hdr(b):
    s, ns, n = struct.unpack_from("<iII", b, 4)
    return s + ns * 1e-9, 16 + n


def read_bag(path):
    import sqlite3
    c = sqlite3.connect(f"file:{glob.glob(path + '/*.db3')[0]}?mode=ro&immutable=1", uri=True)
    ids = {n: i for i, n in c.execute("select id, name from topics")}
    get = lambda n: (d for (d,) in c.execute("select data from messages where topic_id=? order by timestamp", (ids[n],)))  # noqa: E731
    wheel, gyro, depth, K = [], [], [], None
    for b in get("/odom/wheel"):
        t, o = _hdr(b)
        n, = struct.unpack_from("<I", b, _al(o, 4))
        x, y, _, qx, qy, qz, qw = struct.unpack_from("<7d", b, _al(_al(o, 4) + 4 + n, 8))
        wheel.append((t, x, y, math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))))
    for b in get("/imu/data"):
        t, o = _hdr(b)
        gyro.append((t, struct.unpack_from("<16d", b, _al(o, 8))[15]))      # quaternion 4, covariance 9, then gyro x y z
    for b in get("/camera/depth/camera_info"):
        t, o = _hdr(b)
        o = _al(o, 4) + 8
        n, = struct.unpack_from("<I", b, o)
        o = _al(o + 4 + n, 4)
        n, = struct.unpack_from("<I", b, o)
        o = _al(o + 4, 8) + 8 * n
        K = struct.unpack_from("<9d", b, o)
        break
    for b in get("/camera/depth/image_raw"):
        t, o = _hdr(b)
        o = _al(o, 4)
        h, w, n = struct.unpack_from("<III", b, o)
        o = _al(o + 12 + n + 1, 4)
        step, n = struct.unpack_from("<II", b, o)
        depth.append((t, np.frombuffer(b, "<u2", count=n // 2, offset=o + 8).reshape(h, step // 2)[:, :w]))
    return np.array(wheel), np.array(gyro), depth, K


def run_real(a):
    wheel, gyro, depth, K = read_bag(a.bag)
    print("K", K, "frames", len(depth), "gyro z range", gyro[:, 1].min(), gyro[:, 1].max(), flush=True)
    M = [r for r in csv.DictReader(open(a.bag + "_mocap.csv")) if r["valid"] == "1"]
    mt = np.array([float(r["t"]) for r in M])
    mo = np.stack([[float(r["x"]) for r in M], [float(r["y"]) for r in M], np.unwrap([float(r["yaw"]) for r in M])], -1)
    t0 = mt[0]
    wt, wp = wheel[:, 0], np.c_[wheel[:, 1:3], np.unwrap(wheel[:, 3])]
    gy = np.r_[0, np.cumsum(0.5 * (gyro[1:, 1] + gyro[:-1, 1]) * np.diff(gyro[:, 0]))]
    ft = np.array([t for t, _ in depth])
    idx = lambda s0, s1: list(np.flatnonzero((ft - t0 >= s0) & (ft - t0 <= s1)))  # noqa: E731
    # route, other places, and "still" (same jump of the camera as "other", nothing new). The person is there in 30-41 s.
    RTS = dict(L=((14.5, 29.0), (43.5, 60.0), (43.5, 44.3)), F=((14.5, 21.0), (43.5, 60.0), (43.5, 44.3)),
               H=((14.5, 29.0), (43.5, 50.0), (43.5, 44.3)), T=((60.0, 50.0), (14.5, 29.0), (14.5, 15.3)))
    r, e, st = (idx(*sorted(x)) for x in RTS[a.route])
    if a.route == "T":                                    # the second half of the turn, starting and ending at rest after it
        r = r[::-1]
    # going out uses even frames and coming back odd ones; the last pass swaps them, so no image of the route comes twice
    go = lambda x, p: [x[p::2], x[1 - p::2][::-1]]  # noqa: E731
    seqs = dict(RRRR=[go(r, 0), go(r, 1), go(r, 0), go(r, 1)], REER=[go(r, 0), go(e, 0), go(e, 1), go(r, 1)],
                RSSR=[go(r, 0), go(st, 0) * (len(e) // len(st)), go(st, 1) * (len(e) // len(st)), go(r, 1)])
    if a.route == "L":
        seqs["whole"] = [[idx(5.0, 60.0)]]
    OPT = np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 0, 1.0]])
    T_nom = G.iso(t=(0.24, 0.0, 0.11)) @ OPT
    for name, parts in seqs.items():
        order, fe = [], [0]
        for p in parts:
            for q in p:
                order += q
            fe.append(len(order) - 1)
        real_t = {}
        wl = lambda t: G.iso(G.rotz(np.interp(real_t[t], wt, wp[:, 2])),  # noqa: E731
                             (np.interp(real_t[t], wt, wp[:, 0]), np.interp(real_t[t], wt, wp[:, 1]), 0.0))
        dy = lambda s0, s1: float(np.interp(real_t[s1], gyro[:, 0], gy) - np.interp(real_t[s0], gyro[:, 0], gy))  # noqa: E731
        run, tr = Runner(T_nom, wl, dy), []
        for k, i in enumerate(order):
            t = round(1.0 + k / (30.0 if name == "whole" else 15.0), 4)
            real_t[t] = ft[i]
            run.frame(depth[i][1] * 0.96e-3, K[0], K[2] + 0.5, K[5] + 0.5, t)          # depth_scale of params_lab.yaml
            tr.append([np.interp(ft[i], mt, mo[:, j]) for j in range(3)])
        tr = np.array(tr)
        if name == "whole":                               # the body frame of the OptiTrack rigid body: heading from the first leg
            s = order.index(idx(20.0, 20.1)[0])
            tr[:, 2] += math.atan2(*(tr[s, :2] - tr[0, :2])[::-1]) - tr[0, 2]
        save(a, f"real{a.route}", name, run, tr, fe, None)


def table(a):
    D = [json.load(open(f)) for f in glob.glob(os.path.join(a.out, "*.json"))]
    for real in (False, True):
        for seq in ("RRRR", "RSSR", "REER", "RPR", "whole"):
            S = [d for d in D if d["seq"] == seq and d["src"].startswith("real") == real]
            if not S:
                continue
            print(f"\n== {'real' if real else 'sim'} {seq}: median [max] over {len({d['src'] for d in S})}; first and last pass")
            for n in V:
                q = [d["passes"] for d in S if d["ver"] == n]
                if not q:
                    continue
                g = lambda k, i: "%5.1f [%5.1f]" % (np.median([p[i][k] for p in q]), np.max([p[i][k] for p in q]))  # noqa: E731
                print(f"{n:8s} closure cm {g('close_cm', 0)} -> {g('close_cm', -1)} | deg {g('close_deg', 0)} -> {g('close_deg', -1)}"
                      f" | final err cm {g('end_cm', -1)} deg {g('end_deg', -1)} | rejected % {g('bad', -1)} inliers {g('inl', -1)}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=["sim", "real", "table"])
    ap.add_argument("--scene", type=int, default=0)
    ap.add_argument("--bag")
    ap.add_argument("--route", default="L", choices=list("LFHT"), help="real: which stretches of the recording")
    ap.add_argument("--out", required=True)
    A = ap.parse_args()
    dict(sim=run_sim, real=run_real, table=table)[A.what](A)
