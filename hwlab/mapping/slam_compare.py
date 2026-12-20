"""Is the blurred map the camera's fault or the algorithm's? Same recorded frames (quadrado_20261218a), several estimators.
  dr      wheels + gyro only                       node / skip   today's node (gicp_sim.RobotIcp, params_lab) / no re-insertion
  dense   depth frame against a TSDF model of the whole room (Open3D), wheels + gyro as first guess
  graph   keyframe pose graph: GICP between every overlapping pair, loops included, GTSAM, offline (uses future frames)
  rtab    RTAB-Map (slam_rtab.py): ICP odometry + proximity loop closures; rtab_odom is its odometry alone
  truth   OptiTrack, with the camera mounting fitted to the recording      truth_ba  the graph started from the truth
Blur is measured the same way for all: surface patches chosen in one frame, offset of the other frames along the normal.

  python slam_compare.py calib|node|skip|dense|graph|truth_ba|eval|camera [--seq whole|L|F|H|T]   (data in /w/data, out in /w/out)
"""
import argparse
import csv
import math
import sys

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree

W, MM = "/w", 0.96e-3                                    # depth_scale of params_lab.yaml
OPT = np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 0, 1.0]])
TBO = np.array([[1, 0, 0, .24], [0, 1, 0, 0], [0, 0, 1, .11], [0, 0, 0, 1.0]]) @ OPT
wrap = lambda a: (np.asarray(a) + math.pi) % (2 * math.pi) - math.pi  # noqa: E731


def mul(a, b):
    c, s = np.cos(a[..., 2]), np.sin(a[..., 2])
    return np.stack([a[..., 0] + c * b[..., 0] - s * b[..., 1], a[..., 1] + s * b[..., 0] + c * b[..., 1], a[..., 2] + b[..., 2]], -1)


def rel(a, b):
    c, s, d = np.cos(a[..., 2]), np.sin(a[..., 2]), b - a
    return np.stack([c * d[..., 0] + s * d[..., 1], -s * d[..., 0] + c * d[..., 1], wrap(d[..., 2])], -1)


def mat(p):
    c, s = math.cos(p[2]), math.sin(p[2])
    return np.array([[c, -s, 0, p[0]], [s, c, 0, p[1]], [0, 0, 1, 0], [0, 0, 0, 1.0]])


def se2(T):
    return np.array([T[0, 3], T[1, 3], math.atan2(T[1, 0], T[0, 0])])


class Data:
    def __init__(self, seq):
        z = np.load(W + "/data/a.npz")
        self.D, self.t, self.K = np.load(W + "/data/a_depth.npy", mmap_mode="r"), z["t"], z["K"]
        w, g, t = z["wheel"], z["gyro"], self.t
        wy = np.interp(t, w[:, 0], np.unwrap(w[:, 3]))
        wp = np.stack([np.interp(t, w[:, 0], w[:, 1]), np.interp(t, w[:, 0], w[:, 2]), wy], -1)
        gy = np.interp(t, g[:, 0], np.r_[0, np.cumsum(.5 * (g[1:, 1] + g[:-1, 1]) * np.diff(g[:, 0]))])
        self.wheel, self.gyaw = wp, gy
        d = rel(wp[:-1], wp[1:])
        d[:, 2] = np.diff(gy)
        self.dr = np.zeros((len(t), 3))
        for k in range(len(d)):
            self.dr[k + 1] = mul(self.dr[k], d[k])
        M = [r for r in csv.DictReader(open("/d/2026-12-18/load_test/runs/quadrado_20261218a_mocap.csv")) if r["valid"] == "1"]
        self.mt = np.array([float(r["t"]) for r in M])
        self.mo = np.stack([[float(r["x"]) for r in M], [float(r["y"]) for r in M], np.unwrap([float(r["yaw"]) for r in M])], -1)
        self.s = t - self.mt[0]                           # the clock of the notes: person in view 30-41 s
        idx = lambda a, b: list(np.flatnonzero((self.s >= a) & (self.s <= b)))  # noqa: E731
        if seq == "whole":
            self.order = idx(8.0, 62.0)[::2]
        else:                                             # route, other places twice, route (as gicp_memory REER)
            r, e = dict(L=((14.5, 29.0), (43.5, 60.0)), F=((14.5, 21.0), (43.5, 60.0)), H=((14.5, 29.0), (43.5, 50.0)),
                        T=((50.0, 60.0), (14.5, 29.0)))[seq]
            r, e = idx(*r), idx(*e)
            if seq == "T":
                r = r[::-1]
            self.order = r[0::2] + r[1::2][::-1] + e[0::2] + e[1::2][::-1] + e[1::2] + e[0::2][::-1] + r[1::2] + r[0::2][::-1]
        k, last = [0], self.dr[self.order[0]]             # common keyframes, from wheels + gyro
        for n, i in enumerate(self.order):
            q = rel(last, self.dr[i])
            if math.hypot(q[0], q[1]) > .08 or abs(q[2]) > math.radians(5) or n == len(self.order) - 1:
                k.append(n)
                last = self.dr[i]
        self.kf = np.unique(k)

    def truth(self, i, dt=0.0):
        t, mt = self.s[i] + dt, self.mt - self.mt[0]      # relative times: 1e9 s would swallow the solver's small steps
        gap = np.diff(mt)
        j = np.clip(np.searchsorted(mt, t) - 1, 0, len(gap) - 1)
        return np.stack([np.interp(t, mt, self.mo[:, c]) for c in range(3)], -1), gap[j] < .1

    def base(self, i, p):
        """true base pose; Motive swapped markers when the person hid the body (33 s): heading +7 deg from then on, so the
        mounting is fitted separately before and after"""
        b, ok = self.truth(i, p[5])
        s = self.s[i]
        return mul(b, np.where((s < 33)[:, None], p[None, :3], p[None, 7:10])), ok & ((s < 31.5) | (s > 34.5))

    def cloud(self, i, stride, zmax=6.5, scale=1.0):
        """points in the optical frame"""
        K, off = self.K, stride // 2
        z = np.asarray(self.D[i][off::stride, off::stride]).astype(float) * MM
        v, u = np.mgrid[off:480:stride, off:640:stride]
        m = (z > .4) & (z < zmax)
        z, u, v = z[m], u[m], v[m]
        return np.stack([(u - K[2]) / K[0] * z, (v - K[5]) / K[4] * z, z], -1) * scale


def cam(p):
    """base -> optical with the fitted roll and pitch"""
    r, q = p[3], p[4]
    R = np.array([[math.cos(q), 0, math.sin(q)], [0, 1, 0], [-math.sin(q), 0, math.cos(q)]]) @ \
        np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    T = TBO.copy()
    T[:3, :3] = R @ T[:3, :3]
    return T


def tf(T, p):
    return p @ T[:3, :3].T + T[:3, 3]


def normals(p, k=20):
    _, nn = cKDTree(p).query(p, k)
    q = p[nn] - p[nn].mean(1, keepdims=True)
    w, v = np.linalg.eigh(np.einsum("nki,nkj->nij", q, q))
    return v[:, :, 0], w[:, 1] > 6 * w[:, 0]


def calib(d):
    """(x, y, yaw) of the base in the OptiTrack body, camera roll and pitch, clock offset, depth scale: least thickness"""
    k = np.array([d.order[n] for n in d.kf])
    k = k[((d.s[k] < 29.5) | (d.s[k] > 42)) & d.truth(k)[1]]
    P = [d.cloud(i, 6) for i in k]
    N = [normals(p) for p in P]
    rng = np.random.default_rng(0)
    a0, _ = d.truth(k)                                    # first guess of the heading offset from the first leg
    i0, i1 = np.argmin(abs(d.s[k] - 15)), np.argmin(abs(d.s[k] - 21))
    leg = a0[i1] - a0[i0]
    best = None
    for lever in (0.0, 0.28):
        p = np.array([lever, 0, math.atan2(leg[1], leg[0]) - a0[i0, 2], 0, 0, 0, 1.0])
        p = np.r_[p, p[:3] - [0, 0, math.radians(6.5)]]
        p0 = p.copy()
        for it in range(14):
            r = .5 if it < 4 else .25 if it < 8 else .15
            B = d.base(k, p)[0]
            C, A = cam(p), []
            Wd = [tf(mat(b) @ C, q * p[6]) for b, q in zip(B, P)]
            for i in range(len(k)):
                q = rel(B[i][None], B)
                J = np.flatnonzero((np.hypot(q[:, 0], q[:, 1]) < 1.2) & (abs(q[:, 2]) < .6) & (np.arange(len(k)) != i))
                for j in rng.choice(J, min(6, len(J)), replace=False):
                    n = rng.choice(len(P[i]), min(120, len(P[i])), replace=False)
                    e, m = cKDTree(Wd[j]).query(Wd[i][n])
                    o = (e < r) & N[j][1][m]
                    A.append(np.c_[np.full(o.sum(), i), np.full(o.sum(), j), n[o], m[o]])
            A = np.concatenate(A)
            pi, pj = np.stack([P[i][n] for i, _, n, _ in A]), np.stack([P[j][m] for _, j, _, m in A])
            nj = np.stack([N[j][0][m] for _, j, _, m in A])

            def res(x):
                B = d.base(k, x)[0]
                T = np.stack([mat(b) for b in B]) @ cam(x)
                f = lambda I, v: np.einsum("nij,nj->ni", T[I][:, :3, :3], v)  # noqa: E731
                q = f(A[:, 0], pi * x[6]) + T[A[:, 0], :3, 3] - f(A[:, 1], pj * x[6]) - T[A[:, 1], :3, 3]
                # the scale divides out, otherwise shrinking the cloud is the cheapest way to make it thin
                return np.r_[np.einsum("ni,ni->n", q, f(A[:, 1], nj)) / x[6] / np.sqrt(len(A)),
                             .03 * (x - p0) / [.5, .5, .2, .1, .1, .2, .05, .5, .5, .2] * .1]
            s = least_squares(res, p, loss="soft_l1", diff_step=1e-4 / np.maximum(abs(p), 1e-3) * np.array([1, 1, .5, .5, .5, 10, 1, 1, 1, .5]), f_scale=.03 / np.sqrt(len(A)), x_scale=[.1, .1, .02, .02, .02, .02, .02, .1, .1, .02])
            p = s.x
        m = np.median(abs(s.fun[:-10])) * np.sqrt(len(A))
        print("start lever %.2f -> x %.3f y %.3f yaw %.2f deg roll %.2f pitch %.2f deg clock %+.3f s scale %.4f after x %.3f y %.3f yaw %.2f | pairs %d median |res| %.1f mm" % (
            lever, p[0], p[1], math.degrees(p[2]), math.degrees(p[3]), math.degrees(p[4]), p[5], p[6], p[7], p[8], math.degrees(p[9]), len(A), 1e3 * m), flush=True)
        if best is None or m < best[0]:
            best = (m, p)
    np.save(W + "/out/calib.npy", best[1])
    B, y = d.base(k, best[1])[0], d.gyaw[k]
    for nm, lo, hi in (("legs", 12, 29.5), ("turn and after", 42, 62)):
        o = (d.s[k] > lo) & (d.s[k] < hi)
        f = np.polyfit(y[o], B[o, 2], 1)
        print("OptiTrack yaw against gyro,", nm, "rms after a linear fit %.2f deg" % math.degrees(np.std(B[o, 2] - np.polyval(f, y[o]))))


def node(d, mode):
    sys.path.insert(0, "/work/sim/genesis/rl_gicp")
    import gicp_memory as M
    G, V = M.G, M.V["skip" if mode == "skip" else "now"]
    real = {round(1.0 + n / 15.0, 4): i for n, i in enumerate(d.order)}
    x = G.RobotIcp(TBO, lambda t: mat(d.wheel[real[t]]), imu_dyaw=lambda a, b: float(d.gyaw[real[b]] - d.gyaw[real[a]]))
    x.sg = M.SG(V[2])
    out, bad = [], 0
    for t, i in real.items():
        G.P.clear()
        G.P.update(V[0])
        if x.map is not None:
            x.map.now = t
        r = x(G.filter_cloud(np.asarray(d.D[i]) * MM, d.K[0], d.K[2] + .5, d.K[5] + .5), t)
        bad += r is None or not r["good"]
        out.append(se2(x.cur))
    print(mode, "rejected %.0f%%" % (100 * bad / len(out)))
    return np.array(out)


def dense(d):
    import open3d as o3d
    o3d.utility.set_verbosity_level(o3d.utility.VerbosityLevel.Error)
    S, c, dev = o3d.t.pipelines.slam, o3d.core, o3d.core.Device("CPU:0")
    K = c.Tensor([[d.K[0] / 2, 0, (d.K[2] - .5) / 2], [0, d.K[4] / 2, (d.K[5] - .5) / 2], [0, 0, 1]], c.float64)
    sc, zm, black = 1 / MM, 6.5, o3d.t.geometry.Image(c.Tensor(np.zeros((240, 320, 3), np.uint8)))
    m = S.Model(.025, 16, 60000, c.Tensor(TBO), dev)
    fi, fr = S.Frame(240, 320, K, dev), S.Frame(240, 320, K, dev)
    cur, out, bad, fit = np.zeros(3), [], 0, []
    for n, i in enumerate(d.order):
        img = np.ascontiguousarray(np.asarray(d.D[i])[::2, ::2])
        fi.set_data_from_image("depth", o3d.t.geometry.Image(c.Tensor(img)))
        fi.set_data_from_image("color", black)
        good = True
        if n:
            g = mul(cur, rel(d.dr[d.order[n - 1]], d.dr[i]))
            Tg = mat(g) @ TBO
            m.update_frame_pose(n, c.Tensor(Tg))
            m.synthesize_model_frame(fr, sc, .4, zm, 8.0, False)
            try:
                r = m.track_frame_to_model(fi, fr, sc, zm, .20, S.odometry.Method.PointToPlane) if hasattr(S, "odometry") else \
                    m.track_frame_to_model(fi, fr, sc, zm, .20)
                q = se2(Tg @ r.transformation.numpy() @ np.linalg.inv(TBO))
                e = rel(g, q)
                fit.append(r.fitness / max((img > 0).mean(), .01))     # Open3D divides by all pixels, valid or not
                good = fit[-1] > .3 and math.hypot(e[0], e[1]) < .12 and abs(e[2]) < .1
            except RuntimeError as x:
                good = False
                if bad < 3:
                    print("dense", n, str(x).strip().splitlines()[-1][:150])
            cur = q if good else g
        bad += not good
        if good:
            m.update_frame_pose(n, c.Tensor(mat(cur) @ TBO))
            m.integrate(fi, sc, zm, 8.0)
        out.append(cur)
    print("dense rejected %.0f%%, matched share of the valid pixels p10/p50 %.2f %.2f" % (100 * bad / len(out), *np.percentile(fit, [10, 50])))
    return np.array(out)


def graph(d, start):
    import gtsam
    import small_gicp as sg
    k = [d.order[n] for n in d.kf]
    C = [sg.preprocess_points(tf(TBO, d.cloud(i, 3)), .04, 20, 2) for i in k]
    P = start.copy()
    P2 = lambda p: gtsam.Pose2(*map(float, p))  # noqa: E731
    N = lambda a, b: gtsam.noiseModel.Robust.Create(gtsam.noiseModel.mEstimator.Cauchy.Create(1.0),  # noqa: E731
                                                  gtsam.noiseModel.Diagonal.Sigmas(np.array([a, a, math.radians(b)])))
    for rnd in range(4):
        g, n, v = gtsam.NonlinearFactorGraph(), [0, 0, 0], gtsam.Values()
        g.add(gtsam.PriorFactorPose2(0, P2(P[0]), gtsam.noiseModel.Isotropic.Sigma(3, 1e-4)))
        for i in range(len(k)):
            v.insert(i, P2(P[i]))
            if i:
                q = rel(d.dr[k[i - 1]], d.dr[k[i]])
                g.add(gtsam.BetweenFactorPose2(i - 1, i, P2(q), N(.005 + .04 * math.hypot(q[0], q[1]), .15 + 2 * abs(q[2]))))
            q = rel(P[i][None], P[:i]) if i else np.zeros((0, 3))
            J = np.flatnonzero((np.hypot(q[:, 0], q[:, 1]) < 1.0) & (abs(q[:, 2]) < .6))
            if len(J) > 25:
                J = np.unique(np.r_[J[-5:], J[np.linspace(0, len(J) - 1, 20).astype(int)]])
            for j in J:                                   # keyframe i registered on keyframe j
                g0 = rel(P[j], P[i])
                r = sg.align(C[j][0], C[i][0], C[j][1], mat(g0), registration_type="GICP",
                             max_correspondence_distance=[.4, .25, .15, .12][rnd], num_threads=3, max_iterations=40)
                e, s = rel(g0, se2(r.T_target_source)), i - j <= 5
                n[0] += 1
                if r.converged and r.num_inliers > .45 * C[i][0].size() and math.hypot(e[0], e[1]) < .4 and abs(e[2]) < .15:
                    g.add(gtsam.BetweenFactorPose2(int(j), i, P2(se2(r.T_target_source)), N(.02, .3)))
                    n[1 + (not s)] += 1
        s = gtsam.LevenbergMarquardtOptimizer(g, v).optimize()
        Q = np.array([[s.atPose2(i).x(), s.atPose2(i).y(), s.atPose2(i).theta()] for i in range(len(k))])
        print("round %d: %d pairs, kept %d neighbours + %d loops, moved %.1f cm" % (rnd, *n, 100 * np.hypot(*(Q - P)[:, :2].T).max()), flush=True)
        P = Q
    return P


def blur(d, poses, p, rng_seed=0, frames=None):
    """per depth bin: thickness inside one frame, spread between frames, both together [mm]"""
    k = np.array([d.order[n] for n in d.kf]) if frames is None else frames
    ok = (d.s[k] < 29.5) | (d.s[k] > 42)
    C = cam(p)
    raw = [d.cloud(i, 3, scale=p[6]) for i in k]
    X = [tf(mat(b) @ C, q) for b, q in zip(poses, raw)]
    T = [cKDTree(x) if o else None for x, o in zip(X, ok)]
    rng, R = np.random.default_rng(rng_seed), []
    use = np.flatnonzero(ok)
    for _ in range(5000):
        i = rng.choice(use)
        a = rng.integers(len(raw[i]))
        z = raw[i][a, 2]
        nb = X[i][T[i].query_ball_point(X[i][a], .12)]
        if len(nb) < 25:
            continue
        c0 = nb.mean(0)
        w, v = np.linalg.eigh(np.cov((nb - c0).T))
        w = np.maximum(w, 0)
        if w[1] < 3 * w[0]:
            continue
        n, offs = v[:, 0], []
        for j in use:
            if j == i:
                continue
            q = X[j][T[j].query_ball_point(c0, .30)] - c0
            h = q @ n
            q = h[np.linalg.norm(q - h[:, None] * n, axis=1) < .08] if len(q) else h
            if len(q) >= 10:
                offs.append(np.median(q))
        if len(offs) >= 5:
            f = 1.4826 * np.median(abs(np.array(offs) - np.median(offs)))
            R.append((z, math.sqrt(w[0]), f, math.hypot(math.sqrt(w[0]), f)))
    R = np.array(R)
    for lo, hi in ((.4, 2), (2, 4), (4, 6.5)):
        q = R[(R[:, 0] >= lo) & (R[:, 0] < hi)]
        print("    %.1f-%.1f m: n %4d | one frame %5.1f | between frames %5.1f | total %5.1f mm" % (
            lo, hi, len(q), *(1e3 * np.median(q[:, 1:], 0) if len(q) else (0, 0, 0))))


def use_calibration():
    """every estimator gets the fitted depth scale and camera tilt (fitted on this same recording, with the OptiTrack)"""
    global MM, TBO
    p = np.load(W + "/out/calib.npy")
    TBO, MM = cam(p), MM * p[6]


def evaluate(d, seq, only=None):
    p, k = np.load(W + "/out/calib.npy"), np.array([d.order[n] for n in d.kf])
    tr, ok = d.base(k, p)
    E = {"dr": d.dr[k]}
    for n in [x + c for c in ("", "_cal") for x in ("node", "skip", "dense", "graph", "truth_ba", "rtab_odom", "rtab")]:
        try:
            E[n] = np.load(f"{W}/out/{seq}_{n}.npy")
            E[n] = E[n][d.kf] if len(E[n]) == len(d.order) else E[n]
        except FileNotFoundError:
            pass
    for n, e in E.items():
        if seq != "whole":
            c = rel(e[0], e[-1]) - rel(tr[0], tr[-1])
            print("%-9s closure %5.1f cm %5.2f deg" % (n, 100 * math.hypot(c[0], c[1]), abs(math.degrees(wrap(c[2])))))
            continue
        a, b = e[ok, :2], tr[ok, :2]                      # best rigid fit in the plane, no scale
        ca, cb = a.mean(0), b.mean(0)
        H = (a - ca).T @ (b - cb)
        th = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
        R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
        er = 100 * np.linalg.norm((a - ca) @ R.T + cb - b, axis=1)
        s, y = d.s[k][ok], np.degrees(wrap(e[ok, 2] + th - tr[ok, 2]))
        y -= np.median(y)
        c = rel(e[0], e[-1]) - rel(tr[0], tr[-1])
        print("%-9s pos rms %5.1f max %5.1f cm | before the person %4.1f, after %5.1f | yaw rms %5.2f max %5.2f deg | end %5.1f cm %5.2f deg" % (
            n, np.sqrt(np.mean(er ** 2)), er.max(), np.sqrt(np.mean(er[s < 29.5] ** 2)), np.sqrt(np.mean(er[s > 42] ** 2)),
            np.sqrt(np.mean(y ** 2)), abs(y).max(), 100 * math.hypot(c[0], c[1]), abs(math.degrees(wrap(c[2])))), flush=True)
    if seq == "whole" and only is not None:
        print("\nblur: patches of surfaces, medians")
        st = np.flatnonzero((d.s > 4) & (d.s < 12))[::6]
        if "still" in only:
            print("  robot still, 8 s (camera alone, no pose involved)")
            blur(d, np.zeros((len(st), 3)), p, frames=st)
        for n, e in [("truth", tr), *E.items()]:
            if n not in only:
                continue
            print("  map with the poses of", n, flush=True)
            blur(d, e, p)


def camera(d):
    """quantization step against range, and apparent width of the near tripod leg"""
    u = np.unique(np.asarray(d.D[::20]))
    for z in (1000, 2000, 3000, 4000, 5000, 6000):
        q = u[(u > z * .94) & (u < z * 1.06)]
        print(z, "mm: step %.0f mm, one pixel %.1f mm, point spacing at stride 8 %.0f mm" % (np.median(np.diff(q)), z / d.K[0], 8 * z / d.K[0]))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("what")
    ap.add_argument("--seq", default="whole")
    ap.add_argument("--max", type=int, default=0, help="smoke test: only the first frames")
    ap.add_argument("--cal", action="store_true", help="use the fitted depth scale and camera tilt")
    ap.add_argument("--only", help="eval: comma list of maps whose blur is measured")
    a = ap.parse_args()
    d = Data(a.seq)
    if a.cal:
        use_calibration()
    if a.max:
        d.order = d.order[:a.max]
        d.kf = np.unique(np.r_[d.kf[d.kf < a.max], a.max - 1])
    print(a.what, a.seq, "frames", len(d.order), "keyframes", len(d.kf), flush=True)
    if a.what in ("calib", "camera"):
        dict(calib=calib, camera=camera)[a.what](d)
    elif a.what == "eval":
        evaluate(d, a.seq, a.only and a.only.split(","))
    else:
        if a.what in ("node", "skip"):
            r = node(d, a.what)
        elif a.what == "dense":
            r = dense(d)
        else:
            k = np.array([d.order[n] for n in d.kf])
            s = d.dr[k]
            if a.what == "truth_ba":
                p = np.load(W + "/out/calib.npy")
                s = d.base(k, p)[0]
            r = graph(d, s)
        if not a.max:
            np.save(f"{W}/out/{a.seq}_{a.what}{'_cal' * a.cal}.npy", r)
    print("DONE", a.what, a.seq, flush=True)
