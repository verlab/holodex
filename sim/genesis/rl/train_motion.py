#!/usr/bin/env python3
"""Stage 1 of student D: a CNN that sees two depth frames and estimates the body motion between them.

Input: the pair (newest, pair_gap captures earlier) as 4 channels, inverse depth range_min/d and validity mask of each
(inverse depth: near structure, where parallax is, gets the resolution; invalid = 0). Output: a 128-d motion token for
the student and a head with the interval-mean body twist (vx, vy, wz) and its log-variance (Gaussian NLL).

Deploy target: the Orange Pi 4 Pro NPU (Vivante-class), so MotionEncoder is only Conv3x3 + BatchNorm (folds) + ReLU,
stride-2 downsampling, a static flatten and Linear, static shapes, and exports alone to ONNX (export_motion.py).
The token projection onwards may run on the CPU.

Training reads the clean-depth shards of gen_motion_data.py and applies the sensor model on the fly (fresh noise
every epoch). Validation holds out the envs with index % 8 == 0, and reports RMSE per axis, by scene type and by
camera tilt; strafe vy is the number to watch.

  python sim/genesis/rl/train_motion.py --data runs/motion_data --out runs/motion --epochs 20 --device cuda
"""
import argparse
import glob
import math
import os
import sys
import time
from concurrent.futures import ThreadPoolExecutor

import torch
import torch.nn as nn

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from depth_env import SCENES, DepthCfg, sensor_model  # noqa: E402

TOKEN = 128


def cbr(i, o, s):
    return [nn.Conv2d(i, o, 3, s, 1, bias=False), nn.BatchNorm2d(o), nn.ReLU(inplace=True)]


def space_to_depth(c, k):
    """XFeat-style lossless downsampling: each k x k block becomes k*k channels (sub-pixel position kept in the
    channels instead of dropped by a stride). Built as a frozen one-hot strided conv: plain Conv for the NPU."""
    conv = nn.Conv2d(c, c * k * k, k, k, bias=False)
    w = torch.zeros(c * k * k, c, k, k)
    for ci in range(c):
        for i in range(k):
            for j in range(k):
                w[ci * k * k + i * k + j, ci, i, j] = 1.0
    conv.weight.data.copy_(w)
    conv.weight.requires_grad_(False)
    return conv


class MotionEncoder(nn.Module):
    """(B, 4, H, W) -> (B, TOKEN). NPU part: 5 stride-2 stages, ~0.9 M params, ~0.1 GMAC at 128x96.
    s2d=k: stem = space-to-depth by k (k=4 replaces the first two stride-2 stages), the rest unchanged."""

    def __init__(self, res=(128, 96), s2d=0):
        super().__init__()
        w, h = res
        if s2d:
            assert s2d == 4, "s2d 4 replaces exactly two stride-2 stages"
            self.conv = nn.Sequential(space_to_depth(4, 4), *cbr(64, 64, 1), *cbr(64, 64, 1),
                                      *cbr(64, 128, 2), *cbr(128, 128, 2), *cbr(128, 128, 2))
        else:
            self.conv = nn.Sequential(*cbr(4, 32, 2), *cbr(32, 32, 1), *cbr(32, 64, 2), *cbr(64, 64, 1),
                                      *cbr(64, 128, 2), *cbr(128, 128, 2), *cbr(128, 128, 2))
        n = self.conv(torch.zeros(1, 4, h, w)).numel()      # flatten keeps where things are: motion is spatial
        self.fc = nn.Sequential(nn.Flatten(), nn.Linear(n, 256), nn.ReLU(inplace=True), nn.Linear(256, TOKEN))

    def forward(self, x):
        return self.fc(self.conv(x))


N_PRIOR = 7   # interval mean of gyro (3) and wheel speeds / 10 (4), from the proprio obs window (CPU side)


def proprio_prior(obs_win, steps):
    """(B, T, num_obs) obs window ending at the newest frame -> (B, 7): mean of the last `steps` gyro and wheel
    speeds, what the IMU and encoders say about the same interval (the CNN then refines it)."""
    w = obs_win[:, -steps:].float()
    return torch.cat([w[..., 3:6].mean(1), w[..., 12:16].mean(1) / 10.0], -1)


class MotionNet(nn.Module):
    """prior=True: the twist head also sees the proprio prior (IMU + wheels over the pair interval); the token
    stays vision-only (the student sees the raw obs anyway)."""

    def __init__(self, res=(128, 96), s2d=0, prior=False):
        super().__init__()
        self.enc = MotionEncoder(res, s2d)
        self.n_prior = N_PRIOR if prior else 0
        self.head = nn.Sequential(nn.Linear(TOKEN + self.n_prior, 128), nn.ReLU(), nn.Linear(128, 64), nn.ReLU(),
                                  nn.Linear(64, 6))

    def twist(self, tok, prior=None):
        if self.n_prior:
            prior = torch.zeros(len(tok), self.n_prior, device=tok.device) if prior is None else prior
            tok = torch.cat([tok, prior], -1)
        mu, logvar = self.head(torch.relu(tok)).chunk(2, -1)
        return mu, logvar.clamp(-12.0, 4.0)

    def forward(self, x, prior=None):
        # shortcut: train_student (tfd aux loss) passes no prior -> zeros; wire the obs window in when D uses it
        tok = self.enc(x)
        return (tok, *self.twist(tok, prior))


def enc_input(cur, prev, range_min):
    """Depth pair (B, H, W) [m, 0 = invalid] -> (B, 4, H, W): inverse depth and mask of each frame."""
    out = []
    for d in (cur, prev):
        d = d.float()
        m = d > 0
        out += [torch.where(m, range_min / d.clamp(min=1e-3), torch.zeros_like(d)), m.float()]
    return torch.stack(out, 1)


def nll(mu, logvar, y):
    return 0.5 * (logvar + (y - mu) ** 2 * torch.exp(-logvar)).mean()


def load_motion(path, device):
    ck = torch.load(path, map_location=device)
    net = MotionNet(tuple(ck["res"]), ck.get("s2d", 0), ck.get("prior", False)).to(device)
    net.load_state_dict(ck["model"])
    return net.eval(), ck


# ------------------------------------------------------------------ data
class Shards:
    """Clean depth sequences from gen_motion_data.py; samples are (shard, t, env) whose pair stays in one episode."""

    def __init__(self, path, gap):
        files = sorted(glob.glob(os.path.join(path, "shard_*.pt")))
        assert files, f"no shards in {path}"
        self.s = [torch.load(f, mmap=True) for f in files]  # mmap: the PC has 16 GB
        m = self.s[0]["meta"]
        self.every, self.res, self.gap = m["every"], tuple(m["res"]), gap
        self.range_min = m["dcfg"]["range"][0]
        idx = []
        for i, s in enumerate(self.s):
            ep = s["ep"]
            ok = (ep[gap:] == ep[:-gap]) & (ep[:-gap] >= 0)
            t, n = ok.nonzero(as_tuple=True)
            idx.append(torch.stack([torch.full_like(t, i), t + gap, n], 1))
        self.idx = torch.cat(idx)
        self.val = self.idx[:, 2] % 8 == 0

    def batch(self, rows):
        cur, prev, lab, scene, pitch, prior = [], [], [], [], [], []
        for i in rows[:, 0].unique().tolist():
            r = rows[rows[:, 0] == i]
            s, t, n = self.s[i], r[:, 1], r[:, 2]
            cur.append(s["depth"][t, n])
            prev.append(s["depth"][t - self.gap, n])
            lab.append((s["cum"][t, n] - s["cum"][t - self.gap, n]) / (self.gap * self.every))
            scene.append(s["scene"][t, n])
            pitch.append(s["pitch"][t, n])
            prior.append(proprio_prior(s["obs"][t, n], self.gap * self.every))
        return [torch.cat(x) for x in (cur, prev, lab, scene, pitch, prior)]


def prefetch(sh, batches, pin):
    """Yields (rows, sh.batch(rows)), gathering the next batch on a CPU thread while the GPU works on this one."""
    get = (lambda b: [x.pin_memory() for x in sh.batch(b)]) if pin else sh.batch
    with ThreadPoolExecutor(1) as ex:
        fut = ex.submit(get, batches[0])
        for i, b in enumerate(batches):
            data = fut.result()
            if i + 1 < len(batches):
                fut = ex.submit(get, batches[i + 1])
            yield b, data


BLIND = False   # --blind: zero the image, so the net has only the IMU + wheel prior (floor for the ablation)


def prep(sh, rows, dcfg, dev, flip=False, data=None):
    """data: sh.batch(rows) already gathered (prefetch)."""
    cur, prev, y, scene, pitch, prior = sh.batch(rows) if data is None else data
    cur, prev, y = sensor_model(cur.to(dev).float(), dcfg), sensor_model(prev.to(dev).float(), dcfg), y.to(dev)
    prior = prior.to(dev)
    if flip:   # mirror left-right: camera on the symmetry plane, so vy and wz flip sign
        f = torch.rand(len(y), device=dev) < 0.5
        cur, prev = torch.where(f[:, None, None], cur.flip(-1), cur), torch.where(f[:, None, None], prev.flip(-1), prev)
        y = torch.where(f[:, None], y * torch.tensor([1.0, -1.0, -1.0], device=dev), y)
        # prior under the mirror: gyro x, z flip; left/right wheels swap (FL, FR, RL, RR -> FR, FL, RR, RL)
        pm = torch.cat([prior[:, :3] * torch.tensor([-1.0, 1.0, -1.0], device=dev), prior[:, [4, 3, 6, 5]]], -1)
        prior = torch.where(f[:, None], pm, prior)
    x = enc_input(cur, prev, dcfg.range[0])
    return (x * 0 if BLIND else x), y, scene, pitch, prior


@torch.no_grad()
def evaluate(net, sh, dcfg, dev, bs=512, max_n=20000, fn=None):
    """RMSE per axis on held-out envs, overall / by scene / by tilt. fn: a replacement forward (INT8 check)."""
    fn = fn or (lambda x, p: net(x, p)[1])
    rows = sh.idx[sh.val][:max_n]
    err, ys, sc, pt = [], [], [], []
    for b in rows.split(bs):
        x, y, scene, pitch, prior = prep(sh, b, dcfg, dev)
        err.append((fn(x, prior) - y).cpu())
        ys.append(y.cpu()), sc.append(scene), pt.append(pitch)
    err, ys, sc, pt = torch.cat(err), torch.cat(ys), torch.cat(sc), torch.cat(pt)
    rms = lambda e: e.pow(2).mean(0).sqrt().tolist()   # noqa: E731
    res = dict(all=rms(err), label_std=ys.std(0).tolist())
    for i, name in enumerate(SCENES):
        if (sc == i).any():
            res[name] = rms(err[sc == i])
    deg = (pt * 180 / math.pi).round()
    if len(deg.unique()) > 1:   # tilt varies: bin by 5 deg
        for b in (deg / 5).round().unique().tolist():
            res[f"tilt{int(b * 5)}"] = rms(err[(deg / 5).round() == b])
    return res


def bench(n, train, bs, dev, fns):
    """Samples/s and CPU cores busy (process CPU time / wall) of each stage over n batches. fns: batches -> generator
    of per-batch results (consumed one at a time, nothing kept)."""
    sync = torch.cuda.synchronize if dev.type == "cuda" else (lambda: None)
    for name, fn in fns.items():
        bat = train[torch.randperm(len(train))[:(n + 1) * bs]].split(bs)
        for _ in fn(bat[:1]):
            sync()
        t, c = time.perf_counter(), time.process_time()
        for _ in fn(bat[1:]):
            pass
        sync()
        t, c = time.perf_counter() - t, time.process_time() - c
        print(f"bench {name}: {n * bs / t:,.0f} samples/s, {t / n * 1e3:.1f} ms/batch, {c / t:.1f} CPU cores",
              flush=True)


def fmt(res):
    return " | ".join(f"{k} " + " ".join(f"{v:.3f}" for v in vals) for k, vals in res.items())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--device", default="cpu")
    ap.add_argument("--gap", type=int, default=2, help="captures between the frames of a pair (2 x 60 ms)")
    ap.add_argument("--epochs", type=int, default=20)
    ap.add_argument("--iters", type=int, default=0, help="stop after this many steps (smoke tests)")
    ap.add_argument("--bs", type=int, default=256)
    ap.add_argument("--lr", type=float, default=1e-3)
    ap.add_argument("--eval-n", type=int, default=20000)
    ap.add_argument("--s2d", type=int, default=0, help="4 = XFeat-like space-to-depth stem")
    ap.add_argument("--prior", action="store_true", help="twist head also gets the IMU + wheel prior")
    ap.add_argument("--blind", action="store_true", help="zero the image input (prior-only baseline)")
    ap.add_argument("--resume", action="store_true", help="continue from OUT/last.pt (model, optimizer, schedule)")
    ap.add_argument("--bench", type=int, default=0, help="time N batches of the data path and of the train step, exit")
    a = ap.parse_args()
    global BLIND
    BLIND = a.blind
    os.makedirs(a.out, exist_ok=True)
    dev = torch.device(a.device)
    if dev.type == "cuda":
        # the CPU only gathers fp16 rows: 4 threads gather ~5 ms/batch; all 20 OpenMP threads next to a busy core
        # (Genesis on the same box) stall each other at the barriers (~550 ms/batch, every core at 100%)
        torch.set_num_threads(min(4, torch.get_num_threads()))
    sh = Shards(a.data, a.gap)
    dcfg = DepthCfg(**{k: v for k, v in sh.s[0]["meta"]["dcfg"].items() if k in DepthCfg.__dataclass_fields__})
    net = MotionNet(sh.res, a.s2d, a.prior).to(dev)
    print(f"motion net: {sum(p.numel() for p in net.enc.parameters()):,} encoder params, res {sh.res}, "
          f"{len(sh.idx):,} pairs ({int(sh.val.sum()):,} val), interval {a.gap * sh.every} control steps")
    opt = torch.optim.AdamW(net.parameters(), lr=a.lr, weight_decay=1e-4)
    train = sh.idx[~sh.val]
    steps = max(1, len(train) // a.bs) * a.epochs if not a.iters else a.iters
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, a.lr, total_steps=steps)
    it, ep0 = 0, 0
    path = os.path.join(a.out, "last.pt")
    if a.resume and os.path.exists(path):
        ck = torch.load(path, map_location=dev)
        net.load_state_dict(ck["model"]), opt.load_state_dict(ck["opt"]), sched.load_state_dict(ck["sched"])
        it, ep0 = ck["it"], ck["epoch"] + 1
        print(f"resumed {path} after epoch {ck['epoch']} (it {it})", flush=True)

    def step(b, data=None):
        x, y, _, _, prior = prep(sh, b, dcfg, dev, flip=True, data=data)
        _, mu, lv = net(x, prior)
        loss = nll(mu, lv, y)
        opt.zero_grad()
        loss.backward()
        nn.utils.clip_grad_norm_(net.parameters(), 1.0)
        opt.step()
        sched.step()
        return loss

    pin = dev.type == "cuda"
    if a.bench:
        net.train()
        pf = lambda bat: prefetch(sh, bat, pin)   # noqa: E731
        return bench(a.bench, train, a.bs, dev, dict(
            batch=lambda bat: (sh.batch(b) for b in bat),
            prep_serial=lambda bat: (prep(sh, b, dcfg, dev, flip=True) for b in bat),
            prep_prefetch=lambda bat: (prep(sh, b, dcfg, dev, flip=True, data=d) for b, d in pf(bat)),
            step_serial=lambda bat: (step(b) for b in bat),
            step_prefetch=lambda bat: (step(b, d) for b, d in pf(bat))))
    for ep in range(ep0, a.epochs):
        net.train()
        for b, d in prefetch(sh, train[torch.randperm(len(train))].split(a.bs), pin):
            loss = step(b, d)
            it += 1
            if it % 200 == 0:
                print(f"it {it} loss {loss.item():.3f}", flush=True)
            if it >= steps:
                break
        net.eval()
        res = evaluate(net, sh, dcfg, dev, max_n=a.eval_n)
        print(f"epoch {ep} RMSE vx vy wz: {fmt(res)}", flush=True)
        torch.save(dict(model=net.state_dict(), opt=opt.state_dict(), sched=sched.state_dict(), epoch=ep, it=it, s2d=a.s2d, prior=a.prior,
                        res=sh.res, gap=a.gap, every=sh.every, dcfg=sh.s[0]["meta"]["dcfg"],
                        eval=res), os.path.join(a.out, "last.pt"))
        if it >= steps:
            break


if __name__ == "__main__":
    main()
