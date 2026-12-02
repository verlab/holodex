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

import torch
import torch.nn as nn

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from depth_env import SCENES, DepthCfg, sensor_model  # noqa: E402

TOKEN = 128


def cbr(i, o, s):
    return [nn.Conv2d(i, o, 3, s, 1, bias=False), nn.BatchNorm2d(o), nn.ReLU(inplace=True)]


class MotionEncoder(nn.Module):
    """(B, 4, H, W) -> (B, TOKEN). NPU part: 5 stride-2 stages, ~0.9 M params, ~0.1 GMAC at 128x96."""

    def __init__(self, res=(128, 96)):
        super().__init__()
        w, h = res
        self.conv = nn.Sequential(*cbr(4, 32, 2), *cbr(32, 32, 1), *cbr(32, 64, 2), *cbr(64, 64, 1),
                                  *cbr(64, 128, 2), *cbr(128, 128, 2), *cbr(128, 128, 2))
        n = self.conv(torch.zeros(1, 4, h, w)).numel()      # flatten keeps where things are: motion is spatial
        self.fc = nn.Sequential(nn.Flatten(), nn.Linear(n, 256), nn.ReLU(inplace=True), nn.Linear(256, TOKEN))

    def forward(self, x):
        return self.fc(self.conv(x))


class MotionNet(nn.Module):
    def __init__(self, res=(128, 96)):
        super().__init__()
        self.enc = MotionEncoder(res)
        self.head = nn.Sequential(nn.ReLU(), nn.Linear(TOKEN, 64), nn.ReLU(), nn.Linear(64, 6))

    def forward(self, x):
        tok = self.enc(x)
        mu, logvar = self.head(tok).chunk(2, -1)
        return tok, mu, logvar.clamp(-12.0, 4.0)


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
    net = MotionNet(tuple(ck["res"])).to(device)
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
        cur, prev, lab, scene, pitch = [], [], [], [], []
        for i in rows[:, 0].unique().tolist():
            r = rows[rows[:, 0] == i]
            s, t, n = self.s[i], r[:, 1], r[:, 2]
            cur.append(s["depth"][t, n])
            prev.append(s["depth"][t - self.gap, n])
            lab.append((s["cum"][t, n] - s["cum"][t - self.gap, n]) / (self.gap * self.every))
            scene.append(s["scene"][t, n])
            pitch.append(s["pitch"][t, n])
        return [torch.cat(x) for x in (cur, prev, lab, scene, pitch)]


def prep(sh, rows, dcfg, dev, flip=False):
    cur, prev, y, scene, pitch = sh.batch(rows)
    cur, prev, y = sensor_model(cur.to(dev).float(), dcfg), sensor_model(prev.to(dev).float(), dcfg), y.to(dev)
    if flip:   # mirror left-right: camera on the symmetry plane, so vy and wz flip sign
        f = torch.rand(len(y), device=dev) < 0.5
        cur, prev = torch.where(f[:, None, None], cur.flip(-1), cur), torch.where(f[:, None, None], prev.flip(-1), prev)
        y = torch.where(f[:, None], y * torch.tensor([1.0, -1.0, -1.0], device=dev), y)
    return enc_input(cur, prev, dcfg.range[0]), y, scene, pitch


@torch.no_grad()
def evaluate(net, sh, dcfg, dev, bs=512, max_n=20000, fn=None):
    """RMSE per axis on held-out envs, overall / by scene / by tilt. fn: a replacement forward (INT8 check)."""
    fn = fn or (lambda x: net(x)[1])
    rows = sh.idx[sh.val][:max_n]
    err, ys, sc, pt = [], [], [], []
    for b in rows.split(bs):
        x, y, scene, pitch = prep(sh, b, dcfg, dev)
        err.append((fn(x) - y).cpu())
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
    ap.add_argument("--resume", action="store_true", help="continue from OUT/last.pt (model, optimizer, schedule)")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    dev = torch.device(a.device)
    sh = Shards(a.data, a.gap)
    dcfg = DepthCfg(**{k: v for k, v in sh.s[0]["meta"]["dcfg"].items() if k in DepthCfg.__dataclass_fields__})
    net = MotionNet(sh.res).to(dev)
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
    for ep in range(ep0, a.epochs):
        net.train()
        for b in train[torch.randperm(len(train))].split(a.bs):
            x, y, *_ = prep(sh, b, dcfg, dev, flip=True)
            _, mu, lv = net(x)
            loss = nll(mu, lv, y)
            opt.zero_grad()
            loss.backward()
            nn.utils.clip_grad_norm_(net.parameters(), 1.0)
            opt.step()
            sched.step()
            it += 1
            if it % 200 == 0:
                print(f"it {it} loss {loss.item():.3f}", flush=True)
            if it >= steps:
                break
        net.eval()
        res = evaluate(net, sh, dcfg, dev, max_n=a.eval_n)
        print(f"epoch {ep} RMSE vx vy wz: {fmt(res)}", flush=True)
        torch.save(dict(model=net.state_dict(), opt=opt.state_dict(), sched=sched.state_dict(), epoch=ep, it=it,
                        res=sh.res, gap=a.gap, every=sh.every, dcfg=sh.s[0]["meta"]["dcfg"],
                        eval=res), os.path.join(a.out, "last.pt"))
        if it >= steps:
            break


if __name__ == "__main__":
    main()
