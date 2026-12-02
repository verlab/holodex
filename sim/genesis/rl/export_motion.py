#!/usr/bin/env python3
"""Export the motion encoder for the Orange Pi NPU and measure what INT8 costs.

  * ONNX: MotionEncoder alone, (1, 4, H, W) -> (1, 128) token, opset 13, static shapes, BatchNorm folded (eval
    mode). The token projection and the twist head stay on the CPU.
  * INT8 sanity check (--data): post-training quantization with torch.ao (FX, per-tensor qnnpack-style observers:
    closer to what a Vivante toolchain does than per-channel), calibrated on training pairs, then the twist RMSE of
    FP32 vs INT8 on the held-out pairs. Motion needs sub-pixel precision, so this number decides whether the NPU
    path is viable or needs QAT / a higher-precision first layer.

  python sim/genesis/rl/export_motion.py --ckpt runs/motion/last.pt --onnx runs/motion/encoder.onnx --data runs/motion_data
"""
import argparse
import copy
import os
import sys

import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from depth_env import DepthCfg  # noqa: E402
from train_motion import Shards, evaluate, fmt, load_motion, prep  # noqa: E402


def export_onnx(enc, res, path):
    w, h = res
    torch.onnx.export(enc, torch.zeros(1, 4, h, w), path, input_names=["pair"], output_names=["token"],
                      opset_version=13, dynamo=False, do_constant_folding=True)


def quantize_int8(net, sh, dcfg, n_calib=2048):
    from torch.ao.quantization import QConfig, QConfigMapping
    from torch.ao.quantization.observer import HistogramObserver, MinMaxObserver
    from torch.ao.quantization.quantize_fx import convert_fx, prepare_fx
    torch.backends.quantized.engine = torch.backends.quantized.supported_engines[-1]
    qc = QConfig(activation=HistogramObserver.with_args(reduce_range=False),
                 weight=MinMaxObserver.with_args(dtype=torch.qint8, qscheme=torch.per_tensor_symmetric))
    rows = sh.idx[~sh.val][torch.randperm(int((~sh.val).sum()))[:n_calib]]
    x0 = prep(sh, rows[:8], dcfg, "cpu")[0]
    q = prepare_fx(copy.deepcopy(net.enc).eval(), QConfigMapping().set_global(qc), (x0,))
    with torch.no_grad():
        for b in rows.split(256):
            q(prep(sh, b, dcfg, "cpu")[0])
    return convert_fx(q)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", required=True)
    ap.add_argument("--onnx", default="")
    ap.add_argument("--data", default="", help="shards for the INT8 check (val = held-out envs)")
    ap.add_argument("--eval-n", type=int, default=5000)
    a = ap.parse_args()
    net, ck = load_motion(a.ckpt, "cpu")
    if a.onnx:
        export_onnx(net.enc, ck["res"], a.onnx)
        print(f"wrote {a.onnx} ({os.path.getsize(a.onnx) / 1e6:.1f} MB)")
    if a.data:
        sh = Shards(a.data, ck["gap"])
        dcfg = DepthCfg(**{k: v for k, v in ck["dcfg"].items() if k in DepthCfg.__dataclass_fields__})
        qenc = quantize_int8(net, sh, dcfg)
        torch.manual_seed(0)
        fp = evaluate(net, sh, dcfg, "cpu", max_n=a.eval_n)
        torch.manual_seed(0)                            # same sensor noise draw for both
        q = evaluate(net, sh, dcfg, "cpu", max_n=a.eval_n, fn=lambda x: net.head(qenc(x)).chunk(2, -1)[0])
        x = prep(sh, sh.idx[sh.val][:256], dcfg, "cpu")[0]
        with torch.no_grad():
            t, tq = net.enc(x), qenc(x)
        print(f"FP32 RMSE vx vy wz: {fmt(fp)}\nINT8 RMSE vx vy wz: {fmt(q)}\n"
              f"token |INT8 - FP32| / |FP32| = {((tq - t).norm() / t.norm()).item():.4f}")


if __name__ == "__main__":
    main()
