#!/usr/bin/env python3
"""Export the distilled students to ONNX (opset 17) for batch-1 CPU inference on the robot, one control step at a time,
and check the exported graphs against PyTorch (max abs diff, onnxruntime on the host CPU).

Graphs written per checkpoint (into --out/<run>/):
  * mlp, tf:  policy.onnx      win (1, H, n_obs) oldest first -> action (1, 4). tf re-runs causal attention over the
              whole window every step (no KV cache): that is what is deployed today, so that is what is timed.
  * gru:      policy.onnx      as above, the training semantics (GRU from a zero state over the last H steps).
              gru_step.onnx    obs (1, n_obs), h (1, 1, d) -> action, h': the streaming form, state carried. Same
              answer as the window form for the first H steps from h = 0; after that the carried state sees more
              than H steps of history, which the student never saw in training.
  * tfd:      policy.onnx      win (1, H, 21 + 128 + 1) -> action; [obs, motion token, frame age bucket] per step.
              motion.onnx      cur, prev (1, 96, 128) depth [m, 0 = invalid] -> token (1, 128): the inverse-depth/mask
              input (train_motion.enc_input) and the CNN, run once per delivered depth frame (every 3rd step).

No Genesis needed: holodex_env / depth_env are stubbed, only the nn modules are built.

  ~/venvs/holodex-genesis/bin/python sim/genesis/rl/bench_onboard/export_students.py --runs ckpt/* --out onnx
"""
import argparse
import json
import os
import sys
import types

import numpy as np
import torch

RL = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RL)
for name in ("holodex_env", "depth_env", "genesis"):        # nn modules only; these pull in the simulator
    m = types.ModuleType(name)
    m.PRIV, m.EnvCfg, m.HolodexEnv, m.SCENES, m.DepthCfg, m.sensor_model = {}, object, object, (), object, None
    sys.modules.setdefault(name, m)
from train_motion import MotionNet, enc_input  # noqa: E402
from train_student import MAX_AGE, TOKEN, Student  # noqa: E402


class GruStep(torch.nn.Module):
    def __init__(self, st):
        super().__init__()
        self.st = st

    def forward(self, obs, h):
        z, h = self.st.gru(self.st.norm(obs)[:, None], h)
        return self.st.head(z[:, -1]), h


class Motion(torch.nn.Module):
    def __init__(self, net, range_min):
        super().__init__()
        self.enc, self.range_min = net.enc, range_min

    def forward(self, cur, prev):
        return self.enc(enc_input(cur, prev, self.range_min))


def export(model, args, path, inp, out):
    torch.onnx.export(model, args, path, input_names=inp, output_names=out, opset_version=17, dynamo=False,
                      do_constant_folding=True)


def ort_run(path, feeds):
    import onnxruntime as ort
    so = ort.SessionOptions()
    so.intra_op_num_threads = 1
    s = ort.InferenceSession(path, so, providers=["CPUExecutionProvider"])
    return s.run(None, feeds)


def depth_pair(g, h=96, w=128):
    d = torch.rand(2, 1, h, w, generator=g) * 7.4 + 0.6
    d[torch.rand(d.shape, generator=g) < 0.05] = 0.0                # invalid pixels
    return d[0], d[1]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", nargs="+", required=True, help="run dirs holding last.pt")
    ap.add_argument("--out", required=True)
    ap.add_argument("--n-check", type=int, default=200, help="random inputs compared per graph")
    a = ap.parse_args()
    torch.set_grad_enabled(False)
    torch.backends.mha.set_fastpath_enabled(False)     # the fused encoder-layer kernel has no ONNX export
    g = torch.Generator().manual_seed(0)
    report = {}
    for run in a.runs:
        name = os.path.basename(os.path.normpath(run))
        ck = torch.load(os.path.join(run, "last.pt"), map_location="cpu", weights_only=False)
        st = Student(ck["arch"], ck["n_obs"], ck["n_act"], ck["hist"]).eval()
        st.load_state_dict(ck["model"])
        H, n = ck["hist"], ck["n_obs"]
        n_in = n + TOKEN + 1 if ck["arch"] == "tfd" else n
        od = os.path.join(a.out, name)
        os.makedirs(od, exist_ok=True)
        meta = dict(arch=ck["arch"], hist=H, n_obs=n, n_in=n_in, n_act=ck["n_act"],
                    params=sum(p.numel() for p in st.parameters()))

        def win():
            w = torch.randn(1, H, n_in, generator=g) * 2.0
            if ck["arch"] == "tfd":
                w[..., n:-1] = torch.randn(1, H, TOKEN, generator=g)
                w[..., -1] = torch.randint(0, MAX_AGE + 1, (1, H), generator=g).float()
            return w

        p = os.path.join(od, "policy.onnx")
        export(st, (win(),), p, ["win"], ["action"])
        diffs = []
        for _ in range(a.n_check):
            w = win()
            diffs.append(float(np.abs(ort_run(p, {"win": w.numpy()})[0] - st(w).numpy()).max()))
        meta["policy_maxdiff"] = max(diffs)

        if ck["arch"] == "gru":
            d = st.gru.hidden_size
            gs = GruStep(st).eval()
            p = os.path.join(od, "gru_step.onnx")
            export(gs, (torch.zeros(1, n), torch.zeros(1, 1, d)), p, ["obs", "h"], ["action", "h_out"])
            meta["d"] = d
            # exported step vs PyTorch step, state carried in both; and the stream vs the window (training) form,
            # equal for the first H steps from h = 0, different after
            seq = torch.randn(1, 3 * H, n, generator=g) * 2.0
            h, hh, step_vs_torch, step_vs_win = np.zeros((1, 1, d), np.float32), torch.zeros(1, 1, d), [], []
            for t in range(seq.shape[1]):
                act, h = ort_run(p, {"obs": seq[:, t].numpy(), "h": h})
                ref, hh = gs(seq[:, t], hh)
                step_vs_torch.append(float(np.abs(act - ref.numpy()).max()))
                w = seq[:, max(0, t - H + 1):t + 1]              # unpadded while t < H: same steps as the stream
                step_vs_win.append(float(np.abs(act - st(w).numpy()).max()))
            meta["gru_step_maxdiff"] = max(step_vs_torch)
            meta["gru_stream_vs_window_first_H"] = max(step_vs_win[:H])
            meta["gru_stream_vs_window_after_H"] = max(step_vs_win[H:])

        if ck["arch"] == "tfd":
            m = ck["motion"]
            net = MotionNet(tuple(m["res"]), m.get("s2d", 0), m.get("prior", False)).eval()
            net.load_state_dict(m["model"])
            rmin = m["dcfg"]["range"][0]
            mo = Motion(net, rmin).eval()
            wd, ht = m["res"]
            p = os.path.join(od, "motion.onnx")
            export(mo, depth_pair(g, ht, wd), p, ["cur", "prev"], ["token"])
            diffs = []
            for _ in range(max(20, a.n_check // 10)):
                c, q = depth_pair(g, ht, wd)
                ref = net(enc_input(c, q, rmin))[0]           # what DepthFeat computes
                diffs.append(float(np.abs(ort_run(p, {"cur": c.numpy(), "prev": q.numpy()})[0] - ref.numpy()).max()))
            meta.update(motion_maxdiff=max(diffs), depth_res=[ht, wd], every=m["every"],
                        motion_params=sum(p.numel() for p in net.enc.parameters()))
        report[name] = meta
        print(name, json.dumps(meta))
    with open(os.path.join(a.out, "export_report.json"), "w") as f:
        json.dump(report, f, indent=1)


if __name__ == "__main__":
    main()
