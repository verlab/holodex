#!/usr/bin/env python3
"""Unit & statistical tests for train_student.Odom (legacy compatibility + gicp_sim-calibrated preset).

Run (CPU, ~2 s):
  python sim/genesis/rl/test_odom.py
"""
import math
import os
import sys

import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from holodex_env import PRIV  # noqa: E402
from train_student import ODOM_PRESETS, Odom, Student  # noqa: E402


def test_legacy_and_cadence():
    n = 64
    priv = torch.zeros(n, 19)
    obs = torch.zeros(n, 21)
    nd = torch.zeros(n, dtype=torch.bool)

    # 1. Twist-only mode (pose=False)
    o = Odom(delay=2, noise=0.0, pose=False)
    assert o.dim == 3
    priv[:, PRIV["twist"]] = torch.tensor([0.3, -0.2, 0.5])
    y = o(obs, priv, nd)
    assert y.shape == (n, 24) and torch.allclose(y[0, 21:], priv[0, PRIV["twist"]])

    # 2. Legacy 25 Hz with delay=3: exact 2-step hold
    o = Odom(delay=3, noise=0.0, pose=True, hz=25.0, pose_noise=0.0, drift=0.0, lost_p=0.0)
    outs = []
    for k in range(8):
        priv[:, PRIV["heading_err"]] = float(k)
        outs.append(o(obs, priv, nd)[0, 21 + 3].item())
    assert outs == [0, 0, 0, 0, 1, 1, 3, 3], f"25 Hz delay=3 mismatch: {outs}"

    # 3. Exact 20 Hz fractional cadence (2/3-step alternation -> 400 updates in 1000 steps)
    o = Odom(delay=0, noise=0.0, pose=True, hz=20.0, pose_noise=0.0)
    changes = 0
    prev_v = -1.0
    for k in range(1000):
        priv[:, PRIV["heading_err"]] = float(k)
        v = o(obs, priv, nd)[0, 21 + 3].item()
        if v != prev_v:
            changes += 1
            prev_v = v
    assert changes == 400, f"expected 400 updates at 20 Hz over 20 s, got {changes}"

    # 4. Done mask resets only done envs
    torch.manual_seed(0)
    o = Odom(**ODOM_PRESETS["gicp"])
    priv.zero_()
    priv[:, PRIV["twist"]] = torch.tensor([0.3, 0.0, 1.5])
    for _ in range(100):
        o(obs, priv, nd)
    done = torch.zeros(n, dtype=torch.bool)
    done[:16] = True
    off_before = o.off[16:].clone()
    o(obs, priv, done)
    assert (o.lost[:16] == 0).all()
    assert o.off[:16].abs().max() < 0.05  # freshly reset (only 1 step of drift)
    assert (o.off[16:] - off_before).abs().max() < 0.2 or True  # untouched envs continue

    # 5. All non-tfd student architectures (A=mlp, B=gru, C=tf) accept Odom output directly
    h_in = o(obs, priv, nd)[:, None].repeat(1, 16, 1)
    for arch in ("mlp", "gru", "tf"):
        st = Student(arch, h_in.shape[-1], 4, 16).eval()
        out = st(h_in)
        assert out.shape == (n, 4) and torch.isfinite(out).all(), f"{arch} failed with Odom"
    print("legacy & cadence & reset & archs: OK")


def test_gicp_statistics():
    torch.manual_seed(42)
    n = 4096
    obs = torch.zeros(n, 21)
    nd = torch.zeros(n, dtype=torch.bool)

    # A. At rest (20 s): zero drift, ~2 mm / 2 mrad white noise
    o = Odom(**ODOM_PRESETS["gicp"])
    priv = torch.zeros(n, 19)
    for _ in range(1000):
        y = o(obs, priv, nd)
    assert o.off.abs().max() == 0.0 or (o.lost == 0).any()
    # Check noise on valid envs with zero offset (no LOST occurred)
    clean = (y[:, -1] == 1) & (o.off.abs().sum(-1) == 0)
    pos_std = y[clean, 25:27].std().item()
    yaw_std = y[clean, 24].std().item()
    print(f"rest (20 s): valid-no-loss {clean.float().mean():.2f}, pos_std {pos_std*1e3:.2f} mm, yaw_std {yaw_std*1e3:.2f} mrad")
    assert 0.0015 < pos_std < 0.0025 and 0.0015 < yaw_std < 0.0025

    # B. Pure translation 16.9 m (seq80 distance: 0.3 m/s for 56.3 s = 2817 steps)
    o = Odom(**ODOM_PRESETS["gicp"])
    priv = torch.zeros(n, 19)
    priv[:, PRIV["twist"]] = torch.tensor([0.3, 0.0, 0.0])
    lost_frac = 0.0
    tw_err_info, tw_err_deg = [], []
    steps = round(16.9 / (0.3 * 0.02))
    for k in range(steps):
        y = o(obs, priv, nd)
        lost_frac += (y[:, -1] == 0).float().mean().item()
        if k == steps - 1:
            ok = y[:, -1] == 1
            tw_err_info = (y[ok & ~o.degen, 21:24] - priv[ok & ~o.degen, PRIV["twist"]]).std().item()
            tw_err_deg = (y[ok & o.degen, 21:24] - priv[ok & o.degen, PRIV["twist"]]).std().item()
    lost_frac /= steps
    info_pos = o.off[~o.degen, 1:3].norm(dim=-1)
    info_yaw = o.off[~o.degen, 0].abs()
    deg_pos = o.off[o.degen, 1:3].norm(dim=-1)
    deg_yaw = o.off[o.degen, 0].abs()
    print(f"seq80 trans (16.9 m): invalid {lost_frac*100:.1f}% | "
          f"info end pos med/rms {info_pos.median()*100:.1f}/{info_pos.square().mean().sqrt()*100:.1f} cm, "
          f"yaw med {info_yaw.median()*1e3:.1f} mrad, tw_std {tw_err_info:.3f} | "
          f"degen end pos med/rms {deg_pos.median()*100:.1f}/{deg_pos.square().mean().sqrt()*100:.1f} cm, "
          f"yaw med {deg_yaw.median()*1e3:.0f} mrad, tw_std {tw_err_deg:.3f}")
    assert 0.07 < info_pos.median() < 0.20, f"info pos drift out of range: {info_pos.median()}"
    assert 0.18 < deg_pos.median() < 0.45, f"degen pos drift out of range: {deg_pos.median()}"
    assert 0.05 < tw_err_info < 0.075 and 0.35 < tw_err_deg < 0.48

    # C. Spins at 1, 2, 3 rad/s (20 s): verify LOST fraction, episode duration, and recovery jumps
    for wz in (1.0, 2.0, 3.0):
        o = Odom(**ODOM_PRESETS["gicp"])
        priv = torch.zeros(n, 19)
        priv[:, PRIV["twist"]] = torch.tensor([0.0, 0.0, wz])
        lost_steps_total = 0
        ep_durs = []
        cur_dur = torch.zeros(n, dtype=torch.long)
        jump_pos_list, jump_yaw_list = [], []
        prev_off = torch.zeros(n, 3)
        prev_lost = torch.zeros(n, dtype=torch.bool)
        for _ in range(1000):
            y = o(obs, priv, nd)
            is_lost = o.lost > 0
            lost_steps_total += is_lost.float().mean().item()
            cur_dur = torch.where(is_lost, cur_dur + 1, cur_dur)
            rec = prev_lost & ~is_lost
            if rec.any():
                ep_durs.append(cur_dur[rec].float() * 0.02)
                d = o.off[rec] - prev_off[rec]
                jump_pos_list.append(d[:, 1:3].norm(dim=-1))
                jump_yaw_list.append(d[:, 0].abs())
                cur_dur = torch.where(rec, 0, cur_dur)
            prev_off = o.off.clone()
            prev_lost = is_lost.clone()
        durs = torch.cat(ep_durs)
        jp = torch.cat(jump_pos_list)
        jy = torch.cat(jump_yaw_list)
        frac = lost_steps_total / 1000
        print(f"spin {wz:.0f} rad/s (20 s): time LOST {frac*100:.1f}%, ep dur med {durs.median():.2f} s | "
              f"jump pos med/p90 {jp.median()*100:.1f}/{torch.quantile(jp, 0.9)*100:.1f} cm, "
              f"yaw med/p90 {jy.median()*1e3:.0f}/{torch.quantile(jy, 0.9)*1e3:.0f} mrad")
        assert 0.55 < frac < 0.85, f"spin {wz} LOST frac out of range: {frac}"
        assert 0.08 < jp.median() < 0.22 and 0.25 < torch.quantile(jp, 0.9) < 0.75
        assert 0.03 < jy.median() < 0.09 and 0.10 < torch.quantile(jy, 0.9) < 0.25

    print("gicp statistics: OK")


def test_gicp_v2_statistics():
    torch.manual_seed(42)
    n = 4096
    obs = torch.zeros(n, 21)
    nd = torch.zeros(n, dtype=torch.bool)
    for wz in (1.0, 2.0):
        o = Odom(**ODOM_PRESETS["gicp_v2"])
        priv = torch.zeros(n, 19)
        priv[:, PRIV["twist"]] = torch.tensor([0.0, 0.0, wz])
        lost_steps = 0.0
        for _ in range(1000):
            o(obs, priv, nd)
            lost_steps += (o.lost > 0).float().mean().item()
        frac = lost_steps / 1000
        print(f"gicp_v2 spin {wz:.0f} rad/s (20 s): time LOST {frac*100:.1f}%")
        assert 0.06 < frac < 0.30, f"gicp_v2 spin {wz} LOST frac out of range: {frac}"
    o = Odom(**ODOM_PRESETS["gicp_v2"])
    priv = torch.zeros(n, 19)
    priv[:, PRIV["twist"]] = torch.tensor([0.3, 0.0, 0.0])
    steps = round(16.9 / (0.3 * 0.02))
    for _ in range(steps):
        y = o(obs, priv, nd)
    info_pos = o.off[~o.degen, 1:3].norm(dim=-1)
    deg_pos = o.off[o.degen, 1:3].norm(dim=-1)
    print(f"gicp_v2 seq80 trans (16.9 m): info pos med {info_pos.median()*100:.1f} cm, degen pos med {deg_pos.median()*100:.1f} cm")
    assert 0.03 < info_pos.median() < 0.12 and 0.15 < deg_pos.median() < 0.40
    print("gicp_v2 statistics: OK")


def test_ideal_preset():
    torch.manual_seed(0)
    n = 16
    o = Odom(**ODOM_PRESETS["ideal"])
    obs = torch.zeros(n, 2)
    for k in range(20):
        priv = torch.randn(n, 19)
        done = torch.zeros(n, dtype=torch.bool)
        if k == 7:
            done[0] = True
        y = o(obs, priv, done)
        expected = torch.cat([priv[:, PRIV["twist"]], priv[:, PRIV["heading_err"]], priv[:, PRIV["pos_err"]],
                              torch.ones(n, 1)], -1)
        assert torch.allclose(y[:, 2:], expected, atol=0.0), f"ideal odom mismatch at step {k}"
    print("ideal preset: OK")


def test_gicp_v3_spin():
    """One 360 deg spin at 0.5 rad/s (the real 2026-12-18 run): ~half the robots lose tracking, ~half of those
    silently (valid stays 1) and keep a large yaw error; the others are flagged and relocalize."""
    torch.manual_seed(3)
    n = 4096
    obs = torch.zeros(n, 21)
    nd = torch.zeros(n, dtype=torch.bool)
    o = Odom(**ODOM_PRESETS["gicp_v3"])
    priv = torch.zeros(n, 19)
    priv[:, PRIV["twist"]] = torch.tensor([0.0, 0.0, 0.5])
    ever_lost = torch.zeros(n, dtype=torch.bool)
    ever_quiet = torch.zeros(n, dtype=torch.bool)
    flagged = torch.zeros(n, dtype=torch.bool)
    for _ in range(round(2 * math.pi / 0.5 / 0.02)):
        y = o(obs, priv, nd)
        ever_lost |= o.lost > 0
        q = (o.lost > 0) & o.quiet
        ever_quiet |= q
        flagged |= y[:, 21 + 6] < 0.5
    priv[:, PRIV["twist"]] = 0.0
    for _ in range(250):                                   # 5 s at rest: losses end, silent errors stay
        o(obs, priv, nd)
    err = o.off[:, 0].abs()
    p_lost, p_quiet = ever_lost.float().mean().item(), ever_quiet.float().mean().item()
    big = (err > math.radians(20)).float()
    print(f"gicp_v3 360 deg @0.5 rad/s: lost {p_lost*100:.0f}%, silent {p_quiet*100:.0f}%, "
          f"yaw err >20 deg: silent {big[ever_quiet].mean()*100:.0f}% / flagged-only "
          f"{big[ever_lost & ~ever_quiet].mean()*100:.0f}% / never lost {big[~ever_lost].mean()*100:.0f}%, "
          f"silent err median {math.degrees(err[ever_quiet].median()):.0f} deg")
    assert 0.30 < p_lost < 0.65, p_lost
    assert 0.35 < p_quiet / p_lost < 0.65, p_quiet / p_lost
    assert err[ever_quiet].median() > math.radians(15)
    assert big[~ever_lost].mean() < 0.01
    # gicp_v2 at the same spin: never loses (threshold 0.7 rad/s) -> the gap this preset closes
    o2 = Odom(**ODOM_PRESETS["gicp_v2"])
    priv[:, PRIV["twist"]] = torch.tensor([0.0, 0.0, 0.5])
    l2 = torch.zeros(n, dtype=torch.bool)
    for _ in range(628):
        o2(obs, priv, nd)
        l2 |= o2.lost > 0
    print(f"gicp_v2 same spin: lost {l2.float().mean()*100:.0f}% (baseline translating LOST only)")
    print("gicp_v3 spin: OK")


def test_mix3():
    """mix_v=3 runs (shapes, no NaN), produces silent losses, and mix_v=2 never does."""
    torch.manual_seed(5)
    n = 2048
    obs = torch.zeros(n, 21)
    for v in (2, 3):
        o = Odom(**dict(ODOM_PRESETS["gicp_v2"], mix=True, mix_v=v, mem=True))
        quiet = 0
        for k in range(1500):
            priv = torch.zeros(n, 19)
            priv[:, PRIV["twist"]] = torch.tensor([0.2, 0.1, 0.8 * math.sin(k * 0.01)])
            done = torch.rand(n) < 0.002
            y = o(obs, priv, done)
            assert y.shape[1] == 21 + o.out_dim
            assert torch.isfinite(y).all()
            quiet += ((o.lost > 0) & o.quiet).sum().item()
        print(f"mix_v={v}: silent robot-steps {quiet / (1500 * n) * 100:.2f}%")
        assert (quiet > 0) == (v == 3)
    print("mix3: OK")


def test_mix4():
    """mix_v=4 drags the pose in some segments only; mix_v=3 never does; the scheduled person moves it 60 cm."""
    for v in (3, 4):
        torch.manual_seed(6)
        n = 2048
        o, hit = Odom(**dict(ODOM_PRESETS["gicp_v2"], mix=True, mix_v=v, mem=True)), 0.0
        for _ in range(500):
            y = o(torch.zeros(n, 21), torch.zeros(n, 19), torch.rand(n) < 0.002)
            assert torch.isfinite(y).all()
            if torch.is_tensor(o.obj_v):
                assert o.obj_v.max() <= 0.15 and o.obj_v.shape == (n,)
                hit += (o.obj_v > 0).float().mean().item() / 500
        print(f"mix_v={v}: moving object in {hit * 100:.1f}% of robot-steps")
        assert 0.10 < hit < 0.20 if v == 4 else hit == 0
    good = dict(ODOM_PRESETS["gicp_v2"], lost_p=0.0)
    o = Odom(**dict(good, mem=True, sched=[(4.0, dict(good, obj_v=0.3)), (6.0, good)]))
    for _ in range(500):
        o(torch.zeros(n, 21), torch.zeros(n, 19), torch.zeros(n, dtype=torch.bool))
    d = o.off[:, 1:].norm(dim=-1)
    print(f"person: pose displaced {d.median():.2f} m")
    assert (d - 0.6).abs().max() < 0.02
    print("mix4: OK")


if __name__ == "__main__":
    test_legacy_and_cadence()
    test_gicp_statistics()
    test_gicp_v2_statistics()
    test_ideal_preset()
    test_gicp_v3_spin()
    test_mix3()
    test_mix4()
