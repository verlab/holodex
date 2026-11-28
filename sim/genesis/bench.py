#!/usr/bin/env python3
"""Genesis throughput benchmark for RL: control steps per second vs number of parallel robots.

Each point runs in its own process (gs.init can run only once per process). Same robot, same plain floor,
same random holonomic commands through the firmware IK as `demo.py --parallel`; no sensors.

  python sim/genesis/bench.py                                   # CPU sweep 1..256 envs
  python sim/genesis/bench.py --backend gpu --envs 256 1024 4096 8192
  python sim/genesis/bench.py --dt 0.005                        # coarser physics step (check it stays stable)

Prints a table and appends to bench_results.csv (machine, backend, dt, n_envs, throughput).
The policy runs at 50 Hz (firmware control loop), so one control step = 0.02 s of simulated time.
"""
import argparse, csv, json, os, platform, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
CTRL_DT = 0.02
RL_STEPS = 1e8      # order of magnitude of a PPO training run, for the "hours" column


def one(a):
    """Child process: build n envs, warm up, time `a.seconds` of simulated time."""
    import numpy as np
    sys.path.insert(0, HERE)
    from demo import MAX_W, R, build, ik, to_np

    t_build = time.time()
    scene, robot, _, idx = build(a.one, False, None, a.backend, "plain", dt=a.dt)
    t_build = time.time() - t_build
    n_sub = max(1, round(CTRL_DT / a.dt))
    rng = np.random.default_rng(0)

    def ctrl_step(k):
        if k % 50 == 0:
            ctrl_step.cmd = rng.uniform([-0.4, -0.3, -1.0], [0.4, 0.3, 1.0], size=(a.one, 3))
        c = ctrl_step.cmd
        u = np.clip(ik(c[:, 0], c[:, 1], c[:, 2]), -MAX_W, MAX_W)
        robot.control_dofs_velocity(u[0] if a.one == 1 else u, idx)   # n_envs=1 scene is not batched
        for _ in range(n_sub):
            scene.step()

    for k in range(10):                      # warm-up: first steps include kernel launches / caching
        ctrl_step(k)
    to_np(robot.get_pos())                   # sync (GPU)
    steps = max(1, int(a.seconds / CTRL_DT))
    t0 = time.time()
    for k in range(steps):
        ctrl_step(k)
    pos = to_np(robot.get_pos()).reshape(-1, 3)   # sync before stopping the clock
    el = time.time() - t0
    assert np.isfinite(pos).all(), "simulation blew up (NaN/inf) — dt too large?"
    # base_link sits at wheel-axle height; a robot off the floor or tipped over means dt is too coarse
    upright = float((np.abs(pos[:, 2] - R) < 0.03).mean())
    print(json.dumps(dict(n_envs=a.one, build_s=round(t_build, 1), wall_s=round(el, 2),
                          ctrl_steps_per_s=round(a.one * steps / el, 1), upright=upright)))


def machine():
    gpu = ""
    try:
        import torch
        if torch.cuda.is_available():
            gpu = torch.cuda.get_device_name(0)
    except Exception:
        pass
    return f"{platform.node()} | {platform.processor() or platform.machine()} | {os.cpu_count()} threads" + (f" | {gpu}" if gpu else "")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", default="cpu", help="cpu, gpu, cuda, metal, amdgpu")
    ap.add_argument("--envs", type=int, nargs="+", default=[1, 4, 16, 64, 256])
    ap.add_argument("--dt", type=float, default=0.002, help="physics step [s] (demo/MuJoCo use 0.002)")
    ap.add_argument("--seconds", type=float, default=2.0, help="simulated seconds per point")
    ap.add_argument("--csv", default=os.path.join(HERE, "bench_results.csv"))
    ap.add_argument("--one", type=int, help=argparse.SUPPRESS)
    a = ap.parse_args()
    if a.one:
        return one(a)

    mach = machine()
    print(f"{mach}\nbackend={a.backend} dt={a.dt} s, {a.seconds} s simulated per point, policy at {1 / CTRL_DT:.0f} Hz\n")
    print(f"{'envs':>6} {'build s':>8} {'ctrl steps/s':>13} {'x realtime':>11} {'h per 1e8':>10} {'upright':>8}")
    new = not os.path.exists(a.csv)
    with open(a.csv, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["machine", "backend", "dt", "n_envs", "build_s", "ctrl_steps_per_s", "upright"])
        for n in a.envs:
            cmd = [sys.executable, __file__, "--one", str(n), "--backend", a.backend, "--dt", str(a.dt), "--seconds", str(a.seconds)]
            p = subprocess.run(cmd, capture_output=True, text=True)
            lines = [l for l in p.stdout.splitlines() if l.startswith("{")]
            if p.returncode or not lines:
                err = [l for l in p.stderr.splitlines() if "Error" in l or "Exception" in l] or p.stderr.strip().splitlines() or ["?"]
                print(f"{n:>6}  FAILED (exit {p.returncode}): {err[-1].strip()}")
                continue
            r = json.loads(lines[-1])
            sps = r["ctrl_steps_per_s"]
            print(f"{n:>6} {r['build_s']:>8} {sps:>13,.0f} {sps * CTRL_DT:>11.1f} {RL_STEPS / sps / 3600:>10.1f} {r['upright']:>8.0%}")
            w.writerow([mach, a.backend, a.dt, n, r["build_s"], sps, r["upright"]])
            f.flush()


if __name__ == "__main__":
    main()
