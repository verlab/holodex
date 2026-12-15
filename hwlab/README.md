# hwlab: HoloDex trials with OptiTrack ground truth

Open-loop motion trials of the HoloDex (firmware `firmware/wifi_test`, >= 1.1) recorded with OptiTrack
(Motive, NatNet). Python 3 stdlib only, so it runs on any laptop on the lab network.

| file | what |
|---|---|
| `natnet.py` | NatNet client (NatNet 2.6 to 4.x, multicast or unicast); `python3 natnet.py --server <ip>` prints the rigid bodies |
| `run_trials.py` | runs a plan (calib, smoke, phase1, latency), logs mocap + UDP + step counters |
| `analyze.py` | rigid-body calibration, per-trial slip, per-condition summary, command latency |
| `fake_lab.py` | fake ESP32 + fake Motive with known slip, to test everything at the desk |

## Desk test (no robot, no OptiTrack)

    python3 hwlab/fake_lab.py &                                   # prints the slip "truth"
    python3 hwlab/run_trials.py --robot 127.0.0.1 --mocap 127.0.0.1 --multicast '' --plan smoke --out /tmp/hw
    python3 hwlab/analyze.py /tmp/hw/smoke_*                      # recovers the truth (eff, yaw/m, delay)

## Lab day checklist

**Before (with the lab technician)**
1. Motive: Streaming pane on, note the server IP, NatNet version, multicast/unicast, and the Up Axis
   (default Y; `--up z` if switched). Local interface = the network the laptop is on.
2. Network: the laptop and the ESP32 on the same network as Motive (or the laptop with two interfaces).
   ESP32 (firmware 1.2), from a machine on the SoftAP `HoloDex`:
   `python3 firmware/wifi_test/client.py wifi set "<ssid>" "<pass>" [--user <login>]`, then `... reboot`.
   Find it with `client.py --host holodex-esp.local wifi show` or the router's DHCP list.
   Firmware 1.1 has no `wifi` command: update it by OTA over the SoftAP first (`pio run -e ota -t upload`).

**Robot**
3. Markers: >= 4, asymmetric, on the top plate, high and away from the wheels and cables (nothing occludes
   them during a spin). Rigid body in Motive with the robot on the floor, facing the arena +X if possible;
   note the streaming ID (`--rb-id`).
   **BNO086** (optional, firmware >= 1.3): on the connector the encoder multiplexer used, SDA 21 (or 16) / SCL 5, 3.3 V, GND,
   PS0 = PS1 = low (I2C mode). INT and RST are not needed. Check it with the motors off:
   `python3 firmware/wifi_test/client.py --host $R imu --seconds 10` (expect ~100/50/50 Hz with firmware 1.3.2).
   Fix it rigidly to the frame: the point is to record the chassis vibration.
4. Battery in the reference position; note it (and the floor) for each run. Wheel couplers tight.

   **Wheel radius**: `--radius` in every run. Default 0.06 (commercial 12 cm wheels); the old printed wheels are 0.05.
   A wrong radius looks exactly like slip (10% off = 10% of fake slip). Check: one turn of the old wheel rolls 31.4 cm.

**Runs** (each run gets its own directory; keep notes of floor / battery / payload per run)

    R=<esp ip>; M=<motive ip>; OUT=runs/hwlab/$(date +%Y%m%d)
    python3 hwlab/natnet.py --server $M                                    # rigid body visible, valid 1
    python3 firmware/wifi_test/client.py --host $R ping -n 50               # link RTT
    python3 hwlab/run_trials.py --robot $R --mocap $M --plan smoke  --out $OUT     # 6 short moves, sanity
    python3 hwlab/run_trials.py --robot $R --mocap $M --plan calib  --out $OUT     # rigid body -> base_link
    python3 hwlab/run_trials.py --robot $R --mocap $M --plan latency --out $OUT    # 20 unramped steps
    python3 hwlab/run_trials.py --robot $R --mocap $M --plan phase1 --out $OUT     # 66 trials, ~12 min of motion
    python3 hwlab/analyze.py $OUT/calib_* $OUT/phase1_* $OUT/latency_*

With the old wheels and the IMU, add `--radius 0.05 --imu` to every `run_trials.py` line; samples go to `imu.csv`.
`--only y0.30,w1.00` runs a subset; `--reps N` changes repetitions; `--bounds` is the arena half-width
around (`--cx`, `--cy`) (default 2.0 m). If a trial would end outside the arena the runner asks to
re-centre the robot (any heading) and waits for Enter.

**Safety**: the runner sends STOP if the rigid body leaves the bounds, if tracking is lost for more than
`--lost-ms` (250) during motion, or on Ctrl-C; the firmware watchdog stops the wheels 500 ms after the last
command anyway. Keep a hand on the power switch for the first runs.

## What the analysis reports

- **Calibration**: rigid-body yaw offset from the slowest forward trials (forward = where the robot actually
  goes on +vx; a constant sideways drift on +vx is absorbed into it), and the rotation centre in the rigid-body
  frame from the slowest spins. Pass `--rb-yaw-deg/--rb-offset` or `--calib calib.json` to override.
- **Per condition** (axis x speed, + and - separately): `eff` = measured along / commanded (commanded =
  generated step counters through mecanum FK), `cross/cmd`, `yaw per m` (deg per metre actually travelled),
  `spin eff`, and `delay` (unramped steps: Wi-Fi + firmware + mechanics + Motive, fitted against the firmware's
  `max_acc` ramp).
- Outputs `analysis_<time>/{trials.csv, summary.md, summary.json, calib.json}` next to the runs.
