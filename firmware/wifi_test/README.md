# wifi_test: minimal Wi-Fi/UDP firmware for the old HoloDex

Test firmware for the old mecanum HoloDex (ESP32 DevKit v1, 4 STEP/DIR/ENA stepper drivers,
no encoders, no IMU). The robot is driven over Wi-Fi from a laptop or PC through a plain-text UDP
protocol. There is no Zenoh, web UI, OTA or IMU code. Pin mapping, stepper setup, kinematic sign
patterns and config values come from the legacy firmware (`legacy/main:firmware/src`).

## Hardware mapping (from legacy)

| Motor | STEP | DIR | ENA |
|-------|------|-----|-----|
| M0    | 19   | 18  | 17  |
| M1    | 27   | 14  | 13  |
| M2    | 23   | 22  | 32  |
| M3    | 33   | 25  | 26  |

- ENA is active LOW. All ENA pins are driven HIGH (disabled) at the start of `setup()`.
  Motors stay **disabled at boot** until `ENABLE`.
- DIR setup time is 300 us. GPIO2 (on-board LED) blinks while disabled and stays on while enabled.
- Brownout detector disabled, Wi-Fi TX power 8.5 dBm (both as in legacy).

## Configuration

- Defaults (legacy): lx = 0.19 m, ly = 0.195 m, 6400 steps/rev (200 x 32 microsteps),
  max_step_hz = 12000, max_accel_hz = 6000, max_vx = max_vy = 0.35 m/s, max_w = 1.5 rad/s.
- **Wheel radius is 0.06 m** (new 12 cm wheels). It is compile-time only (`-DWHEEL_RADIUS_M=...`);
  the legacy NVS key `r_m` (0.05 m, old wheels) is deliberately ignored.
- Everything else is read **read-only** from NVS namespace `holodex` (same keys as legacy
  `RobotConfig::load`): `sta_ssid`, `sta_pass`, `lx_m`, `ly_m`, `spr`, `max_vx`, `max_vy`, `max_w`,
  `max_hz`, `max_acc`, `inv_vx`, `inv_vy`, `inv_w`, `ms0..ms3`. Nothing is ever written.
  The board read on 2026-12-04 holds `max_acc=3000`, `inv_w=1`, `ms=-1,-1,1,1` and no STA credentials.
- `-DSTA_SSID=\"...\" -DSTA_PASS=\"...\"` in `platformio.ini` overrides the NVS credentials.
- `-DUDP_PORT` (default 4210), `-DCMD_TIMEOUT_MS` (watchdog, default 500).

## Wi-Fi

If STA credentials exist, the ESP32 joins that network (15 s timeout). Otherwise, or if joining
fails, it starts SoftAP `HoloDex` / `holodex123` at 192.168.4.1. Mode and IP are printed on serial
at boot and every 10 s. There is no STA retry into AP after boot; reboot to re-evaluate.

## Protocol (UDP text, port 4210)

One ASCII command per datagram. Replies go to the sender's address/port. Any command can be
prefixed with `@<seq> `; the reply then starts with the same `@<seq> ` (the client uses it to
match replies and compute RTT). `<t>` is the ESP time in microseconds (`esp_timer_get_time()`,
64-bit, since boot).

| Command | Reply |
|---|---|
| `PING <id>` | `PONG <id> <t>` |
| `ENABLE` | `ACK ENABLE <t>` (driver outputs on, holding torque) |
| `DISABLE` | `ACK DISABLE <t>` (immediate stop, drivers off / freewheel) |
| `V vx vy wz` | `ACK V <t> hz0 hz1 hz2 hz3 [clamped]` or `NACK V <t> disabled` |
| `W w0 w1 w2 w3` | `ACK W <t> hz0 hz1 hz2 hz3 [clamped]` or `NACK W <t> disabled` |
| `STOP` | `ACK STOP <t>` (immediate stop, no ramp; drivers stay enabled) |
| `STATUS` | `STATUS <t> en= up_ms= age_ms= cmd_hz=a,b,c,d act_hz=a,b,c,d pos=a,b,c,d net= rssi= wd_ms= wd_trips= link_stops= stop=` |
| `CFG` | `CFG <t> fw= r= lx= ly= spr= max_vx= max_vy= max_w= max_hz= max_acc= inv= ms= nvs=` |
| other | `ERR ...` |

- `V`: body velocity in SI (vx, vy in m/s, wz in rad/s). It is clamped to max_vx/max_vy/max_w,
  then the invert flags are applied, then the IK, then motor_sign. If any wheel exceeds max_step_hz,
  all four are scaled down together so the direction is kept. The ack returns the applied step rates.
- `W`: wheel speeds in rad/s **by motor index**, converted with steps/rev only. No motor_sign, no
  invert: this is the raw electrical direction, for working out which index drives which wheel.
- `act_hz` / `pos` come from the FastAccelStepper pulse generator (generated pulses), not from a sensor.
- `age_ms`: time since the last `V`/`W` (-1 if none yet). `stop`: reason of the last stop
  (`boot`, `cmd`, `disable`, `watchdog`, `link`).

### Kinematics

Per motor i: `step_hz_i = ms_i * spr / (2 pi r) * (KX_i vx + KY_i vy + KW_i (lx+ly) wz)` with

    KX = (-1, -1, +1, +1)   KY = (-1, -1, -1, -1)   KW = (-1, +1, -1, +1)

These sign patterns are the columns of the legacy `HolonomicKinematics` (vx -> u_x, vy -> lever,
wz -> u_y; the legacy code notes that strafe and yaw columns were swapped vs the textbook mapping,
"confirmed on hardware"). With the NVS values above (`ms=-1,-1,1,1`, `inv_w=1`) the electrical
patterns are: forward = (+,+,+,+), +vy = (+,+,-,-), +wz = (-,+,+,-). The positive directions of vy
and wz are therefore whatever the legacy teleop did and **must be checked on the first motion test**.

The magnitudes use a mecanum rim-speed model (|wheel rim speed| = |vx|, |vy| or (lx+ly)|wz|), unlike
legacy, which scaled normalized sticks by max_step_hz. With r = 0.06 m: 1 m/s = 16977 step/s,
max_step_hz 12000 = 0.71 m/s rim speed.

## Safety

- Motors disabled at boot. `V`/`W` are refused (`NACK`) while disabled.
- Watchdog: if no `V`/`W` arrives for 500 ms while a non-zero command is active, all wheels ramp
  to zero (`stop=watchdog`).
- Link loss (STA disconnected, or SoftAP with no stations) ramps all wheels to zero (`stop=link`).
- Acceleration ramps: FastAccelStepper with max_accel_hz; each wheel's acceleration is
  proportional to its speed change so all wheels reach their targets together (legacy behaviour).
  `V 0 0 0`, watchdog and link stops are ramped; `STOP` and `DISABLE` are immediate.

## Build and flash

    cd firmware/wifi_test
    pio run
    pio run -t upload --upload-port /dev/ttyUSB0
    pio device monitor -p /dev/ttyUSB0       # boot log, IP

Pinned: platform espressif32 7.0.1 (Arduino core 2.0.17), FastAccelStepper 2.0.2.

## Client (`client.py`, Python 3 stdlib only)

Join the robot's network first (SoftAP `HoloDex` by default, robot at 192.168.4.1).

    python3 client.py ping -n 50                    # RTT stats
    python3 client.py status
    python3 client.py cfg
    python3 client.py enable
    python3 client.py vel 0.1 0 0 --seconds 2       # resends at --rate Hz (default 25), then ramps to 0
    python3 client.py wheels 2 0 0 0 --seconds 2    # rad/s per motor index
    python3 client.py square --side 0.4 --speed 0.15
    python3 client.py stop
    python3 client.py disable

Options: `--host`, `--port`, `--rate` (20-50 Hz), `--timeout`, `--csv PATH`. Every sent command
and every reply is logged to CSV (`host_time_s, event, seq, rtt_ms, esp_us, message`). Ctrl-C
during a motion command sends `STOP` three times.

## Open-loop caveats

- There are no encoders and no IMU. `pos` and `act_hz` are the **commanded** pulses; missed steps,
  wheel slip and roller friction are invisible to the firmware. Measure real motion externally
  (tape, camera, lidar/odometry on another machine).
- The square is pure dead reckoning: expect it not to close, especially on the strafe legs (the
  old robot showed large yaw drift while strafing and was very sensitive to CoM placement).
- Ramp distances: at 0.15 m/s (2546 step/s) and 3000 step/s^2 a ramp takes ~0.85 s; ramp-up loss
  and ramp-down overshoot roughly cancel per leg, but not exactly.
- Which motor index is which wheel, and the sign of +vy / +wz, are inherited from legacy and not
  yet verified on this hardware. Use `wheels` with one motor at a time at low speed to check.
