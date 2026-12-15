# wifi_test: minimal Wi-Fi/UDP firmware for the old HoloDex

Test firmware for the old mecanum HoloDex (ESP32 DevKit v1, 4 STEP/DIR/ENA stepper drivers,
no encoders, optional BNO086). The robot is driven over Wi-Fi from a laptop or PC through a plain-text UDP
protocol. There is no Zenoh or web UI; BNO086 since 1.3; OTA (ArduinoOTA) since 1.1, lab-network join since 1.2. Pin mapping, stepper setup, kinematic sign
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
  `max_hz`, `max_acc`. Since 1.1 the legacy `inv_*` / `ms*` keys are ignored (the sign tables below are
  the measured wiring). Since 1.2 the only writes are `sta_ssid`, `sta_pass`, `sta_user` (`WIFI` command).
  The board read on 2026-12-04 holds `max_acc=3000`, `inv_w=1`, `ms=-1,-1,1,1` and no STA credentials.
- `-DSTA_SSID=\"...\" -DSTA_PASS=\"...\"` in `platformio.ini` overrides the NVS credentials.
- `-DUDP_PORT` (default 4210), `-DCMD_TIMEOUT_MS` (watchdog, default 500).

## Wi-Fi

If STA credentials exist, the ESP32 joins that network (15 s timeout). Otherwise, or if joining
fails, it starts SoftAP `HoloDex` / `holodex123` at 192.168.4.1. Mode and IP are printed on serial
at boot and every 10 s, and returned by `WIFI SHOW` and `STATUS` (`ip=`).

Joining the lab network (1.2), from a machine on the SoftAP:

    python3 client.py wifi set "<ssid>" "<password>"            # WPA2-PSK ("-" = open network)
    python3 client.py wifi set "<ssid>" "<password>" --user <login>   # WPA2-Enterprise (PEAP, no CA check)
    python3 client.py reboot                                    # joins on boot; falls back to SoftAP if it fails
    python3 client.py --host holodex-esp.local wifi show        # then find it by mDNS (or the router's DHCP list)
    python3 client.py --host <ip> wifi clear && python3 client.py --host <ip> reboot   # back to SoftAP

If the STA link is lost for 30 s at runtime, the SoftAP is raised as well (AP+STA, 192.168.4.1) while STA
keeps reconnecting, so the robot never becomes unreachable. mDNS / OTA hostname: `holodex-esp`
(`holodex.local` is the Orange Pi).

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
| `STATUS` | `STATUS <t> en= up_ms= age_ms= cmd_hz=a,b,c,d act_hz=a,b,c,d pos=a,b,c,d net= ip= rssi= wd_ms= wd_trips= link_stops= stop=` |
| `WIFI SHOW` | `WIFI <t> mode= ip= rssi= ssid= user= pass=set/- ap_fallback= host=` |
| `WIFI SET <ssid> <pass\|-> [user]` | `ACK WIFI <t> saved ...` (NVS; `%20` = space; refused while enabled) |
| `WIFI CLEAR` | `ACK WIFI <t> cleared` |
| `IMU` | `IMU <t> ok= addr= stream= gyro= acc= quat= dropped= resets= i2c=<addresses on the bus>` |
| `IMU ON` / `IMU OFF` | same reply; then `IMUD k,t_us,x,y,z[,w] ...` packets of 24 samples to the sender (1.3.2: G gyro 100 Hz, A accel 50 Hz, Q game rotation vector 50 Hz; 1.3.1 sent 200/200/100 Hz in packets of 10, which the 8.5 dBm uplink could not drain) |
| `REBOOT` | `ACK REBOOT <t>`, then restarts (refused while enabled) |
| `ACC <hz_per_s>` | `ACK ACC <t> max_acc=` (1.3.3: step acceleration limit, RAM only, 100..30000; refused while enabled) |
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

Measured on the robot (2026-12-04, one motor at a time): M0 = FL, M1 = RL, M2 = FR, M3 = RR; electrical
"+" turns the left wheels backward and the right wheels forward. Since 1.1 the firmware uses standard
mecanum (x forward, y left, wz CCW, L = lx + ly) times the electrical forward sign (-1, -1, +1, +1):

    step_hz_i = spr / (2 pi r) * (KX_i vx + KY_i vy + KW_i L wz)
    KX = (-1, -1, +1, +1)   KY = (+1, -1, +1, -1)   KW = (+1, +1, +1, +1)

Floor-checked at 0.1 m/s (forward ~1.05 m, strafe ~0.98 m, spin ~90 deg for 1 m / 1 m / 90 deg commands).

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
    pio run -e ota -t upload                 # OTA over the SoftAP (192.168.4.1), password holodex
    pio run -e ota-sta -t upload             # OTA on the lab network (holodex-esp.local)

Pinned: platform espressif32 7.0.1 (Arduino core 2.0.17), FastAccelStepper 2.0.2.

The USB serial port (115200) also takes `WIFI ...`, `IMU`, `STATUS` and `REBOOT`, one per line, so the Wi-Fi can be set
without joining the SoftAP. It prints the I2C scan every 10 s (`i2c=0x70` = the old encoder multiplexer).

## BNO086 (1.3, `src/imu.hpp`)

The firmware looks for SDA on GPIO 21 and on GPIO 16 in turn (the GPIO 21 of the ESP32 in use on 2026-12-14 is dead: solder SDA
to 16) and reports both wires, `lines=sda16:ok,scl5:ok`: `open` = nothing on the wire, `LOW` = held low or shorted, `DEAD` = the
ESP32 cannot pull it low. Wi-Fi over USB: `python3 usb_wifi.py "<ssid>"`.

I2C on SDA 21 / SCL 5, the connector of the old encoder multiplexer (GPIO 22 is M2's DIR, so the ESP32's default SCL is not
available). Address 0x4A or 0x4B. No INT/RST: it is polled by its own low-priority task, so a missing or hung sensor does not
delay the motors. The BNO08x stretches the I2C clock in a way the ESP32 is known to dislike: watch `resets` and `dropped`.
It may be wired directly or on any channel of the multiplexer (PCA9548A, 0x70), which is searched: `i2c=0x70,ch6:0x4B`.
Tried on the sensor 2026-12-15 (1.3.1): works, but streaming at 200/200/100 Hz delayed the replies by ~1 s; 1.3.2 sends ~8 packets/s.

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

- There are no encoders, and the IMU is only recorded, never used for control. `pos` and `act_hz` are the **commanded** pulses; missed steps,
  wheel slip and roller friction are invisible to the firmware. Measure real motion externally
  (tape, camera, lidar/odometry on another machine).
- The square is pure dead reckoning: expect it not to close, especially on the strafe legs (the
  old robot showed large yaw drift while strafing and was very sensitive to CoM placement).
- Ramp distances: at 0.15 m/s (2546 step/s) and 3000 step/s^2 a ramp takes ~0.85 s; ramp-up loss
  and ramp-down overshoot roughly cancel per leg, but not exactly.
- Which motor index is which wheel, and the sign of +vy / +wz, are inherited from legacy and not
  yet verified on this hardware. Use `wheels` with one motor at a time at low speed to check.
