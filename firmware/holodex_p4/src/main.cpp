// HoloDex firmware for the ESP32-P4 on the Holodex v4 board (port of firmware/wifi_test 1.3.3).
//
// Four STEP/DIR/ENA stepper drivers driven by FastAccelStepper, commanded by the Orange Pi over the
// P4's USB-Serial-JTAG port (FUSB, /dev/ttyACM0) with the same plain-text protocol as wifi_test, one
// command per line. No Wi-Fi, no OTA: flash over the same USB port. Lines starting with '[' are logs.
// No encoders are read yet: the wheel motion reported back is what was generated as step pulses.
// Optional BNO086 behind the PCA9548A multiplexer (imu.hpp), streamed as IMUD lines.

#include <Arduino.h>
#include <FastAccelStepper.h>
#include <Preferences.h>
#include <esp_timer.h>

#include <cmath>
#include <cstdarg>
#include <cstdlib>
#include <cstring>

#include "imu.hpp"
#include "status_led.hpp"

#include <utility>

#ifndef CMD_TIMEOUT_MS
#define CMD_TIMEOUT_MS 500
#endif
#ifndef LINK_IDLE_MS
#define LINK_IDLE_MS 2000  // no command for this long -> LED shows "disconnected" (client.py pings every 1 s)
#endif
#ifndef WHEEL_RADIUS_M
#define WHEEL_RADIUS_M 0.06f  // new 12 cm wheels (legacy NVS r_m=0.05 is ignored on purpose)
#endif
static const char* FW_NAME = "holodex-p4 2.3.4";

// ---------------------------------------------------------------------------
// Hardware: Holodex v4 board (schematic 2026-12-15). Motor connector pins 1/2/3 = STEP/DIR/ENA
// (chosen when the connectors were made, 2026-12-15). Enable is active-LOW, as on the old robot.
struct MotorPins {
    int step, dir, ena;
};
static const MotorPins PINS[4] = {
    {26, 27, 28},  // M0 = FL (Front Left: FL_1..3)
    {29, 30, 31},  // M1 = RL (Back Left: BL_1..3)
    {13, 14, 15},  // M2 = FR (Front Right: FR_1..3)
    {10, 11, 12},  // M3 = RR (Back Right: BR_1..3)
};
// Connectors soldered the other way round (pins 3..1): STEP and ENA swap, DIR stays. One bit per motor (bit i = Mi),
// NVS key "flip", set with "FLIP <mask>" + REBOOT. RL and RR may need it (2026-12-15).
static MotorPins pins[4] = {PINS[0], PINS[1], PINS[2], PINS[3]};  // PINS after the flip mask

// Per-motor sign pattern of each body-velocity component, copied from the legacy
// HolonomicKinematics columns (the mapping legacy teleop used on this robot):
//   vx -> ux = (-1,-1,+1,+1)/sqrt2
//   vy -> lever = (x*uy - y*ux) = -(lx+ly)/sqrt2 on every wheel
//   wz -> uy = (-1,+1,-1,+1)/sqrt2
// Here they are scaled as mecanum rim speeds: v_i = KX*vx + KY*vy + KW*(lx+ly)*wz.
// v1.1: tables replaced by the map measured on the robot (2026-12-04, one motor at a time, W +1):
// M0=FL, M1=RL, M2=FR, M3=RR; electrical "+" turns the left wheels backward, the right ones forward.
// Standard mecanum in the rolling-forward sense (x fwd, y left, wz CCW, L = lx + ly):
//   FL = vx - vy - L wz, RL = vx + vy - L wz, FR = vx + vy + L wz, RR = vx - vy + L wz
// times the electrical forward sign (-1,-1,+1,+1). The legacy NVS motor_sign / invert flags are ignored.
// If +vy strafes right on the floor the rollers have the other handedness: negate KY.
// P4 port, 2.2.0: the protocol speaks the rolling-forward sense only (W, V, STATUS cmd_hz/act_hz/pos: + = the
// wheel rolls the robot forward). The electrical sign of each motor lives in NVS "sign" (SIGN <mask>, bit i = motor
// i's electrical + rolls backward) and is applied only where steps are issued and read back. P4 board 2026-12-16:
// every motor rolls forward on electrical + -> mask 0. (The wifi_test robot was mask 3.)
static const float KX[4] = {+1.f, +1.f, +1.f, +1.f};
static const float KY[4] = {-1.f, +1.f, +1.f, -1.f};
static const float KW[4] = {-1.f, -1.f, +1.f, +1.f};

// ---------------------------------------------------------------------------
// Config: legacy defaults, overridden read-only from NVS namespace "holodex".
struct Config {
    float r_m = WHEEL_RADIUS_M;  // compile-time only, never read from NVS
    float lx_m = 0.19f;
    float ly_m = 0.195f;
    float spr = 6400.f;  // 200 steps * 32 microsteps
    float max_vx = 0.35f;
    float max_vy = 0.35f;
    float max_w = 1.5f;
    uint32_t max_hz = 12000;
    uint32_t max_acc = 6000;
    bool inv_vx = false, inv_vy = false, inv_w = false;
    int8_t ms[4] = {1, 1, 1, 1};
    uint8_t flip = 0;
    uint8_t sign = 0;  // bit i: motor i's electrical + rolls the wheel backward (NVS "sign", SIGN <mask>)
    int8_t led = 51;  // GPIO of the board's RGB status LED (found with LEDID/LEDSET, 2026-12-15); NVS "led" / LED, -1 = none
    bool from_nvs = false;

    void load() {
        Preferences p;
        if (p.begin("holodex", true)) {
            from_nvs = true;
            if (p.isKey("lx_m")) lx_m = p.getFloat("lx_m", lx_m);
            if (p.isKey("ly_m")) ly_m = p.getFloat("ly_m", ly_m);
            if (p.isKey("spr")) spr = p.getFloat("spr", spr);
            if (p.isKey("max_vx")) max_vx = p.getFloat("max_vx", max_vx);
            if (p.isKey("max_vy")) max_vy = p.getFloat("max_vy", max_vy);
            if (p.isKey("max_w")) max_w = p.getFloat("max_w", max_w);
            if (p.isKey("max_hz")) max_hz = p.getUInt("max_hz", max_hz);
            if (p.isKey("max_acc")) max_acc = p.getUInt("max_acc", max_acc);
            if (p.isKey("flip")) flip = p.getUChar("flip", 0) & 0x0F;
            if (p.isKey("sign")) sign = p.getUChar("sign", 0) & 0x0F;
            if (p.isKey("led")) led = p.getChar("led", -1);
            // legacy inv_* / ms* keys are NOT read: the sign tables above encode the measured wiring
            p.end();
        }
        // Sanity: fall back to legacy defaults on nonsense values.
        if (!(r_m > 0.005f && r_m < 0.5f)) r_m = WHEEL_RADIUS_M;
        if (!(lx_m > 0.01f && lx_m < 1.f)) lx_m = 0.19f;
        if (!(ly_m > 0.01f && ly_m < 1.f)) ly_m = 0.195f;
        if (!(spr >= 200.f && spr <= 102400.f)) spr = 6400.f;
        if (max_hz < 100 || max_hz > 40000) max_hz = 12000;
        if (max_acc < 100 || max_acc > 100000) max_acc = 6000;  // 2.3.0: 100k (sim ramp 50 rad/s^2 = 50.9k)
        if (!(max_vx > 0.f && max_vx < 2.f)) max_vx = 0.35f;
        if (!(max_vy > 0.f && max_vy < 2.f)) max_vy = 0.35f;
        if (!(max_w > 0.f && max_w < 10.f)) max_w = 1.5f;
    }

    float hzPerRadS() const { return spr / (2.f * (float)M_PI); }
};

static Config cfg;

// ---------------------------------------------------------------------------
// Motion state
static FastAccelStepperEngine engine;
static FastAccelStepper* motors[4] = {};
static bool enabled = false;
static float target_hz[4] = {};       // last commanded step rate per motor (signed)
static bool wd_armed = false;         // a non-zero motion command is active
static int64_t last_motion_us = -1;   // time of the last V/W command
static uint32_t wd_trips = 0;
static uint32_t link_stops = 0;
static char stop_reason[16] = "boot";
static bool link_was_up = false;
static int64_t link_down_since_us = -1;  // first loop where isPlugged() read false, -1 while up
static const int64_t LINK_LOSS_US = 200000;  // 2.2.2: loss must persist this long
static uint32_t last_cmd_ms = 0;  // any command, for the LED
static bool any_cmd = false;

static inline int64_t nowUs() { return esp_timer_get_time(); }

static float clampf(float v, float lim) { return v > lim ? lim : (v < -lim ? -lim : v); }

static bool anyRunning() {
    for (int i = 0; i < 4; ++i) {
        if (motors[i] && motors[i]->isRunning()) return true;
    }
    return false;
}

/** Stop all motors. immediate=true: forceStop (no ramp); else ramp down at max_acc. */
static void stopAll(bool immediate, const char* reason) {
    for (int i = 0; i < 4; ++i) {
        FastAccelStepper* m = motors[i];
        if (m) {
            if (immediate) {
                // Only while running: forceStop() suspends the command queue and only a running ramp resumes it.
                // On a stopped motor (e.g. DISABLE after a watchdog stop) every later move was silently dropped:
                // the "only the first run after a reboot moves" bug of wifi_test 1.3.3 (found on the P4, 2026-12-15).
                if (m->isRunning()) m->forceStop();
            } else {
                m->setAcceleration(cfg.max_acc);
                m->stopMove();
            }
        }
        target_hz[i] = 0.f;
    }
    wd_armed = false;
    strncpy(stop_reason, reason, sizeof(stop_reason) - 1);
}

/** Scale all four rates uniformly so none exceeds max_hz. Returns true if scaled. */
static bool limitHz(float hz[4]) {
    float peak = 0.f;
    for (int i = 0; i < 4; ++i) peak = fmaxf(peak, fabsf(hz[i]));
    const float lim = (float)cfg.max_hz;
    if (peak <= lim) return false;
    const float s = lim / peak;
    for (int i = 0; i < 4; ++i) hz[i] *= s;
    return true;
}

// 2.3.3: below this a target counts as 0. A 1 Hz target queues a 1 s pulse and the wheel ignores every later command
// until it ends (s23 in the air, 2026-12-18: front left held at 1 Hz for ~1 s). 50 Hz = 20 ms = 0.05 rad/s.
static const float MIN_HZ = 50.f;

/**
 * Apply signed step rates. sync=false (W, streamed at 50 Hz by a host that already ramps): every wheel gets max_acc.
 * 2.3.3: with sync, a wheel still far from a target that stopped changing fell to max_acc / 20 as soon as another
 * wheel's target moved (same run: front left at 2 of 12 rad/s after 1.5 s). sync=true (V): accelerations are proportional to each wheel's speed
 * change so all wheels reach their targets together (legacy behaviour).
 */
static void applyHz(const float hz[4], bool sync) {
    float delta[4];
    float max_delta = 0.f;
    for (int i = 0; i < 4; ++i) {
        delta[i] = fabsf(hz[i] - target_hz[i]);
        max_delta = fmaxf(max_delta, delta[i]);
    }
    // v1.1 fix: a re-sent identical target (watchdog keep-alive) used to set delta = 0 -> acceleration
    // floored at 100 step/s^2, so wheels crawled toward speed and coasted after stop. Same target: keep
    // the ramp that is running and only re-arm the watchdog.
    if (max_delta < 1.f) {
        bool nz = false;
        for (int i = 0; i < 4; ++i) nz |= fabsf(target_hz[i]) >= 1.f;
        wd_armed = nz;
        return;
    }
    bool nonzero = false;
    for (int i = 0; i < 4; ++i) {
        FastAccelStepper* m = motors[i];
        float h = hz[i];
        if (fabsf(h) < MIN_HZ) h = 0.f;
        target_hz[i] = h;
        if (!m) continue;
        uint32_t acc = sync ? (uint32_t)((float)cfg.max_acc * delta[i] / max_delta) : cfg.max_acc;
        if (acc < cfg.max_acc / 20) acc = cfg.max_acc / 20;  // tiny-delta wheels still settle quickly
        if (acc < 100) acc = 100;
        m->setAcceleration(acc);
        if (h == 0.f) {
            m->stopMove();
            continue;
        }
        nonzero = true;
        m->setSpeedInHz((uint32_t)lroundf(fabsf(h)));
        if ((h > 0.f) == (cfg.ms[i] > 0)) {  // electrical sign applied here only
            m->runForward();
        } else {
            m->runBackward();
        }
    }
    wd_armed = nonzero;
}

static const uint32_t ENABLE_STAGGER_MS = 150;

static void setEnabled(bool on) {
    if (!on) {
        stopAll(true, "disable");
    }
    for (int i = 0; i < 4; ++i) {
        if (!motors[i]) continue;
        if (on) {
            // 2.3.2: one driver at a time. All four coils energizing at once dropped the Astra off USB on every
            // ENABLE (wheels in the air, 2026-12-17): the inrush sags/bounces the shared 5 V/ground.
            if (i > 0) delay(ENABLE_STAGGER_MS);
            motors[i]->enableOutputs();
        } else {
            motors[i]->disableOutputs();
        }
    }
    enabled = on;
    Serial.printf("[MOT] %s\n", on ? "ENABLED" : "DISABLED");
}

/** Body twist (SI) -> signed step Hz per motor. Returns true if clamped. */
static bool twistToHz(float vx, float vy, float wz, float hz[4]) {
    bool clamped = fabsf(vx) > cfg.max_vx || fabsf(vy) > cfg.max_vy || fabsf(wz) > cfg.max_w;
    vx = clampf(vx, cfg.max_vx);
    vy = clampf(vy, cfg.max_vy);
    wz = clampf(wz, cfg.max_w);
    if (cfg.inv_vx) vx = -vx;
    if (cfg.inv_vy) vy = -vy;
    if (cfg.inv_w) wz = -wz;
    const float k = cfg.hzPerRadS() / cfg.r_m;  // (m/s rim speed) -> step Hz
    const float lw = cfg.lx_m + cfg.ly_m;
    for (int i = 0; i < 4; ++i) {
        hz[i] = k * (KX[i] * vx + KY[i] * vy + KW[i] * lw * wz);
    }
    return limitHz(hz) || clamped;
}

// ---------------------------------------------------------------------------
// Text protocol over USB serial
static char seq_prefix[24] = "";

static void reply(const char* fmt, ...) {
    char buf[384];
    int n = snprintf(buf, sizeof(buf), "%s", seq_prefix);
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf + n, sizeof(buf) - n, fmt, ap);
    va_end(ap);
    Serial.println(buf);
}

static bool parseFloats(int n, float* out) {
    for (int i = 0; i < n; ++i) {
        char* tok = strtok(nullptr, " \t\r\n");
        if (!tok) return false;
        char* end = nullptr;
        out[i] = strtof(tok, &end);
        if (end == tok || *end != '\0' || !std::isfinite(out[i])) return false;
    }
    return true;
}

static void handleMotion(const char* name, const float hz_in[4], bool clamped, int64_t t, bool sync) {
    if (!enabled) {
        reply("NACK %s %lld disabled", name, (long long)t);
        return;
    }
    float hz[4] = {hz_in[0], hz_in[1], hz_in[2], hz_in[3]};
    last_motion_us = t;
    applyHz(hz, sync);
    reply("ACK %s %lld %.0f %.0f %.0f %.0f%s", name, (long long)t, target_hz[0], target_hz[1],
          target_hz[2], target_hz[3], clamped ? " clamped" : "");
}

static void handlePacket(char* msg) {
    const int64_t t = nowUs();
    seq_prefix[0] = '\0';
    char* tok = strtok(msg, " \t\r\n");
    if (tok && tok[0] == '@') {
        snprintf(seq_prefix, sizeof(seq_prefix), "%s ", tok);
        tok = strtok(nullptr, " \t\r\n");
    }
    if (!tok) return;
    last_cmd_ms = millis();
    any_cmd = true;

    if (!strcasecmp(tok, "PING")) {
        char* id = strtok(nullptr, " \t\r\n");
        reply("PONG %s %lld", id ? id : "0", (long long)t);
    } else if (!strcasecmp(tok, "V")) {
        float v[3];
        if (!parseFloats(3, v)) {
            reply("ERR V usage: V vx vy wz");
            return;
        }
        float hz[4];
        const bool c = twistToHz(v[0], v[1], v[2], hz);
        handleMotion("V", hz, c, t, true);
    } else if (!strcasecmp(tok, "W")) {
        float w[4];
        if (!parseFloats(4, w)) {
            reply("ERR W usage: W w0 w1 w2 w3 (rad/s)");
            return;
        }
        float hz[4];
        for (int i = 0; i < 4; ++i) hz[i] = w[i] * cfg.hzPerRadS();
        const bool c = limitHz(hz);
        handleMotion("W", hz, c, t, false);
    } else if (!strcasecmp(tok, "STOP")) {
        stopAll(true, "cmd");
        reply("ACK STOP %lld", (long long)t);
    } else if (!strcasecmp(tok, "ENABLE")) {
        setEnabled(true);
        reply("ACK ENABLE %lld", (long long)t);
    } else if (!strcasecmp(tok, "DISABLE")) {
        setEnabled(false);
        reply("ACK DISABLE %lld", (long long)t);
    } else if (!strcasecmp(tok, "STATUS")) {
        float act[4];
        long pos[4];
        for (int i = 0; i < 4; ++i) {
            act[i] = motors[i] ? cfg.ms[i] * motors[i]->getCurrentSpeedInMilliHz() * 1e-3f : 0.f;
            pos[i] = motors[i] ? cfg.ms[i] * (long)motors[i]->getCurrentPosition() : 0;
        }
        const long age = last_motion_us < 0 ? -1 : (long)((t - last_motion_us) / 1000);
        reply("STATUS %lld en=%d up_ms=%lu age_ms=%ld cmd_hz=%.0f,%.0f,%.0f,%.0f "
              "act_hz=%.0f,%.0f,%.0f,%.0f pos=%ld,%ld,%ld,%ld net=usb "
              "wd_ms=%d wd_trips=%lu link_stops=%lu stop=%s",
              (long long)t, enabled ? 1 : 0, (unsigned long)millis(), age, target_hz[0],
              target_hz[1], target_hz[2], target_hz[3], act[0], act[1], act[2], act[3], pos[0],
              pos[1], pos[2], pos[3], CMD_TIMEOUT_MS, (unsigned long)wd_trips, (unsigned long)link_stops, stop_reason);
    } else if (!strcasecmp(tok, "IMU")) {  // IMU [ON|OFF]
        char* sub = strtok(nullptr, " \t\r\n");
        if (sub && !strcasecmp(sub, "ON")) {
            xQueueReset(imu::queue);
            imu::streaming = true;
        } else if (sub && !strcasecmp(sub, "OFF")) {
            imu::streaming = false;
        }
        reply("IMU %lld ok=%d addr=0x%02X mux_ch=%d stream=%d gyro=%lu acc=%lu quat=%lu dropped=%lu resets=%lu i2c=%s lines=%s enc_ch=%d",
              (long long)t, imu::addr != 0, (int)imu::addr, (int)imu::mux_ch, (int)imu::streaming, (unsigned long)imu::n_gyro,
              (unsigned long)imu::n_acc, (unsigned long)imu::n_quat, (unsigned long)imu::n_drop,
              (unsigned long)imu::n_reset, imu::found, imu::lines, (int)imu::enc_ch);
    } else if (!strcasecmp(tok, "REBOOT")) {
        if (enabled) {
            reply("NACK REBOOT %lld enabled (send DISABLE first)", (long long)t);
            return;
        }
        reply("ACK REBOOT %lld", (long long)t);
        delay(100);
        ESP.restart();
    } else if (!strcasecmp(tok, "ACC")) {  // 1.3.3: ACC <step Hz/s>, RAM only (reboot = NVS value again)
        const char* v = strtok(nullptr, " \t\r\n");
        const long acc = v ? strtol(v, nullptr, 10) : 0;
        if (enabled) {
            reply("NACK ACC %lld enabled (send DISABLE first)", (long long)t);
        } else if (acc < 100 || acc > 100000) {
            reply("NACK ACC %lld range 100..100000", (long long)t);
        } else {
            cfg.max_acc = (uint32_t)acc;
            for (auto* m : motors)
                if (m) m->setAcceleration(cfg.max_acc);
            reply("ACK ACC %lld max_acc=%lu", (long long)t, (unsigned long)cfg.max_acc);
        }
    } else if (!strcasecmp(tok, "FLIP")) {  // FLIP [mask]: bit i = motor i's connector reversed (STEP<->ENA)
        const char* v = strtok(nullptr, " \t\r\n");
        if (!v) {
            reply("FLIP %lld mask=%u (bits M0=FL M1=RL M2=FR M3=RR)", (long long)t, (unsigned)cfg.flip);
            return;
        }
        char* end = nullptr;
        const long mask = strtol(v, &end, 0);
        Preferences p;
        if (enabled) {
            reply("NACK FLIP %lld enabled (send DISABLE first)", (long long)t);
        } else if (end == v || *end != '\0' || mask < 0 || mask > 15) {
            reply("NACK FLIP %lld mask 0..15", (long long)t);
        } else if (!p.begin("holodex", false)) {
            reply("ERR FLIP nvs open failed");
        } else {
            p.putUChar("flip", (uint8_t)mask);
            p.end();
            reply("ACK FLIP %lld mask=%ld (REBOOT to apply)", (long long)t, mask);
        }
    } else if (!strcasecmp(tok, "SIGN")) {  // SIGN [mask]: bit i = motor i's electrical + rolls its wheel backward
        const char* v = strtok(nullptr, " \t\r\n");
        if (!v) {
            reply("SIGN %lld mask=%u (bits M0=FL M1=RL M2=FR M3=RR)", (long long)t, (unsigned)cfg.sign);
            return;
        }
        char* end = nullptr;
        const long mask = strtol(v, &end, 0);
        Preferences p;
        if (enabled) {
            reply("NACK SIGN %lld enabled (send DISABLE first)", (long long)t);
        } else if (end == v || *end != '\0' || mask < 0 || mask > 15) {
            reply("NACK SIGN %lld mask 0..15", (long long)t);
        } else if (!p.begin("holodex", false)) {
            reply("ERR SIGN nvs open failed");
        } else {
            p.putUChar("sign", (uint8_t)mask);
            p.end();
            reply("ACK SIGN %lld mask=%ld (REBOOT to apply)", (long long)t, mask);
        }
    } else if (!strcasecmp(tok, "LIM")) {
        // 2.3.0: LIM <max_hz> <max_acc> <max_vx> <max_vy> <max_w> -> NVS and RAM at once (no REBOOT); LIM RESET drops
        // the NVS keys (defaults on the next REBOOT); bare LIM prints. Added to match the sim (25 rad/s, 50 rad/s^2).
        const char* a[5];
        for (auto& x : a) x = strtok(nullptr, " \t\r\n");
        if (!a[0]) {
            reply("LIM %lld max_hz=%lu max_acc=%lu max_vx=%.3f max_vy=%.3f max_w=%.3f", (long long)t,
                  (unsigned long)cfg.max_hz, (unsigned long)cfg.max_acc, cfg.max_vx, cfg.max_vy, cfg.max_w);
            return;
        }
        Preferences p;
        if (enabled) {
            reply("NACK LIM %lld enabled (send DISABLE first)", (long long)t);
        } else if (!strcasecmp(a[0], "RESET")) {
            if (!p.begin("holodex", false)) { reply("ERR LIM nvs open failed"); return; }
            for (const char* k : {"max_hz", "max_acc", "max_vx", "max_vy", "max_w"}) p.remove(k);
            p.end();
            reply("ACK LIM %lld reset (REBOOT to apply defaults)", (long long)t);
        } else if (!a[4]) {
            reply("NACK LIM %lld usage: LIM max_hz max_acc max_vx max_vy max_w | LIM RESET", (long long)t);
        } else {
            const long hz = strtol(a[0], nullptr, 10), acc = strtol(a[1], nullptr, 10);
            const float vx = strtof(a[2], nullptr), vy = strtof(a[3], nullptr), w = strtof(a[4], nullptr);
            if (hz < 100 || hz > 40000 || acc < 100 || acc > 100000 || !(vx > 0.f && vx < 2.f) ||
                !(vy > 0.f && vy < 2.f) || !(w > 0.f && w < 10.f)) {
                reply("NACK LIM %lld range hz 100..40000 acc 100..100000 vx,vy 0..2 w 0..10", (long long)t);
            } else if (!p.begin("holodex", false)) {
                reply("ERR LIM nvs open failed");
            } else {
                p.putUInt("max_hz", (uint32_t)hz); p.putUInt("max_acc", (uint32_t)acc);
                p.putFloat("max_vx", vx); p.putFloat("max_vy", vy); p.putFloat("max_w", w);
                p.end();
                cfg.max_hz = (uint32_t)hz; cfg.max_acc = (uint32_t)acc;
                cfg.max_vx = vx; cfg.max_vy = vy; cfg.max_w = w;
                for (auto* m : motors)
                    if (m) m->setAcceleration(cfg.max_acc);
                reply("ACK LIM %lld max_hz=%lu max_acc=%lu max_vx=%.3f max_vy=%.3f max_w=%.3f", (long long)t,
                      (unsigned long)cfg.max_hz, (unsigned long)cfg.max_acc, cfg.max_vx, cfg.max_vy, cfg.max_w);
            }
        }
    } else if (!strcasecmp(tok, "LEDSCAN")) {  // LEDSCAN [from] [to] [ms]: WS2812 white on each free GPIO in turn
        const char* a1 = strtok(nullptr, " \t\r\n");
        const char* a2 = strtok(nullptr, " \t\r\n");
        const char* a3 = strtok(nullptr, " \t\r\n");
        const int g0 = a1 ? atoi(a1) : 0, g1 = a2 ? atoi(a2) : 54, ms = a3 ? atoi(a3) : 1500;
        if (enabled) {
            reply("NACK LEDSCAN %lld enabled (send DISABLE first)", (long long)t);
            return;
        }
        const int keep = status_led::pin;
        for (int g = g0; g <= g1 && g <= 54; ++g) {
            bool used = g == 24 || g == 25 || g == imu::SCL_PIN || g == imu::sda_pin;  // 24/25: USB-Serial-JTAG
            for (const auto& p : pins) used |= g == p.step || g == p.dir || g == p.ena;
            if (used) continue;
            Serial.printf("LEDSCAN gpio=%d\n", g);
            Serial.flush();
            status_led::begin(g);
            status_led::write(40, 40, 40);
            delay(ms);
            status_led::write(0, 0, 0);
            pinMode(g, INPUT);
        }
        status_led::begin(keep);
        reply("ACK LEDSCAN %lld done", (long long)t);
    } else if (!strcasecmp(tok, "LEDSET")) {  // LEDSET <gpio> r g b: one WS2812 frame on any free GPIO (LED hunt)
        float v[4];
        if (!parseFloats(4, v)) {
            reply("ERR LEDSET usage: LEDSET gpio r g b");
            return;
        }
        const int g = (int)v[0];
        bool used = g < 0 || g > 54 || g == 24 || g == 25 || g == imu::SCL_PIN || g == imu::sda_pin;
        for (const auto& p : pins) used |= g == p.step || g == p.dir || g == p.ena;
        if (enabled || used) {
            reply("NACK LEDSET %lld %s", (long long)t, enabled ? "enabled" : "pin in use");
            return;
        }
        const int keep = status_led::pin;
        status_led::pin = g;
        pinMode(g, OUTPUT);
        digitalWrite(g, LOW);
        delayMicroseconds(100);  // WS2812 reset before the frame
        status_led::write((uint8_t)v[1], (uint8_t)v[2], (uint8_t)v[3]);
        status_led::pin = keep;
        reply("ACK LEDSET %lld gpio=%d", (long long)t, g);
    } else if (!strcasecmp(tok, "LEDID")) {  // every free GPIO at once: colour = place in its group, blinks = group
        if (enabled) {
            reply("NACK LEDID %lld enabled (send DISABLE first)", (long long)t);
            return;
        }
        static const uint8_t COL[7][3] = {{60, 0, 0}, {0, 60, 0}, {0, 0, 60}, {60, 60, 0},
                                          {0, 60, 60}, {60, 0, 60}, {40, 40, 40}};
        static const char* NAME[7] = {"red", "green", "blue", "yellow", "cyan", "magenta", "white"};
        int cand[56], nc = 0;
        for (int g = 0; g <= 54; ++g) {
            bool used = g == 24 || g == 25 || g == imu::SCL_PIN || g == imu::sda_pin;  // 24/25: USB-Serial-JTAG
            for (const auto& p : pins) used |= g == p.step || g == p.dir || g == p.ena;
            if (!used) cand[nc++] = g;
        }
        for (int i = 0; i < nc; ++i) Serial.printf("LEDID gpio=%d -> %s x%d\n", cand[i], NAME[i % 7], i / 7 + 1);
        Serial.flush();
        const int keep = status_led::pin;
        for (int i = 0; i < nc; ++i) {
            status_led::begin(cand[i]);
            status_led::write(0, 0, 0);
        }
        for (int grp = 0; grp * 7 < nc; ++grp) {
            for (int k = 0; k <= grp; ++k) {
                for (int i = grp * 7; i < nc && i < grp * 7 + 7; ++i) {
                    status_led::pin = cand[i];
                    status_led::write(COL[i % 7][0], COL[i % 7][1], COL[i % 7][2]);
                }
                delay(500);
                for (int i = grp * 7; i < nc && i < grp * 7 + 7; ++i) {
                    status_led::pin = cand[i];
                    status_led::write(0, 0, 0);
                }
                delay(500);
            }
            delay(2000);
        }
        for (int i = 0; i < nc; ++i) pinMode(cand[i], INPUT);
        status_led::begin(keep);
        reply("ACK LEDID %lld done", (long long)t);
    } else if (!strcasecmp(tok, "LED")) {  // LED [gpio|-1]: GPIO of the RGB status LED
        const char* v = strtok(nullptr, " \t\r\n");
        if (!v) {
            reply("LED %lld gpio=%d", (long long)t, (int)status_led::pin);
            return;
        }
        char* end = nullptr;
        const long g = strtol(v, &end, 10);
        Preferences p;
        if (enabled) {
            reply("NACK LED %lld enabled (send DISABLE first)", (long long)t);
        } else if (end == v || *end != '\0' || g < -1 || g > 54) {
            reply("NACK LED %lld gpio -1..54", (long long)t);
        } else if (!p.begin("holodex", false)) {
            reply("ERR LED nvs open failed");
        } else {
            p.putChar("led", (int8_t)g);
            p.end();
            reply("ACK LED %lld gpio=%ld (REBOOT to apply)", (long long)t, g);
        }
    } else if (!strcasecmp(tok, "CFG")) {
        reply("CFG %lld fw=%s r=%.4f lx=%.4f ly=%.4f spr=%.0f max_vx=%.3f max_vy=%.3f max_w=%.3f "
              "max_hz=%lu max_acc=%lu inv=%d,%d,%d ms=%d,%d,%d,%d flip=%u sign=%u nvs=%d",
              (long long)t, FW_NAME, cfg.r_m, cfg.lx_m, cfg.ly_m, cfg.spr, cfg.max_vx, cfg.max_vy,
              cfg.max_w, (unsigned long)cfg.max_hz, (unsigned long)cfg.max_acc, cfg.inv_vx,
              cfg.inv_vy, cfg.inv_w, cfg.ms[0], cfg.ms[1], cfg.ms[2], cfg.ms[3], (unsigned)cfg.flip, (unsigned)cfg.sign, cfg.from_nvs);
    } else {
        reply("ERR unknown %s", tok);
    }
}

// ---------------------------------------------------------------------------
void setup() {
    // Drivers disabled before anything else (ENA active-LOW -> HIGH = disabled). The flip mask lives in NVS, so it is
    // read first (a few ms); until then both ends of a possibly reversed connector are held HIGH.
    for (const auto& p : PINS) {
        pinMode(p.ena, OUTPUT);
        digitalWrite(p.ena, HIGH);
        pinMode(p.step, OUTPUT);
        digitalWrite(p.step, HIGH);
    }
    cfg.load();
    for (int i = 0; i < 4; ++i) {
        if (cfg.flip >> i & 1) std::swap(pins[i].step, pins[i].ena);
        cfg.ms[i] = (cfg.sign >> i & 1) ? -1 : 1;
    }

    Serial.setTxTimeoutMs(0);  // never block the loop (and the watchdog) when nobody reads the port
    Serial.setRxBufferSize(1024);
    // 2.3.1: 256 B default TX ring + timeout 0 dropped ~2/3 of the IMU stream and cut lines mid-token (2026-12-17)
    Serial.setTxBufferSize(16384);
    Serial.begin(115200);
    delay(200);
    Serial.printf("\n=== %s ===\n", FW_NAME);

    Serial.printf("[CFG] nvs=%d r=%.4f lx=%.4f ly=%.4f spr=%.0f max_hz=%lu max_acc=%lu "
                  "max_v=(%.2f,%.2f,%.2f) inv=%d,%d,%d ms=%d,%d,%d,%d wd=%dms\n",
                  cfg.from_nvs, cfg.r_m, cfg.lx_m, cfg.ly_m, cfg.spr, (unsigned long)cfg.max_hz,
                  (unsigned long)cfg.max_acc, cfg.max_vx, cfg.max_vy, cfg.max_w, cfg.inv_vx,
                  cfg.inv_vy, cfg.inv_w, cfg.ms[0], cfg.ms[1], cfg.ms[2], cfg.ms[3],
                  CMD_TIMEOUT_MS);

    engine.init();
    for (int i = 0; i < 4; ++i) {
        FastAccelStepper* m = engine.stepperConnectToPin(pins[i].step);
        if (!m) {
            Serial.printf("[MOT] M%d FAILED step pin %d\n", i, pins[i].step);
            continue;
        }
        m->setDirectionPin(pins[i].dir, true, 300);  // 300 us DIR setup (legacy)
        m->setEnablePin(pins[i].ena, true);          // active LOW
        m->setAutoEnable(false);
        m->disableOutputs();
        m->setAcceleration(cfg.max_acc);
        motors[i] = m;
        Serial.printf("[MOT] M%d ok step=%d dir=%d ena=%d\n", i, pins[i].step, pins[i].dir,
                      pins[i].ena);
    }
    enabled = false;
    bool led_clash = false;
    for (const auto& p : pins) led_clash |= cfg.led == p.step || cfg.led == p.dir || cfg.led == p.ena;
    led_clash |= cfg.led == imu::SCL_PIN || cfg.led == imu::sda_pin;
    status_led::begin(led_clash ? -1 : cfg.led);
    status_led::show(status_led::RED);
    Serial.printf("[LED] gpio=%d%s\n", (int)cfg.led, led_clash ? " clashes with a motor/I2C pin: off" : "");
    imu::wheel_pos = [](int i) -> long { return motors[i] ? cfg.ms[i] * (long)motors[i]->getCurrentPosition() : 0; };
    imu::begin();
    Serial.println("[MOT] motors DISABLED at boot (send ENABLE)");

    link_was_up = HWCDC::isPlugged();
}

/** All commands arrive over USB, one per line (wifi_test took motion commands over UDP only). */
static void pollSerial() {
    static char line[256];
    static size_t n = 0;
    while (Serial.available()) {
        const char c = (char)Serial.read();
        if (c != '\n' && c != '\r') {
            if (n < sizeof(line) - 1) line[n++] = c;
            continue;
        }
        line[n] = '\0';
        if (n) handlePacket(line);
        n = 0;
    }
}

void loop() {
    pollSerial();

    char imu_buf[1400];
    for (int k = 0; k < 4 && imu::streaming; ++k) {
        if (Serial.availableForWrite() < (int)sizeof(imu_buf) + 1) break;  // 2.3.1: whole lines only, rest waits in the queue
        const size_t n = imu::drain(imu_buf, sizeof(imu_buf));
        if (!n) break;
        Serial.write(reinterpret_cast<const uint8_t*>(imu_buf), n);
        Serial.write('\n');
    }

    const int64_t t = nowUs();

    // Command watchdog
    if (wd_armed && last_motion_us >= 0 && t - last_motion_us > (int64_t)CMD_TIMEOUT_MS * 1000) {
        stopAll(false, "watchdog");
        ++wd_trips;
        Serial.println("[MOT] watchdog stop");
    }

    // Link loss: the host stopped polling the USB port (unplugged, or the Orange Pi went down)
    // 2.2.1: host SOFs (usb_serial_jtag_is_connected), not (bool)Serial: with setTxTimeoutMs(0) HWCDC marks itself
    // disconnected whenever one write does not fit the TX ring, so (bool)Serial flickered while driving (link_stops=3
    // at 0.35 m/s, 2026-12-16). A hung host program is the 500 ms command watchdog's job.
    // 2.2.2: isPlugged() itself still reads false for a few ms while driving (link_stops 2 at 0.70 m/s and 2 at
    // 0.35 m/s strafe, 2026-12-17, with ttyACM never dropping on the Orange Pi), so loss must last LINK_LOSS_US.
    const bool raw_up = HWCDC::isPlugged();
    if (raw_up) link_down_since_us = -1;
    else if (link_down_since_us < 0) link_down_since_us = t;
    const bool up = raw_up || t - link_down_since_us < LINK_LOSS_US;
    if (!up && (wd_armed || anyRunning())) {
        stopAll(false, "link");
        ++link_stops;
    }
    if (up != link_was_up) {
        link_was_up = up;
        Serial.printf("[NET] usb %s\n", up ? "connected" : "lost");
    }

    const uint32_t ms = millis();
    // LED: red = no host talking (USB down or no command for LINK_IDLE_MS), blue = motors off, green = motors on
    const bool talking = up && any_cmd && ms - last_cmd_ms < LINK_IDLE_MS;
    status_led::show(!talking ? status_led::RED : enabled ? status_led::GREEN : status_led::BLUE);

    static uint32_t last_info = 0;
    if (ms - last_info > 10000) {
        last_info = ms;
        Serial.printf("[INFO] en=%d wd_trips=%lu link_stops=%lu\n", enabled, (unsigned long)wd_trips,
                      (unsigned long)link_stops);
        Serial.printf("[IMU] ok=%d addr=0x%02X mux_ch=%d resets=%lu i2c=%s lines=%s\n", imu::addr != 0,
                      (int)imu::addr, (int)imu::mux_ch, (unsigned long)imu::n_reset, imu::found, imu::lines);
    }
    delay(1);
}
