// HoloDex (old chassis) Wi-Fi/UDP test firmware.
//
// Four STEP/DIR/ENA stepper drivers driven by FastAccelStepper, commanded over a
// plain-text UDP protocol (see README.md). No encoders: the wheel motion reported back is
// what was commanded / generated as step pulses. Optional BNO086 (v1.3, imu.hpp).
//
// Pin mapping, stepper setup, kinematic sign patterns and config values are taken
// from the legacy firmware (branch legacy/main, firmware/src).

#include <Arduino.h>
#include <FastAccelStepper.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <ArduinoOTA.h>
#include <esp_timer.h>
#include <esp_wpa2.h>

#include <cmath>
#include <cstdarg>
#include <cstdlib>
#include <cstring>

#include "imu.hpp"
#include "soc/rtc_cntl_reg.h"
#include "soc/soc.h"

#ifndef UDP_PORT
#define UDP_PORT 4210
#endif
#ifndef CMD_TIMEOUT_MS
#define CMD_TIMEOUT_MS 500
#endif
#ifndef STA_CONNECT_TIMEOUT_MS
#define STA_CONNECT_TIMEOUT_MS 15000
#endif
#ifndef WHEEL_RADIUS_M
#define WHEEL_RADIUS_M 0.06f  // new 12 cm wheels (legacy NVS r_m=0.05 is ignored on purpose)
#endif
#ifndef STA_LOST_AP_MS
#define STA_LOST_AP_MS 30000  // STA down this long -> also raise the SoftAP (AP+STA) as a way back in
#endif
#ifndef WIFI_TX_POWER
#define WIFI_TX_POWER WIFI_POWER_8_5dBm  // legacy value (brownout-safe on weak supplies)
#endif

static const char* AP_SSID = "HoloDex";
static const char* AP_PASS = "holodex123";
static const int LED_PIN = 2;
static const char* FW_NAME = "holodex-wifi-test 1.3.3";
static const char* MDNS_HOST = "holodex-esp";  // holodex.local is the Orange Pi

// ---------------------------------------------------------------------------
// Hardware (legacy main.cpp). Enable is active-LOW (TB6600/A4988/DRV8825).
struct MotorPins {
    int step, dir, ena;
};
static const MotorPins PINS[4] = {
    {19, 18, 17},  // M0
    {27, 14, 13},  // M1
    {23, 22, 32},  // M2
    {33, 25, 26},  // M3
};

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
static const float KX[4] = {-1.f, -1.f, +1.f, +1.f};
static const float KY[4] = {+1.f, -1.f, +1.f, -1.f};
static const float KW[4] = {+1.f, +1.f, +1.f, +1.f};

// ---------------------------------------------------------------------------
// Config: legacy defaults, overridden read-only from NVS namespace "holodex".
struct Config {
    char sta_ssid[33] = "";
    char sta_pass[65] = "";
    char sta_user[65] = "";  // non-empty -> WPA2-Enterprise (PEAP/TTLS, identity = username)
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
    bool from_nvs = false;

    void load() {
        Preferences p;
        if (p.begin("holodex", true)) {
            from_nvs = true;
            if (p.isKey("sta_ssid")) p.getString("sta_ssid", sta_ssid, sizeof(sta_ssid));
            if (p.isKey("sta_pass")) p.getString("sta_pass", sta_pass, sizeof(sta_pass));
            if (p.isKey("sta_user")) p.getString("sta_user", sta_user, sizeof(sta_user));
            if (p.isKey("lx_m")) lx_m = p.getFloat("lx_m", lx_m);
            if (p.isKey("ly_m")) ly_m = p.getFloat("ly_m", ly_m);
            if (p.isKey("spr")) spr = p.getFloat("spr", spr);
            if (p.isKey("max_vx")) max_vx = p.getFloat("max_vx", max_vx);
            if (p.isKey("max_vy")) max_vy = p.getFloat("max_vy", max_vy);
            if (p.isKey("max_w")) max_w = p.getFloat("max_w", max_w);
            if (p.isKey("max_hz")) max_hz = p.getUInt("max_hz", max_hz);
            if (p.isKey("max_acc")) max_acc = p.getUInt("max_acc", max_acc);
            // legacy inv_* / ms* keys are NOT read: the sign tables above encode the measured wiring
            p.end();
        }
#ifdef STA_SSID
        strncpy(sta_ssid, STA_SSID, sizeof(sta_ssid) - 1);
#ifdef STA_PASS
        strncpy(sta_pass, STA_PASS, sizeof(sta_pass) - 1);
#else
        sta_pass[0] = '\0';
#endif
#endif
        // Sanity: fall back to legacy defaults on nonsense values.
        if (!(r_m > 0.005f && r_m < 0.5f)) r_m = WHEEL_RADIUS_M;
        if (!(lx_m > 0.01f && lx_m < 1.f)) lx_m = 0.19f;
        if (!(ly_m > 0.01f && ly_m < 1.f)) ly_m = 0.195f;
        if (!(spr >= 200.f && spr <= 102400.f)) spr = 6400.f;
        if (max_hz < 100 || max_hz > 40000) max_hz = 12000;
        if (max_acc < 100 || max_acc > 30000) max_acc = 6000;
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

// Network state
static WiFiUDP udp;
static bool net_sta = false;  // true: STA, false: SoftAP
static bool ap_fallback = false;  // STA mode, link lost > STA_LOST_AP_MS: SoftAP raised as well
static uint32_t sta_down_since = 0;
static bool link_was_up = false;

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

/**
 * Apply signed step rates. Accelerations are proportional to each wheel's speed
 * change so all wheels reach their targets together (legacy behaviour).
 */
static void applyHz(const float hz[4]) {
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
        if (fabsf(h) < 1.f) h = 0.f;
        target_hz[i] = h;
        if (!m) continue;
        uint32_t acc = (uint32_t)((float)cfg.max_acc * delta[i] / max_delta);
        if (acc < cfg.max_acc / 20) acc = cfg.max_acc / 20;  // tiny-delta wheels still settle quickly
        if (acc < 100) acc = 100;
        m->setAcceleration(acc);
        if (h == 0.f) {
            m->stopMove();
            continue;
        }
        nonzero = true;
        m->setSpeedInHz((uint32_t)lroundf(fabsf(h)));
        if (h > 0.f) {
            m->runForward();
        } else {
            m->runBackward();
        }
    }
    wd_armed = nonzero;
}

static void setEnabled(bool on) {
    if (!on) {
        stopAll(true, "disable");
    }
    for (int i = 0; i < 4; ++i) {
        if (!motors[i]) continue;
        if (on) {
            motors[i]->enableOutputs();
        } else {
            motors[i]->disableOutputs();
        }
    }
    enabled = on;
    digitalWrite(LED_PIN, on ? HIGH : LOW);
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
        hz[i] = cfg.ms[i] * k * (KX[i] * vx + KY[i] * vy + KW[i] * lw * wz);
    }
    return limitHz(hz) || clamped;
}

// ---------------------------------------------------------------------------
// UDP protocol
static char seq_prefix[24] = "";
static IPAddress imu_ip;  // who asked for the IMU stream
static uint16_t imu_port = 0;
static bool from_serial = false;  // the command being handled came from the USB serial port

static void reply(const char* fmt, ...) {
    char buf[384];
    int n = snprintf(buf, sizeof(buf), "%s", seq_prefix);
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf + n, sizeof(buf) - n, fmt, ap);
    va_end(ap);
    if (from_serial) {
        Serial.println(buf);
        return;
    }
    udp.beginPacket(udp.remoteIP(), udp.remotePort());
    udp.write(reinterpret_cast<const uint8_t*>(buf), strlen(buf));
    udp.endPacket();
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

static void handleMotion(const char* name, const float hz_in[4], bool clamped, int64_t t) {
    if (!enabled) {
        reply("NACK %s %lld disabled", name, (long long)t);
        return;
    }
    float hz[4] = {hz_in[0], hz_in[1], hz_in[2], hz_in[3]};
    last_motion_us = t;
    applyHz(hz);
    reply("ACK %s %lld %.0f %.0f %.0f %.0f%s", name, (long long)t, target_hz[0], target_hz[1],
          target_hz[2], target_hz[3], clamped ? " clamped" : "");
}

/** In-place %XX decoding, so SSIDs/passwords with spaces can travel as one token (%20). */
static void pctDecode(char* s) {
    char* o = s;
    for (char* i = s; *i; ++i) {
        if (i[0] == '%' && isxdigit((unsigned char)i[1]) && isxdigit((unsigned char)i[2])) {
            const char h[3] = {i[1], i[2], 0};
            *o++ = (char)strtol(h, nullptr, 16);
            i += 2;
        } else {
            *o++ = *i;
        }
    }
    *o = '\0';
}

/**
 * WIFI SHOW | WIFI SET <ssid> <pass> [user] | WIFI CLEAR. Credentials go to NVS ("holodex") and take effect
 * after REBOOT. Tokens are %-decoded; pass "-" for an open network. Refused while motors are enabled.
 */
static void handleWifi(int64_t t) {
    char* sub = strtok(nullptr, " \t\r\n");
    if (!sub || !strcasecmp(sub, "SHOW")) {
        reply("WIFI %lld mode=%s ip=%s rssi=%d ssid=%s user=%s pass=%s ap_fallback=%d host=%s.local",
              (long long)t, net_sta ? "STA" : "AP",
              (net_sta ? WiFi.localIP() : WiFi.softAPIP()).toString().c_str(),
              net_sta ? (int)WiFi.RSSI() : 0, cfg.sta_ssid[0] ? cfg.sta_ssid : "-",
              cfg.sta_user[0] ? cfg.sta_user : "-", cfg.sta_pass[0] ? "set" : "-", ap_fallback,
              MDNS_HOST);
        return;
    }
    if (enabled) {
        reply("NACK WIFI %lld enabled (send DISABLE first)", (long long)t);
        return;
    }
    Preferences p;
    if (!p.begin("holodex", false)) {
        reply("ERR WIFI nvs open failed");
        return;
    }
    if (!strcasecmp(sub, "CLEAR")) {
        p.remove("sta_ssid");
        p.remove("sta_pass");
        p.remove("sta_user");
        p.end();
        cfg.sta_ssid[0] = cfg.sta_pass[0] = cfg.sta_user[0] = '\0';
        reply("ACK WIFI %lld cleared (REBOOT -> SoftAP)", (long long)t);
        return;
    }
    if (strcasecmp(sub, "SET")) {
        p.end();
        reply("ERR WIFI usage: WIFI SHOW | WIFI SET <ssid> <pass|-> [user] | WIFI CLEAR (%%20 = space)");
        return;
    }
    char* ssid = strtok(nullptr, " \t\r\n");
    char* pass = strtok(nullptr, " \t\r\n");
    char* user = strtok(nullptr, " \t\r\n");
    if (!ssid || !pass) {
        p.end();
        reply("ERR WIFI usage: WIFI SET <ssid> <pass|-> [user]");
        return;
    }
    pctDecode(ssid);
    pctDecode(pass);
    if (user) pctDecode(user);
    if (!strcmp(pass, "-")) pass[0] = '\0';
    if (strlen(ssid) > 32 || strlen(pass) > 64 || (user && strlen(user) > 64)) {
        p.end();
        reply("ERR WIFI too long (ssid<=32, pass/user<=64)");
        return;
    }
    p.putString("sta_ssid", ssid);
    p.putString("sta_pass", pass);
    if (user && user[0]) {
        p.putString("sta_user", user);
    } else {
        p.remove("sta_user");
    }
    p.end();
    strncpy(cfg.sta_ssid, ssid, sizeof(cfg.sta_ssid) - 1);
    strncpy(cfg.sta_pass, pass, sizeof(cfg.sta_pass) - 1);
    strncpy(cfg.sta_user, user ? user : "", sizeof(cfg.sta_user) - 1);
    reply("ACK WIFI %lld saved ssid=%s user=%s (REBOOT to join)", (long long)t, ssid,
          user && user[0] ? user : "-");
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
        handleMotion("V", hz, c, t);
    } else if (!strcasecmp(tok, "W")) {
        float w[4];
        if (!parseFloats(4, w)) {
            reply("ERR W usage: W w0 w1 w2 w3 (rad/s)");
            return;
        }
        float hz[4];
        for (int i = 0; i < 4; ++i) hz[i] = w[i] * cfg.hzPerRadS();
        const bool c = limitHz(hz);
        handleMotion("W", hz, c, t);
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
            act[i] = motors[i] ? motors[i]->getCurrentSpeedInMilliHz() * 1e-3f : 0.f;
            pos[i] = motors[i] ? (long)motors[i]->getCurrentPosition() : 0;
        }
        const long age = last_motion_us < 0 ? -1 : (long)((t - last_motion_us) / 1000);
        reply("STATUS %lld en=%d up_ms=%lu age_ms=%ld cmd_hz=%.0f,%.0f,%.0f,%.0f "
              "act_hz=%.0f,%.0f,%.0f,%.0f pos=%ld,%ld,%ld,%ld net=%s ip=%s rssi=%d "
              "wd_ms=%d wd_trips=%lu link_stops=%lu stop=%s",
              (long long)t, enabled ? 1 : 0, (unsigned long)millis(), age, target_hz[0],
              target_hz[1], target_hz[2], target_hz[3], act[0], act[1], act[2], act[3], pos[0],
              pos[1], pos[2], pos[3], net_sta ? "STA" : "AP",
              (net_sta ? WiFi.localIP() : WiFi.softAPIP()).toString().c_str(),
              net_sta ? (int)WiFi.RSSI() : 0,
              CMD_TIMEOUT_MS, (unsigned long)wd_trips, (unsigned long)link_stops, stop_reason);
    } else if (!strcasecmp(tok, "IMU")) {  // IMU [ON|OFF]
        char* sub = strtok(nullptr, " \t\r\n");
        if (sub && !strcasecmp(sub, "ON")) {
            imu_ip = udp.remoteIP();
            imu_port = udp.remotePort();
            xQueueReset(imu::queue);
            imu::streaming = true;
        } else if (sub && !strcasecmp(sub, "OFF")) {
            imu::streaming = false;
        }
        reply("IMU %lld ok=%d addr=0x%02X mux_ch=%d stream=%d gyro=%lu acc=%lu quat=%lu dropped=%lu resets=%lu i2c=%s lines=%s",
              (long long)t, imu::addr != 0, (int)imu::addr, (int)imu::mux_ch, (int)imu::streaming, (unsigned long)imu::n_gyro,
              (unsigned long)imu::n_acc, (unsigned long)imu::n_quat, (unsigned long)imu::n_drop,
              (unsigned long)imu::n_reset, imu::found, imu::lines);
    } else if (!strcasecmp(tok, "WIFI")) {
        handleWifi(t);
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
        } else if (acc < 100 || acc > 30000) {
            reply("NACK ACC %lld range 100..30000", (long long)t);
        } else {
            cfg.max_acc = (uint32_t)acc;
            for (auto* m : motors)
                if (m) m->setAcceleration(cfg.max_acc);
            reply("ACK ACC %lld max_acc=%lu", (long long)t, (unsigned long)cfg.max_acc);
        }
    } else if (!strcasecmp(tok, "CFG")) {
        reply("CFG %lld fw=%s r=%.4f lx=%.4f ly=%.4f spr=%.0f max_vx=%.3f max_vy=%.3f max_w=%.3f "
              "max_hz=%lu max_acc=%lu inv=%d,%d,%d ms=%d,%d,%d,%d nvs=%d",
              (long long)t, FW_NAME, cfg.r_m, cfg.lx_m, cfg.ly_m, cfg.spr, cfg.max_vx, cfg.max_vy,
              cfg.max_w, (unsigned long)cfg.max_hz, (unsigned long)cfg.max_acc, cfg.inv_vx,
              cfg.inv_vy, cfg.inv_w, cfg.ms[0], cfg.ms[1], cfg.ms[2], cfg.ms[3], cfg.from_nvs);
    } else {
        reply("ERR unknown %s", tok);
    }
}

// ---------------------------------------------------------------------------
// Wi-Fi
static void startAp() {
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
    WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1),
                      IPAddress(255, 255, 255, 0));
    WiFi.setTxPower(WIFI_TX_POWER);
    const bool ok = WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 4);
    net_sta = false;
    Serial.printf("[NET] SoftAP %s ssid=%s pass=%s ip=%s\n", ok ? "up" : "FAILED", AP_SSID,
                  AP_PASS, WiFi.softAPIP().toString().c_str());
}

static void startNetwork() {
    WiFi.persistent(false);
    if (cfg.sta_ssid[0] != '\0') {
        WiFi.setHostname(MDNS_HOST);  // before mode(): applied when STA starts
        WiFi.mode(WIFI_STA);
        WiFi.setSleep(false);  // modem sleep held packets for the next beacon: 50 ms median round trip, 150 ms peaks
        WiFi.setTxPower(WIFI_TX_POWER);
        WiFi.setAutoReconnect(true);
        if (cfg.sta_user[0]) {
            // WPA2-Enterprise (eduroam-style PEAP/TTLS-MSCHAPv2), no CA check (test firmware).
            WiFi.begin(cfg.sta_ssid, WPA2_AUTH_PEAP, cfg.sta_user, cfg.sta_user, cfg.sta_pass);
        } else {
            WiFi.begin(cfg.sta_ssid, cfg.sta_pass[0] ? cfg.sta_pass : nullptr);
        }
        Serial.printf("[NET] STA connecting to '%s'%s", cfg.sta_ssid,
                      cfg.sta_user[0] ? " (enterprise)" : "");
        const uint32_t t0 = millis();
        while (WiFi.status() != WL_CONNECTED && millis() - t0 < STA_CONNECT_TIMEOUT_MS) {
            delay(250);
            Serial.print('.');
        }
        Serial.println();
        if (WiFi.status() == WL_CONNECTED) {
            net_sta = true;
            Serial.printf("[NET] STA connected ip=%s rssi=%d\n",
                          WiFi.localIP().toString().c_str(), (int)WiFi.RSSI());
        } else {
            Serial.println("[NET] STA failed -> SoftAP fallback");
            startAp();
        }
    } else {
        Serial.println("[NET] no STA credentials -> SoftAP");
        startAp();
    }
    udp.begin(UDP_PORT);
    Serial.printf("[NET] mode=%s ip=%s udp=%d\n", net_sta ? "STA" : "AP",
                  (net_sta ? WiFi.localIP() : WiFi.softAPIP()).toString().c_str(), UDP_PORT);
}

static bool linkUp() {
    if (net_sta) return WiFi.status() == WL_CONNECTED;
    return WiFi.softAPgetStationNum() > 0;
}

/** STA mode only: lost for STA_LOST_AP_MS -> raise the SoftAP too (AP+STA), STA keeps reconnecting. */
static void staFallback(bool up) {
    if (!net_sta || ap_fallback) return;
    if (up) {
        sta_down_since = 0;
        return;
    }
    if (sta_down_since == 0) sta_down_since = millis() | 1;
    if (millis() - sta_down_since < STA_LOST_AP_MS) return;
    WiFi.mode(WIFI_AP_STA);
    WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1),
                      IPAddress(255, 255, 255, 0));
    const bool ok = WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 4);
    ap_fallback = true;
    Serial.printf("[NET] STA lost %d s -> SoftAP %s too (192.168.4.1)\n", STA_LOST_AP_MS / 1000,
                  ok ? "up" : "FAILED");
}

// ---------------------------------------------------------------------------
void setup() {
    // Drivers disabled before anything else (ENA active-LOW -> HIGH = disabled).
    for (const auto& p : PINS) {
        pinMode(p.ena, OUTPUT);
        digitalWrite(p.ena, HIGH);
    }
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);
    WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);  // legacy: avoid resets on Wi-Fi TX peaks

    Serial.begin(115200);
    delay(200);
    Serial.printf("\n=== %s ===\n", FW_NAME);

    cfg.load();
    Serial.printf("[CFG] nvs=%d r=%.4f lx=%.4f ly=%.4f spr=%.0f max_hz=%lu max_acc=%lu "
                  "max_v=(%.2f,%.2f,%.2f) inv=%d,%d,%d ms=%d,%d,%d,%d wd=%dms\n",
                  cfg.from_nvs, cfg.r_m, cfg.lx_m, cfg.ly_m, cfg.spr, (unsigned long)cfg.max_hz,
                  (unsigned long)cfg.max_acc, cfg.max_vx, cfg.max_vy, cfg.max_w, cfg.inv_vx,
                  cfg.inv_vy, cfg.inv_w, cfg.ms[0], cfg.ms[1], cfg.ms[2], cfg.ms[3],
                  CMD_TIMEOUT_MS);

    engine.init();
    for (int i = 0; i < 4; ++i) {
        FastAccelStepper* m = engine.stepperConnectToPin(PINS[i].step);
        if (!m) {
            Serial.printf("[MOT] M%d FAILED step pin %d\n", i, PINS[i].step);
            continue;
        }
        m->setDirectionPin(PINS[i].dir, true, 300);  // 300 us DIR setup (legacy)
        m->setEnablePin(PINS[i].ena, true);          // active LOW
        m->setAutoEnable(false);
        m->disableOutputs();
        m->setAcceleration(cfg.max_acc);
        motors[i] = m;
        Serial.printf("[MOT] M%d ok step=%d dir=%d ena=%d\n", i, PINS[i].step, PINS[i].dir,
                      PINS[i].ena);
    }
    enabled = false;
    imu::begin();
    Serial.println("[MOT] motors DISABLED at boot (send ENABLE)");

    startNetwork();
    link_was_up = linkUp();

    // OTA (v1.1): pio run -e ota -t upload, with the uploader joined to the robot's network.
    ArduinoOTA.setHostname(MDNS_HOST);  // also starts mDNS: holodex-esp.local
    ArduinoOTA.setPassword("holodex");
    ArduinoOTA.onStart([]() { stopAll(true, "ota"); setEnabled(false); Serial.println("[OTA] start"); });
    ArduinoOTA.onError([](ota_error_t e) { Serial.printf("[OTA] error %u\n", (unsigned)e); });
    ArduinoOTA.begin();
    Serial.println("[OTA] ready (password holodex)");
}

/** Setup over USB, one command per line: WIFI ..., IMU, STATUS, REBOOT. Motion commands are UDP only. */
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
        const bool allowed = !strncasecmp(line, "WIFI", 4) || !strcasecmp(line, "IMU") ||
                             !strcasecmp(line, "STATUS") || !strcasecmp(line, "REBOOT");
        if (n && allowed) {
            from_serial = true;
            handlePacket(line);
            from_serial = false;
        } else if (n) {
            Serial.println("ERR serial accepts: WIFI ... | IMU | STATUS | REBOOT");
        }
        n = 0;
    }
}

void loop() {
    ArduinoOTA.handle();
    pollSerial();
    // UDP commands
    for (int k = 0; k < 8; ++k) {
        const int n = udp.parsePacket();
        if (n <= 0) break;
        char buf[256];
        const int len = udp.read(buf, sizeof(buf) - 1);
        if (len <= 0) continue;
        buf[len] = '\0';
        handlePacket(buf);
    }

    char imu_buf[1400];
    for (int k = 0; k < 4 && imu::streaming; ++k) {
        const size_t n = imu::drain(imu_buf, sizeof(imu_buf));
        if (!n) break;
        udp.beginPacket(imu_ip, imu_port);
        udp.write(reinterpret_cast<const uint8_t*>(imu_buf), n);
        udp.endPacket();
    }

    const int64_t t = nowUs();

    // Command watchdog
    if (wd_armed && last_motion_us >= 0 && t - last_motion_us > (int64_t)CMD_TIMEOUT_MS * 1000) {
        stopAll(false, "watchdog");
        ++wd_trips;
        Serial.println("[MOT] watchdog stop");
    }

    // Link loss (in AP fallback a client on the SoftAP also counts as a link)
    const bool sta_up = linkUp();
    staFallback(sta_up);
    const bool up = sta_up || (ap_fallback && WiFi.softAPgetStationNum() > 0);
    if (!up && (wd_armed || anyRunning())) {
        stopAll(false, "link");
        ++link_stops;
        Serial.println("[MOT] link lost -> stop");
    }
    if (up != link_was_up) {
        link_was_up = up;
        if (net_sta) {
            Serial.printf("[NET] STA %s ip=%s\n", up ? "connected" : "lost",
                          WiFi.localIP().toString().c_str());
        } else {
            Serial.printf("[NET] AP clients=%d\n", (int)WiFi.softAPgetStationNum());
        }
    }

    // LED: solid = enabled; slow blink = disabled
    static uint32_t last_blink = 0;
    static uint32_t last_info = 0;
    const uint32_t ms = millis();
    if (!enabled && ms - last_blink > 500) {
        last_blink = ms;
        digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    }
    if (ms - last_info > 10000) {
        last_info = ms;
        Serial.printf("[NET] mode=%s ip=%s link=%d en=%d\n", net_sta ? "STA" : "AP",
                      (net_sta ? WiFi.localIP() : WiFi.softAPIP()).toString().c_str(), up,
                      enabled);
        Serial.printf("[IMU] ok=%d addr=0x%02X mux_ch=%d resets=%lu i2c=%s lines=%s\n", imu::addr != 0, (int)imu::addr, (int)imu::mux_ch,
                      (unsigned long)imu::n_reset, imu::found, imu::lines);
    }
    delay(1);
}
