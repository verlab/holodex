// BNO086 behind the PCA9548A multiplexer of the Holodex v4 board (ESP32-P4: SDA_1 = GPIO20, SCL_1 = GPIO21).
//
// Only I2C is wired (no INT, no RST), so the sensor is polled by a task of its own: a hung or missing IMU never delays
// the motors or the watchdog. Samples go through a queue to loop(), the only place that writes to the serial link.
#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <sh2.h>
#include <sh2_SensorValue.h>
#include <sh2_err.h>

namespace imu {

static const int SCL_PIN = 21;
static const int sda_pin = 20;

struct Sample {
    int64_t t_us;  // sensor event time, esp_timer clock (as STATUS)
    char kind;     // G gyro [rad/s], A accel with gravity [m/s^2], Q game rotation vector (x y z w)
    float v[4];
};

static QueueHandle_t queue = nullptr;
static volatile bool streaming = false;
static volatile int addr = 0;  // 0 = not found
static uint8_t addr_try = 0;
static volatile bool was_reset = false;
static volatile uint32_t n_gyro = 0, n_acc = 0, n_quat = 0, n_drop = 0, n_reset = 0;
static volatile int64_t last_us = 0;
static char found[128] = "-";  // addresses that answered the last scan, for wiring problems

// Transport for CEVA's sh2 driver. Not the Adafruit class around it: that one keeps only the last report of each packet,
// leaves the timestamps empty and cannot be reopened after a failure.
static int halOpen(sh2_Hal_t*) {
    static const uint8_t soft_reset[] = {5, 0, 1, 0, 1};
    for (int k = 0; k < 5; ++k) {
        Wire.beginTransmission(addr_try);
        Wire.write(soft_reset, sizeof(soft_reset));
        if (Wire.endTransmission() == 0) {
            delay(300);
            return 0;
        }
        delay(30);
    }
    return -1;
}

static void halClose(sh2_Hal_t*) {}

static int halRead(sh2_Hal_t*, uint8_t* buf, unsigned len, uint32_t* t_us) {
    // header first (packet length), then the whole packet again: the sensor resends what was not read to the end
    // (uint16_t, size_t, bool): the only overload that does not cut the count to 8 bits
    if (Wire.requestFrom((uint16_t)addr_try, (size_t)4, true) != 4) return 0;
    const unsigned lo = Wire.read(), hi = Wire.read();
    while (Wire.available()) Wire.read();
    const unsigned n = (lo | hi << 8) & 0x7FFF;
    if (n <= 4 || n > len || lo + hi == 0x1FE) return 0;
    *t_us = (uint32_t)esp_timer_get_time();
    if (Wire.requestFrom((uint16_t)addr_try, (size_t)n, true) != n) return 0;
    for (unsigned i = 0; i < n; ++i) buf[i] = Wire.read();
    return n;
}

static int halWrite(sh2_Hal_t*, uint8_t* buf, unsigned len) {
    Wire.beginTransmission(addr_try);
    Wire.write(buf, len);
    return Wire.endTransmission() == 0 ? (int)len : 0;
}

static uint32_t halTime(sh2_Hal_t*) { return (uint32_t)esp_timer_get_time(); }

static void onAsync(void*, sh2_AsyncEvent_t* e) {
    if (e->eventId == SH2_RESET) was_reset = true;
}

static void onSensor(void*, sh2_SensorEvent_t* ev) {
    sh2_SensorValue_t e;
    if (sh2_decodeSensorEvent(&e, ev) != SH2_OK) return;
    const int64_t now = esp_timer_get_time();
    Sample s{};
    s.t_us = now - (int32_t)((uint32_t)now - (uint32_t)e.timestamp);
    if (e.sensorId == SH2_GYROSCOPE_CALIBRATED) {
        s.kind = 'G', n_gyro = n_gyro + 1;
        s.v[0] = e.un.gyroscope.x, s.v[1] = e.un.gyroscope.y, s.v[2] = e.un.gyroscope.z;
    } else if (e.sensorId == SH2_ACCELEROMETER) {
        s.kind = 'A', n_acc = n_acc + 1;
        s.v[0] = e.un.accelerometer.x, s.v[1] = e.un.accelerometer.y, s.v[2] = e.un.accelerometer.z;
    } else if (e.sensorId == SH2_GAME_ROTATION_VECTOR) {
        s.kind = 'Q', n_quat = n_quat + 1;
        s.v[0] = e.un.gameRotationVector.i, s.v[1] = e.un.gameRotationVector.j;
        s.v[2] = e.un.gameRotationVector.k, s.v[3] = e.un.gameRotationVector.real;
    } else {
        return;
    }
    last_us = now;
    if (streaming && xQueueSend(queue, &s, 0) != pdTRUE) n_drop = n_drop + 1;
}

static bool enableReports() {
    sh2_SensorConfig_t c = {};
    // 1.3.2: gyro 100 Hz, accel and rotation vector 50 Hz. At 200/200/100 Hz (55 packets/s) the uplink at 8.5 dBm drained only
    // ~31 packets/s: replies queued behind IMU packets for ~1 s and ENABLE timed out (2026-12-15).
    c.reportInterval_us = 10000;
    bool ok = sh2_setSensorConfig(SH2_GYROSCOPE_CALIBRATED, &c) == SH2_OK;
    c.reportInterval_us = 20000;
    return ok && sh2_setSensorConfig(SH2_ACCELEROMETER, &c) == SH2_OK && sh2_setSensorConfig(SH2_GAME_ROTATION_VECTOR, &c) == SH2_OK;
}

static char lines[40] = "-";  // state of the two wires, see checkLines()

/** ok = pulled up outside, open = nothing there, LOW = held or shorted, DEAD = the ESP32 cannot pull it low. Wire stopped. */
static const char* lineState(int pin) {
    pinMode(pin, INPUT_PULLDOWN);
    delay(2);
    const int down = digitalRead(pin);
    pinMode(pin, INPUT_PULLUP);
    delay(2);
    const int up = digitalRead(pin);
    pinMode(pin, OUTPUT_OPEN_DRAIN);
    digitalWrite(pin, LOW);
    delayMicroseconds(50);
    const int driven = digitalRead(pin);
    digitalWrite(pin, HIGH);
    pinMode(pin, INPUT_PULLUP);
    return !up ? "LOW" : driven ? "DEAD" : down ? "ok" : "open";
}

/** Run with Wire stopped. Frees a slave stuck in the middle of a byte (9 clocks), then reads both wires. */
static bool checkLines() {
    pinMode(sda_pin, INPUT_PULLUP);
    pinMode(SCL_PIN, OUTPUT_OPEN_DRAIN);
    for (int i = 0; i < 9; ++i) {
        digitalWrite(SCL_PIN, LOW);
        delayMicroseconds(10);
        digitalWrite(SCL_PIN, HIGH);
        delayMicroseconds(10);
    }
    const char *d = lineState(sda_pin), *c = lineState(SCL_PIN);
    snprintf(lines, sizeof(lines), "sda%d:%s,scl%d:%s", sda_pin, d, SCL_PIN, c);
    return islower(d[0]) && islower(c[0]);
}

static void scan() {
    char buf[sizeof(found)] = "";
    size_t n = 0;
    for (int a = 8; a < 0x78; ++a) {
        Wire.beginTransmission(a);
        if (Wire.endTransmission() == 0 && n < sizeof(buf) - 6) n += snprintf(buf + n, sizeof(buf) - n, "%s0x%02X", n ? "," : "", a);
    }
    strcpy(found, n ? buf : "none");
}

static const int MUX = 0x70;       // PCA9548A, the old encoder multiplexer: the sensor may be on the bus or on any of its channels
static volatile int mux_ch = -1;  // channel of the sensor, -1 = directly on the bus

/** Connect one multiplexer channel to the bus (-1 = none). Stays selected, so the sensor is then read as if it were on the bus. */
static bool muxSelect(int ch) {
    Wire.beginTransmission(MUX);
    Wire.write((uint8_t)(ch < 0 ? 0 : 1 << ch));
    return Wire.endTransmission() == 0;
}

static bool open(int a) {
    static sh2_Hal_t hal = {halOpen, halClose, halRead, halWrite, halTime};
    Wire.beginTransmission(a);
    if (Wire.endTransmission() != 0) return false;
    addr_try = a;
    was_reset = false;
    if (sh2_open(&hal, onAsync, nullptr) != SH2_OK) return false;     // nothing was opened
    sh2_setSensorCallback(onSensor, nullptr);
    if (was_reset && enableReports()) {                               // the sensor announces its reset when it is alive
        was_reset = false;
        last_us = esp_timer_get_time();
        addr = a;
        return true;
    }
    sh2_close();
    return false;
}

/** Look for the sensor on the bus, then on each multiplexer channel. */
static bool find() {
    const bool has_mux = muxSelect(-1);
    for (int ch = -1; ch < (has_mux ? 8 : 0); ++ch) {
        if (ch >= 0 && !muxSelect(ch)) return false;
        mux_ch = ch;
        if (open(0x4A) || open(0x4B)) return true;
    }
    mux_ch = -1;
    return false;
}

/** With a multiplexer, add what answers on each channel to `found`: "0x70,ch0:0x36,ch6:0x4B". */
static void scanMux() {
    if (!muxSelect(-1)) return;
    for (int ch = 0; ch < 8; ++ch) {
        if (!muxSelect(ch)) return;
        for (int a : {0x36, 0x4A, 0x4B, 0x68, 0x69}) {                // AS5600, BNO086, BMI160
            Wire.beginTransmission(a);
            const size_t n = strlen(found);
            if (Wire.endTransmission() == 0 && n < sizeof(found) - 10) snprintf(found + n, sizeof(found) - n, ",ch%d:0x%02X", ch, a);
        }
    }
    muxSelect(-1);
}

// 2.3.4: bench only. An AS5600 plugged in the IMU's place (the board has one usable multiplexer channel) is streamed at
// 200 Hz as 'E' samples: unwrapped ticks (4096 per turn), step position of RL and RR at the same instant (+ = rolls
// forward), magnet status bits (32 = detected, 16 = too weak, 8 = too strong). Shows lost steps, which act_hz cannot.
static long (*wheel_pos)(int) = nullptr;
static volatile int enc_ch = -1;

static bool readAs5600(int* angle, int* status) {
    Wire.beginTransmission(0x36);
    Wire.write((uint8_t)0x0B);                                        // STATUS, RAW ANGLE high, low
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((uint16_t)0x36, (size_t)3, true) != 3) return false;
    *status = Wire.read() & 0x38;
    const int hi = Wire.read(), lo = Wire.read();
    *angle = (hi << 8 | lo) & 0x0FFF;
    return true;
}

/** Streams the encoder until it stops answering for 100 ms. Returns false at once if there is none. */
static bool runEncoder() {
    int a, st, ch = 0;
    for (; ch < 8; ++ch)
        if (muxSelect(ch) && readAs5600(&a, &st)) break;
    if (ch == 8) return false;
    enc_ch = ch;
    int last = a, bad = 0;
    int32_t ticks = a;
    TickType_t wake = xTaskGetTickCount();
    while (bad < 20) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(5));
        if (!readAs5600(&a, &st)) {
            ++bad;
            continue;
        }
        bad = 0;
        int d = a - last;
        if (d > 2048) d -= 4096;
        if (d < -2048) d += 4096;
        ticks += d;
        last = a;
        Sample s{esp_timer_get_time(), 'E', {(float)ticks, wheel_pos ? (float)wheel_pos(1) : 0.f, wheel_pos ? (float)wheel_pos(3) : 0.f, (float)st}};
        if (streaming && xQueueSend(queue, &s, 0) != pdTRUE) n_drop = n_drop + 1;
    }
    enc_ch = -1;
    return true;
}

static void task(void*) {
    Wire.setBufferSize(512);                                          // a whole packet (at most 384 bytes) per read
    Wire.begin(sda_pin, SCL_PIN, 400000);
    for (;;) {
        if (!addr) {
            Wire.end();
            const bool usable = checkLines();
            Wire.begin(sda_pin, SCL_PIN, 100000);
            if (usable) {                                             // with a wire held low every address would time out
                muxSelect(-1);
                scan();
                scanMux();
            } else strcpy(found, "bad-line");
            Wire.setClock(400000);
            if (!usable || (!find() && !runEncoder())) vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }
        if (was_reset) {
            was_reset = false;
            n_reset = n_reset + 1;
            enableReports();
        }
        sh2_service();
        if (esp_timer_get_time() - last_us > 1000000) {               // silent for 1 s: start over
            sh2_close();
            addr = 0;
        }
        vTaskDelay(1);
    }
}

static void begin() {
    queue = xQueueCreate(128, sizeof(Sample));
    xTaskCreatePinnedToCore(task, "imu", 8192, nullptr, 0, nullptr, 0);  // lowest priority: the driver may busy-wait
}

static const int PER_PACKET = 24;  // at most; <= 24 * 47 + 4 bytes

/** Up to PER_PACKET queued samples as one text line, "IMUD k,t_us,x,y,z[,w] ...". Returns the length, 0 if there are none.
 * 2.3.5: sent as soon as there is one. Waiting for 24 (a leftover of the Wi-Fi link) gave the host a gyro and yaw up to ~110 ms
 * old, and the heading loop oscillated at 1.2 Hz on the floor (s23, 2026-12-18). */
static size_t drain(char* buf, size_t size) {
    if (!queue || !uxQueueMessagesWaiting(queue)) return 0;
    size_t n = snprintf(buf, size, "IMUD");
    Sample s;
    for (int i = 0; i < PER_PACKET && xQueueReceive(queue, &s, 0) == pdTRUE; ++i) {
        if (s.kind == 'E') {
            n += snprintf(buf + n, size - n, " E,%lld,%.0f,%.0f,%.0f,%.0f", (long long)s.t_us, s.v[0], s.v[1], s.v[2], s.v[3]);
            continue;
        }
        n += snprintf(buf + n, size - n, " %c,%lld,%.4f,%.4f,%.4f", s.kind, (long long)s.t_us, s.v[0], s.v[1], s.v[2]);
        if (s.kind == 'Q') n += snprintf(buf + n, size - n, ",%.4f", s.v[3]);
    }
    return n;
}

}  // namespace imu
