// Status colour on the board's addressable RGB LED (WS2812-type, one pixel).
//
// The four RMT TX channels of the P4 are all taken by FastAccelStepper (one per motor), so the LED is bit-banged:
// 24 bits ~ 30 us with interrupts off, and only when the colour changes. Step pulses come from the RMT hardware, so
// they do not notice. GPIO 51 on this board; NVS key "led" (command "LED <gpio>" + REBOOT, -1 = no LED) overrides.
#pragma once

#include <Arduino.h>
#include <esp_cpu.h>
#include <freertos/FreeRTOS.h>
#include <hal/gpio_ll.h>

namespace status_led {

static int pin = -1;
static uint32_t shown = 0xFFFFFFFF;

static inline void waitUntil(uint32_t t) {
    while ((int32_t)(esp_cpu_get_cycle_count() - t) < 0) {
    }
}

/** GRB order, MSB first: 0 = 0.35 us high / 0.9 us low, 1 = 0.9 us high / 0.35 us low (WS2812B tolerances). */
static void write(uint8_t r, uint8_t g, uint8_t b) {
    if (pin < 0) return;
    const uint32_t f = (uint32_t)getCpuFrequencyMhz();
    const uint32_t t0h = f * 35 / 100, t1h = f * 90 / 100, period = f * 125 / 100;
    const uint32_t grb = (uint32_t)g << 16 | (uint32_t)r << 8 | b;
    static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    portENTER_CRITICAL(&mux);
    uint32_t t = esp_cpu_get_cycle_count();
    for (int i = 23; i >= 0; --i) {
        gpio_ll_set_level(&GPIO, (gpio_num_t)pin, 1);
        waitUntil(t + ((grb >> i & 1) ? t1h : t0h));
        gpio_ll_set_level(&GPIO, (gpio_num_t)pin, 0);
        t += period;
        waitUntil(t);
    }
    portEXIT_CRITICAL(&mux);
    delayMicroseconds(80);  // latch
}

static void begin(int gpio) {
    pin = gpio;
    if (pin < 0) return;
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
    delayMicroseconds(100);
    shown = 0xFFFFFFFF;
}

/** Set the colour if it changed (dim: the LED sits next to the board, not a lamp). */
static void show(uint32_t rgb) {
    if (rgb == shown) return;
    shown = rgb;
    write(rgb >> 16 & 0xFF, rgb >> 8 & 0xFF, rgb & 0xFF);
}

static const uint32_t RED = 0x200000, BLUE = 0x000020, GREEN = 0x002000;

}  // namespace status_led
