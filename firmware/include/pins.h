#pragma once
// Canonical ESP32-S3 (N16R8) Pinout — Synced with docs/elec-bom-audit.md §2.2
// ZERO conflicts with Octal PSRAM (33-37), Flash (26-32), Strapping (0,3,45,46),
// USB (19,20), UART0 (43,44), or onboard RGB LED (38/48).

#include <stdint.h>

// ---- TCRT5000 Edge Sensors (6x on ADC1, 3.3 V powered!) ----
constexpr int PIN_EDGE_FL = 1;   // ADC1_CH0
constexpr int PIN_EDGE_FR = 2;   // ADC1_CH1
constexpr int PIN_EDGE_BL = 4;   // ADC1_CH3
constexpr int PIN_EDGE_BR = 5;   // ADC1_CH4
constexpr int PIN_EDGE_ML = 6;   // ADC1_CH5
constexpr int PIN_EDGE_MR = 7;   // ADC1_CH6

// ---- Battery Voltage Monitor (100k / 22k divider: 12.6V -> 2.27V) ----
constexpr int PIN_VBAT_SENSE = 8; // ADC1_CH7

// ---- Shared I2C Bus (5x VL53L0X + PCF8574) ----
constexpr int PIN_I2C_SDA = 9;
constexpr int PIN_I2C_SCL = 10;
// Standard PCF8574 max clock is 100 kHz. Switch to 400000 ONLY if using MCP23008/TCA9534.
constexpr uint32_t I2C_CLOCK_HZ = 100000;

constexpr uint8_t I2C_ADDR_PCF8574 = 0x20;
constexpr uint8_t TOF_BASE_ADDR    = 0x30; // Reassigned 0x30..0x34 via XSHUT

// ---- VL53L0X XSHUT Pins (drive OUTPUT_OPEN_DRAIN for 2.8 V safety!) ----
constexpr int PIN_TOF_XSHUT[5] = {
    11, // [0] Front       (  0 deg) -> 0x30
    12, // [1] Front-Left  (-26 deg) -> 0x31
    13, // [2] Front-Right (+26 deg) -> 0x32
    14, // [3] Side-Left   (-65 deg) -> 0x33
    39  // [4] Side-Right  (+65 deg) -> 0x34
};
constexpr float TOF_ANGLE_DEG[5] = {0.0f, -26.0f, +26.0f, -65.0f, +65.0f};

// ---- BTS7960 Motor Drivers (via 74HCT244 3.3V -> 5V buffer!) ----
constexpr int PIN_L_RPWM  = 15;
constexpr int PIN_L_LPWM  = 16;
constexpr int PIN_R_RPWM  = 17;
constexpr int PIN_R_LPWM  = 18;
constexpr int PIN_MOT_EN  = 21; // Shared R_EN + L_EN w/ external 10k pull-down

// ---- User Interface / Start / Alerts ----
constexpr int PIN_START_BTN  = 40; // Active-LOW to GND (INPUT_PULLUP)
constexpr int PIN_IR_RX      = 41; // Optional TSOP38238 / VS1838B (3.3 V)
constexpr int PIN_STATUS_LED = 42; // External LED + 240 ohm to GND
constexpr int PIN_BUZZER     = 47; // Active piezo buzzer

// ---- Compile-Time Safety Checks ----
static constexpr bool isForbiddenPin(int p) {
    return (p >= 26 && p <= 37) || p == 0 || p == 3 || p == 45 || p == 46 ||
           p == 19 || p == 20 || p == 43 || p == 44 || p == 38 || p == 48;
}

static_assert(!isForbiddenPin(PIN_EDGE_FL) && !isForbiddenPin(PIN_EDGE_FR) &&
              !isForbiddenPin(PIN_EDGE_BL) && !isForbiddenPin(PIN_EDGE_BR) &&
              !isForbiddenPin(PIN_EDGE_ML) && !isForbiddenPin(PIN_EDGE_MR) &&
              !isForbiddenPin(PIN_VBAT_SENSE) &&
              !isForbiddenPin(PIN_I2C_SDA) && !isForbiddenPin(PIN_I2C_SCL) &&
              !isForbiddenPin(PIN_TOF_XSHUT[0]) && !isForbiddenPin(PIN_TOF_XSHUT[1]) &&
              !isForbiddenPin(PIN_TOF_XSHUT[2]) && !isForbiddenPin(PIN_TOF_XSHUT[3]) &&
              !isForbiddenPin(PIN_TOF_XSHUT[4]) &&
              !isForbiddenPin(PIN_L_RPWM) && !isForbiddenPin(PIN_L_LPWM) &&
              !isForbiddenPin(PIN_R_RPWM) && !isForbiddenPin(PIN_R_LPWM) &&
              !isForbiddenPin(PIN_MOT_EN) &&
              !isForbiddenPin(PIN_START_BTN) && !isForbiddenPin(PIN_IR_RX) &&
              !isForbiddenPin(PIN_STATUS_LED) && !isForbiddenPin(PIN_BUZZER),
              "Forbidden ESP32-S3-N16R8 GPIO assigned!");
