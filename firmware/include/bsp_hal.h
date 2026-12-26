#pragma once
// Thin Board Support & Event-Profile HAL — Pure C++17 (zero Arduino / zero wireless headers)
// Supports compile-time selection between Yantra X Sumo and Drishti sub-events
// plus non-blocking BENCH_DIAG blink/beep fault pattern synthesis.

#include <stdint.h>

// ---- Compile-Time Event Profile Selector ----
#define PROFILE_YANTRA_SUMO   1
#define PROFILE_DRISHTI_LFR   2
#define PROFILE_DRISHTI_MAZE  3

#ifndef EVENT_PROFILE
#define EVENT_PROFILE PROFILE_YANTRA_SUMO
#endif

static_assert(EVENT_PROFILE == PROFILE_YANTRA_SUMO ||
              EVENT_PROFILE == PROFILE_DRISHTI_LFR ||
              EVENT_PROFILE == PROFILE_DRISHTI_MAZE,
              "Invalid EVENT_PROFILE value");

namespace bsp {

enum class EventProfile : uint8_t {
    YANTRA_SUMO  = PROFILE_YANTRA_SUMO,
    DRISHTI_LFR  = PROFILE_DRISHTI_LFR,
    DRISHTI_MAZE = PROFILE_DRISHTI_MAZE
};

struct ProfileConfig {
    EventProfile id;
    const char*  name;
    uint8_t      active_tof_count;
    uint8_t      active_tcrt_count;
    uint32_t     start_delay_ms;
    bool         use_edge_escape;
    bool         use_line_pid;
    bool         use_maze_wall_follow;
    uint16_t     vbat_warn_mv; // 3S LiPo low-voltage warning threshold
};

#if EVENT_PROFILE == PROFILE_YANTRA_SUMO
constexpr ProfileConfig ACTIVE_PROFILE = {
    EventProfile::YANTRA_SUMO,
    "YANTRA_SUMO",
    5,      // 5x VL53L0X (-65,-26,0,+26,+65 deg)
    6,      // 6x TCRT5000 (FL,FR,ML,MR,BL,BR)
    5000,   // Mandatory 5 s start countdown
    true,   // Corner-aware white-line escape active
    false,
    false,
    10500   // 3.50 V/cell loaded alarm floor
};
#elif EVENT_PROFILE == PROFILE_DRISHTI_LFR
constexpr ProfileConfig ACTIVE_PROFILE = {
    EventProfile::DRISHTI_LFR,
    "DRISHTI_LFR",
    1,      // Front ToF optional obstacle check
    6,      // 6x TCRT5000 repurposed as line-sensor array
    0,      // Immediate start on trigger
    false,
    true,   // Line-tracking PID profile
    false,
    10500
};
#elif EVENT_PROFILE == PROFILE_DRISHTI_MAZE
constexpr ProfileConfig ACTIVE_PROFILE = {
    EventProfile::DRISHTI_MAZE,
    "DRISHTI_MAZE",
    5,      // VL53L0X range array for wall-following / flood-fill
    2,      // Front TCRT pair for cell markers / start box
    0,      // Immediate start on trigger
    false,
    false,
    true,   // Maze wall-follow profile
    10500
};
#endif

// ---- Non-Blocking BENCH_DIAG Blink / Beep Fault Codes ----
enum class FaultCode : uint8_t {
    NONE          = 0, // Solid LED ON, buzzer OFF (normal autonomous / radio-off)
    COUNTDOWN     = 1, // 1 Hz symmetric blink + beep during pre-start delay
    SAFETY_STOP   = 2, // Double-blink every 1000 ms, buzzer OFF (P0 kill / IR STOP)
    I2C_RECOVERY  = 3, // 3 short pulses per 2000 ms cycle (bus hang recovered)
    TOF_INIT_FAIL = 4, // 4 short pulses per 2000 ms cycle (missing VL53L0X at boot)
    LOW_BATTERY   = 5, // 5 rapid pulses per 2500 ms cycle (3S LiPo < 10.5 V)
    BENCH_DIAG    = 6  // Heartbeat 100 ms ON / 1400 ms OFF, buzzer OFF (DIP 111)
};

struct DiagSignal {
    bool led_on;
    bool buzzer_on;
};

// Pure pulse-train helper: emits `pulses` flashes of `on_ms` ON / `off_ms` OFF within `period_ms`.
constexpr bool pulseTrainOn(uint32_t now_ms, uint8_t pulses,
                            uint32_t on_ms, uint32_t off_ms, uint32_t period_ms) {
    uint32_t t = now_ms % period_ms;
    uint32_t slot = on_ms + off_ms;
    if (t >= static_cast<uint32_t>(pulses) * slot) return false;
    return (t % slot) < on_ms;
}

// Compute non-blocking status LED & buzzer outputs for the given fault code and timestamp.
constexpr DiagSignal diagOutput(FaultCode code, uint32_t now_ms) {
    switch (code) {
        case FaultCode::NONE:
            return {true, false};
        case FaultCode::COUNTDOWN: {
            bool on = (now_ms % 1000u) < 500u;
            return {on, on};
        }
        case FaultCode::SAFETY_STOP:
            return {pulseTrainOn(now_ms, 2, 100u, 100u, 1000u), false};
        case FaultCode::I2C_RECOVERY: {
            bool on = pulseTrainOn(now_ms, 3, 120u, 120u, 2000u);
            return {on, on};
        }
        case FaultCode::TOF_INIT_FAIL: {
            bool on = pulseTrainOn(now_ms, 4, 100u, 100u, 2000u);
            return {on, on};
        }
        case FaultCode::LOW_BATTERY: {
            bool on = pulseTrainOn(now_ms, 5, 80u, 80u, 2500u);
            return {on, on};
        }
        case FaultCode::BENCH_DIAG:
            return {(now_ms % 1500u) < 100u, false};
    }
    return {false, false};
}

// Priority resolver for active system health / mode indicators.
constexpr FaultCode selectFaultCode(bool safety_stop,
                                    bool tof_init_fail,
                                    bool low_battery,
                                    bool i2c_recovered,
                                    bool bench_diag,
                                    bool countdown_active) {
    if (safety_stop)      return FaultCode::SAFETY_STOP;
    if (tof_init_fail)    return FaultCode::TOF_INIT_FAIL;
    if (low_battery)      return FaultCode::LOW_BATTERY;
    if (i2c_recovered)    return FaultCode::I2C_RECOVERY;
    if (bench_diag)       return FaultCode::BENCH_DIAG;
    if (countdown_active) return FaultCode::COUNTDOWN;
    return FaultCode::NONE;
}

// Convert raw 12-bit ADC1 reading on PIN_VBAT_SENSE (100k / 22k divider, 3.3 V ref) to mV.
constexpr uint32_t vbatAdcToMv(uint16_t raw_adc) {
    // V_bat = V_adc * (100k + 22k) / 22k = V_adc * 122 / 22
    return (static_cast<uint32_t>(raw_adc) * 3300u * 122u) / (4095u * 22u);
}

} // namespace bsp
