#pragma once
// Tunable FSM, Kinematics & Sensor Thresholds — Synced with docs/strategy-fsm.md
// Update empirically after sim/akhada-sim.html sweeps & painted-wood bench runs.

#include <stdint.h>

// ---- Motor PWM & Slew Limiting ----
constexpr uint32_t PWM_FREQ_HZ        = 20000; // 20 kHz silent brushed DC PWM
constexpr uint8_t  PWM_RES_BITS       = 10;    // 0..1023
constexpr int16_t  PWM_MAX            = 1023;
constexpr int16_t  SLEW_ACCEL_STEP    = 123;   // ~12% per 5 ms tick (anti-wheelspin)

// ---- Task Periods & Watchdog ----
constexpr uint32_t FSM_PERIOD_MS      = 5;     // 200 Hz Core 1 control loop
constexpr uint32_t TCRT_PERIOD_MS     = 1;     // 1 kHz Core 0 edge polling
constexpr uint32_t WDT_TIMEOUT_MS     = 500;   // Core 1 hardware task watchdog
constexpr uint32_t START_COUNTDOWN_MS = 5000;  // Mandatory pre-start delay

// ---- VL53L0X Range Gating (mm) ----
constexpr uint16_t TOF_TIMING_BUDGET_US = 20000; // 20 ms high-speed mode
constexpr uint16_t TOF_GATE_NORMAL_MM   = 1200;  // < 1524 mm Dohyo diameter
constexpr uint16_t TOF_GATE_POST_EDGE_MM= 850;   // Tightened for 600 ms after edge
constexpr uint16_t TOF_CLOSE_RAM_MM     = 300;   // PUSH_RAM threshold
constexpr uint16_t TOF_UNDER_PUSH_MM    = 180;   // Rear-trap close front check
constexpr uint32_t POST_EDGE_GATE_MS    = 600;
constexpr uint32_t TOF_BUS_TIMEOUT_MS   = 80;

// ---- TCRT5000 Edge Calibration & Debounce ----
constexpr int      EDGE_CAL_SAMPLES     = 50;    // Boot black-surface baseline
constexpr int      EDGE_WHITE_DEBOUNCE  = 3;     // 3-of-3 consecutive ms
constexpr int      EDGE_BLACK_DEBOUNCE  = 5;     // 5 ms hysteresis return
// Adjust sign/magnitude after 3.3 V bench contrast test under venue spotlights:
constexpr int      EDGE_DELTA_OFFSET    = 450;   // Raw 12-bit ADC counts

// ---- FSM Timings (200 RPM, 70 mm wheel, W_t = 188 mm) ----
// Tuned against sim/mc-report.md §5.3-§5.4 (--trials 100 --seed 42)
constexpr uint32_t EDGE_BRAKE_MS        = 60;
constexpr uint32_t EDGE_REVERSE_MS      = 200;
constexpr uint32_t EDGE_SPIN_MS         = 350;   // 110-140 deg (~308-392 ms loaded)
constexpr uint32_t REAR_SURGE_MS        = 180;
constexpr uint32_t UNDER_PUSH_PEEL_MS   = 130;   // Asymmetric pivot-juke w/ ML/MR immunity
constexpr uint32_t UNDER_PUSH_ARC_MS    = 270;   // Tangential forward arc-break
constexpr uint32_t STALL_TRIGGER_MS     = 1400;  // Prevents 20 s immobilization fault
constexpr uint32_t STALL_BACK_MS        = 140;
constexpr uint32_t STALL_CUT_MS         = 160;
constexpr uint32_t STALL_SURGE_MS       = 220;
constexpr uint32_t TARGET_LOST_MS       = 250;
constexpr uint32_t TIEBREAKER_BIAS_MS   = 90000; // Tighten center bias after 1:30
constexpr int16_t  STALL_PROGRESS_MM_S  = 140;   // Forward speed above this resets stall timer (needs speed estimate)

// ---- Opening Flank & Alignment Tuning (sim/mc-report.md §5.3-§5.4) ----
constexpr uint32_t ARC_FLANK_CUT_MS     = 140;   // Initial tight cut off centerline
constexpr uint32_t ARC_FLANK_ARC_MS     = 280;   // Flank arc sweep duration
constexpr float    ALIGN_HIGH_ERR_DEG   = 32.0f; // Anti-orbit throttle angle threshold
constexpr int8_t   ALIGN_THROTTLE_PCT   = 12;    // Forward base PWM when |bearing| > 32 deg
constexpr float    KP_STEER_RAD         = 0.617f;// Maps +/-65 deg -> +/-70% diff PWM
