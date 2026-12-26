#pragma once
// Pure, hardware-agnostic C++17 Autonomous Sumo FSM & 5-Stage ToF Filter
// Zero Arduino / ESP-IDF dependencies: compiles identically on host C++17 and ESP32-S3.
// Synced with docs/strategy-fsm.md (§3-§5), firmware/include/pins.h, and config_tuning.h.

#include <stdint.h>
#include <math.h>
#include "pins.h"
#include "config_tuning.h"

namespace sumo {

// ---- Sensor Index Constants (matches pins.h) ----
constexpr int TOF_COUNT = 5;
constexpr int TOF_FC    = 0; //   0 deg (0x30)
constexpr int TOF_FL    = 1; // -26 deg (0x31)
constexpr int TOF_FR    = 2; // +26 deg (0x32)
constexpr int TOF_SL    = 3; // -65 deg (0x33)
constexpr int TOF_SR    = 4; // +65 deg (0x34)

constexpr uint16_t TOF_INVALID_MM       = 2000;
constexpr uint16_t TOF_SAT_MIN_MM       = 30;   // ST VL53L0X min linear range
constexpr uint16_t TOF_PREV_CLOSE_MM    = 150;  // Prior close threshold for saturation cure
constexpr uint16_t TOF_GAMBIT_EXIT_MM   = 1000; // Early-exit lock range for DIP 000..100
constexpr uint16_t TOF_AUTOSCAN_EXIT_MM = 1100; // Early-exit lock range for DIP 110
constexpr uint32_t TOF_PERSIST_WIN_MS   = 60;   // 2-hit persistence window
constexpr uint32_t GAMBIT_BLIND_MS      = 60;   // Ignore early-exit during initial 60 ms
constexpr uint16_t STALL_DELTA_MM       = 40;   // < 4 cm range change counts as stalled

// ---- DIP Switch Opening Gambits (3-bit SW2..SW0) ----
enum class Gambit : uint8_t {
    ADJ_LEFT_90     = 0b000,
    ADJ_RIGHT_90    = 0b001,
    CENTER_PROBE    = 0b010,
    ARC_FLANK_L     = 0b011,
    ARC_FLANK_R     = 0b100,
    MATADOR_COUNTER = 0b101,
    AUTO_SCAN       = 0b110,
    BENCH_DIAG      = 0b111
};

// ---- Priority FSM States (P0..P8) ----
enum class State : uint8_t {
    SAFETY_STOP = 0,       // P0: Hardware kill / IR STOP / fault
    EDGE_ESCAPE,           // P1: Corner-aware white-line escape (FL/FR/ML/MR/BL/BR)
    UNDER_PUSH_ESCAPE,     // P2: Rear edge + close front opponent -> pivot peel
    STALL_DEADLOCK_BREAK,  // P3: Sustained PUSH_RAM >= STALL_TRIGGER_MS -> snap-back & cut
    WAIT_START,            // P4: Boot calibration + 5 s countdown + DIP read
    BENCH_DIAG,            // DIP 111: Motors hard-disabled, telemetry only
    OPENING_GAMBIT,        // P5: One-shot pre-selected DIP 000..110 maneuver
    PUSH_RAM,              // P6: Centered close target <= 300 mm or contact
    TRACK_AND_ALIGN,       // P7: Proportional steering on weighted ToF bearing
    SEARCH                 // P8: Center-biased sweep + 90 s tie-breaker inward bias
};

// ---- Edge Sensor Snapshot (6x TCRT5000) ----
struct EdgeInput {
    bool fl = false;
    bool fr = false;
    bool ml = false;
    bool mr = false;
    bool bl = false;
    bool br = false;

    bool anyFrontOrSide() const { return fl || fr || ml || mr; }
    bool anyRear()        const { return bl || br; }
    bool any()            const { return anyFrontOrSide() || anyRear(); }
};

// ---- Raw Single-Frame VL53L0X Input ----
struct RawToFReading {
    uint16_t dist_mm[TOF_COUNT] = {TOF_INVALID_MM, TOF_INVALID_MM, TOF_INVALID_MM,
                                   TOF_INVALID_MM, TOF_INVALID_MM};
    bool timeout[TOF_COUNT]     = {false, false, false, false, false};
    bool saturated[TOF_COUNT]   = {false, false, false, false, false};
};

// ---- Filtered & Fused ToF Output (5-Stage Anti-Spectator Pipeline) ----
struct FusedToF {
    uint16_t dist_mm[TOF_COUNT] = {TOF_INVALID_MM, TOF_INVALID_MM, TOF_INVALID_MM,
                                   TOF_INVALID_MM, TOF_INVALID_MM};
    bool     valid[TOF_COUNT]   = {false, false, false, false, false};
    bool     contact[TOF_COUNT] = {false, false, false, false, false};
    bool     any_valid          = false;
    bool     persistent_target  = false; // Stage 4: >= 2 hits within 60 ms
    bool     any_contact        = false; // Stage 1: saturation-to-contact active
    bool     front_close        = false; // FC/FL/FR <= 180 mm or contact
    bool     centered_close     = false; // Centered & <= 300 mm or contact
    uint16_t best_mm            = TOF_INVALID_MM;
    int8_t   best_idx           = -1;
    float    bearing_deg        = 0.0f;  // Stage 5: inverse-distance weighted bearing
    uint16_t active_gate_mm     = TOF_GATE_NORMAL_MM;
};

// ---- Motor Command Output ----
struct MotorCmd {
    int8_t left_pct  = 0;     // -100..+100
    int8_t right_pct = 0;     // -100..+100
    bool   enable    = false; // PIN_MOT_EN (false = coast off, true = drive or short-brake)
    bool   brake     = false; // true = active short-brake (EN=HIGH, PWM=0)

    static MotorCmd coastOff() { return {0, 0, false, false}; }
    static MotorCmd brakeNow() { return {0, 0, true, true}; }
    static MotorCmd drive(int l, int r) {
        if (l > 100) l = 100;
        if (l < -100) l = -100;
        if (r > 100) r = 100;
        if (r < -100) r = -100;
        return {static_cast<int8_t>(l), static_cast<int8_t>(r), true, false};
    }
};

// ---- Complete Tick Input to FSM ----
struct FsmInput {
    uint32_t      now_ms        = 0;
    EdgeInput     edge          = {};
    RawToFReading raw_tof       = {};
    bool          tof_updated   = true;  // true when a fresh ToF sample arrived
    uint8_t       dip_bits      = 0b110; // 3-bit SW2..SW0
    bool          start_trigger = false; // Debounced button or IR start pulse/level
    bool          safety_stop   = false; // P0: hardware kill / IR STOP
    bool          reset_stop    = false; // Clear SAFETY_STOP back to WAIT_START
    int16_t       fwd_speed_mm_s = 0;    // Optional forward-speed estimate (encoder/IMU); 0 = unavailable
};

// ---- Helper: Median of 3 ----
inline uint16_t median3(uint16_t a, uint16_t b, uint16_t c) {
    if (a > b) { uint16_t t = a; a = b; b = t; }
    if (b > c) { uint16_t t = b; b = c; c = t; }
    if (a > b) { uint16_t t = a; a = b; b = t; }
    return b;
}

inline float clampf(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

// ---- 5-Stage VL53L0X Anti-Spectator Filter ----
class ToFFilter {
public:
    void reset() {
        for (int i = 0; i < TOF_COUNT; i++) {
            hist_[i][0] = TOF_INVALID_MM;
            hist_[i][1] = TOF_INVALID_MM;
            hist_[i][2] = TOF_INVALID_MM;
            hist_idx_[i] = 0;
            prev_close_[i] = false;
            invalid_streak_[i] = 0;
        }
        consec_hits_ = 0;
        last_hit_ms_ = 0;
        has_hit_once_ = false;
        last_fused_ = {};
    }

    FusedToF update(const RawToFReading& raw, uint32_t now_ms, uint16_t gate_mm) {
        FusedToF out = {};
        out.active_gate_mm = gate_mm;

        float weighted_angle_sum = 0.0f;
        float weight_sum = 0.0f;

        for (int i = 0; i < TOF_COUNT; i++) {
            // Stage 1: RangeStatus & Min-Range Saturation Cure
            uint16_t cooked = TOF_INVALID_MM;
            bool sample_valid = false;
            bool sat_contact = false;

            if (!raw.timeout[i]) {
                bool below_min = (raw.dist_mm[i] < TOF_SAT_MIN_MM);
                if ((raw.saturated[i] || below_min) && prev_close_[i]) {
                    // Close target entered <30 mm SPAD saturation -> map to 0 mm contact
                    cooked = 0;
                    sample_valid = true;
                    sat_contact = true;
                } else if (!raw.saturated[i] && raw.dist_mm[i] > 0 && below_min) {
                    // Direct <30 mm reading with no timeout -> contact
                    cooked = 0;
                    sample_valid = true;
                    sat_contact = true;
                } else if (!raw.saturated[i] && raw.dist_mm[i] >= TOF_SAT_MIN_MM &&
                           raw.dist_mm[i] <= 1900) {
                    cooked = raw.dist_mm[i];
                    sample_valid = true;
                }
            }

            if (sample_valid) {
                invalid_streak_[i] = 0;
                prev_close_[i] = (cooked < TOF_PREV_CLOSE_MM);
            } else {
                if (++invalid_streak_[i] >= 2) {
                    prev_close_[i] = false;
                }
            }

            // Stage 2: Median-of-3 Temporal Filter across valid readings (sim/mc-report.md §5.4 #4)
            // Stage-4 2-hit persistence rejects single-frame glints without 40-60 ms spin blind lag.
            hist_[i][hist_idx_[i]] = sample_valid ? cooked : TOF_INVALID_MM;
            hist_idx_[i] = static_cast<uint8_t>((hist_idx_[i] + 1) % 3);
            uint16_t med = TOF_INVALID_MM;
            if (hist_[i][0] < TOF_INVALID_MM &&
                hist_[i][1] < TOF_INVALID_MM &&
                hist_[i][2] < TOF_INVALID_MM) {
                med = median3(hist_[i][0], hist_[i][1], hist_[i][2]);
            } else if (sample_valid) {
                med = cooked;
            }

            // Immediate contact bypass when already close so wedge slam has 0 lag
            if (sat_contact && (med < TOF_PREV_CLOSE_MM || prev_close_[i])) {
                med = 0;
            }

            // Stage 3: Dynamic Ring-Diameter Confidence Gate (1200 mm / 850 mm post-edge)
            bool gated = (med <= gate_mm);
            out.dist_mm[i] = gated ? med : TOF_INVALID_MM;
            out.valid[i]   = gated;
            out.contact[i] = gated && (med == 0);

            if (gated) {
                out.any_valid = true;
                if (out.contact[i]) out.any_contact = true;
                if (med < out.best_mm) {
                    out.best_mm = med;
                    out.best_idx = static_cast<int8_t>(i);
                }

                // Stage 5: Inverse-Distance Weighted Bearing Fusion (w_i = 1 / max(d_i, 50 mm))
                float d_clamped = (med < 50) ? 50.0f : static_cast<float>(med);
                float w = 1.0f / d_clamped;
                weighted_angle_sum += w * TOF_ANGLE_DEG[i];
                weight_sum += w;
            }
        }

        if (weight_sum > 0.0f) {
            out.bearing_deg = weighted_angle_sum / weight_sum;
        }

        // Stage 4: 2-Hit Persistence Gate (within 60 ms)
        if (out.any_valid) {
            if (has_hit_once_ && (now_ms - last_hit_ms_ <= TOF_PERSIST_WIN_MS)) {
                if (consec_hits_ < 255) consec_hits_++;
            } else {
                consec_hits_ = 1;
            }
            last_hit_ms_ = now_ms;
            has_hit_once_ = true;
        } else {
            consec_hits_ = 0;
        }
        out.persistent_target = (consec_hits_ >= 2);

        // Derived tactical flags
        auto isFrontChClose = [&](int ch, uint16_t lim) {
            return out.valid[ch] && (out.dist_mm[ch] <= lim || out.contact[ch]);
        };
        out.front_close = isFrontChClose(TOF_FC, TOF_UNDER_PUSH_MM) ||
                          isFrontChClose(TOF_FL, TOF_UNDER_PUSH_MM) ||
                          isFrontChClose(TOF_FR, TOF_UNDER_PUSH_MM);

        bool centered = (out.any_valid && (out.best_mm <= TOF_CLOSE_RAM_MM || out.any_contact) &&
                         fabsf(out.bearing_deg) <= 24.0f) ||
                        (out.valid[TOF_FC] && (out.dist_mm[TOF_FC] <= TOF_CLOSE_RAM_MM || out.contact[TOF_FC]));
        out.centered_close = centered;

        last_fused_ = out;
        return out;
    }

    const FusedToF& last() const { return last_fused_; }

private:
    uint16_t hist_[TOF_COUNT][3]     = {};
    uint8_t  hist_idx_[TOF_COUNT]    = {};
    bool     prev_close_[TOF_COUNT]  = {};
    uint8_t  invalid_streak_[TOF_COUNT] = {};
    uint8_t  consec_hits_            = 0;
    uint32_t last_hit_ms_            = 0;
    bool     has_hit_once_           = false;
    FusedToF last_fused_             = {};
};

// ---- Deterministic Priority Sumo FSM (P0..P8) ----
class SumoFSM {
public:
    SumoFSM() { reset(0); }

    void reset(uint32_t now_ms) {
        state_              = State::WAIT_START;
        state_enter_ms_     = now_ms;
        match_start_ms_     = now_ms;
        countdown_active_   = false;
        countdown_start_ms_ = 0;
        latched_gambit_     = Gambit::AUTO_SCAN;
        post_edge_until_ms_ = 0;
        last_seen_ms_       = 0;
        has_seen_target_    = false;
        last_seen_dir_      = 1;
        off_center_start_ms_= 0;
        off_center_active_  = false;

        // Edge escape latches
        edge_latch_         = {};
        edge_spin_dir_      = 1;

        // Under-push latches
        peel_right_         = true;
        peel_consec_count_  = 0;
        last_peel_ms_       = 0;

        // Stall deadlock latches
        stall_ref_mm_       = TOF_INVALID_MM;
        stall_timer_ms_     = 0;
        stall_alt_dir_      = 1;
        stall_cut_dir_      = 1;

        // Auto-scan latch
        autoscan_dir_       = 1;

        tof_filter_.reset();
    }

    MotorCmd tick(const FsmInput& in) {
        uint32_t now = in.now_ms;

        // ---- P0: SAFETY_STOP always preempts everything ----
        if (in.safety_stop) {
            if (state_ != State::SAFETY_STOP) {
                enterState(State::SAFETY_STOP, now);
            }
            countdown_active_ = false;
            return MotorCmd::coastOff();
        }
        if (state_ == State::SAFETY_STOP) {
            if (in.reset_stop) {
                enterState(State::WAIT_START, now);
            }
            return MotorCmd::coastOff();
        }

        fwd_speed_mm_s_ = in.fwd_speed_mm_s;

        // ---- Update 5-Stage ToF Filter ----
        uint16_t gate_mm = (now < post_edge_until_ms_) ? TOF_GATE_POST_EDGE_MM : TOF_GATE_NORMAL_MM;
        const FusedToF& tof = in.tof_updated
            ? tof_filter_.update(in.raw_tof, now, gate_mm)
            : tof_filter_.last();

        if (tof.any_valid) {
            last_seen_ms_ = now;
            has_seen_target_ = true;
            if (tof.bearing_deg > 1.0f)       last_seen_dir_ = 1;
            else if (tof.bearing_deg < -1.0f) last_seen_dir_ = -1;
        }

        // ---- Active-Match P1 / P2 Preemption ----
        bool in_match = (state_ != State::WAIT_START &&
                         state_ != State::BENCH_DIAG &&
                         state_ != State::SAFETY_STOP);

        if (in_match) {
            // P2: UNDER_PUSH_ESCAPE
            // (a) Rear edge + close front opponent <= 180 mm (or contact)
            // (b) Rear edge triggered while actively reversing in EDGE_ESCAPE
            bool reversing_in_edge = (state_ == State::EDGE_ESCAPE) &&
                                     !edge_latch_.anyRear() &&
                                     !(edge_latch_.ml && !edge_latch_.fl && !edge_latch_.fr) &&
                                     !(edge_latch_.mr && !edge_latch_.fl && !edge_latch_.fr) &&
                                     ((now - state_enter_ms_) >= EDGE_BRAKE_MS);

            if (in.edge.anyRear() && (tof.front_close || reversing_in_edge) &&
                state_ != State::UNDER_PUSH_ESCAPE) {
                enterUnderPush(in.edge, tof, now);
            }
            // P1: EDGE_ESCAPE
            else if (in.edge.anyFrontOrSide() &&
                     state_ != State::EDGE_ESCAPE &&
                     state_ != State::UNDER_PUSH_ESCAPE) {
                enterEdgeEscape(in.edge, now);
            }
            // P1 special case: Rear edge alone (no front opponent) while not already escaping
            else if (in.edge.anyRear() && !tof.front_close &&
                     state_ != State::EDGE_ESCAPE &&
                     state_ != State::UNDER_PUSH_ESCAPE) {
                enterEdgeEscape(in.edge, now);
            }
        }

        uint32_t dt = now - state_enter_ms_;

        switch (state_) {
            case State::SAFETY_STOP:
                return MotorCmd::coastOff();

            case State::WAIT_START: {
                uint8_t dip = in.dip_bits & 0x07;
                if (dip == static_cast<uint8_t>(Gambit::BENCH_DIAG)) {
                    countdown_active_ = false;
                    enterState(State::BENCH_DIAG, now);
                    return MotorCmd::coastOff();
                }
                if (in.start_trigger && !countdown_active_) {
                    countdown_active_ = true;
                    countdown_start_ms_ = now;
                    latched_gambit_ = static_cast<Gambit>(dip);
                }
                if (countdown_active_ && (now - countdown_start_ms_ >= START_COUNTDOWN_MS)) {
                    countdown_active_ = false;
                    match_start_ms_ = now;
                    latched_gambit_ = static_cast<Gambit>(dip);
                    autoscan_dir_ = 1;
                    enterState(State::OPENING_GAMBIT, now);
                    return stepOpeningGambit(tof, 0, now);
                }
                return MotorCmd::coastOff();
            }

            case State::BENCH_DIAG:
                // Motors hard-disabled; exit only if DIP leaves 111
                if ((in.dip_bits & 0x07) != static_cast<uint8_t>(Gambit::BENCH_DIAG)) {
                    enterState(State::WAIT_START, now);
                }
                return MotorCmd::coastOff();

            case State::OPENING_GAMBIT:
                return stepOpeningGambit(tof, dt, now);

            case State::EDGE_ESCAPE:
                return stepEdgeEscape(dt, now);

            case State::UNDER_PUSH_ESCAPE:
                return stepUnderPush(in.edge, tof, dt, now);

            case State::STALL_DEADLOCK_BREAK:
                return stepStallBreak(tof, dt, now);

            case State::PUSH_RAM:
                return stepPushRam(tof, dt, now);

            case State::TRACK_AND_ALIGN:
                return stepTrackAndAlign(tof, now);

            case State::SEARCH:
                return stepSearch(tof, dt, now);
        }

        return MotorCmd::coastOff();
    }

    // ---- Introspection Getters ----
    State           state()            const { return state_; }
    Gambit          latchedGambit()    const { return latched_gambit_; }
    bool            countdownActive()  const { return countdown_active_; }
    uint32_t        countdownRemMs(uint32_t now_ms) const {
        if (!countdown_active_) return 0;
        uint32_t elapsed = now_ms - countdown_start_ms_;
        return (elapsed >= START_COUNTDOWN_MS) ? 0 : (START_COUNTDOWN_MS - elapsed);
    }
    uint32_t        stateElapsedMs(uint32_t now_ms) const { return now_ms - state_enter_ms_; }
    uint32_t        matchElapsedMs(uint32_t now_ms) const { return now_ms - match_start_ms_; }
    bool            inPostEdgeGate(uint32_t now_ms) const { return now_ms < post_edge_until_ms_; }
    bool            inTiebreaker(uint32_t now_ms)   const {
        return (now_ms - match_start_ms_) >= TIEBREAKER_BIAS_MS;
    }
    int8_t          lastSeenDir()      const { return last_seen_dir_; }
    const FusedToF& lastToF()          const { return tof_filter_.last(); }

private:
    void enterState(State s, uint32_t now) {
        state_ = s;
        state_enter_ms_ = now;
        if (s == State::PUSH_RAM) {
            stall_ref_mm_ = tof_filter_.last().best_mm;
            stall_timer_ms_ = now;
            off_center_active_ = false;
        }
    }

    void enterEdgeEscape(const EdgeInput& edge, uint32_t now) {
        edge_latch_ = edge;
        if (edge.fl && !edge.fr)      edge_spin_dir_ = 1;  // Turn right away from FL
        else if (edge.fr && !edge.fl) edge_spin_dir_ = -1; // Turn left away from FR
        else                          edge_spin_dir_ = (last_seen_dir_ != 0) ? last_seen_dir_ : 1;
        enterState(State::EDGE_ESCAPE, now);
    }

    void enterUnderPush(const EdgeInput& edge, const FusedToF& tof, uint32_t now) {
        // Track consecutive triggers within 1.5 s to widen turn toward 180 deg
        if (last_peel_ms_ != 0 && (now - last_peel_ms_ <= 1500)) {
            if (peel_consec_count_ < 10) peel_consec_count_++;
        } else {
            peel_consec_count_ = 1;
        }
        last_peel_ms_ = now;

        // Choose peel direction away from triggered rear/front corner (matches sim_akhada.py)
        if (edge.fl && !edge.fr) {
            peel_right_ = true;  // FL on cliff -> turn right to pull left corner inward
        } else if (edge.fr && !edge.fl) {
            peel_right_ = false; // FR on cliff -> turn left to pull right corner inward
        } else if (edge.br && !edge.bl) {
            peel_right_ = false; // BR hit -> swing rear left (L=-15, R=+100)
        } else if (edge.bl && !edge.br) {
            peel_right_ = true;  // BL hit -> swing rear right (L=+100, R=-15)
        } else {
            // Both BL & BR: peel left when SR >= SL, right when SL > SR (matches sim_akhada.py)
            uint16_t sl = tof.valid[TOF_SL] ? tof.dist_mm[TOF_SL] : TOF_INVALID_MM;
            uint16_t sr = tof.valid[TOF_SR] ? tof.dist_mm[TOF_SR] : TOF_INVALID_MM;
            peel_right_ = (sl > sr);
        }
        enterState(State::UNDER_PUSH_ESCAPE, now);
    }

    void enterStallBreak(const FusedToF& tof, uint32_t now) {
        // Compare SL vs SR clearance; alternate L/R on tie or repeated stalls
        uint16_t sl = tof.valid[TOF_SL] ? tof.dist_mm[TOF_SL] : TOF_INVALID_MM;
        uint16_t sr = tof.valid[TOF_SR] ? tof.dist_mm[TOF_SR] : TOF_INVALID_MM;
        if (sl > sr + 100)      stall_cut_dir_ = -1;
        else if (sr > sl + 100) stall_cut_dir_ = 1;
        else                    stall_cut_dir_ = stall_alt_dir_;
        stall_alt_dir_ = static_cast<int8_t>(-stall_alt_dir_);
        enterState(State::STALL_DEADLOCK_BREAK, now);
    }

    MotorCmd stepOpeningGambit(const FusedToF& tof, uint32_t dt, uint32_t now) {
        // Early-exit rule for DIP 000..100: confirmed front/any target <= 1000 mm after 60 ms
        bool early_hit_100 = tof.any_valid && (tof.best_mm <= TOF_GAMBIT_EXIT_MM);

        switch (latched_gambit_) {
            case Gambit::ADJ_LEFT_90:
                if (dt >= GAMBIT_BLIND_MS && early_hit_100) {
                    enterState(State::TRACK_AND_ALIGN, now);
                    return stepTrackAndAlign(tof, now);
                }
                if (dt >= 250) {
                    enterState(State::SEARCH, now);
                    return stepSearch(tof, 0, now);
                }
                return MotorCmd::drive(-90, 90);

            case Gambit::ADJ_RIGHT_90:
                if (dt >= GAMBIT_BLIND_MS && early_hit_100) {
                    enterState(State::TRACK_AND_ALIGN, now);
                    return stepTrackAndAlign(tof, now);
                }
                if (dt >= 250) {
                    enterState(State::SEARCH, now);
                    return stepSearch(tof, 0, now);
                }
                return MotorCmd::drive(90, -90);

            case Gambit::CENTER_PROBE:
                if (dt >= GAMBIT_BLIND_MS && early_hit_100) {
                    enterState(State::TRACK_AND_ALIGN, now);
                    return stepTrackAndAlign(tof, now);
                }
                if (dt >= 350) {
                    enterState(State::SEARCH, now);
                    return stepSearch(tof, 0, now);
                }
                return MotorCmd::drive(70, 70);

            case Gambit::ARC_FLANK_L:
                // No early-exit on front ToF: avoids canceling flank cut into head-on wedge/rusher
                if (dt < ARC_FLANK_CUT_MS)
                    return MotorCmd::drive(-50, 100); // Tight initial cut off centerline
                if (dt < ARC_FLANK_CUT_MS + ARC_FLANK_ARC_MS)
                    return MotorCmd::drive(35, 95);   // Left-flank arc sweep
                if (dt < ARC_FLANK_CUT_MS + ARC_FLANK_ARC_MS + 150)
                    return MotorCmd::drive(95, -95);  // Snap right into exposed flank
                enterState(State::SEARCH, now);
                return stepSearch(tof, 0, now);

            case Gambit::ARC_FLANK_R:
                // No early-exit on front ToF: avoids canceling flank cut into head-on wedge/rusher
                if (dt < ARC_FLANK_CUT_MS)
                    return MotorCmd::drive(100, -50); // Tight initial cut off centerline
                if (dt < ARC_FLANK_CUT_MS + ARC_FLANK_ARC_MS)
                    return MotorCmd::drive(95, 35);   // Right-flank arc sweep
                if (dt < ARC_FLANK_CUT_MS + ARC_FLANK_ARC_MS + 150)
                    return MotorCmd::drive(-95, 95);  // Snap left into exposed flank
                enterState(State::SEARCH, now);
                return stepSearch(tof, 0, now);

            case Gambit::MATADOR_COUNTER:
                // Phase 1 (0..280 ms): curved reverse-left dodge (do NOT early-exit on rusher)
                if (dt < 280) return MotorCmd::drive(-80, -20);
                // Phase 2 (280..480 ms): spin right to track flank (early-exit allowed here)
                if (early_hit_100) {
                    enterState(State::TRACK_AND_ALIGN, now);
                    return stepTrackAndAlign(tof, now);
                }
                if (dt < 480) return MotorCmd::drive(85, -85);
                enterState(State::SEARCH, now);
                return stepSearch(tof, 0, now);

            case Gambit::AUTO_SCAN:
                // Scan-first (0..60 ms), lock immediately on any valid hit <= 1100 mm
                if (tof.any_valid && tof.best_mm <= TOF_AUTOSCAN_EXIT_MM) {
                    enterState(State::TRACK_AND_ALIGN, now);
                    return stepTrackAndAlign(tof, now);
                }
                if (dt < 60) {
                    return MotorCmd::brakeNow();
                }
                // Blind after 60 ms -> fast scan spin up to 420 ms
                if (dt < 420) {
                    return MotorCmd::drive(85 * autoscan_dir_, -85 * autoscan_dir_);
                }
                enterState(State::SEARCH, now);
                return stepSearch(tof, 0, now);

            case Gambit::BENCH_DIAG:
                enterState(State::BENCH_DIAG, now);
                return MotorCmd::coastOff();
        }
        return MotorCmd::coastOff();
    }

    MotorCmd stepEdgeEscape(uint32_t dt, uint32_t now) {
        // Case 1: Rear edge alone (BL/BR, no front/side) -> forward surge 180 ms
        if (edge_latch_.anyRear() && !edge_latch_.anyFrontOrSide()) {
            if (dt < REAR_SURGE_MS) {
                return MotorCmd::drive(85, 85);
            }
            post_edge_until_ms_ = now + POST_EDGE_GATE_MS;
            enterState(State::SEARCH, now);
            return MotorCmd::drive(55 * last_seen_dir_, -55 * last_seen_dir_);
        }

        // Case 2: Mid-left only (ML, no FL/FR) -> hard arc-right forward 220 ms
        if (edge_latch_.ml && !edge_latch_.fl && !edge_latch_.fr && !edge_latch_.mr) {
            if (dt < 220) {
                return MotorCmd::drive(100, 40);
            }
            post_edge_until_ms_ = now + POST_EDGE_GATE_MS;
            enterState(State::SEARCH, now);
            return MotorCmd::drive(55, -55);
        }

        // Case 3: Mid-right only (MR, no FL/FR) -> hard arc-left forward 220 ms
        if (edge_latch_.mr && !edge_latch_.fl && !edge_latch_.fr && !edge_latch_.ml) {
            if (dt < 220) {
                return MotorCmd::drive(40, 100);
            }
            post_edge_until_ms_ = now + POST_EDGE_GATE_MS;
            enterState(State::SEARCH, now);
            return MotorCmd::drive(-55, 55);
        }

        // Case 4: Front edge (FL, FR, or FL+FR)
        // Phase 1: Active short-brake (60 ms)
        if (dt < EDGE_BRAKE_MS) {
            return MotorCmd::brakeNow();
        }
        // Phase 2: Corner-aware retreat (200 ms)
        if (dt < EDGE_BRAKE_MS + EDGE_REVERSE_MS) {
            if (edge_latch_.fl && !edge_latch_.fr)      return MotorCmd::drive(-85, -55);
            else if (edge_latch_.fr && !edge_latch_.fl) return MotorCmd::drive(-55, -85);
            else                                        return MotorCmd::drive(-80, -80);
        }
        // Phase 3: Turn inward away from line (350 ms)
        if (dt < EDGE_BRAKE_MS + EDGE_REVERSE_MS + EDGE_SPIN_MS) {
            return MotorCmd::drive(85 * edge_spin_dir_, -85 * edge_spin_dir_);
        }

        post_edge_until_ms_ = now + POST_EDGE_GATE_MS;
        enterState(State::SEARCH, now);
        return MotorCmd::drive(55 * edge_spin_dir_, -55 * edge_spin_dir_);
    }

    MotorCmd stepUnderPush(const EdgeInput& edge, const FusedToF& tof, uint32_t dt, uint32_t now) {
        // Widen peel if triggered >= 2 times consecutively
        uint32_t peel_ms = UNDER_PUSH_PEEL_MS + ((peel_consec_count_ >= 2) ? 100 : 0);

        // Phase 1: Pivot-Juke (never reverse both wheels; ML/MR side-edge blocked mid-peel)
        if (dt < peel_ms) {
            return peel_right_ ? MotorCmd::drive(100, -15) : MotorCmd::drive(-15, 100);
        }

        // Phase 2: Arc-break forward tangential slide past opponent flank (270 ms)
        if (edge.fl || edge.fr) {
            enterEdgeEscape(edge, now);
            return stepEdgeEscape(0, now);
        }
        if (dt < peel_ms + UNDER_PUSH_ARC_MS) {
            return peel_right_ ? MotorCmd::drive(100, 50) : MotorCmd::drive(50, 100);
        }

        if (tof.any_valid) {
            enterState(State::TRACK_AND_ALIGN, now);
            return stepTrackAndAlign(tof, now);
        }
        enterState(State::SEARCH, now);
        return stepSearch(tof, 0, now);
    }

    MotorCmd stepStallBreak(const FusedToF& tof, uint32_t dt, uint32_t now) {
        // Phase 1: Curved snap-back off opponent's wedge centerline (140 ms)
        if (dt < STALL_BACK_MS) {
            return (stall_cut_dir_ > 0) ? MotorCmd::drive(-95, -35) : MotorCmd::drive(-35, -95);
        }
        // Phase 2: Cut angle 50-65 deg (160 ms)
        if (dt < STALL_BACK_MS + STALL_CUT_MS) {
            return MotorCmd::drive(95 * stall_cut_dir_, -95 * stall_cut_dir_);
        }
        // Phase 3: Flank surge (220 ms)
        if (dt < STALL_BACK_MS + STALL_CUT_MS + STALL_SURGE_MS) {
            return (stall_cut_dir_ > 0) ? MotorCmd::drive(100, 65) : MotorCmd::drive(65, 100);
        }

        if (tof.any_valid) {
            enterState(State::TRACK_AND_ALIGN, now);
            return stepTrackAndAlign(tof, now);
        }
        enterState(State::SEARCH, now);
        return stepSearch(tof, 0, now);
    }

    MotorCmd stepPushRam(const FusedToF& tof, uint32_t dt, uint32_t now) {
        // Track target off-center or lost > 150 ms
        bool centered_now = tof.any_valid && (fabsf(tof.bearing_deg) <= 35.0f || tof.any_contact);
        if (!centered_now) {
            if (!off_center_active_) {
                off_center_active_ = true;
                off_center_start_ms_ = now;
            } else if (now - off_center_start_ms_ > 150) {
                enterState(State::TRACK_AND_ALIGN, now);
                return stepTrackAndAlign(tof, now);
            }
        } else {
            off_center_active_ = false;
        }

        // Stall deadlock detection: flat distance (< 40 mm change) for >= STALL_TRIGGER_MS
        if (tof.any_valid) {
            int diff = static_cast<int>(tof.best_mm) - static_cast<int>(stall_ref_mm_);
            if (diff < 0) diff = -diff;
            if (diff >= static_cast<int>(STALL_DELTA_MM)) {
                stall_ref_mm_ = tof.best_mm;
                stall_timer_ms_ = now;
            }
        }
        // Forward progress (speed estimate above threshold) means not stalled: restart timer
        if (fwd_speed_mm_s_ > STALL_PROGRESS_MM_S) {
            stall_ref_mm_ = tof.any_valid ? tof.best_mm : stall_ref_mm_;
            stall_timer_ms_ = now;
        }
        if (now - stall_timer_ms_ >= STALL_TRIGGER_MS) {
            enterStallBreak(tof, now);
            return stepStallBreak(tof, 0, now);
        }

        // Traction-managed full drive: ramp 85% -> 100% over 80 ms + +/-35% steering trim
        constexpr float DEG_TO_RAD = 3.14159265f / 180.0f;
        int base = 85 + static_cast<int>((dt >= 80) ? 15 : (dt * 15 / 80));
        int trim = static_cast<int>(clampf(tof.bearing_deg * DEG_TO_RAD * 95.0f, -35.0f, 35.0f));
        return MotorCmd::drive(base + trim, base - trim);
    }

    MotorCmd stepTrackAndAlign(const FusedToF& tof, uint32_t now) {
        if (tof.centered_close) {
            enterState(State::PUSH_RAM, now);
            return stepPushRam(tof, 0, now);
        }
        if (!tof.any_valid && has_seen_target_ && (now - last_seen_ms_ > TARGET_LOST_MS)) {
            enterState(State::SEARCH, now);
            return stepSearch(tof, 0, now);
        }
        if (tof.any_valid) {
            // Proportional steering: KP_STEER_RAD (0.617 rad^-1) x 1.25 gain, clamped +/-85%
            // Base throttle: 90% (<15 deg), 55% (15..32 deg), ALIGN_THROTTLE_PCT=12% (>32 deg)
            constexpr float DEG_TO_RAD = 3.14159265f / 180.0f;
            float u_turn = clampf(tof.bearing_deg * DEG_TO_RAD * KP_STEER_RAD * 125.0f, -85.0f, 85.0f);
            float abs_b = fabsf(tof.bearing_deg);
            int base = (abs_b < 15.0f) ? 90 : ((abs_b > ALIGN_HIGH_ERR_DEG) ? ALIGN_THROTTLE_PCT : 55);
            int turn = static_cast<int>(u_turn);
            return MotorCmd::drive(base + turn, base - turn);
        }
        // Brief coast-spin in last seen direction while within TARGET_LOST_MS grace window
        return MotorCmd::drive(55 * last_seen_dir_, -55 * last_seen_dir_);
    }

    MotorCmd stepSearch(const FusedToF& tof, uint32_t dt, uint32_t now) {
        bool tiebreaker = (now - match_start_ms_) >= TIEBREAKER_BIAS_MS;

        // Post-edge inward center-reclaim step: move back toward Dohyo center before resuming sweep
        // unless a close opponent is already inside the tightened post-edge gate (850 mm).
        if ((now < post_edge_until_ms_) && dt < (tiebreaker ? 150u : 220u)) {
            if (!tof.persistent_target || tof.best_mm > TOF_GATE_POST_EDGE_MM) {
                int v = tiebreaker ? 60 : 75;
                return MotorCmd::drive(v, v);
            }
        }

        // Stage 4 persistence gate: require 2 consecutive valid hits within 60 ms
        if (tof.persistent_target) {
            enterState(State::TRACK_AND_ALIGN, now);
            return stepTrackAndAlign(tof, now);
        }

        // Sweep + step pattern (shorter forward step in tie-breaker to camp near center)
        uint32_t spin_ms = tiebreaker ? 500 : 450;
        uint32_t step_ms = tiebreaker ? 120 : 250;
        uint32_t phase   = dt % (spin_ms + step_ms);

        if (phase < spin_ms) {
            return MotorCmd::drive(55 * last_seen_dir_, -55 * last_seen_dir_);
        }
        return MotorCmd::drive(55, 55);
    }

    State    state_              = State::WAIT_START;
    uint32_t state_enter_ms_     = 0;
    uint32_t match_start_ms_     = 0;
    bool     countdown_active_   = false;
    uint32_t countdown_start_ms_ = 0;
    Gambit   latched_gambit_     = Gambit::AUTO_SCAN;
    uint32_t post_edge_until_ms_ = 0;
    uint32_t last_seen_ms_       = 0;
    bool     has_seen_target_    = false;
    int8_t   last_seen_dir_      = 1;
    uint32_t off_center_start_ms_= 0;
    bool     off_center_active_  = false;

    EdgeInput edge_latch_        = {};
    int8_t    edge_spin_dir_     = 1;

    bool     peel_right_         = true;
    uint8_t  peel_consec_count_  = 0;
    uint32_t last_peel_ms_       = 0;

    uint16_t stall_ref_mm_       = TOF_INVALID_MM;
    uint32_t stall_timer_ms_     = 0;
    int8_t   stall_alt_dir_      = 1;
    int8_t   stall_cut_dir_      = 1;

    int8_t   autoscan_dir_       = 1;
    int16_t  fwd_speed_mm_s_     = 0;

    ToFFilter tof_filter_        = {};
};

} // namespace sumo
