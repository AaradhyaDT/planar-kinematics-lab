// Host C++17 Unit Test Suite for firmware/include/fsm_core.h
// Compile & run:
//   g++ -std=c++17 -Wall -Wextra -Werror -Ifirmware/include firmware/test/test_fsm.cpp -o test_fsm.exe
//   ./test_fsm.exe

#include <cstdio>
#include <cstdlib>
#include <cmath>
#include "fsm_core.h"
#include "bsp_hal.h"

using namespace sumo;

static int g_passed = 0;
static int g_failed = 0;

#define EXPECT(cond) do { \
    if (!(cond)) { \
        std::fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #cond); \
        g_failed++; \
        return; \
    } \
} while (0)

#define RUN_TEST(fn) do { \
    int before = g_failed; \
    fn(); \
    if (g_failed == before) { \
        g_passed++; \
        std::printf("PASS: %s\n", #fn); \
    } \
} while (0)

// Helper: advance FSM from WAIT_START through 5 s countdown into OPENING_GAMBIT
static void startMatch(SumoFSM& fsm, uint8_t dip, uint32_t& t) {
    fsm.reset(t);
    FsmInput in = {};
    in.now_ms = t;
    in.dip_bits = dip;
    in.start_trigger = true;
    MotorCmd cmd = fsm.tick(in);
    EXPECT(!cmd.enable);
    EXPECT(fsm.state() == State::WAIT_START);
    EXPECT(fsm.countdownActive());

    t += START_COUNTDOWN_MS - 10;
    in.now_ms = t;
    in.start_trigger = false;
    fsm.tick(in);
    EXPECT(fsm.state() == State::WAIT_START);

    t += 10;
    in.now_ms = t;
    fsm.tick(in);
    EXPECT(fsm.state() == State::OPENING_GAMBIT);
}

// Helper: feed N identical ToF frames at 20 ms spacing to clear median-of-3 + 2-hit persistence
static MotorCmd feedToF(SumoFSM& fsm, uint32_t& t, const RawToFReading& raw,
                        int frames = 3, EdgeInput edge = {}) {
    MotorCmd cmd = {};
    for (int k = 0; k < frames; k++) {
        t += 20;
        FsmInput in = {};
        in.now_ms = t;
        in.raw_tof = raw;
        in.tof_updated = true;
        in.edge = edge;
        cmd = fsm.tick(in);
    }
    return cmd;
}

static RawToFReading makeToF(int ch, uint16_t mm, bool sat = false, bool to = false) {
    RawToFReading r = {};
    r.dist_mm[ch] = mm;
    r.saturated[ch] = sat;
    r.timeout[ch] = to;
    return r;
}

// 1. Test DIP 111 BENCH_DIAG locks motors OFF
static void test_bench_diag_locks_motors() {
    SumoFSM fsm;
    fsm.reset(0);
    FsmInput in = {};
    in.now_ms = 10;
    in.dip_bits = 0b111;
    in.start_trigger = true;
    MotorCmd cmd = fsm.tick(in);
    EXPECT(fsm.state() == State::BENCH_DIAG);
    EXPECT(!cmd.enable && cmd.left_pct == 0 && cmd.right_pct == 0);

    // Even with edge and close target, motors stay locked OFF
    in.now_ms = 500;
    in.edge.fl = true;
    in.raw_tof = makeToF(TOF_FC, 100);
    cmd = fsm.tick(in);
    EXPECT(fsm.state() == State::BENCH_DIAG);
    EXPECT(!cmd.enable && cmd.left_pct == 0 && cmd.right_pct == 0);
}

// 2. Test all 7 DIP opening gambits (000..110)
static void test_all_7_opening_gambits() {
    // 000 ADJ_LEFT_90: L=-90, R=+90 for 250 ms -> SEARCH
    {
        SumoFSM fsm; uint32_t t = 100;
        startMatch(fsm, 0b000, t);
        FsmInput in = {}; in.now_ms = t + 20;
        MotorCmd cmd = fsm.tick(in);
        EXPECT(cmd.left_pct == -90 && cmd.right_pct == 90);
        in.now_ms = t + 250;
        fsm.tick(in);
        EXPECT(fsm.state() == State::SEARCH);
    }
    // 001 ADJ_RIGHT_90: L=+90, R=-90 for 250 ms -> SEARCH
    {
        SumoFSM fsm; uint32_t t = 100;
        startMatch(fsm, 0b001, t);
        FsmInput in = {}; in.now_ms = t + 20;
        MotorCmd cmd = fsm.tick(in);
        EXPECT(cmd.left_pct == 90 && cmd.right_pct == -90);
        in.now_ms = t + 250;
        fsm.tick(in);
        EXPECT(fsm.state() == State::SEARCH);
    }
    // 010 CENTER_PROBE: L=+70, R=+70 for 350 ms; early-exit on target <= 1000 mm after 60 ms
    {
        SumoFSM fsm; uint32_t t = 100;
        startMatch(fsm, 0b010, t);
        FsmInput in = {}; in.now_ms = t + 20;
        MotorCmd cmd = fsm.tick(in);
        EXPECT(cmd.left_pct == 70 && cmd.right_pct == 70);
        // Feed target at 600 mm after 60 ms blind-guard -> early exit to TRACK_AND_ALIGN
        feedToF(fsm, t, makeToF(TOF_FC, 600), 3); // t += 60
        t += 20;
        in.now_ms = t; in.raw_tof = makeToF(TOF_FC, 600);
        fsm.tick(in);
        EXPECT(fsm.state() == State::TRACK_AND_ALIGN);
    }
    // 011 ARC_FLANK_L: 140 ms tight cut (-50, +100), 280 ms arc (35, 95), 150 ms snap (95, -95) -> SEARCH
    {
        SumoFSM fsm; uint32_t t = 100;
        startMatch(fsm, 0b011, t);
        FsmInput in = {}; in.now_ms = t + 50;
        MotorCmd c0 = fsm.tick(in);
        EXPECT(c0.left_pct == -50 && c0.right_pct == 100);
        in.now_ms = t + ARC_FLANK_CUT_MS + 50;
        MotorCmd c1 = fsm.tick(in);
        EXPECT(c1.left_pct == 35 && c1.right_pct == 95);
        in.now_ms = t + ARC_FLANK_CUT_MS + ARC_FLANK_ARC_MS + 30;
        MotorCmd c2 = fsm.tick(in);
        EXPECT(c2.left_pct == 95 && c2.right_pct == -95);
        in.now_ms = t + ARC_FLANK_CUT_MS + ARC_FLANK_ARC_MS + 150;
        fsm.tick(in);
        EXPECT(fsm.state() == State::SEARCH);
    }
    // 100 ARC_FLANK_R: 140 ms tight cut (+100, -50), 280 ms arc (95, 35), 150 ms snap (-95, 95) -> SEARCH
    {
        SumoFSM fsm; uint32_t t = 100;
        startMatch(fsm, 0b100, t);
        FsmInput in = {}; in.now_ms = t + 50;
        MotorCmd c0 = fsm.tick(in);
        EXPECT(c0.left_pct == 100 && c0.right_pct == -50);
        in.now_ms = t + ARC_FLANK_CUT_MS + 50;
        MotorCmd c1 = fsm.tick(in);
        EXPECT(c1.left_pct == 95 && c1.right_pct == 35);
        in.now_ms = t + ARC_FLANK_CUT_MS + ARC_FLANK_ARC_MS + 30;
        MotorCmd c2 = fsm.tick(in);
        EXPECT(c2.left_pct == -95 && c2.right_pct == 95);
        in.now_ms = t + ARC_FLANK_CUT_MS + ARC_FLANK_ARC_MS + 150;
        fsm.tick(in);
        EXPECT(fsm.state() == State::SEARCH);
    }
    // 101 MATADOR_COUNTER: Phase 1 (-80, -20) 0..280 ms (no early exit), Phase 2 (85, -85) 280..480 ms
    {
        SumoFSM fsm; uint32_t t = 100;
        startMatch(fsm, 0b101, t);
        FsmInput in = {}; in.now_ms = t + 100;
        MotorCmd c1 = fsm.tick(in);
        EXPECT(c1.left_pct == -80 && c1.right_pct == -20);
        in.now_ms = t + 300;
        MotorCmd c2 = fsm.tick(in);
        EXPECT(c2.left_pct == 85 && c2.right_pct == -85);
        in.now_ms = t + 480;
        fsm.tick(in);
        EXPECT(fsm.state() == State::SEARCH);
    }
    // 110 AUTO_SCAN: Scan-first 0..60 ms brake, then spin; locks immediately on <= 1100 mm
    {
        SumoFSM fsm; uint32_t t = 100;
        startMatch(fsm, 0b110, t);
        FsmInput in = {}; in.now_ms = t + 20;
        MotorCmd c1 = fsm.tick(in);
        EXPECT(c1.brake && c1.enable);
        in.now_ms = t + 100;
        MotorCmd c2 = fsm.tick(in);
        EXPECT(c2.left_pct == 85 && c2.right_pct == -85);
        // Detect target on SR at 900 mm -> immediate TRACK_AND_ALIGN
        t += 100;
        feedToF(fsm, t, makeToF(TOF_SR, 900), 3);
        EXPECT(fsm.state() == State::TRACK_AND_ALIGN);
    }
}

// 3. Test P0 SAFETY_STOP preemption and recovery
static void test_p0_safety_stop() {
    SumoFSM fsm; uint32_t t = 0;
    startMatch(fsm, 0b010, t);
    FsmInput in = {};
    in.now_ms = t + 50;
    in.safety_stop = true;
    MotorCmd cmd = fsm.tick(in);
    EXPECT(fsm.state() == State::SAFETY_STOP);
    EXPECT(!cmd.enable && cmd.left_pct == 0 && cmd.right_pct == 0);

    // Remains safely halted even after safety_stop deasserts, until reset_stop
    in.now_ms = t + 100;
    in.safety_stop = false;
    cmd = fsm.tick(in);
    EXPECT(fsm.state() == State::SAFETY_STOP);
    EXPECT(!cmd.enable);

    in.now_ms = t + 150;
    in.reset_stop = true;
    cmd = fsm.tick(in);
    EXPECT(fsm.state() == State::WAIT_START);
    EXPECT(!cmd.enable);
}

// 4. Test P1 EDGE_ESCAPE corner-aware behaviors (FL, FR, FL+FR, ML, MR, BL alone)
static void test_p1_edge_escape_corners() {
    // FL only -> active brake, curved retreat (-85, -55), spin RIGHT (+85, -85), post-edge gate active
    {
        SumoFSM fsm; uint32_t t = 0;
        startMatch(fsm, 0b010, t);
        t += 20;
        FsmInput in = {}; in.now_ms = t; in.edge.fl = true;
        MotorCmd c_brake = fsm.tick(in);
        EXPECT(fsm.state() == State::EDGE_ESCAPE);
        EXPECT(c_brake.brake && c_brake.enable);

        in.edge.fl = false;
        in.now_ms = t + EDGE_BRAKE_MS + 10;
        MotorCmd c_rev = fsm.tick(in);
        EXPECT(c_rev.left_pct == -85 && c_rev.right_pct == -55);

        in.now_ms = t + EDGE_BRAKE_MS + EDGE_REVERSE_MS + 10;
        MotorCmd c_spin = fsm.tick(in);
        EXPECT(c_spin.left_pct == 85 && c_spin.right_pct == -85);

        in.now_ms = t + EDGE_BRAKE_MS + EDGE_REVERSE_MS + EDGE_SPIN_MS;
        fsm.tick(in);
        EXPECT(fsm.state() == State::SEARCH);
        EXPECT(fsm.inPostEdgeGate(in.now_ms));
    }
    // FR only -> curved retreat (-55, -85), spin LEFT (-85, +85)
    {
        SumoFSM fsm; uint32_t t = 0;
        startMatch(fsm, 0b010, t);
        t += 20;
        FsmInput in = {}; in.now_ms = t; in.edge.fr = true;
        fsm.tick(in);
        in.edge.fr = false;
        in.now_ms = t + EDGE_BRAKE_MS + 10;
        MotorCmd c_rev = fsm.tick(in);
        EXPECT(c_rev.left_pct == -55 && c_rev.right_pct == -85);
        in.now_ms = t + EDGE_BRAKE_MS + EDGE_REVERSE_MS + 10;
        MotorCmd c_spin = fsm.tick(in);
        EXPECT(c_spin.left_pct == -85 && c_spin.right_pct == 85);
    }
    // ML only -> hard arc-right forward (+100, +40)
    {
        SumoFSM fsm; uint32_t t = 0;
        startMatch(fsm, 0b010, t);
        t += 20;
        FsmInput in = {}; in.now_ms = t; in.edge.ml = true;
        MotorCmd c = fsm.tick(in);
        EXPECT(fsm.state() == State::EDGE_ESCAPE);
        EXPECT(c.left_pct == 100 && c.right_pct == 40);
    }
    // MR only -> hard arc-left forward (+40, +100)
    {
        SumoFSM fsm; uint32_t t = 0;
        startMatch(fsm, 0b010, t);
        t += 20;
        FsmInput in = {}; in.now_ms = t; in.edge.mr = true;
        MotorCmd c = fsm.tick(in);
        EXPECT(fsm.state() == State::EDGE_ESCAPE);
        EXPECT(c.left_pct == 40 && c.right_pct == 100);
    }
    // BL alone (no front target) -> forward surge (+85, +85)
    {
        SumoFSM fsm; uint32_t t = 0;
        startMatch(fsm, 0b010, t);
        t += 20;
        FsmInput in = {}; in.now_ms = t; in.edge.bl = true;
        MotorCmd c = fsm.tick(in);
        EXPECT(fsm.state() == State::EDGE_ESCAPE);
        EXPECT(c.left_pct == 85 && c.right_pct == 85);
    }
}

// 5. Test P2 UNDER_PUSH_ESCAPE (rear edge + close front opponent <= 180 mm)
static void test_p2_under_push_escape() {
    SumoFSM fsm; uint32_t t = 0;
    startMatch(fsm, 0b010, t);

    // Opponent close in front at 120 mm
    feedToF(fsm, t, makeToF(TOF_FC, 120), 3);

    // Trigger BR rear edge -> must NOT reverse both wheels; peel left (L=-15, R=+100)
    t += 20;
    FsmInput in = {};
    in.now_ms = t;
    in.raw_tof = makeToF(TOF_FC, 120);
    in.edge.br = true;
    MotorCmd c1 = fsm.tick(in);
    EXPECT(fsm.state() == State::UNDER_PUSH_ESCAPE);
    EXPECT(c1.left_pct == -15 && c1.right_pct == 100);

    // Phase 2 arc-break forward (+50, +100); opponent clears out of front cone
    in.edge.br = false;
    in.raw_tof = RawToFReading{};
    in.now_ms = t + UNDER_PUSH_PEEL_MS + 10;
    MotorCmd c2 = fsm.tick(in);
    EXPECT(c2.left_pct == 50 && c2.right_pct == 100);

    in.now_ms = t + UNDER_PUSH_PEEL_MS + 40;
    fsm.tick(in);

    // Exits after UNDER_PUSH_PEEL_MS (130) + UNDER_PUSH_ARC_MS (270) -> SEARCH
    in.now_ms = t + UNDER_PUSH_PEEL_MS + UNDER_PUSH_ARC_MS + 5;
    fsm.tick(in);
    EXPECT(fsm.state() == State::SEARCH);
}

// 6. Test P6 PUSH_RAM -> P3 STALL_DEADLOCK_BREAK after 1800 ms flat push
static void test_p3_stall_deadlock_break() {
    SumoFSM fsm; uint32_t t = 0;
    startMatch(fsm, 0b010, t);

    // Wait past gambit blind window and lock centered close target (150 mm)
    t += 70;
    feedToF(fsm, t, makeToF(TOF_FC, 150), 4);
    EXPECT(fsm.state() == State::PUSH_RAM);

    // Hold flat distance (150 mm, < 40 mm change) up to just before 1800 ms
    while (fsm.stateElapsedMs(t) < STALL_TRIGGER_MS - 40) {
        t += 20;
        FsmInput in = {};
        in.now_ms = t;
        in.raw_tof = makeToF(TOF_FC, 150);
        fsm.tick(in);
    }
    EXPECT(fsm.state() == State::PUSH_RAM);

    // Crossing STALL_TRIGGER_MS triggers STALL_DEADLOCK_BREAK Phase 1 curved snap-back (-95/-35)
    t += 60;
    FsmInput in = {};
    in.now_ms = t;
    in.raw_tof = makeToF(TOF_FC, 150);
    MotorCmd c_back = fsm.tick(in);
    EXPECT(fsm.state() == State::STALL_DEADLOCK_BREAK);
    EXPECT((c_back.left_pct == -95 && c_back.right_pct == -35) ||
           (c_back.left_pct == -35 && c_back.right_pct == -95));

    // Phase 2 cut angle, Phase 3 surge (target clears during cut/surge), then exit -> SEARCH
    uint32_t brk_start = t;
    in.raw_tof = RawToFReading{};
    in.now_ms = brk_start + STALL_BACK_MS + 10;
    MotorCmd c_cut = fsm.tick(in);
    EXPECT(c_cut.left_pct == -c_cut.right_pct && std::abs(c_cut.left_pct) == 95);

    in.now_ms = brk_start + STALL_BACK_MS + STALL_CUT_MS + 10;
    MotorCmd c_surge = fsm.tick(in);
    EXPECT((c_surge.left_pct == 100 && c_surge.right_pct == 65) ||
           (c_surge.left_pct == 65 && c_surge.right_pct == 100));

    in.now_ms = brk_start + STALL_BACK_MS + STALL_CUT_MS + STALL_SURGE_MS + 5;
    fsm.tick(in);
    EXPECT(fsm.state() == State::SEARCH);
}

// 7. Test 5-stage anti-spectator filtering (>1200 mm normal, >850 mm post-edge, 2-hit persistence, weighted bearing)
static void test_anti_spectator_and_bearing_fusion() {
    ToFFilter f;
    f.reset();

    // Spectator at 1350 mm (> 1200 mm normal gate) -> rejected
    for (int k = 0; k < 4; k++) {
        FusedToF out = f.update(makeToF(TOF_FC, 1350), 20 * (k + 1), TOF_GATE_NORMAL_MM);
        EXPECT(!out.any_valid && !out.persistent_target);
    }

    // Target at 1050 mm -> accepted under normal 1200 mm gate (valid-only median + 2-hit persistence)
    f.reset();
    FusedToF r1 = f.update(makeToF(TOF_FC, 1050), 20, TOF_GATE_NORMAL_MM);
    EXPECT(r1.any_valid && !r1.persistent_target); // 1st valid hit (single glint rejected by Stage 4)
    FusedToF r2 = f.update(makeToF(TOF_FC, 1050), 40, TOF_GATE_NORMAL_MM);
    EXPECT(r2.any_valid && r2.persistent_target && r2.best_mm == 1050); // 2nd consecutive hit confirmed

    // Same 1050 mm target rejected under post-edge 850 mm gate!
    f.reset();
    for (int k = 0; k < 4; k++) {
        FusedToF out = f.update(makeToF(TOF_FC, 1050), 20 * (k + 1), TOF_GATE_POST_EDGE_MM);
        EXPECT(!out.any_valid);
    }

    // Target at 800 mm accepted under post-edge 850 mm gate
    f.reset();
    for (int k = 0; k < 3; k++) {
        f.update(makeToF(TOF_FC, 800), 20 * (k + 1), TOF_GATE_POST_EDGE_MM);
    }
    EXPECT(f.last().persistent_target && f.last().best_mm == 800);

    // Stage 5: Inverse-distance weighted bearing fusion
    // FL (-26 deg) at 200 mm (w = 1/200) and SR (+65 deg) at 600 mm (w = 1/600)
    // Expected = (-26/200 + 65/600) / (1/200 + 1/600) = (-78 + 65) / 4 = -3.25 deg
    f.reset();
    RawToFReading dual = {};
    dual.dist_mm[TOF_FL] = 200;
    dual.dist_mm[TOF_SR] = 600;
    for (int k = 0; k < 3; k++) {
        f.update(dual, 20 * (k + 1), TOF_GATE_NORMAL_MM);
    }
    EXPECT(std::fabs(f.last().bearing_deg - (-3.25f)) < 0.05f);
}

// 8. Test Stage 1 min-range saturation-to-contact cure (<30 mm / sat after close target -> 0 mm)
static void test_saturation_to_contact() {
    ToFFilter f;
    f.reset();

    // Approach at 100 mm
    for (int k = 0; k < 3; k++) {
        f.update(makeToF(TOF_FC, 100), 20 * (k + 1), TOF_GATE_NORMAL_MM);
    }
    EXPECT(f.last().valid[TOF_FC] && f.last().dist_mm[TOF_FC] == 100);

    // Slam into wedge: sensor saturates (saturated=true, dist=0) -> mapped to 0 mm contact!
    FusedToF contact_out = f.update(makeToF(TOF_FC, 0, /*sat=*/true, /*to=*/false), 80, TOF_GATE_NORMAL_MM);
    EXPECT(contact_out.valid[TOF_FC]);
    EXPECT(contact_out.dist_mm[TOF_FC] == 0);
    EXPECT(contact_out.contact[TOF_FC] && contact_out.any_contact);
    EXPECT(contact_out.front_close && contact_out.centered_close);
}

// 9. Test P8 SEARCH 90 s tie-breaker inward bias
static void test_p8_search_tiebreaker_bias() {
    SumoFSM fsm; uint32_t t = 0;
    startMatch(fsm, 0b000, t);

    // Advance past 90 s match time and trigger an edge escape
    t += TIEBREAKER_BIAS_MS + 100;
    EXPECT(fsm.inTiebreaker(t));

    FsmInput in = {}; in.now_ms = t; in.edge.fl = true;
    fsm.tick(in);
    EXPECT(fsm.state() == State::EDGE_ESCAPE);

    // Finish EDGE_ESCAPE -> enters SEARCH with post_edge_until_ms active
    in.edge.fl = false;
    t += EDGE_BRAKE_MS + EDGE_REVERSE_MS + EDGE_SPIN_MS;
    in.now_ms = t;
    fsm.tick(in);
    EXPECT(fsm.state() == State::SEARCH);

    // In tie-breaker mode right after edge escape, SEARCH drives inward (+60, +60) for 150 ms
    t += 50;
    in.now_ms = t;
    MotorCmd c_inward = fsm.tick(in);
    EXPECT(c_inward.left_pct == 60 && c_inward.right_pct == 60);
}

// 10. Test tuned Monte Carlo constants match sim/mc-report.md §5.3
static void test_tuned_mc_constants() {
    EXPECT(UNDER_PUSH_PEEL_MS == 130);
    EXPECT(UNDER_PUSH_ARC_MS == 270);
    EXPECT(STALL_TRIGGER_MS == 1400);
    EXPECT(ARC_FLANK_CUT_MS == 140);
    EXPECT(ARC_FLANK_ARC_MS == 280);
    EXPECT(std::fabs(ALIGN_HIGH_ERR_DEG - 32.0f) < 0.01f);
    EXPECT(ALIGN_THROTTLE_PCT == 12);
    EXPECT(std::fabs(KP_STEER_RAD - 0.617f) < 0.001f);
}

// 11. Test ARC_FLANK_L/R 140 ms tight initial cut before 280 ms flank arc
static void test_arc_flank_cut_and_arc_timing() {
    // ARC_FLANK_L boundary checks
    {
        SumoFSM fsm; uint32_t t = 0;
        startMatch(fsm, 0b011, t);
        FsmInput in = {};
        in.now_ms = t + 139;
        MotorCmd c_cut_end = fsm.tick(in);
        EXPECT(c_cut_end.left_pct == -50 && c_cut_end.right_pct == 100);

        in.now_ms = t + 140;
        MotorCmd c_arc_start = fsm.tick(in);
        EXPECT(c_arc_start.left_pct == 35 && c_arc_start.right_pct == 95);

        in.now_ms = t + 419;
        MotorCmd c_arc_end = fsm.tick(in);
        EXPECT(c_arc_end.left_pct == 35 && c_arc_end.right_pct == 95);

        in.now_ms = t + 420;
        MotorCmd c_snap = fsm.tick(in);
        EXPECT(c_snap.left_pct == 95 && c_snap.right_pct == -95);
    }
    // ARC_FLANK_R boundary checks
    {
        SumoFSM fsm; uint32_t t = 0;
        startMatch(fsm, 0b100, t);
        FsmInput in = {};
        in.now_ms = t + 139;
        MotorCmd c_cut_end = fsm.tick(in);
        EXPECT(c_cut_end.left_pct == 100 && c_cut_end.right_pct == -50);

        in.now_ms = t + 140;
        MotorCmd c_arc_start = fsm.tick(in);
        EXPECT(c_arc_start.left_pct == 95 && c_arc_start.right_pct == 35);
    }
}

// 12. Test UNDER_PUSH_ESCAPE Phase-1 ML/MR side-edge preemption immunity
static void test_under_push_phase1_ml_mr_immunity() {
    SumoFSM fsm; uint32_t t = 0;
    startMatch(fsm, 0b010, t);

    // Close front opponent at 120 mm
    feedToF(fsm, t, makeToF(TOF_FC, 120), 3);

    // BL rear hit triggers UNDER_PUSH_ESCAPE right-peel (+100, -15)
    t += 20;
    FsmInput in = {};
    in.now_ms = t;
    in.raw_tof = makeToF(TOF_FC, 120);
    in.edge.bl = true;
    MotorCmd c0 = fsm.tick(in);
    EXPECT(fsm.state() == State::UNDER_PUSH_ESCAPE);
    EXPECT(c0.left_pct == 100 && c0.right_pct == -15);

    // Assert ML + MR side edges mid-peel (dt = 60 ms < 130 ms): must NOT preempt!
    in.edge = {};
    in.edge.ml = true;
    in.edge.mr = true;
    in.now_ms = t + 60;
    MotorCmd c_mid = fsm.tick(in);
    EXPECT(fsm.state() == State::UNDER_PUSH_ESCAPE);
    EXPECT(c_mid.left_pct == 100 && c_mid.right_pct == -15);

    // Also verify ML alone during Phase-2 (dt = 180 ms) stays in UNDER_PUSH_ESCAPE arc-break (+100, +50)
    in.edge = {};
    in.edge.ml = true;
    in.now_ms = t + 180;
    MotorCmd c_arc = fsm.tick(in);
    EXPECT(fsm.state() == State::UNDER_PUSH_ESCAPE);
    EXPECT(c_arc.left_pct == 100 && c_arc.right_pct == 50);

    // Front corner FL during Phase-2 DOES escalate to EDGE_ESCAPE
    in.edge = {};
    in.edge.fl = true;
    in.now_ms = t + 200;
    fsm.tick(in);
    EXPECT(fsm.state() == State::EDGE_ESCAPE);
}

// 13. Test UNDER_PUSH_ESCAPE consecutive peel widening (130 -> 230 ms within 1.5 s)
static void test_under_push_consecutive_widening() {
    SumoFSM fsm; uint32_t t = 0;
    startMatch(fsm, 0b010, t);
    feedToF(fsm, t, makeToF(TOF_FC, 120), 3);

    // First peel completes at 130 + 270 = 400 ms
    t += 20;
    FsmInput in = {};
    in.now_ms = t; in.raw_tof = makeToF(TOF_FC, 120); in.edge.br = true;
    fsm.tick(in);
    EXPECT(fsm.state() == State::UNDER_PUSH_ESCAPE);
    in.edge.br = false;
    in.now_ms = t + 405;
    fsm.tick(in);
    EXPECT(fsm.state() != State::UNDER_PUSH_ESCAPE);

    // Second peel within 1.5 s widens Phase-1 to 130 + 100 = 230 ms
    t += 600;
    in.now_ms = t; in.raw_tof = makeToF(TOF_FC, 120); in.edge.br = true;
    fsm.tick(in);
    EXPECT(fsm.state() == State::UNDER_PUSH_ESCAPE);
    in.edge.br = false;
    in.now_ms = t + 180; // Still in Phase-1 pivot (-15, 100)
    MotorCmd c_wide = fsm.tick(in);
    EXPECT(c_wide.left_pct == -15 && c_wide.right_pct == 100);
    in.now_ms = t + 235; // Now in Phase-2 arc (50, 100)
    MotorCmd c_arc = fsm.tick(in);
    EXPECT(c_arc.left_pct == 50 && c_arc.right_pct == 100);
}

// 14. Test TRACK_AND_ALIGN anti-orbit throttle (12% base when |bearing| > 32 deg)
static void test_track_align_anti_orbit_throttle() {
    // High bearing error: SR (+65 deg > 32 deg) at 600 mm -> base=12, turn=+85 -> L=97, R=-73
    {
        SumoFSM fsm; uint32_t t = 0;
        startMatch(fsm, 0b110, t); // AUTO_SCAN locks immediately on <= 1100 mm
        t += 20;
        MotorCmd cmd = feedToF(fsm, t, makeToF(TOF_SR, 600), 3);
        EXPECT(fsm.state() == State::TRACK_AND_ALIGN);
        float raw_turn = 65.0f * (3.14159265f / 180.0f) * KP_STEER_RAD * 125.0f;
        int expected_turn = static_cast<int>(clampf(raw_turn, -85.0f, 85.0f));
        EXPECT(cmd.left_pct == ALIGN_THROTTLE_PCT + expected_turn);
        EXPECT(cmd.right_pct == ALIGN_THROTTLE_PCT - expected_turn);
    }
    // Mid bearing error: FR (+26 deg, 15 <= 26 <= 32) at 600 mm -> base=55
    {
        SumoFSM fsm; uint32_t t = 0;
        startMatch(fsm, 0b110, t);
        t += 20;
        MotorCmd cmd = feedToF(fsm, t, makeToF(TOF_FR, 600), 3);
        EXPECT(fsm.state() == State::TRACK_AND_ALIGN);
        float raw_turn = 26.0f * (3.14159265f / 180.0f) * KP_STEER_RAD * 125.0f;
        int expected_turn = static_cast<int>(clampf(raw_turn, -85.0f, 85.0f));
        EXPECT(cmd.left_pct == 55 + expected_turn);
        EXPECT(cmd.right_pct == 55 - expected_turn);
    }
    // Low bearing error: FC (0 deg < 15 deg) at 600 mm -> base=90, turn=0
    {
        SumoFSM fsm; uint32_t t = 0;
        startMatch(fsm, 0b110, t);
        t += 20;
        MotorCmd cmd = feedToF(fsm, t, makeToF(TOF_FC, 600), 3);
        EXPECT(fsm.state() == State::TRACK_AND_ALIGN);
        EXPECT(cmd.left_pct == 90 && cmd.right_pct == 90);
    }
}

// 15. Test STALL_TRIGGER_MS exact 1400 ms trigger boundary
static void test_stall_trigger_1400ms_boundary() {
    SumoFSM fsm; uint32_t t = 0;
    startMatch(fsm, 0b010, t);
    t += 70;
    feedToF(fsm, t, makeToF(TOF_FC, 150), 4);
    EXPECT(fsm.state() == State::PUSH_RAM);
    uint32_t enter_t = t - fsm.stateElapsedMs(t);

    FsmInput in = {};
    in.raw_tof = makeToF(TOF_FC, 150);

    // At +1399 ms, still in PUSH_RAM
    t = enter_t + 1399;
    in.now_ms = t;
    fsm.tick(in);
    EXPECT(fsm.state() == State::PUSH_RAM);

    // At +1400 ms, transitions to STALL_DEADLOCK_BREAK
    t = enter_t + 1400;
    in.now_ms = t;
    MotorCmd c = fsm.tick(in);
    EXPECT(fsm.state() == State::STALL_DEADLOCK_BREAK);
    EXPECT((c.left_pct == -95 && c.right_pct == -35) ||
           (c.left_pct == -35 && c.right_pct == -95));
}

// 16. Test BSP HAL profile config, non-blocking fault blink/beep codes & VBAT conversion
static void test_bsp_hal_profiles_and_fault_codes() {
    EXPECT(bsp::ACTIVE_PROFILE.id == bsp::EventProfile::YANTRA_SUMO);
    EXPECT(bsp::ACTIVE_PROFILE.active_tof_count == 5);
    EXPECT(bsp::ACTIVE_PROFILE.active_tcrt_count == 6);
    EXPECT(bsp::ACTIVE_PROFILE.start_delay_ms == 5000);

    // Fault priority order: SAFETY_STOP > TOF_INIT_FAIL > LOW_BATTERY > I2C_RECOVERY > BENCH_DIAG > COUNTDOWN > NONE
    EXPECT(bsp::selectFaultCode(true, true, true, true, true, true) == bsp::FaultCode::SAFETY_STOP);
    EXPECT(bsp::selectFaultCode(false, true, true, true, true, true) == bsp::FaultCode::TOF_INIT_FAIL);
    EXPECT(bsp::selectFaultCode(false, false, true, true, true, true) == bsp::FaultCode::LOW_BATTERY);
    EXPECT(bsp::selectFaultCode(false, false, false, true, true, true) == bsp::FaultCode::I2C_RECOVERY);
    EXPECT(bsp::selectFaultCode(false, false, false, false, true, true) == bsp::FaultCode::BENCH_DIAG);
    EXPECT(bsp::selectFaultCode(false, false, false, false, false, true) == bsp::FaultCode::COUNTDOWN);
    EXPECT(bsp::selectFaultCode(false, false, false, false, false, false) == bsp::FaultCode::NONE);

    // Non-blocking pulse patterns
    EXPECT(bsp::diagOutput(bsp::FaultCode::NONE, 0).led_on && !bsp::diagOutput(bsp::FaultCode::NONE, 0).buzzer_on);
    EXPECT(bsp::diagOutput(bsp::FaultCode::COUNTDOWN, 200).led_on && bsp::diagOutput(bsp::FaultCode::COUNTDOWN, 200).buzzer_on);
    EXPECT(!bsp::diagOutput(bsp::FaultCode::COUNTDOWN, 700).led_on && !bsp::diagOutput(bsp::FaultCode::COUNTDOWN, 700).buzzer_on);
    EXPECT(bsp::diagOutput(bsp::FaultCode::SAFETY_STOP, 50).led_on && !bsp::diagOutput(bsp::FaultCode::SAFETY_STOP, 50).buzzer_on);
    EXPECT(bsp::diagOutput(bsp::FaultCode::SAFETY_STOP, 250).led_on);
    EXPECT(!bsp::diagOutput(bsp::FaultCode::SAFETY_STOP, 500).led_on);

    // Count exact number of pulses in one cycle for TOF_INIT_FAIL (4) & I2C_RECOVERY (3) & LOW_BATTERY (5)
    auto countEdges = [](bsp::FaultCode code, uint32_t period_ms) {
        int edges = 0; bool prev = false;
        for (uint32_t ms = 0; ms < period_ms; ms += 10) {
            bool cur = bsp::diagOutput(code, ms).led_on;
            if (cur && !prev) edges++;
            prev = cur;
        }
        return edges;
    };
    EXPECT(countEdges(bsp::FaultCode::I2C_RECOVERY, 2000) == 3);
    EXPECT(countEdges(bsp::FaultCode::TOF_INIT_FAIL, 2000) == 4);
    EXPECT(countEdges(bsp::FaultCode::LOW_BATTERY, 2500) == 5);

    // 12.6 V across 100k/22k -> 2.272 V -> raw ADC ~2820
    uint32_t mv = bsp::vbatAdcToMv(2820);
    EXPECT(mv >= 12500 && mv <= 12700);
}

// 17. Test forward-progress speed estimate resets the stall timer (no false STALL while advancing)
static void test_stall_timer_reset_on_forward_progress() {
    SumoFSM fsm; uint32_t t = 0;
    startMatch(fsm, 0b010, t);
    t += 70;
    feedToF(fsm, t, makeToF(TOF_FC, 150), 4);
    EXPECT(fsm.state() == State::PUSH_RAM);

    // 3000 ms of flat ToF but advancing at 300 mm/s: must never stall-break
    for (int k = 0; k < 150; k++) {
        t += 20;
        FsmInput in = {};
        in.now_ms = t;
        in.raw_tof = makeToF(TOF_FC, 150);
        in.fwd_speed_mm_s = 300;
        fsm.tick(in);
        EXPECT(fsm.state() == State::PUSH_RAM);
    }
    // Speed estimate drops to 0: stall breaks after STALL_TRIGGER_MS
    uint32_t t0 = t;
    while (fsm.state() == State::PUSH_RAM && (t - t0) < STALL_TRIGGER_MS + 100) {
        t += 20;
        FsmInput in = {};
        in.now_ms = t;
        in.raw_tof = makeToF(TOF_FC, 150);
        in.fwd_speed_mm_s = 0;
        fsm.tick(in);
    }
    EXPECT(fsm.state() == State::STALL_DEADLOCK_BREAK);
    EXPECT((t - t0) >= STALL_TRIGGER_MS - 20 && (t - t0) <= STALL_TRIGGER_MS + 40);
}

int main() {
    RUN_TEST(test_bench_diag_locks_motors);
    RUN_TEST(test_all_7_opening_gambits);
    RUN_TEST(test_p0_safety_stop);
    RUN_TEST(test_p1_edge_escape_corners);
    RUN_TEST(test_p2_under_push_escape);
    RUN_TEST(test_p3_stall_deadlock_break);
    RUN_TEST(test_anti_spectator_and_bearing_fusion);
    RUN_TEST(test_saturation_to_contact);
    RUN_TEST(test_p8_search_tiebreaker_bias);
    RUN_TEST(test_tuned_mc_constants);
    RUN_TEST(test_arc_flank_cut_and_arc_timing);
    RUN_TEST(test_under_push_phase1_ml_mr_immunity);
    RUN_TEST(test_under_push_consecutive_widening);
    RUN_TEST(test_track_align_anti_orbit_throttle);
    RUN_TEST(test_stall_trigger_1400ms_boundary);
    RUN_TEST(test_bsp_hal_profiles_and_fault_codes);
    RUN_TEST(test_stall_timer_reset_on_forward_progress);

    std::printf("\nSummary: %d passed, %d failed\n", g_passed, g_failed);
    return (g_failed == 0) ? 0 : 1;
}
