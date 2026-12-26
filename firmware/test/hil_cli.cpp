// Hardware-in-the-Loop (HIL) Line-Based CLI Bridge for sumo::SumoFSM
// Zero Arduino / zero wireless dependencies. Compiles with host g++ -std=c++17
// and runs the real C++ firmware FSM + 5-stage ToF filter inside sim/sim_akhada.py.
//
// Protocol (stdin -> stdout, one line per command):
//   PING
//     -> PONG
//   RESET <now_ms>
//     -> OK
//   T <now_ms> <tof_upd> <edge_mask> <d0> <d1> <d2> <d3> <d4> <to_mask> <sat_mask> <dip> <start> <estop> [fwd_mm_s]
//     -> <left_pct> <right_pct> <enable> <brake> <state_id> <post_edge_active>
//   QUIT
//     -> (exits 0)
//
// Bitmasks:
//   edge_mask: bit0=FL, bit1=FR, bit2=ML, bit3=MR, bit4=BL, bit5=BR
//   to_mask / sat_mask: bit0=FC, bit1=FL, bit2=FR, bit3=SL, bit4=SR (pins.h order)

#include <cstdio>
#include <cstring>
#include <cstdint>
#include "fsm_core.h"

int main() {
    std::setvbuf(stdin, nullptr, _IOLBF, 4096);
    std::setvbuf(stdout, nullptr, _IOLBF, 4096);

    sumo::SumoFSM fsm;
    fsm.reset(0);

    char line[256];
    while (std::fgets(line, sizeof(line), stdin) != nullptr) {
        if (line[0] == 'T' && (line[1] == ' ' || line[1] == '\t')) {
            unsigned long now_ms = 0;
            unsigned tof_upd = 0, edge_mask = 0;
            unsigned d[5] = {2000, 2000, 2000, 2000, 2000};
            unsigned to_mask = 0, sat_mask = 0;
            unsigned dip = 0, start_trig = 0, estop = 0;
            int fwd_mm_s = 0;

            int parsed = std::sscanf(
                line + 2,
                "%lu %u %u %u %u %u %u %u %u %u %u %u %u %d",
                &now_ms, &tof_upd, &edge_mask,
                &d[0], &d[1], &d[2], &d[3], &d[4],
                &to_mask, &sat_mask, &dip, &start_trig, &estop, &fwd_mm_s);

            if (parsed != 13 && parsed != 14) {
                std::puts("ERR PARSE");
                std::fflush(stdout);
                continue;
            }

            sumo::FsmInput in = {};
            in.now_ms = static_cast<uint32_t>(now_ms);
            in.tof_updated = (tof_upd != 0);
            in.edge.fl = (edge_mask & 0x01u) != 0;
            in.edge.fr = (edge_mask & 0x02u) != 0;
            in.edge.ml = (edge_mask & 0x04u) != 0;
            in.edge.mr = (edge_mask & 0x08u) != 0;
            in.edge.bl = (edge_mask & 0x10u) != 0;
            in.edge.br = (edge_mask & 0x20u) != 0;

            for (int i = 0; i < sumo::TOF_COUNT; i++) {
                in.raw_tof.dist_mm[i] = static_cast<uint16_t>(d[i]);
                in.raw_tof.timeout[i] = (to_mask & (1u << i)) != 0;
                in.raw_tof.saturated[i] = (sat_mask & (1u << i)) != 0;
            }

            in.dip_bits = static_cast<uint8_t>(dip & 0x07u);
            in.start_trigger = (start_trig != 0);
            in.safety_stop = (estop != 0);
            in.fwd_speed_mm_s = static_cast<int16_t>(fwd_mm_s);

            sumo::MotorCmd cmd = fsm.tick(in);
            std::printf("%d %d %d %d %u %d\n",
                        static_cast<int>(cmd.left_pct),
                        static_cast<int>(cmd.right_pct),
                        cmd.enable ? 1 : 0,
                        cmd.brake ? 1 : 0,
                        static_cast<unsigned>(fsm.state()),
                        fsm.inPostEdgeGate(in.now_ms) ? 1 : 0);
            std::fflush(stdout);
        } else if (std::strncmp(line, "RESET", 5) == 0) {
            unsigned long now_ms = 0;
            std::sscanf(line + 5, "%lu", &now_ms);
            fsm.reset(static_cast<uint32_t>(now_ms));
            std::puts("OK");
            std::fflush(stdout);
        } else if (std::strncmp(line, "PING", 4) == 0) {
            std::puts("PONG");
            std::fflush(stdout);
        } else if (std::strncmp(line, "QUIT", 4) == 0) {
            break;
        } else if (line[0] == '\n' || line[0] == '\r' || line[0] == '\0') {
            continue;
        } else {
            std::puts("ERR CMD");
            std::fflush(stdout);
        }
    }
    return 0;
}
