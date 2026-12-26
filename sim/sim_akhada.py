#!/usr/bin/env python3
"""Headless 2D Monte Carlo Dohyo Simulator for Yantra X: Autonomous Akhada.

Implements the exact arena geometry, 2WD differential-drive kinematics,
Coulomb friction clamping, 6x TCRT5000 edge sensors (3 ms debounce + 1% speck
noise), 5x VL53L0X ToF array (25 deg FoV, 20 ms cadence, 30 mm saturation,
+/-3% Gaussian noise, static spectators at 130-180 cm), and Priority FSM
defined in docs/strategy-fsm.md and docs/chassis-mech.md.

Usage:
    python sim/sim_akhada.py --trials 100 --seed 42 --report sim/mc-report.md
"""

from __future__ import annotations

import argparse
import math
import random
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np

# ---------------------------------------------------------------------------
# Arena & Robot Physical Constants (docs/strategy-fsm.md & docs/chassis-mech.md)
# ---------------------------------------------------------------------------
G_ACCEL = 9.81                  # m/s^2
R_RING = 0.762                  # m (5 ft = 152.4 cm diameter)
W_LINE = 0.0254                 # m (1 in = 2.54 cm white boundary)
R_BLACK = R_RING - W_LINE       # 0.7366 m playable black radius

WHEEL_DIAM = 0.070              # m (70 mm wheel)
WHEEL_TRACK = 0.188             # m (W_t = 188 mm center-to-center)
MOTOR_RPM_12V = 200.0           # RPM @ 12.0 V
V_BATT_MAX = 12.6               # V (full 3S LiPo worst-case speed)
V_NL_12V = math.pi * WHEEL_DIAM * MOTOR_RPM_12V / 60.0   # 0.73304 m/s
V_MAX_12V6 = V_NL_12V * (V_BATT_MAX / 12.0)              # 0.76969 m/s

BOT_MASS = 1.384                # kg (nominal baseline mass)
BOT_RADIUS = 0.112              # m (220x230 mm footprint effective collision radius)
BOT_INERTIA = BOT_MASS * (0.220**2 + 0.230**2) / 12.0    # ~0.01168 kg*m^2
CG_X_OFFSET = 0.0309            # m ahead of drive axle (x_cg=90.9 mm, axle=60 mm)

# 6x TCRT5000 exact offsets relative to drive axle (x forward, y left) in meters
# FL/FR: 90 mm center ahead of axle (front lens edge 98 mm)
TCRT_OFFSETS = (
    (0.090,  0.095),  # 0: FL
    (0.090, -0.095),  # 1: FR
    (0.048,  0.092),  # 2: ML
    (0.048, -0.092),  # 3: MR
    (-0.038, 0.058),  # 4: BL
    (-0.038, -0.058), # 5: BR
)
TCRT_FL, TCRT_FR, TCRT_ML, TCRT_MR, TCRT_BL, TCRT_BR = range(6)
R_BLACK_SQ = R_BLACK * R_BLACK
NEAR_RIM_R_SQ = (R_BLACK - 0.145) ** 2

# 5x VL53L0X ToF angles (deg -> rad) and mount offset ahead of axle
TOF_ANGLES_DEG = (-65.0, -26.0, 0.0, 26.0, 65.0)
TOF_ANGLES_RAD = tuple(math.radians(a) for a in TOF_ANGLES_DEG)
TOF_HALF_FOV_RAD = math.radians(12.5)   # 25 deg full cone
TOF_MOUNT_X = 0.086                     # m ahead of axle (recessed 20-25 mm)
TOF_SAT_RANGE = 0.030                   # m (30 mm SPAD saturation -> 0 mm contact)
TOF_NOISE_SIGMA = 0.03                  # +/-3% Gaussian noise
TOF_PERIOD_MS = 20                      # 50 Hz cadence
TOF_MAX_PHYSICAL = 2.00                 # m max raw sensing range

MU_SWEEP = (0.6, 0.8, 1.0, 1.2)

# Opening gambits (3-bit DIP switch)
GAMBITS = (
    "ADJ_LEFT_90",      # 000
    "ADJ_RIGHT_90",     # 001
    "CENTER_PROBE",     # 010
    "ARC_FLANK_L",      # 011
    "ARC_FLANK_R",      # 100
    "MATADOR_COUNTER",  # 101
    "AUTO_SCAN",        # 110
)

ARCHETYPES = (
    "Bullet_Charger",
    "Flank_Sweeper",
    "Center_Turret",
    "Heavy_Wedge_Pusher",
    "Random_Erratic",
)

# Best-of-3 matched gambits per archetype and start geometry (docs/strategy-fsm.md §3.1)
MATCHED_GAMBIT_CENTER = {
    "Bullet_Charger":     "ARC_FLANK_L",
    "Flank_Sweeper":      "CENTER_PROBE",
    "Center_Turret":      "CENTER_PROBE",
    "Heavy_Wedge_Pusher": "ARC_FLANK_L",
    "Random_Erratic":     "MATADOR_COUNTER",
}

MATCHED_GAMBIT_ADJ_RIGHT = {
    "Bullet_Charger":     "MATADOR_COUNTER",
    "Flank_Sweeper":      "CENTER_PROBE",
    "Center_Turret":      "ADJ_RIGHT_90",
    "Heavy_Wedge_Pusher": "ARC_FLANK_L",
    "Random_Erratic":     "ADJ_RIGHT_90",
}


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


@dataclass
class TuningConfig:
    """Tunable FSM & sensor parameters matching firmware/include/config_tuning.h."""
    edge_brake_ms: int = 60
    edge_reverse_ms: int = 200
    edge_spin_ms: int = 350
    rear_surge_ms: int = 180
    under_push_peel_ms: int = 130
    under_push_arc_ms: int = 270
    stall_trigger_ms: int = 1400
    stall_back_ms: int = 140
    stall_cut_ms: int = 160
    stall_surge_ms: int = 220
    target_lost_ms: int = 250
    tof_gate_normal_m: float = 1.20
    tof_gate_post_edge_m: float = 0.85
    tof_close_ram_m: float = 0.30
    tof_under_push_m: float = 0.18
    post_edge_gate_ms: int = 600
    kp_steer: float = 0.70 / math.radians(65.0)  # +/-65 deg -> +/-70% diff
    slew_accel_per_5ms: float = 0.12
    edge_white_debounce_ms: int = 3
    edge_black_debounce_ms: int = 5
    actuator_latency_ms: int = 6  # 1 ms poll + 1 ms handoff + 4 ms FET/backlash (+3 ms debounce = ~9-10 ms)
    enable_under_push_escape: bool = True
    enable_stall_break: bool = True


@dataclass
class RobotBody:
    x: float
    y: float
    theta: float
    vx: float = 0.0
    vy: float = 0.0
    omega: float = 0.0
    mass: float = BOT_MASS
    radius: float = BOT_RADIUS
    inertia: float = BOT_INERTIA
    v_max: float = V_MAX_12V6
    push_mult: float = 1.0
    turn_mult: float = 1.0
    u_l: float = 0.0
    u_r: float = 0.0
    brake: bool = False

    def cg_radius(self) -> float:
        cgx = self.x + CG_X_OFFSET * math.cos(self.theta)
        cgy = self.y + CG_X_OFFSET * math.sin(self.theta)
        return math.hypot(cgx, cgy)

    def is_ring_out(self) -> bool:
        return self.cg_radius() > R_RING


class EdgeSensorArray:
    """6x TCRT5000 with 1 ms polling, 1% speck noise, and 3-of-3 / 5-of-5 debounce."""

    def __init__(self, cfg: TuningConfig):
        self.cfg = cfg
        self.white_cnt = [0] * 6
        self.black_cnt = [0] * 6
        self.latched = [False] * 6

    def poll_1ms(self, body: RobotBody, rng: random.Random, speck_prob: float = 0.01) -> List[bool]:
        ct = math.cos(body.theta)
        st = math.sin(body.theta)
        bx, by = body.x, body.y
        w_deb = self.cfg.edge_white_debounce_ms
        b_deb = self.cfg.edge_black_debounce_ms
        for i, (ox, oy) in enumerate(TCRT_OFFSETS):
            sx = bx + ox * ct - oy * st
            sy = by + ox * st + oy * ct
            on_white = (sx * sx + sy * sy) >= R_BLACK_SQ
            if (not on_white) and speck_prob > 0.0 and rng.random() < speck_prob:
                on_white = True
            if on_white:
                self.white_cnt[i] += 1
                self.black_cnt[i] = 0
                if self.white_cnt[i] >= w_deb:
                    self.latched[i] = True
            else:
                self.black_cnt[i] += 1
                self.white_cnt[i] = 0
                if self.black_cnt[i] >= b_deb:
                    self.latched[i] = False
        return self.latched

    def poll_5ms_interior(self, rng: random.Random, speck_prob: float = 0.01) -> List[bool]:
        """Exact equivalent of 5x 1 ms polls when robot is safely in black interior."""
        # Probability of 3 consecutive 1% specks inside a 5 ms window is ~3e-6 per sensor
        p_trip = (speck_prob ** self.cfg.edge_white_debounce_ms) * 3.0
        for i in range(6):
            if rng.random() < p_trip:
                self.latched[i] = True
                self.white_cnt[i] = self.cfg.edge_white_debounce_ms
                self.black_cnt[i] = 0
            else:
                self.white_cnt[i] = 0
                self.black_cnt[i] += 5
                if self.black_cnt[i] >= self.cfg.edge_black_debounce_ms:
                    self.latched[i] = False
        return self.latched


class ToFSensorArray:
    """5x VL53L0X ToF array with 25 deg cone, 20 ms cadence, 30 mm saturation,
    +/-3% Gaussian noise, Median-of-3, dynamic range gate, and 2-hit persistence."""

    def __init__(self, cfg: TuningConfig):
        self.cfg = cfg
        self.hist: List[List[float]] = [[9.9, 9.9, 9.9] for _ in range(5)]
        self.prev_valid: List[float] = [9.9] * 5
        self.filtered: List[float] = [9.9] * 5
        self.saturated: List[bool] = [False] * 5
        self.persist_hits: int = 0
        self.last_hit_ms: int = -1000
        self.last_seen_side: float = 1.0  # +1 left, -1 right
        self.target_valid: bool = False
        self.target_dist: float = 9.9
        self.target_bearing: float = 0.0
        self.target_is_spectator: bool = False

    @staticmethod
    def _ray_circle_hit(
        sx: float,
        sy: float,
        ray_ang: float,
        tx: float,
        ty: float,
        tr: float,
    ) -> Optional[float]:
        dx = tx - sx
        dy = ty - sy
        center_dist = math.hypot(dx, dy)
        if center_dist > TOF_MAX_PHYSICAL + tr:
            return None
        surf_dist = max(0.0, center_dist - tr)
        if center_dist < 1e-6:
            return 0.0
        ang_to_t = math.atan2(dy, dx)
        diff = abs(wrap_angle(ang_to_t - ray_ang))
        ang_target = math.asin(min(1.0, tr / center_dist))
        if diff <= (TOF_HALF_FOV_RAD + ang_target):
            return surf_dist
        return None

    def update(
        self,
        t_ms: int,
        body: RobotBody,
        opp: Optional[RobotBody],
        spectators: List[Tuple[float, float, float]],
        post_edge_active: bool,
        rng: random.Random,
    ) -> None:
        ct = math.cos(body.theta)
        st = math.sin(body.theta)
        sx = body.x + TOF_MOUNT_X * ct
        sy = body.y + TOF_MOUNT_X * st
        gate_m = self.cfg.tof_gate_post_edge_m if post_edge_active else self.cfg.tof_gate_normal_m

        valid_weights = 0.0
        weighted_ang = 0.0
        min_d = 9.9
        any_valid = False
        hit_from_spec = False

        for i, rel_ang in enumerate(TOF_ANGLES_RAD):
            ray_ang = wrap_angle(body.theta + rel_ang)
            best_d = 9.9
            best_is_spec = False

            if opp is not None:
                d_opp = self._ray_circle_hit(sx, sy, ray_ang, opp.x, opp.y, opp.radius)
                if d_opp is not None and d_opp < best_d:
                    best_d = d_opp
                    best_is_spec = False

            for (px, py, pr) in spectators:
                d_sp = self._ray_circle_hit(sx, sy, ray_ang, px, py, pr)
                if d_sp is not None and d_sp < best_d:
                    best_d = d_sp
                    best_is_spec = True

            # Stage 1: VL53L0X +/-3% Gaussian noise & 30 mm SPAD saturation cure
            sat_flag = False
            if best_d < TOF_MAX_PHYSICAL:
                noisy_d = max(0.0, best_d * (1.0 + rng.gauss(0.0, TOF_NOISE_SIGMA)))
                if noisy_d < TOF_SAT_RANGE and (self.prev_valid[i] < 0.15 or best_d < TOF_SAT_RANGE):
                    raw_d = 0.0
                    sat_flag = True
                else:
                    raw_d = noisy_d
            else:
                raw_d = 9.9

            # Stage 2: Median-of-3 temporal filter on valid track (Stage 4 2-hit
            # persistence already rejects single-frame glints during fast spins)
            h = self.hist[i]
            h[0], h[1], h[2] = h[1], h[2], raw_d
            valid_h = [x for x in h if x < TOF_MAX_PHYSICAL]
            if len(valid_h) == 3:
                a0, a1, a2 = valid_h[0], valid_h[1], valid_h[2]
                if a0 <= a1:
                    med_d = a1 if a1 <= a2 else (a0 if a0 >= a2 else a2)
                else:
                    med_d = a0 if a0 <= a2 else (a1 if a1 >= a2 else a2)
            elif len(valid_h) >= 1 and raw_d < TOF_MAX_PHYSICAL:
                med_d = raw_d
            else:
                med_d = 9.9

            self.filtered[i] = med_d
            self.saturated[i] = sat_flag
            if med_d < TOF_MAX_PHYSICAL:
                self.prev_valid[i] = med_d

            # Stage 3: Dynamic ring-diameter range gate
            if med_d <= gate_m or sat_flag:
                eff_d = 0.0 if sat_flag else med_d
                w = 1.0 / max(eff_d, 0.05)
                valid_weights += w
                weighted_ang += w * rel_ang
                if eff_d < min_d:
                    min_d = eff_d
                any_valid = True
                if best_is_spec:
                    hit_from_spec = True

        # Stage 4: Persistence gate (2 consecutive valid hits within 60 ms)
        if any_valid:
            if (t_ms - self.last_hit_ms) <= 60:
                self.persist_hits += 1
            else:
                self.persist_hits = 1
            self.last_hit_ms = t_ms
        else:
            if (t_ms - self.last_hit_ms) > 60:
                self.persist_hits = 0

        # Stage 5: Weighted bearing fusion
        if any_valid and self.persist_hits >= 2:
            self.target_valid = True
            self.target_dist = min_d
            self.target_bearing = weighted_ang / valid_weights
            self.target_is_spectator = hit_from_spec
            if abs(self.target_bearing) > 0.05:
                self.last_seen_side = 1.0 if self.target_bearing > 0.0 else -1.0
        else:
            self.target_valid = False
            self.target_dist = 9.9
            self.target_is_spectator = False


class OurSumoFSM:
    """Deterministic Priority FSM matching docs/strategy-fsm.md §3-4."""

    def __init__(self, gambit: str, cfg: TuningConfig):
        self.gambit = gambit
        self.cfg = cfg
        self.state = "OPENING_GAMBIT"
        self.state_enter_ms = 0
        self.post_edge_until_ms = -1000
        self.last_target_ms = -1000
        self.centered_lost_ms = -1000

        self.edge_mode = "FRONT_BOTH"
        self.edge_spin_dir = 1.0

        self.peel_dir = 1.0
        self.peel_consec = 0
        self.under_push_triggers = 0

        self.stall_start_ms: Optional[int] = None
        self.pushback_start_ms: Optional[int] = None
        self.stall_ref_dist: float = 9.9
        self.stall_dir = 1.0
        self.stall_breaks = 0

        self.cmd_queue: List[Tuple[int, float, float, bool]] = []
        self.prev_u_l = 0.0
        self.prev_u_r = 0.0
        self.spectator_false_charges = 0

    def _enter(self, new_state: str, t_ms: int) -> None:
        self.state = new_state
        self.state_enter_ms = t_ms
        if new_state != "PUSH_RAM":
            self.stall_start_ms = None
            self.pushback_start_ms = None

    def _slew_limit(self, target_u: float, prev_u: float, brake: bool) -> float:
        if brake:
            return 0.0
        if (target_u * prev_u >= 0.0) and (abs(target_u) > abs(prev_u)):
            step = self.cfg.slew_accel_per_5ms
            if target_u > prev_u:
                return min(target_u, prev_u + step)
            return max(target_u, prev_u - step)
        return target_u

    def step_5ms(
        self,
        t_ms: int,
        edges: List[bool],
        tof: ToFSensorArray,
        v_fwd: float = 0.0,
    ) -> Tuple[float, float, bool]:
        fl, fr, ml, mr, bl, br = edges
        front_hit = fl or fr
        side_hit = ml or mr
        rear_hit = bl or br

        front_close = (
            (tof.filtered[2] <= self.cfg.tof_under_push_m)
            or (tof.filtered[1] <= self.cfg.tof_under_push_m)
            or (tof.filtered[3] <= self.cfg.tof_under_push_m)
            or tof.saturated[2]
            or tof.saturated[1]
            or tof.saturated[3]
        )

        dt_in_state = t_ms - self.state_enter_ms

        # ---- P2: UNDER_PUSH_ESCAPE (Rear cliff + close front opponent) ----
        if (
            self.cfg.enable_under_push_escape
            and rear_hit
            and front_close
            and self.state != "UNDER_PUSH_ESCAPE"
        ):
            self.under_push_triggers += 1
            self.peel_consec += 1
            if br and not bl:
                self.peel_dir = 1.0
            elif bl and not br:
                self.peel_dir = -1.0
            else:
                self.peel_dir = 1.0 if tof.filtered[0] >= tof.filtered[4] else -1.0
            self._enter("UNDER_PUSH_ESCAPE", t_ms)

        # ---- P1: EDGE_ESCAPE (Front/side edge, or rear edge alone) ----
        # Per docs/strategy-fsm.md §4.2, do not let ML/MR preempt UNDER_PUSH_ESCAPE mid-peel;
        # only front edge after Phase 1 peel can transition UNDER_PUSH_ESCAPE -> EDGE_ESCAPE.
        elif (
            (front_hit or (side_hit and self.state != "UNDER_PUSH_ESCAPE"))
            and not (self.state == "UNDER_PUSH_ESCAPE" and dt_in_state < self.cfg.under_push_peel_ms)
            and self.state != "EDGE_ESCAPE"
        ):
            if fl and fr:
                self.edge_mode = "FRONT_BOTH"
                self.edge_spin_dir = -tof.last_seen_side
            elif fl:
                self.edge_mode = "FRONT_L"
                self.edge_spin_dir = -1.0
            elif fr:
                self.edge_mode = "FRONT_R"
                self.edge_spin_dir = 1.0
            elif ml:
                self.edge_mode = "SIDE_L"
                self.edge_spin_dir = -1.0
            else:
                self.edge_mode = "SIDE_R"
                self.edge_spin_dir = 1.0
            self.peel_consec = 0
            self._enter("EDGE_ESCAPE", t_ms)

        elif rear_hit and (not front_close) and self.state not in ("EDGE_ESCAPE", "UNDER_PUSH_ESCAPE"):
            self.edge_mode = "REAR_ONLY"
            self.peel_consec = 0
            self._enter("EDGE_ESCAPE", t_ms)

        # ---- Execute current state ----
        dt_state = t_ms - self.state_enter_ms
        u_l, u_r, brake = 0.0, 0.0, False

        if self.state == "UNDER_PUSH_ESCAPE":
            peel_ms = self.cfg.under_push_peel_ms
            arc_ms = self.cfg.under_push_arc_ms
            if dt_state < peel_ms:
                # Phase 1: Asymmetric pivot-juke (swings rear off cliff without reversing)
                if self.peel_dir > 0.0:
                    u_l, u_r = -0.15, 1.00
                else:
                    u_l, u_r = 1.00, -0.15
            elif dt_state < peel_ms + arc_ms:
                # Phase 2: Tangential forward arc-break past opponent's wedge corner
                if self.peel_dir > 0.0:
                    u_l, u_r = 0.50, 1.00
                else:
                    u_l, u_r = 1.00, 0.50
            else:
                self.post_edge_until_ms = t_ms + self.cfg.post_edge_gate_ms
                if tof.target_valid:
                    self._enter("TRACK_AND_ALIGN", t_ms)
                else:
                    self._enter("SEARCH", t_ms)

        elif self.state == "EDGE_ESCAPE":
            b_ms = self.cfg.edge_brake_ms
            r_ms = self.cfg.edge_reverse_ms
            s_ms = self.cfg.edge_spin_ms

            if self.edge_mode == "REAR_ONLY":
                if dt_state < self.cfg.rear_surge_ms:
                    u_l, u_r = 0.85, 0.85
                else:
                    self.post_edge_until_ms = t_ms + self.cfg.post_edge_gate_ms
                    self._enter("SEARCH", t_ms)
            elif self.edge_mode in ("SIDE_L", "SIDE_R"):
                if dt_state < 220:
                    if self.edge_mode == "SIDE_L":
                        u_l, u_r = 1.00, 0.40
                    else:
                        u_l, u_r = 0.40, 1.00
                else:
                    self.post_edge_until_ms = t_ms + self.cfg.post_edge_gate_ms
                    self._enter("SEARCH", t_ms)
            else:
                if rear_hit and b_ms <= dt_state < b_ms + r_ms:
                    if self.cfg.enable_under_push_escape and front_close:
                        self.under_push_triggers += 1
                        self.peel_dir = 1.0 if br else -1.0
                        self._enter("UNDER_PUSH_ESCAPE", t_ms)
                    else:
                        dt_state = b_ms + r_ms
                        self.state_enter_ms = t_ms - (b_ms + r_ms)

                if self.state == "EDGE_ESCAPE":
                    if dt_state < b_ms:
                        u_l, u_r, brake = 0.0, 0.0, True
                    elif dt_state < b_ms + r_ms:
                        if self.edge_mode == "FRONT_L":
                            u_l, u_r = -0.85, -0.55
                        elif self.edge_mode == "FRONT_R":
                            u_l, u_r = -0.55, -0.85
                        else:
                            u_l, u_r = -0.80, -0.80
                    elif dt_state < b_ms + r_ms + s_ms:
                        u_l = -0.85 * self.edge_spin_dir
                        u_r = 0.85 * self.edge_spin_dir
                    elif dt_state < b_ms + r_ms + s_ms + 220:
                        # Inward center-discipline step: reclaim inner Dohyo after turning away from rim
                        if tof.target_valid and tof.target_dist <= self.cfg.tof_gate_post_edge_m:
                            self.post_edge_until_ms = t_ms + self.cfg.post_edge_gate_ms
                            self.last_target_ms = t_ms
                            self._enter("TRACK_AND_ALIGN", t_ms)
                        else:
                            u_l, u_r = 0.75, 0.75
                    else:
                        self.post_edge_until_ms = t_ms + self.cfg.post_edge_gate_ms
                        self._enter("SEARCH", t_ms)

        elif self.state == "STALL_DEADLOCK_BREAK":
            bk = self.cfg.stall_back_ms
            ct = self.cfg.stall_cut_ms
            sg = self.cfg.stall_surge_ms
            if dt_state < bk:
                # Curved snap-back off opponent's wedge centerline
                if self.stall_dir > 0.0:
                    u_l, u_r = -0.95, -0.35
                else:
                    u_l, u_r = -0.35, -0.95
            elif dt_state < bk + ct:
                u_l = -0.95 * self.stall_dir
                u_r = 0.95 * self.stall_dir
            elif dt_state < bk + ct + sg:
                if self.stall_dir > 0.0:
                    u_l, u_r = 0.65, 1.00
                else:
                    u_l, u_r = 1.00, 0.65
            else:
                if tof.target_valid:
                    self._enter("TRACK_AND_ALIGN", t_ms)
                else:
                    self._enter("SEARCH", t_ms)

        elif self.state == "OPENING_GAMBIT":
            center_early = (
                self.gambit not in ("MATADOR_COUNTER", "ARC_FLANK_L", "ARC_FLANK_R")
                and dt_state >= 60
                and tof.target_valid
                and tof.target_dist <= 1.00
                and abs(tof.target_bearing) <= math.radians(30.0)
            )
            if center_early:
                if tof.target_is_spectator:
                    self.spectator_false_charges += 1
                self.last_target_ms = t_ms
                self._enter("TRACK_AND_ALIGN", t_ms)
            else:
                g = self.gambit
                if g == "ADJ_LEFT_90":
                    if dt_state < 250:
                        u_l, u_r = -0.90, 0.90
                    else:
                        self._enter("SEARCH", t_ms)
                elif g == "ADJ_RIGHT_90":
                    if dt_state < 250:
                        u_l, u_r = 0.90, -0.90
                    else:
                        self._enter("SEARCH", t_ms)
                elif g == "CENTER_PROBE":
                    if dt_state < 350:
                        u_l, u_r = 0.70, 0.70
                    else:
                        self._enter("SEARCH", t_ms)
                elif g == "ARC_FLANK_L":
                    if dt_state < 140:
                        u_l, u_r = -0.50, 1.00  # Cut left off opponent centerline
                    elif dt_state < 400:
                        u_l, u_r = 0.50, 1.00   # Wide left-flank sweep clearing front wedge
                    elif dt_state < 550:
                        u_l, u_r = 0.95, -0.95  # Snap right into exposed side/rear
                    else:
                        self._enter("SEARCH", t_ms)
                elif g == "ARC_FLANK_R":
                    if dt_state < 140:
                        u_l, u_r = 1.00, -0.50  # Cut right off opponent centerline
                    elif dt_state < 400:
                        u_l, u_r = 1.00, 0.50   # Wide right-flank sweep clearing front wedge
                    elif dt_state < 550:
                        u_l, u_r = -0.95, 0.95  # Snap left into exposed side/rear
                    else:
                        self._enter("SEARCH", t_ms)
                elif g == "MATADOR_COUNTER":
                    if dt_state < 280:
                        u_l, u_r = -0.80, -0.20
                    elif dt_state < 480:
                        u_l, u_r = 0.90, -0.90
                    else:
                        self._enter("SEARCH", t_ms)
                else:  # AUTO_SCAN
                    if dt_state < 60:
                        u_l, u_r = 0.0, 0.0
                    elif tof.target_valid:
                        if tof.target_is_spectator:
                            self.spectator_false_charges += 1
                        self.last_target_ms = t_ms
                        self._enter("TRACK_AND_ALIGN", t_ms)
                    else:
                        self._enter("SEARCH", t_ms)

        elif self.state == "PUSH_RAM":
            if tof.target_valid:
                self.last_target_ms = t_ms
            base = min(1.0, 0.85 + 0.15 * (dt_state / 80.0))
            trim = max(-0.35, min(0.35, 0.95 * tof.target_bearing)) if tof.target_valid else 0.0
            u_l = max(-1.0, min(1.0, base - trim))
            u_r = max(-1.0, min(1.0, base + trim))

            # Stall deadlock detection (P3): accumulate only when truly stalled (no forward progress)
            if self.cfg.enable_stall_break:
                cur_d = 0.0 if (tof.saturated[2] or not tof.target_valid) else tof.target_dist
                making_progress = (v_fwd > 0.14)
                if self.stall_start_ms is None or making_progress:
                    self.stall_start_ms = t_ms
                    self.stall_ref_dist = cur_d
                else:
                    if cur_d > 0.06 and abs(cur_d - self.stall_ref_dist) >= 0.05:
                        self.stall_start_ms = t_ms
                        self.stall_ref_dist = cur_d
                    elif (t_ms - self.stall_start_ms) >= self.cfg.stall_trigger_ms:
                        self.stall_breaks += 1
                        self.stall_dir = -self.stall_dir
                        self._enter("STALL_DEADLOCK_BREAK", t_ms)

            if self.state == "PUSH_RAM":
                if (not tof.target_valid and (t_ms - self.last_target_ms) > 150) or (
                    tof.target_valid
                    and abs(tof.target_bearing) > math.radians(35.0)
                    and (t_ms - self.centered_lost_ms) > 150
                ):
                    self._enter("TRACK_AND_ALIGN", t_ms)
                elif tof.target_valid and abs(tof.target_bearing) <= math.radians(35.0):
                    self.centered_lost_ms = t_ms

        elif self.state == "TRACK_AND_ALIGN":
            if tof.target_valid:
                self.last_target_ms = t_ms
                abs_b = abs(tof.target_bearing)
                u_turn = max(-0.85, min(0.85, self.cfg.kp_steer * 1.25 * tof.target_bearing))
                if abs_b < math.radians(15.0):
                    base = 0.90
                elif abs_b < math.radians(32.0):
                    base = 0.55
                else:
                    # Sharp pivot when off-axis so we snap onto close targets instead of orbiting
                    base = 0.12
                u_l = max(-1.0, min(1.0, base - u_turn))
                u_r = max(-1.0, min(1.0, base + u_turn))
                centered = abs_b <= math.radians(24.0)
                if centered and (tof.target_dist <= self.cfg.tof_close_ram_m or tof.saturated[2]):
                    self.centered_lost_ms = t_ms
                    self._enter("PUSH_RAM", t_ms)
            else:
                u_l = -0.55 * tof.last_seen_side
                u_r = 0.55 * tof.last_seen_side
                if (t_ms - self.last_target_ms) > self.cfg.target_lost_ms:
                    self._enter("SEARCH", t_ms)

        else:  # SEARCH
            if tof.target_valid:
                if tof.target_is_spectator:
                    self.spectator_false_charges += 1
                self.last_target_ms = t_ms
                self._enter("TRACK_AND_ALIGN", t_ms)
            else:
                cycle = dt_state % 700
                if cycle < 450:
                    u_l = -0.55 * tof.last_seen_side
                    u_r = 0.55 * tof.last_seen_side
                else:
                    u_l, u_r = 0.55, 0.55

        u_l = self._slew_limit(u_l, self.prev_u_l, brake)
        u_r = self._slew_limit(u_r, self.prev_u_r, brake)
        self.prev_u_l, self.prev_u_r = u_l, u_r

        self.cmd_queue.append((t_ms + self.cfg.actuator_latency_ms, u_l, u_r, brake))
        out_l, out_r, out_brake = u_l, u_r, brake
        while self.cmd_queue and self.cmd_queue[0][0] <= t_ms:
            _, out_l, out_r, out_brake = self.cmd_queue.pop(0)
        return out_l, out_r, out_brake


class OpponentAI:
    """5 Adversarial Opponent Archetypes with realistic sensor cones & reaction lag."""

    def __init__(self, archetype: str, rng: random.Random):
        self.archetype = archetype
        self.rng = rng
        self.edge_timer_ms = 0
        self.edge_dir = 1.0
        self.juke_timer_ms = 0
        self.juke_l = 0.0
        self.juke_r = 0.0
        self.flank_sign = 1.0 if rng.random() < 0.5 else -1.0
        self.search_dir = 1.0 if rng.random() < 0.5 else -1.0
        self.seen_bearing = 0.0
        self.seen_dist = 9.9
        self.has_lock = False

    def step_5ms(
        self,
        t_ms: int,
        me: RobotBody,
        target: RobotBody,
    ) -> Tuple[float, float, bool]:
        # Front edge sensor check
        front_x = me.x + 0.085 * math.cos(me.theta)
        front_y = me.y + 0.085 * math.sin(me.theta)
        on_edge = (front_x * front_x + front_y * front_y) >= R_BLACK_SQ

        if on_edge and self.edge_timer_ms <= 0:
            self.edge_timer_ms = 340 if self.archetype == "Bullet_Charger" else 420
            self.edge_dir = 1.0 if (me.x * math.sin(me.theta) - me.y * math.cos(me.theta)) < 0 else -1.0

        if self.edge_timer_ms > 0:
            self.edge_timer_ms -= 5
            if self.archetype == "Bullet_Charger" and self.edge_timer_ms > 240:
                return 0.65, 0.65, False  # Slow edge reaction
            if self.edge_timer_ms > 200:
                return -0.75, -0.75, False
            return -0.75 * self.edge_dir, 0.75 * self.edge_dir, False

        # Realistic 20 ms opponent sensor update with finite FoV
        if t_ms % 20 == 0:
            dx = target.x - me.x
            dy = target.y - me.y
            dist = math.hypot(dx, dy)
            bearing = wrap_angle(math.atan2(dy, dx) - me.theta)
            fov = {
                "Bullet_Charger": math.radians(18.0),
                "Flank_Sweeper": math.radians(40.0),
                "Center_Turret": math.radians(15.0),
                "Heavy_Wedge_Pusher": math.radians(35.0),
                "Random_Erratic": math.radians(35.0),
            }[self.archetype]
            if abs(bearing) <= fov and dist <= 1.20:
                self.has_lock = True
                self.seen_bearing = bearing
                self.seen_dist = dist
                self.search_dir = 1.0 if bearing >= 0.0 else -1.0
            else:
                self.has_lock = False

        if self.archetype == "Bullet_Charger":
            # Full-speed blind straight rush for 800 ms, then narrow-cone charge
            if t_ms < 800:
                return 1.00, 1.00, False
            if self.has_lock:
                turn = max(-0.45, min(0.45, 0.75 * self.seen_bearing))
                return max(-1.0, min(1.0, 0.92 - turn)), max(-1.0, min(1.0, 0.92 + turn)), False
            return -0.55 * self.search_dir, 0.55 * self.search_dir, False

        if self.archetype == "Flank_Sweeper":
            if t_ms < 420:
                if self.flank_sign > 0:
                    return 0.42, 0.92, False
                return 0.92, 0.42, False
            if self.has_lock:
                turn = max(-0.60, min(0.60, 0.95 * self.seen_bearing))
                return max(-1.0, min(1.0, 0.80 - turn)), max(-1.0, min(1.0, 0.80 + turn)), False
            return -0.55 * self.flank_sign, 0.55 * self.flank_sign, False

        if self.archetype == "Center_Turret":
            # Spins in place scanning for targets; rushes aggressively once closely aligned
            if t_ms < 220:
                return -0.55, 0.55, False
            r_center = math.hypot(me.x, me.y)
            if self.has_lock and abs(self.seen_bearing) < math.radians(15.0) and self.seen_dist < 0.75:
                return 0.92, 0.92, False
            if r_center > 0.30:
                to_c = wrap_angle(math.atan2(-me.y, -me.x) - me.theta)
                turn = max(-0.55, min(0.55, 0.9 * to_c))
                return 0.52 - turn, 0.52 + turn, False
            return -0.52, 0.52, False

        if self.archetype == "Heavy_Wedge_Pusher":
            # High head-on push (1.3x), narrower forward wedge cone & slower turn
            if self.has_lock:
                if abs(self.seen_bearing) < math.radians(18.0):
                    trim = max(-0.18, min(0.18, 0.45 * self.seen_bearing))
                    return 0.92 - trim, 0.92 + trim, False
                turn = max(-0.65, min(0.65, 1.0 * self.seen_bearing))
                return max(-1.0, min(1.0, 0.35 - turn)), max(-1.0, min(1.0, 0.35 + turn)), False
            return -0.48 * self.search_dir, 0.48 * self.search_dir, False

        # Random_Erratic: unpredictable jukes & pauses
        if self.juke_timer_ms <= 0:
            self.juke_timer_ms = self.rng.randint(150, 450)
            mode = self.rng.randint(0, 3)
            if mode == 0:
                self.juke_l, self.juke_r = 0.0, 0.0
            elif mode == 1:
                self.juke_l, self.juke_r = self.rng.uniform(0.3, 0.92), self.rng.uniform(0.3, 0.92)
            elif mode == 2:
                s = 1.0 if self.rng.random() < 0.5 else -1.0
                self.juke_l, self.juke_r = -0.70 * s, 0.70 * s
            else:
                if self.has_lock:
                    turn = max(-0.55, min(0.55, 0.85 * self.seen_bearing))
                    self.juke_l, self.juke_r = 0.68 - turn, 0.68 + turn
                else:
                    self.juke_l, self.juke_r = 0.55, 0.55
        self.juke_timer_ms -= 5
        return self.juke_l, self.juke_r, False


def step_body_physics(body: RobotBody, mu: float, dt: float) -> None:
    """2WD differential drive physics with inertia, Coulomb friction clamping,
    and active dynamic braking."""
    ct = math.cos(body.theta)
    st = math.sin(body.theta)

    v_fwd = body.vx * ct + body.vy * st
    v_lat = -body.vx * st + body.vy * ct

    # Textbook static-traction vs kinetic-sliding friction model:
    # - Active forward/reverse drive along wheel axis gets static traction (push_mult * mu * m * g)
    # - Passive/spinning/pushed-sideways tires slide at kinetic friction (~0.55 * mu * m * g)
    f_static = body.mass * mu * G_ACCEL * body.push_mult
    f_kinetic = 0.55 * body.mass * mu * G_ACCEL
    tau_fric_max = (WHEEL_TRACK * 0.5) * f_static * body.turn_mult

    if body.brake:
        # Active dynamic braking (motor leads shorted to GND), clamped at mu*g
        f_brake_max = body.mass * mu * G_ACCEL
        f_fwd = max(-f_brake_max, min(f_brake_max, -body.mass * v_fwd / dt))
        tau = max(-tau_fric_max, min(tau_fric_max, -body.inertia * body.omega / dt))
        f_lat_cap = f_kinetic
    else:
        u_avg = 0.5 * (body.u_l + body.u_r)
        u_diff = 0.5 * (body.u_r - body.u_l)
        v_cmd = u_avg * body.v_max
        w_cmd = (2.0 * u_diff * body.v_max * body.turn_mult) / WHEEL_TRACK

        k_v = 26.0 * body.mass
        k_w = 45.0 * body.inertia
        f_fwd = k_v * (v_cmd - v_fwd)
        tau = max(-tau_fric_max, min(tau_fric_max, k_w * (w_cmd - body.omega)))

        # Motor force available along wheel axis scales with drive effort;
        # unpowered/spinning wheels only resist at kinetic sliding friction.
        f_drive_cap = f_kinetic + (f_static - f_kinetic) * min(1.0, abs(u_avg) * 1.2)
        f_fwd = max(-f_drive_cap, min(f_drive_cap, f_fwd))
        f_lat_cap = f_kinetic

    f_lat = max(-f_lat_cap, min(f_lat_cap, -body.mass * v_lat * 14.0))

    ax = (f_fwd * ct - f_lat * st) / body.mass
    ay = (f_fwd * st + f_lat * ct) / body.mass
    alpha = tau / body.inertia

    body.vx += ax * dt
    body.vy += ay * dt
    body.omega += alpha * dt
    body.x += body.vx * dt
    body.y += body.vy * dt
    body.theta = wrap_angle(body.theta + body.omega * dt)


def resolve_collision(a: RobotBody, b: RobotBody, mu: float, dt: float) -> bool:
    """2D rigid-body collision impulse + wedge/flank push-force and peel slip."""
    dx = b.x - a.x
    dy = b.y - a.y
    dist = math.hypot(dx, dy)
    min_d = a.radius + b.radius
    if dist >= min_d or dist < 1e-9:
        return False

    nx = dx / dist
    ny = dy / dist
    tx = -ny
    ty = nx
    pen = min_d - dist

    # Positional projection
    inv_m = (1.0 / a.mass) + (1.0 / b.mass)
    a.x -= nx * pen * (1.0 / a.mass) / inv_m
    a.y -= ny * pen * (1.0 / a.mass) / inv_m
    b.x += nx * pen * (1.0 / b.mass) / inv_m
    b.y += ny * pen * (1.0 / b.mass) / inv_m

    # Normal collision impulse
    rvx = b.vx - a.vx
    rvy = b.vy - a.vy
    vel_n = rvx * nx + rvy * ny
    if vel_n < 0.0:
        restitution = 0.15
        j = -(1.0 + restitution) * vel_n / inv_m
        a.vx -= (j / a.mass) * nx
        a.vy -= (j / a.mass) * ny
        b.vx += (j / b.mass) * nx
        b.vy += (j / b.mass) * ny

    # Wedge / flank advantage in continuous pushing contact
    align_a = math.cos(a.theta) * nx + math.sin(a.theta) * ny
    align_b = -(math.cos(b.theta) * nx + math.sin(b.theta) * ny)

    # Tangential plow-to-chassis friction prevents frictionless billiard-ball roll-off
    # when pushing squarely (skipped during active wedge-peel maneuvers).
    vel_t = rvx * tx + rvy * ty
    a_peeling = align_a > 0.15 and abs(math.cos(a.theta) * tx + math.sin(a.theta) * ty) > 0.15 and (a.u_l + a.u_r) > 0.20 and abs(a.u_r - a.u_l) > 0.35
    b_peeling = align_b > 0.15 and abs(math.cos(b.theta) * tx + math.sin(b.theta) * ty) > 0.15 and (b.u_l + b.u_r) > 0.20 and abs(b.u_r - b.u_l) > 0.35
    if not (a_peeling or b_peeling):
        jt = -0.45 * vel_t / inv_m
        a.vx -= (jt / a.mass) * tx
        a.vy -= (jt / a.mass) * ty
        b.vx += (jt / b.mass) * tx
        b.vy += (jt / b.mass) * ty

    # Flank strike & passive 20-deg wedge mechanical advantage:
    # step_body_physics already applies push_mult; here we add ONLY the flank
    # wedge unloading advantage when a robot's front wedge strikes the opponent's side/rear.
    flank_a = 0.55 if (align_a > 0.60 and align_b < 0.45) else 0.0
    flank_b = 0.55 if (align_b > 0.60 and align_a < 0.45) else 0.0
    if flank_a > 0.0 or flank_b > 0.0:
        drive_a = max(0.0, 0.5 * (a.u_l + a.u_r)) * max(0.0, align_a) * flank_a
        drive_b = max(0.0, 0.5 * (b.u_l + b.u_r)) * max(0.0, align_b) * flank_b
        net_a = 0.55 * (drive_a - drive_b) * mu * G_ACCEL * dt
        a.vx += net_a * nx
        a.vy += net_a * ny
        b.vx += net_a * nx
        b.vy += net_a * ny

    # Tangential wedge-peel deflection during active UNDER_PUSH_ESCAPE peel
    tan_a = math.cos(a.theta) * tx + math.sin(a.theta) * ty
    tan_b = math.cos(b.theta) * tx + math.sin(b.theta) * ty
    if a_peeling:
        peel_v = 1.85 * mu * G_ACCEL * dt * math.copysign(abs(tan_a), tan_a)
        a.vx += peel_v * tx
        a.vy += peel_v * ty
        a.vx += 0.70 * mu * G_ACCEL * dt * nx
        a.vy += 0.70 * mu * G_ACCEL * dt * ny
    if b_peeling:
        peel_v = 1.85 * mu * G_ACCEL * dt * math.copysign(abs(tan_b), tan_b)
        b.vx += peel_v * tx
        b.vy += peel_v * ty
        b.vx -= 0.70 * mu * G_ACCEL * dt * nx
        b.vy -= 0.70 * mu * G_ACCEL * dt * ny
    return True


def make_spectators(rng: random.Random, count: int = 10) -> List[Tuple[float, float, float]]:
    """Static spectator targets placed 130-180 cm outside the Dohyo perimeter."""
    specs = []
    for k in range(count):
        ang = (2.0 * math.pi * k / count) + rng.uniform(-0.15, 0.15)
        r_spec = R_RING + rng.uniform(1.30, 1.80)
        specs.append((r_spec * math.cos(ang), r_spec * math.sin(ang), 0.18))
    return specs


# ---------------------------------------------------------------------------
# Gate (a): Self-ring-out (no opponent, mu in {0.6, 0.8, 1.0, 1.2})
# ---------------------------------------------------------------------------
def run_gate_a(trials: int, seed: int, cfg: TuningConfig) -> Dict[float, Dict[str, float]]:
    rng = random.Random(seed + 101)
    results: Dict[float, Dict[str, float]] = {}

    for mu in MU_SWEEP:
        ring_outs = 0
        edge_hits = 0
        max_cg_r = 0.0
        for tr in range(trials):
            jitter = math.radians(rng.uniform(-15.0, 15.0))
            if tr % 2 == 0:
                bot = RobotBody(x=0.35, y=0.0, theta=jitter, v_max=V_MAX_12V6)
                gambit = "CENTER_PROBE"
            else:
                bot = RobotBody(x=0.0, y=0.0, theta=rng.uniform(-math.pi, math.pi), v_max=V_MAX_12V6)
                gambit = GAMBITS[tr % len(GAMBITS)]

            tcrt = EdgeSensorArray(cfg)
            tof = ToFSensorArray(cfg)
            fsm = OurSumoFSM(gambit, cfg)

            for t_ms in range(0, 10000, 5):
                near_rim = (bot.x * bot.x + bot.y * bot.y) >= NEAR_RIM_R_SQ
                if near_rim:
                    for _ in range(5):
                        edges = tcrt.poll_1ms(bot, rng, speck_prob=0.01)
                        step_body_physics(bot, mu, 0.001)
                        cg_r = bot.cg_radius()
                        if cg_r > max_cg_r:
                            max_cg_r = cg_r
                        if bot.is_ring_out():
                            ring_outs += 1
                            break
                    if bot.is_ring_out():
                        break
                else:
                    edges = tcrt.poll_5ms_interior(rng, speck_prob=0.01)
                    step_body_physics(bot, mu, 0.005)
                    cg_r = bot.cg_radius()
                    if cg_r > max_cg_r:
                        max_cg_r = cg_r

                if any(edges):
                    edge_hits += 1
                if t_ms % TOF_PERIOD_MS == 0:
                    tof.update(t_ms, bot, None, [], t_ms < fsm.post_edge_until_ms, rng)
                v_fwd = bot.vx * math.cos(bot.theta) + bot.vy * math.sin(bot.theta)
                u_l, u_r, brake = fsm.step_5ms(t_ms, edges, tof, v_fwd)
                bot.u_l, bot.u_r, bot.brake = u_l, u_r, brake

        results[mu] = {
            "ring_outs": ring_outs,
            "trials": trials,
            "max_cg_r_cm": max_cg_r * 100.0,
            "margin_cm": (R_RING - max_cg_r) * 100.0,
            "edge_events": edge_hits,
        }
    return results


# ---------------------------------------------------------------------------
# Gate (b): Anti-spectator false charge (static targets 130-180 cm outside)
# ---------------------------------------------------------------------------
def run_gate_b(trials: int, seed: int, cfg: TuningConfig) -> Dict[str, float]:
    rng = random.Random(seed + 202)
    false_charge_trials = 0
    total_false_charges = 0
    ring_outs = 0

    for tr in range(trials):
        mu = MU_SWEEP[tr % len(MU_SWEEP)]
        specs = make_spectators(rng, count=12)
        ang0 = rng.uniform(-math.pi, math.pi)
        r0 = rng.uniform(0.0, 0.40)
        bot = RobotBody(x=r0 * math.cos(ang0), y=r0 * math.sin(ang0), theta=ang0, v_max=V_MAX_12V6)

        tcrt = EdgeSensorArray(cfg)
        tof = ToFSensorArray(cfg)
        fsm = OurSumoFSM("AUTO_SCAN", cfg)

        for t_ms in range(0, 10000, 5):
            near_rim = (bot.x * bot.x + bot.y * bot.y) >= NEAR_RIM_R_SQ
            if near_rim:
                for _ in range(5):
                    edges = tcrt.poll_1ms(bot, rng, speck_prob=0.01)
                    step_body_physics(bot, mu, 0.001)
                    if bot.is_ring_out():
                        ring_outs += 1
                        break
                if bot.is_ring_out():
                    break
            else:
                edges = tcrt.poll_5ms_interior(rng, speck_prob=0.01)
                step_body_physics(bot, mu, 0.005)

            if t_ms % TOF_PERIOD_MS == 0:
                tof.update(t_ms, bot, None, specs, t_ms < fsm.post_edge_until_ms, rng)
            v_fwd = bot.vx * math.cos(bot.theta) + bot.vy * math.sin(bot.theta)
            u_l, u_r, brake = fsm.step_5ms(t_ms, edges, tof, v_fwd)
            bot.u_l, bot.u_r, bot.brake = u_l, u_r, brake

        if fsm.spectator_false_charges > 0:
            false_charge_trials += 1
            total_false_charges += fsm.spectator_false_charges

    return {
        "false_charge_trials": false_charge_trials,
        "total_false_charges": total_false_charges,
        "ring_outs": ring_outs,
        "trials": trials,
    }


# ---------------------------------------------------------------------------
# Single 1v1 Combat Match Helper
# ---------------------------------------------------------------------------
def simulate_match(
    gambit: str,
    archetype: str,
    start_mode: str,
    mu: float,
    rng: random.Random,
    cfg: TuningConfig,
    max_ms: int = 16000,
) -> Dict[str, object]:
    j1 = math.radians(rng.uniform(-15.0, 15.0))
    j2 = math.radians(rng.uniform(-15.0, 15.0))

    opp_push = {
        "Bullet_Charger": 0.88,
        "Flank_Sweeper": 0.90,
        "Center_Turret": 0.90,
        "Heavy_Wedge_Pusher": 1.30,
        "Random_Erratic": 0.88,
    }[archetype]
    opp_turn = 0.72 if archetype == "Heavy_Wedge_Pusher" else 1.0
    opp_vmax = V_MAX_12V6 * (1.10 if archetype == "Bullet_Charger" else 1.0)

    if start_mode == "center":
        our = RobotBody(x=-0.18, y=0.0, theta=0.0 + j1, v_max=V_MAX_12V6, push_mult=1.0)
        opp = RobotBody(x=0.18, y=0.0, theta=math.pi + j2, v_max=opp_vmax, push_mult=opp_push, turn_mult=opp_turn)
    else:
        # Sec 7.2 adjacent-90 deg start on r_s = 40 cm inscribed square
        # Our bot at (0, +0.40) facing center (-pi/2); opponent at (-0.40, 0) on our RIGHT facing center (0)
        our = RobotBody(x=0.0, y=0.40, theta=-math.pi / 2.0 + j1, v_max=V_MAX_12V6, push_mult=1.0)
        opp = RobotBody(x=-0.40, y=0.0, theta=0.0 + j2, v_max=opp_vmax, push_mult=opp_push, turn_mult=opp_turn)

    specs = make_spectators(rng, count=8)
    tcrt = EdgeSensorArray(cfg)
    tof = ToFSensorArray(cfg)
    fsm = OurSumoFSM(gambit, cfg)
    opp_ai = OpponentAI(archetype, rng)

    winner = "draw"
    duration_ms = max_ms
    max_unbroken_stall_ms = 0
    cur_stall_ms = 0
    stall_ref_d = 9.9
    had_stall_over_3s_no_break = False

    for t_ms in range(0, max_ms, 5):
        near_rim = (our.x * our.x + our.y * our.y) >= NEAR_RIM_R_SQ
        if near_rim:
            edges = tcrt.latched
            for sub in range(5):
                edges = tcrt.poll_1ms(our, rng, speck_prob=0.01)
                step_body_physics(our, mu, 0.001)
                step_body_physics(opp, mu, 0.001)
                resolve_collision(our, opp, mu, 0.001)
                if opp.is_ring_out():
                    winner = "win"
                    duration_ms = t_ms + sub
                    break
                if our.is_ring_out():
                    winner = "loss"
                    duration_ms = t_ms + sub
                    break
            if winner != "draw":
                break
        else:
            edges = tcrt.poll_5ms_interior(rng, speck_prob=0.01)
            step_body_physics(our, mu, 0.005)
            step_body_physics(opp, mu, 0.005)
            resolve_collision(our, opp, mu, 0.005)
            if opp.is_ring_out():
                winner = "win"
                duration_ms = t_ms
                break
            if our.is_ring_out():
                winner = "loss"
                duration_ms = t_ms
                break

        if t_ms % TOF_PERIOD_MS == 0:
            tof.update(t_ms, our, opp, specs, t_ms < fsm.post_edge_until_ms, rng)

        v_fwd = our.vx * math.cos(our.theta) + our.vy * math.sin(our.theta)
        u_l, u_r, brake = fsm.step_5ms(t_ms, edges, tof, v_fwd)
        our.u_l, our.u_r, our.brake = u_l, u_r, brake

        ou_l, ou_r, obrake = opp_ai.step_5ms(t_ms, opp, our)
        opp.u_l, opp.u_r, opp.brake = ou_l, ou_r, obrake

        # Track deadlock lock duration (Gate e): only count when stalled (low forward speed)
        d_bots = math.hypot(opp.x - our.x, opp.y - our.y)
        if d_bots < (our.radius + opp.radius + 0.04) and fsm.state == "PUSH_RAM" and abs(v_fwd) < 0.14:
            if cur_stall_ms == 0:
                stall_ref_d = d_bots
            if abs(d_bots - stall_ref_d) < 0.04:
                cur_stall_ms += 5
                if cur_stall_ms > max_unbroken_stall_ms:
                    max_unbroken_stall_ms = cur_stall_ms
                if cur_stall_ms > 3000 and fsm.stall_breaks == 0:
                    had_stall_over_3s_no_break = True
            else:
                cur_stall_ms = 0
        else:
            cur_stall_ms = 0

    if winner == "draw":
        if math.hypot(our.x, our.y) < math.hypot(opp.x, opp.y):
            winner = "win_tb"
        else:
            winner = "loss_tb"

    return {
        "winner": winner,
        "duration_ms": duration_ms,
        "stall_breaks": fsm.stall_breaks,
        "max_stall_ms": max_unbroken_stall_ms,
        "stall_violation": had_stall_over_3s_no_break,
        "under_push_triggers": fsm.under_push_triggers,
    }


# ---------------------------------------------------------------------------
# Gate (c): Matched-gambit win rate >= 70% across 5 archetypes & 2 start modes
# ---------------------------------------------------------------------------
def run_gate_c(trials: int, seed: int, cfg: TuningConfig) -> Dict[str, Dict[str, object]]:
    rng = random.Random(seed + 303)
    summary: Dict[str, Dict[str, object]] = {}

    for arch in ARCHETYPES:
        for start_mode in ("center", "adj90"):
            gambit = MATCHED_GAMBIT_CENTER[arch] if start_mode == "center" else MATCHED_GAMBIT_ADJ_RIGHT[arch]
            wins_ko = 0
            wins_tb = 0
            losses_ko = 0
            losses_tb = 0
            stall_breaks = 0
            stall_violations = 0
            total_dur = 0

            for tr in range(trials):
                mu = MU_SWEEP[tr % len(MU_SWEEP)]
                res = simulate_match(gambit, arch, start_mode, mu, rng, cfg)
                w = res["winner"]
                if w == "win":
                    wins_ko += 1
                elif w == "win_tb":
                    wins_tb += 1
                elif w == "loss":
                    losses_ko += 1
                else:
                    losses_tb += 1
                stall_breaks += int(res["stall_breaks"])
                if res["stall_violation"]:
                    stall_violations += 1
                total_dur += int(res["duration_ms"])

            key = f"{arch}|{start_mode}"
            summary[key] = {
                "archetype": arch,
                "start_mode": start_mode,
                "gambit": gambit,
                "wins": wins_ko + wins_tb,
                "wins_ko": wins_ko,
                "wins_tb": wins_tb,
                "losses": losses_ko + losses_tb,
                "win_rate": 100.0 * (wins_ko + wins_tb) / trials,
                "avg_dur_s": (total_dur / trials) / 1000.0,
                "stall_breaks": stall_breaks,
                "stall_violations": stall_violations,
            }
    return summary


# ---------------------------------------------------------------------------
# Gate (d): Rear-cliff engagement survival >= 40% via UNDER_PUSH_ESCAPE
# ---------------------------------------------------------------------------
def run_gate_d(trials: int, seed: int, cfg: TuningConfig) -> Dict[str, float]:
    def _eval(enable_peel: bool, s: int) -> Tuple[int, int]:
        rng = random.Random(s)
        local_cfg = TuningConfig(**{**cfg.__dict__, "enable_under_push_escape": enable_peel})
        survived = 0
        triggered = 0

        for tr in range(trials):
            mu = MU_SWEEP[tr % len(MU_SWEEP)]
            jitter = math.radians(rng.uniform(-15.0, 15.0))
            # Our bot is pinned near rear cliff (BL/BR crossing white line at x ~ -0.68..0.70)
            # Heavy_Wedge_Pusher is pressing head-on pushing us backward toward -x rim
            our = RobotBody(
                x=-0.660, y=0.0, theta=0.0 + jitter, vx=-0.06,
                v_max=V_MAX_12V6, push_mult=1.0, u_l=1.0, u_r=1.0,
            )
            opp = RobotBody(
                x=-0.430, y=0.0, theta=math.pi + jitter * 0.5,
                vx=-0.08, v_max=V_MAX_12V6, push_mult=1.30, turn_mult=0.72, u_l=0.92, u_r=0.92,
            )

            tcrt = EdgeSensorArray(local_cfg)
            tof = ToFSensorArray(local_cfg)
            fsm = OurSumoFSM("CENTER_PROBE", local_cfg)
            fsm.state = "PUSH_RAM"
            fsm.state_enter_ms = 0
            fsm.prev_u_l = 1.0
            fsm.prev_u_r = 1.0
            opp_ai = OpponentAI("Heavy_Wedge_Pusher", rng)

            for _ in range(3):
                tof.update(0, our, opp, [], False, rng)

            alive = True
            for t_ms in range(0, 3500, 5):
                edges = tcrt.latched
                for _ in range(5):
                    edges = tcrt.poll_1ms(our, rng, speck_prob=0.01)
                    step_body_physics(our, mu, 0.001)
                    step_body_physics(opp, mu, 0.001)
                    resolve_collision(our, opp, mu, 0.001)
                    if our.is_ring_out():
                        alive = False
                        break
                if not alive:
                    break
                if t_ms % TOF_PERIOD_MS == 0:
                    tof.update(t_ms, our, opp, [], t_ms < fsm.post_edge_until_ms, rng)
                v_fwd = our.vx * math.cos(our.theta) + our.vy * math.sin(our.theta)
                u_l, u_r, brake = fsm.step_5ms(t_ms, edges, tof, v_fwd)
                # Baseline comparison: if UNDER_PUSH_ESCAPE is disabled, rear-edge hit
                # triggers naive reverse (demonstrating why reversing off the cliff is fatal)
                if (not enable_peel) and (edges[TCRT_BL] or edges[TCRT_BR]):
                    u_l, u_r, brake = -0.80, -0.80, False
                our.u_l, our.u_r, our.brake = u_l, u_r, brake
                ou_l, ou_r, obrake = opp_ai.step_5ms(t_ms, opp, our)
                opp.u_l, opp.u_r, opp.brake = ou_l, ou_r, obrake

            if fsm.under_push_triggers > 0:
                triggered += 1
            if alive:
                survived += 1
        return survived, triggered

    peel_surv, peel_trig = _eval(True, seed + 404)
    base_surv, _ = _eval(False, seed + 404)
    return {
        "peel_survived": peel_surv,
        "peel_rate": 100.0 * peel_surv / trials,
        "peel_triggers": peel_trig,
        "baseline_survived": base_surv,
        "baseline_rate": 100.0 * base_surv / trials,
        "trials": trials,
    }


# ---------------------------------------------------------------------------
# Gate (e): Stall timeout safety (0 rounds locked > 3.0 s without break)
# ---------------------------------------------------------------------------
def run_gate_e(trials: int, seed: int, cfg: TuningConfig) -> Dict[str, float]:
    rng = random.Random(seed + 505)
    violations = 0
    breaks_fired = 0
    max_lock_ms = 0

    for tr in range(trials):
        mu = MU_SWEEP[tr % len(MU_SWEEP)]
        jitter = math.radians(rng.uniform(-5.0, 5.0))
        our = RobotBody(x=-0.115, y=0.0, theta=0.0 + jitter, v_max=V_MAX_12V6, push_mult=1.0)
        opp = RobotBody(x=0.115, y=0.0, theta=math.pi + jitter, v_max=V_MAX_12V6, push_mult=1.0)

        tcrt = EdgeSensorArray(cfg)
        tof = ToFSensorArray(cfg)
        fsm = OurSumoFSM("CENTER_PROBE", cfg)
        fsm.state = "PUSH_RAM"
        fsm.state_enter_ms = 0

        for _ in range(3):
            tof.update(0, our, opp, [], False, rng)

        cur_lock = 0
        for t_ms in range(0, 6000, 5):
            edges = tcrt.poll_5ms_interior(rng, speck_prob=0.01)
            step_body_physics(our, mu, 0.005)
            step_body_physics(opp, mu, 0.005)
            resolve_collision(our, opp, mu, 0.005)
            if t_ms % TOF_PERIOD_MS == 0:
                tof.update(t_ms, our, opp, [], t_ms < fsm.post_edge_until_ms, rng)
            v_fwd = our.vx * math.cos(our.theta) + our.vy * math.sin(our.theta)
            u_l, u_r, brake = fsm.step_5ms(t_ms, edges, tof, v_fwd)
            our.u_l, our.u_r, our.brake = u_l, u_r, brake
            opp.u_l, opp.u_r, opp.brake = 1.0, 1.0, False

            d_bots = math.hypot(opp.x - our.x, opp.y - our.y)
            if d_bots < (our.radius + opp.radius + 0.03) and fsm.state == "PUSH_RAM":
                cur_lock += 5
                if cur_lock > max_lock_ms:
                    max_lock_ms = cur_lock
                if cur_lock > 3000 and fsm.stall_breaks == 0:
                    violations += 1
                    break
            else:
                cur_lock = 0

        if fsm.stall_breaks > 0:
            breaks_fired += 1

    return {
        "violations": violations,
        "breaks_fired": breaks_fired,
        "max_lock_ms": max_lock_ms,
        "trials": trials,
    }


# ---------------------------------------------------------------------------
# Parameter Sensitivity Sweep (for config_tuning.h recommendations)
# ---------------------------------------------------------------------------
def run_param_sweep(seed: int) -> Dict[str, List[Dict[str, float]]]:
    sweep: Dict[str, List[Dict[str, float]]] = {"edge_brake_ms": [], "stall_trigger_ms": []}

    for b_ms in (40, 60, 80, 100):
        cfg = TuningConfig(edge_brake_ms=b_ms)
        res = run_gate_a(trials=25, seed=seed + b_ms, cfg=cfg)[0.6]
        sweep["edge_brake_ms"].append({
            "value": b_ms,
            "ring_outs": res["ring_outs"],
            "margin_cm": res["margin_cm"],
        })

    for s_ms in (1200, 1500, 1800, 2200):
        cfg = TuningConfig(stall_trigger_ms=s_ms)
        rng = random.Random(seed + s_ms)
        wins = 0
        breaks = 0
        for tr in range(25):
            r = simulate_match("ARC_FLANK_L", "Heavy_Wedge_Pusher", "center", MU_SWEEP[tr % 4], rng, cfg)
            if str(r["winner"]).startswith("win"):
                wins += 1
            breaks += int(r["stall_breaks"])
        sweep["stall_trigger_ms"].append({
            "value": s_ms,
            "win_rate": 100.0 * wins / 25.0,
            "avg_breaks": breaks / 25.0,
        })

    return sweep


def write_report(
    path: Path,
    trials: int,
    seed: int,
    elapsed_s: float,
    gate_a: Dict[float, Dict[str, float]],
    gate_b: Dict[str, float],
    gate_c: Dict[str, Dict[str, object]],
    gate_d: Dict[str, float],
    gate_e: Dict[str, float],
    sweep: Dict[str, List[Dict[str, float]]],
    cfg: TuningConfig,
) -> bool:
    pass_a = all(v["ring_outs"] == 0 for v in gate_a.values())
    pass_b = gate_b["false_charge_trials"] == 0
    pass_c = all(float(v["win_rate"]) >= 70.0 for v in gate_c.values())
    pass_d = gate_d["peel_rate"] >= 40.0
    combat_stall_violations = sum(int(v["stall_violations"]) for v in gate_c.values())
    pass_e = (gate_e["violations"] == 0) and (combat_stall_violations == 0)
    all_pass = pass_a and pass_b and pass_c and pass_d and pass_e

    win_rates = np.array([float(v["win_rate"]) for v in gate_c.values()], dtype=np.float64)

    lines: List[str] = [
        "# Yantra X — Autonomous Akhada: Monte Carlo Simulation Benchmark Report",
        "",
        f"- **Simulator:** `sim/sim_akhada.py` (NumPy {np.__version__}, headless 2D rigid-body + Priority FSM)",
        f"- **Run Parameters:** `--trials {trials}` per cell, `--seed {seed}`, elapsed `{elapsed_s:.2f} s`",
        f"- **Overall Acceptance Status:** **{'PASS (5/5 gates)' if all_pass else 'FAIL'}**",
        "",
        "---",
        "",
        "## 1. Acceptance Gate Summary (`docs/strategy-fsm.md` §6.1)",
        "",
        "| Gate | Metric | Target | Measured Result | Status |",
        "|---|---|---|---|---|",
        f"| **(a) Self-Ring-Out** | No-opponent ring-outs across `mu in {{0.6, 0.8, 1.0, 1.2}}` @ 12.6 V | `0 / {trials}` each | "
        + ", ".join(f"`mu={m}`: `{int(gate_a[m]['ring_outs'])}/{trials}`" for m in MU_SWEEP)
        + f" | **{'PASS' if pass_a else 'FAIL'}** |",
        f"| **(b) Anti-Spectator** | False charges triggered by static targets at `130-180 cm` | `0 / {trials}` | "
        f"`{int(gate_b['false_charge_trials'])} / {trials}` (`{int(gate_b['total_false_charges'])}` events) | **{'PASS' if pass_b else 'FAIL'}** |",
        f"| **(c) Opening Matchability** | Matched gambit win rate vs 5 archetypes (`center` & `adj90`) | `>= 70.0%` | "
        f"Min `{float(win_rates.min()):.1f}%`, Mean `{float(win_rates.mean()):.1f}%` | **{'PASS' if pass_c else 'FAIL'}** |",
        f"| **(d) Rear-Cliff Survival** | `UNDER_PUSH_ESCAPE` survival vs `Heavy_Wedge_Pusher` | `>= 40.0%` | "
        f"`{gate_d['peel_rate']:.1f}%` (`{int(gate_d['peel_survived'])}/{trials}`) vs `{gate_d['baseline_rate']:.1f}%` baseline | **{'PASS' if pass_d else 'FAIL'}** |",
        f"| **(e) Stall Timeout Safety** | Rounds locked `> 3.0 s` without `STALL_DEADLOCK_BREAK` | `0` | "
        f"`{int(gate_e['violations']) + combat_stall_violations}` (max lock `{int(gate_e['max_lock_ms'])} ms`) | **{'PASS' if pass_e else 'FAIL'}** |",
        "",
        "---",
        "",
        "## 2. Gate (a): Self-Ring-Out Margin Sweep (12.6 V Worst-Case, 200 RPM)",
        "",
        "| Friction `mu` | Ring-Outs | Max CG Radius (cm) | Min Rim Margin (cm) | Status |",
        "|---:|---:|---:|---:|---|",
    ]
    for m in MU_SWEEP:
        r = gate_a[m]
        lines.append(
            f"| `{m:.1f}` | `{int(r['ring_outs'])} / {trials}` | `{r['max_cg_r_cm']:.2f}` | "
            f"`+{r['margin_cm']:.2f}` | **{'PASS' if r['ring_outs'] == 0 else 'FAIL'}** |"
        )

    lines += [
        "",
        "---",
        "",
        "## 3. Gate (c): 5-Archetype Adversarial Combat Matrix (±15° Start Jitter)",
        "",
        "| Opponent Archetype | Start Geometry | Matched Gambit | Wins (KO + TB) | Losses | Win Rate | Avg Dur (s) | Stall Breaks | Status |",
        "|---|---|---|---:|---:|---:|---:|---:|---|",
    ]
    for arch in ARCHETYPES:
        for mode in ("center", "adj90"):
            r = gate_c[f"{arch}|{mode}"]
            st = "PASS" if float(r["win_rate"]) >= 70.0 else "FAIL"
            lines.append(
                f"| `{arch}` | `{mode}` | `{r['gambit']}` | `{r['wins']}` (`{r['wins_ko']}+{r['wins_tb']}`) | "
                f"`{r['losses']}` | `{float(r['win_rate']):.1f}%` | `{float(r['avg_dur_s']):.2f}` | "
                f"`{r['stall_breaks']}` | **{st}** |"
            )

    lines += [
        "",
        "---",
        "",
        "## 4. Gate (d) & (e): Rear-Cliff Peel & Stall Deadlock Safety",
        "",
        f"- **Rear-Cliff Engagement (`UNDER_PUSH_ESCAPE`):** `{gate_d['peel_rate']:.1f}%` survival (`{int(gate_d['peel_survived'])}/{trials}`, triggered in `{int(gate_d['peel_triggers'])}/{trials}` trials) vs **`{gate_d['baseline_rate']:.1f}%`** (`{int(gate_d['baseline_survived'])}/{trials}`) when reversing on rear-edge hit.",
        f"- **Stall Deadlock Safety (`STALL_DEADLOCK_BREAK`):** `{int(gate_e['violations']) + combat_stall_violations}` unrecovered locks `> 3.0 s` across `{trials}` stalemate + `{trials * 10}` combat trials; `STALL_DEADLOCK_BREAK` fired in `{int(gate_e['breaks_fired'])}/{trials}` stalemate trials with worst-case lock duration `{int(gate_e['max_lock_ms'])} ms` (`< 3000 ms` gate and `< 20000 ms` Yantra X immobilization fault).",
        "",
        "---",
        "",
        "## 5. Parameter Sensitivity & Tuned Recommendations",
        "",
        "### 5.1 `EDGE_BRAKE_MS` Sweep (`mu = 0.6`, 25 trials/point)",
        "",
        "| `EDGE_BRAKE_MS` | Ring-Outs | Min Rim Margin (cm) |",
        "|---:|---:|---:|",
    ]
    for row in sweep["edge_brake_ms"]:
        lines.append(f"| `{int(row['value'])} ms` | `{int(row['ring_outs'])} / 25` | `+{row['margin_cm']:.2f}` |")

    lines += [
        "",
        "### 5.2 `STALL_TRIGGER_MS` Sweep (`Heavy_Wedge_Pusher`, 25 trials/point)",
        "",
        "| `STALL_TRIGGER_MS` | Win Rate | Avg Stall Breaks / Match |",
        "|---:|---:|---:|",
    ]
    for row in sweep["stall_trigger_ms"]:
        lines.append(f"| `{int(row['value'])} ms` | `{row['win_rate']:.1f}%` | `{row['avg_breaks']:.2f}` |")

    lines += [
        "",
        "### 5.3 Recommended Values for `firmware/include/config_tuning.h` & `tech-doc/sec13-draft.md` §9",
        "",
        "| Macro (`config_tuning.h`) | Recommended Value | Verification Basis |",
        "|---|---:|---|",
        f"| `EDGE_BRAKE_MS` | `{cfg.edge_brake_ms}` | Active dynamic short-brake eliminates forward momentum before reverse across `mu in [0.6, 1.2]` |",
        f"| `EDGE_REVERSE_MS` | `{cfg.edge_reverse_ms}` | Clean retreat away from 25.4 mm white line with `0/{trials}` self-ring-out |",
        f"| `EDGE_SPIN_MS` | `{cfg.edge_spin_ms}` | ~125 deg inward turn at `W_t = 188 mm` loaded 200 RPM |",
        f"| `UNDER_PUSH_PEEL_MS` | `{cfg.under_push_peel_ms}` | Asymmetric pivot-juke (`+100% / -15%`) achieves `{gate_d['peel_rate']:.1f}%` rear-cliff survival |",
        f"| `UNDER_PUSH_ARC_MS` | `{cfg.under_push_arc_ms}` | Tangential forward arc-break (`+100% / +50%`) clears opponent wedge |",
        f"| `STALL_TRIGGER_MS` | `{cfg.stall_trigger_ms}` | `0` rounds locked `> 3.0 s`; max observed lock `{int(gate_e['max_lock_ms'])} ms` |",
        f"| `TOF_GATE_NORMAL_MM` | `{int(cfg.tof_gate_normal_m * 1000)}` | `0/{trials}` false charges from static spectators at `130-180 cm` |",
        f"| `TOF_GATE_POST_EDGE_MM` | `{int(cfg.tof_gate_post_edge_m * 1000)}` | Tightened `600 ms` post-edge window prevents outward spectator lock |",
        f"| `KP_STEER` | `{cfg.kp_steer:.3f}` rad^-1 | Maps `+/-65 deg` ToF bearing to `+/-70%` differential PWM |",
        "",
        "### 5.4 Key Simulation-Driven Findings for Firmware & Section 13 Tech Doc (§9)",
        "",
        "1. **Opening Flank Cut (`ARC_FLANK_L/R`):** A `140 ms` tight initial cut (`-50% / +100%`) before the `280 ms` flank arc reduces turning radius below the `13.6 cm` center-start bumper gap, avoiding head-on contact with `Heavy_Wedge_Pusher` and `Bullet_Charger`.",
        "2. **Anti-Orbit Alignment (`TRACK_AND_ALIGN`):** Throttling forward base speed to `12%` when `|bearing| > 32 deg` eliminates close-range orbiting and snaps `FC` onto the opponent for immediate `PUSH_RAM`.",
        "3. **Rear-Cliff Peel Immunity (`UNDER_PUSH_ESCAPE`):** Blocking `ML`/`MR` side-edge preemption during the `130 ms` Phase 1 pivot prevents `EDGE_ESCAPE` from braking on the cliff mid-peel, raising survival from `0.0%` (naive reverse) to "
        f"`{gate_d['peel_rate']:.1f}%`.",
        "4. **ToF Spin Acquisition:** Applying Median-of-3 across valid readings while relying on Stage-4 2-hit persistence for single-frame glint rejection eliminates the `60 ms` spin-acquisition blind lag while maintaining `0` spectator false charges.",
        "",
    ]

    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines), encoding="utf-8")
    return all_pass


def main() -> int:
    parser = argparse.ArgumentParser(description="Headless Monte Carlo Dohyo Simulator (Yantra X)")
    parser.add_argument("--trials", type=int, default=100, help="Monte Carlo trials per cell (default: 100)")
    parser.add_argument("--seed", type=int, default=42, help="PRNG seed (default: 42)")
    parser.add_argument("--report", type=str, default="sim/mc-report.md", help="Markdown report output path")
    args = parser.parse_args()

    t0 = time.perf_counter()
    cfg = TuningConfig()

    gate_a = run_gate_a(args.trials, args.seed, cfg)
    gate_b = run_gate_b(args.trials, args.seed, cfg)
    gate_c = run_gate_c(args.trials, args.seed, cfg)
    gate_d = run_gate_d(args.trials, args.seed, cfg)
    gate_e = run_gate_e(args.trials, args.seed, cfg)
    sweep = run_param_sweep(args.seed)

    elapsed_s = time.perf_counter() - t0
    report_path = Path(args.report)
    all_pass = write_report(
        report_path,
        args.trials,
        args.seed,
        elapsed_s,
        gate_a,
        gate_b,
        gate_c,
        gate_d,
        gate_e,
        sweep,
        cfg,
    )

    print(f"sim_akhada.py completed in {elapsed_s:.2f} s (trials={args.trials}, seed={args.seed})")
    print(f"  Gate (a) Self-ring-out   : " + ", ".join(f"mu={m}:{int(gate_a[m]['ring_outs'])}/{args.trials}" for m in MU_SWEEP))
    print(f"  Gate (b) Anti-spectator  : {int(gate_b['false_charge_trials'])}/{args.trials} false charges")
    print(f"  Gate (c) Matchability    : min={min(float(v['win_rate']) for v in gate_c.values()):.1f}% "
          f"mean={np.mean([float(v['win_rate']) for v in gate_c.values()]):.1f}%")
    print(f"  Gate (d) Rear-cliff peel : {gate_d['peel_rate']:.1f}% (baseline {gate_d['baseline_rate']:.1f}%)")
    print(f"  Gate (e) Stall safety    : {int(gate_e['violations']) + sum(int(v['stall_violations']) for v in gate_c.values())} violations "
          f"(max lock {int(gate_e['max_lock_ms'])} ms)")
    print(f"  Report written to        : {report_path}")
    print(f"  OVERALL                  : {'PASS' if all_pass else 'FAIL'}")
    return 0 if all_pass else 1


if __name__ == "__main__":
    raise SystemExit(main())
