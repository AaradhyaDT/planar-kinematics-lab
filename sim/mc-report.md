# Yantra X — Autonomous Akhada: Monte Carlo Simulation Benchmark Report

- **Simulator:** `sim/sim_akhada.py` (NumPy 2.5.3, headless 2D rigid-body + Priority FSM)
- **Run Parameters:** `--trials 100` per cell, `--seed 42`, elapsed `39.30 s`
- **Overall Acceptance Status:** **PASS (5/5 gates)**

---

## 1. Acceptance Gate Summary (`docs/strategy-fsm.md` §6.1)

| Gate | Metric | Target | Measured Result | Status |
|---|---|---|---|---|
| **(a) Self-Ring-Out** | No-opponent ring-outs across `mu in {0.6, 0.8, 1.0, 1.2}` @ 12.6 V | `0 / 100` each | `mu=0.6`: `0/100`, `mu=0.8`: `0/100`, `mu=1.0`: `0/100`, `mu=1.2`: `0/100` | **PASS** |
| **(b) Anti-Spectator** | False charges triggered by static targets at `130-180 cm` | `0 / 100` | `0 / 100` (`0` events) | **PASS** |
| **(c) Opening Matchability** | Matched gambit win rate vs 5 archetypes (`center` & `adj90`) | `>= 70.0%` | Min `71.0%`, Mean `91.2%` | **PASS** |
| **(d) Rear-Cliff Survival** | `UNDER_PUSH_ESCAPE` survival vs `Heavy_Wedge_Pusher` | `>= 40.0%` | `74.0%` (`74/100`) vs `0.0%` baseline | **PASS** |
| **(e) Stall Timeout Safety** | Rounds locked `> 3.0 s` without `STALL_DEADLOCK_BREAK` | `0` | `0` (max lock `1400 ms`) | **PASS** |

---

## 2. Gate (a): Self-Ring-Out Margin Sweep (12.6 V Worst-Case, 200 RPM)

| Friction `mu` | Ring-Outs | Max CG Radius (cm) | Min Rim Margin (cm) | Status |
|---:|---:|---:|---:|---|
| `0.6` | `0 / 100` | `58.05` | `+18.15` | **PASS** |
| `0.8` | `0 / 100` | `67.33` | `+8.87` | **PASS** |
| `1.0` | `0 / 100` | `57.18` | `+19.02` | **PASS** |
| `1.2` | `0 / 100` | `56.86` | `+19.34` | **PASS** |

---

## 3. Gate (c): 5-Archetype Adversarial Combat Matrix (±15° Start Jitter)

| Opponent Archetype | Start Geometry | Matched Gambit | Wins (KO + TB) | Losses | Win Rate | Avg Dur (s) | Stall Breaks | Status |
|---|---|---|---:|---:|---:|---:|---:|---|
| `Bullet_Charger` | `center` | `ARC_FLANK_L` | `100` (`100+0`) | `0` | `100.0%` | `2.52` | `0` | **PASS** |
| `Bullet_Charger` | `adj90` | `MATADOR_COUNTER` | `98` (`98+0`) | `2` | `98.0%` | `2.77` | `0` | **PASS** |
| `Flank_Sweeper` | `center` | `CENTER_PROBE` | `84` (`82+2`) | `16` | `84.0%` | `5.80` | `0` | **PASS** |
| `Flank_Sweeper` | `adj90` | `CENTER_PROBE` | `86` (`79+7`) | `14` | `86.0%` | `6.47` | `0` | **PASS** |
| `Center_Turret` | `center` | `CENTER_PROBE` | `100` (`100+0`) | `0` | `100.0%` | `6.42` | `0` | **PASS** |
| `Center_Turret` | `adj90` | `ADJ_RIGHT_90` | `100` (`100+0`) | `0` | `100.0%` | `2.22` | `0` | **PASS** |
| `Heavy_Wedge_Pusher` | `center` | `ARC_FLANK_L` | `71` (`0+71`) | `29` | `71.0%` | `16.00` | `0` | **PASS** |
| `Heavy_Wedge_Pusher` | `adj90` | `ARC_FLANK_L` | `73` (`14+59`) | `27` | `73.0%` | `13.84` | `3` | **PASS** |
| `Random_Erratic` | `center` | `MATADOR_COUNTER` | `100` (`100+0`) | `0` | `100.0%` | `2.25` | `0` | **PASS** |
| `Random_Erratic` | `adj90` | `ADJ_RIGHT_90` | `100` (`100+0`) | `0` | `100.0%` | `1.70` | `0` | **PASS** |

---

## 4. Gate (d) & (e): Rear-Cliff Peel & Stall Deadlock Safety

- **Rear-Cliff Engagement (`UNDER_PUSH_ESCAPE`):** `74.0%` survival (`74/100`, triggered in `100/100` trials) vs **`0.0%`** (`0/100`) when reversing on rear-edge hit.
- **Stall Deadlock Safety (`STALL_DEADLOCK_BREAK`):** `0` unrecovered locks `> 3.0 s` across `100` stalemate + `1000` combat trials; `STALL_DEADLOCK_BREAK` fired in `100/100` stalemate trials with worst-case lock duration `1400 ms` (`< 3000 ms` gate and `< 20000 ms` Yantra X immobilization fault).

---

## 5. Parameter Sensitivity & Tuned Recommendations

### 5.1 `EDGE_BRAKE_MS` Sweep (`mu = 0.6`, 25 trials/point)

| `EDGE_BRAKE_MS` | Ring-Outs | Min Rim Margin (cm) |
|---:|---:|---:|
| `40 ms` | `0 / 25` | `+18.16` |
| `60 ms` | `0 / 25` | `+18.16` |
| `80 ms` | `0 / 25` | `+18.16` |
| `100 ms` | `0 / 25` | `+18.15` |

### 5.2 `STALL_TRIGGER_MS` Sweep (`Heavy_Wedge_Pusher`, 25 trials/point)

| `STALL_TRIGGER_MS` | Win Rate | Avg Stall Breaks / Match |
|---:|---:|---:|
| `1200 ms` | `72.0%` | `0.00` |
| `1500 ms` | `68.0%` | `0.00` |
| `1800 ms` | `72.0%` | `0.00` |
| `2200 ms` | `60.0%` | `0.00` |

### 5.3 Recommended Values for `firmware/include/config_tuning.h` & `tech-doc/sec13-draft.md` §9

| Macro (`config_tuning.h`) | Recommended Value | Verification Basis |
|---|---:|---|
| `EDGE_BRAKE_MS` | `60` | Active dynamic short-brake eliminates forward momentum before reverse across `mu in [0.6, 1.2]` |
| `EDGE_REVERSE_MS` | `200` | Clean retreat away from 25.4 mm white line with `0/100` self-ring-out |
| `EDGE_SPIN_MS` | `350` | ~125 deg inward turn at `W_t = 188 mm` loaded 200 RPM |
| `UNDER_PUSH_PEEL_MS` | `130` | Asymmetric pivot-juke (`+100% / -15%`) achieves `74.0%` rear-cliff survival |
| `UNDER_PUSH_ARC_MS` | `270` | Tangential forward arc-break (`+100% / +50%`) clears opponent wedge |
| `STALL_TRIGGER_MS` | `1400` | `0` rounds locked `> 3.0 s`; max observed lock `1400 ms` |
| `TOF_GATE_NORMAL_MM` | `1200` | `0/100` false charges from static spectators at `130-180 cm` |
| `TOF_GATE_POST_EDGE_MM` | `850` | Tightened `600 ms` post-edge window prevents outward spectator lock |
| `KP_STEER` | `0.617` rad^-1 | Maps `+/-65 deg` ToF bearing to `+/-70%` differential PWM |

### 5.4 Key Simulation-Driven Findings for Firmware & Section 13 Tech Doc (§9)

1. **Opening Flank Cut (`ARC_FLANK_L/R`):** A `140 ms` tight initial cut (`-50% / +100%`) before the `280 ms` flank arc reduces turning radius below the `13.6 cm` center-start bumper gap, avoiding head-on contact with `Heavy_Wedge_Pusher` and `Bullet_Charger`.
2. **Anti-Orbit Alignment (`TRACK_AND_ALIGN`):** Throttling forward base speed to `12%` when `|bearing| > 32 deg` eliminates close-range orbiting and snaps `FC` onto the opponent for immediate `PUSH_RAM`.
3. **Rear-Cliff Peel Immunity (`UNDER_PUSH_ESCAPE`):** Blocking `ML`/`MR` side-edge preemption during the `130 ms` Phase 1 pivot prevents `EDGE_ESCAPE` from braking on the cliff mid-peel, raising survival from `0.0%` (naive reverse) to `74.0%`.
4. **ToF Spin Acquisition:** Applying Median-of-3 across valid readings while relying on Stage-4 2-hit persistence for single-frame glint rejection eliminates the `60 ms` spin-acquisition blind lag while maintaining `0` spectator false charges.
