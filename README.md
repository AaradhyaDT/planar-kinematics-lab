<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/assets/brand/akhada-mark-dark-animated.svg">
    <img src="docs/assets/brand/akhada-mark-light-animated.svg" alt="Autonomous Akhada emblem" width="140">
  </picture>
</p>

# Autonomous Sumo — Yantra X: Autonomous Akhada

Team workspace for our **1.5 kg, 25×25×25 cm fully autonomous 1v1 sumo robot** (Electronics Project Club × Robotics Club, KEC) competing in **Yantra X — Autonomous Akhada** (RAN rulebook, updated `24-11-2026`), with hardware/firmware structured for reuse in **Drishti**.

## Quick Start — 2D Dohyo Simulator
Double-click [`sim/akhada-sim.html`](sim/akhada-sim.html) in any browser or phone — zero installs, works offline.
- Tests all 7 DIP opening gambits (`000`–`110`), 6 opponent archetypes, 3 start geometries (`90°` adjacent L/R + center face-to-face), `200` vs `300 RPM`, friction `μ = 0.55–1.25`, `5× VL53L0X` cones, `6× TCRT5000` corner sensors, spectator gating (`120 cm` / `85 cm`), and a built-in **50-round Monte Carlo** sweep.
- Shortcuts: `Space` play/pause, `R` reset, drag bots when paused.

## Verified Design Baseline
| Parameter | Spec | Margin / Rationale |
|---|---|---|
| Footprint & Height | `220 × 230 × 84 mm` (worst-case `224 × 236 × 88 mm`) | Fits `250 × 250 × 250 mm` box (`14–30 mm` clearance) |
| Mass | **`1,383.8 g` nominal** (`1,210.2–1,535.1 g`) | **`+116.2 g`** under `1.5 kg` cap *(verify motor mass first!)* |
| Structure | Hybrid `24G` (`0.7 mm`) GI base + `20G` (`1.0 mm`) `20°` blunt plow + PETG deck | `2.0 mm` lip clearance, zero lifting/sharp edges |
| Drivetrain | `2WD` RWD + `2×` front PTFE/Delrin skids, `2× 12V 200RPM`, `70×40 mm` wheels (`W_t=188 mm`) | CG `71.9%` rear / `28.1%` front; Shore A20 silicone tire target |
| Battery & Safety | `3S 11.1V 2200mAh` LiPo (`≤ 24 V DC`), `20–30 A` KCD4 kill switch, `20/25 A` blade fuse | Handles `15.75 A` combined stall @ `12.6 V` |
| MCU & Sensors | `ESP32-S3 (N16R8)`, `5× VL53L0X` (`[-65,-26,0,+26,+65]°`), `6× TCRT5000` (`3.3 V`, ADC1), `PCF8574` | `74HCT244` buffer for `BTS7960`; compile-time Wi-Fi/BLE strip |
| Reconciled Budget | **Lean `NPR 28,414`** / **Spares `NPR 44,984`** (incl. `NPR 4,000` reg) | Replaces stale 2025 EPC draft table (`NPR 25,514`) |

## Repository Map
- [`docs/chassis-mech.md`](docs/chassis-mech.md) — CAD coordinates, 2WD vs 4WD, GI gauge math, plow, traction, mass budget
- [`docs/strategy-fsm.md`](docs/strategy-fsm.md) — Kinematics, opening gambit playbook, priority FSM (`P0–P8`), sensor fusion, Drishti HAL
- [`docs/elec-bom-audit.md`](docs/elec-bom-audit.md) — Powertrain, `ESP32-S3-N16R8` pinout, reconciled NPR BOM, 2026 EPC letter fixes
- [`docs/verifier-report.md`](docs/verifier-report.md) — Independent rulebook, 3D AABB, arithmetic, and cross-doc verification
- [`sim/`](sim/) — Zero-dependency 2D Dohyo simulator (`akhada-sim.html`)
- [`cad/`](cad/) — Parametric FreeCAD/STEP source, GI bending sheets, 3D-print STLs (note: keep large binaries light or offloaded)
- [`firmware/`](firmware/) — ESP32-S3 firmware (PlatformIO / ESP-IDF)
- [`tech-doc/`](tech-doc/) — Mandatory Yantra X Sec 13 PDF (`3–5 pages`, `[TeamName_CompetitionName.pdf]`)
- [`.agents/skills/`](.agents/skills/) — Shareable AI agent skills for the whole team (see [`CONTRIBUTING.md`](CONTRIBUTING.md))

## Top Checks Before Cutting Metal / Ordering Parts
1. **Weigh the actual `giganepal.com` 32 kg·cm motors** — if `≥ 250 g` each instead of `180 g`, nominal mass crosses `1,500 g` (`1,523.8 g+`).
2. **Check `PCF8574` (`100 kHz`) vs `VL53L0X` (`400 kHz`)** — run shared I2C at `100 kHz` or swap in `MCP23008`/`TCA9534`.
3. **Reinforce 3D-printed 6 mm hubs** (captive M3 hex nuts + cross-pin or metal hub couplings).
4. **Bench-test `TCRT5000` at `3.3 V`** under bright hall spotlights (adjust IR LED resistor if contrast is weak).
5. **Confirm with RAN / EPC**: IR start vs manual 5 s button, Sec 7.2 start zone geometry, white-line "out" definition, Drishti rules, and Lean vs Spares budget before submitting the 2026 EPC letter.
