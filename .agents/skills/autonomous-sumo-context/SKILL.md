---
name: autonomous-sumo-context
description: Project context, Yantra X Autonomous Akhada rulebook limits, agreed robot design baseline, and open pre-build checks. Read first before modifying CAD, firmware, BOM, or simulator code.
---

# Autonomous Sumo — Project Context

## Rulebook Summary (Yantra X — Autonomous Akhada, updated 24-11-2026)
- **Format:** 1v1 fully autonomous sumo, best of 3 rounds, max 2 min/round.
- **Size:** `≤ 25 × 25 × 25 cm` wooden box test (all mounted parts included).
- **Mass:** `≤ 1.5 kg` strictly enforced (any post-inspection mod exceeding = immediate DQ).
- **Power:** Any safe battery, `≤ 24 V DC`, securely mounted, short-circuit protected, bring own charger.
- **Kill Switch:** Accessible emergency power switch required (Sec 5.5.3 / 12.2).
- **Autonomy:** No remote control or wireless link during rounds; no human intervention once moving.
- **Fair play:** No ready-made robots, weapons, flippers, lifters, entanglers, sharp edges, or detaching parts.
- **Dohyo:** `152.4 cm` (`5 ft`) black-painted wood circle, `2.54 cm` (`1 in`) white line, `30 cm` elevated.
- **Start ambiguity (Sec 7.2 vs Diagram):** Text says 4 zones at `90°` intervals / adjacent sides; diagram shows yellow square at center. Confirm with organizers and keep openings selectable.
- **Tie-breaker:** Closer to center at `2:00` wins. Immobilized `20 s` → one `1-min` timeout per match.
- **Tech Doc (Sec 13):** PDF, `3–5 pages`, email, `[TeamName_CompetitionName.pdf]`, 11 required sections.

## Locked Baseline Specs
- **Envelope:** `220 × 230 × 84 mm` (worst-case `224 × 236 × 88 mm`).
- **Mass:** `1,383.8 g` nominal (`+116.2 g` margin; target actual build `≤ 1,450 g`).
- **Chassis:** `24G (0.7 mm)` GI T-baseplate + `20G (1.0 mm)` blunt `20°` passive plow (`2.0 mm` lip clearance) + PETG superstructure w/ `2 mm` vented thermal shelf separating BTS7960 fins from LiPo.
- **Drivetrain:** `2WD` RWD + `2×` front PTFE/Delrin button skids, `2× 12V 200RPM` geared motors, `70 × 40 mm` wheels (`W_t = 188 mm`), `3S 11.1V 2200mAh` LiPo.
- **Sensors:** `5× VL53L0X` at `[-65°, -26°, 0°, +26°, +65°]` recessed `20–25 mm` (`0x30–0x34`), `6× TCRT5000` (`FL, FR, ML, MR, BL, BR`) on ADC1 at `3.3 V` (`5–7 mm` lens / `3.0–3.5 mm` black skirt), `0` active `HC-SR04`.
- **Safety & Controls:** `20–30 A` KCD4 rocker kill switch, `20/25 A` inline blade fuse, LiPo alarm, `74HCT244` logic buffer for BTS7960, `PCF8574` (`0x20`) expander for 4-pos DIP, active buzzer (`GPIO 47`).

## Source-of-Truth Docs
Read before making changes:
- `docs/chassis-mech.md` — geometry, CAD coords, mass budget, traction physics
- `docs/strategy-fsm.md` — kinematics, DIP opening gambits, priority FSM (`P0–P8`)
- `docs/elec-bom-audit.md` — powertrain, canonical GPIO table, NPR BOM, 2026 EPC letter fixes
- `docs/verifier-report.md` — verified arithmetic & open pre-build checks

## High-Priority Open Checks
1. Weigh actual `giganepal.com` 32 kg·cm motors (if `≥ 250 g` each, nominal crosses `1.5 kg`!).
2. Resolve `PCF8574` (`100 kHz`) vs `VL53L0X` (`400 kHz`) I2C clock (run at `100 kHz` or swap expander).
3. Reinforce 3D-printed `6 mm` wheel hubs (captive M3 hex nuts + cross-pin or metal hubs).
4. Bench-test `TCRT5000` ADC swing at `3.3 V` under bright venue spotlights.
5. Confirm start trigger (IR vs manual 5 s), start zone, white-line rule, and Drishti sub-event rules.
