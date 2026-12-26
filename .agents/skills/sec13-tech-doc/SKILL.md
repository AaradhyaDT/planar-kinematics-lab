---
name: sec13-tech-doc
description: Checklist and structure for the mandatory Yantra X Autonomous Akhada Section 13 Technical Documentation PDF (3-5 pages, 11 required sections).
---

# Yantra X Sec 13 Technical Documentation Skill

## Submission Requirements (Rulebook Sec 13)
- **Format:** PDF
- **Length:** **3–5 pages** (strictly within limit!)
- **Method:** Email to organizers before announced deadline
- **Filename:** `[TeamName_CompetitionName.pdf]`

## All 11 Required Sections & Repo Sources
| # | Required Topic | Source in Repo |
|---|---|---|
| 1 | Team name, team members, institution | `README.md` (add final team name & KEC roles) |
| 2 | Robot overview & design concept | Executive summary from `docs/chassis-mech.md` & `strategy-fsm.md` |
| 3 | Mechanical design, structure, drawings, photographs | `docs/chassis-mech.md` §1–§4 + `cad/` renders & real build photos |
| 4 | Fabrication process & materials used | `docs/chassis-mech.md` §3, §7 (GI gauge, bending, PETG prints) |
| 5 | Electronics, sensors, actuators, power systems | `docs/elec-bom-audit.md` §1–§2 + schematic + wiring photo |
| 6 | Software architecture & control algorithms | `docs/strategy-fsm.md` §4–§5 (dual-core FreeRTOS, Priority FSM) |
| 7 | Communication systems & autonomy mechanisms | `docs/strategy-fsm.md` §2.3 (`CONFIG_BT_ENABLED=n` + **`nm` ELF screenshot!**) |
| 8 | Working principle & competition strategy | `docs/strategy-fsm.md` §3 (DIP openings, tie-breaker, stall break) |
| 9 | Testing, troubleshooting, performance results | `sim/akhada-sim.html` sweeps, bench mass/voltage/edge-test logs |
| 10 | Safety measures incorporated | Kill switch (`20–30 A`), inline fuse, blunt plow, LiPo containment, alarm |
| 11 | Innovation & potential real-world applications | Disaster debris clearance theme + **Drishti** modular HAL reuse |

## Quality Rules
- Include **real measured values** (actual scale mass, actual motor RPM/current, actual black-vs-white ADC readings) — never leave `[EST]` estimates unflagged!
- Keep figures crisp (high-DPI vector/PNG diagrams, readable labels when printed A4).
- Proofread against final competition robot after last modification (must match inspection state!).
