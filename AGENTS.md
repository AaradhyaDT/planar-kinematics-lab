# Agent Rules — Autonomous Sumo (Yantra X: Autonomous Akhada)

Shared engineering and Git rules for all contributors and AI coding assistants working in this repository.

## 1. Hard Competition Constraints (Never Violate)
- **Size:** `≤ 25 × 25 × 25 cm` inside a wooden box (all mounted parts included).
- **Mass:** `≤ 1.5 kg` strictly enforced (target assembled build `≤ 1,450 g` for scale margin).
- **Power:** `≤ 24 V DC`, safe mounting, short-circuit protection (fuse), **accessible emergency kill switch** rated for stall currents (`20–30 A`).
- **Control:** Fully autonomous. **Zero wireless/remote control** during rounds (strip Wi-Fi/BLE at compile time; never include `WiFi.h`/`esp_wifi.h`/`BLEDevice.h`).
- **Fair play:** No weapons, flippers, lifters lifting opponents off the floor, entanglers, sharp edges, or detaching parts.
- **Dohyo:** `152.4 cm` (`5 ft`) black-painted wood circle, `2.54 cm` (`1 in`) white line, `30 cm` tall.

## 2. Git & Collaboration Workflow
- **Issue-first:** Track non-trivial tasks in a GitHub Issue with `- [ ]` acceptance criteria.
- **Branching:** Branch off `main` as `<type>/<slug>-#<ID>` (`feat`, `fix`, `docs`, `cad`, `fw`, `sim`, `chore`). Do not commit multi-step changes directly to `main`.
- **No AI attribution:** Never add `Co-Authored-By`, "Generated with ...", or assistant attribution trailers to commits, PRs, issues, or comments.
- **No secrets or personal data:** Never commit API keys, tokens, personal emails/phone numbers, local machine paths, or private notes.
- **Verify before pushing:**
  - Simulator JS changes: check syntax (`node -e "..."`) and test in browser.
  - Firmware changes: confirm build succeeds and `nm firmware.elf | grep -E "esp_wifi|esp_bt|ble_"` returns empty.
  - Docs/BOM changes: double-check arithmetic against `docs/verifier-report.md` and note `[TO VERIFY]` vs measured specs.

## 3. Team Skills
Before working on a specialized area, read the matching skill under `.agents/skills/`:
- `autonomous-sumo-context` — Yantra X rules, verified design baseline, and open checks
- `esp32-sumo-firmware` — ESP32-S3-N16R8 PSRAM/GPIO safety, BTS7960 3.3 V buffering, VL53L0X `XSHUT`, radio stripping
- `freecad` — Parametric CAD modeling, manifold/STEP/STL checks
- `print-forge-dfm` — FDM tolerances, wall counts, captive nuts, fit coupons
- `sec13-tech-doc` — Mandatory 3–5 page technical PDF checklist
- `github-workflow` — Clean branching, issue anchoring, and PR review workflow
- `feature-dev` / `pr-review-toolkit` — Scoping features and reviewing PRs
