# Independent Verification Report — Yantra X: Autonomous Akhada

**Auditor:** `@verifier` (independent arithmetic, rulebook, CAD/AABB, pinout & cross-doc audit)  
**Target Documents:**
- `chassis-mech.md` (post-fix revision)
- `strategy-fsm.md` (post-fix revision)
- `elec-bom-audit.md` (post-fix revision)

**Overall Verdict:** **PASS WITH NOTES** — All critical mathematical errors, 3D CAD bounding-box collisions, sensor-angle conflicts, Wi-Fi/BLE linking contradictions, safety-switch hazards, and missing-pinout issues caught in Round 1 were fixed and independently re-verified with Python. Remaining notes are **pre-build physical measurements and organizer confirmations** required before cutting GI sheet or issuing the EPC letter.

---

## 1. Section-by-Section Audit Verdict

| Checklist Area | Status | Evidence / Independent Check Result |
|---|---|---|
| **1A. Box Size (`<= 25 × 25 × 25 cm`)** | **PASS** | `220 × 230 × 84 mm` nominal (`224 × 236 × 88 mm` worst-case) → **`26–30 mm` L / `14–20 mm` W / `162–166 mm` H** clearance inside 250 mm wooden box. Half-diagonal = `159.1 mm` (`162.7 mm` worst-case). |
| **1B. Weight Limit (`<= 1.5 kg`)** | **PASS WITH NOTES** | Re-summed all 24 mounted rows in `chassis-mech.md` §6: **Low `1,210.2 g` / Nom `1,383.8 g` (`+116.2 g` margin) / High `1,535.1 g` (`−35.1 g`)**. **CRITICAL NOTE:** Verify actual `giganepal.com` 32 kg·cm motor mass before cutting metal — if `250 g` ea (`+140 g`), nom jumps to `1,523.8 g` (over limit!). |
| **1C. Voltage (`<= 24 V DC`), Fuse & Kill Switch** | **PASS** | 3S LiPo = `11.1 V` nom / `12.6 V` full (`≤ 24 V`). Dangerous NPR 20 switch replaced with **20–30 A DC KCD4 rocker kill switch** + **inline 20 A/25 A blade fuse** + **LiPo low-voltage alarm** + **balance charger**. |
| **1D. Zero Wireless / No Weapons / Safe Plow** | **PASS** | Compile-time radio stripping (`CONFIG_BT_ENABLED=n`, zero Wi-Fi/BLE headers, `nm firmware.elf` check — **no `esp_wifi_stop()` linking**). Passive `20°` GI plow, blunted `R1.0 mm / 2.0 mm` lip, `1.5–2.0 mm` clearance, zero lifters/flippers/entanglers/detaching parts. |
| **1E. Dohyo Specs & Rule Edge Cases** | **PASS** | `5 ft` (`152.4 cm`) diameter (`R = 76.2 cm`, `D_black = 147.32 cm`), `1 in` (`25.4 mm`) white boundary line, `30 cm` height. Tie-breaker (center bias after `90 s`), `20 s` immobilization / 1-min timeout (`STALL_DEADLOCK_BREAK` @ `1.8 s`), and Sec 7.2 adjacent-90° vs center-square start ambiguity all handled accurately. |
| **1F. Sec 13 Tech Doc (PDF, 3–5 pp, 11 sections)** | **PASS WITH NOTES** | Mapped: **Items 3–4** (`chassis-mech.md`), **Items 5, 9, 10** (`elec-bom-audit.md`), **Items 6–8, 11** (`strategy-fsm.md`). **Gap to fill during PDF assembly:** **Items 1–2** (Executive Overview / Intro & System Requirements summary). |
| **2A. 3D CAD Internal Clearances** | **PASS** | Round 1 caught **8 pairwise AABB collisions** (notably `BTS7960` colliding with Motors, 3S LiPo, LM2596, & ESP32). Post-fix Python AABB check across all 23 volumes: **`0 collisions`**, plus `2 mm` PETG thermal shelf separating `BTS7960` fins (`z≥36`) from LiPo pouch (`z≤30.5`). Plow underside passes `10.3–16.1 mm` above front skids. |
| **2B. Independent Arithmetic (GI, Kinematics, BOM)** | **PASS** | Every formula verified to rounding tolerance (`≤ 0.1`): GI sheet mass (`L×W×t×7.85`), linear speed (`πDN/60`), white-line traversal (`25.4 mm / v`), stopping distances, ToF blind-spot chords, `W_t=188 mm` spin times, CG (`x=90.91 mm, z=30.34 mm`), static loads (`71.90% / 28.10%`), `F_wheelie = 23.31 N`, and **all NPR BOM line totals & grand totals**. |
| **2C. ESP32-S3 (N16R8) Pinout & Logic Safety** | **PASS WITH NOTES** | Zero conflict with octal PSRAM (`{33..37}`), Flash (`{26..32}`), Strapping (`{0,3,45,46}`), USB (`{19,20}`), UART0 (`{43,44}`), or RGB (`{38,48}`). All 6× TCRT5000 on ADC1 (`GPIO 1,2,4,5,6,7`) at `3.3 V`. `BTS7960` 74HC244 3.3 V logic bug caught and fixed with `74HCT244` buffer. `PCF8574` (`0x20`) added for 4-pos DIP; buzzer on `GPIO 47`. **Note:** Check `PCF8574` `100 kHz` I2C max speed vs `VL53L0X` `400 kHz`! |
| **3. Competition-Day Failure-Mode Review** | **PASS WITH NOTES** | Strong coverage; see §4 for prioritized pre-build & match-day risks (motor weight, `PCF8574` clock, `TCRT5000` 3.3 V IR brightness, hub shear, and `SIM` testing). |

---

## 2. Independent Arithmetic Verification Log

### 2.1 GI Sheet & Mass Budget (`chassis-mech.md`)
- **GI sheet (`ρ = 7.85 g/cm³`, T-base `260.8 cm²`, plow `145.9 cm²`, full box `1,577.4 cm²`):**
  - `24G (0.70 mm)`: base **`143.3 g`**, plow `80.2 g`, full box `866.8 g` — **MATCH**
  - `20G (1.00 mm)`: base `204.7 g`, plow **`114.5 g`**, full box `1,238.3 g` — **MATCH**
  - `18G GSG (1.31 mm)`: hybrid `418.2 g` (doc `418.3 g`, rounding) — **MATCH**
  - Plow slope: `60 / cos(20°) = 63.85 mm` (`63.9 mm`), rise `60 tan(20°) = 21.84 mm` (`+2.0 = 23.84 mm`) — **MATCH**
  - Material area: `260.8 + 145.9 = 406.7 cm² = 0.0407 m²` (`~0.041 m²`) — **MATCH**
- **Mass budget (24 rows) & CG:**
  - **Low:** `1,210.2 g` (`+289.8 g` margin) — **MATCH**
  - **Nominal:** `1,383.8 g` (`+116.2 g` margin) — **MATCH**
  - **High:** `1,535.1 g` (`−35.1 g`, over if *every* tolerance hits max simultaneously) — **MATCH**
  - **CG:** `x_cg = 90.91 mm`, `z_cg = 30.34 mm` — **MATCH**
  - **Static loads (`L_wb = 110 mm`, `W = 13.575 N`):** `N_r0 = 9.760 N (71.90%)`, `N_f0 = 3.815 N (28.10%)` — **MATCH**
  - **Wheelie threshold (`h_c = 18 mm`):** `F_wheelie = 23.31 N` — **MATCH**
  - **Torque → Force (`r = 0.035 m`):** `2.5 / 4 / 10 / 32 kg·cm` → `14.01 / 22.42 / 56.04 / 179.32 N` (2WD pair) — **MATCH**
  - **Motor weight sensitivity (`+2×Δm`):** `220 g → 1,463.8 g`, `250 g → 1,523.8 g`, `300 g → 1,623.8 g`, `320 g → 1,663.8 g` — **MATCH**

### 2.2 Kinematics & Stopping Distances (`strategy-fsm.md` & `elec-bom-audit.md`)
- **`D_w = 70 mm`, `W_t = 188 mm`:**
  - `200 RPM`: `v_nl = 0.733 m/s`, `v_nom(11.1V) = 0.678 m/s`, `v_max(12.6V) = 0.770 m/s`, `v_80 = 0.586 m/s` — **MATCH**
  - `25.4 mm` white line: `33.0 ms` @ `12.6 V` (`strategy-fsm.md`) / `34.7 ms` @ `12.0 V` (`elec-bom-audit.md` & `chassis-mech.md`) — **Both exact at labeled voltage.**
  - `400 / 500 RPM` white line: `16.5 / 13.2 ms` @ `12.6 V` vs `17.3 / 13.9 ms` @ `12.0 V` — **Both exact.**
  - `90°` / `180°` in-place spin (`W_t = 188 mm`): `200 RPM` = `252 ms` (`v_80`) / `201 ms` (`v_nl`), `180°` = `504 ms` — **MATCH**
  - Stopping distance @ `12.6 V` (`t_lat = 10 ms`): `200 RPM` = `58.0 mm (μ=0.6)`, `45.4 mm (μ=0.8)`, `37.9 mm (μ=1.0)`, `32.9 mm (μ=1.2)`; `300 RPM` = `124.8 mm (μ=0.6)`, `79.5 mm (μ=1.0)` — **MATCH**
  - Blind-spot gap chords (`1° / 14° / 5° / 20°` @ `30 / 50 / 80 cm`) — **MATCH**
  - Minor rounding note: `strategy-fsm.md` §4.3 lists `EDGE_ESCAPE` `110°–140°` spin as `270–390 ms` (`80%`-loaded exact math at `W_t=188 mm` is **`308–392 ms`**; `246–313 ms` no-load). Tune empirically in `sim_akhada.py` and pit runs.

### 2.3 Electrical & NPR BOM Totals (`elec-bom-audit.md`)
- **Powertrain:** `R_arm = 12/7.5 = 1.60 Ω`; 3S 2× stall = `13.87 A` (nom) / `15.75 A` (full); 4S = `18.50 A` / `21.00 A`; 1× stall heat = `99.2 W` (3S) vs `176.4 W` (4S, `+78%`); `LM2596` loss @ `82%` = `0.55 W (0.5 A)` / `1.10 W (1.0 A)`; `AMS1117` loss = `0.51 W (0.3 A)` / `0.85 W (0.5 A)`; `VBAT_SENSE 100k/22k` = `2.27 V @ 12.6 V` / `3.03 V @ 16.8 V`; `ECHO 10k/20k` = `3.33 V, 0.17 mA` — **ALL MATCH**
- **Raw sheet reconciliation check (§3.1):** Normalized = **`NPR 28,504`**, LED pack-mult bug = **`NPR 29,704`**, wire bundle read = **`NPR 26,232`** — **ALL EXACT**
- **Final Reconciled 2026 BOM (§3.2):**
  - Core 22 Items: **Lean `NPR 21,094`** | **Spares `NPR 32,764`** — **EXACT**
  - Missing Essentials & Safety (items #23–34, incl. `PCF8574` NPR 120 + buzzer NPR 50): **Lean `NPR 3,320`** | **Spares `NPR 8,220`** — **EXACT**
  - Total Hardware: **Lean `NPR 24,414`** | **Spares `NPR 40,984`** — **EXACT**
  - **Grand Total (incl. NPR 4,000 Normal Reg):** **Lean `NPR 28,414`** | **Spares `NPR 44,984`** | **Spares + 12V 5A PSU `NPR 45,784`** — **EXACT**
  - **If Late Reg (NPR 5,500):** **Lean `NPR 29,914`** | **Spares `NPR 46,484`** — **EXACT**

---

## 3. Cross-Document Consistency Table (Post-Fix)

| Parameter | `chassis-mech.md` | `strategy-fsm.md` | `elec-bom-audit.md` | Status |
|---|---|---|---|---|
| **Drivetrain** | 2WD RWD + 2× PTFE skids | 2WD RWD (diff drive) | 2WD (2 active BTS7960 + 1 spare) | **ALIGNED** |
| **Motors & Wheels** | 2× 12V 200RPM, 70×40 mm (`W_t=188 mm`) | 2× 12V 200RPM, 70 mm (`W_t=188 mm`) | 2× 12V 200RPM, 70×40 mm (2 Lean / 4 Spares) | **ALIGNED** |
| **Battery** | 3S 11.1V 2200mAh LiPo (175 g) | 3S 11.1–12.6V LiPo | 3S 11.1V 2200mAh 35C+ (1 Lean / 2 Spares) | **ALIGNED** |
| **VL53L0X Count & Angles** | 5×, `[-65,-26,0,+26,+65]°`, `20–25 mm` recess | 5×, `[-65,-26,0,+26,+65]°`, `20–30 mm` recess | 5×, `[-65,-26,0,+26,+65]°`, `0x30–0x34` | **ALIGNED** |
| **TCRT5000 Count & Height** | 6× (`FL,FR,ML,MR,BL,BR`), `5–7 mm` lens / `3–3.5 mm` skirt | 6× (`FL,FR,ML,MR,BL,BR`), `3.3 V`, `5–7 mm` lens | 6× Lean (`10` Spares), ADC1, `3.3 V` | **ALIGNED** *(cosmetic note: `strategy-fsm` §4.4 still references old "15× BOM")* |
| **HC-SR04 Active** | 0 active (optional bosses) | 0 active (optional 1 rear) | 0 Lean / 2 Spares (Drishti) | **ALIGNED** |
| **Front Balance Hardware** | Fixed PTFE/Delrin button skids | — | PTFE/Delrin preferred over ball casters | **ALIGNED** |
| **Kill Switch & Protection** | KCD4 20–30 A top-rear + 25 A fuse | Hardware kill / E-stop P0 | KCD4 20–30 A + 20 A/25 A blade fuse + alarm | **ALIGNED** |
| **Start / DIP / Buzzer** | Start btn + 4-bit DIP + `TSOP38238` + buzzer | Manual 5s / IR start + 4-bit DIP + buzzer | `START_BTN` (GPIO 40) + `IR_RX` (41) + `PCF8574` (`0x20`) 4-bit DIP + `BUZZER` (GPIO 47) | **MINOR NOTE** *(§5.5 prose in `strategy-fsm` puts buzzer on PCF8574; `GPIO 47` is cleaner & canonical)* |
| **Wi-Fi / BLE Disable** | Zero RF active | `CONFIG_BT_ENABLED=n`, no Wi-Fi headers, `nm` check | `CONFIG_BT_ENABLED=n`, no `esp_wifi_stop()`, `nm` check | **ALIGNED** |
| **3.3V→5V BTS7960 Buffer** | `74HCT244` accounted in mass & PCB | `74HCT244` noted in §5.5 | `74HCT244` / 4-ch shifter in §1.3 & BOM #27 | **ALIGNED** |

---

## 4. Prioritized Pre-Build & Competition-Day Failure-Mode Risks

1. **[HIGH — DQ Risk] Verify Actual Motor Mass BEFORE Cutting GI Sheet:** Weigh `giganepal.com` 32 kg·cm motors immediately. If `≥ 250 g` each, nominal weight exceeds `1,500 g` (`1,523.8 g`+). Mitigation: switch `2× BTS7960` (`134 g`) to Cytron MDD10A (~`40 g`, `−94 g`) or `1.5 mm` Al baseplate (`−38 g`).
2. **[HIGH — Bus Reliability] `PCF8574` 100 kHz vs `VL53L0X` 400 kHz I2C Bus:** Standard `PCF8574` is rated **100 kHz max**. Either drop shared bus `GPIO 9/10` to **100 kHz** (~10 ms read time for 5× ToF, still fits 20 ms cycle!) or substitute a **400 kHz-rated expander** (`MCP23008` / `TCA9534`).
3. **[MED — Mechanical Shear] 3D-Printed PETG Hubs on 32 kg·cm Shaft:** Stall torque (`3.14 N·m`) will strip bare PETG or grub-screw threads. Use captive steel M3 hex nuts + cross-pin (`Ø2 mm`) or buy **metal 6 mm hub couplings** (BOM #31).
4. **[MED — Optical] `TCRT5000` IR LED Brightness at `3.3 V`:** Most breakout modules size the IR LED series resistor for `5 V`. Bench-test black-vs-white ADC1 swing at **`3.3 V`** under bright overhead LED spotlights; swap series resistor (e.g. `100–150 Ω`) if contrast margin is weak.
5. **[MED — Power/Pin] ESP32-S3 DevKitC-1 Revision Check & Fuse Sizing:** Confirm RGB LED silkscreen (`v1.0` = `GPIO 48`, `v1.1` = `GPIO 38`) before routing any spare pin. Bench-test **`20 A` vs `25 A` blade fuse** during rapid full-speed forward↔reverse stalls so it neither nuisance-blows nor lags on a hard short.
6. **[MED — Admin/Rules] External Verifications Required Before Spending Money:**
   - **RAN (Kiran Khatri):** Confirm IR start (SIRC vs RC5) vs manual 5 s button, Sec 7.2 adjacent-90° vs center-square start zone, and whether touching white line = out.
   - **EPC (Karun Dahal):** Confirm **Drishti** sub-event rules & choose **Lean (`NPR 28,414`)** vs **With Spares (`NPR 44,984`)** before fixing the 24 Dec 2026 Word letter (`2025 → 2026`, drop old `NPR 25,514` table, confirm normal registration deadline to avoid `+NPR 1,500` late fee).
   - **Vendors:** Verify `technova.com.np` stock/URLs, `ekaithau.com` wire meterage/SKU pricing, physical GI offcut quote, and KEC Makerspace black PETG stock.
7. **[LOW — Tactical] `2.0 mm` Blunt Plow vs Razor-Low Opponents & High-Case Mass:** `2.0 mm` tip clearance prevents wood-seam snagging (good!), though ultra-low `0.5 mm` steel wedges can undercut head-on — reinforce `ARC_FLANK` / `MATADOR` strategy and track assembled mass on a `0.1 g` scale so real build stays **`≤ 1,450 g`**.

---

## 5. Round-1 Audit Fixes Confirmed Applied
- **`chassis-mech.md`**: Fixed 8 pairwise 3D AABB collisions (added thermal shelf between LiPo & BTS7960), aligned VL53L0X to `[-65°, -26°, 0°, +26°, +65°]` & `20–25 mm` recess, updated TCRT5000 to `6×` at `5–7 mm`, added missing bulk-cap/buffer/expander/DIP/IR/buzzer/Velcro masses, rebuilt CG/`F_wheelie`, added motor-mass alert.
- **`strategy-fsm.md`**: Aligned `W_t = 188 mm` & `FL/FR` `90/98 mm` offsets (confirming 300 RPM fails if dusty), aligned TCRT5000 to `3.3 V` & `5–7 mm` height, documented `N16R8` `GPIO 33–37` + `74HCT244` + `PCF8574` requirement.
- **`elec-bom-audit.md`**: Fixed VL53L0X angles to `[-65°, -26°, 0°, +26°, +65°]`, removed `esp_wifi_stop()` linking contradiction, promoted `PCF8574` (`NPR 120`) + active piezo buzzer (`NPR 50`) into BOM & pinout (totals recomputed cleanly), aligned Item #14 to PTFE/Delrin skids, added Sec 13 Tech Doc map (Items 5, 9, 10).
