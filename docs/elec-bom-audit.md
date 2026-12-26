# Yantra X — Autonomous Akhada: Electrical, Powertrain, Pinout & BOM Reconciliation Audit

**Scope:** Electrical architecture, powertrain sizing, ESP32-S3 (N16R8) pinout/interface audit, reconciled 2026 NPR BOM, and exact edits required for the 24 Dec 2026 EPC Fund Request letter.  
**Rulebook Baseline:** Yantra X Autonomous Akhada (updated 24-11-2026, RAN): max 24 V DC, safe securely mounted & short-circuit-protected battery, bring own charger, accessible emergency power switch (Sec 5.5.3 / 12.2), max 1.5 kg, max 25×25×25 cm, zero wireless/remote link during round, registration NPR 4,000 normal / NPR 5,500 late.  
**Evidence Tags:** `[DATASHEET/WEB]` = verified vendor/datasheet value; `[CALC]` = derived arithmetic; `[EST]` = local-market estimate requiring checkout/quote confirmation; `[VERIFY]` = physical measurement required before cutting metal or ordering.

---

## 1. Powertrain & Electrical Sizing

### 1.1 Battery Selection: 3S LiPo (BOM) vs 4S LiPo Option

| Parameter | 3S 11.1 V 2200 mAh LiPo *(BOM)* | 4S 14.8 V 2200 mAh LiPo *(Optional)* | Verdict |
|---|---|---|---|
| Voltage range (empty → nom → full) | 9.9 V → 11.1 V → 12.6 V `[CALC]` | 13.2 V → 14.8 V → 16.8 V `[CALC]` | Both legal (≤ 24 V DC) |
| Continuous discharge (25C / 35C / 80C) | 55 A / 77 A / 176 A `[CALC]` | 55 A / 77 A / 176 A `[CALC]` | 35C+ ample for 15.75 A peak |
| 2× motor combined stall (if 7.5 A @ 12 V) | **13.87 A** nom / **15.75 A** full `[CALC]` | **18.50 A** nom / **21.00 A** full `[CALC]` | 4S stresses brushes & windings |
| 1× motor stall dissipation ($V^2 / R$, $R=1.6\,\Omega$) | **99.2 W** @ 12.6 V `[CALC]` | **176.4 W** @ 16.8 V `[CALC]` | 4S risks rapid winding burn |
| Approx. no-load wheel speed (200 RPM @ 12 V, 70 mm wheel) | 165–210 RPM → **0.61–0.77 m/s** `[CALC]` | ~247 RPM → **0.90 m/s** `[CALC]` | 3S is voltage-matched to 12 V motor |
| Local availability & cost (Giga Nepal) | NPR 3,157–3,200 `[DATASHEET/WEB]` | Scarcer / higher cost + mass (~+45–55 g) `[EST]` | **3S wins** |
| Usable runtime (80% DoD = 1.76 Ah) | 42.2 min @ 2.5 A avg / 26.4 min @ 4.0 A / 13.2 min @ 8.0 A `[CALC]` | Similar Ah, higher current | 6–21× two-min rounds per pack |

**Recommendation:** **Stick with 3S 11.1 V 2200 mAh LiPo (35C+, XT60)** for Akhada. Running a 12 V brushed motor at 16.8 V full charge (4S) raises stall power by **78%** (176.4 W vs 99.2 W) and shortens brush/commutator life during ramming deadlocks. Keep a **second identical 3S pack** in the "With Spares" tier for back-to-back best-of-3 rounds and testing.

### 1.2 Motor Stall Current & RPM Comparison (70 mm Wheel)

`[DATASHEET/WEB]` **Vendor SKU Match Caught (`giganepal.com`):** *"High Torque DC Geared Motor 200RPM"* (12 V DC, **32 kg·cm**, 6 mm off-center shaft, metal gearbox):
- No-load current: **800 mA** (`0.8 A`) per motor.
- Stall current: **up to 7.5 A max** per motor ($R_{\text{arm}} \approx 12 / 7.5 = 1.60\,\Omega$ `[CALC]`).
- **Stall torque check:** $32\,\text{kg}\cdot\text{cm} = 3.14\,\text{N}\cdot\text{m}$. On a 70 mm wheel ($r = 0.035\,\text{m}$), theoretical peak tangential force is **89.7 N (9.14 kgf) per wheel** / **179.3 N pair** `[CALC]` — heavily **traction-limited** on painted wood (a 1.5 kg robot with $\mu = 0.8$ slips around $11.8\,\text{N}$!). High torque mostly guarantees rapid acceleration up to traction slip and resists stalling during pushes.
- **Weight Discrepancy Flag `[VERIFY]`:** BOM lists `180 g` per motor, which matches a smaller **JGB37-520** (typically ~160–180 g, 1.2 A stall, 1.2–2.5 kg·cm). A real 32 kg·cm 550/555-class metal gearmotor often weighs **220–320 g**! **Weigh on a digital scale immediately** before finalizing the 1.5 kg chassis budget with `@chassis-mech`.

| Motor Speed (12 V, 70 mm wheel) | Linear Speed $v = \pi D N / 60$ | 25.4 mm White-Line Traversal | Typical Stall (37 mm class) | Sumo Trade-Off |
|---|---|---|---|---|
| **200 RPM** *(BOM)* | **0.733 m/s** (73.3 cm/s) `[CALC]` | **34.7 ms** `[CALC]` | 1.2 A (JGB37-520) / **7.5 A** (Giga Nepal 32 kg·cm) | Safe edge margins, strong push, slow cross-Dohyo chase (1.52 m in 2.07 s) |
| 300 RPM *(alt)* | **1.100 m/s** (110.0 cm/s) `[CALC]` | **23.1 ms** `[CALC]` | ~3–7.5 A `[EST]` | Good agile sweet spot for 2WD sumo |
| 400 RPM *(alt)* | **1.466 m/s** (146.6 cm/s) `[CALC]` | **17.3 ms** `[CALC]` | ~4–8 A `[EST]` | Fast flanker; tight white-line braking margin |
| 500 RPM *(alt)* | **1.833 m/s** (183.3 cm/s) `[CALC]` | **13.9 ms** `[CALC]` | ~5–10 A `[EST]` | Needs fast braking + high-speed ADC/edge loop |

> **Verdict:** **200 RPM** works cleanly with 34.7 ms white-line dwell time (giving VL53L0X + TCRT5000 loops comfortable margin), **provided** the robot actually uses the 32 kg·cm motor and not a weak 1.2 A unit. If testing shows opponents dodge out easily, upgrading to **300–350 RPM** of the same 6 mm-shaft family keeps the exact same drivers, fuse, and wiring.

### 1.3 BTS7960 (IBT-2) Current, Thermal & **CRITICAL 3.3 V Logic Bug**

- **Count check:** Each IBT-2 module contains **two** half-bridge BTS7960B ICs forming **one** full H-bridge (1 brushed DC motor). BOM Qty `3` = **2 active (2WD) + 1 spare**. *(If 4WD were chosen, 3 drivers would be insufficient.)*
- **Current/thermal headroom:** Rated **43 A peak** (continuous practical without forced air ~15–20 A; heatsink attached). At **7.5 A–7.88 A stall per motor** (3S full charge), each driver has **> 5× peak headroom** and minimal heating during 2-min rounds.
- **PWM frequency:** Keep LEDC PWM at **15–20 kHz** (quiet, low inductor ripple; verify BTS7960 switching losses stay cool on bench).
- **CRITICAL BUG — 74HC244 Input Threshold ($V_{IH}$) vs ESP32-S3 (3.3 V) `[DATASHEET/WEB]`:**
  - Most cheap IBT-2 boards buffer `RPWM`, `LPWM`, `R_EN`, `L_EN` through a **74HC244** powered from VCC = **5 V**.
  - Standard 74HC CMOS requires $V_{IH(\text{min})} \approx 0.7 \times V_{CC} = \mathbf{3.5\,\text{V}}$ at 5 V (3.15 V at 4.5 V).
  - ESP32-S3 outputs $V_{OH} \approx 3.0\text{–}3.2\,\text{V}$ under load — **and worse**, many IBT-2 clones wire **1 kΩ pull-down resistors** (`102` SMD) on each input, drawing ~3 mA per GPIO and dragging the voltage further below threshold! Symptom: motors stutter, run at half power, or refuse to spin on battery sag.
  - **Required Fix (pick #1 — cleanest & zero SMD rework):**
    1. **Add a `74HCT244` or 2× 4-ch MOSFET/TXS level-shifter modules** (`V_IH(min) = 2.0 V` at 5 V) between ESP32-S3 (`3.3 V`) and IBT-2 (`5 V`) — *budgeted in Section 3!*
    2. *Alternative bench mod:* Replace the `1 kΩ` SMD pull-downs (`102`) with `10 kΩ` **and** lift the 74HC244 `VCC` pin to 3.3 V (then $V_{IH(\text{min})} \approx 2.3\,\text{V}$ — verify BTS7960 IC accepts the lowered drive cleanly on your specific board batch).

### 1.4 Power Distribution, LM2596 Logic Rail, Brownout Protection & Star Ground

**Topology (recommended):**
```text
3S LiPo (XT60) ─► Inline Fuse (20A/25A) ─► 20–30A DC E-Stop Kill Switch
   ├─► Star Node (+VBAT_PWR) ─► 14 AWG ─► BTS7960 L & R (w/ 1000µF/25V low-ESR cap EACH at B+/B-)
   │                          └─► Schottky (1N5822/SS34) ─► 470µF/25V ─► LM2596 #1 (tuned to 5.0V!)
   │                                                                       ├─► 5V rail (IBT-2 VCC + level shifter HV + optional HC-SR04)
   │                                                                       └─► ESP32-S3 5V/VIN pin ─► onboard 3.3V LDO
   │                                                                            ├─► ESP32-S3 core + radio OFF
   │                                                                            ├─► 5× VL53L0X (check onboard 2.8V LDO VIN)
   │                                                                            ├─► 4–6× TCRT5000 (powered at 3.3V!)
   │                                                                            └─► TSOP38238 IR start rx
   └─► Battery Balance Port ─► LiPo Low-Voltage Buzzer Alarm (set to 3.4V/cell!)
```

- **Why Schottky + Bulk Cap before LM2596:** During hard forward→reverse ramming, 15.75 A inrush pulls battery rail down momentarily. A `1N5822` (or `SS34`) diode prevents reverse discharge from the `470 µF / 25 V` input bulk cap back into the motors, holding up the ESP32-S3 through 10–30 ms dips (**anti-brownout reboot**).
- **LM2596 Thermal Check `[CALC]`:** Assuming 82% efficiency (`12.6 V → 5.0 V`):
  - At `0.5 A` 5 V load (typical: ESP32-S3 ~150 mA w/ Wi-Fi off + 5× VL53L0X ~100 mA + 6× TCRT5000 ~120 mA + buffers/LEDs ~50 mA = **~420 mA**): $P_{\text{out}} = 2.50\,\text{W}$, $P_{\text{loss}} = \mathbf{0.55\,\text{W}}$ (warm, no heatsink needed).
  - At `1.0 A` load: $P_{\text{loss}} = 1.10\,\text{W}$ (still manageable). Keep LM2596 **pre-trimmed to 5.00 V with a multimeter and dab hot-glue/nail polish on the trim pot** BEFORE connecting ESP32-S3! (Factory pots arrive at ~10–12 V!)
- **Onboard 3.3 V LDO check (`AMS1117-3.3` on DevKitC-1) `[CALC]`:** At 0.30 A total 3.3 V draw, $(5.0 - 3.3) \times 0.30 = \mathbf{0.51\,\text{W}}$ (safe). At 0.50 A it hits `0.85 W` (hot). With Wi-Fi/BLE disabled and only 5× ToF + 6× TCRT5000 (use `1 kΩ+` LED limits if bare), draw stays ~0.25–0.35 A. Use **LM2596 #2** either as a spare or dedicated to **3.3 V sensors** (set to 3.3 V) if brownouts appear under load.
- **Star Ground:** Tie `LiPo-`, both `BTS7960 B-`, `LM2596 IN-`, and the single `Logic GND` return to **one central low-impedance bus/terminal**. Never daisy-chain sensor ground through a motor driver ground trace (eliminates I2C lockups and ADC noise!).
- **Wire Gauges:**
  - Main battery → Fuse → Kill switch → Star split: **14 AWG silicone** (rated ~32–40 A free air — plenty for 15.75 A peak, far easier to route inside 25×25 cm than stiff 12 AWG).
  - BTS7960 → Motors: **16 AWG silicone** (~22 A free air — plenty for 7.88 A per motor).
  - Logic/I2C/Edge/Signals: **24 AWG silicone** (twisted SDA/SCL away from motor wires!).

### 1.5 Fuse & Emergency Kill Switch (Replacing the Dangerous NPR 20 Switch)

- **CRITICAL SAFETY BUG:** BOM item #16 lists `Power Switch | Qty: 2 | Rate: 20`. An NPR 20 micro slide/rocker switch is typically rated **0.5–2 A**. Under a **15.75 A combined dual-motor stall**, contacts will arc, overheat, or weld shut — risking fire and **failing Yantra X Sec 5.5.3 / 12.2** emergency power-switch inspection.
- **Required Replacement:**
  1. **Emergency Power Switch:** **20 A–30 A DC-rated heavy-duty rocker/toggle/battery cutoff switch** (metal toggle or red illuminated automotive rocker, mounted flush/recessed at top rear for gloved judge access, clearly labeled `POWER / E-STOP`). Interrupts the **positive (`+`) main battery lead** before everything else.
  2. **Short-Circuit Protection (Fuse):** **Inline automotive blade fuse holder (12/14 AWG)** right after the XT60 positive terminal, fitted with a **20 A fast-blow (ATO/mini blade) fuse** for 3S 200 RPM (`15.75 A` peak stall holds during brief surges; instant blow on hard short!). Keep `25 A` spare fuse for bench peak tests if 20 A nuisance-blows during dual stalled reversals.
  3. **Rulebook Bonus:** Keep the old NPR 20 switches strictly for low-current signal use (e.g., mode select) if kept at all — **never** on battery power.

---

## 2. ESP32-S3 (N16R8) Pinout & Interface Audit

### 2.1 Critical Hardware Constraints (`N16R8` = 16 MB Flash, 8 MB **Octal PSRAM**)

| Constraint | Forbidden / Caution GPIOs | Reason `[DATASHEET/WEB]` |
|---|---|---|
| **Octal PSRAM (R8)** | **GPIO 33, 34, 35, 36, 37** | Hardwired to internal Octal PSRAM (DQ4–DQ7 + DQS). **DO NOT CONNECT** even if broken out on DevKitC-1 headers — instant crash/boot loop! |
| **Internal SPI Flash** | GPIO 26–32 | Connected to internal 16 MB flash (usually unexposed). |
| **Strapping Pins** | **GPIO 0, 3, 45, 46** | Sampled at reset (boot mode, JTAG, `VDD_SPI` voltage). Avoid for sensors/motor outputs. (`GPIO 0` is onboard BOOT button.) |
| **Native USB JTAG/CDC** | GPIO 19 (D−), GPIO 20 (D+) | Keep free for flashing/serial telemetry during calibration. |
| **UART0 Console** | GPIO 43 (TX), GPIO 44 (RX) | Outputs ROM boot logs; keep free for USB-UART bridge. |
| **Onboard RGB LED** | **GPIO 48** *(v1.0)* or **GPIO 38** *(v1.1)* | Wired to WS2812 NeoPixel — verify PCB silkscreen before assigning either! |
| **ADC1 (Wi-Fi safe)** | **GPIO 1–10** | 10 channels, reliable analog reads even if Wi-Fi/BLE used later (e.g., Drishti). Avoid GPIO 3 (strapping). |
| **ADC2 (Radio-shared)** | GPIO 11–20 | Unavailable while Wi-Fi active. Fine for pure digital I/O (XSHUT, PWM). |

> **Wireless Hard-Disable (Sec 5.3.4 Compliance):** Do **NOT** call `esp_wifi_stop(); esp_wifi_deinit(); btStop();` at runtime (that still links the Wi-Fi/BLE driver blobs into flash!). Instead, enforce **compile-time stripping**: set `CONFIG_BT_ENABLED=n` (and `CONFIG_ESP_WIFI_ENABLED=n` where supported / zero `#include <WiFi.h>` or `<BLE*.h>` headers), and verify via `nm firmware.elf | grep -iE 'wifi|bt_|ble_'` that zero radio drivers are linked into the competition binary.

### 2.2 Conflict-Free Pin Allocation Table (23 Assigned GPIOs, **0 Conflicts**)

| GPIO | Domain | Signal | Direction / Notes |
|---|---|---|---|
| **1** | ADC1_CH0 | `EDGE_FL` | Front-Left TCRT5000 analog *(3.3 V powered!)* |
| **2** | ADC1_CH1 | `EDGE_FR` | Front-Right TCRT5000 analog *(3.3 V powered!)* |
| **4** | ADC1_CH3 | `EDGE_BL` | Back-Left TCRT5000 analog *(3.3 V powered!)* |
| **5** | ADC1_CH4 | `EDGE_BR` | Back-Right TCRT5000 analog *(3.3 V powered!)* |
| **6** | ADC1_CH5 | `EDGE_ML` | Mid-Left TCRT5000 analog *(3.3 V powered! 5–7 mm lens height, 3.0–3.5 mm skirt)* |
| **7** | ADC1_CH6 | `EDGE_MR` | Mid-Right TCRT5000 analog *(3.3 V powered! 5–7 mm lens height, 3.0–3.5 mm skirt)* |
| **8** | ADC1_CH7 | `VBAT_SENSE` | Battery voltage divider **`100 kΩ / 22 kΩ`** (`12.6 V → 2.27 V`, `16.8 V → 3.03 V` — both 3.3 V safe! `[CALC]`) |
| **9** | I2C | `I2C_SDA` | Shared bus: 5× VL53L0X (`0x30–0x34`) + **PCF8574 (`0x20`)** (3.3 V, **4.7 kΩ pull-up**, 400 kHz; note PCF8574 max 100–400 kHz — verify clone stability at 400 kHz or use 100 kHz!) |
| **10** | I2C | `I2C_SCL` | Shared bus: 5× VL53L0X (`0x30–0x34`) + **PCF8574 (`0x20`)** (3.3 V, **4.7 kΩ pull-up**) |
| **11** | Digital Out | `TOF_XSHUT_0` | Front VL53L0X (`0°`) → boot reassign I2C addr **`0x30`** |
| **12** | Digital Out | `TOF_XSHUT_1` | Front-Left VL53L0X (`−26°`) → addr **`0x31`** |
| **13** | Digital Out | `TOF_XSHUT_2` | Front-Right VL53L0X (`+26°`) → addr **`0x32`** |
| **14** | Digital Out | `TOF_XSHUT_3` | Side-Left VL53L0X (`−65°`) → addr **`0x33`** |
| **39** | Digital Out | `TOF_XSHUT_4` | Side-Right VL53L0X (`+65°`) → addr **`0x34`** |
| **15** | LEDC PWM | `L_RPWM` | Left BTS7960 Forward PWM *(via 74HCT244 / level shifter!)* |
| **16** | LEDC PWM | `L_LPWM` | Left BTS7960 Reverse PWM *(via 74HCT244 / level shifter!)* |
| **17** | LEDC PWM | `R_RPWM` | Right BTS7960 Forward PWM *(via 74HCT244 / level shifter!)* |
| **18** | LEDC PWM | `R_LPWM` | Right BTS7960 Reverse PWM *(via 74HCT244 / level shifter!)* |
| **21** | Digital Out | `MOT_EN_ALL` | Shared `R_EN`+`L_EN` (both drivers) w/ **10 kΩ pull-down** (motors locked OFF on boot!) |
| **40** | Digital In | `START_BTN` | Momentary push-button to GND (`INPUT_PULLUP`; 5 s countdown mode) |
| **41** | Digital In | `IR_RX` | Optional **TSOP38238 / VS1838B** 3.3 V IR receiver (JSumo/RC5 start module) |
| **42** | Digital Out | `STATUS_LED` | External status LED + **240 Ω** resistor to GND (state/fault blinks) |
| **47** | Digital Out | `BUZZER_PIN` | Active piezo buzzer *(3.3–5 V, via NPN/BSS138 low-side driver or direct 3.3 V low-current ≤20 mA piezo)* — countdown beeps, fault/low-batt alerts |
| **I2C `0x20`** | PCF8574 P0–P3 | `DIP_SW[3:0]` | **4-pos DIP switch** (`SW2..0` = 8-slot opening gambit, `DIP4` = start/mode flag); active-low to GND via PCF8574 quasi-bidirectional weak pull-up (`P4–P7` spare for extra LEDs/mode!) |

*(Verified programmatically: 23 direct ESP32-S3 GPIOs + 1 I2C expander at `0x20`; zero overlap with Octal PSRAM `{33..37}`, Flash `{26..32}`, Strapping `{0,3,45,46}`, USB `{19,20}`, UART0 `{43,44}`, or RGB `{38,48}`.)*  
*Expansion Note (Drishti / Optional 2× HC-SR04):* Reassign `GPIO 6, 7` (if only 4 edge sensors used) or `GPIO 38/48` (whichever is NOT the onboard NeoPixel), and use remaining `PCF8574` pins `P4–P7` for extra status LEDs/buttons.

### 2.3 Interface Hazards & Level Shifting Rules

1. **5× VL53L0X `0x29` I2C Address Conflict Resolution:**
   - Every VL53L0X powers up at default 7-bit I2C address **`0x29`**.
   - **Boot sequence:** Drive **all 5 `XSHUT` pins LOW** → wait 10 ms → release `XSHUT_0` HIGH, wait 5 ms, initialize, `setAddress(0x30)` → repeat one-by-one for `0x31`, `0x32`, `0x33`, `0x34`. *(Do NOT re-pull `XSHUT` low after init, or address resets to `0x29`!)*
   - **2.8 V XSHUT tolerance warning:** Some cheap GY-530/CJMCU-531 clones wire `XSHUT` straight to the 2.8 V silicon pin without a level shifter. Drive `XSHUT` pins in **`OUTPUT_OPEN_DRAIN` mode** (LOW = sink to GND; HIGH = Hi-Z, pulled to 2.8 V by the breakout's onboard resistor) — zero risk of over-volting 2.8 V XSHUT!
   - Check combined I2C pull-up parallel resistance: 5 boards with onboard 10 kΩ pull-ups each = `2.0 kΩ` parallel already (no extra 4.7 kΩ needed if onboard pull-ups exist; test rise-time!).
2. **TCRT5000 Modules (5 V vs 3.3 V):**
   - **Power all TCRT5000 modules directly from `3.3 V`** (the onboard LM393 comparator works from 2.0–36 V and outputs 0–3.3 V max — zero level shifting needed!). *(If powered from 5 V instead, `DO` pulls up to 5 V and WILL damage ESP32-S3 GPIO!)*
   - Using **analog output (`AO` or raw phototransistor)** on ADC1 gives boot-time ambient-light calibration against black-painted wood vs 1-inch white border!
   - Tip: Add black heat-shrink / 3D-printed light skirts around IR emitter/detector so overhead arena spotlights don't blind the sensor.
3. **HC-SR04 Ultrasonic (IF fitted for testing / Drishti):**
   - Requires **5 V supply**. `TRIG` (`3.3 V` output from ESP32-S3) generally triggers HC-SR04 directly (`V_IH ≈ 2.0–2.5 V`).
   - **`ECHO` outputs 5.0 V — WILL DESTROY ESP32-S3 GPIO without a divider!** Insert a **`10 kΩ` (series) / `20 kΩ` (to GND)** resistor divider (`5.0 × 20/30 = 3.33 V`, 0.17 mA `[CALC]`) or `1 kΩ / 2 kΩ` (1.67 mA, faster edges on long wires). Note: avoid `> 2` units in Akhada due to acoustic crosstalk + 30–60 ms cycle lag.

---

## 3. Reconciled 2026 NPR BOM (Ready for EPC Fund Request Letter)

### 3.1 Why Karun Dahal (EPC Secretary) Was Confused by the 2026 Spreadsheets

Applying naive `Qty × Rate` to the raw 22-item sheets gives **wildly inconsistent totals** depending on how ambiguous rows are read `[CALC]`:
- **Unit-price normalized (blanks = 0, LEDs = 1 pkt, wires = per-m SKU):** **NPR 28,504**
- **If LEDs wrongly multiplied (`5 × 300 = 1,500` instead of 1 pkt):** **NPR 29,704** (+1,200 error)
- **If wire `Rate` treated as bundle total (`472+280+120 = 872` instead of per-color/m):** **NPR 26,232** (−2,272 error)
- **Missing essential items NOT on spreadsheet** (charger, fuse, E-stop switch, voltage alarm, level shifters, PCF8574 + buzzer, GI sheet, PCB): **+NPR 4,620 to +NPR 10,220** `[EST]`
- **Plus old 24 Dec 2026 Word letter** still pasted **2025's BOM of NPR 25,514**!

### 3.2 Complete Reconciled 2026 BOM Table — Core 22 Items + Missing Essentials

> **Status tags:** `[OK]` verified unit rate · `[AMB]` unit-vs-pack ambiguity flagged · `[PRUNE]` reduced/dropped in Lean · `[UPGRADE]` replaced for safety · `[MISSING]` absent from original sheet · `[VERIFY]` confirm vendor/checkout price (`technova.com.np` did not index electronics modules in public search — verify store URL/availability!).

| # | Item Specification | Vendor | Unit Rate (NPR) | Lean Qty | Unit | Lean Total (NPR) | Spares Qty | Spares Total (NPR) | Audit Note / Flag |
|---:|---|---|---:|---:|---|---:|---:|---:|---|
| 1 | TCRT5000 IR edge sensor module (single-ch) | ghumtipasal.com.np / robonepal.com | 150 | 6 | pcs | 900 | 10 | 1,500 | `[AMB][PRUNE]` Sheet had 15×250 (=3,750). Ghumti Pasal dual-ch = Rs 150; RoboNepal single = Rs 125. Confirm single vs dual before buying! |
| 2 | VL53L0X ToF laser ranging sensor | highlight.com.np / ghumtipasal.com.np | 550 | 5 | pcs | 2,750 | 7 | 3,850 | `[OK]` Core 5-sensor opponent ring (+2 ESD spares in Spares). Market Rs 550–750. |
| 3 | HC-SR04 Ultrasonic sensor | Daraz / local *(verify technova)* | 250 | 0 | pcs | 0 | 2 | 500 | `[PRUNE][VERIFY]` Crosstalk/lag in Akhada; drop in Lean, keep 2 for Drishti / IR-black fallback test. |
| 4 | BTS7960 43A motor driver (IBT-2) | ghumtipasal.com.np *(verify technova)* | 800 | 2 | pcs | 1,600 | 3 | 2,400 | `[OK]` Single H-bridge each; 2WD needs 2 (+1 spare). Market Rs 788–850. |
| 5 | ESP32-S3 (N16R8) DevKit (15 g) | giganepal.com | 2,600 | 1 | pcs | 2,600 | 2 | 5,200 | `[OK]` Verified exact Giga Nepal listing price. Spares adds backup MCU. |
| 6 | G.I. Sheet 1.0–1.2 mm *(18–20 ga)* | Local hardware shop | 900 / 1,400 | 1 | cut/sheet | 900 | 1 | 1,400 | `[MISSING PRICE][EST]` Was BLANK. 60×60 cm cut est. Rs 900; full 100×100 cm sheet est. Rs 1,400. Get physical quote! |
| 7 | 12 V 200 RPM High-Torque Motor (32 kg·cm, 6 mm shaft) | giganepal.com | 1,800 | 2 | pcs | 3,600 | 2 | 3,600 | `[OK][VERIFY]` Giga Nepal spec: 7.5 A stall. Weigh actual motor vs BOM "180 g"! *(See Optional +1 spare motor.)* |
| 8 | Resistor assortment box (1/4 W, 10 Ω–1 MΩ) | Local *(verify technova)* | 120 | 1 | box | 120 | 1 | 120 | `[AMB]` Rupesh: 1 Box; Sankalpa: 10 pcs 240 Ω. Rs 120 = full kit (needed for dividers/pull-downs too!). |
| 9 | Battery LiPo 3S 11.1 V 2200 mAh (35C+, XT60) | giganepal.com | 3,200 | 1 | pcs | 3,200 | 2 | 6,400 | `[OK]` Verified ~Rs 3,157. **2nd pack strongly recommended** for best-of-3 & testing! |
| 10 | Wheel 70×40 mm (gear motor wheel) | ghumtipasal.com.np | 200 | 2 | pcs | 400 | 4 | 800 | `[OK][PRUNE]` Verified Rs 200/pc. 2WD uses 2 active (+2 tire-wear spares). |
| 11 | M3 & M4 Bolt/Nut assortment kit | hardwarepasal.com | 200 | 2 | packet | 400 | 2 | 400 | `[AMB]` "1 set each" = **2 packets** (1 M3 + 1 M4) × 200 = Rs 400, NOT 200! |
| 12 | Sensor Mounting Brackets (PLA+/PETG) | KEC Makerspace 3D print | 0 | 2 | set | 0 | 2 | 0 | `[OK]` In-house fabrication (note nominal filament fee if applicable). |
| 13 | Wheel Hub, 6 mm shaft bore (3D print) | KEC Makerspace 3D print | 0 | 2 | set | 0 | 4 | 0 | `[OK]` Risk of shearing on 32 kg·cm! Metal upgrade listed in item #31. |
| 14 | Low-profile skid / ball caster *(fixed PTFE/Delrin preferred)* | himalayansolution.com / local | 250 | 2 | set | 500 | 2 | 500 | `[OK]` Front balance skids for 2WD layout. Per `@chassis-mech`, **fixed PTFE/Delrin button skids are preferred over ball casters** (no wood-grain snag or dust seizure!). |
| 15 | LM2596 5 V Buck Converter module | ghumtipasal.com.np *(verify technova)* | 200 | 2 | pcs | 400 | 2 | 400 | `[OK]` Module Rs 150–350 (NOT bare Rs 50 IC). 1 active + 1 spare/sensor rail. |
| 16 | **20–30 A DC Heavy-Duty Kill Switch** | Automotive / Daraz | 250 | 1 | pcs | 250 | 2 | 500 | `[UPGRADE]` **Replaces NPR 20 switch** (hazard!). Rated for 15.75 A stall. |
| 17 | XT60 Connector Pair (Male + Female) | giganepal.com / ghumtipasal.com.np | 250 | 2 | pair | 500 | 3 | 750 | `[OK]` Ghumti Pasal Rs 150–250; need ≥2 pairs (robot + charger/test lead). |
| 18 | Double-sided FR-4 Perfboard (7×9 cm) | ghumtipasal.com.np / giganepal.com | 200 | 2 | pcs | 400 | 3 | 600 | `[MISSING PRICE][EST]` Was BLANK. Market Rs 200–250/pc double-sided FR-4. |
| 19a | Silicone wire **14 AWG** (1 m Red + 1 m Black) | ekaithau.com | 472 | 2 | m (color) | 944 | 2 | 944 | `[AMB]` Sheet conflicted 12 AWG (Rupesh) vs 14 AWG (Sankalpa). Ekaithau lists 12 AWG = Rs 472/SKU. **Confirm meterage at checkout!** |
| 19b | Silicone wire **16 AWG** (Red + Black) | ekaithau.com | 280 | 2 | m (color) | 560 | 4 | 1,120 | `[AMB]` Lean: 1 m ea; Spares: 2 m ea. Confirm whether Rs 280 = 1 m or 2 m. |
| 19c | Silicone wire **24 AWG** (Red + Black + Yellow) | ekaithau.com | 120 | 6 | m (color) | 720 | 9 | 1,080 | `[AMB]` Lean: 2 m × 3 colors; Spares: 3 m × 3 colors. Confirm Ekaithau pack length! |
| 20 | Zip ties | Local *(verify technova)* | 200 | 1 | packet | 200 | 1 | 200 | `[OK]` Harness strain relief. |
| 21 | Assorted 5 mm LEDs | Local *(verify technova)* | 5 / 300 | 10 | pcs / pkt | 50 | 1 | 300 | `[AMB]` Sheet had Qty `5 pcs` & Rate `300/packet`! Lean: 10 loose; Spares: 1 full pack. |
| 22 | Heat-shrink tubing (assorted 2–8 mm) | ghumtipasal.com.np | 20 | 5 | m | 100 | 10 | 200 | `[AMB]` Rupesh: 10 m; Sankalpa: 1 packet @ Rs 20/m. Standardized to **per meter**. |
| | **Subtotal — Core 22 Items (Hardware)** | | | | | **21,094** | | **32,764** | |
| 23 | **LiPo Balance Charger** *(B3 Lean / B6 Spares)* | yanelectronics / Daraz | 1,000 / 4,000 | 1 | pcs | 1,000 | 1 | 4,000 | `[MISSING]` **Rulebook mandatory ("bring own charger").** B3 AC compact = Rs 1,000; IMAX B6 digital w/ storage mode = Rs 4,000 (reusable club asset!). |
| 24 | LiPo Low-Voltage Buzzer Alarm (1S–8S) | highlight / ghumtipasal / Daraz | 450 | 1 | pcs | 450 | 2 | 900 | `[MISSING]` Market Rs 350–800. Prevents cell over-discharge. |
| 25 | Inline Blade Fuse Holder + 20 A & 25 A Fuses | Auto shop / Daraz | 350 | 1 | set | 350 | 2 | 700 | `[MISSING]` **Rulebook mandatory (Sec 5.5.3/12.2 short-circuit protection).** |
| 26 | Bulk Caps (`1000µF/25V`, `470µF/25V`, `100nF`) + `1N5822` Schottky + `SMBJ18A` TVS | Local electronics shop | 200 | 1 | kit | 200 | 1 | 200 | `[MISSING]` Motor ripple suppression & anti-brownout hold-up. |
| 27 | Logic Level Shifter (`74HCT244` or 4-ch module) | Local / Daraz | 125 | 2 | pcs | 250 | 2 | 250 | `[MISSING]` **Fixes critical ESP32-S3 → BTS7960 3.3 V logic bug!** |
| 28 | JST-XH / Dupont connectors, pin headers, 5 mm screw terminals | Local electronics shop | 400 | 1 | kit | 400 | 1 | 400 | `[MISSING]` Modular wiring for maintenance & Drishti reuse. |
| 29 | Start button + 4-pos DIP switch + TSOP38238 IR rx | Local electronics shop | 200 | 1 | set | 200 | 1 | 200 | `[MISSING]` Gambit selector + dual-mode start (5 s button / IR). |
| 30 | Battery Velcro strap + VHB/foam tape + M3/M4 nyloc nuts | Hardware / hobby shop | 300 | 1 | set | 300 | 1 | 300 | `[MISSING]` Rulebook mandatory secure battery mount + vibration proofing. |
| 31 | Metal 6 mm Shaft Hub Couplings (pair) | Local / lathe / Daraz | 500 | 0 | pair | 0 | 1 | 500 | `[MISSING][EST]` Prevents 3D-printed hubs shearing under 32 kg·cm torque. |
| 32 | LiPo Fire-Safe Charging Bag | Daraz / hobby shop | 600 | 0 | pcs | 0 | 1 | 600 | `[MISSING][EST]` Competition pit charging safety. |
| 33 | **PCF8574 I2C 8-bit GPIO Expander (`0x20`)** | Local / ghumtipasal / Daraz | 120 | 1 | pcs | 120 | 1 | 120 | `[MISSING][EST]` Frees pins for **4-pos DIP (`SW2..0`+`DIP4`)** + 4 spare LEDs/inputs on shared `GPIO 9/10` I2C bus. |
| 34 | **Active Piezo Buzzer (3.3–5 V)** | Local electronics shop | 50 | 1 | pcs | 50 | 1 | 50 | `[MISSING][EST]` Wired to `GPIO 47` for 5 s countdown ticks, calibration & fault alerts. |
| | **Subtotal — Missing Essentials & Safety** | | | | | **3,320** | | **8,220** | |
| | **TOTAL HARDWARE (NPR)** | | | | | **24,414** | | **40,984** | *Excludes optional add-ons below* |
| 35 | **Yantra X Registration Fee (Normal)** | RAN | 4,000 | 1 | team | **4,000** | 1 | **4,000** | *(If late deadline missed: **NPR 5,500** → +1,500!)* |
| | **GRAND TOTAL — WITH NORMAL REG (NPR)** | | | | | **28,414** | | **44,984** | |
| | *Grand Total — If Late Reg (NPR 5,500)* | | | | | *29,914* | | *46,484* | |

**Optional Add-Ons (NOT in totals above — flag to EPC only if desired):**
- External `12 V 5 A` DC adapter for IMAX B6 (if seller omits PSU): **+NPR 800** → Spares Grand Total **NPR 45,784**.
- Spare 3rd `12 V 200 RPM` geared motor (insurance against stripped gearbox): **+NPR 1,800**.
- *Note on local wire prices:* Ekaithau totals **NPR 2,224 (Lean) / NPR 3,144 (Spares)** assuming worst-case per-meter/color SKU pricing. Buying locally in New Road/Lalitpur often cuts silicone/hook-up wire significantly once exact roll lengths are confirmed.

### 3.3 Pruned / Duplicate Items Summary
- **TCRT5000:** Pruned `15 → 6 (Lean) / 10 (Spares)` — saves **NPR 2,850 (Lean)** vs naive `15×250 = 3,750`.
- **HC-SR04:** Pruned `5 → 0 (Lean) / 2 (Spares)` — saves **NPR 1,250 (Lean)**; avoids ultrasonic crosstalk.
- **Wheels 70×40 mm:** Pruned `4 → 2 (Lean)` for 2WD — saves **NPR 400** (keep 4 in Spares for tire wear).
- **LEDs:** Corrected `5 × 300 = 1,500` pack-multiplication trap → **NPR 50 (Lean) / NPR 300 (Spares)**.

---

## 4. Exact Fixes Required in the 24 Dec 2026 EPC Word Letter

Before sending the fund request to **Karun Dahal (EPC Secretary)** / EPC approval committee, apply **every** fix below:

1. **Year Text Error (`2025` → `2026`):** Search-and-replace every stale `"2025"` / `"Yantra 2025"` / `"2025 Autonomous Akhada"` reference in the **subject line, body paragraphs, footer, and filename** with **`2026`** / **`Yantra X (2026) — Autonomous Akhada`**. Verify letter date (`24 Dec 2026` or current submission date).
2. **Replace Stale 2025 BOM Table (`NPR 25,514`):** Delete the old 2025 NPR 25,514 table completely and paste **Section 3.2** above with explicit columns: **`# | Item | Vendor | Unit Rate (NPR) | Qty | Unit | Line Total (NPR)`** (resolving Karun's unit-vs-total confusion!). State clearly whether the team is requesting **Lean (NPR 28,414 incl. reg)** or **With Spares / Drishti-Reusable Club Assets (NPR 44,984 incl. reg)**.
3. **Add Missing Mandatory Items Note:** Briefly highlight why **LiPo balance charger**, **20–30 A E-stop switch**, **inline 20 A blade fuse + holder**, **voltage alarm**, and **level shifters** were added — they are **Yantra X rulebook safety requirements** and/or **hardware reliability necessities** (and reusable for **Drishti**).
4. **Add Registration Fee Line Explicitly:** Include **`Yantra X Registration Fee (Normal) — NPR 4,000`** as a distinct line item (and state the normal registration deadline so EPC disburses before the fee jumps to **NPR 5,500** late!).
5. **Clear `[VERIFY]` / `[EST]` Placeholders Before Final Sign-Off:** Insert confirmed physical quotes for **G.I. sheet** (item #6), **perfboard** (item #18), **Ekaithau wire meterage** (item #19a–c), and replace **`technova.com.np`** URLs with the actual vendor storefront / invoice shop name.
6. **Verify Signatories, Team Roster & Roles:** Confirm all current 2026 team member names, roll numbers, phone/email, Team Lead signature, and updated Club/Faculty Coordinator/EPC Secretary signature blocks (ensure no 2025 members who graduated/left remain listed).
7. **Reusability Clause (Karun's Ask):** Add 1 sentence noting that the **ESP32-S3, BTS7960s, VL53L0X sensors, 3S LiPo(s), IMAX B6 charger, PCF8574, and modular JST-wired harness** transfer directly to **Drishti** robotics events, maximizing club ROI.

---

## 5. Yantra X Sec 13 Tech Doc Mapping (Items 5, 9, 10)

| Sec 13 Tech Doc Section | Content Mapped from `elec-bom-audit.md` | Key Evidence / Check |
|---|---|---|
| **Item 5 — Electrical & Powertrain System** | 3S 11.1 V 2200 mAh (35C+) LiPo → XT60 → 20 A blade fuse → 20–30 A DC E-stop → star node → dual BTS7960 (43 A peak, `74HCT244` level-shifted!) + 2× 12 V 200 RPM 32 kg·cm motors (7.5 A stall ea / 15.75 A @ 12.6 V); Schottky-isolated `LM2596` 5 V buck + `1000 µF` / `470 µF` bulk caps; ESP32-S3 (N16R8) zero-conflict pinout (§2.2, `GPIO 33–37` untouched); `PCF8574` (`0x20`) for 4-pos DIP; `VL53L0X` `XSHUT` open-drain boot sequencing (`0x30–0x34`). | Block diagram (§1.4), stall/thermal calcs (§1.1–1.4), pinout table (§2.2) |
| **Item 9 — Safety & Rulebook Compliance** | Max 24 V DC (`12.6 V` full 3S); accessible top-rear **20–30 A DC kill switch** (Sec 5.5.3 / 12.2, replacing hazardous NPR 20 switch); inline **20 A blade fuse**; **LiPo low-voltage buzzer alarm** (3.4 V/cell); Velcro strap + foam mount; **IMAX B3/B6 balance charger** + optional LiPo fire-safe bag; **compile-time stripped Wi-Fi/BLE** (`CONFIG_BT_ENABLED=n`, `nm` ELF check, Sec 5.3.4). | Compliance matrix (§1.5, §2.1, §3.2 items #16, #23–25, #30, #32) |
| **Item 10 — Bill of Materials & Budget** | Unit-rate-separated reconciled 2026 NPR BOM table covering Core 22 + Missing Safety/Reliability items + **NPR 4,000 normal registration fee** (`NPR 28,414` Lean / `NPR 44,984` With Spares & Drishti reuse), with vendor verification & unit-vs-pack disambiguation notes. | Reconciled table (§3.2), pruning audit (§3.3) |
