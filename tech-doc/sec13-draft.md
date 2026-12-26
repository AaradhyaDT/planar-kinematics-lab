# Yantra X — Autonomous Akhada: Section 13 Technical Documentation Draft

> **Submission spec (Rulebook Sec 13):** PDF · **3–5 pages** · email before deadline · filename `[TeamName_CompetitionName.pdf]`.
> **Status:** Desk-ready draft. Replace `[TO MEASURE]` / `[INSERT PHOTO]` placeholders with real bench readings and inspection-ready build photos before exporting to PDF.

---

## 1. Team Name, Members & Institution
- **Team Name:** `[TEAM NAME]`
- **Institution:** Kantipur Engineering College (KEC), Dhapakhel, Lalitpur — EPC × RBTC
- **Roster:**
  - `[Member 1]` — Strategy, Systems Architecture & Technical Docs
  - `[Member 2]` — Mechanical Design, Fabrication & Integration
  - `[Member 3]` — Electronics, Power Distribution & PCB
  - `[Member 4]` — Firmware, Sensor Fusion & Testing

## 2. Robot Overview & Design Concept
`[ROBOT NAME]` is a compact, fully autonomous **2WD rear-wheel-drive 1.5 kg class Sumo robot** built for **Yantra X — Autonomous Akhada** (*Sumo Resilience: Clear the Debris*).

- **Design Philosophy:** Prioritize **low center of gravity, traction on painted wood, deterministic edge survival, and rapid opponent tracking** over risky active mechanisms or excessive mass.
- **Outer Envelope:** `211.0 × 228.0 × 84.0 mm` CAD folded envelope (incl. nominal `70 × 40 mm` drive wheels & skids; margins `+39.0 / +22.0 / +166.0 mm` inside the `250 × 250 × 250 mm` inspection box).
- **Mass Target:** `1,383.8 g` nominal (`+116.2 g` margin below the strict `1,500 g` cap) — `[TO MEASURE: final scale mass]` g.
- **Power & Control:** `3S 11.1 V 2200 mAh` LiPo (`12.6 V` max, `≤ 24 V DC`), `ESP32-S3 (N16R8)` dual-core MCU with **compile-time stripped Wi-Fi/BLE**.

## 3. Mechanical Design, Structure & Drawings
*(Source: `docs/chassis-mech.md` §1–§4; insert exported `cad/` orthographic views and final build photos here.)*
- **Drivetrain:** `2WD` RWD (`W_t = 188 mm`, `L_wb = 110 mm`) with `2× 70 × 40 mm` drive wheels + `2×` fixed **PTFE/Delrin front button skids** (`x = 170 mm`, `y = ±90 mm`) instead of ball casters (prevents dust jamming and impact denting).
- **Passive Front Plow:** Rigidly bolted `20°` deflector (`228 mm` wide, `60 mm` horizontal run, `63.9 mm` slope) with a **blunted `R1.0 mm / 2.0 mm` flat lip** and `1.5–2.0 mm` skid-controlled floor clearance — zero lifters, flippers, or sharp edges.
- **CG & Traction:** Nominal `x_cg = 90.9 mm` (`71.9%` static load on rear drive axle, increasing under dynamic push weight transfer), `z_cg = 30.3 mm`, nose-lift threshold `F_wheelie = 23.31 N`.
- **11-Part 3D Assembly Verification (`cad/verify_assembly.py`):** **22/22** DXF↔STL fastener/slot coaxiality pairs PASS (`0.0000 mm` max error, limit `< 0.050 mm`); **`0` AABB collisions** across `389` solid box pairs; **`0` vertex penetrations** on the sloped `20.0°` GI front plow slab.
- **Figures to Insert:**
  - `[INSERT: Top / Side / Front CAD Orthographic Drawing (mm)]`
  - `[INSERT: Assembled Robot Front 3/4 & Top-Open Internal Layout Photos]`
  - `[INSERT: 25×25×25 cm Wooden Box Fit & Scale Mass Proof Photo]`

## 4. Fabrication Process & Materials
*(Source: `docs/chassis-mech.md` §3, §7.)*
- **Hybrid Construction:** Combines thin structural steel where stiffness/impact matters with 3D-printed polymer where weight/iteration speed matters (a full 24G GI box alone weighs `866.8 g`, making `≤ 1.5 kg` unbuildable).
  - **Baseplate:** `24G (0.70 mm)` GI T-baseplate (`260.80 cm²`, `15 mm` bent-upward side/rear flanges, **`143.3 g`**).
  - **Front Plow:** `20G (1.00 mm)` GI sheet (`144.36 cm²`, **`113.3 g`**), matte-black coated on upper/inner lip to reduce stray IR reflections. GI subtotal: **`256.6 g`**.
  - **9-Part PETG Printed Set (`cad/petg_parts_stl.py`, `1.27 g/cm³`, watertight strictly 2-manifold):** **16 mounted instances** = **`149.7 g` est. print** (`202.0 g` solid); combined CAD chassis total (excl. motors, wheels, LiPo, electronics, fasteners) = **`406.3 g` est. print** (`458.6 g` solid).

| PETG Part (`cad/*.stl`) | Qty | Bounding Box (mm) | Solid / Est. Print Mass | Key DFM Features (`0.20 mm` layer, `4` walls) |
|---|---:|---|---:|---|
| `petg_wheel_hub_6mm.stl` | `2` | `32.0 × 32.0 × 20.0` | `17.2 g` / **`17.2 g`** *(100%)* | `Ø6.3 mm` D-bore, captive M3 hex-nut pocket, `Ø2.2 mm` cross-pin |
| `petg_tof_bezel_5x.stl` | `1` | `25.0 × 172.0 × 12.0` | `54.7 g` / **`30.1 g`** *(25%)* | `5× VL53L0X` angled baffles `[-65°,-26°,0°,+26°,+65°]`, `22 mm` recess |
| `petg_tcrt_skirt.stl` | `6` | `14.0 × 16.0 × 13.0` | `9.4 g` / **`9.4 g`** *(100%)* | Matte-black light shield, `3.2 mm` ground clearance, `6.0 mm` lens ledge |
| `petg_thermal_shelf.stl` | `1` | `50.0 × 124.0 × 2.0` | `13.0 g` / **`13.0 g`** *(solid)* | Isolates BTS7960 heatsinks from 3S LiPo, `8×` convection vent slots |
| `petg_motor_clamp_37mm.stl` | `2` | `41.3 × 42.0 × 28.8` | `34.6 g` / **`34.6 g`** *(100%)* | `Ø37.3 mm` saddle bore, `z = 35.0 mm` axle, `4× Ø3.4 mm` M3 ears |
| `petg_lipo_cradle.stl` | `1` | `41.1 × 120.0 × 16.0` | `22.5 g` / **`12.4 g`** *(25%)* | `105.6 × 34.6 mm` 3S pocket, Velcro slots, `4.5 mm` firewall rib |
| `petg_rear_panel_kcd4.stl` | `1` | `30.0 × 132.0 × 34.0` | `33.1 g` / **`18.2 g`** *(25%)* | Flush `22 × 30 mm` `KCD4` guard, DIP slot, `TSOP38238`, piezo port |
| `petg_plow_gusset.stl` | `2` | `26.5 × 34.0 × 16.1` | `17.5 g` / **`14.9 g`** *(35–40%)* | `20.0°` wing↔plow M4 brace with open nut/wrench clearance |
| `petg_fit_coupon.stl` | `1`* | `35.0 × 20.0 × 8.0` | `5.3 g` / **`5.3 g`** *(gauge)* | Standalone tolerance coupon (`Ø6.2–6.4 mm` D-bores, `5.6–5.8 mm` M3 traps) |

*(\*Standalone Makerspace test gauge excluded from mounted robot envelope and mass total.)*

## 5. Electronics, Sensors, Actuators & Power Systems
*(Source: `docs/elec-bom-audit.md` §1–§2; insert clean schematic + wiring photo.)*
- **Power Bus:** `3S 11.1 V 2200 mAh (35C+)` LiPo → `XT60` → **inline `20 A/25 A` blade fuse** → **accessible top-rear `20–30 A` DC KCD4 rocker kill switch** → star bus → `2× BTS7960` motor drivers + Schottky-isolated `LM2596` `5 V` buck + bulk decoupling (`1000 µF` + `470 µF` `25 V`, `SMBJ18A` TVS).
- **Actuators:** `2× 12 V 200 RPM` high-torque geared DC motors (`6 mm` shaft), buffered via `74HCT244` (`3.3 V → 5 V` logic level shifter for BTS7960 `74HC244` inputs).
- **Sensors:**
  - `5× VL53L0X` ToF laser sensors at `[-65°, -26°, 0°, +26°, +65°]`, recessed `20–25 mm` inside matte-black baffles (`XSHUT` open-drain boot sequencing to `0x30–0x34`).
  - `6× TCRT5000` IR edge sensors (`FL, FR, ML, MR, BL, BR`) powered at `3.3 V`, analog `AO` routed to ESP32-S3 **ADC1**, `5–7 mm` lens height inside `3.0–3.5 mm` black skirts.
  - `0` active `HC-SR04` (rejected due to `60 ms` ping cycle & acoustic crosstalk).
- **UI & Expansion:** `PCF8574` (`0x20`) I2C expander for 4-position DIP switch (`SW2..0` + `DIP4`), recessed `START_BTN` (`GPIO 40`), optional `TSOP38238` IR receiver (`GPIO 41`), active piezo buzzer (`GPIO 47`).
- **`70×90 mm` Double-Sided FR-4 Carrier Perfboard (`elec/carrier_perfboard_70x90.py`):** `2.54 mm` pitch (`27 × 35` holes), synced directly from `firmware/include/pins.h` — **`23` unique GPIOs**, **`0` forbidden ESP32-S3-N16R8 pins** (`GPIO 33–37` Octal PSRAM explicitly DNC), **`2× 74HCT244`** DIP-20 buffers (`3.3 V → 5 V` PWM/EN, unused inputs tied to GND), **`PCF8574`** DIP-16 (`0x20`, `VDD = 3.3 V`, shared `100 kHz` I2C), **`100 kΩ / 22 kΩ`** `VBAT_SENSE` divider (`12.6 V → 2.27 V`), `10 kΩ` `MOT_EN` pull-down, `BUS_SG` star-ground bus, `31` components / `40` active nets / `0` footprint overlaps / `0` dangling nets.
- **Figures to Insert:** `[INSERT: Power & Signal Block Diagram]` · `[INSERT: Open-Chassis Wiring Photo]`

## 6. Software Architecture & Control Algorithms
*(Source: `docs/strategy-fsm.md` §4–§5.)*
- **Dual-Core FreeRTOS Split (`ESP32-S3 N16R8`):**
  - **Core 0 (Sensors & Housekeeping):** `1 kHz` `TCRT5000` ADC1 polling (boot black-calibration + `3-of-3` debounce), `~50 Hz` `VL53L0X` ranging (median-of-3, saturation → `0 mm`, dynamic ring-diameter gate, auto I2C 9-clock recovery), `20 Hz` start/UI task.
  - **Core 1 (Deterministic Control):** `200 Hz` (`5 ms` tick) Priority FSM (`P0` → `P8`) driving `20 kHz` LEDC PWM with asymmetric slew-rate ramping (smooth acceleration, instant active braking on edge trips) and `500 ms` watchdog.
- **Priority Stack:** `P0 SAFETY_STOP` → `P1 EDGE_ESCAPE` → `P2 UNDER_PUSH_ESCAPE` → `P3 STALL_DEADLOCK_BREAK` → `P4 WAIT_START` → `P5 OPENING_GAMBIT` → `P6 PUSH_RAM` → `P7 TRACK_AND_ALIGN` → `P8 SEARCH`.

## 7. Communication Systems & Autonomy Mechanisms
*(Source: `docs/strategy-fsm.md` §2.3.)*
- **Zero Wireless Control (Rulebook Sec 5.3.4):** No remote link, Wi-Fi, Bluetooth, BLE, or ESP-NOW is included or linked in competition firmware.
  - `CONFIG_BT_ENABLED=n` in `sdkconfig.defaults`.
  - Zero `#include` references to `WiFi.h`, `esp_wifi.h`, `esp_now.h`, `BLEDevice.h`.
  - **Build Verification:** `nm firmware.elf | grep -E "esp_wifi|esp_bt|ble_"` returns empty output — `[INSERT: nm Terminal Verification Screenshot]`.
- **Start Protocol:** Dual-mode header supporting manual push-button + `5,000 ms` monotonic countdown (`DIP4 = 0`) or external `38 kHz` IR start module (`DIP4 = 1`).

## 8. Working Principle & Competition Strategy
*(Source: `docs/strategy-fsm.md` §3.)*
- **Start-Geometry Robustness:** Selectable `3-bit` DIP Opening Gambit Playbook (`000 ADJ_LEFT_90`, `001 ADJ_RIGHT_90`, `010 CENTER_PROBE`, `011 ARC_FLANK_L`, `100 ARC_FLANK_R`, `101 MATADOR_COUNTER`, `110 AUTO_SCAN` default, `111 BENCH_DIAG` motors-locked). Handles both Sec 7.2 adjacent-`90°` starts and center-square starts.
- **Defensive & Tie-Breaker Logic (Wave-3 Tuned):**
  - `ARC_FLANK_L/R` executes a `140 ms` tight initial cut (`-50%/+100%`) before the `280 ms` flank arc sweep (no front early-exit); `TRACK_AND_ALIGN` uses `KP_STEER_RAD = 0.617` rad⁻¹ with `12%` anti-orbit throttle when `|bearing| > 32°`.
  - `UNDER_PUSH_ESCAPE` (`130 ms` pivot-juke w/ Phase-1 `ML/MR` immunity + `270 ms` arc-break) prevents reversing off the cliff when rear edge triggers under active frontal push.
  - `STALL_DEADLOCK_BREAK` triggers at **`1,400 ms`** (`140 ms` curved snap-back + `160 ms` cut + `220 ms` surge) to prevent `20 s` immobilization faults.
  - Center-biased `SEARCH` tightens inward after `t = 90 s` to favor the `2:00` center-proximity tie-breaker.
- **Anti-Spectator Gate:** Dynamic ToF range cap (`120 cm` normal, `85 cm` for `600 ms` post-edge) with valid-only Median-of-3 rejects spectators outside the `152.4 cm` Dohyo.

## 9. Testing, Troubleshooting & Performance Results
*(Software simulation, CAD assembly, and carrier perfboard checks are complete; replace `[TO MEASURE]` entries with actual physical bench readings before exporting final PDF.)*
- **Wave-3 Simulation & Compiled C++ HIL Gates (`--trials 100 --seed 42`):**

| Acceptance Gate | Target | Python MC (`sim/mc-report.md`, `39.3 s`) | Compiled C++ HIL (`--cpp-hil`, `103.2 s`) | Status |
|---|---|---|---|---|
| **(a) Self-Ring-Out** (`mu ∈ {0.6..1.2}` @ 12.6 V) | `0/100` each | `0/100` each (min rim `+8.87 cm`) | `0/100` each | **PASS** |
| **(b) Anti-Spectator** (`130–180 cm` static) | `0/100` | `0/100` (`0` false charges) | `0/100` (`0` false charges) | **PASS** |
| **(c) Matchability** (5 archetypes, `center` & `adj90`) | `≥ 70.0%` | min `71.0%` / mean `91.2%` | min `71.0%` / mean `90.0%` | **PASS** |
| **(d) Rear-Cliff Peel** (`UNDER_PUSH_ESCAPE`) | `≥ 40.0%` | `74.0%` vs `0.0%` baseline | `63.0%` vs `0.0%` baseline | **PASS** |
| **(e) Stall Timeout Safety** (lock `> 3.0 s`) | `0` | `0` (max lock `1,400 ms`) | `0` violations | **PASS** |

- **Host C++17 Unit Tests & HAL:** `17/17` tests pass (`g++ -std=c++17 -Wall -Wextra -Werror`), all `3` `EVENT_PROFILE` builds compile cleanly, `0` wireless header includes in `firmware/`.
- **Mass Check:** Target `≤ 1,450 g` · Measured: `[TO MEASURE] g` (CAD chassis `406.3 g` est. total: `256.6 g` GI + `149.7 g` PETG).
- **Actual Motor Bench Test:** No-load RPM `[TO MEASURE]` · Free/Stall Current `[TO MEASURE] A` · Unit Mass `[TO MEASURE] g`.
- **Edge Sensor Contrast (`3.3 V` under venue lighting):** Black ADC `[TO MEASURE]` · White ADC `[TO MEASURE]` · `10/10` edge-rejection trials `[PASS/FAIL]`.
- **Carrier Rail Checks (`elec/bringup-checklist.md`):** `LM2596` `5.00 ± 0.05 V` `[TO MEASURE]` · `3V3` rail `[TO MEASURE]` · `I2C_REC = 0` `[TO MEASURE]`.
- **Kill-Switch & Box Inspection:** `[PASS/FAIL]` fit freely inside `25×25×25 cm` box (CAD envelope `211.0 × 228.0 × 84.0 mm`); instant full motor cut under load.

## 10. Safety Measures Incorporated
- **Electrical:** `11.1 V` nom / `12.6 V` max (`≤ 24 V DC`), inline `20 A/25 A` blade fuse, top-rear `20–30 A` DC KCD4 emergency kill switch, LiPo low-voltage buzzer alarm, Velcro + foam containment, `2 mm` vented thermal barrier between BTS7960 heatsinks and LiPo, balance charger + optional LiPo fire-safe bag.
- **Mechanical:** Zero weapons, zero lifters/flippers, blunted `R1.0 mm / 2.0 mm` plow lip, `R6 mm` corner chamfers, flush countersunk M4 bolts, zero detaching parts.
- **Software:** `500 ms` task watchdog, active-brake edge preemption, compile-time stripped wireless stacks.

## 11. Innovation & Real-World Applications
- **Disaster Debris Clearance Mapping (*Sumo Resilience: Clear the Debris*):** The same autonomous sensing-and-pushing architecture (low-profile angled deflector, multi-zone laser ranging, cliff-edge rejection, stall-recovery maneuvering, and hardwired E-stop) maps directly to small **autonomous debris-clearing / hazardous-edge inspection rovers** operating without reliable wireless links.
- **Modular Platform Reuse (*Drishti*):** Pure C++17 `firmware/include/bsp_hal.h` provides compile-time `EVENT_PROFILE` switching (`PROFILE_YANTRA_SUMO`, `PROFILE_DRISHTI_LFR`, `PROFILE_DRISHTI_MAZE`) and non-blocking `BENCH_DIAG` fault blink/beep codes so `>85%` of the chassis, power stage, and sensors transfer directly to **Drishti** line-follower, maze-solver, and obstacle-race events.
