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
- **Outer Envelope:** `220 × 230 × 84 mm` nominal (`224 × 236 × 88 mm` worst-case), maintaining `26–30 mm` length, `14–20 mm` width, and `162–166 mm` height clearance inside the `250 × 250 × 250 mm` inspection box.
- **Mass Target:** `1,383.8 g` nominal (`+116.2 g` margin below the strict `1,500 g` cap) — `[TO MEASURE: final scale mass]` g.
- **Power & Control:** `3S 11.1 V 2200 mAh` LiPo (`12.6 V` max, `≤ 24 V DC`), `ESP32-S3 (N16R8)` dual-core MCU with **compile-time stripped Wi-Fi/BLE**.

## 3. Mechanical Design, Structure & Drawings
*(Source: `docs/chassis-mech.md` §1–§4; insert exported `cad/` orthographic views and final build photos here.)*
- **Drivetrain:** `2WD` RWD (`W_t = 188 mm`, `L_wb = 110 mm`) with `2× 70 × 40 mm` drive wheels + `2×` fixed **PTFE/Delrin front button skids** (`x = 170 mm`, `y = ±90 mm`) instead of ball casters (prevents dust jamming and impact denting).
- **Passive Front Plow:** Rigidly bolted `20°` deflector (`228 mm` wide, `60 mm` horizontal run, `63.9 mm` slope) with a **blunted `R1.0 mm / 2.0 mm` flat lip** and `1.5–2.0 mm` skid-controlled floor clearance — zero lifters, flippers, or sharp edges.
- **CG & Traction:** Nominal `x_cg = 90.9 mm` (`71.9%` static load on rear drive axle, increasing under dynamic push weight transfer), `z_cg = 30.3 mm`, nose-lift threshold `F_wheelie = 23.31 N`.
- **Figures to Insert:**
  - `[INSERT: Top / Side / Front CAD Orthographic Drawing (mm)]`
  - `[INSERT: Assembled Robot Front 3/4 & Top-Open Internal Layout Photos]`
  - `[INSERT: 25×25×25 cm Wooden Box Fit & Scale Mass Proof Photo]`

## 4. Fabrication Process & Materials
*(Source: `docs/chassis-mech.md` §3, §7.)*
- **Hybrid Construction:** Combines thin structural steel where stiffness/impact matters with 3D-printed polymer where weight/iteration speed matters (a full 24G GI box alone weighs `866.8 g`, making `≤ 1.5 kg` unbuildable).
  - **Baseplate:** `24G (0.7 mm)` GI T-baseplate (`260.8 cm²`, `15 mm` bent-upward side/rear flanges, `143.3 g`).
  - **Front Plow:** `20G (1.0 mm)` GI sheet (`145.9 cm²`, `114.5 g`), matte-black coated on upper/inner lip to reduce stray IR reflections.
  - **Superstructure & Mounts:** 3D-printed **PETG** (KEC Makerspace) for motor cradles, `2 mm` vented thermal shelf separating BTS7960 heatsinks from the 3S LiPo, sensor baffles, switch guard, and wheel hubs (reinforced with captive M3 hex nuts / cross-pin or metal 6 mm hubs).

## 5. Electronics, Sensors, Actuators & Power Systems
*(Source: `docs/elec-bom-audit.md` §1–§2; insert clean schematic + wiring photo.)*
- **Power Bus:** `3S 11.1 V 2200 mAh (35C+)` LiPo → `XT60` → **inline `20 A/25 A` blade fuse** → **accessible top-rear `20–30 A` DC KCD4 rocker kill switch** → star bus → `2× BTS7960` motor drivers + Schottky-isolated `LM2596` `5 V` buck + bulk decoupling (`1000 µF` + `470 µF` `25 V`, `SMBJ18A` TVS).
- **Actuators:** `2× 12 V 200 RPM` high-torque geared DC motors (`6 mm` shaft), buffered via `74HCT244` (`3.3 V → 5 V` logic level shifter for BTS7960 `74HC244` inputs).
- **Sensors:**
  - `5× VL53L0X` ToF laser sensors at `[-65°, -26°, 0°, +26°, +65°]`, recessed `20–25 mm` inside matte-black baffles (`XSHUT` open-drain boot sequencing to `0x30–0x34`).
  - `6× TCRT5000` IR edge sensors (`FL, FR, ML, MR, BL, BR`) powered at `3.3 V`, analog `AO` routed to ESP32-S3 **ADC1**, `5–7 mm` lens height inside `3.0–3.5 mm` black skirts.
  - `0` active `HC-SR04` (rejected due to `60 ms` ping cycle & acoustic crosstalk).
- **UI & Expansion:** `PCF8574` (`0x20`) I2C expander for 4-position DIP switch (`SW2..0` + `DIP4`), recessed `START_BTN` (`GPIO 40`), optional `TSOP38238` IR receiver (`GPIO 41`), active piezo buzzer (`GPIO 47`).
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
- **Start-Geometry Robustness:** Selectable `3-bit` DIP Opening Gambit Playbook (`ADJ_LEFT_90`, `ADJ_RIGHT_90`, `CENTER_PROBE`, `ARC_FLANK_L/R`, `MATADOR_COUNTER`, `AUTO_SCAN` default, `BENCH_DIAG` motors-locked). Handles both Sec 7.2 adjacent-`90°` starts and center-square starts.
- **Defensive & Tie-Breaker Logic:**
  - `UNDER_PUSH_ESCAPE` prevents reversing off the cliff when rear edge triggers under active frontal push.
  - `STALL_DEADLOCK_BREAK` triggers at `1.8 s` to prevent `20 s` immobilization faults.
  - Center-biased `SEARCH` tightens inward after `t = 90 s` to favor the `2:00` center-proximity tie-breaker.
- **Anti-Spectator Gate:** Dynamic ToF range cap (`120 cm` normal, `85 cm` for `600 ms` post-edge) rejects spectators outside the `152.4 cm` Dohyo.

## 9. Testing, Troubleshooting & Performance Results
*(Replace placeholders with actual bench & simulator outputs.)*
- **2D Dohyo Simulation (`sim/akhada-sim.html`):** `[TO MEASURE: win rate vs 5 archetypes, 0% self-ring-out check]`.
- **Mass Check:** Target `≤ 1,450 g` · Measured: `[TO MEASURE] g`.
- **Actual Motor Bench Test:** No-load RPM `[TO MEASURE]` · Free/Stall Current `[TO MEASURE] A` · Unit Mass `[TO MEASURE] g`.
- **Edge Sensor Contrast (`3.3 V` under venue lighting):** Black ADC `[TO MEASURE]` · White ADC `[TO MEASURE]` · `10/10` edge-rejection trials `[PASS/FAIL]`.
- **Kill-Switch & Box Inspection:** `[PASS/FAIL]` fit freely inside `25×25×25 cm` box; instant full motor cut under load.

## 10. Safety Measures Incorporated
- **Electrical:** `11.1 V` nom / `12.6 V` max (`≤ 24 V DC`), inline `20 A/25 A` blade fuse, top-rear `20–30 A` DC KCD4 emergency kill switch, LiPo low-voltage buzzer alarm, Velcro + foam containment, `2 mm` vented thermal barrier between BTS7960 heatsinks and LiPo, balance charger + optional LiPo fire-safe bag.
- **Mechanical:** Zero weapons, zero lifters/flippers, blunted `R1.0 mm / 2.0 mm` plow lip, `R6 mm` corner chamfers, flush countersunk M4 bolts, zero detaching parts.
- **Software:** `500 ms` task watchdog, active-brake edge preemption, compile-time stripped wireless stacks.

## 11. Innovation & Real-World Applications
- **Disaster Debris Clearance Mapping (*Sumo Resilience: Clear the Debris*):** The same autonomous sensing-and-pushing architecture (low-profile angled deflector, multi-zone laser ranging, cliff-edge rejection, stall-recovery maneuvering, and hardwired E-stop) maps directly to small **autonomous debris-clearing / hazardous-edge inspection rovers** operating without reliable wireless links.
- **Modular Platform Reuse (*Drishti*):** Thin hardware abstraction layer (`bsp_motor`, `bsp_tcrt`, `bsp_tof`) + JST-wired harness allows `>85%` of the chassis, power stage, and sensors to transfer directly to **Drishti** line-follower, maze-solver, and obstacle-race events.
