# Yantra X — Autonomous Akhada: Match Strategy, Autonomy Architecture & ESP32-S3 FSM Design

> **Document Scope:** Research, kinematics, sensor fusion, dual-core firmware architecture, deterministic Priority FSM, and match-day playbook for a 1.5 kg, 25×25×25 cm **1v1 Autonomous Sumo** robot competing in **Yantra X — Autonomous Akhada** (RAN rulebook, updated 24-11-2026).
> **Evidence Tags:** `[RULEBOOK]` stated in prompt/rulebook · `[DATASHEET]` manufacturer spec · `[CALCULATED]` derived via exact equations · `[ESTIMATED]` engineering estimate to validate on hardware · `[TO VERIFY]` requires organizer/team confirmation.

---

## 1. Arena Geometry & Kinematics Math

### 1.1 Dohyo & Baseline Robot Geometry
| Parameter | Value | Source |
|---|---|---|
| Dohyo outer diameter ($D_{\text{ring}}$) | $5\text{ ft} = 152.40\text{ cm}$ ($\approx 152\text{ cm}$) | `[RULEBOOK]` |
| Dohyo radius ($R_{\text{ring}}$) | $76.20\text{ cm}$ | `[CALCULATED]` |
| White boundary line width ($w_{\text{line}}$) | $1\text{ in} = 25.40\text{ mm}$ ($2.54\text{ cm}$) | `[RULEBOOK]` |
| Playable black inner diameter ($D_{\text{black}}$) | $147.32\text{ cm}$ ($R_{\text{black}} = 73.66\text{ cm}$) | `[CALCULATED]` |
| Dohyo elevation above floor | $30\text{ cm}$ (high ring-out drop damage risk) | `[RULEBOOK]` |
| Max robot bounding box / mass | $25 \times 25 \times 25\text{ cm}$ / $1.50\text{ kg}$ | `[RULEBOOK]` |
| Baseline wheel diameter ($D_w$) | $70.0\text{ mm}$ ($C_w = \pi D_w = 219.91\text{ mm}$) | `[RULEBOOK/BOM]` |
| Nominal wheel track width ($W_t$) | $188\text{ mm}$ (wheels $y = \pm 74\text{ to }\pm 114\text{ mm}$, per `chassis-mech.md`) | `[CALCULATED/SYNC]` |

> **Geometry Alignment (`chassis-mech.md`):** Track width is locked at **$W_t = 188\text{ mm}$** (center-to-center across 40 mm wide tires spanning $y = \pm 74\text{ to }\pm 114\text{ mm}$). Front edge sensors (`FL`/`FR`) sit at **$90\text{ mm}$ center-to-axle** ahead of the drive axle ($x = 60\text{ mm}$; front lens edge **$98\text{ mm}$** ahead of axle).

### 1.2 Linear Speed, Crossing Time & In-Place Spin Comparison (200 vs 300–500 RPM)
Using $v = \frac{\pi D_w \cdot \text{RPM}}{60}$ and in-place differential spin $\omega = \frac{2v}{W_t}$ (`[CALCULATED]` for $D_w = 70\text{ mm}$, $W_t = 188\text{ mm}$):

| Motor (12 V spec) | $v_{\text{nl}}$ @ 12.0 V | $v_{\text{nom}}$ @ 11.1 V (3S) | $v_{\text{max}}$ @ 12.6 V (full 3S) | $v_{80\%}$ (loaded @ 12 V) | Cross $152.4\text{ cm}$ ($v_{80\%}$) | Center→Edge $76.2\text{ cm}$ ($v_{80\%}$) | 90° spin ($v_{80\%}$ / $v_{\text{nl}}$) | 180° spin ($v_{80\%}$) | White-line traversal $25.4\text{ mm}$ (@ 12.6 V) |
|---|---|---|---|---|---|---|---|---|---|
| **200 RPM (BOM)** | **0.733 m/s** | 0.678 m/s | 0.770 m/s | 0.586 m/s | 2.60 s | 1.30 s | **252 ms** / 201 ms | 504 ms | **33.0 ms** (34.7 ms @ 12 V) |
| **300 RPM (alt.)** | **1.100 m/s** | 1.017 m/s | 1.155 m/s | 0.880 m/s | 1.73 s | 0.87 s | **168 ms** / 134 ms | 336 ms | **22.0 ms** |
| **400 RPM (alt.)** | **1.466 m/s** | 1.356 m/s | 1.539 m/s | 1.173 m/s | 1.30 s | 0.65 s | **126 ms** / 101 ms | 252 ms | **16.5 ms** |
| **500 RPM (alt.)** | **1.833 m/s** | 1.695 m/s | 1.924 m/s | 1.466 m/s | 1.04 s | 0.52 s | **101 ms** / 81 ms | 201 ms | **13.2 ms** |

**Start-zone separation (`[CALCULATED]`):** For the Sec 7.2 text description (4 zones at $90^\circ$ intervals on an inscribed square at radius $r_s$ from center):
- If $r_s = 30\text{ cm}$: adjacent distance $= \sqrt{2}\,r_s = 42.4\text{ cm}$ (distance to edge $= 46.2\text{ cm}$).
- If $r_s = 40\text{ cm}$: adjacent distance $= 56.6\text{ cm}$ (distance to edge $= 36.2\text{ cm}$).
- If $r_s = 50\text{ cm}$: adjacent distance $= 70.7\text{ cm}$ (distance to edge $= 26.2\text{ cm}$).
- If $r_s = 55\text{ cm}$: adjacent distance $= 77.8\text{ cm}$ (distance to edge $= 21.2\text{ cm}$).
- Diagram center-zone start ("Starting Zone Only in Center"): typical separation $\approx 20\text{–}40\text{ cm}$ face-to-face (`[ESTIMATED]`).

### 1.3 White-Line Reaction & Stopping-Distance Budget (Critical vs 25.4 mm Line)
Worst-case braking from **fully charged 3S LiPo ($12.6\text{ V}$, $1.05\times$ rated speed)** using BTS7960 **active dynamic braking** (`R_EN=HIGH, L_EN=HIGH, RPWM=0, LPWM=0`, shorting motor leads to GND) up to tire friction limit $a = \mu g$ ($g = 9.81\text{ m/s}^2$):
$$d_{\text{total}} = v_{12.6} \cdot t_{\text{lat}} + \frac{v_{12.6}^2}{2 \mu g}$$
where total detection-to-brake latency $t_{\text{lat}}$ budgets: Core 0 TCRT5000 poll ($1\text{ ms}$) + 3-sample debounce ($3\text{ ms}$) + FreeRTOS handoff ($1\text{ ms}$) + PWM/FET turn-on + initial gearbox backlash ($5\text{ ms}$) $\Rightarrow \mathbf{t_{\text{lat}} \approx 10\text{ ms}}$ nominal ($5\text{ ms}$ aggressive, $20\text{ ms}$ conservative).

| Motor | Friction $\mu$ (on painted wood) | $t_{\text{lat}} = 5\text{ ms}$ | $t_{\text{lat}} = 10\text{ ms}$ (design) | $t_{\text{lat}} = 20\text{ ms}$ (slow) | Stop time $t_{\text{stop}}$ | Verdict vs $25.4\text{ mm}$ line & **`FL/FR` $90\text{ mm}$ center / $98\text{ mm}$ edge offset** |
|---|---|---|---|---|---|---|
| **200 RPM** | 0.6 (dusty rubber) | 54.2 mm | **58.0 mm** | 65.7 mm | 131 ms | Overshoots line by 33 mm; drive wheels stay **32–40 mm inside** |
| **200 RPM** | 0.8 (clean PU) | 41.6 mm | **45.4 mm** | 53.1 mm | 98 ms | Safe margin: **45–53 mm** before axle hits line |
| **200 RPM** | 1.0 (clean soft rubber/PU) | 34.0 mm | **37.9 mm** | 45.6 mm | 78 ms | Safe; **52–60 mm** wheel margin (nose overhangs line by ~12.5 mm) |
| **200 RPM** | 1.2 (tacky silicone) | 29.0 mm | **32.9 mm** | 40.6 mm | 65 ms | Very safe; stops $\sim 7.5\text{ mm}$ past outer line edge |
| **300 RPM** | 0.6 (dusty) | 119.0 mm | **124.8 mm** | 136.3 mm | 196 ms | **FAILS / Unsafe** — exceeds $90\text{–}98\text{ mm}$ `FL/FR` offset by **27–35 mm**! |
| **300 RPM** | 1.0 (clean PU/silicone) | 73.7 mm | **79.5 mm** | 91.0 mm | 118 ms | **Tight/Marginal** — only **10.5–18.5 mm** axle margin on clean tires |
| **400 RPM** | 1.0 (clean PU/silicone) | 128.5 mm | **136.2 mm** | 151.6 mm | 157 ms | **Unsafe** without wheel encoders or pre-brake slowing |
| **500 RPM** | 1.0 (clean PU/silicone) | 198.3 mm | **208.0 mm** | 227.2 mm | 196 ms | **Self-ring-out risk** (exceeds robot length!) |

*(Coasting instead of active braking roughly triples $d_{\text{stop}}$—never coast on edge trigger.)*
*(Note on motor bench variance: generic JGB37-520 200 RPM motors typically list $1.8\text{–}2.5\text{ kg}\cdot\text{cm}$ stall torque and $1.2\text{–}1.65\text{ A}$ stall current `[DATASHEET]`, whereas higher-torque `giganepal.com` 32 kg·cm variants cited in `elec-bom-audit.md` can pull up to $\sim 15.75\text{ A}$ combined stall and weigh `220–320 g` each `[TO VERIFY]`. **Measure actual RPM, mass, and stall torque/current on bench before committing to 300 RPM!**)*

### 1.4 Motor Speed Recommendation
- **Recommended Primary Build:** **Keep 12 V 200 RPM high-torque geared motors (BOM)** for V1 competition reliability:
  - Stops in **33–58 mm** across $\mu = 0.6\text{–}1.2$ (safe **32–65 mm** margin ahead of drive axle given `chassis-mech.md`'s `90 mm` center / `98 mm` front-edge `FL/FR` offset!).
  - Higher gearbox reduction gives better pushing torque against heavy wedges and lower winding heat during stalled shoving matches.
  - 90° adjacent snap-turn finishes in **~201–252 ms**—fast enough to catch an opponent crossing 42–71 cm.
- **Conditional Upgrade (300 RPM):** Switch to 300 RPM *only if* (a) real bench test confirms $\ge 1.8\text{ kg}\cdot\text{cm}$ stall torque per motor, (b) tires are clean Shore 20A–30A silicone/PU ($\mu_s \ge 1.0$; note dusty wood at $\mu=0.6$ gives `124.8 mm` > `98 mm` offset!), (c) nose TCRT5000 stays $\ge 105\text{ mm}$ ahead of drive-wheel contact patch, and (d) `SEARCH` runs at 65–75% PWM duty (reserving 100% PWM for `PUSH_RAM` when opponent is confirmed inside).
- **Reject 400–500 RPM** for this open-loop V1 platform: stopping distance exceeds half a robot length to a full robot length on a 1 in line.

---

## 2. Start Protocol, Rule Ambiguity Plan & Wireless Hard-Disable

### 2.1 Questions to Verify with RAN (Kiran Khatri) `[TO VERIFY]`
Send one concise message before finalizing PCB/firmware:
1. **Start trigger:** Does Yantra X Autonomous Akhada use a **38 kHz IR Start Module** (JSumo MicroStart / Sony SIRC or Philips RC5), or **manual push-button + mandatory 5 s countdown** (traditional RAN Yantra format)? If IR, which protocol (Sony SIRC vs RC5), carrier (38 kHz), and referee remote button mapping?
2. **Start geometry (Sec 7.2 vs Diagram):** Confirm whether matches start on (a) **4 zones at 90° intervals / adjacent sides of an inscribed square**, (b) **center yellow square face-to-face**, or (c) **randomized round-to-round**. Also confirm initial **heading orientation** (facing center, facing opponent, or facing away/back-to-back).
3. **White-line out condition:** Does *touching* the white line count as out, or only **leaving the Dohyo / touching outside floor**? (Our FSM treats white line as immediate reverse trigger regardless.)
4. **Stop signal / Emergency halt:** Is a referee IR `STOP` command required during the round, or is the physical emergency power switch sufficient?

### 2.2 Dual-Mode Hardware Start Interface (Zero Re-Solder)
Build a single unified `START_CTRL` header on the main PCB supporting **both** protocols without firmware recompilation:

```text
                +-----------------------------+
  [IR Option]   | 3-pin JST-XH (5V/GND/SIG)   |---+
  JSumo         | (JSumo MicroStart OR        |   |
  MicroStart /  |  TSOP38238/VS1838B demod    |   |
  TSOP38238     |  with 3.3V divider if 5V)   |   +--> GPIO START_SIG (3.3V safe, 10k pull-down)
                +-----------------------------+   |
                                                  +--> Mode Select Jumper / DIP4:
  [Manual Opt.] | Momentary tactile button    |        LOW  = Manual Button + 5000 ms delay
  Start Button  | (active-LOW w/ 10k pull-up) |        HIGH = IR Module (auto-decode SIRC/RC5
                +-----------------------------+               OR latched digital HIGH from MicroStart)
```

- **Mode A — Manual Button + 5 s Countdown (`DIP4 = 0`):** Press recessed start button once $\rightarrow$ buzzer/LED blinks 1 Hz for **5,000 ms** (exact monotonic `esp_timer_get_time()`, *never* blocking `delay()` so edge sensors remain calibrated & `BENCH_DIAG` abort works) $\rightarrow$ rapid double-chirp at $t = 5.00\text{ s}$ $\rightarrow$ transition to `OPENING_GAMBIT`. *(Add 200 ms debounce + ignore spurious presses after match begins.)*
- **Mode B — External IR Start Module (`DIP4 = 1`):** Plug a **JSumo MicroStart** (supports Sony SIRC learned buttons, ~2 g, 3.3 V/5 V compatible, built-in Ready/Start/Noise LEDs `[DATASHEET]`) directly onto the 3-pin header. When `START_SIG` rises `HIGH`, execute the **mandatory 5,000 ms countdown** (check whether RAN expects 5 s *after* IR press or immediate start—make countdown duration `0 ms` or `5000 ms` selectable via a compile-time/config flag; default `5000 ms` for safety). On `START_SIG` falling `LOW` (referee `STOP`), immediately cut motors and enter `WAIT_START`.
- **Backup Raw IR Demod Option:** If RAN uses **Philips RC5** (38 kHz Manchester, e.g., RoboChallenge Ring-ID remotes) instead of Sony SIRC, a **VS1838B / TSOP38238** IR receiver on the same header feeds ESP32-S3 **RMT peripheral** to decode *both* RC5 and SIRC in software (keeping zero external module dependency!).
- **IR Interference Note:** Both VL53L0X (940 nm laser) and TCRT5000 (~950 nm IR LED) operate in the same near-IR band, though continuous unmodulated TCRT5000 rarely trips 38 kHz demodulators. Still, mount the IR start receiver **on the top deck facing up/back**, shielded from direct floor bounce and opponent laser hits.

### 2.3 Wi-Fi / BLE Hard-Disable Compliance (Sec 5.3.4)
Yantra X strictly bans **any remote control or wireless command link during a round**. ESP32-S3 ships with Wi-Fi and BLE radios on-chip; satisfy judge inspection with defense-in-depth:
1. **ESP-IDF / PlatformIO Build Config (`sdkconfig.defaults`):**
   - `CONFIG_BT_ENABLED=n` (strips Bluetooth/BLE controller & host stack completely at compile time `[DATASHEET]`).
   - Do **not** include `<WiFi.h>`, `esp_wifi.h`, `esp_now.h`, `BLEDevice.h`, or `BluetoothSerial.h` anywhere in source or libraries. Without any reference, the ESP-IDF linker strips the Wi-Fi driver from the binary `[DATASHEET]`.
   - Disable OTA/network components (`CONFIG_ESP_HTTP_CLIENT_ENABLE=n`, `CONFIG_LWIP_ENABLE=n` if pure ESP-IDF).
2. **Runtime Assertion (Arduino-ESP32 fallback):** If building under Arduino core, explicitly call `WiFi.mode(WIFI_OFF)` only? **No**—calling `WiFi.mode()` links the Wi-Fi library! Better: verify **zero Wi-Fi/BLE symbols** in the compiled `.elf` map (`nm firmware.elf | grep -E "esp_wifi|esp_bt|ble_"` returns empty) and include that build-log screenshot in the **Sec 13 Tech Doc**!
3. **Physical Transparency:** Espressif documents no eFuse to hard-cut the internal RF silicon rail `[DATASHEET]`. For absolute judge reassurance during inspection, use a **3D-printed snap-on copper-tape RF shield cap** over the ESP32-S3 PCB antenna (non-permanent, zero risk to board) or run `nm` verification on demand; never use external antennas.
4. **LED/USB Check:** Unplug USB before placing on the Dohyo; show a solid green "AUTONOMOUS / RADIO-OFF" status LED booted from Flash.

---

## 3. Opening Gambit Playbook (3-Bit DIP Switch Selectable)

Use a **3-position tactile DIP switch** (bits `SW2 SW1 SW0` = 8 combinations) read **once** during `WAIT_START` and locked at the end of the 5 s countdown. Keep the switch recessed inside the top deck so accidental bumps cannot change modes mid-match.

| DIP (`SW2..0`) | Gambit ID | Maneuver (after 5 s countdown) | Exact Timing / Motor Cmd (200 RPM baseline) | Target Start Geometry |
|---|---|---|---|---|
| `000` | `ADJ_LEFT_90` | Snap-turn **90° Left** in place, pause-scan 15 ms, immediately hand off to `TRACK_AND_ALIGN` if hit $\le 110\text{ cm}$ | L: `-90%`, R: `+90%` for **250 ms** (`W_t=188 mm`; exit early on `FL`/`FC` ToF hit!) | Sec 7.2 text start: opponent on our **left** adjacent side |
| `001` | `ADJ_RIGHT_90` | Snap-turn **90° Right** in place, early-exit on `FC`/`FR` ToF hit | L: `+90%`, R: `-90%` for **250 ms** (`W_t=188 mm`) | Sec 7.2 text start: opponent on our **right** adjacent side |
| `010` | `CENTER_PROBE` | Guarded straight burst toward center at 70% PWM to reach the inner Dohyo first & win tie-breaker positioning | L: `+70%`, R: `+70%` for **350 ms** ($\sim 18\text{ cm}$), early-exit on hit $\le 100\text{ cm}$ | Diagram yellow center square / face-to-face start |
| `011` | `ARC_FLANK_L` | Curved **left-side flank sweep** around center, turning head toward opponent's side *(no front early-exit)* | L: `-50%`, R: `+100%` cut (`140 ms`) → L: `+35%`, R: `+95%` arc (`280 ms`) → snap right `150 ms` (`+95%/-95%`) | Face-to-face vs heavy straight wedge / slow tracker |
| `100` | `ARC_FLANK_R` | Curved **right-side flank sweep** around center, turning head toward opponent's side *(no front early-exit)* | L: `+100%`, R: `-50%` cut (`140 ms`) → L: `+95%`, R: `+35%` arc (`280 ms`) → snap left `150 ms` (`-95%/+95%`) | Face-to-face vs opponent favoring left turn/charge |
| `101` | `MATADOR_COUNTER` | **Delayed dodge / sidestep**: brief curved reverse-left or lateral pivot to let a blind full-speed rusher whiff past, then snap back inward | L: `-80%`, R: `-20%` for **280 ms** ($\sim 10\text{ cm}$ curve back, `v_avg = 50%`), then spin right **200 ms** to track their flank | Fast blind chargers ("Bullet" bots) with slow edge recovery |
| `110` *(default)* | `AUTO_SCAN` | **Fail-safe geometry-agnostic start**: immediate simultaneous read of all 5x VL53L0X (`-65°..+65°`); snap toward closest valid hit $\le 110\text{ cm}$; if blind, execute `360°` fast scan alternating bias | Scan-first (`0–60 ms`), then pivot toward bearing | Unknown/ambiguous start geometry or Round 1 blind scouting |
| `111` | `BENCH_DIAG` | **Motors HARD-DISABLED**; streams CSV of all 5 ToF, 6 TCRT raw/calibrated states, battery V, DIP state over USB-Serial @ 115200 | PWM forced `0`, `R_EN/L_EN = LOW` | Pit inspection, ambient IR calibration, Sec 13 Tech Doc demo |

*(Early-exit rule for ALL gambits `000`–`101`: Any **edge-sensor trigger** immediately aborts the gambit to `EDGE_ESCAPE`. For `000`–`100`, any **confirmed center ToF hit $\le 100\text{ cm}$** after the first `60 ms` blind-guard aborts directly into `TRACK_AND_ALIGN` / `PUSH_RAM` so we never spin past a target right in front of us!)*

### 3.1 Best-of-3 Adaptation Matrix (Round-to-Round Playbook)
Observe the opponent's **first 0.5 s** in Round 1 and **flip the DIP switch between rounds** (`[RULEBOOK]` check: confirm no rule forbids changing pre-round autonomous mode while bot is off/between rounds):

| Opponent Archetype Observed in R1 | Counter for R2 | If Opponent Adapts in R3 |
|---|---|---|
| **Blind Straight Charger ("Bullet")** — rushes full speed across Dohyo | Pick **`MATADOR_COUNTER` (`101`)** or **`ARC_FLANK_L/R` (`011`/`100`)**; let them fly past toward the line, then T-bone their side | If they slow down into a probe, flip back to **`CENTER_PROBE` (`010`)** to seize center first |
| **Static Spinner / Slow Searcher** — rotates in place looking for us | Pick **`CENTER_PROBE` (`010`)** or direct **`ADJ_LEFT/RIGHT_90` (`000`/`001`)** to close distance fast before they lock on | Mix `ARC_FLANK_L` / `ARC_FLANK_R` so they lose track during their spin phase |
| **Fast Flanker (Always arcs our right)** | Mirror with **`ADJ_RIGHT_90` (`001`)** or **`ARC_FLANK_L` (`011`)** to present our front wedge straight into their arc | Alternate direction (`000` vs `001`) unpredictably |
| **Heavy Low-Wedge Pusher (wins frontal stall)** | **Avoid head-on collision!** Run **`ARC_FLANK_L/R` (`011`/`100`)** to strike their rear/side wheel, relying on shorter `STALL_DEADLOCK_BREAK` (`1.4 s`) | Play **tie-breaker center discipline** (Sec 8.1): hold inner ring, dodge late pushes |
| **Erratic / Uncalibrated Edge Bot** — nearly rings itself out | Pick **`MATADOR_COUNTER` (`101`)**; keep center radius and force them to chase near the white line | Stay conservative on `EDGE_ESCAPE` reverse margin (`220 ms`) |

---

## 4. Deterministic Priority Finite State Machine (FSM)

### 4.1 Priority Hierarchy (`P0` Always Preempts Lower States)
1. **P0 — `SAFETY_STOP`** (Hardware Kill / IR `STOP` / Watchdog Reset) $\rightarrow$ Motors OFF immediately.
2. **P1 — `EDGE_ESCAPE`** (Front/side TCRT5000 white-line hit with *no* close opponent pressing front) $\rightarrow$ Active brake + reverse + spin inward.
3. **P2 — `UNDER_PUSH_ESCAPE`** (Rear TCRT5000 `BL`/`BR` white-line hit **AND** opponent detected front-close $\le 18\text{ cm}$ or saturated) $\rightarrow$ **DO NOT reverse off the cliff!** Execute asymmetric pivot-juke/side-peel to escape the push off the opponent's wedge.
4. **P3 — `STALL_DEADLOCK_BREAK`** (Sustained `PUSH_RAM` for $\ge 1.4\text{ s}$ with no ring-out and flat distance/no edge progress, avoiding the 20 s immobilization fault!) $\rightarrow$ Quick curved snap-back + 50°–65° angle cut + re-engage flank.
5. **P4 — `WAIT_START`** (Boot calibration + 5 s countdown + DIP read).
6. **P5 — `OPENING_GAMBIT`** (One-shot pre-selected routine, preemptible by P0–P2 or early ToF lock).
7. **P6 — `PUSH_RAM`** (Confirmed center opponent $\le 30\text{ cm}$ or saturated close-range!).
8. **P7 — `TRACK_AND_ALIGN`** (Valid gated opponent hit on any ToF sensor $3\text{–}120\text{ cm}$).
9. **P8 — `SEARCH`** (No valid target; center-biased spin/step pattern, tightening inward after $t = 90\text{ s}$ for tie-breaker!).

### 4.2 Mermaid State Diagram
```mermaid
stateDiagram-v2
    [*] --> WAIT_START : "Power ON / Boot Calibration"
    WAIT_START --> BENCH_DIAG : "DIP == 111"
    WAIT_START --> OPENING_GAMBIT : "Start Trig + 5000 ms Done"

    OPENING_GAMBIT --> EDGE_ESCAPE : "P1: Any Front/Side Edge Hit"
    OPENING_GAMBIT --> UNDER_PUSH_ESCAPE : "P2: Rear Edge + Front Target <= 18cm"
    OPENING_GAMBIT --> TRACK_AND_ALIGN : "Early Target Lock <= 100cm"
    OPENING_GAMBIT --> SEARCH : "Gambit Timer Expired"

    SEARCH --> EDGE_ESCAPE : "P1: Edge Hit"
    SEARCH --> UNDER_PUSH_ESCAPE : "P2: Rear Edge + Front Target"
    SEARCH --> TRACK_AND_ALIGN : "Valid Gated Target (3..120cm)"

    TRACK_AND_ALIGN --> EDGE_ESCAPE : "P1: Edge Hit"
    TRACK_AND_ALIGN --> UNDER_PUSH_ESCAPE : "P2: Rear Edge + Front Target"
    TRACK_AND_ALIGN --> PUSH_RAM : "Centered & Range <= 30cm or Sat"
    TRACK_AND_ALIGN --> SEARCH : "Target Lost > 250ms"

    PUSH_RAM --> EDGE_ESCAPE : "P1: Front Edge Hit (No Rear Trap)"
    PUSH_RAM --> UNDER_PUSH_ESCAPE : "P2: Rear Edge + Front <= 18cm"
    PUSH_RAM --> STALL_DEADLOCK_BREAK : "Stall >= 1400ms (No Edge Win)"
    PUSH_RAM --> TRACK_AND_ALIGN : "Target Drifts Off-Center > 150ms"

    STALL_DEADLOCK_BREAK --> EDGE_ESCAPE : "P1: Edge Hit"
    STALL_DEADLOCK_BREAK --> TRACK_AND_ALIGN : "Break Done & Target Acquired"
    STALL_DEADLOCK_BREAK --> SEARCH : "Break Done & No Target"

    EDGE_ESCAPE --> UNDER_PUSH_ESCAPE : "P2: Rear Edge Hit While Reversing!"
    EDGE_ESCAPE --> SEARCH : "Escape Timer Done (Target Gate Tightened)"

    UNDER_PUSH_ESCAPE --> EDGE_ESCAPE : "Front Edge Hit After Peel"
    UNDER_PUSH_ESCAPE --> TRACK_AND_ALIGN : "Peel Done & Opponent Side Exposed"
    UNDER_PUSH_ESCAPE --> SEARCH : "Peel Done & Clear"

    OPENING_GAMBIT --> WAIT_START : "IR STOP Signal"
    SEARCH --> WAIT_START : "IR STOP Signal"
    TRACK_AND_ALIGN --> WAIT_START : "IR STOP Signal"
    PUSH_RAM --> WAIT_START : "IR STOP Signal"
    EDGE_ESCAPE --> WAIT_START : "IR STOP Signal"
    UNDER_PUSH_ESCAPE --> WAIT_START : "IR STOP Signal"
    STALL_DEADLOCK_BREAK --> WAIT_START : "IR STOP Signal"
```

### 4.3 Detailed Transition & Action Table (Wave-3 Tuned Parameters @ 200 RPM)
*(Synced verbatim with `firmware/include/config_tuning.h` and `firmware/include/fsm_core.h`; verified across 100-trial Python MC & compiled C++ HIL suites, see §6.1.)*

| State | Entry Condition | Motor Output / Action (L, R PWM%) | Exit Condition & Duration | Next State |
|---|---|---|---|---|
| `WAIT_START` | Boot or IR `STOP` | `(0, 0)` active brake off (`EN=LOW`), calibrate 6× TCRT5000 (50 samples), assign VL53L0X I2C `0x30..0x34`, read 3-bit DIP | `START_SIG` active $\rightarrow$ wait **5000 ms** (`DIP=111` $\rightarrow$ `BENCH_DIAG`) | `OPENING_GAMBIT` |
| `OPENING_GAMBIT` | Countdown elapsed | Per Section 3 table (`ARC_FLANK_L/R` uses `140 ms` cut + `280 ms` arc + `150 ms` snap, no front early-exit) | Gambit timer done (`250–570 ms`) OR early ToF hit $\le 100\text{ cm}$ after `60 ms` (`000–010`, `101` Phase 2) OR edge hit | `TRACK_AND_ALIGN` / `SEARCH` / `EDGE_ESCAPE` |
| `SEARCH` | No valid target | Alternate sweep **+ spin** biased by `last_seen_side` (`+55%, -55%` for `450 ms`, then step forward `+55%, +55%` for `250 ms` toward center). **Tie-breaker mode ($t > 90\text{ s}$):** `500 ms` spin / `120 ms` step + `150 ms` post-edge inward reclaim bias! | Valid gated ToF hit ($3\text{–}120\text{ cm}$, or `<= 85 cm` for 600 ms post-edge) | `TRACK_AND_ALIGN` |
| `TRACK_AND_ALIGN` | Valid ToF target | Proportional steering on weighted bearing angle $\theta_{\text{err}}$ from 5× ToF: `u_turn = clamp(theta_err_rad * KP_STEER_RAD * 125, ±85%)` with **`KP_STEER_RAD = 0.617` rad⁻¹**. Forward base **`90%`** (`|err| < 15°`), **`55%`** (`15°–32°`), or anti-orbit **`12%`** (`|err| > 32°`, `ALIGN_THROTTLE_PCT = 12`). | Centered (`FC` active OR `|bearing| <= 35°`) & `d <= 30 cm` or **saturated** (`<30 mm` flag) $\rightarrow$ `PUSH_RAM`; lost `> 250 ms` $\rightarrow$ `SEARCH` | `PUSH_RAM` / `SEARCH` |
| `PUSH_RAM` | Target centered close | **Traction-managed full drive:** ramp `+85% -> +100%` over `80 ms` (anti-wheelspin!), apply steering trim (`±35%`) to keep opponent pinned on front wedge centerline | Front edge hit (no rear hit) $\rightarrow$ `EDGE_ESCAPE`; rear hit + front $\le 18\text{ cm}$ $\rightarrow$ `UNDER_PUSH_ESCAPE`; flat push `>= 1400 ms` (`STALL_TRIGGER_MS`, reset if `v_fwd > 140 mm/s` or `|Δd| >= 40 mm`) $\rightarrow$ `STALL_DEADLOCK_BREAK`; lost `> 150 ms` $\rightarrow$ `TRACK_AND_ALIGN` | `EDGE_ESCAPE` / `UNDER_PUSH_ESCAPE` / `STALL_DEADLOCK_BREAK` |
| `EDGE_ESCAPE` | **Any** `FL`, `FR`, `ML`, `MR` white line (debounced 3 ms) | **Phase 1 (Brake):** `(0, 0)` with `EN=HIGH` active short-brake for **60 ms**.<br>**Phase 2 (Retreat):** Reverse away from triggered side (`-80%, -80%` for **200 ms** on `FL+FR`; curved retreat `-85%, -55%` if only `FL` hit; `-55%, -85%` if only `FR` hit).<br>**Phase 3 (Turn-in):** Spin **110°–140°** away from line (**350 ms** nominal, `EDGE_SPIN_MS = 350`).<br>**Special case `BL`/`BR` alone (no front opponent):** burst **forward** `+85%, +85%` for **180 ms** (`REAR_SURGE_MS`). | Phases done (`610 ms` front escape); **set `post_edge_gate_timer = 600 ms`** (caps ToF range to `85 cm` to ignore spectators!). Rear hit mid-reverse $\rightarrow$ **immediately jump to `UNDER_PUSH_ESCAPE`!** | `SEARCH` |
| `UNDER_PUSH_ESCAPE` | `BL` or `BR` white line **AND** (`FC`/`FL`/`FR` $\le 18\text{ cm}$ OR saturated) | **Anti-Suicide Peel Maneuver:** Opponent is physically pushing us backward onto the cliff!<br>1. **DO NOT REVERSE.**<br>2. **Phase 1 (Pivot-Juke, `130 ms`, `UNDER_PUSH_PEEL_MS`):** Drive **`+100%, -15%`** (or `-15%, +100%`) away from triggered rear corner / toward freer ToF side. **`ML`/`MR` side-edge preemption is blocked during Phase 1** so `EDGE_ESCAPE` never brakes mid-peel! *(Consecutive trigger within `1.5 s` widens Phase 1 by `+100 ms`.)*<br>3. **Phase 2 (Arc-Break Forward, `270 ms`, `UNDER_PUSH_ARC_MS`):** **`+100%, +50%`** (or `+50%, +100%`) tangential slide past opponent's flank! | `400 ms` nominal total; immediately checks `FL`/`FR` in Phase 2 | `TRACK_AND_ALIGN` / `SEARCH` |
| `STALL_DEADLOCK_BREAK` | `PUSH_RAM` active $\ge 1400\text{ ms}$ with `|d_change| < 4 cm` (`STALL_DELTA_MM = 40`) | Breaks stalemate & prevents **20 s immobilization technical fault**:<br>1. **Curved Snap-Back (`140 ms`, `STALL_BACK_MS`):** `-95%, -35%` (or `-35%, -95%`) off their wedge centerline.<br>2. **Cut Angle (`160 ms`, `STALL_CUT_MS`):** Spin `±95%` toward freer side (`SL`/`SR` ToF compare; alternate L/R on tie!).<br>3. **Short Flank Surge (`220 ms`, `STALL_SURGE_MS`):** `+100%, +65%` (or `+65%, +100%`) to strike side corner! | `520 ms` elapsed (aborts immediately on any edge hit) | `TRACK_AND_ALIGN` / `SEARCH` |

### 4.4 Edge-Sensor Corner Mapping (6× Active TCRT5000 — 6× Lean / 10× Spares BOM)
Do **not** mount all 10–15 TCRT5000s (wastes GPIO, adds IR floor-scatter & power draw, clutters wiring). Mount **6× active TCRT5000** recessed inside black matte light-blocking skirts with **lens at `5–7 mm`** above the Dohyo and **black skirt clearance `3.0–3.5 mm`** (`[ESTIMATED]`, aligned with `chassis-mech.md`):

```text
          FRONT (Passive Plow / Wedge Edge)
     [FL]--------------------------------[FR]    <- FL, FR center 90 mm ahead of axle
      |                                    |        (98 mm front edge ahead of axle x=60)
     [ML]         (Top Deck /              [MR]  <- ML, MR mid-side sensors (prevent side-push ring-out!)
      |            MCU / LiPo)             |
      |   (L-Wheel)            (R-Wheel)   |
     [BL]--------------------------------[BR]    <- BL, BR rear corners (rear cliff & UNDER_PUSH_ESCAPE!)
          REAR
```
- **Remaining TCRT5000 Spares:** 4× spare modules in the Spares BOM (pre-soldered quick-swap); allocate any extra units to a **Drishti** line-follower/maze array.
- **Mapping rules:**
  - `FL` & `FR` both LOW(white) $\rightarrow$ straight-on approach $\rightarrow$ straight reverse + 135° spin.
  - `FL` only $\rightarrow$ left-front corner hit $\rightarrow$ spin **RIGHT** (away from white line).
  - `FR` only $\rightarrow$ right-front corner hit $\rightarrow$ spin **LEFT**.
  - `ML` only $\rightarrow$ pushed sideways toward left edge $\rightarrow$ hard arc-right forward (`+100%, +40%`, `220 ms`).
  - `MR` only $\rightarrow$ pushed sideways toward right edge $\rightarrow$ hard arc-left forward (`+40%, +100%`, `220 ms`).
  - `BL` / `BR` alone (no close front target) $\rightarrow$ forward surge (`+85%, +85%`, `180 ms`).
  - `BL` / `BR` + close front target ($\le 18\text{ cm}$ / saturated) $\rightarrow$ `UNDER_PUSH_ESCAPE`!

### 4.5 Ambient-Light Boot Calibration & Anti-False-Trigger Debouncing
Power all 6× TCRT5000 modules from **`3.3 V`** (aligned with `elec-bom-audit.md` — **eliminates any 5 V `AO`/`DO` overvoltage hazard** on ESP32-S3 GPIOs; verify IR emitter LED brightness/range with onboard current-limiting resistor at 3.3 V on bench!). Use the **analog (`AO`) output** (not the noisy comparator pot `DO`!) connected to ESP32-S3 **ADC1** (safe with zero Wi-Fi/ADC2 conflict):
1. **Boot Calibration (`WAIT_START`):** While stationary on the black Dohyo interior, take `N = 50` samples per channel (50 ms total), discard min/max outliers, compute `black_mean[i]` and `black_std[i]`.
2. **Adaptive Threshold:** Set `thresh_white[i] = clamp(black_mean[i] - delta_trig, min_safe, max_safe)` *(or `+ delta_trig` depending on module polarity—verify whether white reads lower voltage [typical phototransistor pull-down] on your exact TCRT5000 board!)*. Recommended trigger offset: **30–40% of typical black-to-white swing**, with hysteresis `hyst = 8%` to prevent chatter on painted wood grain/scratches.
   - *Tip:* If possible during pit testing, also record one white-line reading once and store `delta_swing` in NVS flash; fall back to conservative percentage offset if only black boot calibration ran.
3. **Fault / Ambient Saturation Check:** If `black_mean[i]` saturates near rail (venue spotlights/sunlight leaking under skirt), blink **RED fault LED** 5 Hz during `WAIT_START` so the pit team adjusts skirt height before the match!
4. **Software Debounce (3-of-3 @ 1 kHz):** An edge sensor transitions to `WHITE` only after **3 consecutive 1 ms polls** cross `thresh_white[i]` (adds only **2–3 ms** latency, completely eliminates paint flecks, chalk dust, and motor EMI spikes!). Returning from `WHITE` to `BLACK` requires **5 consecutive** black readings (5 ms hysteresis).

---

## 5. Sensor Fusion, Filtering & Dual-Core ESP32-S3 Architecture

### 5.1 Sensor Topology Recommendation: 5× VL53L0X + 0 Active HC-SR04
**Recommended Primary Combat Array (`[CALCULATED]`):**

| Sensor Group | Active Count | Placement Angles (from nose `0°`) | Mode / Timing | Why |
|---|---|---|---|---|
| **VL53L0X (ToF)** | **5** (all BOM units!) | **`[-65°, -26°, 0°, +26°, +65°]`** *(alt. tight zero-gap: `[-50°, -25°, 0°, +25°, +50°]`)* | High-Speed mode (**20 ms** timing budget), continuous back-to-back, I2C **`100 kHz`** (shared w/ `PCF8574`), unique addresses `0x30..0x34` via `XSHUT` | Narrow 25° laser FoV `[DATASHEET]`, zero acoustic crosstalk, unaffected by opponent paint color, 50 Hz per-sensor update (~20 ms) |
| **TCRT5000 (IR Edge)** | **6** (of 15 BOM) | `FL, FR, ML, MR, BL, BR` | Analog `AO` on ADC1, 1 kHz poll, 3 ms debounce | Ultra-low latency boundary detection + side-push & rear-cliff protection |
| **HC-SR04 (Ultrasonic)** | **0 active** *(1 optional rear)* | Dropped from primary loop (5× saved as **Drishti** / lab spares!) | *If 1 rear added:* 60 ms ping max (`5V->3.3V` ECHO divider required!) | **5× HC-SR04 rejected** due to acoustic crosstalk + 60 ms cycle `[DATASHEET]` |

**Why Drop 5× HC-SR04 from Active Sumo Combat?**
- Datasheet minimum cycle is **60 ms per ping** `[DATASHEET]` to avoid late wall/audience echoes. Sequential firing across 5 sensors = **300 ms** full scan cycle! At 200 RPM (`0.733 m/s`), the robot travels **22.0 cm blind** between scans (at 300 RPM: **33.0 cm blind**).
- Simultaneous firing causes severe **40 kHz crosstalk** between adjacent sensors.
- Wide **15°–30°** acoustic cone + side lobes reflect off judges' legs and angled opponent wedges unpredictably.
- *Exception:* If field testing shows a blind-spot weakness from **directly behind**, mount at most **1× rear-facing HC-SR04** (180°) with a `12 ms` timeout cap (`~200 cm` max) strictly for *rear ambush warning* — never put ultrasonic in the front pursuit loop!

### 5.2 Blind-Spot Geometry Analysis (5× VL53L0X, FoV = 25°, Half-Angle = 12.5°)
Exact trigonometric gap chord width $w = 2 r \sin(\Delta\theta_{\text{gap}} / 2)$ (`[CALCULATED]`):

| Config | Angles | Outer Span | Gap Between Adjacent Cones | Gap Width @ 30 cm | Gap Width @ 50 cm | Gap Width @ 80 cm | Verdict vs ~18–25 cm Opponent |
|---|---|---|---|---|---|---|---|
| **Recommended (`Balanced`)** | `[-65°, -26°, 0°, +26°, +65°]` | **`155°`** (`-77.5°..+77.5°`) | `1°` (`0°↔±26°`), `14°` (`±26°↔±65°`) | 0.5 cm / **7.3 cm** | 0.9 cm / **12.2 cm** | 1.4 cm / **19.5 cm** | Best balance: virtually solid front + wide flank sightlines! |
| **Alt. (`Tight Zero-Gap`)** | `[-50°, -25°, 0°, +25°, +50°]` | `125°` (`-62.5°..+62.5°`) | **`0°`** everywhere | **0 cm** | **0 cm** | **0 cm** | Zero gaps, narrower side sight (use if opponents never flank wide) |
| **Rejected (`Wide Flank`)** | `[-75°, -30°, 0°, +30°, +75°]` | `175°` | `5°` front, `20°` flank | 2.6 cm / 10.4 cm | 4.4 cm / 17.4 cm | 7.0 cm / **27.8 cm** | Flank gap exceeds opponent width at 80 cm! |

*(Physical spacing note: recess every VL53L0X **20–30 mm back** from the outer bumper surface inside **black matte 3D-printed baffle tubes**. Why? Per ST datasheet, VL53L0X has a **30 mm minimum reliable range** below which SPAD optical saturation corrupts readings `[DATASHEET]`. A 25–30 mm recess keeps an opponent pressed flush against our wedge inside the valid linear zone while eliminating sensor-to-sensor optical crosstalk! Ensure tunnel opening exceeds the 25° cone so walls don't self-reflect.)*

### 5.3 Opponent-Range Confidence Gating & Filtering (Anti-Spectator Filter)
Because the Dohyo sits elevated ($30\text{ cm}$) with **no wall**, an outward-facing ToF sensor can catch judges, tripods, or spectators standing $120\text{–}190\text{ cm}$ away and trigger a fatal charge off the ring! Apply a **5-stage gating pipeline** per sensor on Core 0:
1. **VL53L0X `RangeStatus` & Saturation Cure:**
   - If hardware flags **phase/min-range/SPAD saturation** *while* previous valid sample was `< 150 mm` (or `raw < 30 mm` with strong signal rate), **map distance = `0 mm` (CONTACT!)** — never discard as "no target"! `[DATASHEET]`
   - Discard `RangeStatus == Signal Fail` / `Sigma Fail` / `Out of Bounds (> 1900 mm)` (treat as `NO_TARGET`).
2. **Median-of-3 Temporal Filter (Valid-Only):** Computes the median across valid readings only, eliminating single-frame glint outliers without adding a `60 ms` spin-acquisition blind lag (Stage-4 2-hit persistence handles residual single-frame glints).
3. **Dynamic Ring-Diameter Confidence Gate ($D_{\max}$):**
   - Standard `SEARCH` / `TRACK_AND_ALIGN`: **`R_max = 120 cm`** (strictly $< 152.4\text{ cm}$ Dohyo diameter — ignores edge crowds!).
   - Post-`EDGE_ESCAPE` (`600 ms` window while turning near perimeter facing outward): tighten to **`R_max = 85 cm`**.
   - During `PUSH_RAM` / `UNDER_PUSH_ESCAPE` front-trap check: **`R_close <= 18 cm`**.
4. **Persistence Gate (Anti-Ghost):** Require **2 consecutive valid hits** within `60 ms` to transition from `SEARCH` $\rightarrow$ `TRACK_AND_ALIGN` (prevents chasing a single flying spark/hand flash).
5. **Weighted Bearing Fusion:** Compute continuous target heading $\theta_{\text{target}}$ as inverse-distance weighted average of all gated active ToF sensors:
   $$\theta_{\text{target}} = \frac{\sum_{i \in \text{valid}} w_i \cdot \alpha_i}{\sum_{i \in \text{valid}} w_i}, \quad w_i = \frac{1}{\max(d_i,\, 5\text{ cm})}$$

### 5.4 Multi-Sensor `XSHUT` Initialization & I2C Bus Recovery
All 5× VL53L0X share hardcoded default I2C address **`0x29`** `[DATASHEET]`:
1. Drive all 5 `XSHUT` pins `LOW` for `10 ms` (full hardware shutdown).
2. Sequentially pull `XSHUT[i]` `HIGH`, wait `5 ms`, initialize at `0x29`, call `setAddress(0x30 + i)`, configure `setMeasurementTimingBudget(20000)` (`20 ms` high-speed mode), start `startContinuous(0)` back-to-back!
3. Run shared I2C at **`100 kHz` (`I2C_CLOCK_HZ = 100000`)** to stay strictly inside the standard `PCF8574` ceiling *(keep pull-ups `2.2–4.7 kΩ` to `3.3 V`; verify onboard breakout pull-ups don't pull down too hard when 5 modules sit in parallel — `10 kΩ × 5 = 2.0 kΩ` parallel is right at the ideal floor, so leave carrier `R_SDA`/`R_SCL` DNP if already `≤ 2.2 kΩ`)*. Switch to `400 kHz` only if upgrading to `MCP23008`/`TCA9534`.
4. **Runtime Bus-Hang Recovery:** If any sensor throws NACK or times out $> 80\text{ ms}$, execute 9-clock manual SCL toggle recovery + `XSHUT` full re-init sequence for the hung channel without halting Core 1 `EDGE_ESCAPE`!

### 5.5 Dual-Core ESP32-S3 (N16R8) FreeRTOS Architecture
> **N16R8 Pin-Safety & I2C Expander Notice (`[DATASHEET]` / synced w/ `elec-bom-audit.md`):**
> - **ESP32-S3-N16R8 uses Octal PSRAM/Flash** — **GPIOs `33–37` are RESERVED and MUST NOT be used** (`35–37` internal octal lines; `33–34` avoided for PSRAM/variant safety per `elec-bom-audit.md`). Avoid strapping pins `0, 3, 45, 46` for sensor/motor outputs, and keep all 6× TCRT5000 analog `AO` lines on **ADC1 (`GPIO 1–10`)**.
> - **I2C GPIO Expander (`PCF8574`, addr `0x20`) & Buzzer:** Because DevKitC-1 on N16R8 has **0 spare non-forbidden GPIO pins left** after 6× ADC1 + 5× `XSHUT` + I2C + `START_SIG` + 4× BTS7960 PWM/EN + buzzer (`GPIO 47`) + USB/UART, put the **4-bit DIP switch (`SW2..0` + `DIP4`)** on a **`PCF8574` (`0x20`) sharing the I2C bus (`GPIO 9/10`)**. *(Note: standard `PCF8574` is rated **100 kHz max** — either run the shared I2C bus at `100 kHz` or swap to a `400 kHz`-rated expander such as `MCP23008` / `TCA9534`.)* Drive the **active piezo buzzer** directly from **`GPIO 47`** per the canonical pinout in `elec-bom-audit.md`.
> - **BTS7960 Logic Level Check:** Per `elec-bom-audit.md`, buffer `3.3 V` PWM/EN through **`74HCT244` (or level shifter)** so BTS7960 onboard `74HC244` reliably sees `HIGH` (`V_IH`). Exact GPIO table stays canonical in `elec-bom-audit.md`.

```text
+---------------------------------- ESP32-S3 (N16R8) ----------------------------------+
|  CORE 0: Sensor & Housekeeping (No motor PWM)     CORE 1: Deterministic Control      |
|  ----------------------------------------------   ---------------------------------  |
|  [TCRT_Task]   Prio 5 | 1000 Hz (1 ms tick)       [FSM_Motor_Task] Prio 5 | 200 Hz   |
|    - Read 6x ADC1 (FL,FR,ML,MR,BL,BR)               (5 ms deterministic tick)        |
|    - Apply boot calibration + 3-of-3 debounce     - Atomic read EdgeSnapshot &       |
|    - Push atomic EdgeSnapshot -> Core 1             ToFSnapshot (portENTER_CRITICAL) |
|    - ALSO sets direct volatile edge_trip_flag!    - Execute Priority FSM (P0 -> P8)  |
|                                                   - Asymmetric slew-rate PWM ramp:   |
|  [ToF_Task]    Prio 4 | ~50 Hz / 20 ms cycle        Accel max +12%/5ms (anti-spin)   |
|    - I2C 100 kHz poll 5x VL53L0X (0x30..0x34)       Brake/reverse instant (0 ramp!)  |
|    - Saturation->0mm, Median-of-3, Range gate     - Battery-V compensation (optional)|
|    - Auto I2C 9-clk + XSHUT recovery on NACK      - Feed esp_task_wdt (500 ms WDT)   |
|                                                   - Drive BTS7960 LEDC PWM @ 20 kHz  |
|  [Start_LED_Task] Prio 2 | 20 Hz                                                     |
|    - Debounce START_SIG (button or IR module)     Shared Lock-Free Memory:           |
|    - Status LEDs, buzzer, 5s monotonic timer      - volatile EdgeSnapshot            |
|    - [Diag_Task] active ONLY when DIP == 111      - volatile ToFSnapshot             |
+--------------------------------------------------------------------------------------+
```
*(Why 20 kHz LEDC PWM? Above human audible whine, smooth current ripple in brushed DC windings, well within BTS7960 max switching rate ~25 kHz `[DATASHEET]`!)*

---

## 6. Verification, Match-Day Adaptation & Drishti Reusability

### 6.1 Simulation & Wave-3 Compiled C++ HIL Verification (`sim/sim_akhada.py`, `firmware/test/hil_cli.cpp`)
Both the headless Python reference FSM (`sim/sim_akhada.py --trials 100 --seed 42`, `39.30 s`) and the **compiled C++17 production FSM bridge** (`sim/sim_akhada.py --cpp-hil --trials 100 --seed 42`, `103.22 s`, driving `sumo::SumoFSM` + `ToFFilter` directly via `firmware/test/hil_cli.cpp`) pass **5/5 acceptance gates**:

| Acceptance Gate | Target | Python MC (`mc-report.md`) | Compiled C++ HIL (`--cpp-hil`) | Status |
|---|---|---|---|---|
| **(a) Self-Ring-Out** (`mu ∈ {0.6, 0.8, 1.0, 1.2}` @ 12.6 V) | `0 / 100` each | `0 / 100` each (min rim `+8.87 cm`) | `0 / 100` each | **PASS** |
| **(b) Anti-Spectator** (static targets `130–180 cm`) | `0 / 100` | `0 / 100` (`0` false charges) | `0 / 100` (`0` false charges) | **PASS** |
| **(c) Opening Matchability** (5 archetypes, `center` & `adj90`, ±15° jitter) | `≥ 70.0%` | min `71.0%` / mean `91.2%` | min `71.0%` / mean `90.0%` | **PASS** |
| **(d) Rear-Cliff Survival** (`UNDER_PUSH_ESCAPE` vs `Heavy_Wedge_Pusher`) | `≥ 40.0%` | `74.0%` vs `0.0%` baseline | `63.0%` vs `0.0%` baseline | **PASS** |
| **(e) Stall Timeout Safety** (unrecovered lock `> 3.0 s`) | `0` | `0` (max lock `1400 ms`) | `0` violations | **PASS** |

- **Host C++17 Unit Tests (`firmware/test/test_fsm.cpp`):** `17 passed, 0 failed` under `g++ -std=c++17 -Wall -Wextra -Werror`, plus compile checks for all 3 `EVENT_PROFILE` builds (`1, 2, 3`) and `0` wireless header includes across `firmware/`.
- **Why Tuning Worked (`sim/mc-report.md` §5.4):** (1) `140 ms` `ARC_FLANK_L/R` cut beats the `13.6 cm` center bumper gap; (2) `12%` anti-orbit throttle when `|bearing| > 32°` snaps `FC` onto close targets; (3) blocking `ML/MR` preemption during Phase-1 `130 ms` `UNDER_PUSH_ESCAPE` raised rear-cliff survival from `0.0%` naive reverse to `63.0%` (C++ HIL) / `74.0%` (Python MC); (4) valid-only Median-of-3 removed `60 ms` spin-acquisition lag while keeping `0` spectator false charges.

### 6.2 Match-Day Pit Checklist (Quick Turnaround Between Rounds)
1. **LiPo Check:** Rest voltage $12.3\text{–}12.6\text{ V}$ (freshly charged pack for elimination rounds; swap at $< 11.4\text{ V}$ resting to preserve punch & stopping consistency).
2. **Tire Prep:** Wipe wheels with lint-free cloth + mild isopropyl alcohol (or tape roll) right before stepping to the ring — **clean rubber/PU vs dusty painted wood swings $\mu$ from `0.6` to `1.0+`, cutting stopping distance by 35%!**
3. **Venue Ambient IR Boot Test:** Put bot on actual Dohyo in `BENCH_DIAG` (`111`), confirm all 6 TCRT5000 black/white margins clear threshold cleanly under hall spotlights, and verify VL53L0X sees no phantom hits $< 120\text{ cm}$ when ring is empty.
4. **Pre-Round DIP Checklist (Callout Card):** Verify start geometry $\rightarrow$ flip `SW2..0` $\rightarrow$ confirm `START_SIG` mode (`DIP4`) $\rightarrow$ dry-check emergency power switch reachability $\rightarrow$ verify unplugged USB & solid green Radio-Off LED.

### 6.3 Reusability for **Drishti** Robotics Event (`firmware/include/bsp_hal.h`)
Public sources identify no single standalone "Drishti" robotics rulebook separate from standard **Kantipur Engineering College (KEC LITE / EPC)** event categories `[TO VERIFY — confirm exact Drishti category rules with EPC]`.

`firmware/include/bsp_hal.h` implements a pure C++17 compile-time `EVENT_PROFILE` selector (zero Arduino/wireless headers) plus non-blocking `BENCH_DIAG` LED/buzzer fault-code synthesis (`NONE`, `COUNTDOWN`, `SAFETY_STOP`, `I2C_RECOVERY`, `TOF_INIT_FAIL`, `LOW_BATTERY`, `BENCH_DIAG`) and `vbatAdcToMv()` (`100 kΩ / 22 kΩ` divider, `10.5 V` 3S warning floor):

| `EVENT_PROFILE` Macro | Active Sensors (`ToF` / `TCRT`) | Start Delay | Active Control Mode | Reused Spare Hardware |
|---|---|---:|---|---|
| **`PROFILE_YANTRA_SUMO` (`1`)** | `5` ToF / `6` TCRT | `5000 ms` | Corner-aware `use_edge_escape = true` (zero RF) | Baseline Yantra X build |
| **`PROFILE_DRISHTI_LFR` (`2`)** | `1` ToF / `6` TCRT | `0 ms` | Line-tracking PID (`use_line_pid = true`) | Repurpose 6× TCRT (or add spares as bar) |
| **`PROFILE_DRISHTI_MAZE` (`3`)** | `5` ToF / `2` TCRT | `0 ms` | Wall-follow / flood-fill (`use_maze_wall_follow = true`) | Front TCRT pair for cell markers |

### 6.4 Mapping to Yantra X Sec 13 Technical Documentation (PDF, 3–5 Pages)
Drop the following artifacts directly into the mandatory Tech Doc sections:

| Sec 13 Item | Required Content | Direct Source in This Document |
|---|---|---|
| **Item 6 — Autonomous Algorithms & Strategy** | Start-zone ambiguity handling, 8-slot DIP Opening Gambit Playbook, Best-of-3 adaptation matrix, tie-breaker center-bias rule | §2.2, §3, §3.1, §4.3 |
| **Item 7 — Sensor Processing & Filtering** | 5× VL53L0X `[-65°,-26°,0°,+26°,+65°]` FoV blind-spot table, 30 mm recess/saturation cure, 5-stage anti-spectator range gate, 6× TCRT5000 ADC1 boot calibration + 3-of-3 debounce, why 5× HC-SR04 dropped | §4.4, §4.5, §5.1–§5.4 |
| **Item 8 — Software & Control Architecture** | Dual-core ESP32-S3 FreeRTOS split (Core 0 sensors / Core 1 200 Hz FSM), Mermaid `stateDiagram-v2`, Priority stack `P0–P8`, transition table, BTS7960 active brake & 20 kHz slew-ramp, Wi-Fi/BLE `nm` strip verification | §2.3, §4.1–§4.3, §5.5 |
| **Item 11 — Testing, Calibration & Future Work** | Kinematics/stopping-distance table, `sim_akhada.py` Monte Carlo acceptance gates, match-day pit calibration checklist, Drishti HAL reuse roadmap (and optional V2 wheel-encoder upgrade for 300 RPM) | §1.2–§1.4, §6.1–§6.3 |

---

## 7. Open Action Items Before Freezing Code / PCB
1. **`[TO VERIFY w/ RAN — Kiran Khatri]`** Confirm start trigger (IR Sony SIRC vs RC5 vs manual button + 5 s delay), exact start-zone geometry (Sec 7.2 adjacent square vs diagram center square), and ring-out definition (white line touch vs drop off).
2. **`[TO VERIFY w/ EPC — Karun Dahal]`** Confirm exact **Drishti** robotics sub-event rules to lock spare TCRT5000/HC-SR04 header breakouts.
3. **`[CROSS-CHECK w/ chassis-mech.md]`** Lock verified $W_t = 188\text{ mm}$, `FL/FR` offset ($90\text{ mm}$ center / $98\text{ mm}$ front edge ahead of axle), TCRT5000 lens `5–7 mm` / skirt `3.0–3.5 mm`, VL53L0X recess depth (`20–25 mm` per updated `chassis-mech.md`, clearing ST 30 mm min range when bumper faces touch!), and tire durometer (Shore A20 silicone target $\mu_s \ge 1.0$).
4. **`[SYNCED — elec/netlist.json]`** ESP32-S3-N16R8 GPIO map locked in `firmware/include/pins.h` (`23` unique GPIOs, `0` forbidden, `6× TCRT5000` on ADC1 at `3.3 V`, `5× XSHUT` open-drain, `2× 74HCT244` BTS7960 buffers, `PCF8574` at `0x20` on **`100 kHz`** shared I2C `GPIO 9/10`, `100k/22k` divider on `GPIO 8`). Verify hardware pull-ups and bench rails per `elec/bringup-checklist.md`.
5. **Bench-measure motors** on 3S LiPo (true RPM, mass vs 180 g BOM, stall torque, and stall current vs 15.75 A combined worst-case) before evaluating 300 RPM swap.
