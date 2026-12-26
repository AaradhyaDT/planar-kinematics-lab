# Carrier Perfboard (`70×90 mm`) — Assembly & Bring-Up Checklist

**Board:** Yantra X Autonomous Akhada — Double-Sided FR-4 Carrier (`70.0 × 90.0 mm`, `2.54 mm` pitch, `27 × 35` holes)  
**Canonical Pinout Source:** [`firmware/include/pins.h`](../firmware/include/pins.h) (synced programmatically by [`carrier_perfboard_70x90.py`](carrier_perfboard_70x90.py))  
**Reference Files:** [`carrier_top_1to1.svg`](carrier_top_1to1.svg) · [`carrier_bottom_1to1.svg`](carrier_bottom_1to1.svg) · [`netlist.json`](netlist.json)

> [!CAUTION]
> **Do NOT plug in the ESP32-S3-DevKitC-1, DIP ICs (`74HCT244`, `PCF8574`), or any JST-XH sensor cable until Sections 1–3 pass completely.** Factory `LM2596` buck modules ship adjusted to `~10–12 V` and will instantly destroy the MCU if connected untrimmed.

---

## 1. Pre-Solder Print & Build Inspection

- [ ] Print `carrier_top_1to1.svg` and `carrier_bottom_1to1.svg` at **100% scale** (*disable* "Fit to Page" / "Shrink to Printable Area").
- [ ] Measure the **50.0 mm scale-check bar** on both printouts with a steel ruler or calipers (must read `49.8–50.2 mm`).
- [ ] Confirm **DO NOT CONNECT** red-X markings on `U1` (`J3.11–J3.13`, `GPIO 35–37`, Octal PSRAM). Leave `GPIO 33–37` completely unsoldered (no wires, no bridges). Note: `GPIO 33–34` are unexposed on standard DevKitC-1; if your clone breaks them out, leave them unconnected too.
- [ ] Confirm all forbidden `ESP32-S3-N16R8` pins (`0, 3, 19, 20, 38, 43, 44, 45, 46, 48`) are left unconnected.
- [ ] Seat **dual 22-pin female headers** for `U1` (`25.4 mm` / `10-pitch` row spacing) with pin 1 (antenna end) on the right side (top view).
- [ ] Confirm `U2` and `U3` (`74HCT244` DIP-20 — **NOT** `74HC244`) pin-1 notches face **UP** (toward `U1`), with unused inputs `2A1–2A4` (pins `11, 13, 15, 17`) and enables `1OE#/2OE#` (pins `1, 19`) tied to `GND`.
- [ ] Confirm `U4` (`PCF8574` DIP-16) pin-1 notch faces **UP**, `A0/A1/A2` (pins `1–3`) tied to `GND` (`0x20`), and `VDD` (pin `16`) tied to **`3V3`** (never `5V`).
- [ ] Verify polarized JST-XH headers match **pin-1 square yellow pads** (tab orientation shown on top silkscreen).
- [ ] Solder heavy tinned copper / `20 AWG` bare wire across all 6 pads of **`BUS_SG`** (`STAR_GND BUS`). Tie `LiPo-`, both `BTS7960 B-`, `LM2596 IN-`, and logic `GND` here — never daisy-chain sensor grounds through a motor driver trace.
- [ ] **Optional I2C pull-up check:** Measure the combined parallel pull-up resistance of your 5× `VL53L0X` breakouts before populating `R_SDA` / `R_SCL` (`4.7 kΩ`). Five boards with onboard `10 kΩ` pull-ups already yield `2.0 kΩ` parallel; leave `R_SDA`/`R_SCL` unpopulated (DNP) if bus resistance is already `≤ 2.2 kΩ`.
- [ ] Populate `100 nF` ceramic decoupling caps `C1` (`U2`), `C2` (`U3`), and `C3` (`U4`) close to `VCC/VDD`–`GND`.
- [ ] Verify `VBAT_SENSE` divider uses `R_VB1 = 100 kΩ` (`VBAT_PWR` → `VBAT_SENSE`) and `R_VB2 = 22 kΩ` (`VBAT_SENSE` → `GND`).
- [ ] Verify `R_MOT = 10 kΩ` pulls `MOT_EN` (`GPIO 21`) to `GND` (keeps motors locked OFF during reset/boot).
- [ ] Verify `R_LED = 240 Ω` connects `GPIO 42` → `J_STAT_LED` pin 1 (`A+`).

---

## 2. Power-Off Continuity & Short Test (NO Battery, NO ICs Inserted)

Use a digital multimeter in **continuity (beeper)** and **resistance ($\Omega$)** modes on the bare carrier board:

| Check | Probe Points | Expected Reading | Pass? |
|---|---|---|---|
| `5V` to `GND` short | `J_PWR_IN.2` ↔ `BUS_SG` | **Open / > 1 kΩ** (no beep) | [ ] |
| `3V3` to `GND` short | `U1.J1.1` ↔ `BUS_SG` | **Open / > 1 kΩ** (no beep) | [ ] |
| `VBAT_PWR` to `GND` | `J_PWR_IN.1` ↔ `BUS_SG` | **≈ 122 kΩ** (`100k + 22k`) | [ ] |
| `VBAT_PWR` to `5V` | `J_PWR_IN.1` ↔ `J_PWR_IN.2` | **Open / OL** (no beep) | [ ] |
| `VBAT_PWR` to `3V3` | `J_PWR_IN.1` ↔ `U1.J1.1` | **Open / OL** (no beep) | [ ] |
| `VBAT_SENSE` to `GND` | `U1.J1.12` (`GPIO 8`) ↔ `BUS_SG` | **≈ 22 kΩ** | [ ] |
| `MOT_EN` pull-down | `U1.J3.18` (`GPIO 21`) ↔ `BUS_SG` | **≈ 10 kΩ** | [ ] |
| `STATUS_LED` resistor | `U1.J3.6` (`GPIO 42`) ↔ `J_STAT_LED.1` | **≈ 240 Ω** | [ ] |
| Star-ground continuity | `BUS_SG` ↔ every `GND` pad (`U1`, `U2`, `U3`, `U4`, all `J_*`) | **< 0.3 Ω** (beep) | [ ] |
| `3V3` rail continuity | `U1.J1.1` ↔ `U4.16`, all `J_TOF*.1`, all `J_EDGE_*.1`, `J_START_CTRL.1` | **< 0.5 Ω** (beep) | [ ] |
| `5V` rail continuity | `J_PWR_IN.2` ↔ `U1.J1.21`, `U2.20`, `U3.20`, `J_BTS_L.1`, `J_BTS_R.1` | **< 0.5 Ω** (beep) | [ ] |
| PSRAM pads isolated | `U1.J3.11–13` (`GPIO 35–37`) ↔ `GND`, `3V3`, `5V`, neighbors | **Open / OL** | [ ] |
| `74HCT244` unused inputs | `U2/U3` pins `1, 11, 13, 15, 17, 19` ↔ `BUS_SG` | **< 0.3 Ω** (beep) | [ ] |
| `PCF8574` address pins | `U4` pins `1, 2, 3, 8` ↔ `BUS_SG` | **< 0.3 Ω** (beep) | [ ] |

---

## 3. Mandatory `LM2596` `5.00 V` Pre-Trim Gate (BEFORE Plugging ESP32-S3)

> [!WARNING]
> **Hard stop gate:** Do **not** connect `J_PWR_IN` to the carrier board or plug in `ESP32-S3` until the `LM2596` output is trimmed and physically locked!

- [ ] Disconnect the `J_PWR_IN` plug from the carrier board.
- [ ] Verify the inline **20 A blade fuse** and **20–30 A DC E-stop kill switch** sit on the positive (`+`) 3S LiPo lead *ahead* of the star node.
- [ ] Verify the **Schottky diode (`1N5822` / `SS34`)** cathode band faces `LM2596 IN+`, and the **`470 µF / 25 V` anti-brownout bulk cap** polarity matches (`+` to `IN+`, stripe `−` to `IN−`).
- [ ] Power the `LM2596` from a current-limited bench PSU (or fused 3S LiPo with E-stop accessible) and turn the multi-turn trim pot **counter-clockwise** while watching a DMM on `OUT+` / `OUT−`.
- [ ] Trim strictly to **`5.00 V DC ± 0.05 V`** (`4.95–5.05 V`).
- [ ] Dab **nail polish or a small drop of hot glue** on the trim-pot screw so Dohyo impact shocks cannot drift voltage upward.
- [ ] Power OFF, insert `J_PWR_IN` into the carrier (still **no** `ESP32-S3`, **no** DIP ICs, **no** sensors), power ON, and verify:
  - `J_PWR_IN.2` (`5V`) = **`5.00 V ± 0.05 V`**
  - `U1.J1.21` (`5V`) = **`5.00 V ± 0.05 V`**
  - `U2.20` and `U3.20` (`VCC`) = **`5.00 V ± 0.05 V`**
  - `J_BTS_L.1` and `J_BTS_R.1` (`5V`) = **`5.00 V ± 0.05 V`**
  - `U1.J1.12` (`VBAT_SENSE`) = `V_BAT × 22 / 122` (**`2.00 V`** @ `11.1 V` nom, **`2.27 V`** @ `12.6 V` full 3S — strictly **`< 3.30 V`**!)
- [ ] Power OFF before inserting ICs.

---

## 4. `ESP32-S3` + `3.3 V` TCRT5000 Polarity Check

- [ ] Seat `U1` (`ESP32-S3-DevKitC-1`), `U2` (`74HCT244`), `U3` (`74HCT244`), and `U4` (`PCF8574`) matching pin-1 orientation.
- [ ] Power ON with **no sensors and no motor drivers** plugged in:
  - Verify `U1.J1.1` / `U4.16` (`3V3` rail) = **`3.30 V ± 0.05 V`**.
  - Verify `U1.J3.18` (`MOT_EN`, `GPIO 21`) = **`0.00 V`** on boot (motors locked OFF).
  - Verify **`J_EDGE_FL`, `J_EDGE_FR`, `J_EDGE_ML`, `J_EDGE_MR`, `J_EDGE_BL`, `J_EDGE_BR`**:
    - **Pin 1 (`3V3`)** = **`3.30 V ± 0.05 V`** (**CRITICAL: NEVER `5.0 V` — 5 V TCRT5000 output destroys ESP32-S3 ADC1!**)
    - **Pin 2 (`GND`)** = **`0.00 V`**
    - **Pin 3 (`AO`)** = floating/high-Z before plugging sensor.
- [ ] Power OFF, plug in all 6× `TCRT5000` harnesses verifying JST-XH key tab matches pin 1 (`3V3`), power ON, and verify every `AO` voltage stays strictly within **`0.00–3.30 V`** over both black painted wood and white border tape.

---

## 5. `PCF8574` (`0x20`) & `5× VL53L0X` `100 kHz` I2C Bus Verification

- [ ] Confirm firmware uses **`I2C_CLOCK_HZ = 100000`** (`100 kHz`, mandatory max clock for standard `PCF8574`).
- [ ] Power OFF, plug in `J_TOF0–J_TOF4` (`0x30..0x34`) and `J_START_CTRL` (`DIP` switches, `START_BTN`, optional `TSOP38238` at `3.3 V`).
- [ ] Verify **`VL53L0X` `XSHUT` safety:** confirm `PIN_TOF_XSHUT[0..4]` (`GPIO 11, 12, 13, 14, 39`) are driven as `OUTPUT_OPEN_DRAIN` (never push-pull `3.3 V` into a `2.8 V` sensor pad).
- [ ] Set `DIP` to **`111`** (`BENCH_DIAG`, motors locked OFF) and open USB serial at `115200 baud`:
  - Confirm CSV stream prints `DIP=7,TOF=...,TCRT=...,I2C_REC=0` with **all 5 ToF sensors** returning valid millimeter readings (no stuck `65535` timeouts).
  - Flip each DIP switch `SW0..SW3` one at a time and confirm `PCF8574` (`0x20`) bit changes cleanly (active-LOW to GND).
  - Verify `I2C_REC` remains `0` over a 30-second continuous run at `100 kHz`.
- [ ] Optional oscilloscope check: verify `SDA` / `SCL` (`GPIO 9 / 10`) rise time `< 300 ns`, logic high `≈ 3.3 V`, zero ringing or bus lockups when motor wires are adjacent.

---

## 6. `74HCT244` → `BTS7960` Motor Driver & E-Stop Gate (Wheels Lifted!)

- [ ] Mount robot on a block so **both wheels spin freely in air**.
- [ ] Verify `1000 µF / 25 V` low-ESR bulk caps are soldered directly across `B+`/`B−` of **each** `BTS7960`.
- [ ] Plug `J_BTS_L` and `J_BTS_R` into `BTS7960` logic headers (verify pin 1 = `5V`, pin 2 = `GND`).
- [ ] Confirm `RPWM`, `LPWM`, `R_EN`, `L_EN` on the driver header swing cleanly to **`≈ 5.0 V`** (via `U2`/`U3` `74HCT244`, solving the `74HC244` `V_IH = 3.5 V` bug).
- [ ] Trigger E-stop kill switch mid-test and confirm instantaneous loss of motor and logic power.
- [ ] Record measured values below for the Section 13 Tech Doc:

| Parameter | Measured Value | Target / Spec |
|---|---|---|
| `LM2596` trimmed `5V` rail (idle / load) | `[TO MEASURE]` V | `5.00 ± 0.05 V` |
| `ESP32-S3` `3V3` rail (under 5× ToF + 6× TCRT) | `[TO MEASURE]` V | `3.30 ± 0.05 V` |
| `VBAT_SENSE` @ full 3S LiPo | `[TO MEASURE]` V | `~2.27 V` (`< 3.3 V`) |
| Combined I2C parallel pull-up resistance | `[TO MEASURE]` Ω | `1.8–4.7 kΩ` |
| `I2C_REC` count over 60 s @ `100 kHz` | `[TO MEASURE]` | `0` |
| `TCRT5000` black vs white ADC delta (min of 6) | `[TO MEASURE]` counts | `≥ 800` counts |
| Zero-wireless ELF check (`nm firmware.elf \| grep -E "esp_wifi\|esp_bt\|ble_"`) | `[TO MEASURE]` | **empty** |
