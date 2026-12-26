# 2026 EPC Fund Request Letter — Ready-to-Paste Fixes

Use this checklist and tables to update the **24 Dec 2026 EPC Word letter** for Karun Dahal (resolves the stale `2025` body text, stale `NPR 25,514` BOM table, and unit-vs-total `Rate` ambiguity).

---

## 1. Text Replacements in the Word Letter
1. **Year carryover:** Replace every `"2025"` / `"Yantra 2025"` reference in the subject line, body paragraphs, footer, and filename with **`Yantra X (2026) — Autonomous Akhada`**.
2. **Registration fee line:** Add **`Yantra X Registration Fee (Normal) — NPR 4,000`** explicitly (note the normal deadline so funds release before the late fee jumps to **NPR 5,500**).
3. **Safety justification note (1–2 sentences):**
   > *The updated 2026 BOM adds mandatory Yantra X rulebook safety items (20–30 A emergency kill switch replacing the low-current switch, inline 20 A/25 A blade fuse, LiPo balance charger, low-voltage alarm, and 3.3 V→5 V logic level shifters for reliable motor control).*
4. **Drishti reusability clause (1 sentence):**
   > *The ESP32-S3, BTS7960 motor drivers, VL53L0X ToF sensors, 3S LiPo battery, balance charger, PCF8574 expander, and modular JST-wired harness are designed for direct reuse in **Drishti** robotics categories (LFR, Maze, Obstacle Race).*
5. **Signatories & Team Roster:** Verify every 2026 team member name, roll number, phone/email, and current EPC signatory names before printing.

---

## 2. Clean 2026 BOM Summary (Choose One Option to Request)

| Option | Core 22 Items (NPR) | Missing Safety & Essentials (NPR) | Hardware Total (NPR) | Normal Reg. Fee (NPR) | **Grand Total (NPR)** |
|---|---:|---:|---:|---:|---:|
| **Lean (Minimum Viable)** | 21,094 | 3,320 | 24,414 | 4,000 | **28,414** |
| **With Spares & Drishti Assets** | 32,764 | 8,220 | 40,984 | 4,000 | **44,984** |
| *With Spares + 12V 5A PSU for B6* | *32,764* | *9,020* | *41,784* | *4,000* | ***45,784*** |

*(If the normal registration deadline is missed, add **+NPR 1,500** → Lean `NPR 29,914` / Spares `NPR 46,484`.)*

---

## 3. Copy-Paste Word Table (`Unit Rate` Separated from `Line Total`)

> Replace `[EST]` / `[VERIFY]` vendor quotes for **GI sheet (#6)**, **perfboard (#18)**, **wire meterage (#19a–c)**, and **technova** items before final sign-off.

| # | Item Specification | Vendor | Unit Rate (NPR) | Lean Qty | Unit | Lean Total (NPR) | Spares Qty | Spares Total (NPR) |
|---:|---|---|---:|---:|---|---:|---:|---:|
| 1 | TCRT5000 IR edge sensor module (single-ch) | ghumtipasal.com.np / robonepal.com | 150 | 6 | pcs | 900 | 10 | 1,500 |
| 2 | VL53L0X ToF laser ranging sensor | highlight.com.np / ghumtipasal.com.np | 550 | 5 | pcs | 2,750 | 7 | 3,850 |
| 3 | HC-SR04 Ultrasonic sensor *(Drishti/test)* | Daraz / local *(verify technova)* | 250 | 0 | pcs | 0 | 2 | 500 |
| 4 | BTS7960 43A motor driver (IBT-2) | ghumtipasal.com.np *(verify technova)* | 800 | 2 | pcs | 1,600 | 3 | 2,400 |
| 5 | ESP32-S3 (N16R8) DevKit | giganepal.com | 2,600 | 1 | pcs | 2,600 | 2 | 5,200 |
| 6 | G.I. Sheet 0.7–1.0 mm *(24G/20G)* `[EST]` | Local hardware shop | 900 / 1,400 | 1 | cut/sheet | 900 | 1 | 1,400 |
| 7 | 12 V 200 RPM High-Torque Motor (6 mm shaft) | giganepal.com | 1,800 | 2 | pcs | 3,600 | 2 | 3,600 |
| 8 | Resistor assortment box (1/4 W) | Local *(verify technova)* | 120 | 1 | box | 120 | 1 | 120 |
| 9 | Battery LiPo 3S 11.1 V 2200 mAh (35C+, XT60) | giganepal.com | 3,200 | 1 | pcs | 3,200 | 2 | 6,400 |
| 10 | Wheel 70×40 mm | ghumtipasal.com.np | 200 | 2 | pcs | 400 | 4 | 800 |
| 11 | M3 & M4 Bolt/Nut assortment kit | hardwarepasal.com | 200 | 2 | packet | 400 | 2 | 400 |
| 12 | Sensor Mounting Brackets (PETG) | KEC Makerspace 3D print | 0 | 2 | set | 0 | 2 | 0 |
| 13 | Wheel Hub, 6 mm shaft bore (PETG) | KEC Makerspace 3D print | 0 | 2 | set | 0 | 4 | 0 |
| 14 | Low-profile PTFE/Delrin skid set | himalayansolution.com / local | 250 | 2 | set | 500 | 2 | 500 |
| 15 | LM2596 5 V Buck Converter module | ghumtipasal.com.np *(verify technova)* | 200 | 2 | pcs | 400 | 2 | 400 |
| 16 | 20–30 A DC Heavy-Duty Kill Switch (KCD4) | Automotive / Daraz | 250 | 1 | pcs | 250 | 2 | 500 |
| 17 | XT60 Connector Pair (Male + Female) | giganepal.com / ghumtipasal.com.np | 250 | 2 | pair | 500 | 3 | 750 |
| 18 | Double-sided FR-4 Perfboard (7×9 cm) `[EST]` | ghumtipasal.com.np / giganepal.com | 200 | 2 | pcs | 400 | 3 | 600 |
| 19a | Silicone wire 14 AWG (Red + Black) `[VERIFY]` | ekaithau.com | 472 | 2 | m (color) | 944 | 2 | 944 |
| 19b | Silicone wire 16 AWG (Red + Black) `[VERIFY]` | ekaithau.com | 280 | 2 | m (color) | 560 | 4 | 1,120 |
| 19c | Silicone wire 24 AWG (R/B/Y) `[VERIFY]` | ekaithau.com | 120 | 6 | m (color) | 720 | 9 | 1,080 |
| 20 | Zip ties | Local *(verify technova)* | 200 | 1 | packet | 200 | 1 | 200 |
| 21 | Assorted 5 mm LEDs | Local *(verify technova)* | 5 / 300 | 10 / 1 | pcs / pkt | 50 | 1 | 300 |
| 22 | Heat-shrink tubing (assorted 2–8 mm) | ghumtipasal.com.np | 20 | 5 | m | 100 | 10 | 200 |
| 23 | LiPo Balance Charger *(B3 Lean / B6 Spares)* | yanelectronics / Daraz | 1,000 / 4,000 | 1 | pcs | 1,000 | 1 | 4,000 |
| 24 | LiPo Low-Voltage Buzzer Alarm (1S–8S) | highlight / ghumtipasal / Daraz | 450 | 1 | pcs | 450 | 2 | 900 |
| 25 | Inline Blade Fuse Holder + 20 A/25 A Fuses | Auto shop / Daraz | 350 | 1 | set | 350 | 2 | 700 |
| 26 | Bulk Caps (`1000/470 µF`) + `1N5822` + `SMBJ18A` | Local electronics shop | 200 | 1 | kit | 200 | 1 | 200 |
| 27 | Logic Level Shifter (`74HCT244`) | Local / Daraz | 125 | 2 | pcs | 250 | 2 | 250 |
| 28 | JST-XH / Dupont connectors & screw terminals | Local electronics shop | 400 | 1 | kit | 400 | 1 | 400 |
| 29 | Start btn + 4-pos DIP + `TSOP38238` IR rx | Local electronics shop | 200 | 1 | set | 200 | 1 | 200 |
| 30 | Battery Velcro strap + VHB foam + Nyloc nuts | Hardware / hobby shop | 300 | 1 | set | 300 | 1 | 300 |
| 31 | Metal 6 mm Shaft Hub Couplings (pair) `[EST]` | Local / lathe / Daraz | 500 | 0 | pair | 0 | 1 | 500 |
| 32 | LiPo Fire-Safe Charging Bag `[EST]` | Daraz / hobby shop | 600 | 0 | pcs | 0 | 1 | 600 |
| 33 | `PCF8574` I2C 8-bit GPIO Expander (`0x20`) | Local / ghumtipasal / Daraz | 120 | 1 | pcs | 120 | 1 | 120 |
| 34 | Active Piezo Buzzer (3.3–5 V) | Local electronics shop | 50 | 1 | pcs | 50 | 1 | 50 |
| 35 | **Yantra X Registration Fee (Normal)** | RAN | 4,000 | 1 | team | **4,000** | 1 | **4,000** |
| | **GRAND TOTAL (NPR)** | | | | | **28,414** | | **44,984** |
