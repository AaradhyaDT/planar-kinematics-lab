# Chassis, Mechanical & Structural Design — Yantra X: Autonomous Akhada (1v1 Autonomous Sumo)

> **Evidence tags used throughout:**
> - `[RULE]` — Yantra X Autonomous Akhada rulebook constraint (updated 24-11-2026, RAN).
> - `[SPEC]` — Published vendor/datasheet specification (web-verified Dec 2026 or team BOM).
> - `[CALC]` — Deterministic analytical calculation from geometry, density, or Newtonian mechanics.
> - `[EST]` — Engineering estimate pending physical weighing/bench test at KEC Makerspace.
> - `[UNVERIFIED]` — BOM or hardware ambiguity requiring confirmation with Rupesh / Sankalpa before cutting sheet metal.

---

## Executive Decision Summary

| Parameter | Recommended Choice | Margin / Rationale |
|---|---|---|
| **Outer Envelope ($L \times W \times H$)** | **220 × 230 × 84 mm** (max w/ hub nuts: 236 mm wide) | **30 mm L / 14–20 mm W / 166 mm H** clearance inside 250×250×250 mm box `[RULE][CALC]` |
| **Drivetrain** | **2WD Rear-Wheel Drive (RWD) + 2× Front PTFE/Delrin Skids** | Saves ~380–420 g vs 4-motor 4WD; eliminates belt/gear backlash & 2WD/4WD BOM mismatch `[CALC]` |
| **Chassis Construction** | **Hybrid GI Sheet + 3D-Printed PETG** | 24G (0.7 mm) lightened T-baseplate + 20G (1.0 mm) bent front plow + PETG deck/guards `[CALC]` |
| **Front Plow** | **Passive 20° low-profile deflector**, blunted R1.0 mm / 2.0 mm flat lip, 1.5–2.0 mm skid-controlled clearance | Zero lifting actuation, zero sharp edges, anti-snag against Dohyo paint seams `[RULE]` |
| **Sensor Array (Aligned)** | **5× VL53L0X (`[-65°, -26°, 0°, +26°, +65°]`, 20–25 mm recess) + 6× TCRT5000 (`FL, FR, ML, MR, BL, BR`, 5–7 mm lens)** | Matches `@strategy-fsm` & `@elec-bom-audit`; 0 active HC-SR04 in Lean baseline `[SPEC][CALC]` |
| **Wheels / Tires** | **2× 70×40 mm drive wheels**, upgrade tire tread to **Shore A20 Silicone** (or wipe stock rubber w/ IPA) | Raises $\mu_s$ on black-painted wood from ~0.55–0.90 to ~1.20–1.30 `[SPEC]` |
| **Target Mass (Baseline)** | **1,383.8 g nominal** (Low: 1,210.2 g / High: 1,535.1 g) | **+116.2 g nominal margin** below 1,500 g cap (see motor-mass alert in §6!) `[CALC]` |
| **CG Target (from rear bumper)** | **$x_{\text{cg}} = 90.9$ mm** (30.9 mm ahead of drive axle), **$z_{\text{cg}} = 30.3$ mm** | **71.9% rear drive / 28.1% front skids**; 23.3 N wheelie limit > tire slip `[CALC]` |

---

## 1. Recommended Footprint, Height & CAD Layout Coordinates

### 1.1 Coordinate System Convention
- **Origin $(0, 0, 0)$**: Rearmost center point of the chassis at Dohyo floor level.
- **$+X$**: Forward toward the front plow tip (`x = 0` rear bumper → `x = 220 mm` blunt plow tip).
- **$+Y$**: Lateral Left/Right (`y = -115 mm` right edge → `y = +115 mm` left edge; centerline `y = 0`).
- **$+Z$**: Vertically upward from the Dohyo surface (`z = 0` floor → `z = 84 mm` highest mounted point, switch guard).

### 1.2 Bounding Box vs. 25 × 25 × 25 cm Wooden Box Test `[RULE][CALC]`
The rulebook specifies the robot must fit *freely inside* an internal **250 × 250 × 250 mm** wooden box with all mounted parts included (no forcing/flexing allowed).

| Axis | Box Limit (mm) | Robot Nominal (mm) | Worst-Case w/ Tolerance (mm) | Clearance (mm) | What Drives Max Dimension |
|---|---:|---:|---:|---:|---|
| **Length ($X$)** | 250 | **220** | 224 | **26–30** | Rear rubber bumper (`x=0`) to blunt plow lip (`x=220`) |
| **Width ($Y$)** | 250 | **230** | 236 | **14–20** | Outer wheel faces (`±114 mm`) + hub flanges / side rub rails |
| **Height ($Z$)** | 250 | **84** | 88 | **162–166** | Recessed KCD4 switch guard & top deck standoffs |
| **Half-Diagonal** | — | **159.1** | 162.7 | — | Fits well inside 760 mm Dohyo radius; tight in-place spin radius |

> **Why 230 mm wide instead of 248 mm?** Two `40 mm`-wide wheels take `80 mm` of width. With `142 mm` internal bay width (`y = -71` to `+71 mm`), two `~55–65 mm` geared motors sit end-to-end along the Y-axis with a `12 mm` terminal gap (`142 + 2×4 mm side wall/clearance + 2×40 mm wheels = 230 mm`). Leaving `14–20 mm` margin accommodates 3D-print warp, wheel wobble, M3/M4 flange heads, and skewed insertion into the judge's wooden box.

### 1.3 Collision-Free 3D Component Coordinates (Verified Pairwise, mm)

All internal volumes below have been checked pairwise for **zero 3D AABB collisions** inside `[0..220] × [-115..+115] × [0..84]` (the sloped `Front_Plow` underside passes `10.3–16.1 mm` vertically above the `z = 0..7 mm` front skids).

| Element | $X$ Range (mm) | $Y$ Range (mm) | $Z$ Range (mm) | Key Clearances & Notes |
|---|---|---|---|---|
| **Rear Rubber Bumper Strip** | `0 – 8` | `-72 – +72` | `10 – 46` | 8 mm EPDM/closed-cell foam strip on rear PETG wall |
| **Rear TCRT5000 (`BL`, `BR`)** | `14 – 30` | `±52 – ±64` | `5 – 18` | Lens face at `z = 5–7 mm`; `32+ mm` below upper deck |
| **Emergency Kill Switch (`KCD4`)** | `10 – 40` | `-16 – +16` | `50 – 84` | Flush-recessed top-rear collar; `1.5 mm` X clear of motors, `2.0 mm` of bumper |
| **Start Btn + 4-bit DIP + LEDs + `TSOP38238`** | `16 – 38` | `+22 – +60` | `56 – 74` | Clear of `KCD4` (`6 mm` Y), motors (`3.5 mm` X), and `BL` (`38 mm` Z) |
| **LiPo Voltage Alarm / Piezo Buzzer** | `16 – 38` | `-56 – -24` | `56 – 72` | Balanced opposite DIP panel; clear of `KCD4` (`8 mm` Y) and `BR` (`38 mm` Z) |
| **Rear Drive Wheels (`2× 70×40 mm`)** | `25 – 95` | `±74 – ±114` | `0 – 70` | Axle center `(60, ±74..±114, 35)`; track width center-to-center **`W_t = 188 mm`** |
| **12V 200RPM Geared Motors (`2×`)** | `41.5 – 78.5` | `±6 – ±71` | `16.5 – 53.5` | Ø37 mm body; inline end-to-end (`12 mm` center terminal gap) |
| **ESP32-S3 + Carrier PCB (`74HCT244` + `PCF8574`)** | `46 – 74` | `-52 – +52` | `57 – 73` | Stacked on 2 mm EVA-isolated deck above motors (`3.5 mm` Z gap); USB-C rear |
| **3S 2200mAh LiPo Soft-Pack** | `83 – 117` | `-52.5 – +52.5` | `7.5 – 30.5` | Flat transversely (`105×34×23 mm`); `4.5 mm` X gap behind motors (firewall rib) |
| **BTS7960 Drivers (`2×`, heatsink up)** | `82 – 132` | `±12 – ±62` | `36 – 79` | Vented 2 mm PETG thermal shelf (`z=33–35`) isolates fins from LiPo (`5.5 mm` Z gap); `12 mm` Y clear of wheels |
| **LM2596 5V Buck Converter** | `119 – 140` | `-60 – -17` | `8 – 22` | Right floor bay ahead of LiPo (`2 mm` X), **`14 mm` Z below** `BTS7960_R` |
| **Inline 25A Fuse + Bulk Caps + Schottky** | `119 – 136` | `+4 – +60` | `8 – 26` | Left floor bay ahead of LiPo (`2 mm` X), **`10 mm` Z below** `BTS7960_L` |
| **Mid-Side TCRT5000 (`ML`, `MR`)** | `100 – 116` | `±86 – ±98` | `5 – 18` | Outer floor wings; **`5 mm` X clear** ahead of wheels (`x=95`) |
| **Front TCRT5000 (`FL`, `FR`)** | `142 – 158` | `±88 – ±102` | `5 – 18` | Lens center at `x=150 mm` (`90 mm` ahead of axle, front edge `98 mm`) |
| **5× VL53L0X ToF Fan Bay** | `135 – 160` | `-86 – +86` | `32 – 44` | **20–25 mm recess** behind `x=160` bezel face (prevents ST 30 mm min-range / SPAD saturation); `3.0 mm` X clear of BTS7960 |
| **Front PTFE/Delrin Button Skids (`2×`)** | `162 – 178` | `±82 – ±98` | `0 – 7` | Axle `x_s = 170 mm` (`L_wb = 110 mm`); `4 mm` X ahead of `FL/FR`; `10.3–16.1 mm` below plow slope |
| **Front GI Plow (passive 20° wedge)** | `160 – 220` | `-114 – +114` | `2.0 – 25.8` | Slope underside at `x=162/170/178` is `z=23.1/20.2/17.3 mm` |

> **VL53L0X Angular Placement (Aligned w/ `@strategy-fsm` & `@elec-bom-audit`):** Nominal fan angles are **`[-65°, -26°, 0°, +26°, +65°]`** (balanced ~155° forward coverage with no critical center/flank blind gaps; snap-in bezel inserts remain swappable to `[-50°, -25°, 0°, +25°, +50°]` if tight close-range overlap is preferred during match tuning). **Zero active HC-SR04** in the Lean baseline (optional upper bezel M3 bosses may be printed unpopulated).

### 1.4 Layout Diagrams (Top, Side & Front Views)

```text
TOP VIEW (X = 0 rear -> X = 220 front; Y = -115 right -> Y = +115 left)
  x=0  x=40  x=60(axle)  x=83   x=117 x=135  x=160   x=220
  +--------------------------------------------------------+ y=+115
  |         [===WHEEL L===] [ML]      [FL]   \             |
  | [DIP/IR]                 |      (SKID L)  \            |
  | [BL]    +-----------+ +--+--+ +---------+  \           |
  | [===]   |MTR-L [ESP | |BTS-L| |VL5  +65]|   \  GI      |
  | [KCD]   |       +   | |LiPo | |VL4  +26]|    | PLOW    | y=0
  | [SW!]   |      PCB] | |105x | |VL3    0 |   /  228mm   |
  | [===]   |MTR-R      | |BTS-R| |VL2  -26]|  /   (20°)   |
  | [BR]    +-----------+ +--+--+ |VL1  -65]| /            |
  | [BUZZ]                   |      (SKID R) /             |
  |         [===WHEEL R===] [MR]      [FR]  /              |
  +--------------------------------------------------------+ y=-115
   ^---8mm rear bumper     ^---Fuse/Caps(L), LM2596(R) under BTS7960 (z=8..26)
```

```text
SIDE VIEW (X = 0 rear -> X = 220 front; Z = 0 floor -> Z = 84 max)
  z=84  [KCD4]
  z=79          [ESP+PCB]  [===BTS7960 (z=36..79)===]
  z=56  [DIP/B] [z=57..73] ---- 2mm vented PETG shelf (z=33..35) ----
  z=44         (  (O)  )   [3S LiPo z=7.5..30.5]  [VL53L0X z=32..44, 20-25mm recess]
  z=35        ( Motors  )  [x=83..117]            [LM2596/Caps z=8..26]\
  z=18  [BUMP]( d=37mm  )  +==GI BASE (0.7mm)==[ML/FL]-----\  20° GI plow (1.0mm)
  z=5   ------\__/-[BL/BR]------------------------------\__/\__  z=2.0mm blunt tip
  z=0   -------------------------------------------------------  Dohyo Floor
        x=0   x=60(axle)     x=83..117         x=135  x=160 x=170  x=220
```

```text
FRONT VIEW (Y = -115 right -> Y = +115 left; Z = 0 floor -> Z = 84 max)
  z=84                [==KCD4 SWITCH==]
  z=79      [BTS-R]    [===ESP+PCB===]    [BTS-L]
  z=48  +--+  +---[VL1][VL2][VL3][VL4][VL5]---+  +--+
  z=26  |WH|  +-------------------------------+  |WH| <- 20° GI Plow top edge
  z=14  |EL| /                                 \ |EL|
  z=2   |__|/____[SKID R]___________[SKID L]____\|__| <- z=2.0mm blunt tip
  z=0   --------------------------------------------- Dohyo Floor
        -115  -74               0               +74  +115
```

---

## 2. Drivetrain Trade-Off: 2WD (RWD + Front Skids) vs. 4WD at 1.5 kg

### 2.1 Quantitative Comparison

| Criterion | **2WD RWD + Front Skids (RECOMMENDED)** | 4WD (4× Geared Motors) | 4WD (2× Motors + Belt/Gear Sync) |
|---|---|---|---|
| **Motor + Wheel + Hub Mass** | **446 g** (2×180 g + 2×34 g + 2×9 g) `[SPEC][EST]` | ~892 g (4×180 g + 4×34 g + 4×9 g) `[CALC]` | ~570–620 g (+pulleys, belts, idlers, axles, bearings) `[EST]` |
| **Remaining Budget for Chassis/Battery/Elec** | **1,054 g** (healthy!) | **608 g** (IMPOSSIBLE w/ LiPo 175g + BTS 134g + wiring/baseplate) | ~880–930 g (tight; leaves little GI armor) |
| **Drive Drivers Needed** | 2× BTS7960 (already in BOM) | 4× BTS7960 = **268 g** (or 2× paired) | 2× BTS7960 (already in BOM) |
| **Normal Force on Driven Tires** | **71.9% static → ~90–95% dynamic** during push `[CALC]` | 100% static | 100% static |
| **Turn Scrubbing / Pivot Agility** | **Excellent** — low scrub, front PTFE skids glide at $\mu \approx 0.08–0.12$ | Poor — 4 wide 40 mm tires scrub heavily in spin | Poor — high lateral tire scrub, high stall current on turn |
| **Mechanical Complexity / Risk** | **Very low** — zero belts to slip, zero gears to strip | Medium-High — current/wiring doubles | High — tensioning/alignment errors bind 3D-printed mounts |
| **BOM Alignment** | Matches **2× motors** in BOM | Requires buying +2 motors (+NPR 3,600) | Requires buying GT2 belts, pulleys, bearings, 6 mm axles |

### 2.2 Physics Reality Check & Verdict
At a **1.5 kg cap** using 180 g motors, **4-motor 4WD is physically unbuildable** without dropping down to micro N20/Pololu gearmotors or removing GI armor entirely. Between 2WD and belt-linked 4WD:
- On a **non-magnetic painted wood Dohyo**, Coulomb traction is $F_t = \mu N_{\text{driven}}$.
- During a hard forward push, **dynamic weight transfer shifts weight rearward onto the rear drive axle**, raising 2WD's effective driven normal force from **71.9% toward ~90–95%** of robot weight (Section 5.3). Thus a properly balanced 2WD achieves nearly identical push force to 4WD **while saving ~130–170 g of dead belt/pulley mass, eliminating scrub torque during snap-turns, and keeping 100% compatibility with the 2× motors in the BOM.**
- **BOM Mismatch Flag:** Sankalpa/Rupesh's 2026 BOM lists **4× wheels (`70×40 mm`) and 4× 3D-printed hubs**, but only **2× motors**. **Keep 2× wheels + 2× hubs mounted, and carry the extra 2× as match-day spares** (rubber tears / grub-screw stripping happen often). Do *not* mount unpowered dummy wheels on the front (they add drag, mass, height, and raise the front edge above a wedge).

---

## 3. Material Selection & GI Sheet Gauge Calculation

### 3.1 Real GI Sheet Weight Table ($\rho = 7.85\text{ g/cm}^3$ `[SPEC]`, zinc adds ~1.5–3% marginal mass)

Geometry areas used `[CALC]`:
- **Hybrid T-shape baseplate w/ 15 mm bent flanges & lightening slots**: **`260.8 cm²`** (`140×150 mm` bay + `2×44×35 mm` plow wings − `28 cm²` slots + `48 cm²` side/rear L-flanges).
- **Front passive plow (`228 × 64 mm` slope)**: **`145.9 cm²`**.
- **Full closed GI box (`228 × 215 × 75 mm`, minus two `45×75 mm` wheel slots)**: **`1,577.4 cm²`**.

| Gauge | Thickness (mm) | Areal Density ($\text{kg/m}^2$) | T-Baseplate (`260.8 cm²`) | Front Plow (`145.9 cm²`) | **Hybrid GI Subtotal** | Full GI Box (`1,577.4 cm²`) | Verdict at 1.5 kg Cap |
|---|---:|---:|---:|---:|---:|---:|---|
| 24G (thin) | 0.60 | 4.71 | 122.8 g | 68.7 g | 191.6 g | 743.0 g | Base flexes unless heavily flanged; plow dents |
| **24G (std)** | **0.70** | **5.50** | **143.3 g** | 80.2 g | 223.5 g | 866.8 g | **BEST BASEPLATE** (with 15 mm bent flanges) |
| 22G | 0.80 | 6.28 | 163.8 g | 91.6 g | 255.4 g | 990.6 g | Good alternate baseplate (+20.5 g) |
| **20G** | **1.00** | **7.85** | 204.7 g | **114.5 g** | 319.3 g | **1,238.3 g** | **BEST PLOW** (resists bending); full box impossible! |
| 18G | 1.20 | 9.42 | 245.7 g | 137.5 g | 383.1 g | 1,485.9 g | Too heavy for full body or un-lightened base |
| 18G (GSG) | 1.31 | 10.28 | 268.2 g | 150.1 g | 418.3 g | 1,622.1 g | Exceeds 1.5 kg empty box alone |
| 16G | 1.50 | 11.78 | 307.1 g | 171.8 g | 478.9 g | 1,857.4 g | Structural overkill for 1.5 kg class |
| 16G (GSG) | 1.61 | 12.64 | 329.6 g | 184.4 g | 514.0 g | 1,993.6 g | Exceeds weight cap empty |

> **Why a Full GI Sheet Chassis Fails Instantly:** Even a **24G (0.7 mm)** full GI enclosure weighs **`867 g`**, leaving only **`633 g`** for motors (`360 g`), wheels (`68 g`), LiPo (`175 g`), and BTS7960s (`134 g`) = **`737 g`** → **minimum `1,604 g` before a single bolt, wire, or ESP32!** At 20G (1.0 mm) the empty shell alone eats `82.6%` of the entire weight limit.

### 3.2 Hybrid vs. Alternative Materials Comparison (for T-Baseplate `260.8 cm²` + Plow `145.9 cm²`)

| Material Option | Density ($\text{g/cm}^3$) | Baseplate Mass | Plow Mass | Impact Durability | Local Availability (Kathmandu / KEC) | Recommendation |
|---|---:|---:|---:|---|---|---|
| **GI 24G base (0.7 mm) + GI 20G plow (1.0 mm) + PETG top** | **7.85 / 1.27** | **143.3 g** | **114.5 g** | **High** — steel resists denting/peeling; PETG absorbs shock | Hardware shops (Teku/Balkhu) + KEC Makerspace | **PRIMARY PICK** |
| **GI 22G base (0.8 mm) + GI 20G plow (1.0 mm) + PETG top** | 7.85 / 1.27 | 163.8 g | 114.5 g | High (+stiffer floor) | Same as above | Good if 24G unavailable (+20.5 g) |
| **Aluminum 5052/6061 (2.0 mm base)** + GI 20G plow | 2.70 / 7.85 | 140.8 g | 114.5 g | High stiffness-to-weight | Harder to find small offcuts; 4×8 ft sheet expensive | Best upgrade if scrap 2 mm sheet is sourced |
| **Aluminum 1.5 mm base** + Al 2.0 mm plow | 2.70 | 105.6 g | 78.8 g | Moderate (Al plow galls/dents against steel) | Same as above | Lighter (−73 g), softer plow edge |
| **Cast Acrylic / PMMA (3.0 mm)** | 1.18 | 92.3 g | 51.7 g | **Poor** — shatters under sumo corner impacts | Easy (Signage Nepal, ~NPR 100–250/sq ft) | Top service deck cover *only*, never floor/plow |
| **Full 3D-Printed PETG** (3 mm walls, ~60% eff.) | ~0.76 eff. | ~59.6 g | ~33.3 g | Moderate — plow tips snap/delaminate at layer lines | KEC Makerspace | Great for guards/shrouds/hubs/brackets; **never plow edge** |
| **PLA+ (superstructure)** | 1.24 | — | — | Brittle vs impact & softens near motors/sun (**Tg ~60 °C**) | KEC Makerspace | Acceptable *backup* only; **prefer PETG** (Tg ~80 °C, ductile) |

**Selected Architecture:** **Hybrid — 24G (0.7 mm) GI T-baseplate with 15 mm bent upward flanges + 20G (1.0 mm) GI front plow + 3D-printed PETG superstructure (`156 g` total across top deck, guards, bezel, brackets, cradle, and bumper) + 2× PETG wheel hubs (`18 g`).**
*Note on steel sheet bending:* Bend the 15 mm side/rear flanges **upward 90°** along the central bay — the section modulus jumps ~8× over a flat 0.7 mm plate, making it stiffer than a flat 1.5 mm plate at less than half the mass `[CALC]`.

---

## 4. Rule-Legal Passive Front Plow / Wedge Design

### 4.1 Rulebook Compliance Boundaries `[RULE]`
- **Prohibited:** Active weapons, flippers, **lifters that lift an opponent off the floor**, entanglers, sharp edges, hazardous materials, or detaching parts.
- **Compliance Strategy:** Frame and fabricate the front member strictly as a **fixed, passive, blunt-edged protective deflector/plow** — *not* a flipper or lifting scoop. Never sharpen the leading edge to a knife-edge.

### 4.2 Geometry Specification

| Parameter | Value | Calculation / Justification |
|---|---|---|
| **Width** | **228 mm** (`y = -114` to `+114`) | Matches outer wheel span to deflect hits away from drive tires |
| **Horizontal Run** | **60.0 mm** (`x = 160` to `220`) | Fits cleanly inside 220 mm total length (30 mm box clearance) |
| **Slope Angle ($\theta$)** | **20°** (acceptable band: 18°–22°) | Slope length = $60/\cos 20^\circ = \mathbf{63.9\text{ mm}}$; vertical rise = $60\tan 20^\circ = \mathbf{21.8\text{ mm}}$ `[CALC]` |
| **Top Junction Height** | **23.8 mm** (w/ 2.0 mm tip offset) | Below VL53L0X optical axis (`z = 38 mm`) so zero beam occlusion! |
| **Leading Edge Profile** | **Blunted R1.0 mm rounded / folded hem** | 1.0 mm sheet rolled or filed smooth to **2.0 mm flat/radius lip** — passes judges' fingertip sharp-edge check! `[RULE]` |
| **Static Ground Clearance** | **1.5–2.0 mm** (set by front PTFE skids) | Prevents scraping black paint, catching wood seams, or peeling up the 1-inch white tape line |
| **Side Edge Wrap** | **R6 mm chamfered outer corners** | Prevents snagging on the wooden inspection box or opponent chassis edges |
| **Painting / Surface** | **Matte black** on inside/top lip | Reduces stray IR glare into front TCRT5000 & VL53L0X sensors |

### 4.3 Anti-Snag Mounting & Impact Path
- **Mount:** Hinge-free **rigid bolt-on** using **6× countersunk M4 flat-head bolts** + Nyloc nuts into the reinforced double-thickness front GI wing lip (no detaching parts; flush countersunk heads prevent snagging!).
- **Dual Side Gussets:** Two small triangular PETG/GI corner ribs behind `y = ±90 mm` route frontal impact straight into the baseplate flanges instead of bending the plow upward.
- **Anti-Snag Skids:** Two fixed **Ø16–20 mm domed PTFE (or Delrin/UHMW) button skids** bolted underneath at `(x = 170 mm, y = ±90 mm)` keep the blunt lip hovering consistently at `1.5–2.0 mm` above the painted Dohyo—never digging into wood grain or peeling white boundary vinyl.
- **Anti-Ball-Caster Warning:** Standard stamped-steel 15 mm ball casters contain tiny internal micro-bearings (`~30–37 g` each `[SPEC]`) that dent/jam during head-on sumo impacts. **Replace casters with fixed low-friction PTFE/Delrin button skids** (`~8 g` each).

---

## 5. Wheel, Tire Compound & Traction Physics

### 5.1 Tire Compound Comparison on Black-Painted Wood Dohyo

| Tire Material / Shore Hardness | Typical $\mu_s$ (Painted Wood) | Availability in Kathmandu | Pros / Cons |
|---|---:|---|---|
| Hard plastic / nylon (bare rim) | `0.30 – 0.40` `[EST]` | — | **Unacceptable** — spins helplessly on wood |
| Stock hard robot rubber (`~Shore 60–70A`, dusty) | `0.55 – 0.65` `[EST]` | Included w/ 70×40 mm BOM wheel | Mediocre until thoroughly cleaned |
| Stock rubber (`Shore 60A`, **clean w/ IPA**) | `0.90 – 1.05` `[SPEC]` | Included w/ 70×40 mm BOM wheel | Good baseline; affordable & tear-resistant |
| **Cast Platinum Silicone (`Shore 20A`, clean)** | **`1.20 – 1.30`** `[SPEC]` | **Available locally** (e.g., Makerko.net, NPR ~4,500–5,200/kg) | **BEST realistic upgrade** — high compliance, +30–40% push force! |
| Soft Cast Polyurethane (`Shore 20A`, clean) | `1.30 – 1.75` `[SPEC]` | Hard to source locally (import) | Highest theoretical grip; tears faster under stall |

> **Rule Check — No Sticky Substances:** Wipe tires **only** with **isopropyl alcohol (IPA)** or damp microfiber cloth before rounds to remove wood dust and oil—never apply glues, rosin, or double-sided tape (fails the paper-lift "sticky test" / alters arena `[RULE]`). Cast **~4–6 mm thick Shore 20A sleeves** around slightly undersized 60 mm PETG hub cores to keep final wheel OD at exactly `70 mm`.

### 5.2 Motor Force & Kinematics Check (`70 mm` wheel, `200 RPM`, track `W_t = 188 mm`)
- Wheel radius $R = 0.035\text{ m}$; circumference $C = \pi \times 0.070 = 0.2199\text{ m}$ `[CALC]`.
- Linear no-load speed at `200 RPM`: $v = \pi \cdot 0.070 \cdot 200 / 60 = \mathbf{0.733\text{ m/s}}$ (`73.3 cm/s`) `[CALC]`.
- Crossing time over 1-inch (`25.4 mm`) white boundary line at top speed: $t = 25.4 / 733 = \mathbf{34.7\text{ ms}}$ `[CALC]`.
- In-place 90° pivot arc per wheel on `W_t = 188 mm` track: $s = (\pi/2) \times (188/2) = \mathbf{147.7\text{ mm}}$ → **`~202 ms` no-load / `~252 ms` loaded** at 200 RPM `[CALC]`.

| Motor Variant (all 12V 200RPM, 6mm shaft) | Torque / Motor | Force / Wheel ($T/0.035\text{ m}$) | **Total 2WD Drive Force** | Limiting Regime vs. 1.38 kg Robot |
|---|---:|---:|---:|---|
| JGB37-520 (stall ~2.5 kg·cm) `[SPEC]` | `0.245 N·m` | `7.00 N` | **`14.01 N`** | **Motor-limited** against Shore 20A silicone (`15.34 N`)! |
| Johnson 200RPM Grade-B (rated ~4 kg·cm) `[SPEC]` | `0.392 N·m` | `11.21 N` | **`22.42 N`** | **Traction-limited** (continuous safe!) |
| Johnson 200RPM Grade-B (stall ~10 kg·cm) `[SPEC]` | `0.981 N·m` | `28.02 N` | **`56.04 N`** | **100% traction-limited** (3.7× above slip!) |
| High-Torque 200RPM (stall ~32 kg·cm) `[SPEC]` | `3.138 N·m` | `89.66 N` | **`179.32 N`** | Extreme overkill (+heavy mass; see §6 alert!) |

### 5.3 Static Friction, Dynamic Weight Transfer & Wheelie Limit `[CALC]`
Robot nominal mass $m = 1.3838\text{ kg}$ → Weight $W = m g = \mathbf{13.58\text{ N}}$.
- Wheelbase between drive axle (`x_a = 60 mm`) and front skids (`x_s = 170 mm`): **$L_{\text{wb}} = 110\text{ mm}$**.
- Nominal CG: $x_{\text{cg}} = 90.9\text{ mm}$ (`30.9 mm` ahead of drive axle), giving static loads:
  $$N_{r0} = W \cdot \frac{170 - 90.9}{110} = \mathbf{9.76\text{ N}\;(71.9\%)}, \qquad N_{f0} = \mathbf{3.82\text{ N}\;(28.1\%)}$$
- **Dynamic weight transfer during forward push:** Opponent pushes backward on our front plow at contact height $h_c \approx 18\text{ mm}$. Taking moments about the rear tire contact patch:
  $$N_r = N_{r0} + \frac{F_{\text{push}} \cdot h_c}{L_{\text{wb}}}, \qquad N_f = N_{f0} - \frac{F_{\text{push}} \cdot h_c}{L_{\text{wb}}}$$
  - **Self-consistent slip limit:** $F_{\text{slip}} = \dfrac{\mu N_{r0}}{1 - \mu (h_c / L_{\text{wb}})}$
  - **Nose-lift (wheelie) threshold** ($N_f = 0$): $F_{\text{wheelie}} = \dfrac{N_{f0} \cdot L_{\text{wb}}}{h_c} = \dfrac{3.82 \times 110}{18} = \mathbf{23.31\text{ N}}$

| Tire Compound / Condition | $\mu_s$ | Push Force (No Weight Transfer) | Push Force (w/ Dynamic WT, $h_c=18\text{ mm}$) | Effective Max ($< F_{\text{wheelie}} = 23.31\text{ N}$) | Failure Mode |
|---|---:|---:|---:|---:|---|
| Hard Plastic / Nylon | 0.35 | 3.42 N | 3.62 N | **3.62 N** | Tire slip |
| Hard Rubber Shore 70A (dusty) | 0.55 | 5.37 N | 5.90 N | **5.90 N** | Tire slip |
| Stock Rubber Shore 60A (clean) | 0.90 | 8.78 N | 10.30 N | **10.30 N** | Tire slip |
| **Silicone Shore 20A (clean)** | **1.25** | **12.20 N** | **15.34 N** | **15.34 N** | **Tire slip (+49% vs stock!)** |
| Soft PU Shore 20A (clean) | 1.50 | 14.64 N | 19.40 N | **19.40 N** | Tire slip (safe below 23.3 N!) |

> **Key Insight:** Never push static rear load past **~76–78%**! At 80%+ rear load, $F_{\text{wheelie}}$ drops below tire slip — causing the front plow to pitch up and let the opponent slip *underneath* us. Our **71.9% rear / 28.1% front** target extracts strong dynamic transfer with generous anti-wheelie margin (`23.31 N` vs `15.34 N` slip).

### 5.4 Match-Day Tire Cleaning Protocol
1. Wipe both drive tires with **70–99% IPA on a lint-free cloth** 2 minutes before each round; dry for 30 s.
2. Perform a **paper-lift check** (robot lifted off A4 sheet must NOT lift the paper) to confirm zero sticky residue `[RULE]`.
3. Wipe front PTFE skids dry so dust does not accumulate between skid and Dohyo.

---

## 6. Bottom-Up Mass Budget & CG Verification

All masses are **mounted** weights in grams (`[SPEC]` = datasheet/BOM, `[CALC]` = geometry×density, `[EST]` = typical hobby measurement). Spares kept off-robot (`2` extra wheels/hubs, `1` spare BTS7960, `1` spare ESP32-S3, extra TCRT5000s) are **excluded** from match weight.

| Subsystem | Component (Mounted Qty) | Low (g) | Nominal (g) | High (g) | Tag | $x_i$ (mm) | $z_i$ (mm) |
|---|---|---:|---:|---:|---|---:|---:|
| **Structure** | GI T-baseplate w/ 15 mm flanges & slots (`24G / 0.7 mm`, `260.8 cm²`) | 133.1 | 143.3 | 163.8 | `[CALC]` | 92.0 | 6.5 |
| **Structure** | GI front plow w/ blunted lip (`20G / 1.0 mm`, `145.9 cm²`) | 91.6 | 114.5 | 120.3 | `[CALC]` | 192.0 | 14.0 |
| **Structure** | PETG top deck + wheel arch guards (`2 mm`, 25% gyroid) | 60.0 | 72.0 | 84.0 | `[EST]` | 92.0 | 48.0 |
| **Structure** | PETG front sensor bezel (`20–25 mm` recess) + light-block skirts | 22.0 | 28.0 | 34.0 | `[EST]` | 148.0 | 26.0 |
| **Structure** | PETG rear bumper + switch pocket + LiPo cradle w/ Velcro strap | 24.0 | 32.0 | 40.0 | `[EST]` | 36.0 | 26.0 |
| **Structure** | PETG motor clamps (`2×`) + sensor brackets | 18.0 | 24.0 | 30.0 | `[EST]` | 60.0 | 24.0 |
| *Subtotal* | *Structure* | *348.7* | *413.8* | *472.1* | | | |
| **Drivetrain** | 12V 200RPM geared motors (`2×`, 6 mm side shaft, BOM `180 g` ea) | 328.0 | 360.0 | 370.0 | `[SPEC]` | 60.0 | 35.0 |
| **Drivetrain** | `70×40 mm` wheels w/ rubber tires (`2×` mounted) | 60.0 | 68.0 | 76.0 | `[SPEC]` | 60.0 | 35.0 |
| **Drivetrain** | PETG 6 mm D-bore wheel hubs w/ grub screws (`2×`) | 14.0 | 18.0 | 22.0 | `[EST]` | 60.0 | 35.0 |
| **Drivetrain** | Low-profile front PTFE/Delrin button skids (`2×`, M4) | 10.0 | 16.0 | 22.0 | `[EST]` | 170.0 | 3.5 |
| *Subtotal* | *Drivetrain* | *412.0* | *462.0* | *490.0* | | | |
| **Power** | 3S 11.1V 2200mAh LiPo soft-pack | 165.0 | 175.0 | 190.0 | `[SPEC]` | 100.0 | 19.0 |
| **Power** | XT60 pair + KCD4 20–30A rocker kill switch | 18.5 | 21.5 | 25.0 | `[SPEC]` | 25.0 | 62.0 |
| **Power** | Inline 25A fuse holder + 14/16/24 AWG silicone harness | 30.0 | 38.0 | 48.0 | `[SPEC][EST]` | 95.0 | 24.0 |
| **Power** | Bulk caps (`2×1000 µF` + `470 µF`) + Schottky protection diode | 9.0 | 12.0 | 15.0 | `[EST]` | 127.0 | 17.0 |
| *Subtotal* | *Power* | *222.5* | *246.5* | *278.0* | | | |
| **Electronics** | BTS7960 motor drivers (`2×` mounted, w/ heatsink) | 132.0 | 134.0 | 136.0 | `[SPEC]` | 107.0 | 57.5 |
| **Electronics** | ESP32-S3 DevKitC N16R8 (`1×` mounted) | 12.0 | 15.0 | 18.0 | `[SPEC]` | 60.0 | 65.0 |
| **Electronics** | LM2596 5V buck converter (`1×` mounted) | 11.0 | 11.0 | 12.0 | `[SPEC]` | 129.5 | 15.0 |
| **Electronics** | Carrier perfboard + headers + LEDs + start button | 14.0 | 20.0 | 26.0 | `[EST]` | 60.0 | 62.0 |
| **Electronics** | `74HCT244` 3.3→5 V buffer + `PCF8574` I2C expander (`0x20`) | 3.0 | 4.0 | 6.0 | `[EST]` | 60.0 | 62.0 |
| **Electronics** | 4-pos DIP switch + `TSOP38238` IR start receiver | 2.5 | 4.0 | 6.0 | `[EST]` | 27.0 | 65.0 |
| **Electronics** | LiPo voltage alarm / active piezo buzzer | 8.0 | 10.0 | 12.0 | `[EST]` | 27.0 | 64.0 |
| *Subtotal* | *Electronics* | *182.5* | *198.0* | *216.0* | | | |
| **Sensors** | VL53L0X ToF modules (`5×` mounted) | 2.5 | 6.5 | 8.0 | `[SPEC]` | 146.0 | 38.0 |
| **Sensors** | TCRT5000 IR edge modules (`6×` mounted: `FL,FR,ML,MR,BL,BR`) | 18.0 | 23.0 | 27.0 | `[SPEC]` | 90.0 | 8.0 |
| *Subtotal* | *Sensors (Aligned Lean Baseline)* | *20.5* | *29.5* | *35.0* | | | |
| **Fasteners** | M3/M4 steel bolts, Nyloc nuts, standoffs, zip ties, heat-shrink | 24.0 | 34.0 | 44.0 | `[SPEC][EST]` | 92.0 | 22.0 |
| **TOTAL** | **Baseline Mounted Robot (Lean, 6× TCRT + 5× VL53L0X)** | **1,210.2** | **1,383.8** | **1,535.1** | `[CALC]` | **90.9** | **30.3** |
| **MARGIN** | **vs. 1,500.0 g Competition Limit `[RULE]`** | **+289.8** | **+116.2** | **−35.1** | | | |

> **CRITICAL — Motor Weight Sensitivity Alert (`giganepal.com` High-Torque 32 kg·cm Variant):**
> **The BOM lists `180 g` per motor, which matches the Johnson Grade-B 200RPM (`10 kg·cm`) motor — NOT necessarily the heavy-duty `32 kg·cm` High-Torque motor, which can weigh `220–320 g` each `[UNVERIFIED]`.** Weigh actual motors before cutting chassis plates!
> - **180 g ea** (`+0 g` vs BOM): **`1,383.8 g` nominal (`+116.2 g` margin — PASS)**
> - **220 g ea** (`+80 g`): **`1,463.8 g` (`+36.2 g` margin — TIGHT; requires trimming PETG/heatsinks)**
> - **250 g ea** (`+140 g`): **`1,523.8 g` (`−23.8 g` — OVER LIMIT; must swap drivers/baseplate!)**
> - **300 g ea** (`+240 g`): **`1,623.8 g` (`−123.8 g` — ILLEGAL)**
> - **320 g ea** (`+280 g`): **`1,663.8 g` (`−163.8 g` — ILLEGAL)**
> *(Mitigation if >220 g motors are bought: swap `2× BTS7960` (`134 g`) for a single dual-channel driver such as Cytron MDD10A (~`40 g`, **−94 g**), or switch the GI baseplate to 1.5 mm Al (**−38 g**).)*

> **High-Case Note:** Simultaneous worst-case tolerances across *every* row (`1,535.1 g`) would exceed `1,500 g` by `35 g`. Track real mass after each sub-assembly build (weigh-as-you-go!) and trim PETG infill (`25% → 15%` on top deck) or drop `2×` mid-side TCRT5000 (`−8 g`) if actual build approaches `1,440 g`.
> **Optional Add-Ons:** Adding `2× HC-SR04` (`+19.0 g`) + `2nd LM2596` (`+11.0 g`) pushes Nominal to **`1,413.8 g` (`+86.2 g` margin)** — leaves zero buffer for heavier motors!

*Note on GI sheet row tolerances:* Baseplate Low = 0.65 mm (`133.1 g`), Nom = 0.70 mm / 24G (`143.3 g`), High = 0.80 mm / 22G (`163.8 g`). Plow Low = 0.80 mm (`91.6 g`), Nom = 1.00 mm / 20G (`114.5 g`), High = 1.05 mm (`120.3 g`, zinc coating allowance).

---

## 7. Fabrication & Mounting Checklist

### 7.1 Dimensional & Print Tolerances
- **GI cutting/bending:** Sheet tolerances `±0.5 mm`; add **`+1.0 mm` bend allowance per 90° bend** on 0.7–1.0 mm sheet. Deburr every cut edge with a flat file + emery cloth before fitting.
- **PETG 3D-printing (KEC Makerspace):** 0.4 mm nozzle, 0.20 mm layer height, **4 wall perimeters**, **25% gyroid infill** (top deck/guards), **100% infill** on wheel hubs & motor clamps. Print clearance: **`+0.3 mm`** sliding fits, **`+0.2 mm`** press/heat-set pockets, **`+0.4 mm`** around M3/M4 pass-through holes.
- **Wheel hub (`6 mm` D-shaft):** Include a **brass/steel M3 grub screw bearing against a flat face** (OR embedded M3 hex nut captive in a printed side pocket — **never thread steel grub screws directly into bare PETG**; it strips on the first stall!). Use a **cross-pin (`Ø2 mm`)** if using 32 kg·cm motors.

### 7.2 Thread-Locking, Thermal Isolation & Vibration Isolation
- Use **Nyloc nuts** (DIN 985) on every chassis/plow/motor structural bolt; add **medium-strength blue threadlocker (Loctite 242 / local equivalent)** on motor-faceplate M3 screws and wheel hub grub screws (**keep threadlocker off PETG/acrylic — it causes stress cracking**; use Nyloc/heat-set inserts on plastics!).
- Keep the **2 mm vented PETG shelf (`z = 33–35 mm`)** installed between the **LiPo soft-pack (`z ≤ 30.5 mm`)** and **BTS7960 aluminum heatsinks (`z ≥ 36 mm`)** — never let bare heatsink fins press against LiPo foil pouch!
- Place **2 mm neoprene / closed-cell EVA foam** pads under the **LiPo battery** and beneath the **ESP32-S3 carrier PCB standoffs** to isolate high-frequency motor vibration and impact shocks.
- Strain-relieve all motor lead wires and XT60 battery cables with **zip ties anchored to chassis tabs** (`10 mm` slack loop near connectors) so hits never yank solder pads.

### 7.3 Quick Battery Swap & Safety Access
- LiPo sits inside an open-top **PETG cradle** with **20 mm Velcro hook-and-loop strap** (no zip ties!) — swap between best-of-3 rounds in **< 20 seconds**.
- Top deck uses **4× thumb/captive M3 screws** (or rear slide-tab + 2 front M3 screws) for fast access to balance lead, fuse, and USB-C port.
- **KCD4 Emergency Kill Switch** sits flush in its top-rear collar pocket (`z = 50–84 mm`), **bright red**, unambiguously labeled `KILL / OFF`, reachable by a judge's finger from outside the robot while protected from accidental opponent flipping `[RULE]`.

### 7.4 Light-Blocking Sensor Skirts & Edge-Sensor Ride Height
- **TCRT5000 Edge Sensors (`6×`: `FL, FR, ML, MR, BL, BR`):** Mount inside **matte-black PETG vertical shrouds** (3 sides + rear baffle reaching down to **`z = 3.0–3.5 mm`** floor clearance) to block overhead arena spotlights, camera flashes, and adjacent sensor reflections.
- **Ride height target (aligned w/ `@strategy-fsm` & `@elec-bom-audit`):** IR emitter/phototransistor lens face at **`z = 5.0–7.0 mm`** above black wood (optimal peak reflection curve when run on **3.3 V** supply; avoids wood-grain drag while giving crisp black-vs-white contrast on the 25.4 mm boundary line!).
- **VL53L0X ToF Sensors (`5×`):** Recess **`20–25 mm` behind matte-black angled baffles** (prevents ST's `~30 mm` minimum range blind zone / SPAD saturation when flush against an opponent plow, protects the `4.4 × 2.4 mm` glass window from scraping, blocks oblique arena glare, and stops adjacent IR cross-talk across `[-65°, -26°, 0°, +26°, +65°]`). **Clean lens with dry lens tissue** before rounds; never paint/varnish over window.

### 7.5 Final Pre-Inspection Checklist (Day Before Yantra X)
- [ ] Pass **250 × 250 × 250 mm wooden box test** (drops in smoothly, no pushing/tilting, all wires tucked).
- [ ] Calibrated scale mass **≤ 1,450 g** (leaves ≥ 50 g buffer against competition scale discrepancy; **hard limit 1,500 g**).
- [ ] Fingertip sweep of GI plow lip & all corners — zero burrs, zero sharp edges, zero loose/detaching parts.
- [ ] Kill switch immediately cuts **all** motor + logic power under load; zero RF/wireless link active.
- [ ] Wheel IPA wipe + A4 paper-lift sticky test passed.
- [ ] Edge sensors (`6×` at `5–7 mm` height, `3.3 V`) bench-calibrated on black matte paint + 1-inch white vinyl/paint strip at **competition lighting**.

---

## 8. Open Questions for Rupesh & Sankalpa + Tech Doc Mapping

### 8.1 Verify BEFORE Cutting GI Sheet Metal `[UNVERIFIED]`
1. **Exact motor model, length & mass from `giganepal.com`:** Weigh actual motors immediately! Is the NPR 1,800 motor the **Johnson Grade-B 200RPM (`10 kg·cm`, ~180 g)**, the **JGB37-520 (`2.5 kg·cm`)**, or the **High-Torque `32 kg·cm` (`220–320 g`!)**? *(If >220 g each, chassis mass hits ≥1,464 g and BTS7960 swap or Al baseplate becomes mandatory!)*
2. **Wheel count & tire durometer:** Confirm **2× mounted + 2× spare** on `70×40 mm` wheels, and inspect actual rubber Shore hardness / rim profile upon purchase (do tires peel off cleanly if we cast Shore 20A silicone?).
3. **GI sheet gauge & price at hardware shop:** Ask specifically for **24G (0.7 mm)** + **20G (1.0 mm)** plain GI sheet (also check if they sell smaller `30×60 cm` offcuts instead of a full `100×100 cm` / `80×80 cm` sheet — we only need **`~0.041 m²`**, less than **5% of a 1 m² sheet**!).
4. **Actual KEC Makerspace filament stock:** Confirm **PETG (matte black)** is available instead of PLA+, plus brass M3 heat-set inserts.
5. **Confirm cross-doc hardware finalization:** Replacing NPR 20 power switch with **KCD4 20–30A DPST rocker**, keeping **6× TCRT5000** (`FL, FR, ML, MR, BL, BR`) on 3.3 V, **5× VL53L0X** at `[-65°, -26°, 0°, +26°, +65°]`, **0× active HC-SR04**, and adding **`PCF8574` + `74HCT244` + active piezo buzzer + bulk caps**.
6. **Start module window:** Rear-top deck slot at `(x = 16..38, y = +22..+60, z = 56..74)` already houses the `TSOP38238` IR receiver + 4-bit DIP + start button; drill a `10×10 mm` smoked-clear window above it if RAN confirms IR start.

### 8.2 Mapping to Yantra X Section 13 Technical Documentation (Items 3–4)

| Sec 13 Tech Doc Item | Content Provided by This Document |
|---|---|
| **Item 3 — Mechanical Design & Chassis** | Envelope (`220×230×84 mm`), verified collision-free 3D coordinates & ASCII Top/Side/Front views (§1.3–1.4), 2WD-vs-4WD trade-off (§2), Hybrid GI (`24G/20G`) + PETG structural rationale & gauge weight table (§3), passive blunted `20°` plow compliance proof (§4), `20–25 mm` ToF recess + `5–7 mm` TCRT skirts + thermal shelf checklist (§7). |
| **Item 4 — Weight Distribution & Materials** | Full bottom-up Low/Nom/High mass budget (`1,383.8 g` nom, `+116.2 g` margin vs `1,500 g`, incl. motor-weight sensitivity alert) (§6), CG coordinates (`x=90.9 mm`, `z=30.3 mm`, `71.9/28.1` split), tire $\mu_s$ table, dynamic weight transfer & wheelie stability proof (`F_wheelie = 23.31 N`) (§5.3), material density/durability justification (§3.2). |
