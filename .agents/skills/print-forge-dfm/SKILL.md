---
name: print-forge-dfm
description: Practical FDM 3D printing and DFM guidelines (PETG/PLA+/TPU) for robotics brackets, motor mounts, sensor shrouds, and wheel hubs. Portable team checklist with no machine-specific paths.
---

# Robotics 3D Printing & DFM Checklist

## 1. Material Selection
- **PETG (Recommended for chassis/mounts):** Better impact toughness and heat tolerance (`> 70 °C` vs PLA softening `~50–55 °C` near motors & BTS7960 heatsinks). Use **matte black** for sensor shrouds/baffles to minimize IR reflection.
- **TPU 95A (Optional):** Bumper strips or vibration dampers. (For Dohyo grip tires, Shore A20 silicone beats TPU.)
- **Avoid PLA** directly touching motors, voltage regulators, or LiPo thermal shelves.

## 2. Structural Strength (Combat Sumo Loads)
- **Walls matter more than infill:** Print load-bearing mounts and hub flanges with **`≥ 4–5` perimeters** and `30–50%` gyroid/grid infill (`0.4 mm` nozzle, `0.16–0.20 mm` layer height).
- **Motor Shaft Hubs (`6 mm` shaft, `32 kg·cm` stall ≈ `3.14 N·m`):** Do **not** rely on bare PETG or printed threads. Use **captive steel M3 hex nuts + radial cross-pin** or **metal 6 mm hub couplings**.
- **Orient layers against impact:** Never put thin vertical tabs in Z-axis tension (delamination). Orient sensor brackets and plow ribs so forces push along XY layers.

## 3. Tolerances & Fit Coupons
Always print a **10–15 min notched test coupon** before committing to a long full-chassis print:
- Starting FDM clearances (`0.4 mm` nozzle, tune to your printer):
  - Tight press-fit: `0.05–0.12 mm` per side
  - Sliding fit / sensor slot: `0.20–0.30 mm` per side
  - M3 / M4 clearance holes: `Ø3.3–3.4 mm` / `Ø4.3–4.4 mm`
  - Captive M3 hex nut trap: `~5.6–5.7 mm` across flats (measure actual nut with calipers!)
- Design **`≤ 45°` overhangs** and chamfers to eliminate heavy supports near sensor baffles.

## 4. Pre-Slice Verification Checklist
- Manifold / watertight closed STL (no inverted normals, zero floating shells).
- Dimensions verified in **mm** and checked against the `250 × 250 × 250 mm` competition box envelope.
- Record **actual weighed mass** of every printed part (`0.1 g` scale) into `docs/chassis-mech.md`.
- Keep `.gcode` and `.3mf` **out of Git** (`.gitignore` already blocks them); commit parametric source (`.FCStd`/`.step`/`.py`) and small STLs only.
