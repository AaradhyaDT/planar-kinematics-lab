# Technical Documentation (Yantra X Section 13)

Mandatory **3–5 page A4 PDF** (`[TeamName_CompetitionName.pdf]`) covering all **11 required Yantra X Section 13 topics**.

- **Print-ready template:** [`sec13-print.html`](sec13-print.html) — zero-CDN, A4 print stylesheet (`@page { size: A4; margin: 14mm; }`) with inline monochrome emblem, power-bus & Priority FSM (`P0–P8`) vector diagrams, and highlighted `[TO MEASURE]` / `[INSERT PHOTO]` callout boxes.
- **Markdown reference draft:** [`sec13-draft.md`](sec13-draft.md) — plain-text baseline aligned with `docs/verifier-report.md`.
- **Checklist skill:** `.agents/skills/sec13-tech-doc/SKILL.md`.

## Pre-Submission Workflow

1. **Fill in Team & Bench Measurements in `sec13-print.html`:**
   - Replace `[TEAM NAME]`, `[ROBOT NAME]`, and `[Member 1..4]` in Section 1 & Header.
   - Replace every `[TO MEASURE]` badge in Sections 2 and 9 with real readings from the final inspection-ready robot:
     - Final digital-scale mass (`≤ 1,450 g` target, `≤ 1,500 g` hard limit).
     - Measured motor no-load RPM, free/stall current, and unit mass.
     - Venue-lit `TCRT5000` black vs. white `ADC1` readings at `3.3 V` and `10/10` edge-stop verification.
     - 2D Dohyo simulation win rate and `0%` self-ring-out result.
     - `25 × 25 × 25 cm` wooden box clearance and under-load KCD4 kill-switch cut check.
2. **Insert Required Photographs & Proof:**
   - Replace each `[INSERT PHOTO]` / `[INSERT DRAWING]` slot with high-DPI images (`<img>` with `style="width:100%;height:auto;"`) for:
     - Top / Side / Front CAD orthographic drawings (`cad/`).
     - Assembled robot front 3/4 and open-chassis wiring/thermal-shelf photos.
     - `25 × 25 × 25 cm` box fit and digital scale mass proof photo.
     - Terminal screenshot of `nm firmware.elf | grep -E "esp_wifi|esp_bt|ble_"` returning empty output.
3. **Export to PDF (3–5 Pages Strictly):**
   - Open `tech-doc/sec13-print.html` directly in **Google Chrome** or **Microsoft Edge**.
   - Click **Print / Save PDF** (or press `Ctrl+P`).
   - Select **Destination:** `Save as PDF`, **Paper size:** `A4`, **Margins:** `Default` (the stylesheet enforces `14 mm`), and enable **Background graphics**.
   - Confirm the preview is strictly **3–5 pages** with no clipped diagrams or orphaned headings.
   - Save as `[TeamName_CompetitionName.pdf]` and proofread against the physical inspection robot before emailing the organizers.
