#!/usr/bin/env python3
"""Generate a crisp 1200x630 Open Graph / Twitter Card PNG for planar-kinematics-lab.

Supersamples at 2x (2400x1260) and downsamples with LANCZOS for clean
anti-aliased geometry and typography. Uses only Pillow and system fonts.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Tuple

from PIL import Image, ImageDraw, ImageFont

REPO_ROOT = Path(__file__).resolve().parent.parent
OUT_PATH = REPO_ROOT / "site" / "og-card.png"

S = 2  # Supersampling scale
W, H = 1200 * S, 630 * S

BG = (15, 18, 22)          # #0f1216
PANEL = (22, 27, 34)       # #161b22
BORDER = (42, 51, 64)      # #2a3340
TEXT = (230, 237, 243)     # #e6edf3
MUTED = (139, 152, 168)    # #8b98a8
CYAN = (56, 189, 248)      # #38bdf8
CYAN_SOFT = (28, 72, 98)   # subtle beam glow blend on PANEL
AMBER = (245, 158, 11)     # #f59e0b
GREEN = (34, 197, 94)      # #22c55e


def load_font(candidates: Tuple[str, ...], size: int) -> ImageFont.ImageFont:
    for name in candidates:
        p = Path("C:/Windows/Fonts") / name
        if p.is_file():
            return ImageFont.truetype(str(p), size)
        p2 = Path("/usr/share/fonts/truetype/dejavu") / name
        if p2.is_file():
            return ImageFont.truetype(str(p2), size)
    return ImageFont.load_default()


def generate(out_path: Path = OUT_PATH) -> Path:
    img = Image.new("RGB", (W, H), BG)
    dr = ImageDraw.Draw(img)

    # Outer subtle frame card
    pad = 28 * S
    dr.rounded_rectangle(
        [pad, pad, W - pad, H - pad],
        radius=28 * S,
        fill=BG,
        outline=BORDER,
        width=2 * S,
    )

    # Faint coordinate grid inside left visual bay
    grid_step = 40 * S
    for gx in range(pad + grid_step, 500 * S, grid_step):
        dr.line([(gx, pad + 2 * S), (gx, H - pad - 2 * S)], fill=(21, 26, 33), width=1 * S)
    for gy in range(pad + grid_step, H - pad, grid_step):
        dr.line([(pad + 2 * S, gy), (485 * S, gy)], fill=(21, 26, 33), width=1 * S)

    # ---- Left Visual: Dohyo + Tawara + 20-deg Wedge + 5x VL53L0X ToF Fan ----
    cx, cy = 272 * S, 315 * S
    r_dohyo = 178 * S

    # Outer dark shadow halo
    dr.ellipse(
        [cx - r_dohyo - 10 * S, cy - r_dohyo - 10 * S, cx + r_dohyo + 10 * S, cy + r_dohyo + 10 * S],
        fill=(18, 22, 28),
        outline=BORDER,
        width=2 * S,
    )
    # Dohyo interior + white Tawara ring
    dr.ellipse(
        [cx - r_dohyo, cy - r_dohyo, cx + r_dohyo, cy + r_dohyo],
        fill=PANEL,
        outline=TEXT,
        width=11 * S,
    )
    # Inner subtle starting-square reference ticks
    sq = 58 * S
    dr.rectangle([cx - sq, cy - sq, cx + sq, cy + sq], outline=(38, 46, 58), width=2 * S)

    # Amber edge-alert arc on bottom-right perimeter (edge rejection cue)
    dr.arc(
        [cx - r_dohyo, cy - r_dohyo, cx + r_dohyo, cy + r_dohyo],
        start=28,
        end=98,
        fill=AMBER,
        width=11 * S,
    )

    # 5-beam VL53L0X ToF laser fan [-65, -26, 0, +26, +65] deg pointing up (-90 deg)
    bx, by = cx, cy + 16 * S
    beam_len = 138 * S
    for deg in (-65, -26, 0, 26, 65):
        ang = math.radians(-90 + deg)
        tx = bx + beam_len * math.cos(ang)
        ty = by + beam_len * math.sin(ang)
        # Soft outer beam
        dr.line([(bx, by), (tx, ty)], fill=CYAN_SOFT, width=7 * S)
        # Crisp core laser
        dr.line([(bx, by), (tx, ty)], fill=CYAN, width=2 * S if deg != 0 else 3 * S)
        # Range tip dot
        tr = (4 if deg != 0 else 5) * S
        dr.ellipse([tx - tr, ty - tr, tx + tr, ty + tr], fill=CYAN)

    # Opponent silhouette dot inside front center beam
    ox, oy = cx, cy - 118 * S
    or_ = 16 * S
    dr.ellipse([ox - or_, oy - or_, ox + or_, oy + or_], fill=BG, outline=AMBER, width=3 * S)

    # Sumo bot blunt 20-deg wedge silhouette
    wedge = [
        (cx - 46 * S, cy + 56 * S),
        (cx + 46 * S, cy + 56 * S),
        (cx + 38 * S, cy + 8 * S),
        (cx - 38 * S, cy + 8 * S),
    ]
    dr.polygon(wedge, fill=TEXT)
    # Center cyan emitter nose bar
    dr.rounded_rectangle(
        [cx - 18 * S, cy + 12 * S, cx + 18 * S, cy + 19 * S],
        radius=3 * S,
        fill=CYAN,
    )
    # Rear wheels
    dr.rounded_rectangle([cx - 56 * S, cy + 28 * S, cx - 44 * S, cy + 58 * S], radius=3 * S, fill=BG, outline=TEXT, width=2 * S)
    dr.rounded_rectangle([cx + 44 * S, cy + 28 * S, cx + 56 * S, cy + 58 * S], radius=3 * S, fill=BG, outline=TEXT, width=2 * S)
    # Edge sensor dot
    dr.ellipse([cx - 5 * S, cy + 72 * S, cx + 5 * S, cy + 82 * S], fill=AMBER)

    # ---- Right Column Typography ----
    tx0 = 516 * S
    f_mono = load_font(("consolab.ttf", "DejaVuSansMono-Bold.ttf"), 17 * S)
    f_mono_sm = load_font(("consola.ttf", "DejaVuSansMono.ttf"), 16 * S)
    f_h1 = load_font(("segoeuib.ttf", "arialbd.ttf", "DejaVuSans-Bold.ttf"), 56 * S)
    f_sub = load_font(("segoeui.ttf", "arial.ttf", "DejaVuSans.ttf"), 23 * S)
    f_pill = load_font(("segoeuib.ttf", "arialbd.ttf", "DejaVuSans-Bold.ttf"), 17 * S)

    # Eyebrow rule + kicker
    dr.rectangle([tx0, 128 * S, tx0 + 42 * S, 132 * S], fill=CYAN)
    dr.text((tx0 + 54 * S, 118 * S), "PLANAR KINEMATICS LAB", font=f_mono, fill=CYAN)

    # Headline
    dr.text((tx0, 168 * S), "Autonomous Sumo", font=f_h1, fill=TEXT)
    dr.text((tx0, 234 * S), "2D Dohyo Simulator", font=f_h1, fill=TEXT)

    # Subtitle (wrapped cleanly to 2 lines)
    dr.text(
        (tx0, 326 * S),
        "Hybrid 24G/20G GI chassis  ·  Dual-core ESP32-S3 FSM",
        font=f_sub,
        fill=MUTED,
    )
    dr.text(
        (tx0, 360 * S),
        "5× VL53L0X ToF ranging  ·  6× TCRT5000 IR edge rejection",
        font=f_sub,
        fill=MUTED,
    )

    # 3 Spec Pills
    pills = [
        ("220×230×84 mm", CYAN),
        ("1.38 kg nominal", GREEN),
        ("Zero-Install Web Sim", AMBER),
    ]
    px = tx0
    py = 428 * S
    ph = 44 * S
    for label, dot_col in pills:
        bbox = dr.textbbox((0, 0), label, font=f_pill)
        tw = bbox[2] - bbox[0]
        pw = tw + 46 * S
        dr.rounded_rectangle([px, py, px + pw, py + ph], radius=ph // 2, fill=PANEL, outline=BORDER, width=2 * S)
        dot_r = 5 * S
        dx = px + 18 * S
        dy = py + ph // 2
        dr.ellipse([dx - dot_r, dy - dot_r, dx + dot_r, dy + dot_r], fill=dot_col)
        dr.text((px + 31 * S, py + 11 * S), label, font=f_pill, fill=TEXT)
        px += pw + 14 * S

    # Divider + footer URL
    dr.line([(tx0, 520 * S), (1126 * S, 520 * S)], fill=BORDER, width=2 * S)
    dr.text((tx0, 536 * S), "aaradhyadt.github.io/planar-kinematics-lab", font=f_mono_sm, fill=MUTED)

    final_img = img.resize((1200, 630), Image.Resampling.LANCZOS)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    final_img.save(out_path, format="PNG", optimize=True)
    return out_path


if __name__ == "__main__":
    p = generate()
    print(f"[OK] Wrote {p} ({p.stat().st_size} bytes, 1200x630 PNG)")
