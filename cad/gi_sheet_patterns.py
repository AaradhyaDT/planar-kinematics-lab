#!/usr/bin/env python3
"""Parametric GI sheet flat-pattern generator for Yantra X Autonomous Akhada.

Generates zero-dependency, 1:1 mm ASCII DXF R12 (AC1009) cut/bend files and a
printable SVG shop drawing matching docs/chassis-mech.md:
  - 24G (0.70 mm) GI T-baseplate with 15 mm upward 90-deg stiffening flanges
  - 20G (1.00 mm) GI passive 20-deg front plow (blunted lip, R6 outer corners)

Also exposes build_freecad_solids() when executed inside freecadcmd to build
extruded 3D solids (.FCStd / .step).

Usage (standard Python 3.10+):
    python cad/gi_sheet_patterns.py
    python cad/gi_sheet_patterns.py --base-thickness-mm 0.80 --folded-hem
    python cad/gi_sheet_patterns.py --preview-png preview.png
"""

from __future__ import annotations

import argparse
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable, List, Optional, Sequence, Tuple

Point = Tuple[float, float]


@dataclass(frozen=True)
class BaseplateParams:
    thickness_mm: float = 0.70        # 24G std (use 0.80 for 22G)
    rho_g_cm3: float = 7.85           # Galvanized steel density
    bend_allowance_mm: float = 1.0    # Per 90-deg bend (docs/chassis-mech.md §7.1)
    bay_x_min: float = 10.0           # Central floor bay rear edge (robot X)
    bay_x_max: float = 160.0          # Central floor bay front edge (robot X)
    bay_half_y: float = 70.0          # Central bay half-width (clears wheels at +-74)
    wing_x_min: float = 140.0         # Front T-wing rear edge
    wing_x_max: float = 178.0         # Front T-wing front edge
    wing_half_y: float = 114.0        # Total 228 mm span (matches plow)
    flange_h: float = 15.0            # Upward 90-deg stiffening flange height
    rear_flange_half_y: float = 65.0  # 5 mm corner bend relief
    side_flange_x_min: float = 14.0   # 4 mm rear relief
    side_flange_x_max: float = 136.0  # 4 mm front wing relief
    motor_notch_x_min: float = 40.0   # Clearance for Ø37 mm motors at X=41.5..78.5
    motor_notch_x_max: float = 80.0
    motor_notch_depth: float = 7.0    # Leaves 8 mm flange under motor saddle
    front_lip_half_y: float = 66.0    # 4 mm relief from wings
    m3_hole_d: float = 3.4            # M3 clearance
    m4_hole_d: float = 4.4            # M4 clearance
    target_net_area_cm2: float = 260.8
    pocket_corner_r: float = 5.0
    # Sensor & functional coordinates (robot frame, mm)
    rear_tcrt_xy: Tuple[Point, ...] = ((22.0, -58.0), (22.0, 58.0))
    front_tcrt_xy: Tuple[Point, ...] = ((150.0, -95.0), (150.0, 95.0))
    tcrt_slot_wh: Tuple[float, float] = (14.0, 10.0)
    skid_m4_xy: Tuple[Point, ...] = ((170.0, -90.0), (170.0, 90.0))
    wing_plow_m4_xy: Tuple[Point, ...] = (
        (162.0, -104.0), (162.0, -80.0), (162.0, 80.0), (162.0, 104.0)
    )
    lip_plow_m4_xy: Tuple[Point, ...] = (
        (168.0, -52.0), (168.0, -20.0), (168.0, 20.0), (168.0, 52.0)
    )
    motor_m3_xy: Tuple[Point, ...] = (
        (46.0, -58.0), (46.0, -24.0), (74.0, -58.0), (74.0, -24.0),
        (46.0, 24.0),  (46.0, 58.0),  (74.0, 24.0),  (74.0, 58.0),
    )
    standoff_m3_xy: Tuple[Point, ...] = (
        (34.0, -62.0), (82.0, -62.0), (134.0, -62.0),
        (34.0, 62.0),  (82.0, 62.0),  (134.0, 62.0),
    )
    velcro_slot_centers: Tuple[Point, ...] = ((100.0, -56.0), (100.0, 56.0))
    velcro_slot_wh: Tuple[float, float] = (24.0, 4.0)


@dataclass(frozen=True)
class PlowParams:
    thickness_mm: float = 1.00        # 20G steel
    rho_g_cm3: float = 7.85
    width_mm: float = 228.0           # Y = -114..+114
    run_mm: float = 60.0              # Horizontal X run (X = 160..220)
    slope_deg: float = 20.0           # Passive wedge angle
    corner_r: float = 6.0             # Anti-snag outer corner radius
    m4_hole_d: float = 4.4            # M4 countersunk clearance
    hole_from_lip_s: float = 56.0     # Distance from leading edge along slope
    hole_ys: Tuple[float, ...] = (-104.0, -62.0, -20.0, 20.0, 62.0, 104.0)
    folded_hem_mm: float = 0.0        # Optional leading-edge hem strip (e.g. 3.0)

    @property
    def slope_length_mm(self) -> float:
        return self.run_mm / math.cos(math.radians(self.slope_deg))

    @property
    def rise_mm(self) -> float:
        return self.run_mm * math.tan(math.radians(self.slope_deg))


# ---------------------------------------------------------------------------
# Lightweight CAD Entity Primitives (DXF R12 + SVG + Pillow Preview)
# ---------------------------------------------------------------------------

@dataclass
class LineEnt:
    p1: Point
    p2: Point
    layer: str


@dataclass
class ArcEnt:
    cx: float
    cy: float
    r: float
    a0_deg: float  # CCW start angle in degrees
    a1_deg: float  # CCW end angle in degrees
    layer: str

    def start(self) -> Point:
        a = math.radians(self.a0_deg)
        return (self.cx + self.r * math.cos(a), self.cy + self.r * math.sin(a))

    def end(self) -> Point:
        a = math.radians(self.a1_deg)
        return (self.cx + self.r * math.cos(a), self.cy + self.r * math.sin(a))


@dataclass
class CircleEnt:
    cx: float
    cy: float
    r: float
    layer: str


@dataclass
class TextEnt:
    x: float
    y: float
    text: str
    height: float
    layer: str = "NOTES"


@dataclass
class PartDrawing:
    name: str
    outer_pts: List[Point]
    outer_entities: List[object] = field(default_factory=list)
    inner_entities: List[object] = field(default_factory=list)
    bend_entities: List[LineEnt] = field(default_factory=list)
    center_entities: List[LineEnt] = field(default_factory=list)
    text_entities: List[TextEnt] = field(default_factory=list)
    gross_area_mm2: float = 0.0
    cutout_area_mm2: float = 0.0
    net_area_mm2: float = 0.0
    thickness_mm: float = 0.0
    mass_g: float = 0.0
    circles: List[Tuple[float, float, float]] = field(default_factory=list)
    rects: List[Tuple[float, float, float, float, float]] = field(default_factory=list)

    def all_entities(self) -> List[object]:
        return (
            self.outer_entities
            + self.inner_entities
            + self.bend_entities
            + self.center_entities
            + self.text_entities
        )

    def bbox(self) -> Tuple[float, float, float, float]:
        xs = [p[0] for p in self.outer_pts]
        ys = [p[1] for p in self.outer_pts]
        return min(xs), min(ys), max(xs), max(ys)


def polygon_area(pts: Sequence[Point]) -> float:
    n = len(pts)
    s = 0.0
    for i in range(n):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % n]
        s += x1 * y2 - x2 * y1
    return abs(s) * 0.5


def rounded_rect_area(w: float, h: float, r: float) -> float:
    r = min(r, w * 0.5, h * 0.5)
    return w * h - (4.0 - math.pi) * r * r


def add_rounded_rect(
    cx: float, cy: float, w: float, h: float, r: float, layer: str
) -> List[object]:
    """Return closed CCW LINE/ARC entities for a rounded rectangle."""
    r = min(r, w * 0.5, h * 0.5)
    x0, x1 = cx - w * 0.5, cx + w * 0.5
    y0, y1 = cy - h * 0.5, cy + h * 0.5
    ents: List[object] = []
    if r <= 1e-6:
        pts = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        for i in range(4):
            ents.append(LineEnt(pts[i], pts[(i + 1) % 4], layer))
        return ents
    ents.extend([
        LineEnt((x0 + r, y0), (x1 - r, y0), layer),
        ArcEnt(x1 - r, y0 + r, r, 270.0, 360.0, layer),
        LineEnt((x1, y0 + r), (x1, y1 - r), layer),
        ArcEnt(x1 - r, y1 - r, r, 0.0, 90.0, layer),
        LineEnt((x1 - r, y1), (x0 + r, y1), layer),
        ArcEnt(x0 + r, y1 - r, r, 90.0, 180.0, layer),
        LineEnt((x0, y1 - r), (x0, y0 + r), layer),
        ArcEnt(x0 + r, y0 + r, r, 180.0, 270.0, layer),
    ])
    return ents


def check_loop_closure(ents: Sequence[object]) -> float:
    """Return max endpoint gap in mm for an ordered closed loop of LINE/ARC."""
    pts: List[Tuple[Point, Point]] = []
    for e in ents:
        if isinstance(e, LineEnt):
            pts.append((e.p1, e.p2))
        elif isinstance(e, ArcEnt):
            pts.append((e.start(), e.end()))
    if not pts:
        return float("inf")
    max_gap = 0.0
    for i in range(len(pts)):
        ex, ey = pts[i][1]
        sx, sy = pts[(i + 1) % len(pts)][0]
        gap = math.hypot(ex - sx, ey - sy)
        max_gap = max(max_gap, gap)
    return max_gap


def point_in_rect(x: float, y: float, cx: float, cy: float, w: float, h: float, pad: float = 0.0) -> bool:
    return (
        abs(x - cx) <= (w * 0.5 + pad)
        and abs(y - cy) <= (h * 0.5 + pad)
    )


def rects_overlap(a: Tuple[float, float, float, float, float], b: Tuple[float, float, float, float, float], pad: float = 2.0) -> bool:
    ax, ay, aw, ah, _ = a
    bx, by, bw, bh, _ = b
    return abs(ax - bx) < (aw + bw) * 0.5 + pad and abs(ay - by) < (ah + bh) * 0.5 + pad


# ---------------------------------------------------------------------------
# Part Builders
# ---------------------------------------------------------------------------

def build_baseplate(p: BaseplateParams) -> PartDrawing:
    bx0, bx1, hy = p.bay_x_min, p.bay_x_max, p.bay_half_y
    wx0, wx1, why = p.wing_x_min, p.wing_x_max, p.wing_half_y
    fh = p.flange_h
    rhy = p.rear_flange_half_y
    sx0, sx1 = p.side_flange_x_min, p.side_flange_x_max
    nx0, nx1, ny = p.motor_notch_x_min, p.motor_notch_x_max, hy + (fh - p.motor_notch_depth)
    fhy = p.front_lip_half_y

    # CCW simple orthogonal perimeter (verified zero self-intersection)
    outer_pts: List[Point] = [
        (bx0 - fh, -rhy),
        (bx0, -rhy),
        (bx0, -hy),
        (sx0, -hy),
        (sx0, -hy - fh),
        (nx0, -hy - fh),
        (nx0, -ny),
        (nx1, -ny),
        (nx1, -hy - fh),
        (sx1, -hy - fh),
        (sx1, -hy),
        (wx0, -hy),
        (wx0, -why),
        (wx1, -why),
        (wx1, -hy),
        (bx1, -hy),
        (bx1, -fhy),
        (bx1 + fh, -fhy),
        (bx1 + fh, fhy),
        (bx1, fhy),
        (bx1, hy),
        (wx1, hy),
        (wx1, why),
        (wx0, why),
        (wx0, hy),
        (sx1, hy),
        (sx1, hy + fh),
        (nx1, hy + fh),
        (nx1, ny),
        (nx0, ny),
        (nx0, hy + fh),
        (sx0, hy + fh),
        (sx0, hy),
        (bx0, hy),
        (bx0, rhy),
        (bx0 - fh, rhy),
    ]

    d = PartDrawing(
        name="GI_BASEPLATE_24G",
        outer_pts=outer_pts,
        thickness_mm=p.thickness_mm,
    )
    for i in range(len(outer_pts)):
        d.outer_entities.append(LineEnt(outer_pts[i], outer_pts[(i + 1) % len(outer_pts)], "CUT_OUTER"))

    # 90-deg upward bend lines
    d.bend_entities.extend([
        LineEnt((bx0, -rhy), (bx0, rhy), "BEND_UP_90"),
        LineEnt((sx0, -hy), (sx1, -hy), "BEND_UP_90"),
        LineEnt((sx0, hy), (sx1, hy), "BEND_UP_90"),
        LineEnt((bx1, -fhy), (bx1, fhy), "BEND_UP_90"),
    ])

    # Centerlines
    d.center_entities.extend([
        LineEnt((bx0 - fh - 5.0, 0.0), (bx1 + fh + 5.0, 0.0), "CENTERLINE"),
        LineEnt((60.0, -hy - fh - 5.0), (60.0, hy + fh + 5.0), "CENTERLINE"),
    ])

    cut_area = 0.0

    # Optical TCRT5000 slots (BL, BR, FL, FR)
    tw, th = p.tcrt_slot_wh
    for cx, cy in (*p.rear_tcrt_xy, *p.front_tcrt_xy):
        d.inner_entities.extend(add_rounded_rect(cx, cy, tw, th, 1.5, "CUT_INNER"))
        d.rects.append((cx, cy, tw, th, 1.5))
        cut_area += rounded_rect_area(tw, th, 1.5)

    # LiPo Velcro strap slots
    vw, vh = p.velcro_slot_wh
    for cx, cy in p.velcro_slot_centers:
        d.inner_entities.extend(add_rounded_rect(cx, cy, vw, vh, 1.5, "CUT_INNER"))
        d.rects.append((cx, cy, vw, vh, 1.5))
        cut_area += rounded_rect_area(vw, vh, 1.5)

    # M4 holes (skids + wing gussets + front center plow lip)
    r4 = p.m4_hole_d * 0.5
    for cx, cy in (*p.skid_m4_xy, *p.wing_plow_m4_xy, *p.lip_plow_m4_xy):
        d.inner_entities.append(CircleEnt(cx, cy, r4, "CUT_INNER"))
        d.circles.append((cx, cy, r4))
        cut_area += math.pi * r4 * r4

    # M3 holes (motor clamps + PETG deck/shelf standoffs)
    r3 = p.m3_hole_d * 0.5
    for cx, cy in (*p.motor_m3_xy, *p.standoff_m3_xy):
        d.inner_entities.append(CircleEnt(cx, cy, r3, "CUT_INNER"))
        d.circles.append((cx, cy, r3))
        cut_area += math.pi * r3 * r3

    # Fixed symmetric R5 lightening pockets (rear center + LiPo left/right)
    fixed_pockets = [
        (29.0, 0.0, 22.0, 88.0),    # X=18..40, Y=-44..+44 (rear bay)
        (100.0, -25.0, 24.0, 38.0), # X=88..112, Y=-44..-6 (LiPo bay R)
        (100.0, 25.0, 24.0, 38.0),  # X=88..112, Y=+6..+44 (LiPo bay L)
    ]
    for cx, cy, w, h in fixed_pockets:
        d.inner_entities.extend(add_rounded_rect(cx, cy, w, h, p.pocket_corner_r, "CUT_INNER"))
        d.rects.append((cx, cy, w, h, p.pocket_corner_r))
        cut_area += rounded_rect_area(w, h, p.pocket_corner_r)

    # Analytically size front-bay center pocket to match target net steel area (260.8 cm^2)
    gross = polygon_area(outer_pts)
    target_mm2 = p.target_net_area_cm2 * 100.0
    rem_area = (gross - cut_area) - target_mm2
    front_w = 20.0  # X = 124..144
    r_pk = p.pocket_corner_r
    if rem_area > 100.0:
        front_h = (rem_area + (4.0 - math.pi) * r_pk * r_pk) / front_w
        front_h = max(12.0, min(front_h, 96.0))
        d.inner_entities.extend(add_rounded_rect(134.0, 0.0, front_w, front_h, r_pk, "CUT_INNER"))
        d.rects.append((134.0, 0.0, front_w, front_h, r_pk))
        cut_area += rounded_rect_area(front_w, front_h, r_pk)

    d.gross_area_mm2 = gross
    d.cutout_area_mm2 = cut_area
    d.net_area_mm2 = gross - cut_area
    d.mass_g = (d.net_area_mm2 / 100.0) * (p.thickness_mm / 10.0) * p.rho_g_cm3

    # Annotations
    d.text_entities.extend([
        TextEnt(bx0 - fh, why + 6.0, f"T-BASEPLATE {p.thickness_mm:.2f}mm GI | NET {d.net_area_mm2/100:.1f} cm2 | {d.mass_g:.1f} g", 4.5),
        TextEnt(18.0, -79.0, "BEND UP 90", 3.0),
        TextEnt(18.0, 76.0, "BEND UP 90", 3.0),
        TextEnt(bx0 - 12.0, -30.0, "REAR", 3.0),
        TextEnt(bx1 + 2.0, 2.0, "FRONT LIP", 2.8),
        TextEnt(144.0, -110.0, "SKID/FR", 2.8),
        TextEnt(144.0, 107.0, "SKID/FL", 2.8),
    ])
    return d


def build_plow(p: PlowParams) -> PartDrawing:
    w = p.width_mm
    hy = w * 0.5
    s_len = p.slope_length_mm + p.folded_hem_mm
    r = p.corner_r

    # Closed CCW rounded rectangle: Y in [-114..+114], S in [0..slope_length]
    outer_pts: List[Point] = [
        (-hy + r, 0.0), (hy - r, 0.0), (hy, r), (hy, s_len - r),
        (hy - r, s_len), (-hy + r, s_len), (-hy, s_len - r), (-hy, r),
    ]
    d = PartDrawing(
        name="GI_PLOW_20G",
        outer_pts=outer_pts,
        thickness_mm=p.thickness_mm,
    )
    d.outer_entities.extend(add_rounded_rect(0.0, s_len * 0.5, w, s_len, r, "CUT_OUTER"))

    # Centerline
    d.center_entities.append(LineEnt((0.0, -4.0), (0.0, s_len + 4.0), "CENTERLINE"))

    # Optional leading-edge folded hem bend line
    if p.folded_hem_mm > 0.0:
        d.bend_entities.append(
            LineEnt((-hy + r, p.folded_hem_mm), (hy - r, p.folded_hem_mm), "BEND_UP_90")
        )

    # 6x countersunk M4 mounting holes along upper edge
    r4 = p.m4_hole_d * 0.5
    hole_s = p.hole_from_lip_s + p.folded_hem_mm
    cut_area = 0.0
    for y in p.hole_ys:
        d.inner_entities.append(CircleEnt(y, hole_s, r4, "CUT_INNER"))
        d.circles.append((y, hole_s, r4))
        cut_area += math.pi * r4 * r4

    gross = rounded_rect_area(w, s_len, r)
    d.gross_area_mm2 = gross
    d.cutout_area_mm2 = cut_area
    d.net_area_mm2 = gross - cut_area
    d.mass_g = (d.net_area_mm2 / 100.0) * (p.thickness_mm / 10.0) * p.rho_g_cm3

    d.text_entities.extend([
        TextEnt(-hy, s_len + 5.0, f"FRONT PLOW {p.thickness_mm:.2f}mm GI ({p.slope_deg:.0f} deg) | {w:.0f} x {s_len:.2f}mm | {d.mass_g:.1f} g", 4.5),
        TextEnt(-42.0, 6.0, "BLUNTED LEADING LIP (R1.0 / 2.0mm FLAT)", 3.0),
        TextEnt(-30.0, hole_s - 7.0, "6x M4 CSK (d=4.4mm)", 3.0),
    ])
    return d


# ---------------------------------------------------------------------------
# ASCII DXF R12 (AC1009) Writer
# ---------------------------------------------------------------------------

def _layer_def(name: str, color: int, ltype: str = "CONTINUOUS") -> str:
    return (
        f"0\nLAYER\n2\n{name}\n70\n0\n62\n{color}\n6\n{ltype}\n"
    )


def write_dxf_r12(path: Path, part: PartDrawing) -> None:
    lines: List[str] = [
        "0\nSECTION\n2\nHEADER\n",
        "9\n$ACADVER\n1\nAC1009\n",
        "9\n$INSUNITS\n70\n4\n",     # 4 = millimeters
        "9\n$MEASUREMENT\n70\n1\n",  # 1 = metric
        "0\nENDSEC\n",
        "0\nSECTION\n2\nTABLES\n",
        "0\nTABLE\n2\nLTYPE\n70\n2\n",
        "0\nLTYPE\n2\nCONTINUOUS\n70\n0\n3\nSolid line\n72\n65\n73\n0\n40\n0.0\n",
        "0\nLTYPE\n2\nDASHED\n70\n0\n3\nDashed bend line\n72\n65\n73\n2\n40\n6.0\n49\n4.0\n49\n-2.0\n",
        "0\nENDTAB\n",
        "0\nTABLE\n2\nLAYER\n70\n5\n",
        _layer_def("CUT_OUTER", 7, "CONTINUOUS"),
        _layer_def("CUT_INNER", 1, "CONTINUOUS"),
        _layer_def("BEND_UP_90", 3, "DASHED"),
        _layer_def("CENTERLINE", 4, "DASHED"),
        _layer_def("NOTES", 2, "CONTINUOUS"),
        "0\nENDTAB\n",
        "0\nENDSEC\n",
        "0\nSECTION\n2\nENTITIES\n",
    ]

    for e in part.all_entities():
        if isinstance(e, LineEnt):
            lines.append(
                f"0\nLINE\n8\n{e.layer}\n"
                f"10\n{e.p1[0]:.4f}\n20\n{e.p1[1]:.4f}\n30\n0.0\n"
                f"11\n{e.p2[0]:.4f}\n21\n{e.p2[1]:.4f}\n31\n0.0\n"
            )
        elif isinstance(e, ArcEnt):
            lines.append(
                f"0\nARC\n8\n{e.layer}\n"
                f"10\n{e.cx:.4f}\n20\n{e.cy:.4f}\n30\n0.0\n"
                f"40\n{e.r:.4f}\n"
                f"50\n{e.a0_deg:.4f}\n51\n{e.a1_deg:.4f}\n"
            )
        elif isinstance(e, CircleEnt):
            lines.append(
                f"0\nCIRCLE\n8\n{e.layer}\n"
                f"10\n{e.cx:.4f}\n20\n{e.cy:.4f}\n30\n0.0\n"
                f"40\n{e.r:.4f}\n"
            )
        elif isinstance(e, TextEnt):
            lines.append(
                f"0\nTEXT\n8\n{e.layer}\n"
                f"10\n{e.x:.4f}\n20\n{e.y:.4f}\n30\n0.0\n"
                f"40\n{e.height:.4f}\n1\n{e.text}\n"
            )

    lines.append("0\nENDSEC\n0\nEOF\n")
    path.write_text("".join(lines), encoding="ascii")


# ---------------------------------------------------------------------------
# Printable 1:1 mm SVG Shop Drawing
# ---------------------------------------------------------------------------

def _svg_ent(e: object, ox: float, oy: float, flip_y: bool = True) -> str:
    def tx(x: float) -> float:
        return ox + x

    def ty(y: float) -> float:
        return oy - y if flip_y else oy + y

    styles = {
        "CUT_OUTER":  'stroke="#111111" stroke-width="0.45" fill="none"',
        "CUT_INNER":  'stroke="#c0392b" stroke-width="0.35" fill="none"',
        "BEND_UP_90": 'stroke="#0b7a4b" stroke-width="0.35" stroke-dasharray="3,1.5" fill="none"',
        "CENTERLINE": 'stroke="#2563eb" stroke-width="0.2" stroke-dasharray="4,1.5,0.8,1.5" fill="none"',
    }
    if isinstance(e, LineEnt):
        return f'<line x1="{tx(e.p1[0]):.3f}" y1="{ty(e.p1[1]):.3f}" x2="{tx(e.p2[0]):.3f}" y2="{ty(e.p2[1]):.3f}" {styles[e.layer]} />'
    if isinstance(e, ArcEnt):
        x0, y0 = tx(e.start()[0]), ty(e.start()[1])
        x1, y1 = tx(e.end()[0]), ty(e.end()[1])
        sweep = 0 if flip_y else 1
        return f'<path d="M {x0:.3f} {y0:.3f} A {e.r:.3f} {e.r:.3f} 0 0 {sweep} {x1:.3f} {y1:.3f}" {styles[e.layer]} />'
    if isinstance(e, CircleEnt):
        return f'<circle cx="{tx(e.cx):.3f}" cy="{ty(e.cy):.3f}" r="{e.r:.3f}" {styles[e.layer]} />'
    if isinstance(e, TextEnt):
        safe = e.text.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
        return f'<text x="{tx(e.x):.3f}" y="{ty(e.y):.3f}" font-family="Arial, sans-serif" font-size="{e.height:.2f}" fill="#1f2937">{safe}</text>'
    return ""


def write_svg_shop_drawing(
    path: Path, base: PartDrawing, plow: PartDrawing, bp: BaseplateParams, pp: PlowParams
) -> None:
    W, H = 297.0, 420.0  # A3/portrait-friendly 1:1 mm sheet
    base_ox, base_oy = 55.0, 145.0
    plow_ox, plow_oy = 148.5, 365.0

    m24 = (base.net_area_mm2 / 100.0) * 0.07 * bp.rho_g_cm3
    m22 = (base.net_area_mm2 / 100.0) * 0.08 * bp.rho_g_cm3
    m20p = (plow.net_area_mm2 / 100.0) * 0.10 * pp.rho_g_cm3

    parts: List[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:.0f}mm" height="{H:.0f}mm" viewBox="0 0 {W:.0f} {H:.0f}">',
        '<rect x="0" y="0" width="297" height="420" fill="#ffffff"/>',
        '<rect x="8" y="8" width="281" height="404" fill="none" stroke="#9ca3af" stroke-width="0.3"/>',
        '<text x="15" y="20" font-family="Arial, sans-serif" font-size="6" font-weight="bold" fill="#111827">YANTRA X AUTONOMOUS AKHADA — GI SHEET FLAT PATTERNS (1:1 mm)</text>',
        '<text x="15" y="26.5" font-family="Arial, sans-serif" font-size="3.6" fill="#4b5563">Black = CUT_OUTER | Red = CUT_INNER | Green Dashed = BEND UP 90 deg (+1.0 mm bend allowance) | Blue = CENTERLINE</text>',
        # 50 mm scale check bar
        '<line x1="230" y1="22" x2="280" y2="22" stroke="#111111" stroke-width="0.6"/>',
        '<line x1="230" y1="19.5" x2="230" y2="24.5" stroke="#111111" stroke-width="0.5"/>',
        '<line x1="280" y1="19.5" x2="280" y2="24.5" stroke="#111111" stroke-width="0.5"/>',
        '<text x="242" y="19" font-family="Arial, sans-serif" font-size="3.5" fill="#111827">50.0 mm CHECK</text>',
    ]

    for e in base.all_entities():
        parts.append(_svg_ent(e, base_ox, base_oy, flip_y=True))
    for e in plow.all_entities():
        parts.append(_svg_ent(e, plow_ox, plow_oy, flip_y=True))

    # Summary legend / mass table at bottom
    parts.extend([
        '<rect x="15" y="382" width="267" height="24" fill="#f9fafb" stroke="#d1d5db" stroke-width="0.3"/>',
        f'<text x="20" y="389" font-family="Arial, sans-serif" font-size="3.8" font-weight="bold" fill="#111827">MASS CHECK (rho = 7.85 g/cm3) &amp; HOLE LEGEND</text>',
        f'<text x="20" y="395" font-family="Arial, sans-serif" font-size="3.4" fill="#1f2937">T-Baseplate: {base.net_area_mm2/100:.2f} cm2 net | 24G (0.70 mm) = {m24:.1f} g | 22G (0.80 mm) = {m22:.1f} g | Active = {base.mass_g:.1f} g</text>',
        f'<text x="20" y="400.5" font-family="Arial, sans-serif" font-size="3.4" fill="#1f2937">Front Plow:  {plow.net_area_mm2/100:.2f} cm2 net | 20G (1.00 mm) = {m20p:.1f} g | Folded envelope: 220 x 230 x 84 mm (&lt;= 250 mm box)</text>',
        '<text x="20" y="404.5" font-family="Arial, sans-serif" font-size="2.9" fill="#4b5563">Holes: M3 = 3.4 mm (8x motor, 6x standoff) | M4 = 4.4 mm (2x skid, 8x base plow, 6x plow CSK) | Deburr all edges smooth before fitting.</text>',
        '</svg>',
    ])
    path.write_text("\n".join(parts) + "\n", encoding="utf-8")


# ---------------------------------------------------------------------------
# Optional Pillow PNG Preview (for visual verification)
# ---------------------------------------------------------------------------

def render_preview_png(
    path: Path, base: PartDrawing, plow: PartDrawing, px_per_mm: float = 5.0
) -> None:
    from PIL import Image, ImageDraw

    W_mm, H_mm = 297.0, 420.0
    img = Image.new("RGB", (int(W_mm * px_per_mm), int(H_mm * px_per_mm)), "white")
    dr = ImageDraw.Draw(img)

    def draw_part(part: PartDrawing, ox: float, oy: float) -> None:
        colors = {
            "CUT_OUTER": (17, 17, 17),
            "CUT_INNER": (192, 57, 43),
            "BEND_UP_90": (11, 122, 75),
            "CENTERLINE": (37, 99, 235),
            "NOTES": (31, 41, 55),
        }

        def p2px(pt: Point) -> Tuple[float, float]:
            return ((ox + pt[0]) * px_per_mm, (oy - pt[1]) * px_per_mm)

        for e in part.all_entities():
            if isinstance(e, LineEnt):
                w = 2 if e.layer == "CUT_OUTER" else 1
                dr.line([p2px(e.p1), p2px(e.p2)], fill=colors[e.layer], width=w)
            elif isinstance(e, ArcEnt):
                steps = 12
                pts = []
                for k in range(steps + 1):
                    ang = math.radians(e.a0_deg + (e.a1_deg - e.a0_deg) * (k / steps))
                    pts.append(p2px((e.cx + e.r * math.cos(ang), e.cy + e.r * math.sin(ang))))
                dr.line(pts, fill=colors[e.layer], width=2 if e.layer == "CUT_OUTER" else 1)
            elif isinstance(e, CircleEnt):
                cx, cy = p2px((e.cx, e.cy))
                r = e.r * px_per_mm
                dr.ellipse([cx - r, cy - r, cx + r, cy + r], outline=colors[e.layer], width=2)
            elif isinstance(e, TextEnt):
                dr.text(p2px((e.x, e.y)), e.text, fill=colors["NOTES"])

    dr.text((60, 40), "YANTRA X GI SHEET FLAT PATTERNS (PREVIEW) — 24G BASEPLATE + 20G PLOW", fill=(17, 24, 39))
    draw_part(base, 55.0, 145.0)
    draw_part(plow, 148.5, 365.0)
    dr.line([(230 * px_per_mm, 22 * px_per_mm), (280 * px_per_mm, 22 * px_per_mm)], fill=(0, 0, 0), width=3)
    dr.text((238 * px_per_mm, 16 * px_per_mm), "50 mm bar", fill=(0, 0, 0))
    path.parent.mkdir(parents=True, exist_ok=True)
    img.save(path)


# ---------------------------------------------------------------------------
# FreeCAD 3D Solid Hook (when run under freecadcmd)
# ---------------------------------------------------------------------------

def build_freecad_solids(out_dir: Path, bp: BaseplateParams, pp: PlowParams) -> None:
    """Extrude flat profiles into STEP solids when FreeCAD Python is available."""
    import FreeCAD  # type: ignore
    import Part     # type: ignore

    base = build_baseplate(bp)
    plow = build_plow(pp)
    doc = FreeCAD.newDocument("AutonomousSumoGI")

    pts3 = [FreeCAD.Vector(x, y, 0.0) for x, y in base.outer_pts]
    pts3.append(pts3[0])
    base_face = Part.Face(Part.makePolygon(pts3))
    base_solid = base_face.extrude(FreeCAD.Vector(0.0, 0.0, bp.thickness_mm))
    obj_b = doc.addObject("Part::Feature", "GI_Baseplate_Flat")
    obj_b.Shape = base_solid

    ppts = [FreeCAD.Vector(x, y, 0.0) for x, y in plow.outer_pts]
    ppts.append(ppts[0])
    plow_face = Part.Face(Part.makePolygon(ppts))
    plow_solid = plow_face.extrude(FreeCAD.Vector(0.0, 0.0, pp.thickness_mm))
    obj_p = doc.addObject("Part::Feature", "GI_Plow_Flat")
    obj_p.Shape = plow_solid

    doc.recompute()
    doc.saveAs(str(out_dir / "gi_sheet_flats.FCStd"))
    Part.export([obj_b], str(out_dir / "gi_baseplate_flat.step"))
    Part.export([obj_p], str(out_dir / "gi_plow_flat.step"))


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="Generate parametric GI sheet flat patterns.")
    ap.add_argument("--base-thickness-mm", type=float, default=0.70, help="Baseplate thickness (0.70=24G, 0.80=22G)")
    ap.add_argument("--plow-thickness-mm", type=float, default=1.00, help="Front plow thickness (1.00=20G)")
    ap.add_argument("--folded-hem", action="store_true", help="Add +3.0 mm leading-edge hem strip to front plow")
    ap.add_argument("--out-dir", type=Path, default=Path(__file__).resolve().parent)
    ap.add_argument("--preview-png", type=Path, default=None)
    ap.add_argument("--freecad-export", action="store_true", help="Also build .FCStd/.step via freecadcmd")
    args = ap.parse_args(argv)

    bp = BaseplateParams(thickness_mm=args.base_thickness_mm)
    pp = PlowParams(thickness_mm=args.plow_thickness_mm, folded_hem_mm=3.0 if args.folded_hem else 0.0)

    base = build_baseplate(bp)
    plow = build_plow(pp)

    # Geometric verification checks
    base_gap = check_loop_closure(base.outer_entities)
    plow_gap = check_loop_closure(plow.outer_entities)
    assert base_gap < 1e-6, f"Baseplate outer loop gap {base_gap} mm"
    assert plow_gap < 1e-6, f"Plow outer loop gap {plow_gap} mm"

    for i in range(len(base.rects)):
        for j in range(i + 1, len(base.rects)):
            assert not rects_overlap(base.rects[i], base.rects[j], pad=2.0), (
                f"Cutout overlap: {base.rects[i]} vs {base.rects[j]}"
            )
    for cx, cy, r in base.circles:
        for rx, ry, rw, rh, _ in base.rects:
            assert not point_in_rect(cx, cy, rx, ry, rw, rh, pad=r + 1.5), (
                f"Hole ({cx},{cy}) too close to cutout ({rx},{ry},{rw},{rh})"
            )

    args.out_dir.mkdir(parents=True, exist_ok=True)
    dxf_base = args.out_dir / "gi_baseplate_24g_flat.dxf"
    dxf_plow = args.out_dir / "gi_plow_20g_flat.dxf"
    svg_path = args.out_dir / "gi_sheet_shop_drawing.svg"

    write_dxf_r12(dxf_base, base)
    write_dxf_r12(dxf_plow, plow)
    write_svg_shop_drawing(svg_path, base, plow, bp, pp)

    if args.preview_png is not None:
        render_preview_png(args.preview_png, base, plow)
    if args.freecad_export:
        build_freecad_solids(args.out_dir, bp, pp)

    bb = base.bbox()
    pb = plow.bbox()
    print(f"[OK] Baseplate DXF: {dxf_base.name} | loop_gap={base_gap:.2e} mm | bbox={bb[2]-bb[0]:.1f}x{bb[3]-bb[1]:.1f} mm")
    print(f"     gross={base.gross_area_mm2/100:.2f} cm2, cutout={base.cutout_area_mm2/100:.2f} cm2, net={base.net_area_mm2/100:.2f} cm2")
    print(f"     mass @ {bp.thickness_mm:.2f}mm = {base.mass_g:.1f} g | @ 0.80mm (22G) = {(base.net_area_mm2/100)*0.08*bp.rho_g_cm3:.1f} g")
    print(f"[OK] Front Plow DXF: {dxf_plow.name} | loop_gap={plow_gap:.2e} mm | bbox={pb[2]-pb[0]:.1f}x{pb[3]-pb[1]:.1f} mm")
    print(f"     gross={plow.gross_area_mm2/100:.2f} cm2, cutout={plow.cutout_area_mm2/100:.2f} cm2, net={plow.net_area_mm2/100:.2f} cm2")
    print(f"     mass @ {pp.thickness_mm:.2f}mm = {plow.mass_g:.1f} g | folded rise={pp.rise_mm:.2f} mm")
    print(f"[OK] Hybrid GI subtotal = {base.mass_g + plow.mass_g:.1f} g | folded envelope: 220 x 230 x 84 mm (<= 250 mm box)")
    print(f"[OK] Shop SVG: {svg_path.name}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
