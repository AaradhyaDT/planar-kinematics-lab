#!/usr/bin/env python3
"""Parametric 3D-printed PETG parts generator for Yantra X Autonomous Akhada.

Generates 4 zero-dependency, watertight, strictly 2-manifold binary STL meshes
matching docs/chassis-mech.md (§1.3, §6, §7.1, §7.4) and print-forge-dfm:
  1. cad/petg_wheel_hub_6mm.stl  -- 6 mm D-shaft hub (+0.3 mm fit), captive M3
                                    hex-nut pocket, M3 grub bore, Ø2.2 mm cross-pin,
                                    Ø32 mm 4-bolt mounting flange
  2. cad/petg_tof_bezel_5x.stl   -- 5x VL53L0X angled baffle mount at
                                    [-65, -26, 0, +26, +65] deg, 22 mm recess,
                                    inside X=135..160, Y=-86..+86, Z=32..44 AABB
  3. cad/petg_tcrt_skirt.stl     -- Light-blocking TCRT5000 edge-sensor shroud
                                    (5-7 mm lens ledge, 3.2 mm ground clearance,
                                    14 x 16 x 13 mm envelope)
  4. cad/petg_thermal_shelf.stl  -- 2 mm vented PETG thermal shelf separating
                                    BTS7960 heatsinks (z>=36) from 3S LiPo
                                    (z<=30.5), inside X=82..132, Y=-62..+62, Z=33..35

Includes built-in topological verification (0 boundary edges, 0 non-manifold
edges, consistent outward winding, single connected shell, positive signed
volume, and exact AABB checks), optional Pillow orthographic preview renderer
(--preview-png), and a freecadcmd hook (--freecad-export).

Usage:
    python cad/petg_parts_stl.py
    python cad/petg_parts_stl.py --verify-only
    python cad/petg_parts_stl.py --preview-png preview.png
    freecadcmd cad/petg_parts_stl.py --freecad-export
"""

from __future__ import annotations

import argparse
import math
import struct
from collections import defaultdict, deque
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

Vec2 = Tuple[float, float]
Vec3 = Tuple[float, float, float]


# ---------------------------------------------------------------------------
# DFM & Part Parameter Dataclasses (docs/chassis-mech.md §1.3, §7.1, §7.4)
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class DFMParams:
    sliding_fit_mm: float = 0.30     # +0.3 mm sliding fits
    press_fit_mm: float = 0.20       # +0.2 mm press / nut pockets
    fastener_clr_mm: float = 0.40    # +0.4 mm M3/M4 pass-through holes
    m3_hole_d: float = 3.40          # 3.0 + 0.4 mm
    m4_hole_d: float = 4.40          # 4.0 + 0.4 mm
    m3_nut_af_mm: float = 5.70       # Captive steel M3 hex nut across flats
    m3_nut_thick_mm: float = 2.70    # M3 nut thickness (2.4 mm) + 0.3 mm fit
    petg_rho_g_cm3: float = 1.27     # Solid PETG density


@dataclass(frozen=True)
class WheelHubParams:
    shaft_d_mm: float = 6.00         # Nominal 6 mm D-shaft
    bore_d_mm: float = 6.30          # 6.0 + 0.3 mm sliding fit
    d_flat_depth_mm: float = 0.50    # Flat depth from nominal Ø6.0 -> x = +2.65
    flange_d_mm: float = 32.0        # Wheel mounting flange OD
    flange_h_mm: float = 5.0         # Flange thickness (Z = 0..5)
    flange_bcd_mm: float = 24.0      # 4x M3 mounting bolt circle diameter
    boss_d_mm: float = 18.0          # Hub barrel OD (5.85 mm radial wall)
    total_h_mm: float = 20.0         # Total hub height (Z = 0..20)
    grub_z_mm: float = 11.5          # M3 grub screw axis Z
    grub_d_mm: float = 3.40          # M3 clearance bore along +X
    nut_x_min_mm: float = 4.25       # Captive M3 nut pocket X range
    nut_x_max_mm: float = 6.95       # 2.70 mm wide pocket inside R=9.0 boss
    nut_half_y_mm: float = 2.85      # 5.70 mm across flats
    nut_z_bot_mm: float = 8.20       # Pocket bottom Z (top-entry from Z=20)
    cross_pin_z_mm: float = 16.5     # Ø2.2 mm cross-pin axis Z (along Y)
    cross_pin_d_mm: float = 2.20     # Ø2.2 mm cross-pin bore
    n_seg: int = 48                  # Angular resolution


@dataclass(frozen=True)
class ToFBezelParams:
    x_min: float = 135.0
    x_max: float = 160.0
    y_min: float = -86.0
    y_max: float = 86.0
    z_min: float = 32.0
    z_max: float = 44.0
    floor_h: float = 2.0             # Z = 32..34
    roof_h: float = 2.0              # Z = 42..44 (leaves 8 mm optical channel)
    recess_mm: float = 22.0          # 22 mm optical baffle recess
    channel_w_mm: float = 9.2        # Baffle width (clears 4.4x2.4 mm window)
    angles_deg: Tuple[float, ...] = (-65.0, -26.0, 0.0, 26.0, 65.0)
    m3_hole_d: float = 3.40


@dataclass(frozen=True)
class TcrtSkirtParams:
    x_min: float = 0.0
    x_max: float = 14.0              # 14 mm width
    y_min: float = 0.0
    y_max: float = 16.0              # 16 mm depth
    z_min: float = 3.2               # 3.0-3.5 mm ground clearance
    z_max: float = 16.2              # 13.0 mm total height (fits Z<=18)
    lens_z_mm: float = 6.0           # 5-7 mm target lens height ledge
    ledge_h_mm: float = 1.5          # Internal PCB seating ledge thickness
    wall_mm: float = 1.6             # 4 perimeters @ 0.4 mm nozzle (light-tight)
    rear_block_y_mm: float = 11.4    # Rear mounting block starts at Y=11.4
    rear_block_z_top: float = 12.0   # Open rear above Z=12 for 3-pin wire exit
    m3_hole_d: float = 3.40


@dataclass(frozen=True)
class ThermalShelfParams:
    x_min: float = 82.0
    x_max: float = 132.0             # 50 mm X span
    y_min: float = -62.0
    y_max: float = 62.0              # 124 mm Y span
    z_min: float = 33.0
    z_max: float = 35.0              # 2.0 mm thick shelf (LiPo<=30.5, BTS>=36)
    m3_hole_d: float = 3.40


# ---------------------------------------------------------------------------
# Watertight 2-Manifold Mesh Engine
# ---------------------------------------------------------------------------

@dataclass
class MeshReport:
    name: str
    path: Path
    vertices: int
    triangles: int
    boundary_edges: int
    non_manifold_edges: int
    winding_errors: int
    zero_area_tris: int
    shells: int
    volume_mm3: float
    mass_g_solid: float
    bbox_min: Vec3
    bbox_max: Vec3
    aabb_ok: bool

    @property
    def is_valid(self) -> bool:
        return (
            self.triangles > 0
            and self.boundary_edges == 0
            and self.non_manifold_edges == 0
            and self.winding_errors == 0
            and self.zero_area_tris == 0
            and self.shells == 1
            and self.volume_mm3 > 0.0
            and self.aabb_ok
        )


class ManifoldMesh:
    """Indexed triangle mesh with exact vertex deduplication and manifold audit."""

    def __init__(self, name: str, tol_decimals: int = 6) -> None:
        self.name = name
        self._dec = tol_decimals
        self.verts: List[Vec3] = []
        self._vmap: Dict[Tuple[int, int, int], int] = {}
        self.tris: List[Tuple[int, int, int]] = []

    def add_vert(self, x: float, y: float, z: float) -> int:
        scale = 10 ** self._dec
        key = (round(x * scale), round(y * scale), round(z * scale))
        idx = self._vmap.get(key)
        if idx is None:
            idx = len(self.verts)
            self.verts.append((key[0] / scale, key[1] / scale, key[2] / scale))
            self._vmap[key] = idx
        return idx

    def add_tri(self, a: int, b: int, c: int) -> None:
        if a == b or b == c or c == a:
            return
        self.tris.append((a, b, c))

    def add_quad(self, a: int, b: int, c: int, d: int) -> None:
        self.add_tri(a, b, c)
        self.add_tri(a, c, d)

    def verify(
        self,
        out_path: Path,
        expected_aabb: Optional[Tuple[Vec3, Vec3]] = None,
        aabb_tol: float = 1e-3,
        rho_g_cm3: float = 1.27,
    ) -> MeshReport:
        undirected: Dict[Tuple[int, int], int] = defaultdict(int)
        directed: Dict[Tuple[int, int], int] = defaultdict(int)
        edge_to_faces: Dict[Tuple[int, int], List[int]] = defaultdict(list)

        vol6 = 0.0
        zero_area = 0
        xs, ys, zs = [], [], []
        for vx, vy, vz in self.verts:
            xs.append(vx)
            ys.append(vy)
            zs.append(vz)

        for fi, (a, b, c) in enumerate(self.tris):
            v0 = self.verts[a]
            v1 = self.verts[b]
            v2 = self.verts[c]
            # Cross product for area check
            ux, uy, uz = v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]
            wx, wy, wz = v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]
            cx = uy * wz - uz * wy
            cy = uz * wx - ux * wz
            cz = ux * wy - uy * wx
            if cx * cx + cy * cy + cz * cz < 1e-18:
                zero_area += 1
            # Signed volume contribution: v0 . (v1 x v2)
            vx12 = v1[1] * v2[2] - v1[2] * v2[1]
            vy12 = v1[2] * v2[0] - v1[0] * v2[2]
            vz12 = v1[0] * v2[1] - v1[1] * v2[0]
            vol6 += v0[0] * vx12 + v0[1] * vy12 + v0[2] * vz12

            for p, q in ((a, b), (b, c), (c, a)):
                directed[(p, q)] += 1
                ek = (p, q) if p < q else (q, p)
                undirected[ek] += 1
                edge_to_faces[ek].append(fi)

        boundary = sum(1 for cnt in undirected.values() if cnt == 1)
        non_manifold = sum(1 for cnt in undirected.values() if cnt > 2)
        winding_err = sum(
            1 for (p, q), cnt in directed.items()
            if cnt != 1 or directed.get((q, p), 0) != 1
        )

        # Connected shells via BFS
        visited = [False] * len(self.tris)
        shells = 0
        for start in range(len(self.tris)):
            if visited[start]:
                continue
            shells += 1
            q_bfs: deque[int] = deque([start])
            visited[start] = True
            while q_bfs:
                cur = q_bfs.popleft()
                a, b, c = self.tris[cur]
                for p, q in ((a, b), (b, c), (c, a)):
                    ek = (p, q) if p < q else (q, p)
                    for nb in edge_to_faces[ek]:
                        if not visited[nb]:
                            visited[nb] = True
                            q_bfs.append(nb)

        bmin = (min(xs), min(ys), min(zs)) if xs else (0.0, 0.0, 0.0)
        bmax = (max(xs), max(ys), max(zs)) if xs else (0.0, 0.0, 0.0)
        aabb_ok = True
        if expected_aabb is not None:
            emin, emax = expected_aabb
            for i in range(3):
                if bmin[i] < emin[i] - aabb_tol or bmax[i] > emax[i] + aabb_tol:
                    aabb_ok = False

        vol_mm3 = vol6 / 6.0
        mass_g = (vol_mm3 / 1000.0) * rho_g_cm3

        return MeshReport(
            name=self.name,
            path=out_path,
            vertices=len(self.verts),
            triangles=len(self.tris),
            boundary_edges=boundary,
            non_manifold_edges=non_manifold,
            winding_errors=winding_err,
            zero_area_tris=zero_area,
            shells=shells,
            volume_mm3=vol_mm3,
            mass_g_solid=mass_g,
            bbox_min=bmin,
            bbox_max=bmax,
            aabb_ok=aabb_ok,
        )

    def write_binary_stl(self, path: Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        header = f"YantraX Autonomous Akhada PETG - {self.name}".encode("ascii")[:80]
        header = header.ljust(80, b"\x00")
        chunks = [header, struct.pack("<I", len(self.tris))]
        pack_tri = struct.Struct("<12fH").pack
        verts = self.verts
        for a, b, c in self.tris:
            v0, v1, v2 = verts[a], verts[b], verts[c]
            ux, uy, uz = v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]
            wx, wy, wz = v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]
            nx = uy * wz - uz * wy
            ny = uz * wx - ux * wz
            nz = ux * wy - uy * wx
            nlen = math.sqrt(nx * nx + ny * ny + nz * nz)
            if nlen > 0.0:
                inv = 1.0 / nlen
                nx *= inv
                ny *= inv
                nz *= inv
            chunks.append(pack_tri(
                nx, ny, nz,
                v0[0], v0[1], v0[2],
                v1[0], v1[1], v1[2],
                v2[0], v2[1], v2[2],
                0,
            ))
        path.write_bytes(b"".join(chunks))


# ---------------------------------------------------------------------------
# Exact 2D Polygon-with-Holes Triangulation (Bridge-Stitch + Ear Clipping)
# ---------------------------------------------------------------------------

def _poly_area2(pts: Sequence[Vec2]) -> float:
    s = 0.0
    n = len(pts)
    for i in range(n):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % n]
        s += x1 * y2 - x2 * y1
    return s


def _ensure_ccw(pts: List[Vec2], ccw: bool = True) -> List[Vec2]:
    a = _poly_area2(pts)
    if (ccw and a < 0.0) or (not ccw and a > 0.0):
        return list(reversed(pts))
    return pts


def _cross2(o: Vec2, a: Vec2, b: Vec2) -> float:
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _point_in_tri2(p: Vec2, a: Vec2, b: Vec2, c: Vec2, eps: float = 1e-10) -> bool:
    c1 = _cross2(a, b, p)
    c2 = _cross2(b, c, p)
    c3 = _cross2(c, a, p)
    return c1 >= -eps and c2 >= -eps and c3 >= -eps


def _stitch_holes(
    outer: List[Tuple[int, Vec2]],
    holes: List[List[Tuple[int, Vec2]]],
) -> List[Tuple[int, Vec2]]:
    """Splice CW hole rings into a CCW outer ring via visible bridges (Eberly)."""
    poly = list(outer)
    # Sort holes by rightmost vertex descending so bridges never cross unprocessed holes
    sorted_holes = sorted(
        holes,
        key=lambda h: max(p[1][0] for p in h),
        reverse=True,
    )
    for hole in sorted_holes:
        # Find rightmost vertex M of hole
        m_idx = max(range(len(hole)), key=lambda i: (hole[i][1][0], hole[i][1][1]))
        mx, my = hole[m_idx][1]

        # Cast ray +X from M to find closest intersection I on current polygon
        best_x = float("inf")
        best_edge_i = -1
        best_is_vert = False
        best_vert_i = -1
        n = len(poly)
        for i in range(n):
            p1 = poly[i][1]
            p2 = poly[(i + 1) % n][1]
            # Check if horizontal ray y=my intersects segment p1->p2 to the right of mx
            if abs(p1[1] - my) < 1e-11 and p1[0] >= mx - 1e-11:
                if p1[0] < best_x:
                    best_x = p1[0]
                    best_is_vert = True
                    best_vert_i = i
                    best_edge_i = i
            if (p1[1] <= my < p2[1]) or (p2[1] <= my < p1[1]):
                t = (my - p1[1]) / (p2[1] - p1[1])
                ix = p1[0] + t * (p2[0] - p1[0])
                if ix >= mx - 1e-11 and ix < best_x:
                    best_x = ix
                    best_is_vert = False
                    best_edge_i = i

        if best_edge_i < 0:
            raise RuntimeError("Failed to find visible bridge edge for hole")

        if best_is_vert:
            vis_idx = best_vert_i
        else:
            p1 = poly[best_edge_i][1]
            p2 = poly[(best_edge_i + 1) % n][1]
            p_idx = best_edge_i if p1[0] >= p2[0] else (best_edge_i + 1) % n
            px, py = poly[p_idx][1]
            # Check for reflex vertices strictly inside triangle (M, I, P)
            ipt = (best_x, my)
            mpt = (mx, my)
            ppt = (px, py)
            # Ensure CCW orientation for containment test
            tri_ccw = (mpt, ipt, ppt) if _cross2(mpt, ipt, ppt) >= 0 else (mpt, ppt, ipt)
            vis_idx = p_idx
            best_score = (float("inf"), float("inf"))
            for i in range(n):
                if i == p_idx:
                    continue
                vpt = poly[i][1]
                # Check if reflex
                prev_pt = poly[(i - 1) % n][1]
                next_pt = poly[(i + 1) % n][1]
                if _cross2(prev_pt, vpt, next_pt) >= -1e-11:
                    continue
                if _point_in_tri2(vpt, tri_ccw[0], tri_ccw[1], tri_ccw[2]):
                    dx = vpt[0] - mx
                    dy = abs(vpt[1] - my)
                    ang = math.atan2(dy, max(dx, 1e-12))
                    dist2 = dx * dx + dy * dy
                    score = (ang, dist2)
                    if score < best_score:
                        best_score = score
                        vis_idx = i

        # Splice hole into poly at vis_idx using exact shared vertex IDs
        rotated_hole = hole[m_idx:] + hole[:m_idx]
        poly = (
            poly[: vis_idx + 1]
            + rotated_hole
            + [rotated_hole[0], poly[vis_idx]]
            + poly[vis_idx + 1 :]
        )
    return poly


def triangulate_2d_with_holes(
    outer_ids_pts: List[Tuple[int, Vec2]],
    holes_ids_pts: List[List[Tuple[int, Vec2]]],
) -> List[Tuple[int, int, int]]:
    """Triangulate a CCW 2D polygon with optional CW holes using ear clipping."""
    ring = _stitch_holes(outer_ids_pts, holes_ids_pts) if holes_ids_pts else list(outer_ids_pts)
    tris: List[Tuple[int, int, int]] = []

    # Remove any consecutive duplicate IDs
    cleaned: List[Tuple[int, Vec2]] = []
    for item in ring:
        if not cleaned or cleaned[-1][0] != item[0]:
            cleaned.append(item)
    if len(cleaned) > 1 and cleaned[0][0] == cleaned[-1][0]:
        cleaned.pop()
    ring = cleaned

    guard = len(ring) * len(ring) + 100
    steps = 0
    while len(ring) > 3:
        steps += 1
        if steps > guard:
            raise RuntimeError(f"Ear-clipping stalled with {len(ring)} vertices left")
        n = len(ring)
        ear_found = False
        best_ear = -1
        best_min_ang = -1.0

        for i in range(n):
            i_prev = (i - 1) % n
            i_next = (i + 1) % n
            id_a, pa = ring[i_prev]
            id_b, pb = ring[i]
            id_c, pc = ring[i_next]
            if id_a == id_b or id_b == id_c or id_a == id_c:
                # Collapse degenerate bridge spike
                ring.pop(i)
                ear_found = True
                break
            area2 = _cross2(pa, pb, pc)
            if area2 <= 1e-11:
                continue
            # Check no other vertex lies inside triangle (pa, pb, pc)
            blocked = False
            for j in range(n):
                if j in (i_prev, i, i_next):
                    continue
                id_p, pp = ring[j]
                if id_p in (id_a, id_b, id_c):
                    continue
                if _point_in_tri2(pp, pa, pb, pc, eps=1e-10):
                    blocked = True
                    break
            if not blocked:
                # Prefer well-shaped triangles (higher area / perimeter^2)
                d1 = math.hypot(pb[0] - pa[0], pb[1] - pa[1])
                d2 = math.hypot(pc[0] - pb[0], pc[1] - pb[1])
                d3 = math.hypot(pa[0] - pc[0], pa[1] - pc[1])
                qual = area2 / max((d1 + d2 + d3) ** 2, 1e-12)
                if qual > best_min_ang:
                    best_min_ang = qual
                    best_ear = i

        if ear_found:
            continue
        if best_ear < 0:
            # Fallback: relax collinearity slightly for bridge-touched vertices
            for i in range(n):
                i_prev = (i - 1) % n
                i_next = (i + 1) % n
                id_a, pa = ring[i_prev]
                id_b, pb = ring[i]
                id_c, pc = ring[i_next]
                if _cross2(pa, pb, pc) >= -1e-9:
                    best_ear = i
                    break
        if best_ear < 0:
            raise RuntimeError("No valid ear found during polygon triangulation")

        i_prev = (best_ear - 1) % n
        i_next = (best_ear + 1) % n
        id_a, pa = ring[i_prev]
        id_b, pb = ring[best_ear]
        id_c, pc = ring[i_next]
        if _cross2(pa, pb, pc) > 1e-12:
            tris.append((id_a, id_b, id_c))
        ring.pop(best_ear)

    if len(ring) == 3:
        id_a, pa = ring[0]
        id_b, pb = ring[1]
        id_c, pc = ring[2]
        if _cross2(pa, pb, pc) > 1e-12:
            tris.append((id_a, id_b, id_c))

    return tris


def circle_pts(cx: float, cy: float, r: float, n: int = 24, ccw: bool = True) -> List[Vec2]:
    pts = []
    for i in range(n):
        ang = (2.0 * math.pi * i / n) if ccw else (-2.0 * math.pi * i / n)
        pts.append((cx + r * math.cos(ang), cy + r * math.sin(ang)))
    return pts


def rect_pts(x0: float, y0: float, x1: float, y1: float, ccw: bool = True) -> List[Vec2]:
    pts = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    return pts if ccw else list(reversed(pts))


def extrude_prism_with_holes(
    mesh: ManifoldMesh,
    outer_ccw: List[Vec2],
    holes_cw: List[List[Vec2]],
    z0: float,
    z1: float,
) -> None:
    """Extrude a 2D polygon with interior holes from z0 to z1 as a closed manifold."""
    outer_ccw = _ensure_ccw(outer_ccw, ccw=True)
    holes_cw = [_ensure_ccw(h, ccw=False) for h in holes_cw]

    bot_outer = [(mesh.add_vert(x, y, z0), (x, y)) for x, y in outer_ccw]
    top_outer = [(mesh.add_vert(x, y, z1), (x, y)) for x, y in outer_ccw]

    bot_holes = [[(mesh.add_vert(x, y, z0), (x, y)) for x, y in h] for h in holes_cw]
    top_holes = [[(mesh.add_vert(x, y, z1), (x, y)) for x, y in h] for h in holes_cw]

    # Top cap (+Z) and bottom cap (-Z)
    top_tris = triangulate_2d_with_holes(top_outer, top_holes)
    for a, b, c in top_tris:
        mesh.add_tri(a, b, c)
    bot_tris = triangulate_2d_with_holes(bot_outer, bot_holes)
    for a, b, c in bot_tris:
        mesh.add_tri(a, c, b)  # Reverse winding for -Z outward normal

    # Outer side walls (CCW outer -> outward normal points right of edge)
    n = len(outer_ccw)
    for i in range(n):
        j = (i + 1) % n
        mesh.add_quad(bot_outer[i][0], bot_outer[j][0], top_outer[j][0], top_outer[i][0])

    # Hole side walls (CW hole -> outward normal points into the hole)
    for bh, th in zip(bot_holes, top_holes):
        m = len(bh)
        for i in range(m):
            j = (i + 1) % m
            mesh.add_quad(bh[i][0], bh[j][0], th[j][0], th[i][0])


# ---------------------------------------------------------------------------
# Part 1: PETG 6 mm D-Shaft Wheel Hub (cad/petg_wheel_hub_6mm.stl)
# ---------------------------------------------------------------------------

def _d_bore_ring(r_bore: float, x_flat: float, n_seg: int) -> List[Vec2]:
    """Generate a CCW ring of n_seg points for a 6 mm D-shaft bore (flat at +X)."""
    pts: List[Vec2] = []
    for i in range(n_seg):
        ang = 2.0 * math.pi * i / n_seg
        x = r_bore * math.cos(ang)
        y = r_bore * math.sin(ang)
        if x > x_flat:
            x = x_flat
        pts.append((x, y))
    return pts


def _add_rect_with_circle_hole_3d(
    mesh: ManifoldMesh,
    rect_corners: Tuple[int, int, int, int],
    hole_ring: List[int],
    flip: bool = False,
) -> None:
    """Connect a 4-vertex quad boundary (c0,c1,c2,c3 CCW) to an interior hole ring (CCW).

    The hole ring must have length divisible by 4 (e.g. 12 or 16) and start at the
    angle corresponding to edge (c0->c1) midpoint or corner c0 so quads/tris are clean.
    Splits the hole ring into 4 arcs, one per rectangle edge.
    """
    m = len(hole_ring)
    assert m % 4 == 0
    q = m // 4
    c0, c1, c2, c3 = rect_corners
    corners = (c0, c1, c2, c3)
    # Each corner connects to the arc endpoints; each edge connects to its quarter arc
    for side in range(4):
        ca = corners[side]
        cb = corners[(side + 1) % 4]
        i0 = side * q
        # Connect edge (ca -> cb) to arc vertices i0 .. i0+q
        # First triangle at ca: (ca, cb, h[i0+q//2]) and fans to each side
        mid = i0 + q // 2
        # Fan from ca to h[i0..mid]
        for k in range(i0, mid):
            h0 = hole_ring[k % m]
            h1 = hole_ring[(k + 1) % m]
            if not flip:
                mesh.add_tri(ca, h1, h0)
            else:
                mesh.add_tri(ca, h0, h1)
        # Central triangle connecting edge ca->cb to h[mid]
        hm = hole_ring[mid % m]
        if not flip:
            mesh.add_tri(ca, cb, hm)
        else:
            mesh.add_tri(ca, hm, cb)
        # Fan from cb to h[mid..i0+q]
        for k in range(mid, i0 + q):
            h0 = hole_ring[k % m]
            h1 = hole_ring[(k + 1) % m]
            if not flip:
                mesh.add_tri(cb, h1, h0)
            else:
                mesh.add_tri(cb, h0, h1)


def _add_tube(mesh: ManifoldMesh, ring_a: List[int], ring_b: List[int], flip: bool = False) -> None:
    m = len(ring_a)
    for i in range(m):
        j = (i + 1) % m
        if not flip:
            mesh.add_quad(ring_a[i], ring_a[j], ring_b[j], ring_b[i])
        else:
            mesh.add_quad(ring_a[i], ring_b[i], ring_b[j], ring_a[j])


def build_wheel_hub(p: WheelHubParams = WheelHubParams(), dfm: DFMParams = DFMParams()) -> ManifoldMesh:
    """Build 6 mm D-shaft wheel hub with captive M3 hex-nut pocket, M3 grub bore,
    Ø2.2 mm cross-pin bore, and Ø32 mm 4-bolt wheel mounting flange.

    Constructed with conformal cylindrical/planar topology so every radial bore
    and captive nut pocket stitches cleanly with 0 T-junctions and 0 non-manifold edges.
    """
    mesh = ManifoldMesh("petg_wheel_hub_6mm")

    r_flange = p.flange_d_mm / 2.0
    r_boss = p.boss_d_mm / 2.0
    r_bore = p.bore_d_mm / 2.0
    x_flat = r_bore - p.d_flat_depth_mm  # 3.15 - 0.50 = 2.65 mm
    r_grub = p.grub_d_mm / 2.0           # 1.70 mm
    r_pin = p.cross_pin_d_mm / 2.0       # 1.10 mm
    n = p.n_seg                          # 48 (multiple of 4: 0=+X, 12=+Y, 24=-X, 36=-Y)
    assert n % 4 == 0

    # Angular indices for radial features:
    # +X (grub screw, idx=0): span idx [-2 .. +2] (half-angle 15 deg, chord=4.66 mm > 3.4 mm)
    # +Y (cross-pin, idx=n//4): span idx [n//4-2 .. n//4+2]
    # -Y (cross-pin, idx=3*n//4): span idx [3*n//4-2 .. 3*n//4+2]
    i_px = 0
    i_py = n // 4
    i_ny = 3 * n // 4

    # Z stations along the boss (Z = 5.0 .. 20.0):
    #   z0 = 5.0  (flange top)
    #   z1 = 9.0  (bottom of grub screw window: 11.5 - 2.5)
    #   z2 = 14.0 (top of grub screw window: 11.5 + 2.5)
    #   z3 = 14.6 (bottom of cross-pin window: 16.5 - 1.9)
    #   z4 = 18.4 (top of cross-pin window: 16.5 + 1.9)
    #   z5 = 20.0 (boss top)
    z_flange_bot = 0.0
    z_levels = [p.flange_h_mm, 9.0, 14.0, 14.6, 18.4, p.total_h_mm]

    # Build conformal inner D-bore profile (n points).
    # For the D-flat at +X (idx in -2..+2), x is exactly x_flat!
    bore_xy: List[Vec2] = []
    for i in range(n):
        ang = 2.0 * math.pi * i / n
        x = r_bore * math.cos(ang)
        y = r_bore * math.sin(ang)
        if x > x_flat:
            x = x_flat
        bore_xy.append((x, y))

    boss_xy: List[Vec2] = [
        (r_boss * math.cos(2.0 * math.pi * i / n), r_boss * math.sin(2.0 * math.pi * i / n))
        for i in range(n)
    ]
    flange_xy: List[Vec2] = [
        (r_flange * math.cos(2.0 * math.pi * i / n), r_flange * math.sin(2.0 * math.pi * i / n))
        for i in range(n)
    ]

    # 1. Flange section (Z = 0 .. 5.0 mm) with 4x M3 mounting holes on Ø24 BCD
    #    Bottom cap at Z=0: outer = flange_xy, holes = [bore_xy (CW), 4x M3 holes (CW)]
    #    Top cap at Z=5:    outer = flange_xy, holes = [boss_xy (CW), 4x M3 holes (CW)]
    m3_holes_cw: List[List[Vec2]] = []
    bcd_r = p.flange_bcd_mm / 2.0
    for k in range(4):
        ang = math.radians(45.0 + 90.0 * k)
        cx = bcd_r * math.cos(ang)
        cy = bcd_r * math.sin(ang)
        m3_holes_cw.append(circle_pts(cx, cy, dfm.m3_hole_d / 2.0, n=16, ccw=False))

    fl_bot = [(mesh.add_vert(x, y, z_flange_bot), (x, y)) for x, y in flange_xy]
    fl_top = [(mesh.add_vert(x, y, p.flange_h_mm), (x, y)) for x, y in flange_xy]
    bore_z0 = [(mesh.add_vert(x, y, z_flange_bot), (x, y)) for x, y in bore_xy]
    bore_z5 = [(mesh.add_vert(x, y, p.flange_h_mm), (x, y)) for x, y in bore_xy]
    boss_z5 = [(mesh.add_vert(x, y, p.flange_h_mm), (x, y)) for x, y in boss_xy]

    m3_bot = [[(mesh.add_vert(x, y, z_flange_bot), (x, y)) for x, y in h] for h in m3_holes_cw]
    m3_top = [[(mesh.add_vert(x, y, p.flange_h_mm), (x, y)) for x, y in h] for h in m3_holes_cw]

    # Flange bottom cap (-Z)
    bore_z0_cw = list(reversed(bore_z0))
    for a, b, c in triangulate_2d_with_holes(fl_bot, [bore_z0_cw] + m3_bot):
        mesh.add_tri(a, c, b)

    # Flange top annular shoulder (+Z, between boss_xy and flange_xy, with 4x M3 holes)
    boss_z5_cw = list(reversed(boss_z5))
    for a, b, c in triangulate_2d_with_holes(fl_top, [boss_z5_cw] + m3_top):
        mesh.add_tri(a, b, c)

    # Flange outer cylinder wall & bore cylinder wall (Z=0..5)
    for i in range(n):
        j = (i + 1) % n
        mesh.add_quad(fl_bot[i][0], fl_bot[j][0], fl_top[j][0], fl_top[i][0])
        # Bore wall (inward-facing toward shaft center -> reverse of outer)
        mesh.add_quad(bore_z0[i][0], bore_z5[i][0], bore_z5[j][0], bore_z0[j][0])

    # 4x M3 through-hole walls (Z=0..5)
    for bh, th in zip(m3_bot, m3_top):
        m = len(bh)
        for i in range(m):
            j = (i + 1) % m
            mesh.add_quad(bh[i][0], bh[j][0], th[j][0], th[i][0])

    # 2. Boss section (Z = 5.0 .. 20.0 mm) structured grid
    boss_grid: List[List[int]] = []
    bore_grid: List[List[int]] = []
    for zi, z in enumerate(z_levels):
        if zi == 0:
            boss_grid.append([v[0] for v in boss_z5])
            bore_grid.append([v[0] for v in bore_z5])
        else:
            boss_grid.append([mesh.add_vert(x, y, z) for x, y in boss_xy])
            bore_grid.append([mesh.add_vert(x, y, z) for x, y in bore_xy])

    # Define cutout patches (sector_i_start, sector_i_end, z_row_start) on boss & bore:
    #   Grub screw (+X): i in [-2, -1, 0, +1] (4 sectors, from i=-2 to i=+2), z_row = 1 (Z=9.0..14.0)
    #   Cross-pin (+Y):  i in [i_py-2 .. i_py+1] (4 sectors), z_row = 3 (Z=14.6..18.4)
    #   Cross-pin (-Y):  i in [i_ny-2 .. i_ny+1] (4 sectors), z_row = 3 (Z=14.6..18.4)
    def _sector_set(center_i: int, half_span: int) -> set:
        return {(center_i + k) % n for k in range(-half_span, half_span)}

    grub_sectors = _sector_set(i_px, 2)
    pin_py_sectors = _sector_set(i_py, 2)
    pin_ny_sectors = _sector_set(i_ny, 2)

    # Emit regular quads for boss outer wall and bore inner wall, skipping cutout patches
    for zr in range(len(z_levels) - 1):
        for i in range(n):
            j = (i + 1) % n
            skip = (
                (zr == 1 and i in grub_sectors)
                or (zr == 3 and (i in pin_py_sectors or i in pin_ny_sectors))
            )
            if not skip:
                mesh.add_quad(boss_grid[zr][i], boss_grid[zr][j], boss_grid[zr + 1][j], boss_grid[zr + 1][i])
                mesh.add_quad(bore_grid[zr][i], bore_grid[zr + 1][i], bore_grid[zr + 1][j], bore_grid[zr][j])

    # Helper to stitch a 4-sector x 1-zrow cylindrical patch to a circular hole ring
    def _stitch_patch_to_hole(
        grid: List[List[int]],
        center_i: int,
        zr: int,
        hole_ring: List[int],
        inward: bool,
    ) -> None:
        """Stitch a 4-sector wide x 1-zrow tall patch on a cylinder/D-bore to a 16-vert hole ring."""
        # Boundary vertices around the patch in CCW order when viewed from outside the cylinder:
        # Bottom edge (left->right): i = center-2 .. center+2 at zr
        # Right edge (bot->top):     center+2 at zr -> zr+1
        # Top edge (right->left):    center+2 .. center-2 at zr+1
        # Left edge (top->bot):      center-2 at zr+1 -> zr
        # Total boundary = 4 + 1 + 4 + 1 = 10 edges -> map cleanly to 16-vert hole ring!
        # Let's build the exact perimeter loop of 10 vertices:
        b_pts = [grid[zr][(center_i + k) % n] for k in (-2, -1, 0, 1, 2)]
        t_pts = [grid[zr + 1][(center_i + k) % n] for k in (2, 1, 0, -1, -2)]
        # hole_ring has 16 vertices ordered CCW when viewed from outside:
        #   0..4: bottom arc (matching b_pts[0..4])
        #   4..8: right arc  (matching b_pts[4] -> t_pts[0])
        #   8..12: top arc   (matching t_pts[0..4])
        #   12..16: left arc (matching t_pts[4] -> b_pts[0])
        m = len(hole_ring)
        assert m == 16

        def emit_tri(a: int, b: int, c: int) -> None:
            if not inward:
                mesh.add_tri(a, b, c)
            else:
                mesh.add_tri(a, c, b)

        # Bottom 4 quads: b_pts[k]..b_pts[k+1] <-> hole_ring[k]..hole_ring[k+1]
        for k in range(4):
            emit_tri(b_pts[k], b_pts[k + 1], hole_ring[k + 1])
            emit_tri(b_pts[k], hole_ring[k + 1], hole_ring[k])
        # Right edge (b_pts[4] -> t_pts[0]) <-> hole_ring[4..8]
        emit_tri(b_pts[4], hole_ring[5], hole_ring[4])
        emit_tri(b_pts[4], hole_ring[6], hole_ring[5])
        emit_tri(b_pts[4], t_pts[0], hole_ring[6])
        emit_tri(t_pts[0], hole_ring[7], hole_ring[6])
        emit_tri(t_pts[0], hole_ring[8], hole_ring[7])
        # Top 4 quads: t_pts[k]..t_pts[k+1] <-> hole_ring[8+k]..hole_ring[8+k+1]
        for k in range(4):
            emit_tri(t_pts[k], t_pts[k + 1], hole_ring[8 + k + 1])
            emit_tri(t_pts[k], hole_ring[8 + k + 1], hole_ring[8 + k])
        # Left edge (t_pts[4] -> b_pts[0]) <-> hole_ring[12..16]
        emit_tri(t_pts[4], hole_ring[13], hole_ring[12])
        emit_tri(t_pts[4], hole_ring[14], hole_ring[13])
        emit_tri(t_pts[4], b_pts[0], hole_ring[14])
        emit_tri(b_pts[0], hole_ring[15], hole_ring[14])
        emit_tri(b_pts[0], hole_ring[0], hole_ring[15])

    # 3. Captive M3 hex-nut drop-in pocket (X=4.25..6.95, Y=-2.85..+2.85, Z=8.2..20.0)
    #    Opens at boss top (Z=20.0). Its +X wall (X=6.95) and -X wall (X=4.25) both have
    #    a Ø3.4 mm M3 grub screw bore at (Y=0, Z=11.5) connecting to outer boss and inner D-flat!
    nx0, nx1 = p.nut_x_min_mm, p.nut_x_max_mm
    ny0, ny1 = -p.nut_half_y_mm, p.nut_half_y_mm
    nz0, nz1 = p.nut_z_bot_mm, p.total_h_mm

    # Nut pocket 8 corner vertices
    nb00 = mesh.add_vert(nx0, ny0, nz0)
    nb10 = mesh.add_vert(nx1, ny0, nz0)
    nb11 = mesh.add_vert(nx1, ny1, nz0)
    nb01 = mesh.add_vert(nx0, ny1, nz0)
    nt00 = mesh.add_vert(nx0, ny0, nz1)
    nt10 = mesh.add_vert(nx1, ny0, nz1)
    nt11 = mesh.add_vert(nx1, ny1, nz1)
    nt01 = mesh.add_vert(nx0, ny1, nz1)

    # Nut pocket bottom (+Z inward face into cavity), -Y wall (+Y normal), +Y wall (-Y normal)
    mesh.add_quad(nb00, nb10, nb11, nb01)  # Bottom floor facing +Z
    mesh.add_quad(nb00, nt00, nt10, nb10)  # -Y wall facing +Y
    mesh.add_quad(nb11, nt11, nt01, nb01)  # +Y wall facing -Y

    # 16-vertex circular rings for the M3 grub screw bore along +X (center Y=0, Z=11.5)
    # Ordered CCW when viewed from +X looking toward -X (angles -135 deg -> +225 deg
    # so indices 0..4 are bottom, 4..8 are +Y/right, 8..12 are top, 12..16 are -Y/left)
    def _grub_ring_at_x(x_fn) -> List[int]:
        ring = []
        for k in range(16):
            ang = math.radians(-135.0 + 360.0 * k / 16.0)
            y = r_grub * math.cos(ang)
            z = p.grub_z_mm + r_grub * math.sin(ang)
            x = x_fn(y, z)
            ring.append(mesh.add_vert(x, y, z))
        return ring

    grub_boss_ring = _grub_ring_at_x(lambda y, z: math.sqrt(max(r_boss * r_boss - y * y, 0.0)))
    grub_nut_outer_ring = _grub_ring_at_x(lambda y, z: nx1)
    grub_nut_inner_ring = _grub_ring_at_x(lambda y, z: nx0)
    grub_bore_ring = _grub_ring_at_x(lambda y, z: x_flat)

    # Stitch boss outer patch (+X, zr=1) to grub_boss_ring
    _stitch_patch_to_hole(boss_grid, i_px, 1, grub_boss_ring, inward=False)
    # Tube from boss outer wall to nut pocket outer wall (X=6.95)
    _add_tube(mesh, grub_boss_ring, grub_nut_outer_ring, flip=False)
    # Nut pocket +X wall (facing -X into pocket) with hole grub_nut_outer_ring
    # Corners viewed from +X (CCW): (nb10, nb11, nt11, nt10); facing -X -> flip=True
    _add_rect_with_circle_hole_3d(mesh, (nb10, nb11, nt11, nt10), grub_nut_outer_ring, flip=True)
    # Nut pocket -X wall (facing +X into pocket) with hole grub_nut_inner_ring
    # Corners viewed from +X (CCW): (nb00, nb01, nt01, nt00); facing +X -> flip=False
    _add_rect_with_circle_hole_3d(mesh, (nb00, nb01, nt01, nt00), grub_nut_inner_ring, flip=False)
    # Tube from nut pocket inner wall (X=4.25) to D-shaft flat (X=2.65)
    _add_tube(mesh, grub_nut_inner_ring, grub_bore_ring, flip=False)
    # Stitch D-bore inner patch (+X, zr=1) to grub_bore_ring
    _stitch_patch_to_hole(bore_grid, i_px, 1, grub_bore_ring, inward=True)

    # 4. Ø2.2 mm cross-pin bore along Y axis (center X=0, Z=16.5) on both +Y and -Y sides
    def _pin_ring(sign_y: float, radius: float) -> List[int]:
        ring = []
        for k in range(16):
            # Viewed from outside (+Y: local right = -X, local up = +Z;
            #                      -Y: local right = +X, local up = +Z)
            ang = math.radians(-135.0 + 360.0 * k / 16.0)
            u = r_pin * math.cos(ang)  # along cylinder CCW tangent
            z = p.cross_pin_z_mm + r_pin * math.sin(ang)
            x = -sign_y * u
            y = sign_y * math.sqrt(max(radius * radius - x * x, 0.0))
            ring.append(mesh.add_vert(x, y, z))
        return ring

    # +Y side
    pin_py_boss = _pin_ring(+1.0, r_boss)
    pin_py_bore = _pin_ring(+1.0, r_bore)
    _stitch_patch_to_hole(boss_grid, i_py, 3, pin_py_boss, inward=False)
    _add_tube(mesh, pin_py_boss, pin_py_bore, flip=False)
    _stitch_patch_to_hole(bore_grid, i_py, 3, pin_py_bore, inward=True)

    # -Y side
    pin_ny_boss = _pin_ring(-1.0, r_boss)
    pin_ny_bore = _pin_ring(-1.0, r_bore)
    _stitch_patch_to_hole(boss_grid, i_ny, 3, pin_ny_boss, inward=False)
    _add_tube(mesh, pin_ny_boss, pin_ny_bore, flip=False)
    _stitch_patch_to_hole(bore_grid, i_ny, 3, pin_ny_bore, inward=True)

    # 5. Boss top cap (Z = 20.0 mm): outer = boss_xy, holes = [bore_xy (CW), nut_pocket (CW)]
    boss_top = [(boss_grid[-1][i], boss_xy[i]) for i in range(n)]
    bore_top_cw = list(reversed([(bore_grid[-1][i], bore_xy[i]) for i in range(n)]))
    # Nut pocket top opening (CW): (nt00, nt01, nt11, nt10)
    nut_top_cw = [
        (nt00, (nx0, ny0)),
        (nt01, (nx0, ny1)),
        (nt11, (nx1, ny1)),
        (nt10, (nx1, ny0)),
    ]
    for a, b, c in triangulate_2d_with_holes(boss_top, [bore_top_cw, nut_top_cw]):
        mesh.add_tri(a, b, c)

    return mesh


# ---------------------------------------------------------------------------
# Part 2: 5x VL53L0X Angled ToF Bezel (cad/petg_tof_bezel_5x.stl)
# ---------------------------------------------------------------------------

def build_tof_bezel(p: ToFBezelParams = ToFBezelParams()) -> ManifoldMesh:
    """Build 5x VL53L0X angled baffle mount at [-65, -26, 0, +26, +65] deg with
    22 mm optical recess, fitting strictly inside X=135..160, Y=-86..+86, Z=32..44.

    Constructed as a zero-T-junction 3-tier manifold:
      - Bottom floor plate: Z = 32..34 (full outer silhouette + 4x M3 mount holes)
      - Middle baffle core: Z = 34..42 (5 recessed 22 mm angled optical channels)
      - Top roof brow:      Z = 42..44 (full outer silhouette + 4x M3 mount holes)
    """
    mesh = ManifoldMesh("petg_tof_bezel_5x")

    z0 = p.z_min               # 32.0
    z1 = p.z_min + p.floor_h   # 34.0
    z2 = p.z_max - p.roof_h    # 42.0
    z3 = p.z_max               # 44.0

    # Define the 5 angled optical channels (each exactly 22.0 mm deep, 9.2 mm wide).
    # Each channel is a U-shaped notch opening through the front/side perimeter:
    #   (sensor_center_x, sensor_center_y, angle_deg)
    # Verified to fit strictly inside X=[135..160], Y=[-86..+86] with generous baffle walls:
    #   -65 deg: back (144.0, -66.0) -> aperture (153.3, -86.0),  length = 22.1 mm
    #   -26 deg: back (140.2, -26.0) -> aperture (160.0, -35.6),  length = 22.0 mm
    #     0 deg: back (138.0,   0.0) -> aperture (160.0,   0.0),  length = 22.0 mm
    #   +26 deg: back (140.2, +26.0) -> aperture (160.0, +35.6),  length = 22.0 mm
    #   +65 deg: back (144.0, +66.0) -> aperture (153.3, +86.0),  length = 22.1 mm
    hw = p.channel_w_mm / 2.0  # 4.6 mm

    def _channel_notch(bx: float, by: float, ang_deg: float, front_x: Optional[float] = None, side_y: Optional[float] = None):
        """Return (mouth_start, back_1, back_2, mouth_end) in CCW outer traversal order."""
        rad = math.radians(ang_deg)
        dx, dy = math.cos(rad), math.sin(rad)
        # Left normal (CCW 90 deg)
        nx, ny = -dy, dx
        # Back corners of sensor pocket
        b_right = (bx - hw * nx, by - hw * ny)
        b_left = (bx + hw * nx, by + hw * ny)
        # Project rays forward to outer boundary line
        if front_x is not None:
            t_r = (front_x - b_right[0]) / dx
            t_l = (front_x - b_left[0]) / dx
            m_right = (front_x, b_right[1] + t_r * dy)
            m_left = (front_x, b_left[1] + t_l * dy)
        else:
            assert side_y is not None
            t_r = (side_y - b_right[1]) / dy
            t_l = (side_y - b_left[1]) / dy
            m_right = (b_right[0] + t_r * dx, side_y)
            m_left = (b_left[0] + t_l * dx, side_y)
        return m_right, b_right, b_left, m_left

    # Outer silhouette (CCW):
    #   Rear edge:  (135, +86) -> (135, -86)
    #   Right side: (135, -86) -> (160, -86)   [contains -65 deg notch]
    #   Front face: (160, -86) -> (160, +86)   [contains -26, 0, +26 deg notches]
    #   Left side:  (160, +86) -> (135, +86)   [contains +65 deg notch]
    n_m65 = _channel_notch(144.0, -66.0, -65.0, side_y=p.y_min)
    n_m26 = _channel_notch(140.2, -26.0, -26.0, front_x=p.x_max)
    n_0 = _channel_notch(138.0, 0.0, 0.0, front_x=p.x_max)
    n_p26 = _channel_notch(140.2, 26.0, 26.0, front_x=p.x_max)
    n_p65 = _channel_notch(144.0, 66.0, 65.0, side_y=p.y_max)

    # Order mouth endpoints along CCW perimeter:
    # Right side (y = -86, x goes 135 -> 160): n_m65[3] (smaller x) -> n_m65[0] (larger x)
    # Wait: check x of m_left vs m_right for -65 deg!
    def _ordered_notch(notch, along_vec: Vec2):
        mr, br, bl, ml = notch
        # Check dot product of (ml - mr) with along_vec
        if (ml[0] - mr[0]) * along_vec[0] + (ml[1] - mr[1]) * along_vec[1] >= 0:
            return (mr, br, bl, ml)
        return (ml, bl, br, mr)

    ch_m65 = _ordered_notch(n_m65, (1.0, 0.0))   # Right side: +X direction
    ch_m26 = _ordered_notch(n_m26, (0.0, 1.0))   # Front face: +Y direction
    ch_0 = _ordered_notch(n_0, (0.0, 1.0))       # Front face: +Y direction
    ch_p26 = _ordered_notch(n_p26, (0.0, 1.0))   # Front face: +Y direction
    ch_p65 = _ordered_notch(n_p65, (-1.0, 0.0))  # Left side:  -X direction

    notches = [ch_m65, ch_m26, ch_0, ch_p26, ch_p65]

    # Build the outer perimeter with exact mouth split points so ZERO T-junctions occur!
    # Each element in outer_segs is either ("solid", p_a, p_b) or ("notch", (m0, b0, b1, m1))
    outer_pts: List[Vec2] = [
        (p.x_min, p.y_min),
        ch_m65[0], ch_m65[3],
        (p.x_max, p.y_min),
        ch_m26[0], ch_m26[3],
        ch_0[0], ch_0[3],
        ch_p26[0], ch_p26[3],
        (p.x_max, p.y_max),
        ch_p65[0], ch_p65[3],
        (p.x_min, p.y_max),
    ]
    # Indices in outer_pts where each notch mouth spans (idx -> idx+1)
    notch_edge_map: Dict[int, Tuple[Vec2, Vec2, Vec2, Vec2]] = {
        1: ch_m65,
        4: ch_m26,
        6: ch_0,
        8: ch_p26,
        11: ch_p65,
    }

    # 4x M3 mounting clearance holes in solid pillars between sensor bays
    m3_centers = [(146.0, -48.0), (146.0, -14.0), (146.0, 14.0), (146.0, 48.0)]
    m3_holes_cw = [circle_pts(cx, cy, p.m3_hole_d / 2.0, n=16, ccw=False) for cx, cy in m3_centers]

    # Create outer perimeter vertices at all 4 Z levels (z0, z1, z2, z3)
    o_z = [
        [(mesh.add_vert(x, y, z), (x, y)) for x, y in outer_pts]
        for z in (z0, z1, z2, z3)
    ]
    m3_z0 = [[(mesh.add_vert(x, y, z0), (x, y)) for x, y in h] for h in m3_holes_cw]
    m3_z3 = [[(mesh.add_vert(x, y, z3), (x, y)) for x, y in h] for h in m3_holes_cw]

    # Bottom cap (Z = z0, -Z normal) & Top cap (Z = z3, +Z normal)
    for a, b, c in triangulate_2d_with_holes(o_z[0], m3_z0):
        mesh.add_tri(a, c, b)
    for a, b, c in triangulate_2d_with_holes(o_z[3], m3_z3):
        mesh.add_tri(a, b, c)

    # 4x M3 through-hole walls (full height Z = z0..z3)
    for bh, th in zip(m3_z0, m3_z3):
        m = len(bh)
        for i in range(m):
            j = (i + 1) % m
            mesh.add_quad(bh[i][0], bh[j][0], th[j][0], th[i][0])

    # Outer walls & recessed optical channel notches
    n_out = len(outer_pts)
    for i in range(n_out):
        j = (i + 1) % n_out
        # Bottom band (z0..z1) and top band (z2..z3) are always closed outer walls
        mesh.add_quad(o_z[0][i][0], o_z[0][j][0], o_z[1][j][0], o_z[1][i][0])
        mesh.add_quad(o_z[2][i][0], o_z[2][j][0], o_z[3][j][0], o_z[3][i][0])

        if i not in notch_edge_map:
            # Solid middle wall (z1..z2)
            mesh.add_quad(o_z[1][i][0], o_z[1][j][0], o_z[2][j][0], o_z[2][i][0])
        else:
            # Open optical channel mouth on z1..z2 -> build 3 recessed baffle walls + floor + ceiling
            m0, b0, b1, m1 = notch_edge_map[i]
            v_m0_1 = o_z[1][i][0]
            v_m1_1 = o_z[1][j][0]
            v_m0_2 = o_z[2][i][0]
            v_m1_2 = o_z[2][j][0]
            v_b0_1 = mesh.add_vert(b0[0], b0[1], z1)
            v_b1_1 = mesh.add_vert(b1[0], b1[1], z1)
            v_b0_2 = mesh.add_vert(b0[0], b0[1], z2)
            v_b1_2 = mesh.add_vert(b1[0], b1[1], z2)

            # 3 vertical baffle walls (m0->b0->b1->m1, outward normal points into the channel)
            mesh.add_quad(v_m0_1, v_b0_1, v_b0_2, v_m0_2)
            mesh.add_quad(v_b0_1, v_b1_1, v_b1_2, v_b0_2)
            mesh.add_quad(v_b1_1, v_m1_1, v_m1_2, v_b1_2)

            # Channel floor at z1 (normal +Z): CCW polygon (m0, m1, b1, b0)
            mesh.add_quad(v_m0_1, v_m1_1, v_b1_1, v_b0_1)
            # Channel ceiling at z2 (normal -Z): CW polygon (m0, b0, b1, m1)
            mesh.add_quad(v_m0_2, v_b0_2, v_b1_2, v_m1_2)

    return mesh


# ---------------------------------------------------------------------------
# Part 3: Light-Blocking TCRT5000 Edge-Sensor Skirt (cad/petg_tcrt_skirt.stl)
# ---------------------------------------------------------------------------

def build_tcrt_skirt(p: TcrtSkirtParams = TcrtSkirtParams()) -> ManifoldMesh:
    """Build light-blocking matte-black PETG shroud for TCRT5000 edge sensor.

    Envelope: 14.0 x 16.0 x 13.0 mm (X=0..14, Y=0..16, Z=3.2..16.2).
      - Bottom rim at Z = 3.2 mm (3.0-3.5 mm ground clearance)
      - Internal PCB seating ledge at Z = 6.0 mm (5-7 mm target lens height)
      - 4-sided lower light-blocking skirt (Z = 3.2..7.5)
      - 3-sided upper shroud (Z = 7.5..16.2) with open rear above Z=12 for wire exit
      - Integrated rear M3 mounting block (Ø3.4 mm through-hole at X=7.0, Y=13.7)
    """
    mesh = ManifoldMesh("petg_tcrt_skirt")

    x0, x1 = p.x_min, p.x_max
    y0, y1 = p.y_min, p.y_max
    w = p.wall_mm
    yb = p.rear_block_y_mm  # 11.4

    # Z levels:
    #   za = 3.2  (bottom skirt rim)
    #   zb = 6.0  (lens seating ledge bottom)
    #   zc = 7.5  (lens seating ledge top)
    #   zd = 12.0 (rear mounting block top)
    #   ze = 16.2 (3-sided upper shroud top)
    za, zb, zc, zd, ze = p.z_min, p.lens_z_mm, p.lens_z_mm + p.ledge_h_mm, p.rear_block_z_top, p.z_max

    # Optical cavity (Z=3.2..6.0): X=[1.6..12.4], Y=[1.6..11.4]
    # Narrower optical aperture at ledge (Z=6.0..7.5): X=[2.4..11.6], Y=[2.4..10.6]
    # Upper sensor bay (Z=7.5..16.2): X=[1.6..12.4], Y=[1.6..11.4] (and open rear Y>11.4 above Z=12.0)
    # M3 hole in rear mounting block (Z=3.2..12.0) at (7.0, 13.7)
    m3_cw = circle_pts(7.0, 13.7, p.m3_hole_d / 2.0, n=16, ccw=False)

    # Outer rectangle with split points at Y = yb (11.4) so Z=12.0 transition has zero T-junctions
    outer_pts = [
        (x0, y0), (x1, y0), (x1, yb), (x1, y1), (x0, y1), (x0, yb)
    ]
    # Cavities (CW):
    cav_wide_cw = rect_pts(x0 + w, y0 + w, x1 - w, yb, ccw=False)
    cav_ap_cw = rect_pts(x0 + w + 0.8, y0 + w + 0.8, x1 - w - 0.8, yb - 0.8, ccw=False)

    # --- Band 1: Lower skirt Z = za..zb (3.2..6.0) ---
    o_za = [(mesh.add_vert(x, y, za), (x, y)) for x, y in outer_pts]
    o_zb = [(mesh.add_vert(x, y, zb), (x, y)) for x, y in outer_pts]
    cw_za = [(mesh.add_vert(x, y, za), (x, y)) for x, y in cav_wide_cw]
    cw_zb = [(mesh.add_vert(x, y, zb), (x, y)) for x, y in cav_wide_cw]
    ap_zb = [(mesh.add_vert(x, y, zb), (x, y)) for x, y in cav_ap_cw]
    ap_zc = [(mesh.add_vert(x, y, zc), (x, y)) for x, y in cav_ap_cw]
    cw_zc = [(mesh.add_vert(x, y, zc), (x, y)) for x, y in cav_wide_cw]
    o_zc = [(mesh.add_vert(x, y, zc), (x, y)) for x, y in outer_pts]
    o_zd = [(mesh.add_vert(x, y, zd), (x, y)) for x, y in outer_pts]
    cw_zd = [(mesh.add_vert(x, y, zd), (x, y)) for x, y in cav_wide_cw]

    m3_za = [(mesh.add_vert(x, y, za), (x, y)) for x, y in m3_cw]
    m3_zd = [(mesh.add_vert(x, y, zd), (x, y)) for x, y in m3_cw]

    # Bottom cap (Z = za, -Z normal): outer minus cav_wide minus M3
    for a, b, c in triangulate_2d_with_holes(o_za, [cw_za, m3_za]):
        mesh.add_tri(a, c, b)

    # Ledge underside (Z = zb, -Z normal): ring between cav_wide (CCW) and cav_ap (CW)
    cw_zb_ccw = list(reversed(cw_zb))
    for a, b, c in triangulate_2d_with_holes(cw_zb_ccw, [ap_zb]):
        mesh.add_tri(a, c, b)

    # Ledge topside (Z = zc, +Z normal): ring between cav_wide (CCW) and cav_ap (CW)
    cw_zc_ccw = list(reversed(cw_zc))
    for a, b, c in triangulate_2d_with_holes(cw_zc_ccw, [ap_zc]):
        mesh.add_tri(a, b, c)

    # Vertical walls from za -> zb -> zc -> zd
    def _ring_wall(r0, r1):
        m = len(r0)
        for i in range(m):
            j = (i + 1) % m
            mesh.add_quad(r0[i][0], r0[j][0], r1[j][0], r1[i][0])

    # Outer walls za->zb->zc->zd (continuous)
    _ring_wall(o_za, o_zb)
    _ring_wall(o_zb, o_zc)
    _ring_wall(o_zc, o_zd)
    # Inner cavity walls: za->zb (wide), zb->zc (aperture), zc->zd (wide)
    _ring_wall(cw_za, cw_zb)
    _ring_wall(ap_zb, ap_zc)
    _ring_wall(cw_zc, cw_zd)
    # M3 hole wall (za->zd)
    _ring_wall(m3_za, m3_zd)

    # --- Transition at Z = zd (12.0) to U-shaped upper shroud (Z = zd..ze = 12.0..16.2) ---
    # Above Z = 12.0, the solid region is a 3-sided U-wall around the sensor bay:
    #   Outer U: (x0, yb) -> (x0, y0) -> (x1, y0) -> (x1, yb)
    #   Inner U: (x1-w, yb) -> (x1-w, y0+w) -> (x0+w, y0+w) -> (x0+w, yb)
    # Notice that the rear block top at Z = zd is the rectangle [x0..x1] x [yb..y1]
    # MINUS the M3 hole, and its front edge at Y=yb is split at (x0+w, yb) and (x1-w, yb)!
    v_u_l_d = cw_zd[3][0]   # (x0+w, yb, zd) -> check cav_wide_cw order!
    # Let's index cav_wide_cw explicitly:
    # rect_pts(x0+w, y0+w, x1-w, yb, ccw=False) = [(x0+w, yb), (x1-w, yb), (x1-w, y0+w), (x0+w, y0+w)]
    # Wait: reversed([(x0+w, y0+w), (x1-w, y0+w), (x1-w, yb), (x0+w, yb)])
    #      = [(x0+w, yb), (x1-w, yb), (x1-w, y0+w), (x0+w, y0+w)]
    # Let's verify exact coordinates:
    assert abs(cw_zd[0][1][0] - (x0 + w)) < 1e-9 and abs(cw_zd[0][1][1] - yb) < 1e-9
    assert abs(cw_zd[1][1][0] - (x1 - w)) < 1e-9 and abs(cw_zd[1][1][1] - yb) < 1e-9
    assert abs(cw_zd[2][1][0] - (x1 - w)) < 1e-9 and abs(cw_zd[2][1][1] - (y0 + w)) < 1e-9
    assert abs(cw_zd[3][1][0] - (x0 + w)) < 1e-9 and abs(cw_zd[3][1][1] - (y0 + w)) < 1e-9

    # Rear block top cap at Z = zd (+Z normal):
    # Polygon CCW: (x0, yb) -> (x0+w, yb) -> (x1-w, yb) -> (x1, yb) -> (x1, y1) -> (x0, y1)
    # Minus M3 hole (m3_zd)
    rear_top_ccw = [
        o_zd[5],   # (x0, yb)
        cw_zd[0],  # (x0+w, yb)
        cw_zd[1],  # (x1-w, yb)
        o_zd[2],   # (x1, yb)
        o_zd[3],   # (x1, y1)
        o_zd[4],   # (x0, y1)
    ]
    for a, b, c in triangulate_2d_with_holes(rear_top_ccw, [m3_zd]):
        mesh.add_tri(a, b, c)

    # Wait: edge (cw_zd[0] -> cw_zd[1]) is shared between rear_top_ccw (+Z cap) and
    # the inner cavity back wall (cw_zc[0]..cw_zc[1]..cw_zd[1]..cw_zd[0])!
    # Check orientation of inner cavity back wall:
    # _ring_wall(cw_zc, cw_zd) adds quad(cw_zc[0], cw_zc[1], cw_zd[1], cw_zd[0]),
    # which has top edge (cw_zd[1] -> cw_zd[0]) — exact opposite of rear_top_ccw (cw_zd[0] -> cw_zd[1])!
    # Check outer edges on rear_top_ccw:
    # (o_zd[2] -> o_zd[3] -> o_zd[4] -> o_zd[5]) matches opposite of _ring_wall(o_zc, o_zd)!
    # Check edges (o_zd[5] -> cw_zd[0]) and (cw_zd[1] -> o_zd[2]):
    # They will be shared with the vertical rear end-caps of the U-wall rising from zd to ze!

    # Upper 3-sided U-wall loop (CCW) at Z = zd and Z = ze:
    u_zd = [
        o_zd[0],   # (x0, y0)
        o_zd[1],   # (x1, y0)
        o_zd[2],   # (x1, yb)
        cw_zd[1],  # (x1-w, yb)
        cw_zd[2],  # (x1-w, y0+w)
        cw_zd[3],  # (x0+w, y0+w)
        cw_zd[0],  # (x0+w, yb)
        o_zd[5],   # (x0, yb)
    ]
    u_ze = [(mesh.add_vert(pt[0], pt[1], ze), pt) for _, pt in u_zd]

    # U-wall vertical faces (zd -> ze)
    _ring_wall(u_zd, u_ze)

    # U-wall top cap at Z = ze (+Z normal)
    for a, b, c in triangulate_2d_with_holes(u_ze, []):
        mesh.add_tri(a, b, c)

    return mesh


# ---------------------------------------------------------------------------
# Part 4: 2 mm Vented PETG Thermal Shelf (cad/petg_thermal_shelf.stl)
# ---------------------------------------------------------------------------

def build_thermal_shelf(p: ThermalShelfParams = ThermalShelfParams()) -> ManifoldMesh:
    """Build 2 mm vented PETG thermal shelf separating BTS7960 heatsinks (z>=36)
    from 3S LiPo soft-pack (z<=30.5), inside X=82..132, Y=-62..+62, Z=33..35.
    """
    mesh = ManifoldMesh("petg_thermal_shelf")
    outer_ccw = rect_pts(p.x_min, p.y_min, p.x_max, p.y_max, ccw=True)
    holes_cw: List[List[Vec2]] = []

    # 4x corner M3 chassis standoff holes (Ø3.4 mm)
    for sx in (85.5, 128.5):
        for sy in (-58.5, 58.5):
            holes_cw.append(circle_pts(sx, sy, p.m3_hole_d / 2.0, n=16, ccw=False))

    # 8x BTS7960 driver mounting holes (4 per side, Ø3.4 mm)
    for bx in (88.0, 126.0):
        for by in (-53.0, -17.0, 17.0, 53.0):
            holes_cw.append(circle_pts(bx, by, p.m3_hole_d / 2.0, n=16, ccw=False))

    # 8x convection cooling vent slots (4 under BTS7960_R, 4 under BTS7960_L)
    # Each slot: 26.0 mm (X=94..120) x 4.0 mm in Y, 3.5 mm solid PETG ribs between slots
    for side in (-1.0, 1.0):
        for k in range(4):
            yc = side * (23.75 + k * 7.5)
            holes_cw.append(rect_pts(94.0, yc - 2.0, 120.0, yc + 2.0, ccw=False))

    # 1x central wire-routing / airflow relief slot between the two drivers
    holes_cw.append(rect_pts(97.0, -4.0, 117.0, 4.0, ccw=False))

    extrude_prism_with_holes(mesh, outer_ccw, holes_cw, p.z_min, p.z_max)
    return mesh


# ---------------------------------------------------------------------------
# Pillow Orthographic Preview Renderer (--preview-png)
# ---------------------------------------------------------------------------

def render_preview_png(meshes: Sequence[Tuple[ManifoldMesh, MeshReport]], out_png: Path) -> None:
    """Render a 2x2 grid of shaded Top/Front/Iso orthographic projections via Pillow."""
    from PIL import Image, ImageDraw

    W, H = 1600, 1100
    img = Image.new("RGB", (W, H), (248, 250, 252))
    draw = ImageDraw.Draw(img)

    # Title banner
    draw.rectangle([0, 0, W, 52], fill=(15, 23, 42))
    draw.text((20, 16), "Yantra X Autonomous Akhada - Parametric PETG Parts Orthographic Verification Preview", fill=(255, 255, 255))

    cell_w = W // 2
    cell_h = (H - 52) // 2

    def project_view(
        mesh: ManifoldMesh,
        box: Tuple[int, int, int, int],
        view_mode: str,
        label: str,
        base_rgb: Tuple[int, int, int],
    ) -> None:
        x0, y0, x1, y1 = box
        draw.rectangle([x0, y0, x1, y1], fill=(255, 255, 255), outline=(203, 213, 225))
        draw.text((x0 + 8, y0 + 6), label, fill=(51, 65, 85))

        # Camera transform
        def xform(v: Vec3) -> Vec3:
            x, y, z = v
            if view_mode == "top":
                return (x, y, z)
            if view_mode == "front":
                return (y, z, -x)
            # Isometric (yaw 35 deg, pitch 30 deg)
            cy, sy = math.cos(math.radians(38.0)), math.sin(math.radians(38.0))
            cp, sp = math.cos(math.radians(28.0)), math.sin(math.radians(28.0))
            xr = x * cy - y * sy
            yr = x * sy + y * cy
            zr = z
            return (xr, yr * sp + zr * cp, yr * cp - zr * sp)

        tv = [xform(v) for v in mesh.verts]
        uxs = [v[0] for v in tv]
        uys = [v[1] for v in tv]
        umin, umax = min(uxs), max(uxs)
        vmin, vmax = min(uys), max(uys)
        span_u = max(umax - umin, 1e-6)
        span_v = max(vmax - vmin, 1e-6)
        pad = 24
        pw = (x1 - x0) - 2 * pad
        ph = (y1 - y0) - 2 * pad - 14
        scale = min(pw / span_u, ph / span_v)
        cx_px = (x0 + x1) * 0.5
        cy_px = (y0 + y1 + 14) * 0.5
        uc = (umin + umax) * 0.5
        vc = (vmin + vmax) * 0.5

        light = (0.35, 0.45, 0.82)
        llen = math.sqrt(sum(c * c for c in light))
        light = (light[0] / llen, light[1] / llen, light[2] / llen)

        # Painter's algorithm sort by average depth
        tri_draw = []
        for a, b, c in mesh.tris:
            p0, p1, p2 = tv[a], tv[b], tv[c]
            ux, uy, uz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
            wx, wy, wz = p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]
            nx = uy * wz - uz * wy
            ny = uz * wx - ux * wz
            nz = ux * wy - uy * wx
            if nz <= 0.0:
                continue  # Backface cull
            nlen = math.sqrt(nx * nx + ny * ny + nz * nz)
            if nlen <= 1e-12:
                continue
            ndotl = max(0.0, (nx * light[0] + ny * light[1] + nz * light[2]) / nlen)
            shade = 0.32 + 0.68 * ndotl
            col = (
                min(255, int(base_rgb[0] * shade)),
                min(255, int(base_rgb[1] * shade)),
                min(255, int(base_rgb[2] * shade)),
            )
            depth = (p0[2] + p1[2] + p2[2]) / 3.0
            pts2 = [
                (cx_px + (p[0] - uc) * scale, cy_px - (p[1] - vc) * scale)
                for p in (p0, p1, p2)
            ]
            tri_draw.append((depth, pts2, col))

        tri_draw.sort(key=lambda item: item[0])
        for _, pts2, col in tri_draw:
            draw.polygon(pts2, fill=col, outline=(30, 41, 59))

    palette = [
        (56, 142, 200),
        (45, 160, 130),
        (90, 105, 125),
        (195, 115, 55),
    ]

    for idx, (mesh, rep) in enumerate(meshes):
        col_i = idx % 2
        row_i = idx // 2
        cx0 = col_i * cell_w + 12
        cy0 = 52 + row_i * cell_h + 12
        cx1 = (col_i + 1) * cell_w - 12
        cy1 = 52 + (row_i + 1) * cell_h - 12

        draw.rectangle([cx0, cy0, cx1, cy1], fill=(241, 245, 249), outline=(148, 163, 184))
        bmin, bmax = rep.bbox_min, rep.bbox_max
        dx, dy, dz = bmax[0] - bmin[0], bmax[1] - bmin[1], bmax[2] - bmin[2]
        hdr = (
            f"{rep.name}.stl  |  {rep.triangles} tris  |  "
            f"AABB: {dx:.1f}x{dy:.1f}x{dz:.1f} mm  |  "
            f"Vol: {rep.volume_mm3/1000:.2f} cm3 ({rep.mass_g_solid:.1f} g solid)  |  "
            f"Manifold: {'PASS' if rep.is_valid else 'FAIL'}"
        )
        draw.text((cx0 + 10, cy0 + 8), hdr, fill=(15, 23, 42))

        inner_y0 = cy0 + 30
        inner_y1 = cy1 - 8
        inner_w = (cx1 - cx0 - 24) // 3
        for vi, (mode, lbl) in enumerate((("top", "Top (XY)"), ("front", "Front (YZ)"), ("iso", "Isometric"))):
            vx0 = cx0 + 8 + vi * (inner_w + 4)
            vx1 = vx0 + inner_w
            project_view(mesh, (vx0, inner_y0, vx1, inner_y1), mode, lbl, palette[idx % len(palette)])

    out_png.parent.mkdir(parents=True, exist_ok=True)
    img.save(out_png)


# ---------------------------------------------------------------------------
# Optional FreeCAD Export Hook (when run under freecadcmd)
# ---------------------------------------------------------------------------

def build_freecad_solids(stl_paths: Sequence[Path], out_dir: Path) -> None:
    """Convert generated manifold STLs into FreeCAD .FCStd and .step solids."""
    try:
        import FreeCAD  # type: ignore
        import Mesh     # type: ignore
        import Part     # type: ignore
    except ImportError as exc:
        raise RuntimeError(
            "FreeCAD Python modules not found. Run this flag inside freecadcmd: "
            "freecadcmd cad/petg_parts_stl.py --freecad-export"
        ) from exc

    doc = FreeCAD.newDocument("YantraX_PETG_Parts")
    for stl_path in stl_paths:
        m = Mesh.Mesh(str(stl_path))
        shape = Part.Shape()
        shape.makeShapeFromMesh(m.Topology, 0.05)
        solid = Part.makeSolid(shape)
        obj = doc.addObject("Part::Feature", stl_path.stem)
        obj.Shape = solid
        step_path = out_dir / f"{stl_path.stem}.step"
        solid.exportStep(str(step_path))
    doc.recompute()
    doc.saveAs(str(out_dir / "yantra_x_petg_parts.FCStd"))


# ---------------------------------------------------------------------------
# CLI Entrypoint
# ---------------------------------------------------------------------------

def generate_all(
    out_dir: Path,
    write_files: bool = True,
    preview_png: Optional[Path] = None,
    freecad_export: bool = False,
) -> List[MeshReport]:
    dfm = DFMParams()
    hub_p = WheelHubParams()
    tof_p = ToFBezelParams()
    tcrt_p = TcrtSkirtParams()
    shelf_p = ThermalShelfParams()

    specs = [
        (
            build_wheel_hub(hub_p, dfm),
            out_dir / "petg_wheel_hub_6mm.stl",
            ((-16.0, -16.0, 0.0), (16.0, 16.0, 20.0)),
        ),
        (
            build_tof_bezel(tof_p),
            out_dir / "petg_tof_bezel_5x.stl",
            ((135.0, -86.0, 32.0), (160.0, 86.0, 44.0)),
        ),
        (
            build_tcrt_skirt(tcrt_p),
            out_dir / "petg_tcrt_skirt.stl",
            ((0.0, 0.0, 3.2), (14.0, 16.0, 16.2)),
        ),
        (
            build_thermal_shelf(shelf_p),
            out_dir / "petg_thermal_shelf.stl",
            ((82.0, -62.0, 33.0), (132.0, 62.0, 35.0)),
        ),
    ]

    reports: List[MeshReport] = []
    mesh_pairs: List[Tuple[ManifoldMesh, MeshReport]] = []

    for mesh, stl_path, expected_aabb in specs:
        rep = mesh.verify(stl_path, expected_aabb=expected_aabb, rho_g_cm3=dfm.petg_rho_g_cm3)
        reports.append(rep)
        mesh_pairs.append((mesh, rep))
        if not rep.is_valid:
            raise RuntimeError(
                f"Manifold/AABB check FAILED for {rep.name}: "
                f"boundary={rep.boundary_edges}, non_manifold={rep.non_manifold_edges}, "
                f"winding={rep.winding_errors}, zero_area={rep.zero_area_tris}, "
                f"shells={rep.shells}, vol={rep.volume_mm3:.2f}, aabb_ok={rep.aabb_ok}"
            )
        if write_files:
            mesh.write_binary_stl(stl_path)

    if preview_png is not None:
        render_preview_png(mesh_pairs, preview_png)

    if freecad_export:
        build_freecad_solids([p for _, p, _ in specs], out_dir)

    return reports


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Generate and verify parametric PETG STL parts.")
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=Path(__file__).resolve().parent,
        help="Output directory for binary .stl files (default: cad/)",
    )
    parser.add_argument(
        "--verify-only",
        action="store_true",
        help="Run geometry & manifold verification without writing .stl files",
    )
    parser.add_argument(
        "--preview-png",
        type=Path,
        default=None,
        help="Render orthographic verification PNG via Pillow",
    )
    parser.add_argument(
        "--freecad-export",
        action="store_true",
        help="Export .FCStd and .step solids when executed inside freecadcmd",
    )
    args = parser.parse_args(argv)

    reports = generate_all(
        out_dir=args.out_dir,
        write_files=not args.verify_only,
        preview_png=args.preview_png,
        freecad_export=args.freecad_export,
    )

    print("PETG Parametric STL Verification Report")
    print("=" * 108)
    print(
        f"{'Part':<24} {'Tris':>6} {'Bnd':>4} {'NM':>3} {'Shl':>3} "
        f"{'Vol(cm3)':>9} {'Mass(g)':>8} {'AABB X..Y..Z (mm)':<38} {'Status'}"
    )
    print("-" * 108)
    for r in reports:
        aabb_str = (
            f"X[{r.bbox_min[0]:.1f},{r.bbox_max[0]:.1f}] "
            f"Y[{r.bbox_min[1]:.1f},{r.bbox_max[1]:.1f}] "
            f"Z[{r.bbox_min[2]:.1f},{r.bbox_max[2]:.1f}]"
        )
        status = "PASS" if r.is_valid else "FAIL"
        print(
            f"{r.name:<24} {r.triangles:>6} {r.boundary_edges:>4} {r.non_manifold_edges:>3} "
            f"{r.shells:>3} {r.volume_mm3/1000.0:>9.2f} {r.mass_g_solid:>8.2f} "
            f"{aabb_str:<38} {status}"
        )
    print("=" * 108)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
