#!/usr/bin/env python3
"""11-part 3D assembly, coaxiality, AABB collision, and 250 mm box verifier.

Loads the 2 GI sheet DXF flat patterns (folded into robot 3D coordinates) and
all 9 binary PETG STL meshes (15 mounted instances + 1 standalone fit coupon)
directly from disk, then asserts:
  1. Strict 2-manifold topology & positive volume on every PETG STL.
  2. < 0.05 mm coaxiality on every mating M3/M4 hole, Velcro slot, and TCRT
     window pair between GI DXFs and PETG STLs (extracted from mesh geometry).
  3. Zero pairwise 3D AABB collisions among all mounted CAD solid parts (and
     zero penetration into the 20.0 deg sloped GI front plow underside).
  4. Full folded envelope (incl. 70x40 mm wheels) fits strictly inside the
     Yantra X 250 x 250 x 250 mm inspection box.
  5. Full CAD volume-to-mass breakdown (solid PETG + typical sliced est.).

Usage:
    python cad/verify_assembly.py
    python cad/verify_assembly.py --preview-png assembly_preview.png
"""

from __future__ import annotations

import argparse
import math
import struct
import sys
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

Vec2 = Tuple[float, float]
Vec3 = Tuple[float, float, float]
AABB = Tuple[Vec3, Vec3]

PETG_RHO_G_CM3 = 1.27
GI_RHO_G_CM3 = 7.85
BASE_THICK_MM = 0.70          # 24G GI
PLOW_THICK_MM = 1.00          # 20G GI
BASE_Z_BOT = 7.00             # Sits on 7.0 mm front PTFE skids
BASE_Z_TOP = BASE_Z_BOT + BASE_THICK_MM  # 7.70 mm
PLOW_SLOPE_DEG = 20.0
PLOW_TIP_X = 220.0
PLOW_TIP_Z = 2.00
BOX_LIMIT_MM = 250.0
COAX_TOL_MM = 0.05


# ---------------------------------------------------------------------------
# Binary STL Loader & Transform Helpers
# ---------------------------------------------------------------------------

@dataclass
class TriMesh:
    name: str
    verts: List[Vec3]
    tris: List[Tuple[int, int, int]]

    def volume_mm3(self) -> float:
        vol6 = 0.0
        verts = self.verts
        for a, b, c in self.tris:
            v0, v1, v2 = verts[a], verts[b], verts[c]
            vol6 += (
                v0[0] * (v1[1] * v2[2] - v1[2] * v2[1])
                + v0[1] * (v1[2] * v2[0] - v1[0] * v2[2])
                + v0[2] * (v1[0] * v2[1] - v1[1] * v2[0])
            )
        return vol6 / 6.0

    def aabb(self) -> AABB:
        xs = [v[0] for v in self.verts]
        ys = [v[1] for v in self.verts]
        zs = [v[2] for v in self.verts]
        return ((min(xs), min(ys), min(zs)), (max(xs), max(ys), max(zs)))

    def transformed(self, fn) -> "TriMesh":
        return TriMesh(self.name, [fn(v) for v in self.verts], list(self.tris))

    def check_manifold(self) -> Tuple[int, int]:
        und: Dict[Tuple[int, int], int] = defaultdict(int)
        for a, b, c in self.tris:
            for p, q in ((a, b), (b, c), (c, a)):
                ek = (p, q) if p < q else (q, p)
                und[ek] += 1
        bnd = sum(1 for c in und.values() if c == 1)
        nm = sum(1 for c in und.values() if c > 2)
        return bnd, nm


def load_binary_stl(path: Path, name: Optional[str] = None, tol_dec: int = 5) -> TriMesh:
    data = path.read_bytes()
    if len(data) < 84:
        raise ValueError(f"STL too short: {path}")
    tri_count = struct.unpack_from("<I", data, 80)[0]
    expected_len = 84 + tri_count * 50
    if len(data) != expected_len:
        raise ValueError(f"STL size mismatch for {path}: got {len(data)}, expected {expected_len}")
    scale = 10 ** tol_dec
    vmap: Dict[Tuple[int, int, int], int] = {}
    verts: List[Vec3] = []
    tris: List[Tuple[int, int, int]] = []
    offset = 84
    unpack_tri = struct.Struct("<12fH").unpack_from
    for _ in range(tri_count):
        vals = unpack_tri(data, offset)
        offset += 50
        ids = []
        for k in range(3):
            x, y, z = vals[3 + 3 * k], vals[4 + 3 * k], vals[5 + 3 * k]
            key = (round(x * scale), round(y * scale), round(z * scale))
            idx = vmap.get(key)
            if idx is None:
                idx = len(verts)
                verts.append((key[0] / scale, key[1] / scale, key[2] / scale))
                vmap[key] = idx
            ids.append(idx)
        if ids[0] != ids[1] and ids[1] != ids[2] and ids[0] != ids[2]:
            tris.append((ids[0], ids[1], ids[2]))
    return TriMesh(name or path.stem, verts, tris)


def aabb_overlap(a: AABB, b: AABB, tol: float = 1e-3) -> bool:
    """Return True if two AABBs strictly overlap (touching faces allowed)."""
    for i in range(3):
        if a[1][i] <= b[0][i] + tol or b[1][i] <= a[0][i] + tol:
            return False
    return True


def aabb_overlap_depth(a: AABB, b: AABB) -> Vec3:
    return tuple(min(a[1][i], b[1][i]) - max(a[0][i], b[0][i]) for i in range(3))  # type: ignore[return-value]


# ---------------------------------------------------------------------------
# Minimal DXF R12 Reader (Extracts Circles, Line/Arc Loops)
# ---------------------------------------------------------------------------

def parse_dxf_circles(path: Path, layer: str = "CUT_INNER") -> List[Tuple[float, float, float]]:
    lines = path.read_text(encoding="ascii").splitlines()
    circles: List[Tuple[float, float, float]] = []
    i = 0
    n = len(lines)
    while i + 1 < n:
        code = lines[i].strip()
        val = lines[i + 1].strip()
        if code == "0" and val == "CIRCLE":
            i += 2
            ent_layer = ""
            cx = cy = r = 0.0
            while i + 1 < n:
                c2 = lines[i].strip()
                v2 = lines[i + 1].strip()
                if c2 == "0":
                    break
                if c2 == "8":
                    ent_layer = v2
                elif c2 == "10":
                    cx = float(v2)
                elif c2 == "20":
                    cy = float(v2)
                elif c2 == "40":
                    r = float(v2)
                i += 2
            if ent_layer == layer:
                circles.append((cx, cy, r))
            continue
        i += 2
    return circles


def parse_dxf_inner_rect_centers(path: Path) -> List[Tuple[float, float, float, float]]:
    """Group connected CUT_INNER LINE/ARC entities into rounded-rect (cx, cy, w, h)."""
    lines = path.read_text(encoding="ascii").splitlines()
    pts_groups: List[Tuple[Vec2, Vec2]] = []
    i = 0
    n = len(lines)
    while i + 1 < n:
        code = lines[i].strip()
        val = lines[i + 1].strip()
        if code == "0" and val in ("LINE", "ARC"):
            kind = val
            i += 2
            ent_layer = ""
            x1 = y1 = x2 = y2 = cx = cy = r = a0 = a1 = 0.0
            while i + 1 < n:
                c2 = lines[i].strip()
                v2 = lines[i + 1].strip()
                if c2 == "0":
                    break
                if c2 == "8":
                    ent_layer = v2
                elif c2 == "10":
                    x1 = cx = float(v2)
                elif c2 == "20":
                    y1 = cy = float(v2)
                elif c2 == "11":
                    x2 = float(v2)
                elif c2 == "21":
                    y2 = float(v2)
                elif c2 == "40":
                    r = float(v2)
                elif c2 == "50":
                    a0 = float(v2)
                elif c2 == "51":
                    a1 = float(v2)
                i += 2
            if ent_layer == "CUT_INNER":
                if kind == "LINE":
                    pts_groups.append(((x1, y1), (x2, y2)))
                else:
                    p0 = (cx + r * math.cos(math.radians(a0)), cy + r * math.sin(math.radians(a0)))
                    p1 = (cx + r * math.cos(math.radians(a1)), cy + r * math.sin(math.radians(a1)))
                    pts_groups.append((p0, p1))
            continue
        i += 2

    # Union-find segments sharing endpoints within 0.05 mm
    m = len(pts_groups)
    parent = list(range(m))

    def find(a: int) -> int:
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    for a in range(m):
        for b in range(a + 1, m):
            pa0, pa1 = pts_groups[a]
            pb0, pb1 = pts_groups[b]
            if any(
                math.hypot(pa[0] - pb[0], pa[1] - pb[1]) < 0.05
                for pa in (pa0, pa1)
                for pb in (pb0, pb1)
            ):
                ra, rb = find(a), find(b)
                if ra != rb:
                    parent[ra] = rb

    clusters: Dict[int, List[Vec2]] = defaultdict(list)
    for idx, (p0, p1) in enumerate(pts_groups):
        clusters[find(idx)].extend([p0, p1])

    rects: List[Tuple[float, float, float, float]] = []
    for pts in clusters.values():
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        x0, x1 = min(xs), max(xs)
        y0, y1 = min(ys), max(ys)
        rects.append(((x0 + x1) * 0.5, (y0 + y1) * 0.5, x1 - x0, y1 - y0))
    return rects


# ---------------------------------------------------------------------------
# Mesh Feature Extraction (Extract Real Hole Centers Directly From STL!)
# ---------------------------------------------------------------------------

def extract_vertical_hole_centers(
    mesh: TriMesh,
    z_slice: float,
    target_d: float,
    d_tol: float = 0.20,
) -> List[Vec2]:
    """Extract (cx, cy) of vertical cylindrical holes intersecting plane z=z_slice."""
    # Find vertices on the exact plane z_slice whose neighbors lie strictly on an arc
    # Cluster connected vertices lying on horizontal face z=z_slice with degree >= 2
    adj: Dict[int, set[int]] = defaultdict(set)
    for a, b, c in mesh.tris:
        pts = (a, b, c)
        for p, q in ((a, b), (b, c), (c, a)):
            if abs(mesh.verts[p][2] - z_slice) < 0.05 and abs(mesh.verts[q][2] - z_slice) < 0.05:
                # Keep edge if it connects to a vertical wall (another tri has different z)
                adj[p].add(q)
                adj[q].add(p)

    # Better: filter specifically for edges shared by a vertical-ish triangle!
    vert_edges: Dict[int, set[int]] = defaultdict(set)
    for a, b, c in mesh.tris:
        v0, v1, v2 = mesh.verts[a], mesh.verts[b], mesh.verts[c]
        ux, uy, uz = v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]
        wx, wy, wz = v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]
        nx = uy * wz - uz * wy
        ny = uz * wx - ux * wz
        nz = ux * wy - uy * wx
        nlen = math.sqrt(nx * nx + ny * ny + nz * nz)
        if nlen < 1e-9 or abs(nz / nlen) > 0.25:
            continue
        for p, q in ((a, b), (b, c), (c, a)):
            if abs(mesh.verts[p][2] - z_slice) < 0.05 and abs(mesh.verts[q][2] - z_slice) < 0.05:
                vert_edges[p].add(q)
                vert_edges[q].add(p)

    visited = set()
    centers: List[Vec2] = []
    for start in vert_edges:
        if start in visited:
            continue
        comp = []
        stack = [start]
        visited.add(start)
        while stack:
            cur = stack.pop()
            comp.append(cur)
            for nb in vert_edges[cur]:
                if nb not in visited:
                    visited.add(nb)
                    stack.append(nb)
        if len(comp) < 10:
            continue
        xs = [mesh.verts[i][0] for i in comp]
        ys = [mesh.verts[i][1] for i in comp]
        dx = max(xs) - min(xs)
        dy = max(ys) - min(ys)
        if abs(dx - target_d) <= d_tol and abs(dy - target_d) <= d_tol:
            cx = sum(xs) / len(xs)
            cy = sum(ys) / len(ys)
            centers.append((cx, cy))
    return centers


def extract_vertical_slot_centers(
    mesh: TriMesh,
    z_slice: float,
    target_wh: Vec2,
    tol: float = 0.25,
) -> List[Vec2]:
    """Extract (cx, cy) of rectangular vertical through-slots on plane z=z_slice."""
    vert_edges: Dict[int, set[int]] = defaultdict(set)
    for a, b, c in mesh.tris:
        v0, v1, v2 = mesh.verts[a], mesh.verts[b], mesh.verts[c]
        ux, uy, uz = v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]
        wx, wy, wz = v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]
        nx = uy * wz - uz * wy
        ny = uz * wx - ux * wz
        nz = ux * wy - uy * wx
        nlen = math.sqrt(nx * nx + ny * ny + nz * nz)
        if nlen < 1e-9 or abs(nz / nlen) > 0.25:
            continue
        for p, q in ((a, b), (b, c), (c, a)):
            if abs(mesh.verts[p][2] - z_slice) < 0.05 and abs(mesh.verts[q][2] - z_slice) < 0.05:
                vert_edges[p].add(q)
                vert_edges[q].add(p)

    visited = set()
    centers: List[Vec2] = []
    tw, th = target_wh
    for start in vert_edges:
        if start in visited:
            continue
        comp = []
        stack = [start]
        visited.add(start)
        while stack:
            cur = stack.pop()
            comp.append(cur)
            for nb in vert_edges[cur]:
                if nb not in visited:
                    visited.add(nb)
                    stack.append(nb)
        xs = [mesh.verts[i][0] for i in comp]
        ys = [mesh.verts[i][1] for i in comp]
        dx = max(xs) - min(xs)
        dy = max(ys) - min(ys)
        if abs(dx - tw) <= tol and abs(dy - th) <= tol:
            centers.append(((min(xs) + max(xs)) * 0.5, (min(ys) + max(ys)) * 0.5))
    return centers


def extract_sloped_hole_centers(
    mesh: TriMesh,
    slope_deg: float,
    tip_x: float,
    tip_z: float,
    target_d: float,
    d_tol: float = 0.25,
) -> List[Vec3]:
    """Extract 3D centers of holes sitting on the inclined plow underside plane."""
    sin_a = math.sin(math.radians(slope_deg))
    cos_a = math.cos(math.radians(slope_deg))
    tan_a = math.tan(math.radians(slope_deg))

    def dist_to_plane(v: Vec3) -> float:
        # Signed distance along outward normal (sin_a, 0, cos_a)
        zp = tip_z + (tip_x - v[0]) * tan_a
        return (v[2] - zp) * cos_a

    # Collect edges lying on the sloped plane shared with a hole-wall triangle (dot(n, n_plane) ~ 0)
    hole_edges: Dict[int, set[int]] = defaultdict(set)
    for a, b, c in mesh.tris:
        v0, v1, v2 = mesh.verts[a], mesh.verts[b], mesh.verts[c]
        ux, uy, uz = v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]
        wx, wy, wz = v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]
        nx = uy * wz - uz * wy
        ny = uz * wx - ux * wz
        nz = ux * wy - uy * wx
        nlen = math.sqrt(nx * nx + ny * ny + nz * nz)
        if nlen < 1e-9:
            continue
        ndot = abs((nx * sin_a + nz * cos_a) / nlen)
        if ndot > 0.25:
            continue
        for p, q in ((a, b), (b, c), (c, a)):
            if abs(dist_to_plane(mesh.verts[p])) < 0.05 and abs(dist_to_plane(mesh.verts[q])) < 0.05:
                hole_edges[p].add(q)
                hole_edges[q].add(p)

    visited = set()
    centers: List[Vec3] = []
    for start in hole_edges:
        if start in visited:
            continue
        comp = []
        stack = [start]
        visited.add(start)
        while stack:
            cur = stack.pop()
            comp.append(cur)
            for nb in hole_edges[cur]:
                if nb not in visited:
                    visited.add(nb)
                    stack.append(nb)
        if len(comp) < 10:
            continue
        pts = [mesh.verts[i] for i in comp]
        # Span along slope tangent (-cos_a, 0, sin_a) and Y
        cx = sum(p[0] for p in pts) / len(pts)
        cy = sum(p[1] for p in pts) / len(pts)
        cz = sum(p[2] for p in pts) / len(pts)
        us = [-(p[0] - cx) * cos_a + (p[2] - cz) * sin_a for p in pts]
        vs = [p[1] - cy for p in pts]
        if abs((max(us) - min(us)) - target_d) <= d_tol and abs((max(vs) - min(vs)) - target_d) <= d_tol:
            centers.append((cx, cy, cz))
    return centers


# ---------------------------------------------------------------------------
# Folded GI Sheet Sub-Boxes (Exact 0.70 mm / 1.00 mm Metal Plates)
# ---------------------------------------------------------------------------

def build_gi_baseplate_boxes() -> List[Tuple[str, AABB]]:
    t = BASE_THICK_MM
    zb, zt = BASE_Z_BOT, BASE_Z_TOP
    zf_top = zb + 15.0  # 22.0 mm flange top
    return [
        ("GI_base_floor_bay",      ((10.0, -70.0, zb),     (160.0, 70.0, zt))),
        ("GI_base_floor_front",    ((160.0, -70.0, zb),    (178.0, 70.0, zt))),
        ("GI_base_floor_wing_r",   ((140.0, -114.0, zb),   (178.0, -70.0, zt))),
        ("GI_base_floor_wing_l",   ((140.0, 70.0, zb),     (178.0, 114.0, zt))),
        ("GI_base_flange_rear",    ((10.0 - t, -65.0, zt), (10.0, 65.0, zf_top))),
        ("GI_base_flange_r_rear",  ((14.0, -70.0 - t, zt), (40.0, -70.0, zf_top))),
        ("GI_base_flange_r_notch", ((40.0, -70.0 - t, zt), (80.0, -70.0, zb + 8.0))),
        ("GI_base_flange_r_front", ((80.0, -70.0 - t, zt), (136.0, -70.0, zf_top))),
        ("GI_base_flange_l_rear",  ((14.0, 70.0, zt),      (40.0, 70.0 + t, zf_top))),
        ("GI_base_flange_l_notch", ((40.0, 70.0, zt),      (80.0, 70.0 + t, zb + 8.0))),
        ("GI_base_flange_l_front", ((80.0, 70.0, zt),      (136.0, 70.0 + t, zf_top))),
        ("GI_base_flange_front",   ((160.0, -66.0, zt),    (160.0 + t, 66.0, zf_top))),
    ]


def build_gi_plow_box_mesh() -> TriMesh:
    """Folded 20G (1.00 mm) front plow slab (20.0 deg slope, X=160..220, Y=-114..+114)."""
    sin_a = math.sin(math.radians(PLOW_SLOPE_DEG))
    cos_a = math.cos(math.radians(PLOW_SLOPE_DEG))
    tan_a = math.tan(math.radians(PLOW_SLOPE_DEG))
    x0, x1 = 160.0, PLOW_TIP_X
    y0, y1 = -114.0, 114.0
    zb0 = PLOW_TIP_Z + (PLOW_TIP_X - x0) * tan_a
    zb1 = PLOW_TIP_Z
    dx_n, dz_n = PLOW_THICK_MM * sin_a, PLOW_THICK_MM * cos_a
    verts = [
        (x0, y0, zb0), (x1, y0, zb1), (x1, y1, zb1), (x0, y1, zb0),
        (x0 + dx_n, y0, zb0 + dz_n), (x1 + dx_n, y0, zb1 + dz_n),
        (x1 + dx_n, y1, zb1 + dz_n), (x0 + dx_n, y1, zb0 + dz_n),
    ]
    tris = [
        (0, 2, 1), (0, 3, 2),
        (4, 5, 6), (4, 6, 7),
        (0, 1, 5), (0, 5, 4),
        (1, 2, 6), (1, 6, 5),
        (2, 3, 7), (2, 7, 6),
        (3, 0, 4), (3, 4, 7),
    ]
    return TriMesh("GI_plow_20g", verts, tris)


def plow_plane_signed_dist(v: Vec3) -> float:
    """Signed distance above the 20.0 deg plow underside plane (positive = penetrates plow)."""
    tan_a = math.tan(math.radians(PLOW_SLOPE_DEG))
    cos_a = math.cos(math.radians(PLOW_SLOPE_DEG))
    z_under = PLOW_TIP_Z + (PLOW_TIP_X - v[0]) * tan_a
    return (v[2] - z_under) * cos_a


# ---------------------------------------------------------------------------
# Placed Assembly Definition (All 11 CAD Parts!)
# ---------------------------------------------------------------------------

@dataclass
class PlacedPart:
    label: str
    stl_name: str
    mesh: TriMesh
    collision_boxes: List[Tuple[str, AABB]]
    infill_factor: float          # Effective mass fraction vs 100% solid PETG
    through_base_floor: bool = False  # True for TCRT skirts seated through floor slots


def build_assembly(cad_dir: Path) -> Tuple[List[PlacedPart], TriMesh, Dict[str, TriMesh]]:
    raw: Dict[str, TriMesh] = {}
    stl_names = [
        "petg_wheel_hub_6mm",
        "petg_tof_bezel_5x",
        "petg_tcrt_skirt",
        "petg_thermal_shelf",
        "petg_motor_clamp_37mm",
        "petg_lipo_cradle",
        "petg_rear_panel_kcd4",
        "petg_plow_gusset",
        "petg_fit_coupon",
    ]
    for sn in stl_names:
        raw[sn] = load_binary_stl(cad_dir / f"{sn}.stl", name=sn)

    # Wheel hub rotation: local +Z -> robot +Y (left) or -Y (right) at axle (60, ±74, 35)
    hub_l = raw["petg_wheel_hub_6mm"].transformed(lambda v: (60.0 + v[0], 74.0 + v[2], 35.0 - v[1]))
    hub_r = raw["petg_wheel_hub_6mm"].transformed(lambda v: (60.0 + v[0], -74.0 - v[2], 35.0 + v[1]))

    tof = raw["petg_tof_bezel_5x"]
    shelf = raw["petg_thermal_shelf"]
    clamp_r = raw["petg_motor_clamp_37mm"].transformed(lambda v: (v[0], v[1] - 41.0, v[2]))
    clamp_l = raw["petg_motor_clamp_37mm"].transformed(lambda v: (v[0], v[1] + 41.0, v[2]))
    lipo = raw["petg_lipo_cradle"]
    rear = raw["petg_rear_panel_kcd4"]
    gusset_r = raw["petg_plow_gusset"].transformed(lambda v: (v[0], v[1] - 92.0, v[2]))
    gusset_l = raw["petg_plow_gusset"].transformed(lambda v: (v[0], v[1] + 92.0, v[2]))

    # LiPo cradle stepped solid decomposed into exact non-hollow sub-AABBs:
    #   main tray X=81.2..119.3, Y=-60..+60 + 4.5 mm firewall rib X=78.2..82.7, Y=-18.5..+18.5
    lipo_boxes = [
        ("lipo_cradle_tray",     ((81.2, -60.0, 7.7), (119.3, 60.0, 23.7))),
        ("lipo_cradle_firewall", ((78.2, -18.5, 7.7), (82.7, 18.5, 23.7))),
    ]

    placed: List[PlacedPart] = [
        PlacedPart("wheel_hub_R",    "petg_wheel_hub_6mm",    hub_r,    [("wheel_hub_R", hub_r.aabb())],    1.00),
        PlacedPart("wheel_hub_L",    "petg_wheel_hub_6mm",    hub_l,    [("wheel_hub_L", hub_l.aabb())],    1.00),
        PlacedPart("tof_bezel_5x",   "petg_tof_bezel_5x",     tof,      [("tof_bezel_5x", tof.aabb())],     0.55),
        PlacedPart("thermal_shelf",  "petg_thermal_shelf",    shelf,    [("thermal_shelf", shelf.aabb())],  1.00),
        PlacedPart("motor_clamp_R",  "petg_motor_clamp_37mm", clamp_r,  [("motor_clamp_R", clamp_r.aabb())], 1.00),
        PlacedPart("motor_clamp_L",  "petg_motor_clamp_37mm", clamp_l,  [("motor_clamp_L", clamp_l.aabb())], 1.00),
        PlacedPart("lipo_cradle",    "petg_lipo_cradle",      lipo,     lipo_boxes,                         0.55),
        PlacedPart("rear_panel_kcd4","petg_rear_panel_kcd4",  rear,     [("rear_panel_kcd4", rear.aabb())], 0.55),
        PlacedPart("plow_gusset_R",  "petg_plow_gusset",      gusset_r, [("plow_gusset_R", gusset_r.aabb())], 0.85),
        PlacedPart("plow_gusset_L",  "petg_plow_gusset",      gusset_l, [("plow_gusset_L", gusset_l.aabb())], 0.85),
    ]

    # 6x TCRT5000 skirts (local X=0..14, Y=0..16, Z=3.2..16.2; center X=7, Y=8)
    tcrt_positions = [
        ("tcrt_BR", 22.0,  -58.0, True),
        ("tcrt_BL", 22.0,   58.0, True),
        ("tcrt_MR", 108.0, -92.0, False),
        ("tcrt_ML", 108.0,  92.0, False),
        ("tcrt_FR", 150.0, -95.0, True),
        ("tcrt_FL", 150.0,  95.0, True),
    ]
    for lbl, cx, cy, thru_floor in tcrt_positions:
        tm = raw["petg_tcrt_skirt"].transformed(lambda v, cx=cx, cy=cy: (cx + v[0] - 7.0, cy + v[1] - 8.0, v[2]))
        placed.append(PlacedPart(lbl, "petg_tcrt_skirt", tm, [(lbl, tm.aabb())], 1.00, through_base_floor=thru_floor))

    plow_mesh = build_gi_plow_box_mesh()
    return placed, plow_mesh, raw


# ---------------------------------------------------------------------------
# Verification Suite
# ---------------------------------------------------------------------------

def run_verification(cad_dir: Path, preview_png: Optional[Path] = None) -> int:
    placed, plow_mesh, raw = build_assembly(cad_dir)
    gi_base_dxf = cad_dir / "gi_baseplate_24g_flat.dxf"
    gi_plow_dxf = cad_dir / "gi_plow_20g_flat.dxf"

    # 1. Manifold & volume check on all 9 raw STLs
    print("1. PETG STL Integrity Check (9 parts)")
    print("-" * 92)
    for sn, mesh in raw.items():
        bnd, nm = mesh.check_manifold()
        vol = mesh.volume_mm3()
        assert bnd == 0 and nm == 0 and vol > 0.0, f"{sn}: bnd={bnd} nm={nm} vol={vol}"
        print(f"  [PASS] {sn:<24} tris={len(mesh.tris):>4}  bnd={bnd} nm={nm}  vol={vol/1000.0:>6.2f} cm3")

    # 2. Parse DXF mating features directly from CAD artifacts
    sys.path.insert(0, str(cad_dir))
    import gi_sheet_patterns as gsp  # noqa: E402

    bp = gsp.BaseplateParams()
    pp = gsp.PlowParams()
    base_d = gsp.build_baseplate(bp)
    plow_d = gsp.build_plow(pp)

    base_circles = parse_dxf_circles(gi_base_dxf)
    base_rects = parse_dxf_inner_rect_centers(gi_base_dxf)
    plow_circles = parse_dxf_circles(gi_plow_dxf)

    # Fold GI plow M4 holes from flat (y, s) -> robot 3D (x, y, z)
    cos_a = math.cos(math.radians(PLOW_SLOPE_DEG))
    sin_a = math.sin(math.radians(PLOW_SLOPE_DEG))
    plow_holes_3d: List[Vec3] = [
        (PLOW_TIP_X - s * cos_a, y, PLOW_TIP_Z + s * sin_a)
        for y, s, _r in plow_circles
    ]

    by_label = {p.label: p for p in placed}

    def nearest_2d(pt: Vec2, candidates: Sequence[Vec2]) -> float:
        return min(math.hypot(pt[0] - c[0], pt[1] - c[1]) for c in candidates)

    def nearest_3d(pt: Vec3, candidates: Sequence[Vec3]) -> float:
        return min(math.sqrt((pt[0] - c[0]) ** 2 + (pt[1] - c[1]) ** 2 + (pt[2] - c[2]) ** 2) for c in candidates)

    mating_results: List[Tuple[str, float]] = []

    # 2a. Motor clamp M3 holes (8x) vs GI baseplate DXF M3 circles
    gi_motor_m3 = [(cx, cy) for cx, cy, r in base_circles if abs(r - 1.7) < 0.05 and 40.0 <= cx <= 80.0]
    clamp_m3 = (
        extract_vertical_hole_centers(by_label["motor_clamp_R"].mesh, 7.7, 3.4)
        + extract_vertical_hole_centers(by_label["motor_clamp_L"].mesh, 7.7, 3.4)
    )
    assert len(gi_motor_m3) == 8 and len(clamp_m3) == 8, f"Expected 8 motor M3, got GI={len(gi_motor_m3)} PETG={len(clamp_m3)}"
    for i, gp in enumerate(sorted(gi_motor_m3)):
        mating_results.append((f"motor_clamp M3 #{i+1} ({gp[0]:.0f},{gp[1]:+.0f})", nearest_2d(gp, clamp_m3)))

    # 2b. LiPo cradle Velcro slots (2x) vs GI baseplate DXF Velcro rects
    gi_velcro = [(cx, cy) for cx, cy, w, h in base_rects if abs(w - 24.0) < 0.2 and abs(h - 4.0) < 0.2]
    lipo_velcro = extract_vertical_slot_centers(by_label["lipo_cradle"].mesh, 7.7, (24.0, 4.0))
    assert len(gi_velcro) == 2 and len(lipo_velcro) == 2, f"Expected 2 Velcro slots, got GI={len(gi_velcro)} PETG={len(lipo_velcro)}"
    for i, gp in enumerate(sorted(gi_velcro)):
        mating_results.append((f"lipo_cradle Velcro #{i+1} ({gp[0]:.0f},{gp[1]:+.0f})", nearest_2d(gp, lipo_velcro)))

    # 2c. Rear panel M3 rear standoffs (2x) vs GI baseplate DXF M3 circles
    gi_rear_m3 = [(cx, cy) for cx, cy, r in base_circles if abs(r - 1.7) < 0.05 and cx < 40.0]
    rear_m3 = extract_vertical_hole_centers(by_label["rear_panel_kcd4"].mesh, 50.0, 3.4)
    assert len(gi_rear_m3) == 2 and len(rear_m3) == 2, f"Expected 2 rear standoff M3, got GI={len(gi_rear_m3)} PETG={len(rear_m3)}"
    for i, gp in enumerate(sorted(gi_rear_m3)):
        mating_results.append((f"rear_panel standoff M3 #{i+1} ({gp[0]:.0f},{gp[1]:+.0f})", nearest_2d(gp, rear_m3)))

    # 2d. Plow gusset vertical wing M4 holes (4x) vs GI baseplate DXF M4 circles
    gi_wing_m4 = [(cx, cy) for cx, cy, r in base_circles if abs(r - 2.2) < 0.05 and 160.0 <= cx <= 165.0]
    gusset_m4 = (
        extract_vertical_hole_centers(by_label["plow_gusset_R"].mesh, 7.7, 4.4)
        + extract_vertical_hole_centers(by_label["plow_gusset_L"].mesh, 7.7, 4.4)
    )
    assert len(gi_wing_m4) == 4 and len(gusset_m4) == 4, f"Expected 4 wing M4, got GI={len(gi_wing_m4)} PETG={len(gusset_m4)}"
    for i, gp in enumerate(sorted(gi_wing_m4)):
        mating_results.append((f"plow_gusset wing M4 #{i+1} ({gp[0]:.0f},{gp[1]:+.0f})", nearest_2d(gp, gusset_m4)))

    # 2e. Plow gusset sloped M4 holes (2x at Y=±104) vs folded GI plow DXF M4 circles
    gi_plow_outer_m4 = [h for h in plow_holes_3d if abs(abs(h[1]) - 104.0) < 0.5]
    gusset_sloped_m4 = (
        extract_sloped_hole_centers(by_label["plow_gusset_R"].mesh, PLOW_SLOPE_DEG, PLOW_TIP_X, PLOW_TIP_Z, 4.4)
        + extract_sloped_hole_centers(by_label["plow_gusset_L"].mesh, PLOW_SLOPE_DEG, PLOW_TIP_X, PLOW_TIP_Z, 4.4)
    )
    assert len(gi_plow_outer_m4) == 2 and len(gusset_sloped_m4) >= 2, (
        f"Expected >=2 sloped plow M4, got GI={len(gi_plow_outer_m4)} PETG={len(gusset_sloped_m4)}"
    )
    for i, gp in enumerate(sorted(gi_plow_outer_m4, key=lambda p: p[1])):
        mating_results.append((
            f"plow_gusset plow M4 #{i+1} ({gp[0]:.2f},{gp[1]:+.0f},{gp[2]:.2f})",
            nearest_3d(gp, gusset_sloped_m4),
        ))

    # 2f. TCRT5000 skirts (4x slotted BL/BR/FL/FR) vs GI baseplate DXF optical slots
    gi_tcrt_slots = [(cx, cy) for cx, cy, w, h in base_rects if abs(w - 14.0) < 0.2 and abs(h - 10.0) < 0.2]
    assert len(gi_tcrt_slots) == 4
    for lbl in ("tcrt_BR", "tcrt_BL", "tcrt_FR", "tcrt_FL"):
        bb = by_label[lbl].mesh.aabb()
        sc = ((bb[0][0] + bb[1][0]) * 0.5, (bb[0][1] + bb[1][1]) * 0.5)
        mating_results.append((f"{lbl} optical slot ({sc[0]:.0f},{sc[1]:+.0f})", nearest_2d(sc, gi_tcrt_slots)))

    print("\n2. Fastener & Slot Coaxiality Check (DXF <-> STL, limit < 0.050 mm)")
    print("-" * 92)
    max_coax = 0.0
    for desc, err in mating_results:
        max_coax = max(max_coax, err)
        assert err < COAX_TOL_MM, f"Coaxiality FAIL on {desc}: {err:.4f} mm >= {COAX_TOL_MM} mm"
        print(f"  [PASS] {desc:<52} err = {err:.4f} mm")
    print(f"  => {len(mating_results)}/{len(mating_results)} mating pairs PASS | max error = {max_coax:.4f} mm")

    # 3. Pairwise 3D AABB collision check
    gi_boxes = build_gi_baseplate_boxes()
    all_boxes: List[Tuple[str, AABB, bool]] = [(n, b, False) for n, b in gi_boxes]
    for p in placed:
        for bn, bb in p.collision_boxes:
            all_boxes.append((bn, bb, p.through_base_floor))

    collisions: List[str] = []
    pairs_checked = 0
    for i in range(len(all_boxes)):
        n1, b1, thru1 = all_boxes[i]
        for j in range(i + 1, len(all_boxes)):
            n2, b2, thru2 = all_boxes[j]
            # Same-part sub-boxes (lipo tray & firewall)
            if n1.startswith("lipo_cradle_") and n2.startswith("lipo_cradle_"):
                continue
            # TCRT skirts intentionally seat through GI floor cutout slots
            if (thru1 and n2.startswith("GI_base_floor")) or (thru2 and n1.startswith("GI_base_floor")):
                continue
            pairs_checked += 1
            if aabb_overlap(b1, b2, tol=1e-3):
                ov = aabb_overlap_depth(b1, b2)
                collisions.append(f"{n1} <-> {n2}: overlap=({ov[0]:.2f}, {ov[1]:.2f}, {ov[2]:.2f}) mm")

    # Sloped GI Front Plow slab intersection check (exact 1.00 mm inclined plate)
    # Only flag vertices whose normal distance falls inside/below the metal slab
    # (parts sitting strictly ABOVE the plow top edge, like tof_bezel at Z>=32, clear it).
    plow_hits: List[str] = []
    for p in placed:
        for v in p.mesh.verts:
            if 160.0 <= v[0] <= PLOW_TIP_X and -114.0 <= v[1] <= 114.0:
                sd = plow_plane_signed_dist(v)
                if 0.05 < sd <= PLOW_THICK_MM + 0.05:
                    plow_hits.append(f"{p.label} v={v} dist=+{sd:.2f} mm")
                    break
                # Also flag any vertex crossing cleanly across the slab (check below top edge)
                if sd > PLOW_THICK_MM + 0.05 and v[2] < 24.85:
                    plow_hits.append(f"{p.label} v={v} above-slab-below-top dist=+{sd:.2f} mm")
                    break

    print("\n3. Pairwise 3D AABB Collision & Sloped Plow Clearance Check")
    print("-" * 92)
    assert not collisions, "3D AABB collisions detected:\n  " + "\n  ".join(collisions)
    assert not plow_hits, "GI front plow penetration detected:\n  " + "\n  ".join(plow_hits)
    print(f"  [PASS] {pairs_checked} solid box pairs checked -> 0 AABB collisions")
    print(f"  [PASS] Sloped 20.0 deg GI front plow underside -> 0 vertex penetrations")
    print("  [NOTE] petg_fit_coupon.stl is a standalone test gauge (excluded from robot envelope)")

    # 4. 250 x 250 x 250 mm Inspection Box Check (incl. 70x40 mm wheels & 2x Ø16 skids)
    ext_boxes: List[AABB] = [b for _, b, _ in all_boxes] + [
        plow_mesh.aabb(),
        ((25.0, -114.0, 0.0), (95.0, -74.0, 70.0)),   # Nominal 70x40 mm drive wheel R
        ((25.0, 74.0, 0.0),   (95.0, 114.0, 70.0)),   # Nominal 70x40 mm drive wheel L
        ((162.0, -98.0, 0.0), (178.0, -82.0, 7.0)),   # Front PTFE button skid R
        ((162.0, 82.0, 0.0),  (178.0, 98.0, 7.0)),    # Front PTFE button skid L
    ]
    env_min = tuple(min(b[0][i] for b in ext_boxes) for i in range(3))
    env_max = tuple(max(b[1][i] for b in ext_boxes) for i in range(3))
    env_len = env_max[0] - env_min[0]
    env_wid = env_max[1] - env_min[1]
    env_hgt = env_max[2] - env_min[2]

    print("\n4. 250 x 250 x 250 mm Inspection Box Envelope Check")
    print("-" * 92)
    print(
        f"  CAD Folded Envelope: X[{env_min[0]:.1f}, {env_max[0]:.1f}] = {env_len:.1f} mm "
        f"(margin +{BOX_LIMIT_MM - env_len:.1f} mm)"
    )
    print(
        f"                       Y[{env_min[1]:.1f}, {env_max[1]:.1f}] = {env_wid:.1f} mm "
        f"(margin +{BOX_LIMIT_MM - env_wid:.1f} mm)"
    )
    print(
        f"                       Z[{env_min[2]:.1f}, {env_max[2]:.1f}] = {env_hgt:.1f} mm "
        f"(margin +{BOX_LIMIT_MM - env_hgt:.1f} mm)"
    )
    assert env_len <= BOX_LIMIT_MM and env_wid <= BOX_LIMIT_MM and env_hgt <= BOX_LIMIT_MM, (
        f"Envelope exceeds 250 mm box: {env_len:.1f}x{env_wid:.1f}x{env_hgt:.1f} mm"
    )
    print("  [PASS] Fits strictly inside 250 x 250 x 250 mm competition inspection box")

    # 5. Full CAD Volume-to-Mass Breakdown (11 Parts)
    print("\n5. Full CAD Volume-to-Mass Breakdown (Mounted Robot Parts)")
    print("-" * 92)
    print(f"  {'Part':<28} {'Qty':>3} {'Vol/ea(cm3)':>12} {'Solid(g)':>10} {'Est.Print(g)':>13}")
    print("-" * 92)
    gi_total_g = base_d.mass_g + plow_d.mass_g
    print(f"  {'GI T-baseplate (24G/0.7mm)':<28} {1:>3} {base_d.net_area_mm2*BASE_THICK_MM/1000:>12.2f} {base_d.mass_g:>10.1f} {base_d.mass_g:>13.1f}")
    print(f"  {'GI front plow (20G/1.0mm)':<28} {1:>3} {plow_d.net_area_mm2*PLOW_THICK_MM/1000:>12.2f} {plow_d.mass_g:>10.1f} {plow_d.mass_g:>13.1f}")

    grouped_qty: Dict[str, Tuple[int, float, float]] = {}
    for p in placed:
        vol_cm3 = p.mesh.volume_mm3() / 1000.0
        if p.stl_name not in grouped_qty:
            grouped_qty[p.stl_name] = (1, vol_cm3, p.infill_factor)
        else:
            q, v, f = grouped_qty[p.stl_name]
            grouped_qty[p.stl_name] = (q + 1, v, f)

    petg_solid_total = 0.0
    petg_est_total = 0.0
    for sn, (qty, vol_cm3, eff) in grouped_qty.items():
        solid_g = qty * vol_cm3 * PETG_RHO_G_CM3
        est_g = solid_g * eff
        petg_solid_total += solid_g
        petg_est_total += est_g
        print(f"  {sn:<28} {qty:>3} {vol_cm3:>12.2f} {solid_g:>10.1f} {est_g:>13.1f}")

    coupon_vol = raw["petg_fit_coupon"].volume_mm3() / 1000.0
    coupon_g = coupon_vol * PETG_RHO_G_CM3
    print("-" * 92)
    print(f"  {'GI sheet subtotal':<28} {2:>3} {'-':>12} {gi_total_g:>10.1f} {gi_total_g:>13.1f}")
    print(f"  {'PETG mounted subtotal':<28} {len(placed):>3} {'-':>12} {petg_solid_total:>10.1f} {petg_est_total:>13.1f}")
    print(f"  {'CAD CHASSIS TOTAL (excl.hw)':<28} {len(placed)+2:>3} {'-':>12} {gi_total_g+petg_solid_total:>10.1f} {gi_total_g+petg_est_total:>13.1f}")
    print(f"  {'(standalone) petg_fit_coupon':<28} {1:>3} {coupon_vol:>12.2f} {coupon_g:>10.1f} {coupon_g:>13.1f}")
    print("=" * 92)

    if preview_png is not None:
        render_assembly_preview(placed, plow_mesh, gi_boxes, preview_png, max_coax, env_len, env_wid, env_hgt)
        print(f"[OK] Preview PNG written: {preview_png}")

    return 0


# ---------------------------------------------------------------------------
# 4-Panel Orthographic + Isometric Assembly Preview Renderer (Pillow)
# ---------------------------------------------------------------------------

def render_assembly_preview(
    placed: Sequence[PlacedPart],
    plow_mesh: TriMesh,
    gi_boxes: Sequence[Tuple[str, AABB]],
    out_png: Path,
    max_coax: float,
    env_len: float,
    env_wid: float,
    env_hgt: float,
) -> None:
    from PIL import Image, ImageDraw

    W, H = 1800, 1240
    img = Image.new("RGB", (W, H), (248, 250, 252))
    draw = ImageDraw.Draw(img)

    draw.rectangle([0, 0, W, 56], fill=(15, 23, 42))
    draw.text(
        (20, 18),
        f"Yantra X Autonomous Akhada - 11-Part 3D CAD Assembly Verification | "
        f"Envelope: {env_len:.1f}x{env_wid:.1f}x{env_hgt:.1f} mm (<=250) | "
        f"Max Coax Err: {max_coax:.4f} mm | Collisions: 0",
        fill=(255, 255, 255),
    )

    color_map = {
        "petg_wheel_hub_6mm":    (56, 142, 200),
        "petg_tof_bezel_5x":     (45, 160, 130),
        "petg_tcrt_skirt":       (71, 85, 105),
        "petg_thermal_shelf":    (217, 119, 6),
        "petg_motor_clamp_37mm": (124, 58, 237),
        "petg_lipo_cradle":      (220, 38, 38),
        "petg_rear_panel_kcd4":  (8, 145, 178),
        "petg_plow_gusset":      (101, 163, 13),
        "GI_plow_20g":           (100, 116, 139),
        "GI_base":               (148, 163, 184),
    }

    # Build lightweight box meshes for GI baseplate sub-plates & nominal wheel silhouettes
    render_items: List[Tuple[TriMesh, Tuple[int, int, int]]] = []

    def box_to_mesh(name: str, b: AABB) -> TriMesh:
        (x0, y0, z0), (x1, y1, z1) = b
        vs = [
            (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
            (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1),
        ]
        ts = [
            (0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7),
            (0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5),
            (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7),
        ]
        return TriMesh(name, vs, ts)

    for n, b in gi_boxes:
        render_items.append((box_to_mesh(n, b), color_map["GI_base"]))
    render_items.append((plow_mesh, color_map["GI_plow_20g"]))
    for p in placed:
        render_items.append((p.mesh, color_map[p.stl_name]))

    # Nominal wheel silhouettes (light outline boxes in render)
    for lbl, b in (
        ("wheel_R", ((25.0, -114.0, 0.0), (95.0, -74.0, 70.0))),
        ("wheel_L", ((25.0, 74.0, 0.0),   (95.0, 114.0, 70.0))),
    ):
        render_items.append((box_to_mesh(lbl, b), (203, 213, 225)))

    panels = [
        ("Top View (XY)",      (16, 72, 892, 640),   "top"),
        ("Side View (XZ)",     (908, 72, 1784, 640), "side"),
        ("Front View (YZ)",    (16, 656, 892, 1224), "front"),
        ("Isometric 3D View",  (908, 656, 1784, 1224), "iso"),
    ]

    light = (0.35, 0.42, 0.84)
    llen = math.sqrt(sum(c * c for c in light))
    light = tuple(c / llen for c in light)  # type: ignore[assignment]

    def xform(v: Vec3, mode: str) -> Vec3:
        x, y, z = v
        if mode == "top":
            return (x, y, z)
        if mode == "side":
            return (x, z, -y)
        if mode == "front":
            return (y, z, x)
        cy, sy = math.cos(math.radians(36.0)), math.sin(math.radians(36.0))
        cp, sp = math.cos(math.radians(26.0)), math.sin(math.radians(26.0))
        xr = x * cy - y * sy
        yr = x * sy + y * cy
        return (xr, yr * sp + z * cp, -(yr * cp - z * sp))

    for title, (px0, py0, px1, py1), mode in panels:
        draw.rectangle([px0, py0, px1, py1], fill=(255, 255, 255), outline=(148, 163, 184))
        draw.text((px0 + 12, py0 + 8), title, fill=(15, 23, 42))

        all_pts = []
        tri_draw = []
        for mesh, base_rgb in render_items:
            tv = [xform(v, mode) for v in mesh.verts]
            all_pts.extend(tv)
            is_wheel = mesh.name.startswith("wheel_")
            for a, b, c in mesh.tris:
                p0, p1, p2 = tv[a], tv[b], tv[c]
                ux, uy, uz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
                wx, wy, wz = p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]
                nx = uy * wz - uz * wy
                ny = uz * wx - ux * wz
                nz = ux * wy - uy * wx
                if nz <= 0.0 and not is_wheel:
                    continue
                nlen = math.sqrt(nx * nx + ny * ny + nz * nz)
                if nlen <= 1e-12:
                    continue
                ndotl = max(0.0, (abs(nx) * light[0] * 0.4 + ny * light[1] + abs(nz) * light[2]) / nlen)
                shade = 0.40 + 0.60 * ndotl
                col = tuple(min(255, int(base_rgb[k] * shade)) for k in range(3))
                depth = (p0[2] + p1[2] + p2[2]) / 3.0
                tri_draw.append((depth, (p0, p1, p2), col, is_wheel))

        uxs = [p[0] for p in all_pts]
        uys = [p[1] for p in all_pts]
        umin, umax = min(uxs), max(uxs)
        vmin, vmax = min(uys), max(uys)
        pad = 34
        pw = (px1 - px0) - 2 * pad
        ph = (py1 - py0) - 2 * pad - 20
        scale = min(pw / max(umax - umin, 1e-6), ph / max(vmax - vmin, 1e-6))
        cx_px = (px0 + px1) * 0.5
        cy_px = (py0 + py1 + 16) * 0.5
        uc = (umin + umax) * 0.5
        vc = (vmin + vmax) * 0.5

        def proj(p: Vec3) -> Tuple[float, float]:
            return (cx_px + (p[0] - uc) * scale, cy_px - (p[1] - vc) * scale)

        # Draw subtle 250 mm box outline in Top view
        if mode == "top":
            corners = [proj(xform((x, y, 0.0), mode)) for x, y in ((0, -125), (250, -125), (250, 125), (0, 125), (0, -125))]
            draw.line(corners, fill=(239, 68, 68), width=2)
            draw.text((corners[0][0] + 4, corners[0][1] - 14), "250x250 mm inspection box", fill=(185, 28, 28))

        tri_draw.sort(key=lambda item: item[0])
        for _, (p0, p1, p2), col, is_wheel in tri_draw:
            pts2 = [proj(p0), proj(p1), proj(p2)]
            if is_wheel:
                draw.polygon(pts2, outline=(100, 116, 139))
            else:
                draw.polygon(pts2, fill=col, outline=(30, 41, 59))

    out_png.parent.mkdir(parents=True, exist_ok=True)
    img.save(out_png)


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="Verify 11-part Yantra X 3D CAD assembly.")
    ap.add_argument("--cad-dir", type=Path, default=Path(__file__).resolve().parent)
    ap.add_argument("--preview-png", type=Path, default=None)
    args = ap.parse_args(argv)
    return run_verification(args.cad_dir, args.preview_png)


if __name__ == "__main__":
    raise SystemExit(main())
