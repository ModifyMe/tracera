#!/usr/bin/env python3
"""Independent zero-dependency Gerber-to-Netlist continuity & short verifier.

Parses Gerber RS-274X / X2 copper layers (.GTL, .G1L..G6L, .GBL) and plated
Excellon NC drill files (.drl, including G85 slots and blind/buried spans),
builds an exact geometric copper connectivity graph (Union-Find with spatial
indexing and %LPD/%LPC pour-hole semantics), maps pads from Tracera's
board_ir_v1 JSON (or --trace JSONL `end.board`), and verifies:
  1. Zero Opens:  all pads of every net lie in a single connected copper component.
  2. Zero Shorts: no two pads of different nets (nor an unnetted pad and a
                  netted pad) share a connected copper component.

Uses ONLY Python 3 standard library (no pcbnew, no shapely, no external deps).
"""

from __future__ import annotations

import argparse
import io
import json
import math
import os
import re
import sys
import zipfile
from collections import defaultdict
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple

EPS_MM = 0.005  # 5 um fab/rounding tolerance (far below min copper clearance)
EDGE_STRICT_MARGIN = 1e-4  # 0.1 um strict interior margin for %LPC hole checks
GRID_CELL_MM = 2.0

Pt = Tuple[float, float]
BBox = Tuple[float, float, float, float]


# ---------------------------------------------------------------------------
# Disjoint-Set Union (Union-Find)
# ---------------------------------------------------------------------------


class UnionFind:
    def __init__(self, n: int = 0) -> None:
        self.parent = list(range(n))
        self.rank = [0] * n

    def add(self) -> int:
        idx = len(self.parent)
        self.parent.append(idx)
        self.rank.append(0)
        return idx

    def find(self, x: int) -> int:
        p = self.parent
        while p[x] != x:
            p[x] = p[p[x]]
            x = p[x]
        return x

    def union(self, a: int, b: int) -> None:
        ra, rb = self.find(a), self.find(b)
        if ra == rb:
            return
        if self.rank[ra] < self.rank[rb]:
            ra, rb = rb, ra
        self.parent[rb] = ra
        if self.rank[ra] == self.rank[rb]:
            self.rank[ra] += 1


# ---------------------------------------------------------------------------
# 2D Geometry Primitives (exact float64 mm)
# ---------------------------------------------------------------------------


def bbox_intersects(a: BBox, b: BBox, pad: float = 0.0) -> bool:
    return (
        a[0] <= b[2] + pad
        and a[2] + pad >= b[0]
        and a[1] <= b[3] + pad
        and a[3] + pad >= b[1]
    )


def poly_bbox(pts: Sequence[Pt]) -> BBox:
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    return (min(xs), min(ys), max(xs), max(ys))


def capsule_bbox(a: Pt, b: Pt, r: float) -> BBox:
    return (
        min(a[0], b[0]) - r,
        min(a[1], b[1]) - r,
        max(a[0], b[0]) + r,
        max(a[1], b[1]) + r,
    )


def dist_pt_seg_sq(p: Pt, a: Pt, b: Pt) -> Tuple[float, Pt]:
    vx = b[0] - a[0]
    vy = b[1] - a[1]
    wx = p[0] - a[0]
    wy = p[1] - a[1]
    c2 = vx * vx + vy * vy
    if c2 <= 1e-18:
        return wx * wx + wy * wy, a
    t = (wx * vx + wy * vy) / c2
    if t <= 0.0:
        return wx * wx + wy * wy, a
    if t >= 1.0:
        dx = p[0] - b[0]
        dy = p[1] - b[1]
        return dx * dx + dy * dy, b
    qx = a[0] + t * vx
    qy = a[1] + t * vy
    dx = p[0] - qx
    dy = p[1] - qy
    return dx * dx + dy * dy, (qx, qy)


def _orient(a: Pt, b: Pt, c: Pt) -> float:
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def seg_intersect_param(a: Pt, b: Pt, c: Pt, d: Pt) -> Optional[Tuple[float, float, Pt]]:
    """Return (t_ab, u_cd, pt) if segments AB and CD intersect (proper or touching)."""
    dx1 = b[0] - a[0]
    dy1 = b[1] - a[1]
    dx2 = d[0] - c[0]
    dy2 = d[1] - c[1]
    denom = dx1 * dy2 - dy1 * dx2
    if abs(denom) <= 1e-15:
        return None
    rx = c[0] - a[0]
    ry = c[1] - a[1]
    t = (rx * dy2 - ry * dx2) / denom
    u = (rx * dy1 - ry * dx1) / denom
    if -1e-9 <= t <= 1.0 + 1e-9 and -1e-9 <= u <= 1.0 + 1e-9:
        tc = min(1.0, max(0.0, t))
        uc = min(1.0, max(0.0, u))
        return tc, uc, (a[0] + tc * dx1, a[1] + tc * dy1)
    return None


def dist_seg_seg(a: Pt, b: Pt, c: Pt, d: Pt) -> Tuple[float, Pt]:
    """Return (distance, closest_point_on_cd) between segments AB and CD."""
    hit = seg_intersect_param(a, b, c, d)
    if hit is not None:
        return 0.0, hit[2]
    # Check collinear overlap quickly
    best_sq = float("inf")
    best_q = c
    d1, q1 = dist_pt_seg_sq(a, c, d)
    if d1 < best_sq:
        best_sq, best_q = d1, q1
    d2, q2 = dist_pt_seg_sq(b, c, d)
    if d2 < best_sq:
        best_sq, best_q = d2, q2
    d3, _ = dist_pt_seg_sq(c, a, b)
    if d3 < best_sq:
        best_sq, best_q = d3, c
    d4, _ = dist_pt_seg_sq(d, a, b)
    if d4 < best_sq:
        best_sq, best_q = d4, d
    return math.sqrt(best_sq), best_q


def point_in_poly_ray(p: Pt, poly: Sequence[Pt]) -> bool:
    """Standard even-odd ray casting point-in-polygon."""
    x, y = p
    inside = False
    n = len(poly)
    if n < 3:
        return False
    x1, y1 = poly[-1]
    for x2, y2 in poly:
        if (y1 > y) != (y2 > y):
            x_int = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < x_int:
                inside = not inside
        x1, y1 = x2, y2
    return inside


def dist_point_to_poly_edges(p: Pt, poly: Sequence[Pt]) -> float:
    best_sq = float("inf")
    n = len(poly)
    for i in range(n):
        d2, _ = dist_pt_seg_sq(p, poly[i], poly[(i + 1) % n])
        if d2 < best_sq:
            best_sq = d2
    return math.sqrt(best_sq)


def point_in_poly_or_within(p: Pt, poly: Sequence[Pt], bbox: BBox, eps: float) -> bool:
    if p[0] < bbox[0] - eps or p[0] > bbox[2] + eps or p[1] < bbox[1] - eps or p[1] > bbox[3] + eps:
        return False
    if point_in_poly_ray(p, poly):
        return True
    return dist_point_to_poly_edges(p, poly) <= eps


def point_strictly_inside_poly(p: Pt, poly: Sequence[Pt], bbox: BBox, margin: float) -> bool:
    if p[0] <= bbox[0] + margin or p[0] >= bbox[2] - margin or p[1] <= bbox[1] + margin or p[1] >= bbox[3] - margin:
        return False
    if not point_in_poly_ray(p, poly):
        return False
    return dist_point_to_poly_edges(p, poly) > margin


# ---------------------------------------------------------------------------
# Copper Shape Representations & Spatial Indexes
# ---------------------------------------------------------------------------


class Prim:
    """A single positive copper primitive belonging to a Union-Find node."""

    __slots__ = ("kind", "node", "a", "b", "r", "pts", "bbox")

    def __init__(
        self,
        kind: str,
        node: int,
        bbox: BBox,
        a: Pt = (0.0, 0.0),
        b: Pt = (0.0, 0.0),
        r: float = 0.0,
        pts: Optional[List[Pt]] = None,
    ) -> None:
        self.kind = kind  # "capsule" or "poly"
        self.node = node
        self.a = a
        self.b = b
        self.r = r
        self.pts = pts or []
        self.bbox = bbox


def prims_touch(p1: Prim, p2: Prim, eps: float) -> bool:
    if not bbox_intersects(p1.bbox, p2.bbox, eps):
        return False
    if p1.kind == "capsule" and p2.kind == "capsule":
        d, _ = dist_seg_seg(p1.a, p1.b, p2.a, p2.b)
        return d <= p1.r + p2.r + eps
    if p1.kind == "capsule" and p2.kind == "poly":
        return _capsule_touches_poly(p1.a, p1.b, p1.r, p2.pts, p2.bbox, eps)
    if p1.kind == "poly" and p2.kind == "capsule":
        return _capsule_touches_poly(p2.a, p2.b, p2.r, p1.pts, p1.bbox, eps)
    # poly vs poly
    return _poly_touches_poly(p1.pts, p1.bbox, p2.pts, p2.bbox, eps)


def _capsule_touches_poly(a: Pt, b: Pt, r: float, poly: Sequence[Pt], pbbox: BBox, eps: float) -> bool:
    if point_in_poly_ray(a, poly) or point_in_poly_ray(b, poly):
        return True
    thresh = r + eps
    n = len(poly)
    for i in range(n):
        e0 = poly[i]
        e1 = poly[(i + 1) % n]
        eb = (min(e0[0], e1[0]), min(e0[1], e1[1]), max(e0[0], e1[0]), max(e0[1], e1[1]))
        if not bbox_intersects(capsule_bbox(a, b, r), eb, eps):
            continue
        d, _ = dist_seg_seg(a, b, e0, e1)
        if d <= thresh:
            return True
    return False


def _poly_touches_poly(p1: Sequence[Pt], bb1: BBox, p2: Sequence[Pt], bb2: BBox, eps: float) -> bool:
    for v in p1:
        if point_in_poly_or_within(v, p2, bb2, eps):
            return True
    for v in p2:
        if point_in_poly_or_within(v, p1, bb1, eps):
            return True
    n1, n2 = len(p1), len(p2)
    for i in range(n1):
        a, b = p1[i], p1[(i + 1) % n1]
        ab = (min(a[0], b[0]), min(a[1], b[1]), max(a[0], b[0]), max(a[1], b[1]))
        if not bbox_intersects(ab, bb2, eps):
            continue
        for j in range(n2):
            c, d = p2[j], p2[(j + 1) % n2]
            cd = (min(c[0], d[0]), min(c[1], d[1]), max(c[0], d[0]), max(c[1], d[1]))
            if not bbox_intersects(ab, cd, eps):
                continue
            dist, _ = dist_seg_seg(a, b, c, d)
            if dist <= eps:
                return True
    return False


class PourRegion:
    """A dark (%LPD) copper polygon with any subsequently carved (%LPC) holes."""

    def __init__(self, node: int, outer: List[Pt]) -> None:
        self.node = node
        self.outer = outer
        self.outer_bbox = poly_bbox(outer)
        self.holes: List[Tuple[List[Pt], BBox]] = []
        # Built lazily before queries
        self._indexed = False
        # Edge list: (is_outer, hole_idx, e0, e1, edge_bbox)
        self._edges: List[Tuple[bool, int, Pt, Pt, BBox]] = []
        self._edge_grid: Dict[Tuple[int, int], List[int]] = defaultdict(list)
        self._hole_grid: Dict[Tuple[int, int], List[int]] = defaultdict(list)

    def add_hole(self, hole: List[Pt]) -> None:
        hb = poly_bbox(hole)
        if bbox_intersects(self.outer_bbox, hb, EPS_MM):
            self.holes.append((hole, hb))
            self._indexed = False

    def ensure_index(self) -> None:
        if self._indexed:
            return
        self._edges.clear()
        self._edge_grid.clear()
        self._hole_grid.clear()
        inv = 1.0 / GRID_CELL_MM

        def add_edges(poly: Sequence[Pt], is_outer: bool, hole_idx: int) -> None:
            n = len(poly)
            for i in range(n):
                e0 = poly[i]
                e1 = poly[(i + 1) % n]
                eb = (min(e0[0], e1[0]), min(e0[1], e1[1]), max(e0[0], e1[0]), max(e0[1], e1[1]))
                eid = len(self._edges)
                self._edges.append((is_outer, hole_idx, e0, e1, eb))
                cx0 = math.floor(eb[0] * inv)
                cx1 = math.floor(eb[2] * inv)
                cy0 = math.floor(eb[1] * inv)
                cy1 = math.floor(eb[3] * inv)
                for cx in range(cx0, cx1 + 1):
                    for cy in range(cy0, cy1 + 1):
                        self._edge_grid[(cx, cy)].append(eid)

        add_edges(self.outer, True, -1)
        for hi, (hpoly, hb) in enumerate(self.holes):
            add_edges(hpoly, False, hi)
            cx0 = math.floor(hb[0] * inv)
            cx1 = math.floor(hb[2] * inv)
            cy0 = math.floor(hb[1] * inv)
            cy1 = math.floor(hb[3] * inv)
            for cx in range(cx0, cx1 + 1):
                for cy in range(cy0, cy1 + 1):
                    self._hole_grid[(cx, cy)].append(hi)
        self._indexed = True

    def _candidate_holes_for_point(self, p: Pt) -> List[int]:
        inv = 1.0 / GRID_CELL_MM
        return self._hole_grid.get((math.floor(p[0] * inv), math.floor(p[1] * inv)), [])

    def _candidate_edges_for_bbox(self, bb: BBox, pad: float) -> Set[int]:
        inv = 1.0 / GRID_CELL_MM
        cx0 = math.floor((bb[0] - pad) * inv)
        cx1 = math.floor((bb[2] + pad) * inv)
        cy0 = math.floor((bb[1] - pad) * inv)
        cy1 = math.floor((bb[3] + pad) * inv)
        out: Set[int] = set()
        for cx in range(cx0, cx1 + 1):
            for cy in range(cy0, cy1 + 1):
                cell = self._edge_grid.get((cx, cy))
                if cell:
                    out.update(cell)
        return out

    def point_in_eff(self, p: Pt, eps: float = 0.0) -> bool:
        """True if point p lies inside outer (within eps) and NOT strictly inside any %LPC hole."""
        self.ensure_index()
        if not point_in_poly_or_within(p, self.outer, self.outer_bbox, eps):
            return False
        for hi in self._candidate_holes_for_point(p):
            hpoly, hb = self.holes[hi]
            if point_strictly_inside_poly(p, hpoly, hb, max(eps, EDGE_STRICT_MARGIN)):
                return False
        return True

    def _edge_point_on_eff(self, q: Pt, is_outer: bool, hole_idx: int) -> bool:
        if not is_outer:
            if not point_in_poly_or_within(q, self.outer, self.outer_bbox, EDGE_STRICT_MARGIN):
                return False
        for hi in self._candidate_holes_for_point(q):
            if hi == hole_idx:
                continue
            hpoly, hb = self.holes[hi]
            if point_strictly_inside_poly(q, hpoly, hb, EDGE_STRICT_MARGIN):
                return False
        return True

    def touches_capsule(self, a: Pt, b: Pt, r: float, eps: float) -> bool:
        self.ensure_index()
        cbb = capsule_bbox(a, b, r)
        if not bbox_intersects(self.outer_bbox, cbb, eps):
            return False
        if self.point_in_eff(a, eps) or self.point_in_eff(b, eps):
            return True
        thresh = r + eps
        cand = self._candidate_edges_for_bbox(cbb, eps)
        ts: List[float] = []
        for eid in cand:
            is_outer, hi, e0, e1, eb = self._edges[eid]
            if not bbox_intersects(cbb, eb, eps):
                continue
            d, q = dist_seg_seg(a, b, e0, e1)
            if d <= thresh and self._edge_point_on_eff(q, is_outer, hi):
                return True
            hit = seg_intersect_param(a, b, e0, e1)
            if hit is not None:
                ts.append(hit[0])
        if ts:
            ts.extend((0.0, 1.0))
            ts.sort()
            dx = b[0] - a[0]
            dy = b[1] - a[1]
            for i in range(len(ts) - 1):
                if ts[i + 1] - ts[i] <= 1e-9:
                    continue
                tm = 0.5 * (ts[i] + ts[i + 1])
                pm = (a[0] + tm * dx, a[1] + tm * dy)
                if self.point_in_eff(pm, eps):
                    return True
        return False

    def touches_poly(self, pts: Sequence[Pt], pbb: BBox, eps: float) -> bool:
        self.ensure_index()
        if not bbox_intersects(self.outer_bbox, pbb, eps):
            return False
        for v in pts:
            if self.point_in_eff(v, eps):
                return True
        n = len(pts)
        for i in range(n):
            if self.touches_capsule(pts[i], pts[(i + 1) % n], 0.0, eps):
                return True
        # Check if any pour vertex falls inside pts (tiny pour inside large pad)
        cand = self._candidate_edges_for_bbox(pbb, eps)
        for eid in cand:
            is_outer, hi, e0, _, _ = self._edges[eid]
            if point_in_poly_or_within(e0, pts, pbb, eps) and self._edge_point_on_eff(e0, is_outer, hi):
                return True
        return False

    def touches_prim(self, prim: Prim, eps: float) -> bool:
        if prim.kind == "capsule":
            return self.touches_capsule(prim.a, prim.b, prim.r, eps)
        return self.touches_poly(prim.pts, prim.bbox, eps)

    def touches_pour(self, other: "PourRegion", eps: float) -> bool:
        self.ensure_index()
        other.ensure_index()
        if not bbox_intersects(self.outer_bbox, other.outer_bbox, eps):
            return False
        # Test edges of other.outer (points not strictly inside other.holes) against self
        for p_src, p_dst in ((other, self), (self, other)):
            pts = p_src.outer
            n = len(pts)
            for i in range(n):
                a, b = pts[i], pts[(i + 1) % n]
                eb = (min(a[0], b[0]), min(a[1], b[1]), max(a[0], b[0]), max(a[1], b[1]))
                if not bbox_intersects(eb, p_dst.outer_bbox, eps):
                    continue
                if p_src.point_in_eff(a, 0.0) and p_dst.point_in_eff(a, eps):
                    return True
                # Edge proximity check against p_dst edges
                cand = p_dst._candidate_edges_for_bbox(eb, eps)
                for eid in cand:
                    is_outer, hi, e0, e1, deb = p_dst._edges[eid]
                    if not bbox_intersects(eb, deb, eps):
                        continue
                    d, q = dist_seg_seg(a, b, e0, e1)
                    if d <= eps and p_dst._edge_point_on_eff(q, is_outer, hi) and p_src.point_in_eff(q, eps):
                        return True
        return False


# ---------------------------------------------------------------------------
# Gerber RS-274X / X2 Parser
# ---------------------------------------------------------------------------


def _rot_pt(x: float, y: float, deg: float) -> Pt:
    if abs(deg) <= 1e-12:
        return (x, y)
    rad = math.radians(deg)
    c = math.cos(rad)
    s = math.sin(rad)
    return (x * c - y * s, x * s + y * c)


def _rect_poly(cx: float, cy: float, w: float, h: float, deg: float = 0.0) -> List[Pt]:
    hx = 0.5 * w
    hy = 0.5 * h
    corners = [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
    if abs(deg) <= 1e-12:
        return [(cx + x, cy + y) for x, y in corners]
    # Gerber Prim 21 rotates around origin (0,0) AFTER placing center at (cx, cy)!
    rad = math.radians(deg)
    c = math.cos(rad)
    s = math.sin(rad)
    out = []
    for x, y in corners:
        px, py = cx + x, cy + y
        out.append((px * c - py * s, px * s + py * c))
    return out


def _eval_macro_expr(expr: str, params: Sequence[float]) -> float:
    s = expr.strip()
    # Substitute $1, $2, ...
    def repl(m: re.Match[str]) -> str:
        idx = int(m.group(1)) - 1
        return repr(params[idx] if 0 <= idx < len(params) else 0.0)

    s = re.sub(r"\$(\d+)", repl, s)
    s = s.replace("x", "*").replace("X", "*")
    if re.fullmatch(r"[0-9eE.+\-*/() ]+", s):
        return float(eval(s, {"__builtins__": {}}, {}))  # noqa: S307
    return float(s)


def _instantiate_macro(stmts: List[str], params: Sequence[float], unit_scale: float) -> List[Tuple[str, Any]]:
    shapes: List[Tuple[str, Any]] = []
    local_params = list(params)
    for raw in stmts:
        st = raw.strip()
        if not st or st.startswith("0 ") or st == "0":
            continue
        # Variable assignment $n=expr
        m_var = re.match(r"^\$(\d+)\s*=\s*(.+)$", st)
        if m_var:
            idx = int(m_var.group(1)) - 1
            val = _eval_macro_expr(m_var.group(2), local_params)
            while len(local_params) <= idx:
                local_params.append(0.0)
            local_params[idx] = val
            continue
        parts = [p.strip() for p in st.split(",") if p.strip() != ""]
        if not parts:
            continue
        code = int(float(parts[0]))
        vals = [_eval_macro_expr(p, local_params) for p in parts[1:]]
        if code == 1:
            # Circle: exp, dia, cx, cy [, rot]
            exp = vals[0]
            if exp < 0.5:
                continue
            dia = vals[1] * unit_scale
            cx = vals[2] * unit_scale
            cy = vals[3] * unit_scale
            rot = vals[4] if len(vals) >= 5 else 0.0
            rx, ry = _rot_pt(cx, cy, rot)
            shapes.append(("capsule", (rx, ry), (rx, ry), 0.5 * dia))
        elif code == 20 or code == 2:
            # Vector line: exp, width, x0, y0, x1, y1, rot
            exp = vals[0]
            if exp < 0.5:
                continue
            w = vals[1] * unit_scale
            p0 = _rot_pt(vals[2] * unit_scale, vals[3] * unit_scale, vals[6] if len(vals) >= 7 else 0.0)
            p1 = _rot_pt(vals[4] * unit_scale, vals[5] * unit_scale, vals[6] if len(vals) >= 7 else 0.0)
            shapes.append(("capsule", p0, p1, 0.5 * w))
        elif code == 21:
            # Center line rect: exp, w, h, cx, cy, rot
            exp = vals[0]
            if exp < 0.5:
                continue
            w = vals[1] * unit_scale
            h = vals[2] * unit_scale
            cx = vals[3] * unit_scale
            cy = vals[4] * unit_scale
            rot = vals[5] if len(vals) >= 6 else 0.0
            shapes.append(("poly", _rect_poly(cx, cy, w, h, rot)))
        elif code == 4:
            # Outline polygon: exp, n_verts, x0, y0, ..., xn, yn, rot
            exp = vals[0]
            if exp < 0.5:
                continue
            n_v = int(round(vals[1]))
            rot = vals[2 + 2 * (n_v + 1)] if len(vals) > 2 + 2 * (n_v + 1) else 0.0
            pts: List[Pt] = []
            for i in range(n_v + 1):
                x = vals[2 + 2 * i] * unit_scale
                y = vals[2 + 2 * i + 1] * unit_scale
                pts.append(_rot_pt(x, y, rot))
            if len(pts) >= 2 and pts[0] == pts[-1]:
                pts.pop()
            if len(pts) >= 3:
                shapes.append(("poly", pts))
    return shapes


def parse_gerber_layer_index(text: str, filename: str, total_layers: int) -> Optional[int]:
    m = re.search(r"%TF\.FileFunction,Copper,L(\d+),(?:Top|Inr|Bot)\*%", text)
    if m:
        return int(m.group(1))
    upper = filename.upper()
    if upper.endswith(".GTL"):
        return 1
    if upper.endswith(".GBL"):
        return total_layers
    m2 = re.search(r"\.G(\d+)L$", upper)
    if m2:
        return int(m2.group(1)) + 1
    return None


def parse_gerber_copper(
    text: str, uf: UnionFind
) -> Tuple[List[Prim], List[PourRegion]]:
    """Parse a Gerber RS-274X/X2 copper file into positive primitives and PourRegions."""
    x_dec = 6
    y_dec = 6
    unit_scale = 1.0  # mm
    macros: Dict[str, List[str]] = {}
    # aperture id -> list of ("capsule", a, b, r) | ("poly", pts)
    apertures: Dict[int, List[Tuple[str, Any]]] = {}

    prims: List[Prim] = []
    pours: List[PourRegion] = []

    polarity = "D"  # "D" dark, "C" clear
    in_region = False
    region_poly: List[Pt] = []
    cur_d: Optional[int] = None
    cur_x = 0.0
    cur_y = 0.0
    modal_d_op = 1

    def emit_region(poly: List[Pt]) -> None:
        pts = list(poly)
        while len(pts) >= 2 and abs(pts[0][0] - pts[-1][0]) < 1e-9 and abs(pts[0][1] - pts[-1][1]) < 1e-9:
            pts.pop()
        if len(pts) < 3:
            return
        if polarity == "D":
            node = uf.add()
            pours.append(PourRegion(node, pts))
        else:
            # %LPC clear region carves a hole out of all preceding overlapping %LPD pours
            for pr in pours:
                pr.add_hole(pts)

    # Tokenize into extended parameter blocks (%...%) and normal command streams
    pos = 0
    n_text = len(text)
    while pos < n_text:
        ch = text[pos]
        if ch in " \t\r\n":
            pos += 1
            continue
        if ch == "%":
            end = text.find("%", pos + 1)
            if end < 0:
                break
            block = text[pos + 1 : end]
            pos = end + 1
            # Handle %AM macro block (contains multiple *-separated statements)
            if block.startswith("AM"):
                stmts = [s.strip() for s in block[2:].split("*") if s.strip()]
                if stmts:
                    macros[stmts[0]] = stmts[1:]
                continue
            # Other extended commands inside %...%
            for stmt in block.split("*"):
                s = stmt.strip()
                if not s:
                    continue
                if s.startswith("FS"):
                    m_fs = re.search(r"X(\d)(\d)Y(\d)(\d)", s)
                    if m_fs:
                        x_dec = int(m_fs.group(2))
                        y_dec = int(m_fs.group(4))
                elif s == "MOMM":
                    unit_scale = 1.0
                elif s == "MOIN":
                    unit_scale = 25.4
                elif s == "LPD":
                    polarity = "D"
                elif s == "LPC":
                    polarity = "C"
                elif s.startswith("ADD"):
                    m_ad = re.match(r"^ADD(\d+)([A-Za-z_.$][A-Za-z0-9_.$]*)(?:,(.+))?$", s)
                    if not m_ad:
                        continue
                    dcode = int(m_ad.group(1))
                    atype = m_ad.group(2)
                    pstr = m_ad.group(3) or ""
                    pvals = [float(v) for v in pstr.split("X") if v] if pstr else []
                    if atype == "C" and len(pvals) >= 1:
                        r = 0.5 * pvals[0] * unit_scale
                        apertures[dcode] = [("capsule", (0.0, 0.0), (0.0, 0.0), r)]
                    elif atype == "R" and len(pvals) >= 2:
                        w = pvals[0] * unit_scale
                        h = pvals[1] * unit_scale
                        apertures[dcode] = [("poly", _rect_poly(0.0, 0.0, w, h, 0.0))]
                    elif atype == "O" and len(pvals) >= 2:
                        w = pvals[0] * unit_scale
                        h = pvals[1] * unit_scale
                        if w >= h:
                            hl = 0.5 * (w - h)
                            apertures[dcode] = [("capsule", (-hl, 0.0), (hl, 0.0), 0.5 * h)]
                        else:
                            hl = 0.5 * (h - w)
                            apertures[dcode] = [("capsule", (0.0, -hl), (0.0, hl), 0.5 * w)]
                    elif atype == "P" and len(pvals) >= 2:
                        r = 0.5 * pvals[0] * unit_scale
                        nv = max(3, int(round(pvals[1])))
                        rot = pvals[2] if len(pvals) >= 3 else 0.0
                        pts = [
                            (
                                r * math.cos(math.radians(rot + 360.0 * k / nv)),
                                r * math.sin(math.radians(rot + 360.0 * k / nv)),
                            )
                            for k in range(nv)
                        ]
                        apertures[dcode] = [("poly", pts)]
                    elif atype in macros:
                        apertures[dcode] = _instantiate_macro(macros[atype], pvals, unit_scale)
            continue

        # Normal command up to '*'
        end = text.find("*", pos)
        if end < 0:
            break
        cmd = text[pos:end].strip()
        pos = end + 1
        if not cmd or cmd.startswith("G04") or cmd in ("M02", "M00", "G01", "G74", "G75"):
            continue
        if cmd == "G70":
            unit_scale = 25.4
            continue
        if cmd == "G71":
            unit_scale = 1.0
            continue
        if cmd == "G36":
            in_region = True
            region_poly = []
            continue
        if cmd == "G37":
            if in_region and len(region_poly) >= 3:
                emit_region(region_poly)
            in_region = False
            region_poly = []
            continue

        # Optional G54 prefix for aperture selection
        if cmd.startswith("G54"):
            cmd = cmd[3:]
        m_dsel = re.fullmatch(r"D(\d+)", cmd)
        if m_dsel:
            dnum = int(m_dsel.group(1))
            if dnum >= 10:
                cur_d = dnum
                continue

        # Coordinate / draw / flash command
        m_xy = re.match(r"^(?:G0[123])?(?:X([+-]?\d+))?(?:Y([+-]?\d+))?(?:D0?([123]))?$", cmd)
        if not m_xy:
            continue
        nx = int(m_xy.group(1)) / (10 ** x_dec) * unit_scale if m_xy.group(1) is not None else cur_x
        ny = int(m_xy.group(2)) / (10 ** y_dec) * unit_scale if m_xy.group(2) is not None else cur_y
        if m_xy.group(3) is not None:
            op = int(m_xy.group(3))
            modal_d_op = op
        else:
            op = modal_d_op

        if in_region:
            if op == 2:
                if len(region_poly) >= 3:
                    emit_region(region_poly)
                region_poly = [(nx, ny)]
            elif op == 1:
                if not region_poly:
                    region_poly = [(cur_x, cur_y)]
                if abs(nx - region_poly[-1][0]) > 1e-9 or abs(ny - region_poly[-1][1]) > 1e-9:
                    region_poly.append((nx, ny))
        else:
            if op == 1 and polarity == "D":
                r = 0.0
                if cur_d is not None and cur_d in apertures:
                    ashapes = apertures[cur_d]
                    if ashapes and ashapes[0][0] == "capsule":
                        r = ashapes[0][3]
                    elif ashapes and ashapes[0][0] == "poly":
                        bb = poly_bbox(ashapes[0][1])
                        r = 0.5 * max(bb[2] - bb[0], bb[3] - bb[1])
                node = uf.add()
                a_pt = (cur_x, cur_y)
                b_pt = (nx, ny)
                prims.append(Prim("capsule", node, capsule_bbox(a_pt, b_pt, r), a=a_pt, b=b_pt, r=r))
            elif op == 3 and polarity == "D":
                if cur_d is not None and cur_d in apertures:
                    node = uf.add()
                    for shp in apertures[cur_d]:
                        if shp[0] == "capsule":
                            a_pt = (nx + shp[1][0], ny + shp[1][1])
                            b_pt = (nx + shp[2][0], ny + shp[2][1])
                            r = shp[3]
                            prims.append(Prim("capsule", node, capsule_bbox(a_pt, b_pt, r), a=a_pt, b=b_pt, r=r))
                        elif shp[0] == "poly":
                            pts = [(nx + px, ny + py) for px, py in shp[1]]
                            prims.append(Prim("poly", node, poly_bbox(pts), pts=pts))

        cur_x, cur_y = nx, ny

    return prims, pours


# ---------------------------------------------------------------------------
# Excellon 2 Plated Drill Parser
# ---------------------------------------------------------------------------


def parse_excellon_plated(
    text: str, filename: str, total_layers: int
) -> List[Tuple[Pt, Pt, float, int, int]]:
    """Return list of plated drill capsules: (p0, p1, radius_mm, span_lo, span_hi)."""
    upper = filename.upper()
    if upper.endswith("-NPTH.DRL") or "NONPLATED" in text.upper() or ",NPTH" in text.upper():
        return []

    span_lo, span_hi = 1, total_layers
    m_tf = re.search(r"TF\.FileFunction,(Plated|NonPlated),(\d+),(\d+),(PTH|NPTH|Blind|Buried)", text)
    if m_tf:
        if m_tf.group(1) == "NonPlated" or m_tf.group(4) == "NPTH":
            return []
        span_lo = int(m_tf.group(2))
        span_hi = int(m_tf.group(3))
    else:
        m_sp = re.search(r"-L(\d+)_L(\d+)\.drl$", filename, flags=re.I)
        if m_sp:
            span_lo = int(m_sp.group(1))
            span_hi = int(m_sp.group(2))

    unit_scale = 1.0
    tools: Dict[int, float] = {}
    cur_tool: Optional[int] = None
    hits: List[Tuple[Pt, Pt, float, int, int]] = []
    in_header = True

    def parse_coord(s: str) -> float:
        if "." in s:
            return float(s) * unit_scale
        return int(s) * 0.001 * unit_scale

    for raw_ln in text.splitlines():
        ln = raw_ln.strip()
        if not ln or ln.startswith(";"):
            continue
        if ln == "METRIC" or ln.startswith("METRIC,"):
            unit_scale = 1.0
            continue
        if ln == "INCH" or ln.startswith("INCH,"):
            unit_scale = 25.4
            continue
        if ln == "%":
            in_header = False
            continue
        if ln in ("M48", "M30", "G90", "G05", "T00", "T0") or ln.startswith("FMAT"):
            continue

        m_tdef = re.match(r"^T(\d+)C([0-9.]+)", ln)
        if m_tdef:
            tools[int(m_tdef.group(1))] = float(m_tdef.group(2)) * unit_scale
            continue

        m_tsel = re.fullmatch(r"T(\d+)", ln)
        if m_tsel:
            tnum = int(m_tsel.group(1))
            cur_tool = None if tnum == 0 else tnum
            in_header = False
            continue

        if in_header or cur_tool is None or cur_tool not in tools:
            continue

        r = 0.5 * tools[cur_tool]
        m_slot = re.match(
            r"^X([+-]?[0-9.]+)Y([+-]?[0-9.]+)G85X([+-]?[0-9.]+)Y([+-]?[0-9.]+)$",
            ln,
        )
        if m_slot:
            p0 = (parse_coord(m_slot.group(1)), parse_coord(m_slot.group(2)))
            p1 = (parse_coord(m_slot.group(3)), parse_coord(m_slot.group(4)))
            hits.append((p0, p1, r, span_lo, span_hi))
            continue

        m_hit = re.match(r"^X([+-]?[0-9.]+)Y([+-]?[0-9.]+)$", ln)
        if m_hit:
            p = (parse_coord(m_hit.group(1)), parse_coord(m_hit.group(2)))
            hits.append((p, p, r, span_lo, span_hi))

    return hits


# ---------------------------------------------------------------------------
# Board IR Loader (supports both board_ir_v1 JSON and --trace JSONL)
# ---------------------------------------------------------------------------


def load_board_ir(path: str) -> Dict[str, Any]:
    with open(path, "r", encoding="utf-8") as f:
        raw = f.read().strip()
    if not raw:
        raise ValueError(f"empty board IR / trace file: {path}")
    # Try single JSON object first
    if "\n" not in raw:
        obj = json.loads(raw)
        if isinstance(obj, dict) and "components" in obj:
            return obj
        if isinstance(obj, dict) and obj.get("t") == "end" and isinstance(obj.get("board"), dict):
            return obj["board"]
    # Otherwise treat as JSONL (--trace) and take the last `end` event's `board`
    last_board: Optional[Dict[str, Any]] = None
    for ln in raw.splitlines():
        s = ln.strip()
        if not s:
            continue
        ev = json.loads(s)
        if isinstance(ev, dict):
            if ev.get("t") == "end" and isinstance(ev.get("board"), dict):
                last_board = ev["board"]
            elif "ir_version" in ev and "components" in ev:
                last_board = ev
    if last_board is None:
        raise ValueError(f"no board_ir_v1 object or trace 'end.board' found in {path}")
    return last_board


# ---------------------------------------------------------------------------
# Connectivity Graph Builder & Netlist Verifier
# ---------------------------------------------------------------------------


class LayerGeometry:
    def __init__(self, prims: List[Prim], pours: List[PourRegion]) -> None:
        self.prims = prims
        self.pours = pours
        self.grid: Dict[Tuple[int, int], List[int]] = defaultdict(list)
        inv = 1.0 / GRID_CELL_MM
        for idx, p in enumerate(prims):
            cx0 = math.floor(p.bbox[0] * inv)
            cx1 = math.floor(p.bbox[2] * inv)
            cy0 = math.floor(p.bbox[1] * inv)
            cy1 = math.floor(p.bbox[3] * inv)
            for cx in range(cx0, cx1 + 1):
                for cy in range(cy0, cy1 + 1):
                    self.grid[(cx, cy)].append(idx)

    def query_prim_indices(self, bb: BBox, pad: float) -> Set[int]:
        inv = 1.0 / GRID_CELL_MM
        cx0 = math.floor((bb[0] - pad) * inv)
        cx1 = math.floor((bb[2] + pad) * inv)
        cy0 = math.floor((bb[1] - pad) * inv)
        cy1 = math.floor((bb[3] + pad) * inv)
        out: Set[int] = set()
        for cx in range(cx0, cx1 + 1):
            for cy in range(cy0, cy1 + 1):
                cell = self.grid.get((cx, cy))
                if cell:
                    out.update(cell)
        return out

    def connect_internal(self, uf: UnionFind, eps: float) -> None:
        # 1. Primitive-to-primitive connectivity via spatial grid
        for idx, p1 in enumerate(self.prims):
            cand = self.query_prim_indices(p1.bbox, eps)
            for j in cand:
                if j <= idx:
                    continue
                p2 = self.prims[j]
                if uf.find(p1.node) == uf.find(p2.node):
                    continue
                if prims_touch(p1, p2, eps):
                    uf.union(p1.node, p2.node)

        # 2. Primitive-to-pour connectivity
        for pour in self.pours:
            pour.ensure_index()
            for idx in self.query_prim_indices(pour.outer_bbox, eps):
                p = self.prims[idx]
                if uf.find(p.node) == uf.find(pour.node):
                    continue
                if pour.touches_prim(p, eps):
                    uf.union(p.node, pour.node)

        # 3. Pour-to-pour connectivity (e.g. teardrop to pour, or accidental pour bridge)
        n_pours = len(self.pours)
        for i in range(n_pours):
            pi = self.pours[i]
            for j in range(i + 1, n_pours):
                pj = self.pours[j]
                if uf.find(pi.node) == uf.find(pj.node):
                    continue
                if pi.touches_pour(pj, eps):
                    uf.union(pi.node, pj.node)

    def nodes_touching_capsule(self, a: Pt, b: Pt, r: float, eps: float) -> Set[int]:
        probe = Prim("capsule", -1, capsule_bbox(a, b, r), a=a, b=b, r=r)
        hits: Set[int] = set()
        for idx in self.query_prim_indices(probe.bbox, eps):
            p = self.prims[idx]
            if prims_touch(probe, p, eps):
                hits.add(p.node)
        for pour in self.pours:
            if pour.touches_capsule(a, b, r, eps):
                hits.add(pour.node)
        return hits


def verify_gerber_zip_against_ir(
    zf: zipfile.ZipFile,
    board: Dict[str, Any],
    eps: float = EPS_MM,
) -> Tuple[bool, List[str], Dict[str, int]]:
    errors: List[str] = []
    names = zf.namelist()

    # Determine copper layer count from Gerber archive
    inner_nums = [k for k in range(1, 7) if any(n.upper().endswith(f".G{k}L") for n in names)]
    n_layers = len(inner_nums) + 2

    uf = UnionFind()
    layers: Dict[int, LayerGeometry] = {}
    total_prims = 0
    total_pours = 0

    for fname in names:
        upper = fname.upper()
        if not (upper.endswith(".GTL") or upper.endswith(".GBL") or re.search(r"\.G[1-6]L$", upper)):
            continue
        txt = zf.read(fname).decode("utf-8")
        lidx = parse_gerber_layer_index(txt, fname, n_layers)
        if lidx is None:
            errors.append(f"could not determine copper layer index for {fname}")
            continue
        prims, pours = parse_gerber_copper(txt, uf)
        lg = LayerGeometry(prims, pours)
        lg.connect_internal(uf, eps)
        layers[lidx] = lg
        total_prims += len(prims)
        total_pours += len(pours)

    if 1 not in layers or n_layers not in layers:
        errors.append(f"missing outer copper layers in Gerber ZIP (parsed layers={sorted(layers.keys())})")
        return False, errors, {}

    # Parse plated Excellon drill files and union layers across each drill's physical span
    drill_count = 0
    for fname in names:
        if not fname.lower().endswith(".drl"):
            continue
        txt = zf.read(fname).decode("utf-8")
        for p0, p1, r, span_lo, span_hi in parse_excellon_plated(txt, fname, n_layers):
            drill_count += 1
            dnode = uf.add()
            for lidx in range(span_lo, span_hi + 1):
                lg = layers.get(lidx)
                if lg is None:
                    continue
                for hit_node in lg.nodes_touching_capsule(p0, p1, r, eps):
                    uf.union(dnode, hit_node)

    # Map every copper pad in board_ir_v1 to its connected copper component root
    net_pads: Dict[str, List[Tuple[str, int]]] = defaultdict(list)
    unnetted_pads: List[Tuple[str, int]] = []
    # Also track any declared internal_groups so internally-shorted pads are recognized
    internal_group_map: Dict[Tuple[str, str], Set[Tuple[str, str]]] = {}
    for comp in board.get("components", []):
        refdes = comp["refdes"]
        for grp in comp.get("internal_groups") or []:
            gset = {(refdes, pid) for pid in grp}
            for item in gset:
                internal_group_map[item] = gset

    pad_count = 0
    for comp in board.get("components", []):
        refdes = comp["refdes"]
        side = comp.get("side", "top")
        for pad in comp.get("pads", []):
            htype = pad.get("hole_type", "none")
            size = pad.get("size", [0, 0])
            if htype == "npth" or size[0] <= 0 or size[1] <= 0:
                continue
            pad_count += 1
            pid = pad["id"]
            label = f"{refdes}.{pid}"
            wx = pad["world_pos"][0] / 1_000_000.0
            wy = pad["world_pos"][1] / 1_000_000.0
            net = pad.get("net")

            if htype == "pth":
                occ_layers = list(range(1, n_layers + 1))
            elif side == "bottom":
                occ_layers = [n_layers]
            else:
                occ_layers = [1]

            pad_roots: Set[int] = set()
            for lidx in occ_layers:
                lg = layers.get(lidx)
                if lg is None:
                    continue
                hits = lg.nodes_touching_capsule((wx, wy), (wx, wy), eps, eps)
                if not hits:
                    errors.append(
                        f"MISSING_PAD_COPPER: {label} (net={net!r}) at ({wx:.3f}, {wy:.3f}) mm has no copper on L{lidx}"
                    )
                else:
                    for h in hits:
                        pad_roots.add(uf.find(h))

            if len(pad_roots) > 1:
                errors.append(
                    f"BROKEN_PAD_LAYERS: {label} (net={net!r}) spans disconnected copper roots across layers {occ_layers}"
                )
            if not pad_roots:
                continue
            root = next(iter(pad_roots))
            if net:
                net_pads[net].append((label, root))
            else:
                unnetted_pads.append((label, root))

    # 1. Zero Opens check
    for net_name in sorted(net_pads.keys()):
        entries = net_pads[net_name]
        by_root: Dict[int, List[str]] = defaultdict(list)
        for lbl, r in entries:
            by_root[r].append(lbl)
        if len(by_root) > 1:
            groups = ["[" + ", ".join(sorted(g)) + "]" for g in by_root.values()]
            errors.append(f"OPEN net '{net_name}': {len(by_root)} disconnected copper islands: {' vs '.join(groups)}")

    # 2. Zero Shorts check (net-to-net)
    root_to_nets: Dict[int, Dict[str, List[str]]] = defaultdict(lambda: defaultdict(list))
    for net_name, entries in net_pads.items():
        for lbl, r in entries:
            root_to_nets[r][net_name].append(lbl)

    for root, nmap in root_to_nets.items():
        if len(nmap) > 1:
            desc = ", ".join(f"{n}({','.join(sorted(ps)[:3])})" for n, ps in sorted(nmap.items()))
            errors.append(f"SHORT: copper component connects multiple nets: {desc}")

    # 3. Zero Shorts to unnetted/NC copper pads
    for lbl, r in unnetted_pads:
        if r in root_to_nets:
            refdes, pid = lbl.split(".", 1)
            grp = internal_group_map.get((refdes, pid), set())
            # Allow only if connected solely via a declared internal group
            other_nets = sorted(root_to_nets[r].keys())
            if not grp:
                errors.append(
                    f"SHORT_UNNETTED: unnetted pad {lbl} is electrically shorted to net(s) {', '.join(other_nets)}"
                )

    stats = {
        "layers": n_layers,
        "prims": total_prims,
        "pours": total_pours,
        "drills": drill_count,
        "pads": pad_count,
        "nets": len(net_pads),
    }
    return len(errors) == 0, errors, stats


# ---------------------------------------------------------------------------
# Synthetic Self-Test Suite (proves opens, shorts & %LPC holes are caught!)
# ---------------------------------------------------------------------------


def _make_synthetic_zip(
    gtl_extra: str = "",
    gbl_extra: str = "",
    include_sig_track: bool = True,
    include_gbl_pour_hole: bool = True,
    include_gnd_spoke: bool = True,
    include_pth_via: bool = True,
) -> Tuple[zipfile.ZipFile, Dict[str, Any]]:
    """Build a synthetic 2L Gerber+Excellon ZIP and matching board_ir_v1 dict."""
    # Board: 20x10 mm
    # R1.1=(5,5) [SIG, Top], R2.1=(15,5) [SIG, Bottom via PTH via at (10,5)]
    # R1.2=(5,2) [GND, Top], R2.2=(15,2) [GND, Top -> via at (15,2) -> Bottom GND pour via spoke]
    # Note: R1.1 is Top SMD (rounded rect macro TRR10), R2.1 is Bottom SMD (obround macro TOB11),
    # R1.2 is PTH pad at (5,2) (connects straight to Bottom GND pour via spoke),
    # R2.2 is PTH pad at (15,2) (connects to Bottom GND pour).
    def nm(mm: float) -> int:
        return int(round(mm * 1_000_000))

    gtl_lines = [
        "G04 Synthetic Top Copper*",
        "%TF.GenerationSoftware,Tracera,tracera,self-test*%",
        "%TF.FileFunction,Copper,L1,Top*%",
        "%TF.FilePolarity,Positive*%",
        "%FSLAX46Y46*%",
        "%MOMM*%",
        "%LPD*%",
        "G01*",
        # Rounded rect macro TRR10 (1.0 x 1.0, r=0.1)
        "%AMTRR10*",
        "21,1,0.800000,1.000000,0,0,0*",
        "21,1,1.000000,0.800000,0,0,0*",
        "1,1,0.200000,0.400000,0.400000*",
        "1,1,0.200000,-0.400000,0.400000*",
        "1,1,0.200000,0.400000,-0.400000*",
        "1,1,0.200000,-0.400000,-0.400000*%",
        "%ADD10TRR10*%",
        "%ADD11C,0.2500*%",  # Track
        "%ADD12C,0.6000*%",  # Via pad
        "%ADD13C,1.2000*%",  # PTH pad
        # Pads on Top
        "D10*",
        f"X{nm(5)}Y{nm(5)}D03*",  # R1.1 (SIG)
        "D13*",
        f"X{nm(5)}Y{nm(2)}D03*",  # R1.2 (GND, PTH)
        f"X{nm(15)}Y{nm(2)}D03*",  # R2.2 (GND, PTH)
        # Via pad for SIG at (10,5)
        "D12*",
        f"X{nm(10)}Y{nm(5)}D03*",
    ]
    if include_sig_track:
        gtl_lines.extend([
            "D11*",
            f"X{nm(5)}Y{nm(5)}D02*",
            f"X{nm(10)}Y{nm(5)}D01*",
        ])
    if gtl_extra:
        gtl_lines.append(gtl_extra)
    gtl_lines.append("M02*")

    gbl_lines = [
        "G04 Synthetic Bottom Copper*",
        "%TF.GenerationSoftware,Tracera,tracera,self-test*%",
        "%TF.FileFunction,Copper,L2,Bot*%",
        "%TF.FilePolarity,Positive*%",
        "%FSLAX46Y46*%",
        "%MOMM*%",
        "%LPD*%",
        "G01*",
        # Rotated obround macro TOB10
        "%AMTOB10*",
        "20,1,0.800000,-0.200000,0.000000,0.200000,0.000000,0*",
        "1,1,0.800000,-0.200000,0.000000*",
        "1,1,0.800000,0.200000,0.000000*%",
        "%ADD10TOB10*%",
        "%ADD11C,0.2500*%",
        "%ADD12C,0.6000*%",
        "%ADD13C,1.2000*%",
        # Full bottom GND pour (0.5..19.5, 0.5..9.5)
        "%LPD*%",
        "G36*",
        f"X{nm(0.5)}Y{nm(0.5)}D02*",
        f"X{nm(19.5)}Y{nm(0.5)}D01*",
        f"X{nm(19.5)}Y{nm(9.5)}D01*",
        f"X{nm(0.5)}Y{nm(9.5)}D01*",
        f"X{nm(0.5)}Y{nm(0.5)}D01*",
        "G37*",
    ]
    if include_gbl_pour_hole:
        # %LPC clearance hole around SIG bottom track+via+pad region (9.2..16.2, 4.0..6.0)
        # AND thermal relief cutout around R1.2 (4.0..6.0, 1.0..3.0)
        gbl_lines.extend([
            "%LPC*%",
            "G36*",
            f"X{nm(9.2)}Y{nm(4.0)}D02*",
            f"X{nm(16.2)}Y{nm(4.0)}D01*",
            f"X{nm(16.2)}Y{nm(6.0)}D01*",
            f"X{nm(9.2)}Y{nm(6.0)}D01*",
            f"X{nm(9.2)}Y{nm(4.0)}D01*",
            "G37*",
            "G36*",
            f"X{nm(4.0)}Y{nm(1.0)}D02*",
            f"X{nm(6.0)}Y{nm(1.0)}D01*",
            f"X{nm(6.0)}Y{nm(3.0)}D01*",
            f"X{nm(4.0)}Y{nm(3.0)}D01*",
            f"X{nm(4.0)}Y{nm(1.0)}D01*",
            "G37*",
            "%LPD*%",
        ])
    else:
        gbl_lines.append("%LPD*%")

    if include_gnd_spoke:
        # Thermal spoke from R1.2 (5,2) across thermal hole edge at x=6.0 into GND pour at (6.3,2)
        gbl_lines.extend([
            "D11*",
            f"X{nm(5)}Y{nm(2)}D02*",
            f"X{nm(6.3)}Y{nm(2)}D01*",
        ])

    # SIG bottom track from via (10,5) to R2.1 (15,5)
    gbl_lines.extend([
        "D11*",
        f"X{nm(10)}Y{nm(5)}D02*",
        f"X{nm(15)}Y{nm(5)}D01*",
        "D12*",
        f"X{nm(10)}Y{nm(5)}D03*",
        "D10*",
        f"X{nm(15)}Y{nm(5)}D03*",
        "D13*",
        f"X{nm(5)}Y{nm(2)}D03*",
        f"X{nm(15)}Y{nm(2)}D03*",
    ])
    if gbl_extra:
        gbl_lines.append(gbl_extra)
    gbl_lines.append("M02*")

    drl_lines = [
        "M48",
        ";#@! TF.FileFunction,Plated,1,2,PTH",
        "FMAT,2",
        ";FILE_FORMAT=3:3",
        "METRIC",
        "T01C0.300",
        "T02C0.800",
        "%",
        "G90",
        "G05",
    ]
    if include_pth_via:
        drl_lines.extend(["T01", "X10.000Y5.000"])
    drl_lines.extend(["T02", "X5.000Y2.000", "X15.000Y2.000", "T00", "M30"])

    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w") as zout:
        zout.writestr("board.GTL", "\n".join(gtl_lines) + "\n")
        zout.writestr("board.GBL", "\n".join(gbl_lines) + "\n")
        zout.writestr("board-PTH.drl", "\n".join(drl_lines) + "\n")
    buf.seek(0)

    board = {
        "ir_version": 1,
        "components": [
            {
                "refdes": "R1",
                "side": "top",
                "pads": [
                    {"id": "1", "world_pos": [nm(5), nm(5)], "size": [nm(1), nm(1)], "hole_type": "none", "net": "SIG"},
                    {"id": "2", "world_pos": [nm(5), nm(2)], "size": [nm(1.2), nm(1.2)], "hole_type": "pth", "net": "GND"},
                ],
            },
            {
                "refdes": "R2",
                "side": "bottom",
                "pads": [
                    {"id": "1", "world_pos": [nm(15), nm(5)], "size": [nm(1.2), nm(0.8)], "hole_type": "none", "net": "SIG"},
                    {"id": "2", "world_pos": [nm(15), nm(2)], "size": [nm(1.2), nm(1.2)], "hole_type": "pth", "net": "GND"},
                ],
            },
        ],
    }
    return zipfile.ZipFile(buf, "r"), board


def run_self_test() -> int:
    # 1. Clean board (tests macros TRR/TOB, PTH via, %LPD/%LPC pour hole + thermal spoke)
    zf, board = _make_synthetic_zip()
    ok, errs, stats = verify_gerber_zip_against_ir(zf, board)
    if not ok:
        print(f"SELF-TEST FAIL (clean board rejected): {errs}", file=sys.stderr)
        return 1

    # 2. Synthetic deliberate OPEN (missing top SIG track)
    zf_open, board = _make_synthetic_zip(include_sig_track=False)
    ok_open, errs_open, _ = verify_gerber_zip_against_ir(zf_open, board)
    if ok_open or not any("OPEN net 'SIG'" in e for e in errs_open):
        print(f"SELF-TEST FAIL (missed deliberate track open): ok={ok_open} errs={errs_open}", file=sys.stderr)
        return 1

    # 3. Synthetic deliberate OPEN (missing thermal spoke inside %LPC cutout)
    zf_spoke, board = _make_synthetic_zip(include_gnd_spoke=False)
    ok_spoke, errs_spoke, _ = verify_gerber_zip_against_ir(zf_spoke, board)
    if ok_spoke or not any("OPEN net 'GND'" in e for e in errs_spoke):
        print(f"SELF-TEST FAIL (missed deliberate missing thermal spoke open): ok={ok_spoke} errs={errs_spoke}", file=sys.stderr)
        return 1

    # 4. Synthetic deliberate OPEN (missing PTH via drill between Top and Bottom)
    zf_via, board = _make_synthetic_zip(include_pth_via=False)
    ok_via, errs_via, _ = verify_gerber_zip_against_ir(zf_via, board)
    if ok_via or not any("OPEN net 'SIG'" in e for e in errs_via):
        print(f"SELF-TEST FAIL (missed deliberate missing via drill open): ok={ok_via} errs={errs_via}", file=sys.stderr)
        return 1

    # 5. Synthetic deliberate SHORT (copper bridge track from SIG R1.1 to GND R1.2)
    bridge_cmd = "D11*\nX5000000Y5000000D02*\nX5000000Y2000000D01*"
    zf_short, board = _make_synthetic_zip(gtl_extra=bridge_cmd)
    ok_short, errs_short, _ = verify_gerber_zip_against_ir(zf_short, board)
    if ok_short or not any("SHORT:" in e and "GND" in e and "SIG" in e for e in errs_short):
        print(f"SELF-TEST FAIL (missed deliberate bridge short): ok={ok_short} errs={errs_short}", file=sys.stderr)
        return 1

    # 6. Synthetic deliberate SHORT (%LPC pour clearance hole omitted around SIG bottom trace)
    zf_pour_short, board = _make_synthetic_zip(include_gbl_pour_hole=False)
    ok_ps, errs_ps, _ = verify_gerber_zip_against_ir(zf_pour_short, board)
    if ok_ps or not any("SHORT:" in e and "GND" in e and "SIG" in e for e in errs_ps):
        print(f"SELF-TEST FAIL (missed deliberate pour-to-trace short): ok={ok_ps} errs={errs_ps}", file=sys.stderr)
        return 1

    print(
        "PASS [verify_gerber_netlist --self-test] "
        f"clean=OK (layers={stats['layers']} prims={stats['prims']} pours={stats['pours']} drills={stats['drills']}) | "
        "caught: track-open, spoke-open, missing-via-open, trace-bridge-short, pour-short"
    )
    return 0


def main(argv: Sequence[str]) -> int:
    parser = argparse.ArgumentParser(
        description="Independent Gerber X2 + Excellon to board_ir_v1 netlist continuity & short checker."
    )
    parser.add_argument("--self-test", action="store_true", help="Run synthetic open/short verification self-tests")
    parser.add_argument("--eps", type=float, default=EPS_MM, help=f"Geometric touch tolerance in mm (default {EPS_MM})")
    parser.add_argument("gerber_zip", nargs="?", help="Path to Gerber/Excellon .zip archive")
    parser.add_argument("board_ir", nargs="?", help="Path to board_ir_v1 JSON or --trace JSONL file")
    args = parser.parse_args(argv)

    if args.self_test:
        return run_self_test()

    if not args.gerber_zip or not args.board_ir:
        parser.error("provide both <gerber_zip> and <board_ir> (or --self-test)")

    board = load_board_ir(args.board_ir)
    if board.get("panel") is not None:
        print(f"SKIP [{os.path.basename(args.gerber_zip)}]: panelized board expansion check skipped")
        return 0

    with zipfile.ZipFile(args.gerber_zip, "r") as zf:
        ok, errs, stats = verify_gerber_zip_against_ir(zf, board, eps=args.eps)

    label = os.path.basename(args.gerber_zip)
    if not ok:
        print(f"FAIL [gerber-netlist {label}]:", file=sys.stderr)
        for e in errs:
            print(f"  - {e}", file=sys.stderr)
        return 1

    print(
        f"    gerber-netlist: PASS ({stats['layers']}L, {stats['nets']} nets, "
        f"{stats['pads']} pads, {stats['prims']} prims, {stats['pours']} pours, {stats['drills']} drills)"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
