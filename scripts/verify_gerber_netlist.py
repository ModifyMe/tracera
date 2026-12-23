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
import bisect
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


def _convex_hull(points: Sequence[Pt]) -> List[Pt]:
    """Andrew's monotone chain 2D convex hull (CCW, no duplicate closing vertex)."""
    pts = sorted({(round(p[0], 9), round(p[1], 9)): p for p in points}.values(), key=lambda p: (p[0], p[1]))
    if len(pts) <= 2:
        return list(pts)

    def cross(o: Pt, a: Pt, b: Pt) -> float:
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower: List[Pt] = []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 1e-12:
            lower.pop()
        lower.append(p)
    upper: List[Pt] = []
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 1e-12:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def _poly_scanline_intervals(poly: Sequence[Pt], y: float) -> List[Tuple[float, float]]:
    """Return sorted disjoint X-intervals [x0, x1] where horizontal line `y` lies inside `poly`."""
    n = len(poly)
    if n < 3:
        return []
    xs: List[float] = []
    x1, y1 = poly[-1]
    for x2, y2 in poly:
        if (y1 > y) != (y2 > y):
            xs.append(x1 + (y - y1) * (x2 - x1) / (y2 - y1))
        x1, y1 = x2, y2
    if len(xs) < 2:
        return []
    xs.sort()
    out: List[Tuple[float, float]] = []
    for i in range(0, len(xs) - 1, 2):
        if xs[i + 1] > xs[i] + 1e-12:
            out.append((xs[i], xs[i + 1]))
    return out


def _capsule_scanline_interval(a: Pt, b: Pt, r: float, y: float) -> Optional[Tuple[float, float]]:
    """Exact X-interval [x0, x1] of capsule (segment a..b, radius r) intersected with horizontal line y."""
    ax, ay = a
    bx, by = b
    if ay > by:
        ax, ay, bx, by = bx, by, ax, ay
    if y < ay - r - 1e-12 or y > by + r + 1e-12:
        return None
    dx = bx - ax
    dy = by - ay
    if dy <= 1e-12:
        rem = r * r - (y - ay) * (y - ay)
        if rem < 0.0:
            return None
        hx = math.sqrt(rem)
        return (min(ax, bx) - hx, max(ax, bx) + hx)

    t_lo = max(0.0, (y - r - ay) / dy)
    t_hi = min(1.0, (y + r - ay) / dy)
    if t_lo > t_hi + 1e-12:
        return None
    if t_lo > t_hi:
        t_lo = t_hi = 0.5 * (t_lo + t_hi)

    seg_len = math.hypot(dx, dy)
    cand_ts = [t_lo, t_hi]
    if seg_len > 1e-12:
        shift = dx * r / seg_len
        t_c1 = (y - ay + shift) / dy
        t_c2 = (y - ay - shift) / dy
        if t_lo < t_c1 < t_hi:
            cand_ts.append(t_c1)
        if t_lo < t_c2 < t_hi:
            cand_ts.append(t_c2)

    x_min = float("inf")
    x_max = float("-inf")
    r2 = r * r
    for t in cand_ts:
        px = ax + t * dx
        py = ay + t * dy
        rem = r2 - (y - py) * (y - py)
        hx = math.sqrt(rem) if rem > 0.0 else 0.0
        if px - hx < x_min:
            x_min = px - hx
        if px + hx > x_max:
            x_max = px + hx
    if x_max < x_min:
        return None
    return (x_min, x_max)


def _subtract_intervals(
    base: Sequence[Tuple[float, float]],
    cuts: Sequence[Tuple[float, float]],
    min_width: float = 1e-7,
) -> List[Tuple[float, float]]:
    """Subtract a list of X-intervals `cuts` from sorted disjoint X-intervals `base`."""
    if not base:
        return []
    if not cuts:
        return [(a, b) for a, b in base if b - a > min_width]
    sc = sorted(cuts)
    merged: List[Tuple[float, float]] = [sc[0]]
    for c0, c1 in sc[1:]:
        p0, p1 = merged[-1]
        if c0 <= p1 + 1e-12:
            if c1 > p1:
                merged[-1] = (p0, c1)
        else:
            merged.append((c0, c1))

    out: List[Tuple[float, float]] = []
    ci = 0
    nm = len(merged)
    for b0, b1 in base:
        cur = b0
        while ci < nm and merged[ci][1] <= cur:
            ci += 1
        j = ci
        while j < nm and merged[j][0] < b1:
            c0, c1 = merged[j]
            if c0 > cur + min_width:
                out.append((cur, c0))
            if c1 > cur:
                cur = c1
            if cur >= b1:
                break
            j += 1
        if b1 > cur + min_width:
            out.append((cur, b1))
    return out


def _poly_band_x_cuts(poly: Sequence[Pt], y0: float, y1: float) -> List[Tuple[float, float]]:
    """X-intervals where a vertical segment (x, y0)->(x, y1) enters polygon `poly`."""
    cuts: List[Tuple[float, float]] = []
    cuts.extend(_poly_scanline_intervals(poly, y0))
    cuts.extend(_poly_scanline_intervals(poly, y1))
    cuts.extend(_poly_scanline_intervals(poly, 0.5 * (y0 + y1)))
    n = len(poly)
    for i in range(n):
        x1, py1 = poly[i]
        x2, py2 = poly[(i + 1) % n]
        if max(py1, py2) < y0 or min(py1, py2) > y1:
            continue
        dy = py2 - py1
        if abs(dy) <= 1e-12:
            if y0 <= py1 <= y1:
                cuts.append((min(x1, x2), max(x1, x2)))
        else:
            t0 = (y0 - py1) / dy
            t1 = (y1 - py1) / dy
            if t0 > t1:
                t0, t1 = t1, t0
            tc0 = max(0.0, t0)
            tc1 = min(1.0, t1)
            if tc0 <= tc1:
                xa = x1 + tc0 * (x2 - x1)
                xb = x1 + tc1 * (x2 - x1)
                cuts.append((min(xa, xb), max(xa, xb)))
    return cuts


def _capsule_band_x_cut(a: Pt, b: Pt, r: float, y0: float, y1: float) -> Optional[Tuple[float, float]]:
    """Exact X-shadow [x_min, x_max] of capsule (a, b, r) clipped to Y-band [y0, y1]."""
    sample_ys = [y0, y1]
    for ey in (a[1], b[1]):
        if y0 < ey < y1:
            sample_ys.append(ey)
    x_min = float("inf")
    x_max = float("-inf")
    for sy in sample_ys:
        iv = _capsule_scanline_interval(a, b, r, sy)
        if iv is not None:
            if iv[0] < x_min:
                x_min = iv[0]
            if iv[1] > x_max:
                x_max = iv[1]
    if x_max < x_min:
        return None
    return (x_min, x_max)


def _circle_poly(cx: float, cy: float, r: float, n: int = 24) -> List[Pt]:
    return [
        (cx + r * math.cos(2.0 * math.pi * k / n), cy + r * math.sin(2.0 * math.pi * k / n))
        for k in range(n)
    ]


# ---------------------------------------------------------------------------
# Copper Shape Representations & Spatial Indexes
# ---------------------------------------------------------------------------


class Prim:
    """A single positive copper primitive belonging to a Union-Find node."""

    __slots__ = ("kind", "node", "a", "b", "r", "pts", "bbox", "seq")

    def __init__(
        self,
        kind: str,
        node: int,
        bbox: BBox,
        a: Pt = (0.0, 0.0),
        b: Pt = (0.0, 0.0),
        r: float = 0.0,
        pts: Optional[List[Pt]] = None,
        seq: int = 0,
    ) -> None:
        self.kind = kind  # "capsule" or "poly"
        self.node = node
        self.a = a
        self.b = b
        self.r = r
        self.pts = pts or []
        self.bbox = bbox
        self.seq = seq


class ClearShape:
    """A negative (%LPC) Gerber draw, flash, or G36 region with its draw-order ordinal `seq`."""

    __slots__ = ("kind", "seq", "a", "b", "r", "pts", "bbox")

    def __init__(
        self,
        kind: str,
        seq: int,
        bbox: BBox,
        a: Pt = (0.0, 0.0),
        b: Pt = (0.0, 0.0),
        r: float = 0.0,
        pts: Optional[List[Pt]] = None,
    ) -> None:
        self.kind = kind  # "capsule" or "poly"
        self.seq = seq
        self.a = a
        self.b = b
        self.r = r
        self.pts = pts or []
        self.bbox = bbox

    def contains_point(self, p: Pt, margin: float = 0.0) -> bool:
        if p[0] < self.bbox[0] + margin or p[0] > self.bbox[2] - margin or p[1] < self.bbox[1] + margin or p[1] > self.bbox[3] - margin:
            return False
        if self.kind == "capsule":
            r_eff = self.r - margin
            if r_eff <= 0.0:
                return False
            d2, _ = dist_pt_seg_sq(p, self.a, self.b)
            return d2 < r_eff * r_eff if margin > 0.0 else d2 <= r_eff * r_eff + 1e-12
        if margin > 0.0:
            return point_strictly_inside_poly(p, self.pts, self.bbox, margin)
        return point_in_poly_or_within(p, self.pts, self.bbox, 1e-9)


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
    """A dark (%LPD) copper polygon with any subsequently carved (%LPC) cutouts.

    When cutouts (%LPC G36 holes, D01 draws, or D03 flashes) exist after this pour,
    `build_islands(uf)` decomposes the carved copper into exact connected islands via
    horizontal scanline interval sweep with inter-row cutout X-shadow checking, giving
    each disconnected copper island its own Union-Find node.
    """

    def __init__(self, node: int, outer: List[Pt], seq: int = 0) -> None:
        self.node = node
        self.seq = seq
        self.outer = outer
        self.outer_bbox = poly_bbox(outer)
        self.holes: List[Tuple[List[Pt], BBox]] = []
        self.clear_capsules: List[Tuple[Pt, Pt, float, BBox]] = []
        # Built lazily before queries
        self._indexed = False
        # Edge list: (is_outer, hole_idx, e0, e1, edge_bbox)
        self._edges: List[Tuple[bool, int, Pt, Pt, BBox]] = []
        self._edge_grid: Dict[Tuple[int, int], List[int]] = defaultdict(list)
        self._hole_grid: Dict[Tuple[int, int], List[int]] = defaultdict(list)
        # Carved island scanline decomposition
        self._islands_built = False
        self._carved = False
        self._scan_ys: List[float] = []
        self._scan_runs: List[List[Tuple[float, float, int]]] = []
        self._band_holes: List[List[int]] = []
        self._band_caps: List[List[int]] = []

    def add_hole(self, hole: List[Pt]) -> None:
        hb = poly_bbox(hole)
        if bbox_intersects(self.outer_bbox, hb, EPS_MM):
            self.holes.append((hole, hb))
            self._indexed = False
            self._islands_built = False

    def add_clear_capsule(self, a: Pt, b: Pt, r: float, cbb: Optional[BBox] = None) -> None:
        bb = cbb if cbb is not None else capsule_bbox(a, b, r)
        if bbox_intersects(self.outer_bbox, bb, EPS_MM):
            self.clear_capsules.append((a, b, r, bb))
            self._indexed = False
            self._islands_built = False

    def add_clear_shape(self, c: ClearShape) -> None:
        if c.seq <= self.seq or not bbox_intersects(self.outer_bbox, c.bbox, EPS_MM):
            return
        if c.kind == "poly":
            self.add_hole(c.pts)
        else:
            self.add_clear_capsule(c.a, c.b, c.r, c.bbox)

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
        """True if point p lies inside outer (within eps) and NOT strictly inside any %LPC cutout."""
        self.ensure_index()
        if not point_in_poly_or_within(p, self.outer, self.outer_bbox, eps):
            return False
        margin = max(eps, EDGE_STRICT_MARGIN)
        for hi in self._candidate_holes_for_point(p):
            hpoly, hb = self.holes[hi]
            if point_strictly_inside_poly(p, hpoly, hb, margin):
                return False
        for ca, cb, cr, cbb in self.clear_capsules:
            if p[0] < cbb[0] or p[0] > cbb[2] or p[1] < cbb[1] or p[1] > cbb[3]:
                continue
            r_eff = cr - margin
            if r_eff > 0.0:
                d2, _ = dist_pt_seg_sq(p, ca, cb)
                if d2 < r_eff * r_eff:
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
        for ca, cb, cr, cbb in self.clear_capsules:
            if q[0] < cbb[0] or q[0] > cbb[2] or q[1] < cbb[1] or q[1] > cbb[3]:
                continue
            r_eff = cr - EDGE_STRICT_MARGIN
            if r_eff > 0.0:
                d2, _ = dist_pt_seg_sq(q, ca, cb)
                if d2 < r_eff * r_eff:
                    return False
        return True

    def build_islands(self, uf: UnionFind) -> None:
        """Decompose a carved pour into disconnected copper islands via scanline interval sweep."""
        if self._islands_built:
            return
        self._islands_built = True
        if not self.holes and not self.clear_capsules:
            self._carved = False
            return
        self._carved = True
        self.ensure_index()

        y_min = self.outer_bbox[1]
        y_max = self.outer_bbox[3]
        h = y_max - y_min
        if h <= 1e-9:
            self._scan_ys = []
            self._scan_runs = []
            self._band_holes = []
            self._band_caps = []
            return

        dy = max(0.08, h / 600.0)
        if h < 0.64:
            dy = max(0.01, h / 12.0)
        n_uni = max(2, int(math.ceil(h / dy)))
        dy = h / n_uni
        raw_ys: List[float] = [y_min + (k + 0.5) * dy for k in range(n_uni)]

        # Inject mid-Y scanlines for any thin horizontal cutouts so they never slip between rows
        for _, hb in self.holes:
            if hb[3] - hb[1] < 2.0 * dy:
                ym = 0.5 * (hb[1] + hb[3])
                if y_min < ym < y_max:
                    raw_ys.append(ym)
        for ca, cb, cr, cbb in self.clear_capsules:
            if cbb[3] - cbb[1] < 2.0 * dy:
                ym = 0.5 * (cbb[1] + cbb[3])
                if y_min < ym < y_max:
                    raw_ys.append(ym)

        raw_ys.sort()
        ys: List[float] = []
        for y in raw_ys:
            if not ys or y - ys[-1] > 1e-6:
                ys.append(y)

        n_rows = len(ys)
        # Bucket outer edges, holes, and clear_capsules by scanline row index
        outer_edges: List[Tuple[float, float, float, float]] = []
        outer_row_edges: List[List[int]] = [[] for _ in range(n_rows)]
        n_o = len(self.outer)
        for i in range(n_o):
            x1, py1 = self.outer[i]
            x2, py2 = self.outer[(i + 1) % n_o]
            ylo = py1 if py1 < py2 else py2
            yhi = py2 if py1 < py2 else py1
            if yhi - ylo <= 1e-12:
                continue
            eid = len(outer_edges)
            outer_edges.append((x1, py1, x2, py2))
            k0 = bisect.bisect_left(ys, ylo)
            k1 = bisect.bisect_right(ys, yhi)
            for k in range(k0, k1):
                outer_row_edges[k].append(eid)

        row_holes: List[List[int]] = [[] for _ in range(n_rows)]
        band_holes: List[List[int]] = [[] for _ in range(max(0, n_rows - 1))]
        for hi, (_, hb) in enumerate(self.holes):
            k0 = bisect.bisect_left(ys, hb[1] - 1e-9)
            k1 = bisect.bisect_right(ys, hb[3] + 1e-9)
            for k in range(k0, k1):
                row_holes[k].append(hi)
            b0 = max(0, k0 - 1)
            b1 = min(n_rows - 1, k1)
            for b in range(b0, b1):
                if ys[b + 1] >= hb[1] - 1e-9 and ys[b] <= hb[3] + 1e-9:
                    band_holes[b].append(hi)

        row_caps: List[List[int]] = [[] for _ in range(n_rows)]
        band_caps: List[List[int]] = [[] for _ in range(max(0, n_rows - 1))]
        for ci, (_, _, _, cbb) in enumerate(self.clear_capsules):
            k0 = bisect.bisect_left(ys, cbb[1] - 1e-9)
            k1 = bisect.bisect_right(ys, cbb[3] + 1e-9)
            for k in range(k0, k1):
                row_caps[k].append(ci)
            b0 = max(0, k0 - 1)
            b1 = min(n_rows - 1, k1)
            for b in range(b0, b1):
                if ys[b + 1] >= cbb[1] - 1e-9 and ys[b] <= cbb[3] + 1e-9:
                    band_caps[b].append(ci)

        runs: List[List[Tuple[float, float, int]]] = []
        for k in range(n_rows):
            y = ys[k]
            xs: List[float] = []
            for eid in outer_row_edges[k]:
                x1, py1, x2, py2 = outer_edges[eid]
                if (py1 > y) != (py2 > y):
                    xs.append(x1 + (y - py1) * (x2 - x1) / (py2 - py1))
            if len(xs) < 2:
                runs.append([])
                continue
            xs.sort()
            base: List[Tuple[float, float]] = []
            for i in range(0, len(xs) - 1, 2):
                if xs[i + 1] > xs[i] + 1e-7:
                    base.append((xs[i], xs[i + 1]))
            if not base:
                runs.append([])
                continue

            cuts: List[Tuple[float, float]] = []
            for hi in row_holes[k]:
                cuts.extend(_poly_scanline_intervals(self.holes[hi][0], y))
            for ci in row_caps[k]:
                ca, cb, cr, _ = self.clear_capsules[ci]
                iv = _capsule_scanline_interval(ca, cb, cr, y)
                if iv is not None:
                    cuts.append(iv)

            eff = _subtract_intervals(base, cuts)
            runs.append([(x0, x1, uf.add()) for x0, x1 in eff])

        # Connect overlapping copper runs across adjacent scanlines, checking inter-row cutout shadows
        for k in range(n_rows - 1):
            r_lo = runs[k]
            r_hi = runs[k + 1]
            if not r_lo or not r_hi:
                continue
            y0, y1 = ys[k], ys[k + 1]
            bholes = band_holes[k]
            bcaps = band_caps[k]
            i = 0
            j = 0
            n_lo = len(r_lo)
            n_hi = len(r_hi)
            while i < n_lo and j < n_hi:
                a0, a1, na = r_lo[i]
                b0, b1, nb = r_hi[j]
                ov0 = a0 if a0 > b0 else b0
                ov1 = a1 if a1 < b1 else b1
                if ov1 > ov0 + 1e-7 and uf.find(na) != uf.find(nb):
                    # Fast path: no cutouts overlap [ov0, ov1] in this band
                    bcuts: List[Tuple[float, float]] = []
                    for hi in bholes:
                        hpoly, hb = self.holes[hi]
                        if hb[0] <= ov1 and hb[2] >= ov0:
                            bcuts.extend(_poly_band_x_cuts(hpoly, y0, y1))
                    for ci in bcaps:
                        ca, cb, cr, cbb = self.clear_capsules[ci]
                        if cbb[0] <= ov1 and cbb[2] >= ov0:
                            iv = _capsule_band_x_cut(ca, cb, cr, y0, y1)
                            if iv is not None:
                                bcuts.append(iv)
                    if not bcuts:
                        uf.union(na, nb)
                    else:
                        rem = _subtract_intervals([(ov0, ov1)], bcuts)
                        if rem:
                            uf.union(na, nb)
                if a1 < b1:
                    i += 1
                else:
                    j += 1

        self._scan_ys = ys
        self._scan_runs = runs
        self._band_holes = band_holes
        self._band_caps = band_caps

    def _vertical_segment_clear(self, x: float, y_a: float, y_b: float, band_idx: int) -> bool:
        """True if vertical segment (x, min(y_a,y_b)) -> (x, max(y_a,y_b)) does not hit any cutout."""
        ylo, yhi = (y_a, y_b) if y_a <= y_b else (y_b, y_a)
        if 0 <= band_idx < len(self._band_holes):
            for hi in self._band_holes[band_idx]:
                hpoly, hb = self.holes[hi]
                if hb[0] <= x <= hb[2] and hb[1] <= yhi and hb[3] >= ylo:
                    for c0, c1 in _poly_band_x_cuts(hpoly, ylo, yhi):
                        if c0 + EDGE_STRICT_MARGIN < x < c1 - EDGE_STRICT_MARGIN:
                            return False
        if 0 <= band_idx < len(self._band_caps):
            for ci in self._band_caps[band_idx]:
                ca, cb, cr, cbb = self.clear_capsules[ci]
                if cbb[0] <= x <= cbb[2] and cbb[1] <= yhi and cbb[3] >= ylo:
                    iv = _capsule_band_x_cut(ca, cb, cr, ylo, yhi)
                    if iv is not None and iv[0] + EDGE_STRICT_MARGIN < x < iv[1] - EDGE_STRICT_MARGIN:
                        return False
        return True

    def _island_nodes_near_point(self, pt: Pt, r_pad: float) -> Set[int]:
        """For a point already known to satisfy `point_in_eff(pt, eps)`, find its island node(s)."""
        hits: Set[int] = set()
        if not self._scan_ys:
            return hits
        px, py = pt
        idx = bisect.bisect_left(self._scan_ys, py)
        cand_rows: List[Tuple[int, int]] = []
        if idx > 0:
            cand_rows.append((idx - 1, idx - 1))
        if idx < len(self._scan_ys):
            cand_rows.append((idx, max(0, idx - 1)))
        for row_k, band_k in cand_rows:
            ry = self._scan_ys[row_k]
            for rx0, rx1, rnode in self._scan_runs[row_k]:
                if rx0 - r_pad <= px <= rx1 + r_pad:
                    qx = min(rx1, max(rx0, px))
                    if self._vertical_segment_clear(qx, py, ry, band_k):
                        hits.add(rnode)
        return hits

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

    def nodes_touching_capsule(self, a: Pt, b: Pt, r: float, eps: float) -> Set[int]:
        cbb = capsule_bbox(a, b, r)
        if not bbox_intersects(self.outer_bbox, cbb, eps):
            return set()
        if not self._carved:
            return {self.node} if self.touches_capsule(a, b, r, eps) else set()
        if not self._scan_ys:
            return set()
        hits: Set[int] = set()
        r_eff = r + eps
        k0 = bisect.bisect_left(self._scan_ys, cbb[1] - eps)
        k1 = bisect.bisect_right(self._scan_ys, cbb[3] + eps)
        for k in range(k0, k1):
            iv = _capsule_scanline_interval(a, b, r_eff, self._scan_ys[k])
            if iv is None:
                continue
            cx0, cx1 = iv
            for rx0, rx1, rnode in self._scan_runs[k]:
                if rx0 > cx1 + 1e-9:
                    break
                if rx1 >= cx0 - 1e-9:
                    hits.add(rnode)
        # Sub-scanline fallback for tiny probes (e.g. pad-center point lookup) or thin horizontal traces
        if not hits or k0 == k1 or r <= 0.05:
            pts_check: List[Pt] = [a]
            if abs(a[0] - b[0]) > 1e-9 or abs(a[1] - b[1]) > 1e-9:
                pts_check.append(b)
                pts_check.append((0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])))
            for pt in pts_check:
                if self.point_in_eff(pt, eps):
                    hits.update(self._island_nodes_near_point(pt, max(r_eff, 0.05)))
        return hits

    def nodes_touching_poly(self, pts: Sequence[Pt], pbb: BBox, eps: float) -> Set[int]:
        if not bbox_intersects(self.outer_bbox, pbb, eps):
            return set()
        if not self._carved:
            return {self.node} if self.touches_poly(pts, pbb, eps) else set()
        if not self._scan_ys:
            return set()
        hits: Set[int] = set()
        k0 = bisect.bisect_left(self._scan_ys, pbb[1] - eps)
        k1 = bisect.bisect_right(self._scan_ys, pbb[3] + eps)
        for k in range(k0, k1):
            pivs = _poly_scanline_intervals(pts, self._scan_ys[k])
            if not pivs:
                continue
            row = self._scan_runs[k]
            for px0, px1 in pivs:
                qx0, qx1 = px0 - eps, px1 + eps
                for rx0, rx1, rnode in row:
                    if rx0 > qx1 + 1e-9:
                        break
                    if rx1 >= qx0 - 1e-9:
                        hits.add(rnode)
        # Vertex / thin-edge fallback
        for v in pts:
            if self.point_in_eff(v, eps):
                hits.update(self._island_nodes_near_point(v, max(eps, 0.05)))
        return hits

    def nodes_touching_prim(self, prim: Prim, eps: float) -> Set[int]:
        if prim.kind == "capsule":
            return self.nodes_touching_capsule(prim.a, prim.b, prim.r, eps)
        return self.nodes_touching_poly(prim.pts, prim.bbox, eps)

    def touches_prim(self, prim: Prim, eps: float) -> bool:
        return bool(self.nodes_touching_prim(prim, eps))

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

    def _effective_runs_at_y(self, y: float) -> List[Tuple[float, float, int]]:
        """Return effective copper (x0, x1, node) intervals of this pour at scanline y."""
        if not self._carved:
            return [(x0, x1, self.node) for x0, x1 in _poly_scanline_intervals(self.outer, y)]
        if not self._scan_ys:
            return []
        idx = bisect.bisect_left(self._scan_ys, y)
        best_k = -1
        best_dy = float("inf")
        for k in (idx - 1, idx):
            if 0 <= k < len(self._scan_ys):
                d = abs(self._scan_ys[k] - y)
                if d < best_dy:
                    best_dy = d
                    best_k = k
        if best_k < 0 or best_dy > 0.12:
            return []
        return self._scan_runs[best_k]

    def union_touching_pour(self, other: "PourRegion", uf: UnionFind, eps: float) -> None:
        if not bbox_intersects(self.outer_bbox, other.outer_bbox, eps):
            return
        if not self._carved and not other._carved:
            if uf.find(self.node) != uf.find(other.node) and self.touches_pour(other, eps):
                uf.union(self.node, other.node)
            return
        ylo = max(self.outer_bbox[1], other.outer_bbox[1]) - eps
        yhi = min(self.outer_bbox[3], other.outer_bbox[3]) + eps
        if yhi < ylo:
            return
        src = self if self._carved else other
        dst = other if self._carved else self
        k0 = bisect.bisect_left(src._scan_ys, ylo)
        k1 = bisect.bisect_right(src._scan_ys, yhi)
        for k in range(k0, k1):
            y = src._scan_ys[k]
            s_runs = src._scan_runs[k]
            if not s_runs:
                continue
            d_runs = dst._effective_runs_at_y(y)
            if not d_runs:
                continue
            i = 0
            j = 0
            while i < len(s_runs) and j < len(d_runs):
                a0, a1, na = s_runs[i]
                b0, b1, nb = d_runs[j]
                if a0 <= b1 + eps and b0 <= a1 + eps:
                    if uf.find(na) != uf.find(nb):
                        uf.union(na, nb)
                if a1 < b1:
                    i += 1
                else:
                    j += 1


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


def _sweep_aperture_shapes(
    ashapes: Sequence[Tuple[str, Any]], a_pt: Pt, b_pt: Pt
) -> List[Tuple[str, Any]]:
    """Sweep ALL shapes in an aperture linearly from a_pt to b_pt (for Gerber D01 draws)."""
    out: List[Tuple[str, Any]] = []
    same = abs(b_pt[0] - a_pt[0]) <= 1e-9 and abs(b_pt[1] - a_pt[1]) <= 1e-9
    for shp in ashapes:
        if shp[0] == "capsule":
            sa, sb, sr = shp[1], shp[2], shp[3]
            if abs(sb[0] - sa[0]) <= 1e-9 and abs(sb[1] - sa[1]) <= 1e-9:
                # Circular aperture/primitive swept linearly -> exact capsule
                pa = (a_pt[0] + sa[0], a_pt[1] + sa[1])
                pb = (b_pt[0] + sa[0], b_pt[1] + sa[1])
                out.append(("capsule", pa, pb, sr))
            elif same:
                pa = (a_pt[0] + sa[0], a_pt[1] + sa[1])
                pb = (a_pt[0] + sb[0], a_pt[1] + sb[1])
                out.append(("capsule", pa, pb, sr))
            else:
                # Obround / vector-line macro primitive swept along a_pt -> b_pt -> convex hull of offset endcaps
                hull_pts: List[Pt] = []
                for base in ((a_pt[0] + sa[0], a_pt[1] + sa[1]),
                             (a_pt[0] + sb[0], a_pt[1] + sb[1]),
                             (b_pt[0] + sa[0], b_pt[1] + sa[1]),
                             (b_pt[0] + sb[0], b_pt[1] + sb[1])):
                    if sr > 1e-9:
                        for k in range(12):
                            ang = 2.0 * math.pi * k / 12.0
                            hull_pts.append((base[0] + sr * math.cos(ang), base[1] + sr * math.sin(ang)))
                    else:
                        hull_pts.append(base)
                h = _convex_hull(hull_pts)
                if len(h) >= 3:
                    out.append(("poly", h))
        elif shp[0] == "poly":
            local_pts: Sequence[Pt] = shp[1]
            if len(local_pts) < 3:
                continue
            pts_a = [(a_pt[0] + px, a_pt[1] + py) for px, py in local_pts]
            if same:
                out.append(("poly", pts_a))
            else:
                pts_b = [(b_pt[0] + px, b_pt[1] + py) for px, py in local_pts]
                h = _convex_hull(pts_a + pts_b)
                if len(h) >= 3:
                    out.append(("poly", h))
    return out


def _apply_clears_to_prims(
    raw_prims: List[Prim],
    clears: List[ClearShape],
    pours: List[PourRegion],
    uf: UnionFind,
) -> List[Prim]:
    """Subtract any later (%LPC, clear.seq > prim.seq) cutouts from earlier positive primitives.

    - Capsules severed/trimmed by later %LPC shapes are split into flat-ended oriented
      rectangle sub-pieces, each with its own fresh Union-Find node (never falsely bridging
      across a narrow %LPC gap with circular endcaps!).
    - Poly primitives or zero-length circular flashes overlapped by later %LPC shapes are
      promoted to carved PourRegions so the exact scanline island decomposition handles them.
    """
    if not clears:
        return raw_prims

    inv = 1.0 / GRID_CELL_MM
    cgrid: Dict[Tuple[int, int], List[int]] = defaultdict(list)
    for ci, c in enumerate(clears):
        cx0 = math.floor(c.bbox[0] * inv)
        cx1 = math.floor(c.bbox[2] * inv)
        cy0 = math.floor(c.bbox[1] * inv)
        cy1 = math.floor(c.bbox[3] * inv)
        for cx in range(cx0, cx1 + 1):
            for cy in range(cy0, cy1 + 1):
                cgrid[(cx, cy)].append(ci)

    out_prims: List[Prim] = []
    for p in raw_prims:
        cx0 = math.floor((p.bbox[0] - EPS_MM) * inv)
        cx1 = math.floor((p.bbox[2] + EPS_MM) * inv)
        cy0 = math.floor((p.bbox[1] - EPS_MM) * inv)
        cy1 = math.floor((p.bbox[3] + EPS_MM) * inv)
        cand_ids: Set[int] = set()
        for cx in range(cx0, cx1 + 1):
            for cy in range(cy0, cy1 + 1):
                cell = cgrid.get((cx, cy))
                if cell:
                    cand_ids.update(cell)
        later = [
            clears[ci]
            for ci in cand_ids
            if clears[ci].seq > p.seq and bbox_intersects(p.bbox, clears[ci].bbox, EPS_MM)
        ]
        if not later:
            out_prims.append(p)
            continue

        if p.kind == "poly":
            pr = PourRegion(uf.add(), list(p.pts), seq=p.seq)
            for c in later:
                pr.add_clear_shape(c)
            pours.append(pr)
            continue

        # Capsule primitive
        ax, ay = p.a
        bx, by = p.b
        dx = bx - ax
        dy = by - ay
        seg_len = math.hypot(dx, dy)
        if seg_len <= 1e-6:
            # Zero-length circular flash: promote to 24-gon carved PourRegion
            if p.r <= 1e-6:
                if not any(c.contains_point(p.a, 0.0) for c in later):
                    out_prims.append(p)
            else:
                pr = PourRegion(uf.add(), _circle_poly(ax, ay, p.r, 24), seq=p.seq)
                for c in later:
                    pr.add_clear_shape(c)
                pours.append(pr)
            continue

        ux = dx / seg_len
        uy = dy / seg_len
        nx = -uy
        ny = ux

        def _point_cleared(pt: Pt) -> bool:
            for c in later:
                if c.contains_point(pt, 0.0):
                    return True
            return False

        def _cross_section_severed(t: float) -> bool:
            cx = ax + t * dx
            cy = ay + t * dy
            if p.r <= 1e-9:
                return _point_cleared((cx, cy))
            for frac in (-0.95, -0.475, 0.0, 0.475, 0.95):
                if not _point_cleared((cx + frac * p.r * nx, cy + frac * p.r * ny)):
                    return False
            return True

        # Build dense + analytical sample points along [0, 1]
        n_uni = min(400, max(20, int(math.ceil(seg_len / 0.02))))
        ts_raw: List[float] = [i / n_uni for i in range(n_uni + 1)]
        for c in later:
            if c.kind == "poly":
                n_v = len(c.pts)
                for i in range(n_v):
                    e0, e1 = c.pts[i], c.pts[(i + 1) % n_v]
                    for frac in (-0.95, 0.0, 0.95):
                        oa = (ax + frac * p.r * nx, ay + frac * p.r * ny)
                        ob = (bx + frac * p.r * nx, by + frac * p.r * ny)
                        hit = seg_intersect_param(oa, ob, e0, e1)
                        if hit is not None:
                            ts_raw.append(hit[0])
            else:
                # Project clear capsule endpoints onto a->b
                for ep in (c.a, c.b):
                    t_proj = ((ep[0] - ax) * dx + (ep[1] - ay) * dy) / (seg_len * seg_len)
                    for delta_t in (-c.r / seg_len, 0.0, c.r / seg_len):
                        tt = t_proj + delta_t
                        if 0.0 < tt < 1.0:
                            ts_raw.append(tt)

        ts_raw.sort()
        ts: List[float] = [0.0]
        for t in ts_raw:
            if 0.0 < t < 1.0 and t - ts[-1] > 1e-6:
                ts.append(t)
        if 1.0 - ts[-1] > 1e-6:
            ts.append(1.0)
        else:
            ts[-1] = 1.0

        runs: List[Tuple[float, float]] = []
        for i in range(len(ts) - 1):
            t0, t1 = ts[i], ts[i + 1]
            if not _cross_section_severed(0.5 * (t0 + t1)):
                if runs and abs(runs[-1][1] - t0) <= 1e-9:
                    runs[-1] = (runs[-1][0], t1)
                else:
                    runs.append((t0, t1))

        if len(runs) == 1 and runs[0][0] <= 1e-9 and runs[0][1] >= 1.0 - 1e-9:
            out_prims.append(p)
        else:
            hw = max(p.r, 1e-4)
            for s0, s1 in runs:
                if (s1 - s0) * seg_len <= 1e-6:
                    continue
                sub_node = uf.add()
                pa = (ax + s0 * dx, ay + s0 * dy)
                pb = (ax + s1 * dx, ay + s1 * dy)
                rect_pts = [
                    (pa[0] + hw * nx, pa[1] + hw * ny),
                    (pb[0] + hw * nx, pb[1] + hw * ny),
                    (pb[0] - hw * nx, pb[1] - hw * ny),
                    (pa[0] - hw * nx, pa[1] - hw * ny),
                ]
                out_prims.append(Prim("poly", sub_node, poly_bbox(rect_pts), pts=rect_pts, seq=p.seq))

    return out_prims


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

    raw_prims: List[Prim] = []
    pours: List[PourRegion] = []
    clears: List[ClearShape] = []
    seq = 0

    polarity = "D"  # "D" dark, "C" clear
    in_region = False
    region_poly: List[Pt] = []
    cur_d: Optional[int] = None
    cur_x = 0.0
    cur_y = 0.0
    modal_d_op = 1

    def emit_region(poly: List[Pt]) -> None:
        nonlocal seq
        pts = list(poly)
        while len(pts) >= 2 and abs(pts[0][0] - pts[-1][0]) < 1e-9 and abs(pts[0][1] - pts[-1][1]) < 1e-9:
            pts.pop()
        if len(pts) < 3:
            return
        seq += 1
        if polarity == "D":
            node = uf.add()
            pours.append(PourRegion(node, pts, seq=seq))
        else:
            cs = ClearShape("poly", seq, poly_bbox(pts), pts=pts)
            clears.append(cs)
            # %LPC clear region carves a hole out of all preceding overlapping %LPD pours
            for pr in pours:
                pr.add_clear_shape(cs)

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
            if op == 1:
                a_pt = (cur_x, cur_y)
                b_pt = (nx, ny)
                ashapes = apertures.get(cur_d, []) if cur_d is not None else []
                swept = _sweep_aperture_shapes(ashapes, a_pt, b_pt) if ashapes else [("capsule", a_pt, b_pt, 0.0)]
                seq += 1
                if polarity == "D":
                    node = uf.add()
                    for shp in swept:
                        if shp[0] == "capsule":
                            raw_prims.append(
                                Prim("capsule", node, capsule_bbox(shp[1], shp[2], shp[3]), a=shp[1], b=shp[2], r=shp[3], seq=seq)
                            )
                        elif shp[0] == "poly":
                            raw_prims.append(Prim("poly", node, poly_bbox(shp[1]), pts=shp[1], seq=seq))
                else:
                    for shp in swept:
                        if shp[0] == "capsule":
                            cs = ClearShape("capsule", seq, capsule_bbox(shp[1], shp[2], shp[3]), a=shp[1], b=shp[2], r=shp[3])
                        else:
                            cs = ClearShape("poly", seq, poly_bbox(shp[1]), pts=shp[1])
                        clears.append(cs)
                        for pr in pours:
                            pr.add_clear_shape(cs)
            elif op == 3:
                if cur_d is not None and cur_d in apertures:
                    seq += 1
                    if polarity == "D":
                        node = uf.add()
                        for shp in apertures[cur_d]:
                            if shp[0] == "capsule":
                                a_pt = (nx + shp[1][0], ny + shp[1][1])
                                b_pt = (nx + shp[2][0], ny + shp[2][1])
                                r = shp[3]
                                raw_prims.append(
                                    Prim("capsule", node, capsule_bbox(a_pt, b_pt, r), a=a_pt, b=b_pt, r=r, seq=seq)
                                )
                            elif shp[0] == "poly":
                                pts = [(nx + px, ny + py) for px, py in shp[1]]
                                raw_prims.append(Prim("poly", node, poly_bbox(pts), pts=pts, seq=seq))
                    else:
                        for shp in apertures[cur_d]:
                            if shp[0] == "capsule":
                                a_pt = (nx + shp[1][0], ny + shp[1][1])
                                b_pt = (nx + shp[2][0], ny + shp[2][1])
                                r = shp[3]
                                cs = ClearShape("capsule", seq, capsule_bbox(a_pt, b_pt, r), a=a_pt, b=b_pt, r=r)
                            else:
                                pts = [(nx + px, ny + py) for px, py in shp[1]]
                                cs = ClearShape("poly", seq, poly_bbox(pts), pts=pts)
                            clears.append(cs)
                            for pr in pours:
                                pr.add_clear_shape(cs)

        cur_x, cur_y = nx, ny

    prims = _apply_clears_to_prims(raw_prims, clears, pours, uf)
    for pr in pours:
        pr.build_islands(uf)
    return prims, pours


# ---------------------------------------------------------------------------
# Excellon 2 Plated Drill Parser
# ---------------------------------------------------------------------------


def parse_excellon_plated(
    text: str, filename: str, total_layers: int
) -> List[Tuple[Pt, Pt, float, int, int]]:
    """Return list of plated drill capsules: (p0, p1, radius_mm, span_lo, span_hi)."""
    upper = filename.upper()
    span_lo, span_hi = 1, total_layers
    # Check explicit Gerber X2 / Excellon TF.FileFunction FIRST so comments like
    # `; NonPlated holes: none` never falsely skip an explicitly Plated drill file!
    m_tf = re.search(
        r"TF\.FileFunction,(Plated|NonPlated),(\d+),(\d+),(PTH|NPTH|Blind|Buried)",
        text,
        flags=re.I,
    )
    if m_tf:
        if m_tf.group(1).lower() == "nonplated" or m_tf.group(4).upper() == "NPTH":
            return []
        span_lo = int(m_tf.group(2))
        span_hi = int(m_tf.group(3))
    else:
        if upper.endswith("-NPTH.DRL") or "NONPLATED" in text.upper() or ",NPTH" in text.upper():
            return []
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

        # 2. Primitive-to-pour connectivity (attaches to specific carved island(s)!)
        for pour in self.pours:
            pour.ensure_index()
            pour.build_islands(uf)
            for idx in self.query_prim_indices(pour.outer_bbox, eps):
                p = self.prims[idx]
                for inode in pour.nodes_touching_prim(p, eps):
                    if uf.find(p.node) != uf.find(inode):
                        uf.union(p.node, inode)

        # 3. Pour-to-pour connectivity (island-aware!)
        n_pours = len(self.pours)
        for i in range(n_pours):
            pi = self.pours[i]
            for j in range(i + 1, n_pours):
                pj = self.pours[j]
                pi.union_touching_pour(pj, uf, eps)

    def nodes_touching_capsule(self, a: Pt, b: Pt, r: float, eps: float) -> Set[int]:
        probe = Prim("capsule", -1, capsule_bbox(a, b, r), a=a, b=b, r=r)
        hits: Set[int] = set()
        for idx in self.query_prim_indices(probe.bbox, eps):
            p = self.prims[idx]
            if prims_touch(probe, p, eps):
                hits.add(p.node)
        for pour in self.pours:
            hits.update(pour.nodes_touching_capsule(a, b, r, eps))
        return hits


def verify_gerber_zip_against_ir(
    zf: zipfile.ZipFile,
    board: Dict[str, Any],
    eps: float = EPS_MM,
) -> Tuple[bool, List[str], Dict[str, int]]:
    errors: List[str] = []
    names = zf.namelist()

    # Determine copper layer count from Gerber archive and enforce contiguous inner layers
    inner_set: Set[int] = set()
    for n in names:
        m_inr = re.search(r"\.G(\d+)L$", n.upper())
        if m_inr:
            inner_set.add(int(m_inr.group(1)))
    inner_nums = sorted(inner_set)
    if inner_nums and inner_nums != list(range(1, len(inner_nums) + 1)):
        errors.append(
            f"non-contiguous inner copper layers in Gerber ZIP: {inner_nums} "
            f"(expected {list(range(1, len(inner_nums) + 1))})"
        )
        return False, errors, {}
    n_layers = len(inner_nums) + 2

    uf = UnionFind()
    layers: Dict[int, LayerGeometry] = {}
    total_prims = 0
    total_pours = 0

    for fname in names:
        upper = fname.upper()
        if not (upper.endswith(".GTL") or upper.endswith(".GBL") or re.search(r"\.G\d+L$", upper)):
            continue
        txt = zf.read(fname).decode("utf-8")
        if upper.endswith(".GBL"):
            m_bot = re.search(r"%TF\.FileFunction,Copper,L(\d+),Bot\*%", txt)
            if m_bot:
                bot_l = int(m_bot.group(1))
                if bot_l != n_layers:
                    errors.append(
                        f"bottom copper layer {fname} declares L{bot_l} in TF.FileFunction, "
                        f"but archive has {n_layers} copper layers (inner={inner_nums})"
                    )
                    return False, errors, {}
        lidx = parse_gerber_layer_index(txt, fname, n_layers)
        if lidx is None:
            errors.append(f"could not determine copper layer index for {fname}")
            continue
        if lidx in layers:
            errors.append(f"duplicate copper layer index L{lidx} ({fname})")
            continue
        prims, pours = parse_gerber_copper(txt, uf)
        lg = LayerGeometry(prims, pours)
        lg.connect_internal(uf, eps)
        layers[lidx] = lg
        total_prims += len(prims)
        total_pours += len(pours)

    expected_layers = set(range(1, n_layers + 1))
    if set(layers.keys()) != expected_layers:
        errors.append(
            f"missing or mismatched copper layers in Gerber ZIP "
            f"(parsed layers={sorted(layers.keys())}, expected={sorted(expected_layers)})"
        )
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
    pad_net_map: Dict[Tuple[str, str], str] = {}
    # Also track any declared internal_groups so internally-shorted pads are recognized
    internal_group_map: Dict[Tuple[str, str], Set[Tuple[str, str]]] = {}
    for comp in board.get("components", []):
        refdes = comp["refdes"]
        for grp in comp.get("internal_groups") or []:
            gset = {(refdes, pid) for pid in grp}
            for item in gset:
                internal_group_map[item] = gset
        for pad in comp.get("pads", []):
            pnet = pad.get("net")
            if pnet:
                pad_net_map[(refdes, pad["id"])] = pnet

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
            # Allow ONLY nets carried by OTHER pads in the SAME declared internal_group
            allowed_nets = {
                pad_net_map[member]
                for member in grp
                if member != (refdes, pid) and member in pad_net_map
            }
            actual_nets = set(root_to_nets[r].keys())
            illegal_nets = sorted(actual_nets - allowed_nets)
            if illegal_nets:
                errors.append(
                    f"SHORT_UNNETTED: unnetted pad {lbl} is electrically shorted to net(s) {', '.join(illegal_nets)}"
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
    gbl_after_pour: str = "",
    include_sig_track: bool = True,
    include_gbl_pour_hole: bool = True,
    include_gnd_spoke: bool = True,
    include_pth_via: bool = True,
    drl_extra_header: str = "",
    extra_files: Optional[Dict[str, str]] = None,
    gbl_layer_num: int = 2,
    extra_components: Optional[List[Dict[str, Any]]] = None,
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
        f"%TF.FileFunction,Copper,L{gbl_layer_num},Bot*%",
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
        "%ADD14C,2.4000*%",  # Wide moat aperture for %LPC flash tests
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

    if gbl_after_pour:
        gbl_lines.append(gbl_after_pour)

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
    ]
    if drl_extra_header:
        drl_lines.append(drl_extra_header)
    drl_lines.extend([
        "FMAT,2",
        ";FILE_FORMAT=3:3",
        "METRIC",
        "T01C0.300",
        "T02C0.800",
        "%",
        "G90",
        "G05",
    ])
    if include_pth_via:
        drl_lines.extend(["T01", "X10.000Y5.000"])
    drl_lines.extend(["T02", "X5.000Y2.000", "X15.000Y2.000", "T00", "M30"])

    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w") as zout:
        zout.writestr("board.GTL", "\n".join(gtl_lines) + "\n")
        zout.writestr("board.GBL", "\n".join(gbl_lines) + "\n")
        zout.writestr("board-PTH.drl", "\n".join(drl_lines) + "\n")
        if extra_files:
            for k, v in extra_files.items():
                zout.writestr(k, v)
    buf.seek(0)

    comps: List[Dict[str, Any]] = [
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
    ]
    if extra_components:
        comps.extend(extra_components)

    board = {
        "ir_version": 1,
        "components": comps,
    }
    return zipfile.ZipFile(buf, "r"), board


def run_self_test() -> int:
    def nm(mm: float) -> int:
        return int(round(mm * 1_000_000))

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

    # 3a. %LPC D01 draw cuts GND pour completely in half -> MUST FAIL with OPEN
    lpc_draw_cut = "\n".join([
        "%LPC*%",
        "D11*",
        f"X{nm(8.0)}Y{nm(0.0)}D02*",
        f"X{nm(8.0)}Y{nm(10.0)}D01*",
        "%LPD*%",
    ])
    zf_3a, board = _make_synthetic_zip(gbl_after_pour=lpc_draw_cut)
    ok_3a, errs_3a, _ = verify_gerber_zip_against_ir(zf_3a, board)
    if ok_3a or not any("OPEN net 'GND'" in e for e in errs_3a):
        print(f"SELF-TEST FAIL (3a_LPC_draw_cut_pour_in_half): ok={ok_3a} errs={errs_3a}", file=sys.stderr)
        return 1

    # 3b. %LPC D03 flash moat isolates pad R2.2 inside GND pour -> MUST FAIL with OPEN
    lpc_flash_moat = "\n".join([
        "%LPC*%",
        "D14*",
        f"X{nm(15.0)}Y{nm(2.0)}D03*",
        "%LPD*%",
    ])
    zf_3b, board = _make_synthetic_zip(gbl_after_pour=lpc_flash_moat)
    ok_3b, errs_3b, _ = verify_gerber_zip_against_ir(zf_3b, board)
    if ok_3b or not any("OPEN net 'GND'" in e for e in errs_3b):
        print(f"SELF-TEST FAIL (3b_LPC_flash_isolate_pad_in_pour): ok={ok_3b} errs={errs_3b}", file=sys.stderr)
        return 1

    # 3c. %LPC G36 region slices single GND pour completely in half -> MUST FAIL with OPEN
    lpc_g36_slice = "\n".join([
        "%LPC*%",
        "G36*",
        f"X{nm(7.8)}Y{nm(0.0)}D02*",
        f"X{nm(8.2)}Y{nm(0.0)}D01*",
        f"X{nm(8.2)}Y{nm(10.0)}D01*",
        f"X{nm(7.8)}Y{nm(10.0)}D01*",
        f"X{nm(7.8)}Y{nm(0.0)}D01*",
        "G37*",
        "%LPD*%",
    ])
    zf_3c, board = _make_synthetic_zip(gbl_after_pour=lpc_g36_slice)
    ok_3c, errs_3c, _ = verify_gerber_zip_against_ir(zf_3c, board)
    if ok_3c or not any("OPEN net 'GND'" in e for e in errs_3c):
        print(f"SELF-TEST FAIL (3c_LPC_G36_slice_single_pour_in_half): ok={ok_3c} errs={errs_3c}", file=sys.stderr)
        return 1

    # 18a. Later %LPC draw/region cuts earlier %LPD thermal spoke primitive -> MUST FAIL with OPEN
    lpc_cut_spoke = "\n".join([
        "%LPC*%",
        "D11*",
        f"X{nm(5.6)}Y{nm(1.2)}D02*",
        f"X{nm(5.6)}Y{nm(2.8)}D01*",
        "%LPD*%",
    ])
    zf_18a, board = _make_synthetic_zip(gbl_extra=lpc_cut_spoke)
    ok_18a, errs_18a, _ = verify_gerber_zip_against_ir(zf_18a, board)
    if ok_18a or not any("OPEN net 'GND'" in e for e in errs_18a):
        print(f"SELF-TEST FAIL (18a_LPC_cuts_earlier_spoke_primitive): ok={ok_18a} errs={errs_18a}", file=sys.stderr)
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

    # 7. internal_groups unnetted pad exemption:
    #    SW1.1=SIG, SW1.2=unnetted, internal_groups=[["1","2"]].
    #    - SW1.2 touching SIG -> ALLOWED
    #    - SW1.2 shorted to unrelated GND -> MUST FAIL with SHORT_UNNETTED
    sw_comp = {
        "refdes": "SW1",
        "side": "top",
        "internal_groups": [["1", "2"]],
        "pads": [
            {"id": "1", "world_pos": [nm(8), nm(5)], "size": [nm(1), nm(1)], "hole_type": "none", "net": "SIG"},
            {"id": "2", "world_pos": [nm(8), nm(8)], "size": [nm(1), nm(1)], "hole_type": "none", "net": None},
        ],
    }
    sw_gtl_ok = "\n".join([
        "D10*",
        f"X{nm(8)}Y{nm(5)}D03*",
        f"X{nm(8)}Y{nm(8)}D03*",
        "D11*",
        f"X{nm(8)}Y{nm(5)}D02*",
        f"X{nm(8)}Y{nm(8)}D01*",  # SW1.2 touches SIG (same internal_group as SW1.1)
    ])
    zf_ig_ok, board_ig_ok = _make_synthetic_zip(gtl_extra=sw_gtl_ok, extra_components=[sw_comp])
    ok_ig, errs_ig, _ = verify_gerber_zip_against_ir(zf_ig_ok, board_ig_ok)
    if not ok_ig:
        print(f"SELF-TEST FAIL (legal internal_group unnetted pad rejected): {errs_ig}", file=sys.stderr)
        return 1

    sw_gtl_bad = "\n".join([
        "D10*",
        f"X{nm(8)}Y{nm(5)}D03*",
        f"X{nm(8)}Y{nm(8)}D03*",
        "D11*",
        f"X{nm(5)}Y{nm(2)}D02*",
        f"X{nm(8)}Y{nm(8)}D01*",  # SW1.2 shorted to GND (NOT in SW1's internal_group!)
    ])
    zf_ig_bad, board_ig_bad = _make_synthetic_zip(gtl_extra=sw_gtl_bad, extra_components=[sw_comp])
    ok_ig_bad, errs_ig_bad, _ = verify_gerber_zip_against_ir(zf_ig_bad, board_ig_bad)
    if ok_ig_bad or not any("SHORT_UNNETTED" in e and "SW1.2" in e and "GND" in e for e in errs_ig_bad):
        print(f"SELF-TEST FAIL (internal_group unnetted pad shorted to foreign net missed): ok={ok_ig_bad} errs={errs_ig_bad}", file=sys.stderr)
        return 1

    # 8. Contiguous inner copper layers & .GBL TF.FileFunction layer count checks
    g2l_dummy = "%TF.FileFunction,Copper,L3,Inr*%\n%FSLAX46Y46*%\n%MOMM*%\n%LPD*%\nG01*\nM02*\n"
    zf_gap, board_gap = _make_synthetic_zip(extra_files={"board.G2L": g2l_dummy})
    ok_gap, errs_gap, _ = verify_gerber_zip_against_ir(zf_gap, board_gap)
    if ok_gap or not any("non-contiguous" in e for e in errs_gap):
        print(f"SELF-TEST FAIL (non-contiguous inner layers missed): ok={ok_gap} errs={errs_gap}", file=sys.stderr)
        return 1

    zf_bot_mm, board_bm = _make_synthetic_zip(gbl_layer_num=4)
    ok_bm, errs_bm, _ = verify_gerber_zip_against_ir(zf_bot_mm, board_bm)
    if ok_bm or not any("declares L4" in e for e in errs_bm):
        print(f"SELF-TEST FAIL (GBL TF.FileFunction layer mismatch missed): ok={ok_bm} errs={errs_bm}", file=sys.stderr)
        return 1

    # 9. Plated Excellon file with `; NonPlated holes: none` comment must NOT be skipped
    zf_drl_cmt, board_dc = _make_synthetic_zip(drl_extra_header="; NonPlated holes: none")
    ok_dc, errs_dc, _ = verify_gerber_zip_against_ir(zf_drl_cmt, board_dc)
    if not ok_dc:
        print(f"SELF-TEST FAIL (plated Excellon with NonPlated comment falsely skipped): {errs_dc}", file=sys.stderr)
        return 1

    # 10. Narrow rectangular D01 draw (0.10 x 2.00 mm) must NOT inflate radius to max(w,h)/2 = 1.0 mm
    rect_draw_gtl = "\n".join([
        "%ADD20R,0.1000X2.0000*%",
        "D20*",
        f"X{nm(1.5)}Y{nm(4.0)}D02*",
        f"X{nm(1.5)}Y{nm(8.0)}D01*",  # x in [1.45, 1.55], y in [3.0, 9.0] -> 0.325 mm clear of x=1.0 trace
        "D11*",
        f"X{nm(1.5)}Y{nm(5.0)}D02*",
        f"X{nm(5.0)}Y{nm(5.0)}D01*",  # connect rect draw to SIG (R1.1 at 5,5)
        f"X{nm(1.0)}Y{nm(2.0)}D02*",
        f"X{nm(1.0)}Y{nm(8.0)}D01*",  # parallel GND trace at x=1.0 (x in [0.875, 1.125])
        f"X{nm(1.0)}Y{nm(2.0)}D02*",
        f"X{nm(5.0)}Y{nm(2.0)}D01*",  # connect parallel trace to GND (R1.2 at 5,2)
    ])
    zf_rd, board_rd = _make_synthetic_zip(gtl_extra=rect_draw_gtl)
    ok_rd, errs_rd, _ = verify_gerber_zip_against_ir(zf_rd, board_rd)
    if not ok_rd:
        print(f"SELF-TEST FAIL (narrow rect D01 draw falsely inflated into short): {errs_rd}", file=sys.stderr)
        return 1

    # 11. Multi-primitive macro D01 draw must sweep ALL primitives in macro (not just ashapes[0])
    #     Use a 2-circle macro offset at (0, 0) and (0, +2.0); draw at y=3.0 so ONLY the 2nd primitive
    #     sweeps y=5.0 from x=5.0 to x=10.0 to connect SIG (R1.1 to via at 10,5)!
    macro_draw_gtl = "\n".join([
        "%AMDUAL21*",
        "1,1,0.250000,0.000000,0.000000*",
        "1,1,0.250000,0.000000,2.000000*%",
        "%ADD21DUAL21*%",
        "D21*",
        f"X{nm(5.0)}Y{nm(3.0)}D02*",
        f"X{nm(10.0)}Y{nm(3.0)}D01*",
    ])
    zf_md, board_md = _make_synthetic_zip(include_sig_track=False, gtl_extra=macro_draw_gtl)
    ok_md, errs_md, _ = verify_gerber_zip_against_ir(zf_md, board_md)
    if not ok_md:
        print(f"SELF-TEST FAIL (multi-primitive macro D01 draw ignored ashapes[1]): {errs_md}", file=sys.stderr)
        return 1

    print(
        "PASS [verify_gerber_netlist --self-test] "
        f"clean=OK (layers={stats['layers']} prims={stats['prims']} pours={stats['pours']} drills={stats['drills']}) | "
        "caught: track-open, spoke-open, 3a-LPC-draw-cut, 3b-LPC-flash-moat, 3c-LPC-G36-slice, "
        "18a-LPC-cut-spoke, missing-via-open, trace-bridge-short, pour-short, "
        "internal-group-foreign-short, non-contiguous-inner, gbl-layer-mismatch | "
        "verified: plated-drl-comment, narrow-rect-D01, multi-prim-macro-D01"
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
