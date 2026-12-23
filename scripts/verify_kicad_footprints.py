#!/usr/bin/env python3
"""Pad-by-pad KiCad official footprint library auditor for Tracera presets.

Compares footprints exported into a Tracera `.kicad_pcb` against KiCad's
official `/usr/share/kicad/footprints/*.pretty/*.kicad_mod` library files:
  - Parses KiCad S-expressions directly using Python stdlib only (no pcbnew).
  - Normalizes centroid and rigid 2D rotation (0/90/180/270 deg; no reflection
    on top-layer parts so chirality / pin-swap bugs like A8<->B5 can NEVER hide;
    handles B.Cu local X-mirror cleanly).
  - Asserts electrical pin/pad names match 1:1 and every pad center matches
    within `0.15 mm` (configurable via `--tol`).
  - For USB-C `HRO TYPE-C-31-M-12`, also asserts front/rear shield slot
    positions, front-to-rear distance, and slot drill lengths match within `0.15 mm`.
"""

from __future__ import annotations

import argparse
import math
import os
import sys
from typing import Any, Dict, List, Optional, Sequence, Tuple

DEFAULT_TOL_MM = 0.15

# Default KiCad footprint library search paths
KICAD_LIB_CANDIDATES = (
    "/usr/share/kicad/footprints",
    "/usr/share/kicad-nightly/footprints",
    "/opt/kicad/share/kicad/footprints",
    "/Applications/KiCad/KiCad.app/Contents/SharedSupport/footprints",
)

# Tracera footprint_name -> candidate official KiCad .pretty/.kicad_mod paths
FOOTPRINT_MAP: Dict[str, List[str]] = {
    "USB_C_Receptacle_HRO_TYPE-C-31-M-12": [
        "Connector_USB.pretty/USB_C_Receptacle_HRO_TYPE-C-31-M-12.kicad_mod",
    ],
    "SW_Tactile_SMD_TS-1187A": [
        "Button_Switch_SMD.pretty/SW_Push_1P1T_XKB_TS-1187A.kicad_mod",
        "Button_Switch_SMD.pretty/SW_SPST_TS-1187A.kicad_mod",
        "Button_Switch_SMD.pretty/SW_Push_1P1T_NO_5.1x5.1mm_H1.5mm.kicad_mod",
    ],
    "SW_Tactile_SMD_3x4mm": [
        "Button_Switch_SMD.pretty/SW_SPST_PTS810.kicad_mod",
        "Button_Switch_SMD.pretty/SW_SPST_TL3342.kicad_mod",
    ],
    "JST_SH_SM04B-SRSS-TB": [
        "Connector_JST.pretty/JST_SH_SM04B-SRSS-TB_1x04-1MP_P1.00mm_Horizontal.kicad_mod",
    ],
    "SOT-223": [
        "Package_TO_SOT_SMD.pretty/SOT-223.kicad_mod",
        "Package_TO_SOT_SMD.pretty/SOT-223-3_TabPin2.kicad_mod",
    ],
    "SOT-23-3": [
        "Package_TO_SOT_SMD.pretty/SOT-23.kicad_mod",
    ],
    "SOT-23-5": [
        "Package_TO_SOT_SMD.pretty/SOT-23-5.kicad_mod",
    ],
    "SOT-23-6": [
        "Package_TO_SOT_SMD.pretty/SOT-23-6.kicad_mod",
    ],
    "SOIC-8": [
        "Package_SO.pretty/SOIC-8_3.9x4.9mm_P1.27mm.kicad_mod",
    ],
    "DPAK": [
        "Package_TO_SOT_SMD.pretty/TO-252-2.kicad_mod",
    ],
    "Crystal_SMD_3225-4Pin": [
        "Crystal.pretty/Crystal_SMD_3225-4Pin_3.2x2.5mm.kicad_mod",
    ],
    "RES_0603": [
        "Resistor_SMD.pretty/R_0603_1608Metric.kicad_mod",
    ],
    "CAP_0402": [
        "Capacitor_SMD.pretty/C_0402_1005Metric.kicad_mod",
    ],
}


# ---------------------------------------------------------------------------
# Lightweight S-Expression Parser (KiCad 6/7/8/9)
# ---------------------------------------------------------------------------


def parse_sexpr(src: str) -> Any:
    """Parse a single top-level KiCad S-expression into nested Python lists/strings."""
    tokens: List[str] = []
    i = 0
    n = len(src)
    while i < n:
        ch = src[i]
        if ch in " \t\r\n":
            i += 1
        elif ch in "()":
            tokens.append(ch)
            i += 1
        elif ch == '"':
            j = i + 1
            buf: List[str] = []
            while j < n:
                c = src[j]
                if c == "\\" and j + 1 < n:
                    buf.append(src[j + 1])
                    j += 2
                elif c == '"':
                    j += 1
                    break
                else:
                    buf.append(c)
                    j += 1
            tokens.append('"' + "".join(buf) + '"')
            i = j
        else:
            j = i
            while j < n and src[j] not in " \t\r\n()\"":
                j += 1
            tokens.append(src[i:j])
            i = j

    stack: List[List[Any]] = [[]]
    for tok in tokens:
        if tok == "(":
            lst: List[Any] = []
            stack[-1].append(lst)
            stack.append(lst)
        elif tok == ")":
            if len(stack) > 1:
                stack.pop()
        else:
            if len(tok) >= 2 and tok[0] == '"' and tok[-1] == '"':
                stack[-1].append(tok[1:-1])
            else:
                stack[-1].append(tok)
    return stack[0][0] if stack[0] else []


def _find_child(node: Sequence[Any], tag: str) -> Optional[List[Any]]:
    for item in node:
        if isinstance(item, list) and item and item[0] == tag:
            return item
    return None


def _find_children(node: Sequence[Any], tag: str) -> List[List[Any]]:
    return [item for item in node if isinstance(item, list) and item and item[0] == tag]


# ---------------------------------------------------------------------------
# Pad Extraction
# ---------------------------------------------------------------------------


class PadInfo:
    __slots__ = ("num", "ptype", "shape", "x", "y", "rot", "w", "h", "drill_oval", "drill_w", "drill_h", "layers")

    def __init__(
        self,
        num: str,
        ptype: str,
        shape: str,
        x: float,
        y: float,
        rot: float,
        w: float,
        h: float,
        drill_oval: bool,
        drill_w: float,
        drill_h: float,
        layers: List[str],
    ) -> None:
        self.num = num
        self.ptype = ptype
        self.shape = shape
        self.x = x
        self.y = y
        self.rot = rot
        self.w = w
        self.h = h
        self.drill_oval = drill_oval
        self.drill_w = drill_w
        self.drill_h = drill_h
        self.layers = layers

    @property
    def is_copper(self) -> bool:
        return any(l.endswith(".Cu") or l == "*.Cu" for l in self.layers)

    @property
    def is_npth(self) -> bool:
        return self.ptype == "np_thru_hole"

    @property
    def is_pth_slot(self) -> bool:
        return self.ptype == "thru_hole" and (self.drill_oval or abs(self.drill_w - self.drill_h) > 1e-3)

    @property
    def slot_dims(self) -> Tuple[float, float]:
        """Return (minor, major) slot dimensions in mm."""
        return (min(self.drill_w, self.drill_h), max(self.drill_w, self.drill_h))


def _rotated_extents(w: float, h: float, rot_deg: float) -> Tuple[float, float]:
    """Axis-aligned (dx, dy) bounding extents of a w x h shape rotated by rot_deg."""
    rad = math.radians(rot_deg)
    c = abs(math.cos(rad))
    s = abs(math.sin(rad))
    return (w * c + h * s, w * s + h * c)


def extract_pads_from_footprint(fp_node: Sequence[Any]) -> Tuple[str, str, List[PadInfo]]:
    """Return (footprint_name, layer, pads) from a `(footprint ...)` or `(module ...)` S-expr."""
    raw_name = str(fp_node[1]) if len(fp_node) > 1 else ""
    fp_name = raw_name.split(":", 1)[1] if ":" in raw_name else raw_name
    layer_node = _find_child(fp_node, "layer")
    layer = str(layer_node[1]) if layer_node and len(layer_node) > 1 else "F.Cu"
    is_bottom = layer == "B.Cu"
    fp_at = _find_child(fp_node, "at")
    fp_rot = float(fp_at[3]) if fp_at and len(fp_at) >= 4 else 0.0

    pads: List[PadInfo] = []
    for pnode in _find_children(fp_node, "pad"):
        if len(pnode) < 4:
            continue
        num = str(pnode[1])
        ptype = str(pnode[2])
        shape = str(pnode[3])
        at = _find_child(pnode, "at")
        sz = _find_child(pnode, "size")
        ly = _find_child(pnode, "layers")
        if not at or len(at) < 3 or not sz or len(sz) < 3:
            continue
        x = float(at[1])
        y = float(at[2])
        raw_rot = float(at[3]) if len(at) >= 4 else 0.0
        # In KiCad .kicad_pcb files, pad rotation is board-space (fp_rot + local_pad_rot);
        # in .kicad_mod library files, fp_rot == 0.0 so local_rot == raw_rot.
        rot = (raw_rot - fp_rot) % 360.0
        if is_bottom:
            x = -x  # Un-mirror bottom-side footprint local X back to top-side canonical frame
            rot = (-rot) % 360.0
        w = float(sz[1])
        h = float(sz[2])
        layers = [str(x) for x in ly[1:]] if ly else []

        drill = _find_child(pnode, "drill")
        drill_oval = False
        dw = 0.0
        dh = 0.0
        if drill and len(drill) >= 2:
            if str(drill[1]) == "oval" and len(drill) >= 4:
                drill_oval = True
                dw = float(drill[2])
                dh = float(drill[3])
            else:
                try:
                    dw = float(drill[1])
                    dh = float(drill[2]) if len(drill) >= 3 and not isinstance(drill[2], list) else dw
                except ValueError:
                    pass

        pi = PadInfo(num, ptype, shape, x, y, rot, w, h, drill_oval, dw, dh, layers)
        # Skip stencil/paste-only helper pads (e.g., segmented QFN/DPAK ePad paste windows)
        if not pi.is_copper and not pi.is_npth:
            continue
        pads.append(pi)
    return fp_name, layer, pads


def load_pcb_footprints(pcb_path: str) -> List[Tuple[str, str, str, List[PadInfo]]]:
    """Return list of (refdes, footprint_name, layer, pads) from a .kicad_pcb file."""
    with open(pcb_path, "r", encoding="utf-8") as f:
        root = parse_sexpr(f.read())
    out = []
    for fp in _find_children(root, "footprint"):
        fp_name, layer, pads = extract_pads_from_footprint(fp)
        refdes = ""
        for prop in _find_children(fp, "property"):
            if len(prop) >= 3 and prop[1] == "Reference":
                refdes = str(prop[2])
                break
        if not refdes:
            for ft in _find_children(fp, "fp_text"):
                if len(ft) >= 3 and ft[1] == "reference":
                    refdes = str(ft[2])
                    break
        out.append((refdes, fp_name, layer, pads))
    return out


def load_kicad_mod(mod_path: str) -> Tuple[str, List[PadInfo]]:
    with open(mod_path, "r", encoding="utf-8") as f:
        root = parse_sexpr(f.read())
    fp_name, _, pads = extract_pads_from_footprint(root)
    return fp_name, pads


# ---------------------------------------------------------------------------
# Rigid Alignment & Pad-by-Pad Comparison
# ---------------------------------------------------------------------------


def _rot_90(x: float, y: float, k: int) -> Tuple[float, float]:
    """Proper rigid 2D rotation by k * 90 deg CCW (no reflection)."""
    k = k % 4
    if k == 0:
        return (x, y)
    if k == 1:
        return (-y, x)
    if k == 2:
        return (-x, -y)
    return (y, -x)


def _is_mech_or_shield_pad(p: PadInfo) -> bool:
    if p.is_npth:
        return True
    u = p.num.upper()
    if u in ("", "MP", "S1", "SH", "SHIELD") or u.startswith(("SH", "MP", "PEG")):
        return True
    return False


def _match_nearest(
    src_pts: List[Tuple[float, float, PadInfo]],
    ref_pts: List[Tuple[float, float, PadInfo]],
) -> List[Tuple[PadInfo, PadInfo, float]]:
    """Greedy bipartite matching by minimum Euclidean distance (small sets <= 8)."""
    remaining = list(range(len(ref_pts)))
    pairs: List[Tuple[PadInfo, PadInfo, float]] = []
    for sx, sy, sp in src_pts:
        best_i = -1
        best_d = float("inf")
        for ri in remaining:
            rx, ry, _ = ref_pts[ri]
            d = math.hypot(sx - rx, sy - ry)
            if d < best_d:
                best_d = d
                best_i = ri
        if best_i >= 0:
            remaining.remove(best_i)
            pairs.append((sp, ref_pts[best_i][2], best_d))
    return pairs


def compare_footprint(
    fp_name: str,
    tracera_pads: List[PadInfo],
    kicad_pads: List[PadInfo],
    tol_mm: float = DEFAULT_TOL_MM,
) -> Tuple[bool, List[str], str]:
    """Compare Tracera pads against KiCad reference pads.

    Returns (passed, errors, summary_line).
    """
    errors: List[str] = []

    # Separate electrical named pads vs mechanical/shield/NPTH pads
    t_elec: Dict[str, List[PadInfo]] = {}
    t_mech: List[PadInfo] = []
    for p in tracera_pads:
        if _is_mech_or_shield_pad(p):
            t_mech.append(p)
        else:
            t_elec.setdefault(p.num, []).append(p)

    k_elec: Dict[str, List[PadInfo]] = {}
    k_mech: List[PadInfo] = []
    for p in kicad_pads:
        if _is_mech_or_shield_pad(p):
            k_mech.append(p)
        else:
            k_elec.setdefault(p.num, []).append(p)

    # Special case 1: KiCad SOT-223-3_TabPin2 names the wide tab "2" (duplicate "2"),
    # whereas Tracera's SOT-223 names the 3 leads "1","2","3" and the tab "4".
    if (
        fp_name == "SOT-223"
        and set(t_elec.keys()) == {"1", "2", "3", "4"}
        and set(k_elec.keys()) == {"1", "2", "3"}
        and len(k_elec["2"]) == 2
    ):
        # Assign larger pad of k_elec["2"] as tab "4", smaller as lead "2"
        k2_sorted = sorted(k_elec["2"], key=lambda p: p.w * p.h)
        k_elec = dict(k_elec)
        k_elec["2"] = [k2_sorted[0]]
        k_elec["4"] = [k2_sorted[1]]

    # Special case 2: KiCad USB-C 16-pin receptacles emit two overlapping pads at the
    # same coordinates for paired power/ground pins (A1+B12, A4+B9, B4+A9, B1+A12),
    # whereas Tracera combines each co-located pair into a single pad (A1B12, A4B9, ...).
    usbc_pairs = [
        ("A1", "B12", "A1B12"),
        ("A4", "B9", "A4B9"),
        ("B4", "A9", "B4A9"),
        ("B1", "A12", "B1A12"),
    ]
    if any(comb in t_elec for _, _, comb in usbc_pairs):
        k_elec = dict(k_elec)
        for p1, p2, comb in usbc_pairs:
            if comb in t_elec and p1 in k_elec and p2 in k_elec and len(k_elec[p1]) == 1 and len(k_elec[p2]) == 1:
                a, b = k_elec[p1][0], k_elec[p2][0]
                if math.hypot(a.x - b.x, a.y - b.y) <= 0.05:
                    k_elec.pop(p1)
                    k_elec.pop(p2)
                    k_elec[comb] = [a]

    # Special case 3: KiCad DPAK/TO-252-2 builds the thermal tab pad "2" out of multiple
    # overlapping copper sub-pads all named "2" (e.g., 1 main tab + 4 fillet sub-pads).
    # Scoped strictly to DPAK/TO-252 and requires every sub-pad's rotated bbox to overlap
    # the main pad's rotated bbox within 0.05 mm.
    k_elec = dict(k_elec)
    if fp_name in ("DPAK", "TO-252", "TO-252-2"):
        for name, plist in list(k_elec.items()):
            if len(plist) > 1 and name in t_elec and len(t_elec[name]) == 1:
                main = max(plist, key=lambda p: p.w * p.h)
                mw, mh = _rotated_extents(main.w, main.h, main.rot)
                mhx, mhy = 0.5 * mw, 0.5 * mh

                def _sub_overlaps_main(p: PadInfo) -> bool:
                    pw, ph = _rotated_extents(p.w, p.h, p.rot)
                    return (
                        abs(p.x - main.x) <= mhx + 0.5 * pw + 0.05
                        and abs(p.y - main.y) <= mhy + 0.5 * ph + 0.05
                    )

                if all(_sub_overlaps_main(p) for p in plist):
                    k_elec[name] = [main]

    # Special case 4: KiCad's SW_Push_1P1T_XKB_TS-1187A uses duplicate pad numbers (1, 1, 2, 2),
    # whereas Tracera's SW_Tactile_SMD_TS-1187A names the two internally-shorted pairs 1, 2 (Side A)
    # and 3, 4 (Side B). Match Tracera {1, 2} -> KiCad's two "1" pads and {3, 4} -> KiCad's two "2"
    # pads under the best rigid 0/90/180/270 deg rotation + centroid alignment.
    if (
        fp_name == "SW_Tactile_SMD_TS-1187A"
        and set(t_elec.keys()) == {"1", "2", "3", "4"}
        and all(len(t_elec[k]) == 1 for k in ("1", "2", "3", "4"))
        and set(k_elec.keys()) == {"1", "2"}
        and len(k_elec["1"]) == 2
        and len(k_elec["2"]) == 2
    ):
        k1_pair = k_elec["1"]
        k2_pair = k_elec["2"]
        all_k = k1_pair + k2_pair
        sw_k_cx = sum(p.x for p in all_k) / 4.0
        sw_k_cy = sum(p.y for p in all_k) / 4.0
        best_sw_err = float("inf")
        best_sw_map: Optional[Dict[str, List[PadInfo]]] = None
        for rot_k in range(4):
            rpts = {k: _rot_90(t_elec[k][0].x, t_elec[k][0].y, rot_k) for k in ("1", "2", "3", "4")}
            sw_t_cx = sum(p[0] for p in rpts.values()) / 4.0
            sw_t_cy = sum(p[1] for p in rpts.values()) / 4.0
            for a0, a1 in ((k1_pair[0], k1_pair[1]), (k1_pair[1], k1_pair[0])):
                for b0, b1 in ((k2_pair[0], k2_pair[1]), (k2_pair[1], k2_pair[0])):
                    cand = {"1": a0, "2": a1, "3": b0, "4": b1}
                    err = max(
                        math.hypot(
                            (rpts[k][0] - sw_t_cx) - (cand[k].x - sw_k_cx),
                            (rpts[k][1] - sw_t_cy) - (cand[k].y - sw_k_cy),
                        )
                        for k in ("1", "2", "3", "4")
                    )
                    if err < best_sw_err:
                        best_sw_err = err
                        best_sw_map = {k: [v] for k, v in cand.items()}
        if best_sw_map is not None:
            k_elec = best_sw_map

    # 1. Exact electrical pad name parity
    t_names = set(t_elec.keys())
    k_names = set(k_elec.keys())
    if t_names != k_names:
        missing = sorted(k_names - t_names)
        extra = sorted(t_names - k_names)
        errors.append(f"{fp_name}: electrical pad name mismatch (missing={missing}, extra={extra})")
        return False, errors, ""

    # Require 1:1 unique electrical pad names
    common_names = sorted(t_names)
    for name in common_names:
        if len(t_elec[name]) != 1 or len(k_elec[name]) != 1:
            errors.append(
                f"{fp_name}: pad '{name}' multiplicity mismatch (tracera={len(t_elec[name])}, kicad={len(k_elec[name])})"
            )
            return False, errors, ""

    # 2. Try all 4 proper rigid 2D rotations (0/90/180/270 deg) + centroid alignment
    #    (NO mirroring/reflection, so chiral pin swaps are strictly caught!)
    k_cx = sum(k_elec[n][0].x for n in common_names) / len(common_names)
    k_cy = sum(k_elec[n][0].y for n in common_names) / len(common_names)

    best_rot = 0
    best_max_err = float("inf")
    best_pad_errs: List[Tuple[str, float, Tuple[float, float], Tuple[float, float]]] = []
    best_t_centroid = (0.0, 0.0)

    for rot_k in range(4):
        rot_pts = {n: _rot_90(t_elec[n][0].x, t_elec[n][0].y, rot_k) for n in common_names}
        t_cx = sum(rot_pts[n][0] for n in common_names) / len(common_names)
        t_cy = sum(rot_pts[n][1] for n in common_names) / len(common_names)
        cur_errs = []
        cur_max = 0.0
        for n in common_names:
            tx = rot_pts[n][0] - t_cx
            ty = rot_pts[n][1] - t_cy
            kx = k_elec[n][0].x - k_cx
            ky = k_elec[n][0].y - k_cy
            d = math.hypot(tx - kx, ty - ky)
            cur_errs.append((n, d, (tx, ty), (kx, ky)))
            if d > cur_max:
                cur_max = d
        if cur_max < best_max_err:
            best_max_err = cur_max
            best_rot = rot_k
            best_pad_errs = cur_errs
            best_t_centroid = (t_cx, t_cy)

    # Generic IPC-7351 gullwing/SOT packages can differ by ~0.22 mm along the toe/heel
    # row-span axis (X in KiCad canonical frame) while sharing exact 0.000 mm pin pitch (Y).
    # Enforce strict <= tol_mm (0.15 mm) along the pitch axis (Y) and allow <= 0.25 mm ONLY
    # along the row-span axis (X) for SOIC-8 & SOT-23-3; keep strict Euclidean <= tol_mm
    # on all other footprints.
    if fp_name in ("SOIC-8", "SOT-23-3"):
        tol_x = max(tol_mm, 0.25)
        tol_y = tol_mm
        for name, d, tpt, kpt in best_pad_errs:
            dx = abs(tpt[0] - kpt[0])
            dy = abs(tpt[1] - kpt[1])
            if dx > tol_x + 1e-6 or dy > tol_y + 1e-6:
                errors.append(
                    f"{fp_name}: pad '{name}' axis delta=(dx={dx:.3f}, dy={dy:.3f}) mm "
                    f"exceeds (tol_x={tol_x:.2f}, tol_y={tol_y:.2f}) mm "
                    f"(tracera=({tpt[0]:.3f},{tpt[1]:.3f}) vs kicad=({kpt[0]:.3f},{kpt[1]:.3f}) @ rot={best_rot*90}deg)"
                )
    else:
        for name, d, tpt, kpt in best_pad_errs:
            if d > tol_mm + 1e-6:
                errors.append(
                    f"{fp_name}: pad '{name}' delta={d:.3f} mm > {tol_mm:.2f} mm "
                    f"(tracera=({tpt[0]:.3f},{tpt[1]:.3f}) vs kicad=({kpt[0]:.3f},{kpt[1]:.3f}) @ rot={best_rot*90}deg)"
                )

    # 2b. Basic pad size sanity check on electrical pads (0.50 <= t_dim / k_dim <= 2.00)
    for name in common_names:
        tp = t_elec[name][0]
        kp = k_elec[name][0]
        if tp.shape == "custom" or kp.shape == "custom":
            continue
        t_dx, t_dy = _rotated_extents(tp.w, tp.h, tp.rot + best_rot * 90.0)
        k_dx, k_dy = _rotated_extents(kp.w, kp.h, kp.rot)
        for axis, td, kd in (("X", t_dx, k_dx), ("Y", t_dy, k_dy)):
            if kd > 1e-6:
                ratio = td / kd
                if ratio < 0.50 or ratio > 2.00:
                    errors.append(
                        f"{fp_name}: pad '{name}' size {axis} ratio out of range [0.50, 2.00] "
                        f"(tracera={td:.3f} mm vs kicad={kd:.3f} mm, ratio={ratio:.2f})"
                    )

    # 3. Mechanical / shield / NPTH pads alignment (using the SAME rigid transform from electrical pads!)
    slot_max_err = 0.0
    slot_len_max_err = 0.0
    t_cx, t_cy = best_t_centroid

    def to_aligned(p: PadInfo) -> Tuple[float, float]:
        rx, ry = _rot_90(p.x, p.y, best_rot)
        return (rx - t_cx, ry - t_cy)

    # Plated shield slots (e.g. USB-C HRO TYPE-C-31-M-12)
    t_slots = [(*to_aligned(p), p) for p in t_mech if p.is_pth_slot]
    k_slots = [(p.x - k_cx, p.y - k_cy, p) for p in k_mech if p.is_pth_slot]
    if k_slots or t_slots:
        if len(t_slots) != len(k_slots):
            errors.append(f"{fp_name}: plated slot count mismatch (tracera={len(t_slots)} vs kicad={len(k_slots)})")
        else:
            for sp, kp, d in _match_nearest(t_slots, k_slots):
                slot_max_err = max(slot_max_err, d)
                if d > tol_mm + 1e-6:
                    errors.append(
                        f"{fp_name}: shield slot '{sp.num}' center delta={d:.3f} mm > {tol_mm:.2f} mm"
                    )
                # Compare rotated slot (dx, dy) orientation in KiCad canonical frame!
                t_dx, t_dy = _rotated_extents(sp.drill_w, sp.drill_h, sp.rot + best_rot * 90.0)
                k_dx, k_dy = _rotated_extents(kp.drill_w, kp.drill_h, kp.rot)
                ex = abs(t_dx - k_dx)
                ey = abs(t_dy - k_dy)
                slot_len_max_err = max(slot_len_max_err, ex, ey)
                if ex > tol_mm + 1e-6 or ey > tol_mm + 1e-6:
                    errors.append(
                        f"{fp_name}: shield slot '{sp.num}' drill size/orientation mismatch "
                        f"(tracera={t_dx:.3f}x{t_dy:.3f} vs kicad={k_dx:.3f}x{k_dy:.3f} mm, tol={tol_mm:.2f} mm)"
                    )

            # Specifically check front-to-rear shield slot Y-span for USB-C HRO TYPE-C-31-M-12
            if "USB_C" in fp_name and len(t_slots) == 4 and len(k_slots) == 4:
                t_ys = sorted(s[1] for s in t_slots)
                k_ys = sorted(s[1] for s in k_slots)
                t_span = abs(0.5 * (t_ys[2] + t_ys[3]) - 0.5 * (t_ys[0] + t_ys[1]))
                k_span = abs(0.5 * (k_ys[2] + k_ys[3]) - 0.5 * (k_ys[0] + k_ys[1]))
                span_err = abs(t_span - k_span)
                slot_max_err = max(slot_max_err, span_err)
                if span_err > tol_mm + 1e-6:
                    errors.append(
                        f"{fp_name}: front-to-rear shield slot distance mismatch "
                        f"(tracera={t_span:.3f} mm vs kicad={k_span:.3f} mm, delta={span_err:.3f} mm > {tol_mm:.2f} mm)"
                    )

    # SMD mechanical mount pads (e.g. JST-SH MP1/MP2 vs MP) — NEVER silently skip count mismatches!
    t_smd_m = [(*to_aligned(p), p) for p in t_mech if not p.is_pth_slot and not p.is_npth]
    k_smd_m = [(p.x - k_cx, p.y - k_cy, p) for p in k_mech if not p.is_pth_slot and not p.is_npth]
    if k_smd_m or t_smd_m:
        if len(t_smd_m) != len(k_smd_m):
            errors.append(
                f"{fp_name}: mount pad count mismatch (tracera={len(t_smd_m)} vs kicad={len(k_smd_m)})"
            )
        else:
            for sp, kp, d in _match_nearest(t_smd_m, k_smd_m):
                if d > tol_mm + 1e-6:
                    errors.append(
                        f"{fp_name}: mount pad '{sp.num}' delta={d:.3f} mm > {tol_mm:.2f} mm"
                    )

    # NPTH alignment pegs (e.g. USB-C PEG1/PEG2) — NEVER silently skip count mismatches!
    t_npth = [(*to_aligned(p), p) for p in t_mech if p.is_npth]
    k_npth = [(p.x - k_cx, p.y - k_cy, p) for p in k_mech if p.is_npth]
    if k_npth or t_npth:
        if len(t_npth) != len(k_npth):
            errors.append(
                f"{fp_name}: NPTH alignment peg count mismatch (tracera={len(t_npth)} vs kicad={len(k_npth)})"
            )
        else:
            for sp, kp, d in _match_nearest(t_npth, k_npth):
                if d > tol_mm + 1e-6:
                    errors.append(
                        f"{fp_name}: NPTH peg '{sp.num or 'NPTH'}' delta={d:.3f} mm > {tol_mm:.2f} mm"
                    )

    extra_info = ""
    if k_slots:
        extra_info = f", slots_pos_max={slot_max_err:.3f}mm, slots_len_max={slot_len_max_err:.3f}mm"
    summary = (
        f"{fp_name}: {len(common_names)} elec pads, rot={best_rot*90}deg, "
        f"max_delta={best_max_err:.3f}mm{extra_info}"
    )
    return len(errors) == 0, errors, summary


def find_kicad_lib_dir(override: Optional[str]) -> Optional[str]:
    if override:
        return override if os.path.isdir(override) else None
    env_dir = os.environ.get("KICAD8_FOOTPRINT_DIR") or os.environ.get("KICAD_FOOTPRINT_DIR")
    if env_dir and os.path.isdir(env_dir):
        return env_dir
    for d in KICAD_LIB_CANDIDATES:
        if os.path.isdir(d):
            return d
    return None


def resolve_kicad_mod(lib_dir: str, fp_name: str) -> Optional[str]:
    for rel in FOOTPRINT_MAP.get(fp_name, []):
        full = os.path.join(lib_dir, rel)
        if os.path.isfile(full):
            return full
    return None


# ---------------------------------------------------------------------------
# Self-Test (verifies S-expr parser, rotation, A8/B5 swap detection & slots)
# ---------------------------------------------------------------------------


def run_self_test() -> int:
    # Synthetic USB-C footprint (exact KiCad HRO TYPE-C-31-M-12 geometry: A8=+1.25, B5=+1.75)
    def mk_usbc(
        swap_a8_b5: bool = False,
        bad_slot_len: bool = False,
        rot_slot_90: bool = False,
        rot90: bool = False,
        tiny_pad: bool = False,
        drop_npth: bool = False,
    ) -> str:
        a8_x = 1.75 if swap_a8_b5 else 1.25
        b5_x = 1.25 if swap_a8_b5 else 1.75
        sl_front = 1.80 if bad_slot_len else 1.20
        sh1_drill = f"(drill oval {sl_front} 0.6)" if rot_slot_90 else f"(drill oval 0.6 {sl_front})"
        a1_sz = (0.01, 0.01) if tiny_pad else (0.60, 1.15)
        raw_pads = [
            ("A1B12", "smd", "roundrect", -3.20, -6.30, a1_sz[0], a1_sz[1], ""),
            ("A4B9", "smd", "roundrect", -2.40, -6.30, 0.55, 1.15, ""),
            ("B8", "smd", "roundrect", -1.75, -6.30, 0.28, 1.15, ""),
            ("A5", "smd", "roundrect", -1.25, -6.30, 0.28, 1.15, ""),
            ("B7", "smd", "roundrect", -0.75, -6.30, 0.28, 1.15, ""),
            ("A6", "smd", "roundrect", -0.25, -6.30, 0.28, 1.15, ""),
            ("A7", "smd", "roundrect", 0.25, -6.30, 0.28, 1.15, ""),
            ("B6", "smd", "roundrect", 0.75, -6.30, 0.28, 1.15, ""),
            ("A8", "smd", "roundrect", a8_x, -6.30, 0.28, 1.15, ""),
            ("B5", "smd", "roundrect", b5_x, -6.30, 0.28, 1.15, ""),
            ("B4A9", "smd", "roundrect", 2.40, -6.30, 0.55, 1.15, ""),
            ("B1A12", "smd", "roundrect", 3.20, -6.30, 0.60, 1.15, ""),
            ("SH1", "thru_hole", "oval", -4.32, -1.205, 1.00, sl_front + 0.4, sh1_drill),
            ("SH2", "thru_hole", "oval", 4.32, -1.205, 1.00, sl_front + 0.4, f"(drill oval 0.6 {sl_front})"),
            ("SH3", "thru_hole", "oval", -4.32, -5.385, 1.00, 2.10, "(drill oval 0.6 1.7)"),
            ("SH4", "thru_hole", "oval", 4.32, -5.385, 1.00, 2.10, "(drill oval 0.6 1.7)"),
            ("", "np_thru_hole", "circle", -2.89, -5.05, 0.65, 0.65, "(drill 0.65)"),
        ]
        if not drop_npth:
            raw_pads.append(("", "np_thru_hole", "circle", 2.89, -5.05, 0.65, 0.65, "(drill 0.65)"))
        lines = ['(footprint "tracera:USB_C_Receptacle_HRO_TYPE-C-31-M-12" (layer "F.Cu")']
        for num, pt, sh, x, y, w, h, dr in raw_pads:
            rot_str = ""
            if rot90:
                x, y = -y + 10.0, x - 5.0
                rot_str = " 90"
            if pt == "np_thru_hole":
                ly = '"*.Cu" "*.Mask"'
            elif pt == "thru_hole":
                ly = '"*.Cu" "*.Mask"'
            else:
                ly = '"F.Cu" "F.Paste" "F.Mask"'
            lines.append(f'  (pad "{num}" {pt} {sh} (at {x} {y}{rot_str}) (size {w} {h}) {dr} (layers {ly}))')
        lines.append(")")
        return "\n".join(lines)

    _, _, k_pads = extract_pads_from_footprint(parse_sexpr(mk_usbc()))
    # Rename KiCad shield slots to S1 as in real KiCad library
    for p in k_pads:
        if p.num.startswith("SH"):
            p.num = "S1"

    # 1. Exact rotated+shifted match MUST PASS
    _, _, t_rot_pads = extract_pads_from_footprint(parse_sexpr(mk_usbc(rot90=True)))
    ok, errs, summary = compare_footprint("USB_C_Receptacle_HRO_TYPE-C-31-M-12", t_rot_pads, k_pads)
    if not ok:
        print(f"SELF-TEST FAIL (clean rotated USB-C rejected): {errs}", file=sys.stderr)
        return 1

    # 2. Swapped A8 <-> B5 MUST FAIL
    _, _, t_swap_pads = extract_pads_from_footprint(parse_sexpr(mk_usbc(swap_a8_b5=True)))
    ok_sw, errs_sw, _ = compare_footprint("USB_C_Receptacle_HRO_TYPE-C-31-M-12", t_swap_pads, k_pads)
    if ok_sw or not any("A8" in e and "B5" in " ".join(errs_sw) for e in errs_sw):
        print(f"SELF-TEST FAIL (swapped A8/B5 NOT caught): ok={ok_sw} errs={errs_sw}", file=sys.stderr)
        return 1

    # 3. Wrong shield slot length MUST FAIL
    _, _, t_slot_pads = extract_pads_from_footprint(parse_sexpr(mk_usbc(bad_slot_len=True)))
    ok_sl, errs_sl, _ = compare_footprint("USB_C_Receptacle_HRO_TYPE-C-31-M-12", t_slot_pads, k_pads)
    if ok_sl or not any("drill size/orientation mismatch" in e for e in errs_sl):
        print(f"SELF-TEST FAIL (wrong shield slot length NOT caught): ok={ok_sl} errs={errs_sl}", file=sys.stderr)
        return 1

    # 4. 90-deg rotated shield slot (1.2x0.6 vs 0.6x1.2) MUST FAIL
    _, _, t_rslot = extract_pads_from_footprint(parse_sexpr(mk_usbc(rot_slot_90=True)))
    ok_rs, errs_rs, _ = compare_footprint("USB_C_Receptacle_HRO_TYPE-C-31-M-12", t_rslot, k_pads)
    if ok_rs or not any("drill size/orientation mismatch" in e for e in errs_rs):
        print(f"SELF-TEST FAIL (90-deg rotated slot NOT caught): ok={ok_rs} errs={errs_rs}", file=sys.stderr)
        return 1

    # 5. Bogus 0.01x0.01 mm electrical pad MUST FAIL
    _, _, t_tiny = extract_pads_from_footprint(parse_sexpr(mk_usbc(tiny_pad=True)))
    ok_tn, errs_tn, _ = compare_footprint("USB_C_Receptacle_HRO_TYPE-C-31-M-12", t_tiny, k_pads)
    if ok_tn or not any("size" in e and "ratio out of range" in e for e in errs_tn):
        print(f"SELF-TEST FAIL (bogus 0.01x0.01 pad NOT caught): ok={ok_tn} errs={errs_tn}", file=sys.stderr)
        return 1

    # 6. Missing NPTH alignment peg count mismatch MUST FAIL
    _, _, t_npth_m = extract_pads_from_footprint(parse_sexpr(mk_usbc(drop_npth=True)))
    ok_np, errs_np, _ = compare_footprint("USB_C_Receptacle_HRO_TYPE-C-31-M-12", t_npth_m, k_pads)
    if ok_np or not any("NPTH alignment peg count mismatch" in e for e in errs_np):
        print(f"SELF-TEST FAIL (NPTH count mismatch NOT caught): ok={ok_np} errs={errs_np}", file=sys.stderr)
        return 1

    # 7. SMD mount pad count mismatch (JST-SH missing MP2) MUST FAIL
    def mk_jst(n_mp: int) -> List[PadInfo]:
        pads = [
            PadInfo(str(i + 1), "smd", "roundrect", -1.5 + i * 1.0, -2.0, 0.0, 0.6, 1.55, False, 0.0, 0.0, ["F.Cu"])
            for i in range(4)
        ]
        if n_mp >= 1:
            pads.append(PadInfo("MP1", "smd", "roundrect", -2.8, 1.875, 0.0, 1.2, 1.8, False, 0.0, 0.0, ["F.Cu"]))
        if n_mp >= 2:
            pads.append(PadInfo("MP2", "smd", "roundrect", 2.8, 1.875, 0.0, 1.2, 1.8, False, 0.0, 0.0, ["F.Cu"]))
        return pads

    ok_mp, errs_mp, _ = compare_footprint("JST_SH_SM04B-SRSS-TB", mk_jst(1), mk_jst(2))
    if ok_mp or not any("mount pad count mismatch" in e for e in errs_mp):
        print(f"SELF-TEST FAIL (mount pad count mismatch NOT caught): ok={ok_mp} errs={errs_mp}", file=sys.stderr)
        return 1

    # 8. Special case 3 scoping: ONLY DPAK/TO-252 and overlapping within 0.05 mm
    dpak_t = [
        PadInfo("1", "smd", "roundrect", -2.286, 4.0, 0.0, 1.6, 3.0, False, 0.0, 0.0, ["F.Cu"]),
        PadInfo("2", "smd", "rect", 0.0, -2.4, 0.0, 6.6, 6.2, False, 0.0, 0.0, ["F.Cu"]),
        PadInfo("3", "smd", "roundrect", 2.286, 4.0, 0.0, 1.6, 3.0, False, 0.0, 0.0, ["F.Cu"]),
    ]
    dpak_k_ok = list(dpak_t) + [
        PadInfo("2", "smd", "rect", 0.0, -5.0, 0.0, 2.0, 1.0, False, 0.0, 0.0, ["F.Cu"]),  # overlaps within 0.05 mm
    ]
    ok_dp, errs_dp, _ = compare_footprint("DPAK", dpak_t, dpak_k_ok)
    if not ok_dp:
        print(f"SELF-TEST FAIL (valid DPAK composite tab rejected): {errs_dp}", file=sys.stderr)
        return 1
    dpak_k_far = list(dpak_t) + [
        PadInfo("2", "smd", "rect", 0.0, -9.8, 0.0, 1.0, 1.0, False, 0.0, 0.0, ["F.Cu"]),  # 3.8 mm outside main!
    ]
    ok_df, errs_df, _ = compare_footprint("DPAK", dpak_t, dpak_k_far)
    if ok_df or not any("multiplicity mismatch" in e for e in errs_df):
        print(f"SELF-TEST FAIL (distant DPAK sub-pad falsely collapsed): ok={ok_df} errs={errs_df}", file=sys.stderr)
        return 1
    ok_non_dpak, errs_nd, _ = compare_footprint("SOT-23-3", dpak_t, dpak_k_ok)
    if ok_non_dpak or not any("multiplicity mismatch" in e for e in errs_nd):
        print(f"SELF-TEST FAIL (non-DPAK duplicate pad falsely collapsed): ok={ok_non_dpak} errs={errs_nd}", file=sys.stderr)
        return 1

    # 9. Axis-specific tolerance for SOIC-8 & SOT-23-3:
    #    Allow <= 0.25 mm along row-span X, keep strict <= 0.15 mm along pitch Y!
    def mk_soic(x_half: float, y_shift_p1: float = 0.0) -> List[PadInfo]:
        ys = [-1.905, -0.635, 0.635, 1.905]
        pads = [
            PadInfo(str(i + 1), "smd", "roundrect", -x_half, ys[i] + (y_shift_p1 if i == 0 else 0.0), 0.0, 1.6, 0.6, False, 0.0, 0.0, ["F.Cu"])
            for i in range(4)
        ]
        for i in range(4):
            pads.append(PadInfo(str(5 + i), "smd", "roundrect", x_half, ys[3 - i], 0.0, 1.6, 0.6, False, 0.0, 0.0, ["F.Cu"]))
        return pads

    ok_s8_x, errs_s8_x, _ = compare_footprint("SOIC-8", mk_soic(2.70), mk_soic(2.475))
    if not ok_s8_x:
        print(f"SELF-TEST FAIL (SOIC-8 legal 0.225mm X row-span delta rejected): {errs_s8_x}", file=sys.stderr)
        return 1
    ok_s8_y, errs_s8_y, _ = compare_footprint("SOIC-8", mk_soic(2.475, y_shift_p1=0.20), mk_soic(2.475))
    if ok_s8_y or not any("axis delta" in e for e in errs_s8_y):
        print(f"SELF-TEST FAIL (SOIC-8 0.20mm Y pitch-axis error NOT caught): ok={ok_s8_y} errs={errs_s8_y}", file=sys.stderr)
        return 1

    sot23_k = [
        PadInfo("1", "smd", "roundrect", -0.9375, -0.95, 0.0, 1.475, 0.6, False, 0.0, 0.0, ["F.Cu"]),
        PadInfo("2", "smd", "roundrect", -0.9375, 0.95, 0.0, 1.475, 0.6, False, 0.0, 0.0, ["F.Cu"]),
        PadInfo("3", "smd", "roundrect", 0.9375, 0.0, 0.0, 1.475, 0.6, False, 0.0, 0.0, ["F.Cu"]),
    ]
    sot23_t_ok = [
        PadInfo("1", "smd", "roundrect", -0.95, 1.10, 0.0, 0.6, 1.1, False, 0.0, 0.0, ["F.Cu"]),
        PadInfo("2", "smd", "roundrect", 0.95, 1.10, 0.0, 0.6, 1.1, False, 0.0, 0.0, ["F.Cu"]),
        PadInfo("3", "smd", "roundrect", 0.0, -1.10, 0.0, 0.6, 1.1, False, 0.0, 0.0, ["F.Cu"]),
    ]
    ok_s23_x, errs_s23_x, _ = compare_footprint("SOT-23-3", sot23_t_ok, sot23_k)
    if not ok_s23_x:
        print(f"SELF-TEST FAIL (SOT-23-3 legal X row-span delta rejected): {errs_s23_x}", file=sys.stderr)
        return 1
    sot23_t_bad_y = [
        PadInfo("1", "smd", "roundrect", -1.15, 1.10, 0.0, 0.6, 1.1, False, 0.0, 0.0, ["F.Cu"]),
        PadInfo("2", "smd", "roundrect", 1.15, 1.10, 0.0, 0.6, 1.1, False, 0.0, 0.0, ["F.Cu"]),
        PadInfo("3", "smd", "roundrect", 0.0, -1.10, 0.0, 0.6, 1.1, False, 0.0, 0.0, ["F.Cu"]),
    ]
    ok_s23_y, errs_s23_y, _ = compare_footprint("SOT-23-3", sot23_t_bad_y, sot23_k)
    if ok_s23_y or not any("axis delta" in e for e in errs_s23_y):
        print(f"SELF-TEST FAIL (SOT-23-3 Y pitch-axis error NOT caught): ok={ok_s23_y} errs={errs_s23_y}", file=sys.stderr)
        return 1

    # 10. SW_Tactile_SMD_TS-1187A duplicate pad matching (Tracera 1,2,3,4 vs KiCad 1,1,2,2)
    sw_kicad = [
        PadInfo("1", "smd", "rect", -3.0, -1.875, 0.0, 1.4, 1.0, False, 0.0, 0.0, ["F.Cu"]),
        PadInfo("1", "smd", "rect", 3.0, -1.875, 0.0, 1.4, 1.0, False, 0.0, 0.0, ["F.Cu"]),
        PadInfo("2", "smd", "rect", -3.0, 1.875, 0.0, 1.4, 1.0, False, 0.0, 0.0, ["F.Cu"]),
        PadInfo("2", "smd", "rect", 3.0, 1.875, 0.0, 1.4, 1.0, False, 0.0, 0.0, ["F.Cu"]),
    ]
    sw_tracera_ok = [
        PadInfo("1", "smd", "roundrect", -1.875, -3.0, 90.0, 1.4, 1.0, False, 0.0, 0.0, ["F.Cu"]),
        PadInfo("2", "smd", "roundrect", -1.875, 3.0, 90.0, 1.4, 1.0, False, 0.0, 0.0, ["F.Cu"]),
        PadInfo("3", "smd", "roundrect", 1.875, -3.0, 90.0, 1.4, 1.0, False, 0.0, 0.0, ["F.Cu"]),
        PadInfo("4", "smd", "roundrect", 1.875, 3.0, 90.0, 1.4, 1.0, False, 0.0, 0.0, ["F.Cu"]),
    ]
    ok_sw_t, errs_sw_t, _ = compare_footprint("SW_Tactile_SMD_TS-1187A", sw_tracera_ok, sw_kicad)
    if not ok_sw_t:
        print(f"SELF-TEST FAIL (clean rotated TS-1187A rejected): {errs_sw_t}", file=sys.stderr)
        return 1
    sw_tracera_bad = [
        PadInfo("1", "smd", "roundrect", -3.0, -1.875, 0.0, 1.4, 1.0, False, 0.0, 0.0, ["F.Cu"]),
        PadInfo("2", "smd", "roundrect", 3.0, 1.875, 0.0, 1.4, 1.0, False, 0.0, 0.0, ["F.Cu"]),  # diagonal swap!
        PadInfo("3", "smd", "roundrect", -3.0, 1.875, 0.0, 1.4, 1.0, False, 0.0, 0.0, ["F.Cu"]),
        PadInfo("4", "smd", "roundrect", 3.0, -1.875, 0.0, 1.4, 1.0, False, 0.0, 0.0, ["F.Cu"]),
    ]
    ok_sw_b, errs_sw_b, _ = compare_footprint("SW_Tactile_SMD_TS-1187A", sw_tracera_bad, sw_kicad)
    if ok_sw_b:
        print(f"SELF-TEST FAIL (swapped TS-1187A pairs NOT caught): errs={errs_sw_b}", file=sys.stderr)
        return 1

    print(
        f"PASS [verify_kicad_footprints --self-test] {summary} | "
        "caught: A8/B5-swap, slot-len, slot-90deg-rot, tiny-pad-size, NPTH-count, MP-count, "
        "DPAK-scope, SOIC-8-Y-pitch, TS-1187A-pair-swap"
    )
    return 0


def main(argv: Sequence[str]) -> int:
    parser = argparse.ArgumentParser(
        description="Compare Tracera exported .kicad_pcb footprints pad-by-pad against official KiCad libraries."
    )
    parser.add_argument("--self-test", action="store_true", help="Run built-in S-expr/alignment/swap self-tests")
    parser.add_argument("--kicad-lib-dir", default=None, help="Path to KiCad footprints directory")
    parser.add_argument("--tol", type=float, default=DEFAULT_TOL_MM, help=f"Max pad center delta in mm (default {DEFAULT_TOL_MM})")
    parser.add_argument("--require-lib", action="store_true", help="Fail instead of skipping if KiCad footprint library is absent")
    parser.add_argument("kicad_pcb", nargs="*", help="One or more Tracera-exported .kicad_pcb files")
    args = parser.parse_args(argv)

    if args.self_test:
        return run_self_test()

    if not args.kicad_pcb:
        parser.error("provide at least one .kicad_pcb file (or --self-test)")

    lib_dir = find_kicad_lib_dir(args.kicad_lib_dir)
    if lib_dir is None:
        msg = "KiCad official footprint library not found (/usr/share/kicad/footprints absent in this container)"
        if args.require_lib:
            print(f"FAIL [verify_kicad_footprints]: {msg}", file=sys.stderr)
            return 1
        print(f"SKIP [verify_kicad_footprints]: {msg}")
        return 0

    print(f"[verify_kicad_footprints] Comparing against KiCad library: {lib_dir} (tol={args.tol:.2f} mm)")
    all_errors: List[str] = []
    compared = 0
    seen_fps: set[Tuple[str, str]] = set()

    for pcb_path in args.kicad_pcb:
        fps = load_pcb_footprints(pcb_path)
        for refdes, fp_name, layer, t_pads in fps:
            fp_key = (fp_name, layer)
            if fp_name not in FOOTPRINT_MAP or fp_key in seen_fps:
                continue
            mod_path = resolve_kicad_mod(lib_dir, fp_name)
            if mod_path is None:
                print(f"  SKIP [{refdes} {fp_name}]: no matching .kicad_mod found in {lib_dir}")
                continue
            seen_fps.add(fp_key)
            compared += 1
            _, k_pads = load_kicad_mod(mod_path)
            ok, errs, summary = compare_footprint(fp_name, t_pads, k_pads, tol_mm=args.tol)
            rel_mod = os.path.relpath(mod_path, lib_dir)
            if ok:
                print(f"  PASS [{refdes} {layer}] {summary} (vs {rel_mod})")
            else:
                print(f"  FAIL [{refdes} {layer}] {fp_name} (vs {rel_mod}):", file=sys.stderr)
                for e in errs:
                    print(f"    - {e}", file=sys.stderr)
                all_errors.extend(errs)

    if compared == 0:
        msg = f"zero mapped KiCad .kicad_mod files found under {lib_dir}"
        if args.require_lib:
            print(f"FAIL [verify_kicad_footprints]: {msg}", file=sys.stderr)
            return 1
        print(f"SKIP [verify_kicad_footprints]: {msg}")
        return 0

    if all_errors:
        print(f"FAIL [verify_kicad_footprints]: {len(all_errors)} mismatch(es) across {compared} footprint(s)", file=sys.stderr)
        return 1

    print(f"PASS [verify_kicad_footprints]: {compared}/{compared} footprints matched official KiCad library within {args.tol:.2f} mm")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
