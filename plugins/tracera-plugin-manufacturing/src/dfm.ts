/**
 * Industrial DFM / DFA Rule Pack (`drc/check`).
 *
 * Implements 6 deterministic high-signal manufacturing & assembly checks returning
 * violations strictly compatible with `tracera-core/src/ir_json.rs::violation_from_plugin_json`:
 *  1. `dfm.mask_sliver`    — Global inter-component & pad-to-untented-via solder-mask dam check
 *                            with mask-color thresholds (green, blue, red, black, white).
 *  2. `dfm.drill_aspect`   — Board thickness / min through-hole PTH drill aspect ratio
 *                            (> 10:1 error, > 8:1 warning; 1.6/0.20 = 8.0 passes cleanly).
 *  3. `dfm.copper_balance` — Deterministic 0.5 mm grid occupancy bitset comparing symmetric
 *                            copper layers (Top vs Bottom, In1 vs In2 on 4L+, etc.).
 *  4. `dfm.vscore_stress`  — Exact SMD body distance to `outline.vscore_lines`
 *                            (MLCC/crystal <1.0mm error, <1.5mm warning; other SMDs <1.0mm warning).
 *  5. `dfm.tombstone`      — Asymmetric thermal load check on 0402/0603 2-pin passives.
 *  6. `dfm.bom_missing`    — Populated non-DNP SMD parts missing both `lcsc` and `mpn`.
 */

import {
  BoardIrV1,
  ComponentIr,
  LayerName,
  OrientedRoundRect,
  PadIr,
  PluginDrcViolation,
  Pt,
  RectNm,
  bboxGap,
  cmpAscii,
  compRectWorldPoly,
  convexPolyToSegmentDist,
  fmtNmMm,
  getAllVias,
  makeOrientedRoundRect,
  orientedRoundRectCircleDist,
  orientedRoundRectDist,
  pointInPolygon,
  pointToSegmentDistSq,
  sanitizePluginText,
  viaSpansLayer,
} from "./types.ts";

export interface DfmConfig {
  mask_color?: string;
  fab?: string;
}

const MAX_PLUGIN_VIOLATIONS = 256;

type MaskColor = "green" | "black" | "white" | "blue" | "red";

function parseMaskColor(raw: unknown): MaskColor {
  const s = typeof raw === "string" ? raw.trim().toLowerCase() : "green";
  if (s === "black" || s === "white" || s === "blue" || s === "red" || s === "green") {
    return s;
  }
  return "green";
}

function maskColorThresholdsNm(color: MaskColor): { errNm: number; warnNm: number } {
  switch (color) {
    case "black":
    case "white":
      return { errNm: 120_000, warnNm: 150_000 }; // 0.12 / 0.15 mm
    case "blue":
    case "red":
      return { errNm: 100_000, warnNm: 120_000 }; // 0.10 / 0.12 mm
    case "green":
    default:
      return { errNm: 80_000, warnNm: 100_000 }; // 0.08 / 0.10 mm
  }
}

function makeViolation(v: {
  severity: "error" | "warning";
  code: string;
  message: string;
  hint?: string | null;
  layer?: LayerName | null;
  pos?: Pt | null;
  refdes?: string | null;
  pad_id?: string | null;
  net?: string | null;
}): PluginDrcViolation {
  return {
    severity: v.severity,
    code: sanitizePluginText(v.code, 128),
    message: sanitizePluginText(v.message, 256),
    hint: v.hint ? sanitizePluginText(v.hint, 256) : null,
    layer: v.layer ?? null,
    pos: v.pos ? [Math.round(v.pos[0]), Math.round(v.pos[1])] : null,
    refdes: v.refdes ? sanitizePluginText(v.refdes, 64) : null,
    pad_id: v.pad_id ? sanitizePluginText(v.pad_id, 64) : null,
    net: v.net ? sanitizePluginText(v.net, 128) : null,
  };
}

function padOccupiesLayer(comp: ComponentIr, pad: PadIr, layer: LayerName): boolean {
  if (pad.hole_type === "pth") return true;
  if (pad.hole_type === "npth") return false;
  return comp.side === layer;
}

function padMaskRect(pad: PadIr, defaultExpansionNm: number): OrientedRoundRect {
  const exp = pad.mask_expansion_nm ?? defaultExpansionNm;
  const sz = Array.isArray(pad.size) ? pad.size : [0, 0];
  const baseR =
    pad.shape === "rect"
      ? 0
      : pad.shape === "rounded_rect"
        ? (pad.radius_nm ?? 0)
        : Math.floor(Math.min(sz[0], sz[1]) / 2);
  const w = Math.max(0, sz[0] + 2 * exp);
  const h = Math.max(0, sz[1] + 2 * exp);
  const r = Math.max(0, Math.min(baseR + exp, Math.floor(Math.min(w, h) / 2)));
  const wp: Pt = Array.isArray(pad.world_pos) ? pad.world_pos : [0, 0];
  return makeOrientedRoundRect(wp, w, h, r, pad.world_rot_mdeg ?? 0);
}

// ---------------------------------------------------------------------------
// 1. dfm.mask_sliver
// ---------------------------------------------------------------------------

function checkMaskSliver(
  board: BoardIrV1,
  maskColor: MaskColor,
  out: PluginDrcViolation[],
): void {
  if (!board.outline) return;
  const { errNm, warnNm } = maskColorThresholdsNm(maskColor);
  const defaultExp = board.rules?.mask_expansion_nm ?? 50_000;
  const allVias = getAllVias(board);

  interface PadMaskEntry {
    compRef: string;
    padId: string;
    net: string | null;
    mask: OrientedRoundRect;
  }

  for (const layer of ["top", "bottom"] as const) {
    const padMasks: PadMaskEntry[] = [];
    for (const comp of board.components) {
      if ((comp.footprint_name ?? "").toLowerCase().startsWith("fiducial")) continue;
      for (const pad of comp.pads ?? []) {
        if (pad.hole_type === "npth") continue;
        if (!Array.isArray(pad.size) || pad.size[0] <= 0 || pad.size[1] <= 0) continue;
        if (!Array.isArray(pad.world_pos)) continue;
        if (!padOccupiesLayer(comp, pad, layer)) continue;
        padMasks.push({
          compRef: comp.refdes ?? "",
          padId: pad.id ?? "",
          net: pad.net ?? null,
          mask: padMaskRect(pad, defaultExp),
        });
      }
    }

    // Sort deterministically
    padMasks.sort((a, b) => {
      const rc = cmpAscii(a.compRef, b.compRef);
      return rc !== 0 ? rc : cmpAscii(a.padId, b.padId);
    });

    // A. Pad-to-pad solder-mask dam check (global inter-component + stricter-color intra-component)
    for (let i = 0; i < padMasks.length; i++) {
      const a = padMasks[i]!;
      for (let j = i + 1; j < padMasks.length; j++) {
        const b = padMasks[j]!;
        const sameComp = a.compRef === b.compRef;
        // For green mask, core DRC already handles intra-component; focus on inter-component
        // For non-green mask colors (black/white/blue/red), check intra-component too!
        if (sameComp && maskColor === "green") continue;

        if (bboxGap(a.mask.bbox, b.mask.bbox) >= warnNm) continue;

        const dam = Math.round(orientedRoundRectDist(a.mask, b.mask));
        if (dam >= warnNm) continue;

        const sameNet = a.net !== null && a.net !== "" && a.net === b.net;
        // Skip intentionally merged gang-relief on same-net pads
        if (dam <= 0 && sameNet) continue;

        const severity: "error" | "warning" = dam < errNm ? "error" : "warning";
        const thresh = severity === "error" ? errNm : warnNm;
        const mid: Pt = [
          Math.round((a.mask.center[0] + b.mask.center[0]) / 2),
          Math.round((a.mask.center[1] + b.mask.center[1]) / 2),
        ];
        const detail =
          dam <= 0
            ? `merged solder-mask opening (${fmtNmMm(dam, 3)}mm)`
            : `solder-mask dam ${fmtNmMm(dam, 3)}mm < ${fmtNmMm(thresh, 3)}mm (${maskColor} mask)`;
        out.push(
          makeViolation({
            severity,
            code: "dfm.mask_sliver",
            layer,
            pos: mid,
            refdes: a.compRef,
            pad_id: a.padId,
            net: a.net,
            message: `${detail} between ${a.compRef}.${a.padId} and ${b.compRef}.${b.padId}`,
            hint: `Increase pad spacing or reduce mask expansion for ${maskColor} LPI solder mask.`,
          }),
        );
      }
    }

    // B. Pad-to-untented-via solder-mask dam check
    const untentedVias = allVias.filter((v) => {
      if (!Array.isArray(v.pos)) return false;
      const startLayer = v.start_layer ?? "top";
      const endLayer = v.end_layer ?? "bottom";
      const touches =
        v.kind === "through" || startLayer === layer || endLayer === layer;
      if (!touches) return false;
      return layer === "top" ? !v.tented_top : !v.tented_bottom;
    });
    untentedVias.sort((a, b) => (a.pos[0] !== b.pos[0] ? a.pos[0] - b.pos[0] : a.pos[1] - b.pos[1]));

    for (const pm of padMasks) {
      for (const via of untentedVias) {
        const viaMaskR = Math.round((via.outer_dia_nm ?? 0) / 2 + defaultExp);
        const viaBox: RectNm = [
          via.pos[0] - viaMaskR,
          via.pos[1] - viaMaskR,
          via.pos[0] + viaMaskR,
          via.pos[1] + viaMaskR,
        ];
        if (bboxGap(pm.mask.bbox, viaBox) >= warnNm) continue;

        const dam = Math.round(
          orientedRoundRectCircleDist(pm.mask, via.pos[0], via.pos[1], viaMaskR),
        );
        if (dam >= warnNm) continue;

        const sameNet = pm.net !== null && pm.net !== "" && pm.net === via.net;
        // Same-net untented via touching/inside mask opening produces gang opening (no sliver);
        // positive thin sliver (0 < dam < warnNm) OR different-net merged opening (dam <= 0) is a hazard.
        if (dam <= 0 && sameNet) continue;

        const severity: "error" | "warning" = dam < errNm ? "error" : "warning";
        const thresh = severity === "error" ? errNm : warnNm;
        const mid: Pt = [
          Math.round((pm.mask.center[0] + via.pos[0]) / 2),
          Math.round((pm.mask.center[1] + via.pos[1]) / 2),
        ];
        out.push(
          makeViolation({
            severity,
            code: "dfm.mask_sliver",
            layer,
            pos: mid,
            refdes: pm.compRef,
            pad_id: pm.padId,
            net: pm.net ?? (via.net || null),
            message: `solder-mask dam ${fmtNmMm(dam, 3)}mm < ${fmtNmMm(thresh, 3)}mm (${maskColor} mask) between ${pm.compRef}.${pm.padId} and untented via (${fmtNmMm(via.pos[0], 2)},${fmtNmMm(via.pos[1], 2)})`,
            hint: `Tent the via on ${layer} or move via further from pad to eliminate peeling solder-mask sliver.`,
          }),
        );
      }
    }
  }
}

// ---------------------------------------------------------------------------
// 2. dfm.drill_aspect
// ---------------------------------------------------------------------------

function checkDrillAspect(
  board: BoardIrV1,
  fab: string | undefined,
  out: PluginDrcViolation[],
): void {
  const outline = board.outline;
  if (!outline || outline.thickness_nm <= 0) return;
  const thicknessNm = outline.thickness_nm;

  // Group offending through-hole PTH drills by drill diameter
  const offending = new Map<number, { count: number; firstPos: Pt; sampleLabel: string }>();

  const recordThroughDrill = (drillNm: number, pos: Pt, label: string): void => {
    if (drillNm <= 0) return;
    // Exact integer comparison: > 8:1 warning, > 10:1 error (1.6 / 0.20 = 8.0 passes cleanly!)
    if (thicknessNm <= 8 * drillNm) return;
    const prev = offending.get(drillNm);
    if (!prev) {
      offending.set(drillNm, { count: 1, firstPos: pos, sampleLabel: label });
    } else {
      prev.count++;
    }
  };

  for (const comp of board.components) {
    for (const pad of comp.pads ?? []) {
      if (pad.hole_type !== "pth") continue;
      if (!Array.isArray(pad.world_pos)) continue;
      const drillNm =
        (pad.drill_nm ?? 0) > 0
          ? pad.drill_nm
          : Array.isArray(pad.slot_nm)
            ? Math.min(pad.slot_nm[0], pad.slot_nm[1])
            : 0;
      recordThroughDrill(drillNm, pad.world_pos, `${comp.refdes ?? ""}.${pad.id ?? ""}`);
    }
  }

  for (const via of getAllVias(board)) {
    if (via.kind !== "through" || !Array.isArray(via.pos)) continue;
    recordThroughDrill(via.drill_nm ?? 0, via.pos, `via(${via.net || "unnetted"})`);
  }

  const sortedDrills = Array.from(offending.keys()).sort((a, b) => a - b);
  for (const drillNm of sortedDrills) {
    const info = offending.get(drillNm)!;
    const isError = thicknessNm > 10 * drillNm;
    const ratio = (thicknessNm / drillNm).toFixed(2);
    const fabNote = fab ? ` (${fab.toUpperCase()})` : "";
    out.push(
      makeViolation({
        severity: isError ? "error" : "warning",
        code: "dfm.drill_aspect",
        layer: null,
        pos: info.firstPos,
        message: `PTH drill aspect ratio ${ratio}:1 (${fmtNmMm(thicknessNm, 2)}mm board / ${fmtNmMm(drillNm, 3)}mm drill, ${info.count} hole(s) e.g. ${info.sampleLabel}) exceeds ${isError ? "10:1" : "8:1"}${fabNote}`,
        hint: `Increase through-hole drill >= ${fmtNmMm(Math.ceil(thicknessNm / 8), 3)}mm or reduce board thickness for reliable copper barrel plating.`,
      }),
    );
  }
}

// ---------------------------------------------------------------------------
// 3. dfm.copper_balance
// ---------------------------------------------------------------------------

function checkCopperBalance(board: BoardIrV1, out: PluginDrcViolation[]): void {
  const outline = board.outline;
  if (!outline || outline.width_nm <= 0 || outline.height_nm <= 0) return;

  const STEP_NM = 500_000; // 0.5 mm deterministic grid
  let minX = 0;
  let minY = 0;
  let maxX = outline.width_nm;
  let maxY = outline.height_nm;
  const outerOutline = Array.isArray(outline.outer) ? outline.outer : [];
  if (outerOutline.length >= 3) {
    minX = Number.POSITIVE_INFINITY;
    minY = Number.POSITIVE_INFINITY;
    maxX = Number.NEGATIVE_INFINITY;
    maxY = Number.NEGATIVE_INFINITY;
    for (const p of outerOutline) {
      if (p[0] < minX) minX = p[0];
      if (p[1] < minY) minY = p[1];
      if (p[0] > maxX) maxX = p[0];
      if (p[1] > maxY) maxY = p[1];
    }
  }
  const spanX = Math.max(STEP_NM, maxX - minX);
  const spanY = Math.max(STEP_NM, maxY - minY);
  const cols = Math.max(1, Math.min(1000, Math.ceil(spanX / STEP_NM)));
  const rows = Math.max(1, Math.min(1000, Math.ceil(spanY / STEP_NM)));
  const stepX = spanX / cols;
  const stepY = spanY / rows;
  const minHalfStep = Math.max(stepX, stepY) * 0.25;
  const totalGrid = cols * rows;
  const byteLen = Math.ceil(totalGrid / 8);

  const setBit = (buf: Uint8Array, idx: number): void => {
    buf[idx >> 3]! |= 1 << (idx & 7);
  };
  const getBit = (buf: Uint8Array, idx: number): boolean => {
    return (buf[idx >> 3]! & (1 << (idx & 7))) !== 0;
  };

  // Board mask bitset (cells inside outer profile & outside cutouts)
  const boardMask = new Uint8Array(byteLen);
  let boardCells = 0;
  const hasPolyOuter = outerOutline.length >= 3;
  const cutouts = Array.isArray(outline.cutouts) ? outline.cutouts : [];
  for (let r = 0; r < rows; r++) {
    const cy = minY + (r + 0.5) * stepY;
    for (let c = 0; c < cols; c++) {
      const cx = minX + (c + 0.5) * stepX;
      if (hasPolyOuter && !pointInPolygon(cx, cy, outerOutline)) continue;
      let inCutout = false;
      for (const co of cutouts) {
        if (Array.isArray(co) && co.length >= 3 && pointInPolygon(cx, cy, co)) {
          inCutout = true;
          break;
        }
      }
      if (inCutout) continue;
      setBit(boardMask, r * cols + c);
      boardCells++;
    }
  }
  if (boardCells === 0) return;

  const lc = Math.max(2, Math.min(8, outline.layer_count));
  const pairs: [LayerName, LayerName][] = [["top", "bottom"]];
  if (lc >= 4) {
    const innerCount = lc - 2;
    for (let k = 0; k < Math.floor(innerCount / 2); k++) {
      const la = `in${k + 1}` as LayerName;
      const lb = `in${innerCount - k}` as LayerName;
      pairs.push([la, lb]);
    }
  }

  const neededLayers = new Set<LayerName>();
  for (const [a, b] of pairs) {
    neededLayers.add(a);
    neededLayers.add(b);
  }

  const layerBits = new Map<LayerName, Uint8Array>();
  for (const l of neededLayers) {
    layerBits.set(l, new Uint8Array(byteLen));
  }

  const markPoly = (
    buf: Uint8Array,
    outer: Pt[],
    holes: Pt[][],
  ): void => {
    if (outer.length < 3) return;
    let pMinX = Number.POSITIVE_INFINITY;
    let pMinY = Number.POSITIVE_INFINITY;
    let pMaxX = Number.NEGATIVE_INFINITY;
    let pMaxY = Number.NEGATIVE_INFINITY;
    for (const p of outer) {
      if (p[0] < pMinX) pMinX = p[0];
      if (p[1] < pMinY) pMinY = p[1];
      if (p[0] > pMaxX) pMaxX = p[0];
      if (p[1] > pMaxY) pMaxY = p[1];
    }
    const c0 = Math.max(0, Math.floor((pMinX - minX) / stepX));
    const c1 = Math.min(cols - 1, Math.floor((pMaxX - minX) / stepX));
    const r0 = Math.max(0, Math.floor((pMinY - minY) / stepY));
    const r1 = Math.min(rows - 1, Math.floor((pMaxY - minY) / stepY));
    for (let r = r0; r <= r1; r++) {
      const cy = minY + (r + 0.5) * stepY;
      const rowOff = r * cols;
      for (let c = c0; c <= c1; c++) {
        const idx = rowOff + c;
        if (!getBit(boardMask, idx) || getBit(buf, idx)) continue;
        const cx = minX + (c + 0.5) * stepX;
        if (!pointInPolygon(cx, cy, outer)) continue;
        let inHole = false;
        for (const h of holes) {
          if (h.length >= 3 && pointInPolygon(cx, cy, h)) {
            inHole = true;
            break;
          }
        }
        if (!inHole) setBit(buf, idx);
      }
    }
  };

  const markSegment = (buf: Uint8Array, a: Pt, b: Pt, widthNm: number): void => {
    const halfW = Math.max(widthNm / 2, minHalfStep);
    const halfWSq = halfW * halfW;
    const sMinX = Math.min(a[0], b[0]) - halfW;
    const sMaxX = Math.max(a[0], b[0]) + halfW;
    const sMinY = Math.min(a[1], b[1]) - halfW;
    const sMaxY = Math.max(a[1], b[1]) + halfW;
    const c0 = Math.max(0, Math.floor((sMinX - minX) / stepX));
    const c1 = Math.min(cols - 1, Math.floor((sMaxX - minX) / stepX));
    const r0 = Math.max(0, Math.floor((sMinY - minY) / stepY));
    const r1 = Math.min(rows - 1, Math.floor((sMaxY - minY) / stepY));
    for (let r = r0; r <= r1; r++) {
      const cy = minY + (r + 0.5) * stepY;
      const rowOff = r * cols;
      for (let c = c0; c <= c1; c++) {
        const idx = rowOff + c;
        if (!getBit(boardMask, idx) || getBit(buf, idx)) continue;
        const cx = minX + (c + 0.5) * stepX;
        if (pointToSegmentDistSq(cx, cy, a, b) <= halfWSq) {
          setBit(buf, idx);
        }
      }
    }
  };

  const markCircle = (buf: Uint8Array, center: Pt, radiusNm: number): void => {
    const effR = Math.max(radiusNm, minHalfStep);
    const rSq = effR * effR;
    const c0 = Math.max(0, Math.floor((center[0] - effR - minX) / stepX));
    const c1 = Math.min(cols - 1, Math.floor((center[0] + effR - minX) / stepX));
    const r0 = Math.max(0, Math.floor((center[1] - effR - minY) / stepY));
    const r1 = Math.min(rows - 1, Math.floor((center[1] + effR - minY) / stepY));
    for (let r = r0; r <= r1; r++) {
      const cy = minY + (r + 0.5) * stepY;
      const dy = cy - center[1];
      const rowOff = r * cols;
      for (let c = c0; c <= c1; c++) {
        const idx = rowOff + c;
        if (!getBit(boardMask, idx) || getBit(buf, idx)) continue;
        const dx = minX + (c + 0.5) * stepX - center[0];
        if (dx * dx + dy * dy <= rSq) setBit(buf, idx);
      }
    }
  };

  // Rasterize pours + spokes
  for (const pour of board.pours) {
    const buf = layerBits.get(pour.layer);
    if (buf) {
      for (const sh of pour.shapes ?? []) {
        if (Array.isArray(sh.outer)) {
          markPoly(buf, sh.outer, Array.isArray(sh.holes) ? sh.holes : []);
        }
      }
    }
    for (const sp of pour.spokes ?? []) {
      const sbuf = layerBits.get(sp.layer);
      if (sbuf && Array.isArray(sp.a) && Array.isArray(sp.b)) markSegment(sbuf, sp.a, sp.b, sp.width_nm ?? 0);
    }
  }

  // Rasterize tracks
  for (const tr of board.tracks) {
    const buf = layerBits.get(tr.layer);
    if (buf && Array.isArray(tr.a) && Array.isArray(tr.b)) markSegment(buf, tr.a, tr.b, tr.width_nm ?? 0);
  }

  // Rasterize teardrops
  for (const td of board.teardrops) {
    const buf = layerBits.get(td.layer);
    if (buf && Array.isArray(td.poly)) markPoly(buf, td.poly, []);
  }

  // Rasterize component pads
  for (const comp of board.components) {
    for (const pad of comp.pads ?? []) {
      if (pad.hole_type === "npth" || !Array.isArray(pad.size) || !Array.isArray(pad.world_pos) || pad.size[0] <= 0 || pad.size[1] <= 0) continue;
      const rect = makeOrientedRoundRect(pad.world_pos, pad.size[0], pad.size[1], 0, pad.world_rot_mdeg ?? 0);
      const targetLayers: LayerName[] =
        pad.hole_type === "pth" ? Array.from(neededLayers) : [comp.side ?? "top"];
      for (const layer of targetLayers) {
        const buf = layerBits.get(layer);
        if (!buf) continue;
        if (pad.shape === "circle") {
          markCircle(buf, pad.world_pos, Math.min(pad.size[0], pad.size[1]) / 2);
        } else if (rect.core_poly.length >= 3) {
          markPoly(buf, rect.core_poly, []);
        } else {
          markCircle(buf, pad.world_pos, Math.max(pad.size[0], pad.size[1]) / 2);
        }
      }
    }
  }

  // Rasterize vias (`all_vias`)
  for (const via of getAllVias(board)) {
    if (!Array.isArray(via.pos)) continue;
    const rad = (via.outer_dia_nm ?? 0) / 2;
    for (const [layer, buf] of layerBits) {
      if (viaSpansLayer(via, layer, lc)) {
        markCircle(buf, via.pos, rad);
      }
    }
  }

  // Compute fill percentage per layer
  const fillPct = new Map<LayerName, number>();
  for (const [layer, buf] of layerBits) {
    let filled = 0;
    for (let i = 0; i < totalGrid; i++) {
      if (getBit(buf, i)) filled++;
    }
    fillPct.set(layer, (filled * 100) / boardCells);
  }

  const centerPos: Pt = [Math.round((minX + maxX) / 2), Math.round((minY + maxY) / 2)];
  for (const [la, lb] of pairs) {
    const pctA = fillPct.get(la) ?? 0;
    const pctB = fillPct.get(lb) ?? 0;
    const delta = Math.abs(pctA - pctB);
    const maxPct = Math.max(pctA, pctB);
    if (delta > 25.0 && maxPct > 35.0) {
      const heavier = pctA >= pctB ? la : lb;
      const lighter = pctA >= pctB ? lb : la;
      out.push(
        makeViolation({
          severity: "warning",
          code: "dfm.copper_balance",
          layer: lighter,
          pos: centerPos,
          message: `copper imbalance ${delta.toFixed(1)}% between ${la} (${pctA.toFixed(1)}%) and ${lb} (${pctB.toFixed(1)}%) exceeds 25% warp limit`,
          hint: `Add balanced copper pour or thieving pattern on ${lighter} to match ${heavier} and prevent reflow bow/twist.`,
        }),
      );
    }
  }
}

// ---------------------------------------------------------------------------
// 4. dfm.vscore_stress
// ---------------------------------------------------------------------------

function isFlexSensitiveMlccOrCrystal(comp: ComponentIr): boolean {
  const ref = comp.refdes ?? "";
  const stem = ref.includes("_")
    ? ref.slice(ref.lastIndexOf("_") + 1)
    : ref;
  const fpLower = (comp.footprint_name ?? "").toLowerCase();
  const valLower = (comp.value ?? "").toLowerCase();

  // Exclude electrolytic / aluminum / tantalum polarized caps from ceramic MLCC flex-crack class
  const isElectrolytic =
    fpLower.includes("elec") ||
    fpLower.includes("radial") ||
    fpLower.includes("tant") ||
    valLower.includes("electrolytic") ||
    valLower.includes("tantalum");

  if (!isElectrolytic && /^C\d/i.test(stem)) {
    return true;
  }
  if (/^(?:Y|X|XTAL|OSC)\d/i.test(stem)) {
    return true;
  }
  if (
    fpLower.includes("xtal") ||
    fpLower.includes("crystal") ||
    fpLower.includes("osc") ||
    fpLower.includes("mlcc") ||
    valLower.includes("crystal") ||
    valLower.includes("mhz") ||
    valLower.includes("khz")
  ) {
    return true;
  }
  return false;
}

function checkVscoreStress(board: BoardIrV1, out: PluginDrcViolation[]): void {
  const outline = board.outline;
  if (!outline || !Array.isArray(outline.vscore_lines) || outline.vscore_lines.length === 0) return;

  const MLCC_ERR_NM = 1_000_000; // 1.0 mm
  const MLCC_WARN_NM = 1_500_000; // 1.5 mm
  const SMD_WARN_NM = 1_000_000; // 1.0 mm

  for (const comp of board.components) {
    if (comp.mount_type !== "smd" || comp.dnp || comp.allow_edge_overhang) continue;
    const bodyPoly = compRectWorldPoly(comp, comp.body);

    let minDistNm = Number.POSITIVE_INFINITY;
    for (const [a, b] of outline.vscore_lines) {
      const d = convexPolyToSegmentDist(bodyPoly, a, b);
      if (d < minDistNm) minDistNm = d;
    }
    if (!Number.isFinite(minDistNm)) continue;
    const distNm = Math.round(minDistNm);

    const sensitive = isFlexSensitiveMlccOrCrystal(comp);
    if (sensitive) {
      if (distNm < MLCC_ERR_NM) {
        out.push(
          makeViolation({
            severity: "error",
            code: "dfm.vscore_stress",
            layer: comp.side,
            pos: comp.pos,
            refdes: comp.refdes,
            message: `flex-sensitive MLCC/crystal ${comp.refdes} body is ${fmtNmMm(distNm, 3)}mm from V-score line (< 1.000mm fracture risk)`,
            hint: `Move ${comp.refdes} >= 1.5mm away from V-score line or orient body parallel to depanelization groove.`,
          }),
        );
      } else if (distNm < MLCC_WARN_NM) {
        out.push(
          makeViolation({
            severity: "warning",
            code: "dfm.vscore_stress",
            layer: comp.side,
            pos: comp.pos,
            refdes: comp.refdes,
            message: `flex-sensitive MLCC/crystal ${comp.refdes} body is ${fmtNmMm(distNm, 3)}mm from V-score line (< 1.500mm recommended keepout)`,
            hint: `Keep ceramic capacitors and crystals >= 1.5mm from V-score grooves to prevent flex cracking.`,
          }),
        );
      }
    } else if (distNm < SMD_WARN_NM) {
      out.push(
        makeViolation({
          severity: "warning",
          code: "dfm.vscore_stress",
          layer: comp.side,
          pos: comp.pos,
          refdes: comp.refdes,
          message: `SMD component ${comp.refdes} body is ${fmtNmMm(distNm, 3)}mm from V-score line (< 1.000mm depanelization clearance)`,
          hint: `Move ${comp.refdes} >= 1.0mm from V-score line to avoid blade/shear damage during depanelization.`,
        }),
      );
    }
  }
}

// ---------------------------------------------------------------------------
// 5. dfm.tombstone
// ---------------------------------------------------------------------------

function isSmallPassive0402Or0603(comp: ComponentIr): boolean {
  if (comp.mount_type !== "smd" || comp.dnp) return false;
  const pads = Array.isArray(comp.pads) ? comp.pads : [];
  const smdPads = pads.filter((p) => (p.hole_type ?? "none") === "none");
  if (smdPads.length !== 2 || pads.length !== 2) return false;
  return /(?:^|[^0-9])(0402|0603)(?:$|[^0-9])/.test(comp.footprint_name ?? "");
}

interface PadThermalLoad {
  directPour: boolean;
  trackWidthSumNm: number;
  maxTrackWidthNm: number;
  spokeWidthSumNm: number;
}

function measurePadThermalLoad(
  board: BoardIrV1,
  comp: ComponentIr,
  pad: PadIr,
): PadThermalLoad {
  const layer = comp.side ?? "top";
  const padNet = pad.net;
  const wp: Pt = Array.isArray(pad.world_pos) ? pad.world_pos : [0, 0];
  const sz = Array.isArray(pad.size) ? pad.size : [0, 0];
  const padRect = makeOrientedRoundRect(
    wp,
    sz[0] ?? 0,
    sz[1] ?? 0,
    pad.shape === "circle" ? Math.min(sz[0] ?? 0, sz[1] ?? 0) / 2 : (pad.radius_nm ?? 0),
    pad.world_rot_mdeg ?? 0,
  );

  let directPour = false;
  let spokeWidthSumNm = 0;

  if (padNet) {
    // Check materialized pours on comp.side matching padNet
    for (const pour of board.pours) {
      if (pour.layer !== layer || pour.net !== padNet) continue;
      for (const sh of pour.shapes ?? []) {
        if (!Array.isArray(sh.outer) || sh.outer.length < 3) continue;
        if (pointInPolygon(wp[0], wp[1], sh.outer)) {
          let insideHole = false;
          for (const hole of sh.holes ?? []) {
            if (Array.isArray(hole) && hole.length >= 3 && pointInPolygon(wp[0], wp[1], hole)) {
              insideHole = true;
              break;
            }
          }
          if (!insideHole) {
            directPour = true;
          }
        }
      }
      for (const sp of pour.spokes ?? []) {
        if (sp.layer !== layer || sp.net !== padNet || !Array.isArray(sp.a) || !Array.isArray(sp.b)) continue;
        const da = orientedRoundRectCircleDist(padRect, sp.a[0], sp.a[1], (sp.width_nm ?? 0) / 2 + 20_000);
        const db = orientedRoundRectCircleDist(padRect, sp.b[0], sp.b[1], (sp.width_nm ?? 0) / 2 + 20_000);
        if (da <= 0 || db <= 0) {
          spokeWidthSumNm += sp.width_nm ?? 0;
        }
      }
    }

    // Also inspect non-thermal plane_intent on comp.side if pours weren't materialized yet
    if (!directPour && board.pours.length === 0) {
      for (const pi of board.plane_intents) {
        if (pi.layer !== layer || pi.net !== padNet) continue;
        if (!pi.thermal || !pad.thermal_relief) {
          const b = pi.bounds;
          const insideBounds =
            !b ||
            (wp[0] >= b[0] &&
              wp[0] <= b[2] &&
              wp[1] >= b[1] &&
              wp[1] <= b[3]);
          if (insideBounds) directPour = true;
        }
      }
    }
  }

  // Deduplicate track width by exit octant (8 directions around the pad, taking max track width
  // per octant) so collinear/internal sub-segments of a single trace never multiply its width.
  const octantMax = new Int32Array(8);
  let maxTrackWidthNm = 0;
  let internalMaxWidthNm = 0;
  if (padNet) {
    const px = wp[0];
    const py = wp[1];
    for (const tr of board.tracks) {
      if (tr.layer !== layer || tr.net !== padNet || !Array.isArray(tr.a) || !Array.isArray(tr.b)) continue;
      const touchR = tr.width_nm / 2 + 20_000;
      const da = orientedRoundRectCircleDist(padRect, tr.a[0], tr.a[1], touchR);
      const db = orientedRoundRectCircleDist(padRect, tr.b[0], tr.b[1], touchR);
      if (da > 0 && db > 0) continue;

      if (tr.width_nm > maxTrackWidthNm) maxTrackWidthNm = tr.width_nm;

      const aInside = orientedRoundRectCircleDist(padRect, tr.a[0], tr.a[1], 0) <= 0;
      const bInside = orientedRoundRectCircleDist(padRect, tr.b[0], tr.b[1], 0) <= 0;
      if (aInside && bInside) {
        if (tr.width_nm > internalMaxWidthNm) internalMaxWidthNm = tr.width_nm;
        continue;
      }

      let ex: number;
      let ey: number;
      if (aInside && !bInside) {
        ex = tr.b[0];
        ey = tr.b[1];
      } else if (bInside && !aInside) {
        ex = tr.a[0];
        ey = tr.a[1];
      } else {
        const distA2 = (tr.a[0] - px) ** 2 + (tr.a[1] - py) ** 2;
        const distB2 = (tr.b[0] - px) ** 2 + (tr.b[1] - py) ** 2;
        if (distB2 >= distA2) {
          ex = tr.b[0];
          ey = tr.b[1];
        } else {
          ex = tr.a[0];
          ey = tr.a[1];
        }
      }

      const dx = ex - px;
      const dy = ey - py;
      if (dx === 0 && dy === 0) {
        if (tr.width_nm > internalMaxWidthNm) internalMaxWidthNm = tr.width_nm;
        continue;
      }
      const octant = ((Math.round((Math.atan2(dy, dx) * 4) / Math.PI) % 8) + 8) % 8;
      if (tr.width_nm > octantMax[octant]!) {
        octantMax[octant] = tr.width_nm;
      }
    }
  }

  let trackWidthSumNm = 0;
  for (let i = 0; i < 8; i++) {
    trackWidthSumNm += octantMax[i]!;
  }
  if (trackWidthSumNm === 0 && internalMaxWidthNm > 0) {
    trackWidthSumNm = internalMaxWidthNm;
  }

  return { directPour, trackWidthSumNm, maxTrackWidthNm, spokeWidthSumNm };
}

function checkTombstone(board: BoardIrV1, out: PluginDrcViolation[]): void {
  const WIDE_TRACK_NM = 500_000; // 0.50 mm wide power/flood track
  const THIN_TRACK_NM = 250_000; // 0.25 mm standard signal track

  for (const comp of board.components) {
    if (!isSmallPassive0402Or0603(comp)) continue;
    const p0 = comp.pads[0]!;
    const p1 = comp.pads[1]!;
    const l0 = measurePadThermalLoad(board, comp, p0);
    const l1 = measurePadThermalLoad(board, comp, p1);

    // Case 1: One pad directly flooded into a solid copper pour without thermal relief,
    // while the other pad is NOT directly poured.
    if (l0.directPour !== l1.directPour) {
      const heavyPad = l0.directPour ? p0 : p1;
      const lightPad = l0.directPour ? p1 : p0;
      const lightLoad = l0.directPour ? l1 : l0;
      const lightWidth = lightLoad.trackWidthSumNm + lightLoad.spokeWidthSumNm;
      const lightDesc =
        lightWidth > 0 ? `${fmtNmMm(lightWidth, 3)}mm trace` : "thin/isolated connection";
      out.push(
        makeViolation({
          severity: "warning",
          code: "dfm.tombstone",
          layer: comp.side,
          pos: comp.pos,
          refdes: comp.refdes,
          pad_id: heavyPad.id,
          net: heavyPad.net,
          message: `tombstoning risk on ${comp.refdes} (${comp.footprint_name}): pad ${heavyPad.id} is directly poured to solid copper while pad ${lightPad.id} has ${lightDesc}`,
          hint: `Enable thermal relief spokes on ${comp.refdes}.${heavyPad.id} or use symmetric neck-down trace entry.`,
        }),
      );
      continue;
    }

    // Case 2: Both pads not directly poured, but strong copper-width asymmetry (e.g. >= 0.50 mm vs <= 0.25 mm and >= 2.5x ratio)
    if (!l0.directPour && !l1.directPour) {
      const w0 = l0.trackWidthSumNm + l0.spokeWidthSumNm;
      const w1 = l1.trackWidthSumNm + l1.spokeWidthSumNm;
      const high = Math.max(w0, w1);
      const low = Math.min(w0, w1);
      if (high >= WIDE_TRACK_NM && low > 0 && low <= THIN_TRACK_NM && high * 10 >= low * 25) {
        const heavyPad = w0 >= w1 ? p0 : p1;
        const lightPad = w0 >= w1 ? p1 : p0;
        out.push(
          makeViolation({
            severity: "warning",
            code: "dfm.tombstone",
            layer: comp.side,
            pos: comp.pos,
            refdes: comp.refdes,
            pad_id: heavyPad.id,
            net: heavyPad.net,
            message: `tombstoning risk on ${comp.refdes} (${comp.footprint_name}): asymmetric pad copper width (pad ${heavyPad.id} ${fmtNmMm(high, 3)}mm vs pad ${lightPad.id} ${fmtNmMm(low, 3)}mm)`,
            hint: `Neck down the ${fmtNmMm(high, 3)}mm entry track on ${comp.refdes}.${heavyPad.id} before the pad to balance reflow thermal mass.`,
          }),
        );
      }
    }
  }
}

// ---------------------------------------------------------------------------
// 6. dfm.bom_missing
// ---------------------------------------------------------------------------

function checkBomMissing(board: BoardIrV1, out: PluginDrcViolation[]): void {
  for (const comp of board.components) {
    if (comp.mount_type !== "smd" || comp.dnp) continue;
    const fp = comp.footprint_name ?? "";
    if (fp.toLowerCase().startsWith("fiducial")) continue;
    const hasLcsc = typeof comp.lcsc === "string" && comp.lcsc.trim().length > 0;
    const hasMpn = typeof comp.mpn === "string" && comp.mpn.trim().length > 0;
    if (!hasLcsc && !hasMpn) {
      out.push(
        makeViolation({
          severity: "warning",
          code: "dfm.bom_missing",
          layer: comp.side,
          pos: comp.pos,
          refdes: comp.refdes ?? "",
          message: `populated SMD component ${comp.refdes ?? ""} (${fp}) is missing both LCSC and MPN part numbers`,
          hint: `Specify lcsc="C..." or mpn="..." on ${comp.refdes ?? ""} (or set dnp=true) for turnkey PCBA ordering.`,
        }),
      );
    }
  }
}

// ---------------------------------------------------------------------------
// Public Runner
// ---------------------------------------------------------------------------

export function runDfmChecks(board: BoardIrV1, config: DfmConfig = {}): PluginDrcViolation[] {
  const maskColor = parseMaskColor(config.mask_color);
  const fab = typeof config.fab === "string" ? config.fab.trim().toLowerCase() : undefined;

  const violations: PluginDrcViolation[] = [];
  checkMaskSliver(board, maskColor, violations);
  checkDrillAspect(board, fab, violations);
  checkCopperBalance(board, violations);
  checkVscoreStress(board, violations);
  checkTombstone(board, violations);
  checkBomMissing(board, violations);

  // Deterministic sort & dedup
  violations.sort((a, b) => {
    const cc = cmpAscii(a.code, b.code);
    if (cc !== 0) return cc;
    const sc = (a.severity === "error" ? 0 : 1) - (b.severity === "error" ? 0 : 1);
    if (sc !== 0) return sc;
    const rc = cmpAscii(a.refdes ?? "", b.refdes ?? "");
    if (rc !== 0) return rc;
    const pc = cmpAscii(a.pad_id ?? "", b.pad_id ?? "");
    if (pc !== 0) return pc;
    const lc = cmpAscii(a.layer ?? "", b.layer ?? "");
    if (lc !== 0) return lc;
    const ax = a.pos ? a.pos[0] : 0;
    const bx = b.pos ? b.pos[0] : 0;
    if (ax !== bx) return ax - bx;
    const ay = a.pos ? a.pos[1] : 0;
    const by = b.pos ? b.pos[1] : 0;
    if (ay !== by) return ay - by;
    return cmpAscii(a.message, b.message);
  });

  return violations.slice(0, MAX_PLUGIN_VIOLATIONS);
}
