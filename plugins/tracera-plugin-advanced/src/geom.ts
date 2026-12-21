import type {
  BoardIrV1,
  BoardOutlineIr,
  ComponentIr,
  KeepoutIr,
  LayerName,
  PadIr,
  PtNm,
  RectNm,
  TrackSegmentIr,
  ViaIr,
  ViaKindName,
} from "./types.ts";

export const NM_PER_MM = 1_000_000;
export const NM_PER_UM = 1_000;

export function mmToNm(mm: number): number {
  if (!Number.isFinite(mm)) {
    throw new Error(`Invalid millimeter value: ${mm}`);
  }
  return Math.round(mm * NM_PER_MM);
}

/**
 * Exact, deterministic nm -> mm string formatter (up to 6 decimal places = 1 nm resolution,
 * trailing fractional zeros stripped, "-0" normalized to "0", never scientific notation).
 */
export function fmtMm(nm: number): string {
  if (!Number.isFinite(nm)) {
    throw new Error(`Invalid non-finite nanometer value in fmtMm: ${nm}`);
  }
  const n = Math.round(nm);
  if (!Number.isFinite(n)) {
    throw new Error(`Nanometer value overflow in fmtMm: ${nm}`);
  }
  if (n === 0) return "0";
  const sign = n < 0 ? "-" : "";
  const abs = Math.abs(n);
  const whole = Math.floor(abs / NM_PER_MM);
  const frac = abs % NM_PER_MM;
  if (frac === 0) {
    return `${sign}${whole}`;
  }
  const fracStr = String(frac).padStart(6, "0").replace(/0+$/, "");
  return `${sign}${whole}.${fracStr}`;
}

export function ceilToStep(valueNm: number, stepNm: number): number {
  if (stepNm <= 0) return Math.ceil(valueNm);
  return Math.ceil(valueNm / stepNm) * stepNm;
}

/** Safe `.trc` double-quoted string literal escaping. */
export function quoteTrcStr(s: string): string {
  const clean = s.replace(/\\/g, "\\\\").replace(/"/g, '\\"').replace(/[\r\n\0]/g, "");
  return `"${clean}"`;
}

/** Reject any ASCII control character (`< 0x20`, including `\0`, `\r`, `\n`) or DEL (`0x7f`). */
export function assertNoControlChars(val: string, field: string): void {
  for (let i = 0; i < val.length; i++) {
    const code = val.charCodeAt(i);
    if (code < 0x20 || code === 0x7f) {
      throw new Error(`${field} must not contain control characters or newlines`);
    }
  }
}

/** Strip CR/LF and other control characters for safe single-line `# ...` `.trc` comments. */
export function sanitizeComment(s: string): string {
  return s.replace(/[\x00-\x1f\x7f]+/g, " ");
}

export function normalizeLayerName(raw: string): LayerName | null {
  switch (raw.trim().toLowerCase()) {
    case "top":
    case "f.cu":
    case "front":
      return "top";
    case "bottom":
    case "b.cu":
    case "back":
      return "bottom";
    case "in1":
    case "in1.cu":
      return "in1";
    case "in2":
    case "in2.cu":
      return "in2";
    case "in3":
    case "in3.cu":
      return "in3";
    case "in4":
    case "in4.cu":
      return "in4";
    case "in5":
    case "in5.cu":
      return "in5";
    case "in6":
    case "in6.cu":
      return "in6";
    default:
      return null;
  }
}

export function layerToKicadName(layer: LayerName): string {
  switch (layer) {
    case "top":
      return "F.Cu";
    case "in1":
      return "In1.Cu";
    case "in2":
      return "In2.Cu";
    case "in3":
      return "In3.Cu";
    case "in4":
      return "In4.Cu";
    case "in5":
      return "In5.Cu";
    case "in6":
      return "In6.Cu";
    case "bottom":
      return "B.Cu";
  }
}

/** Compact dense layer index matching `Layer::idx()` in `tracera-core/src/board.rs`. */
export function layerIdx(layer: LayerName): number {
  switch (layer) {
    case "top":
      return 0;
    case "bottom":
      return 1;
    case "in1":
      return 2;
    case "in2":
      return 3;
    case "in3":
      return 4;
    case "in4":
      return 5;
    case "in5":
      return 6;
    case "in6":
      return 7;
  }
}

/** Active layers in physical top-to-bottom stackup order for 2L/4L/6L/8L. */
export function activeLayers(layerCount: number): LayerName[] {
  if (layerCount >= 8) {
    return ["top", "in1", "in2", "in3", "in4", "in5", "in6", "bottom"];
  }
  if (layerCount >= 6) {
    return ["top", "in1", "in2", "in3", "in4", "bottom"];
  }
  if (layerCount >= 4) {
    return ["top", "in1", "in2", "bottom"];
  }
  return ["top", "bottom"];
}

/** Physical 1-based stackup position (`top=1`, `in1..in6=2..7`, `bottom=layerCount`). */
export function layerPhysPos(layer: LayerName, layerCount: number): number {
  const lc = Math.max(2, layerCount);
  switch (layer) {
    case "top":
      return 1;
    case "in1":
      return 2;
    case "in2":
      return 3;
    case "in3":
      return 4;
    case "in4":
      return 5;
    case "in5":
      return 6;
    case "in6":
      return 7;
    case "bottom":
      return lc;
  }
}

export function viaSpansLayer(
  startLayer: LayerName,
  endLayer: LayerName,
  layer: LayerName,
  layerCount: number,
): boolean {
  const active = activeLayers(layerCount);
  if (!active.includes(layer)) return false;
  const p1 = layerPhysPos(startLayer, layerCount);
  const p2 = layerPhysPos(endLayer, layerCount);
  const lo = Math.min(p1, p2);
  const hi = Math.max(p1, p2);
  const p = layerPhysPos(layer, layerCount);
  return p >= lo && p <= hi;
}

export function viaLayersOverlap(
  aStart: LayerName,
  aEnd: LayerName,
  bStart: LayerName,
  bEnd: LayerName,
  layerCount: number,
): boolean {
  const a1 = layerPhysPos(aStart, layerCount);
  const a2 = layerPhysPos(aEnd, layerCount);
  const b1 = layerPhysPos(bStart, layerCount);
  const b2 = layerPhysPos(bEnd, layerCount);
  return Math.max(Math.min(a1, a2), Math.min(b1, b2)) <= Math.min(Math.max(a1, a2), Math.max(b1, b2));
}

/** Half-open dielectric span overlap (`a0 < b1 && b0 < a1`), matching `Via::dielectric_spans_overlap`. */
export function dielectricSpansOverlap(
  aStart: LayerName,
  aEnd: LayerName,
  bStart: LayerName,
  bEnd: LayerName,
  layerCount: number,
): boolean {
  const a1 = layerPhysPos(aStart, layerCount);
  const a2 = layerPhysPos(aEnd, layerCount);
  const b1 = layerPhysPos(bStart, layerCount);
  const b2 = layerPhysPos(bEnd, layerCount);
  const a0 = Math.min(a1, a2);
  const aHi = Math.max(a1, a2);
  const b0 = Math.min(b1, b2);
  const bHi = Math.max(b1, b2);
  return a0 < bHi && b0 < aHi;
}

/**
 * Pure dielectric thickness sum (nm) between copper layers `a` and `b`
 * (excluding copper foil), matching `StackupKind::span_dielectric_nm`.
 */
export function spanDielectricNm(
  outline: BoardOutlineIr,
  a: LayerName,
  b: LayerName,
): number {
  const d = outline.dielectrics;
  if (!d || d.length === 0) {
    return outline.thickness_nm;
  }
  const lc = Math.min(Math.max(outline.layer_count, 2), d.length + 1);
  const pa = Math.min(Math.max(layerPhysPos(a, lc), 1), lc);
  const pb = Math.min(Math.max(layerPhysPos(b, lc), 1), lc);
  const lo = Math.min(Math.min(pa, pb) - 1, d.length);
  const hi = Math.min(Math.max(pa, pb) - 1, d.length);
  let sum = 0;
  for (let i = lo; i < hi; i++) {
    sum += d[i]!.thickness_nm;
  }
  return sum;
}

/**
 * Z-depth from top copper surface (`top = 0`) to `layer` in nm,
 * matching `StackupKind::z_depth_nm` in `crates/tracera-core/src/board.rs`.
 */
export function zDepthNm(outline: BoardOutlineIr, layer: LayerName): number {
  const thick = Math.max(outline.thickness_nm, 200_000);
  if (layer === "top") return 0;
  if (layer === "bottom") return thick;
  const d = outline.dielectrics ?? [];
  const lc = Math.max(outline.layer_count, 2);
  const pos = layerPhysPos(layer, lc);
  if (pos <= 1) return 0;
  if (pos >= lc || d.length < 2) {
    return Math.trunc((thick * Math.max(pos - 1, 1)) / Math.max(lc, 3));
  }
  const copperOz = Math.max(outline.copper_oz || 1, 1);
  const outerCuNm = copperOz * 35_000;
  const innerCuNm = copperOz >= 2 ? 35_000 : 15_200;
  let nomTotal = 2 * outerCuNm + Math.max(lc - 2, 0) * innerCuNm;
  for (const dl of d) {
    nomTotal += dl.thickness_nm;
  }
  const idx = Math.min(pos - 1, d.length);
  let zNom = outerCuNm + Math.max(idx - 1, 0) * innerCuNm;
  for (let i = 0; i < idx; i++) {
    zNom += d[i]!.thickness_nm;
  }
  const scaled = Math.trunc((zNom * thick) / Math.max(nomTotal, 1));
  return Math.min(Math.max(scaled, 1), thick - 1);
}

export function padOccupiesLayer(pad: PadIr, compSide: LayerName, layer: LayerName): boolean {
  if (pad.hole_type === "pth") return true;
  if (pad.hole_type === "npth") return false;
  return compSide === layer;
}

export function keepoutCoversLayer(ko: KeepoutIr, layer: LayerName): boolean {
  const bit = 1 << layerIdx(layer);
  return (ko.layer_mask & bit) !== 0;
}

export function netClearanceNm(board: BoardIrV1, netName: string): number {
  let clr = board.rules.min_clearance_nm;
  for (const n of board.nets) {
    if (n.name === netName && n.class.clearance_nm !== null && n.class.clearance_nm > clr) {
      clr = n.class.clearance_nm;
    }
  }
  return clr;
}

export function pairClearanceNm(board: BoardIrV1, netA: string, netB: string): number {
  return Math.max(
    board.rules.min_clearance_nm,
    netClearanceNm(board, netA),
    netClearanceNm(board, netB),
  );
}

export function netTraceWidthNm(board: BoardIrV1, netName: string): number {
  let w = board.rules.min_trace_nm;
  for (const n of board.nets) {
    if (n.name === netName && n.class.width_nm !== null && n.class.width_nm > 0) {
      w = Math.max(w, n.class.width_nm);
    }
  }
  return w;
}

export function getAllVias(board: BoardIrV1): ViaIr[] {
  if (board.all_vias && board.all_vias.length > 0) {
    return board.all_vias;
  }
  return board.vias;
}

// ---------------------------------------------------------------------------
// 2D Exact/Deterministic Geometric Primitives
// ---------------------------------------------------------------------------

export function distPt(a: PtNm, b: PtNm): number {
  return Math.hypot(b[0] - a[0], b[1] - a[1]);
}

export function pointToSegmentDist(p: PtNm, a: PtNm, b: PtNm): number {
  const vx = b[0] - a[0];
  const vy = b[1] - a[1];
  const wx = p[0] - a[0];
  const wy = p[1] - a[1];
  const len2 = vx * vx + vy * vy;
  if (len2 <= 0) {
    return Math.hypot(wx, wy);
  }
  let t = (wx * vx + wy * vy) / len2;
  if (t < 0) t = 0;
  else if (t > 1) t = 1;
  const cx = a[0] + t * vx;
  const cy = a[1] + t * vy;
  return Math.hypot(p[0] - cx, p[1] - cy);
}

function orient2d(a: PtNm, b: PtNm, c: PtNm): number {
  return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
}

function onSegment(a: PtNm, b: PtNm, p: PtNm): boolean {
  return (
    p[0] >= Math.min(a[0], b[0]) - 1e-6 &&
    p[0] <= Math.max(a[0], b[0]) + 1e-6 &&
    p[1] >= Math.min(a[1], b[1]) - 1e-6 &&
    p[1] <= Math.max(a[1], b[1]) + 1e-6
  );
}

export function segmentsIntersect(a1: PtNm, b1: PtNm, a2: PtNm, b2: PtNm): boolean {
  const o1 = orient2d(a1, b1, a2);
  const o2 = orient2d(a1, b1, b2);
  const o3 = orient2d(a2, b2, a1);
  const o4 = orient2d(a2, b2, b1);

  if (((o1 > 0 && o2 < 0) || (o1 < 0 && o2 > 0)) && ((o3 > 0 && o4 < 0) || (o3 < 0 && o4 > 0))) {
    return true;
  }
  if (Math.abs(o1) < 1e-6 && onSegment(a1, b1, a2)) return true;
  if (Math.abs(o2) < 1e-6 && onSegment(a1, b1, b2)) return true;
  if (Math.abs(o3) < 1e-6 && onSegment(a2, b2, a1)) return true;
  if (Math.abs(o4) < 1e-6 && onSegment(a2, b2, b1)) return true;
  return false;
}

export function segmentToSegmentDist(a1: PtNm, b1: PtNm, a2: PtNm, b2: PtNm): number {
  if (segmentsIntersect(a1, b1, a2, b2)) return 0;
  return Math.min(
    pointToSegmentDist(a1, a2, b2),
    pointToSegmentDist(b1, a2, b2),
    pointToSegmentDist(a2, a1, b1),
    pointToSegmentDist(b2, a1, b1),
  );
}

export function pointInPolygon(p: PtNm, poly: PtNm[]): boolean {
  const n = poly.length;
  if (n < 3) return false;
  let inside = false;
  for (let i = 0, j = n - 1; i < n; j = i++) {
    const a = poly[j]!;
    const b = poly[i]!;
    if (pointToSegmentDist(p, a, b) <= 1) {
      return true;
    }
    const intersects =
      a[1] > p[1] !== b[1] > p[1] &&
      p[0] < ((b[0] - a[0]) * (p[1] - a[1])) / (b[1] - a[1]) + a[0];
    if (intersects) inside = !inside;
  }
  return inside;
}

export function pointToPolygonEdgeDist(p: PtNm, poly: PtNm[]): number {
  const n = poly.length;
  if (n < 2) return Infinity;
  let best = Infinity;
  for (let i = 0; i < n; i++) {
    const a = poly[i]!;
    const b = poly[(i + 1) % n]!;
    const d = pointToSegmentDist(p, a, b);
    if (d < best) best = d;
  }
  return best;
}

export function segmentToPolygonEdgeDist(sa: PtNm, sb: PtNm, poly: PtNm[]): number {
  const n = poly.length;
  if (n < 2) return Infinity;
  let best = Infinity;
  for (let i = 0; i < n; i++) {
    const a = poly[i]!;
    const b = poly[(i + 1) % n]!;
    const d = segmentToSegmentDist(sa, sb, a, b);
    if (d < best) best = d;
  }
  return best;
}

export function pointToRectDist(p: PtNm, r: RectNm): number {
  const dx = Math.max(r[0] - p[0], 0, p[0] - r[2]);
  const dy = Math.max(r[1] - p[1], 0, p[1] - r[3]);
  return Math.hypot(dx, dy);
}

export function segmentToRectDist(a: PtNm, b: PtNm, r: RectNm): number {
  const poly: PtNm[] = [
    [r[0], r[1]],
    [r[2], r[1]],
    [r[2], r[3]],
    [r[0], r[3]],
  ];
  if (pointInPolygon(a, poly) || pointInPolygon(b, poly)) return 0;
  return segmentToPolygonEdgeDist(a, b, poly);
}

/** Distance from world point `p` to an oriented pad (circle, obround, rounded_rect, or rect). */
export function pointToPadDist(p: PtNm, pad: PadIr): number {
  const cx = pad.world_pos[0];
  const cy = pad.world_pos[1];
  const hw = pad.size[0] / 2;
  const hh = pad.size[1] / 2;
  if (pad.shape === "circle" && Math.abs(hw - hh) < 1) {
    return Math.max(0, Math.hypot(p[0] - cx, p[1] - cy) - hw);
  }
  const rad = (-pad.world_rot_mdeg * Math.PI) / 180_000;
  const cos = Math.cos(rad);
  const sin = Math.sin(rad);
  const dx0 = p[0] - cx;
  const dy0 = p[1] - cy;
  const lx = dx0 * cos - dy0 * sin;
  const ly = dx0 * sin + dy0 * cos;

  let r = 0;
  if (pad.shape === "circle" || pad.shape === "obround") {
    r = Math.min(hw, hh);
  } else if (pad.shape === "rounded_rect") {
    r = Math.min(Math.max(pad.radius_nm, 0), Math.min(hw, hh));
  }
  const ihw = Math.max(0, hw - r);
  const ihh = Math.max(0, hh - r);
  const qx = Math.max(Math.abs(lx) - ihw, 0);
  const qy = Math.max(Math.abs(ly) - ihh, 0);
  return Math.max(0, Math.hypot(qx, qy) - r);
}

/** Distance from world segment `(a, b)` to an oriented pad. */
export function segmentToPadDist(a: PtNm, b: PtNm, pad: PadIr): number {
  const cx = pad.world_pos[0];
  const cy = pad.world_pos[1];
  const hw = pad.size[0] / 2;
  const hh = pad.size[1] / 2;
  if (pad.shape === "circle" && Math.abs(hw - hh) < 1) {
    return Math.max(0, pointToSegmentDist([cx, cy], a, b) - hw);
  }
  const rad = (-pad.world_rot_mdeg * Math.PI) / 180_000;
  const cos = Math.cos(rad);
  const sin = Math.sin(rad);
  const toLocal = (pt: PtNm): PtNm => {
    const dx = pt[0] - cx;
    const dy = pt[1] - cy;
    return [dx * cos - dy * sin, dx * sin + dy * cos];
  };
  const la = toLocal(a);
  const lb = toLocal(b);

  let r = 0;
  if (pad.shape === "circle" || pad.shape === "obround") {
    r = Math.min(hw, hh);
  } else if (pad.shape === "rounded_rect") {
    r = Math.min(Math.max(pad.radius_nm, 0), Math.min(hw, hh));
  }
  const ihw = Math.max(0, hw - r);
  const ihh = Math.max(0, hh - r);
  const innerRect: RectNm = [-ihw, -ihh, ihw, ihh];
  const dInner =
    ihw === 0 && ihh === 0
      ? pointToSegmentDist([0, 0], la, lb)
      : segmentToRectDist(la, lb, innerRect);
  return Math.max(0, dInner - r);
}

// ---------------------------------------------------------------------------
// Obstacle & DRC Clearance Checkers
// ---------------------------------------------------------------------------

export interface ViaObstacleCandidate {
  pos: PtNm;
  drill_nm: number;
  outer_dia_nm: number;
  net: string;
  start_layer: LayerName;
  end_layer: LayerName;
  kind: ViaKindName;
}

export interface TrackObstacleCandidate {
  layer: LayerName;
  a: PtNm;
  b: PtNm;
  width_nm: number;
  net: string;
}

export interface ViaClearanceResult {
  ok: boolean;
  reason?: "outline" | "cutout" | "keepout" | "pad" | "track" | "via";
}

const CLEARANCE_MARGIN_NM = 5_000;

export function checkViaClearance(
  board: BoardIrV1,
  cand: ViaObstacleCandidate,
  extraVias: ViaObstacleCandidate[] = [],
  extraTracks: TrackObstacleCandidate[] = [],
  ignorePad?: { refdes: string; padId: string },
): ViaClearanceResult {
  const outline = board.outline;
  if (!outline) {
    return { ok: false, reason: "outline" };
  }
  const lc = outline.layer_count;
  const rules = board.rules;
  const rOd = cand.outer_dia_nm / 2;
  const rDrill = cand.drill_nm / 2;

  // 1. Board outer boundary
  if (!pointInPolygon(cand.pos, outline.outer)) {
    return { ok: false, reason: "outline" };
  }
  const edgeReq = rules.min_copper_to_edge_nm + rOd + CLEARANCE_MARGIN_NM;
  if (pointToPolygonEdgeDist(cand.pos, outline.outer) < edgeReq) {
    return { ok: false, reason: "outline" };
  }

  // 2. Board cutouts
  for (const cut of outline.cutouts) {
    if (pointInPolygon(cand.pos, cut) || pointToPolygonEdgeDist(cand.pos, cut) < edgeReq) {
      return { ok: false, reason: "cutout" };
    }
  }

  // 3. Keepouts
  const layers = activeLayers(lc);
  const spannedLayers = layers.filter((l) =>
    viaSpansLayer(cand.start_layer, cand.end_layer, l, lc),
  );
  for (const ko of board.keepouts ?? []) {
    if (!ko.block_vias && !ko.block_copper) continue;
    const touchesLayer = spannedLayers.some((l) => keepoutCoversLayer(ko, l));
    if (!touchesLayer) continue;
    const dKo =
      ko.shape.kind === "rect"
        ? pointToRectDist(cand.pos, ko.shape.rect)
        : Math.max(0, distPt(cand.pos, ko.shape.center) - ko.shape.radius_nm);
    if (dKo < rOd + CLEARANCE_MARGIN_NM) {
      return { ok: false, reason: "keepout" };
    }
  }

  // 4. Component pads
  for (const comp of board.components) {
    for (const pad of comp.pads) {
      if (ignorePad && comp.refdes === ignorePad.refdes && pad.id === ignorePad.padId) {
        continue;
      }
      if (pad.hole_type === "npth") {
        const holeR = Math.max(pad.drill_nm / 2, Math.min(pad.size[0], pad.size[1]) / 2);
        const req = holeR + rOd + rules.min_npth_to_copper_nm + CLEARANCE_MARGIN_NM;
        if (distPt(cand.pos, pad.world_pos) < req) {
          return { ok: false, reason: "pad" };
        }
        continue;
      }
      const padNet = pad.net ?? "";
      const isForeign = padNet !== cand.net;
      if (!isForeign) continue;

      const clr = pairClearanceNm(board, cand.net, padNet);
      const sharesLayer = spannedLayers.some((l) => padOccupiesLayer(pad, comp.side, l));
      if (sharesLayer) {
        if (pointToPadDist(cand.pos, pad) < rOd + clr + CLEARANCE_MARGIN_NM) {
          return { ok: false, reason: "pad" };
        }
      }
      if (pad.hole_type === "pth" && pad.drill_nm > 0) {
        const dCenter = distPt(cand.pos, pad.world_pos);
        const reqDrill = rDrill + pad.drill_nm / 2 + rules.min_drill_to_drill_diff_nm + CLEARANCE_MARGIN_NM;
        const reqPthCu = rOd + pad.drill_nm / 2 + rules.min_pth_to_copper_nm + CLEARANCE_MARGIN_NM;
        if (dCenter < Math.max(reqDrill, reqPthCu)) {
          return { ok: false, reason: "pad" };
        }
      }
    }
  }

  // 5. Foreign tracks on spanned layers
  const checkTrack = (t: TrackObstacleCandidate): boolean => {
    if (t.net === cand.net) return true;
    if (!viaSpansLayer(cand.start_layer, cand.end_layer, t.layer, lc)) return true;
    const clr = pairClearanceNm(board, cand.net, t.net);
    const req = rOd + t.width_nm / 2 + clr + CLEARANCE_MARGIN_NM;
    return pointToSegmentDist(cand.pos, t.a, t.b) >= req;
  };
  for (const t of board.tracks) {
    if (!checkTrack(t)) return { ok: false, reason: "track" };
  }
  for (const t of extraTracks) {
    if (!checkTrack(t)) return { ok: false, reason: "track" };
  }

  // 6. Existing & newly placed vias
  const checkOtherVia = (v: ViaObstacleCandidate): boolean => {
    const d = distPt(cand.pos, v.pos);
    const sameNet = v.net === cand.net;
    const layersOverlap = viaLayersOverlap(
      cand.start_layer,
      cand.end_layer,
      v.start_layer,
      v.end_layer,
      lc,
    );
    if (!sameNet && layersOverlap) {
      const clr = pairClearanceNm(board, cand.net, v.net);
      if (d < rOd + v.outer_dia_nm / 2 + clr + CLEARANCE_MARGIN_NM) {
        return false;
      }
    }
    const dielOverlap = dielectricSpansOverlap(
      cand.start_layer,
      cand.end_layer,
      v.start_layer,
      v.end_layer,
      lc,
    );
    if (dielOverlap) {
      const bothMicro = cand.kind === "micro" && v.kind === "micro";
      const minD2d = bothMicro
        ? rules.min_microvia_drill_to_drill_nm
        : sameNet
          ? rules.min_drill_to_drill_same_nm
          : rules.min_drill_to_drill_diff_nm;
      if (d < rDrill + v.drill_nm / 2 + minD2d + CLEARANCE_MARGIN_NM) {
        return false;
      }
    }
    if (sameNet && layersOverlap && d < 10_000) {
      return false;
    }
    return true;
  };
  for (const v of getAllVias(board)) {
    if (!checkOtherVia(v)) return { ok: false, reason: "via" };
  }
  for (const v of extraVias) {
    if (!checkOtherVia(v)) return { ok: false, reason: "via" };
  }

  return { ok: true };
}

export function isSegmentClear(
  board: BoardIrV1,
  seg: TrackObstacleCandidate,
  extraVias: ViaObstacleCandidate[] = [],
  extraTracks: TrackObstacleCandidate[] = [],
  options?: {
    ignoreTrackIndices?: Set<number>;
    checkSameNetTracks?: boolean;
    ignoreSameNetEndpoints?: PtNm[];
    marginNm?: number;
  },
): boolean {
  const outline = board.outline;
  if (!outline) return false;
  const lc = outline.layer_count;
  const rules = board.rules;
  const hw = seg.width_nm / 2;
  const margin = options?.marginNm ?? CLEARANCE_MARGIN_NM;
  const edgeReq = rules.min_copper_to_edge_nm + hw + margin;

  const mid: PtNm = [
    Math.round((seg.a[0] + seg.b[0]) / 2),
    Math.round((seg.a[1] + seg.b[1]) / 2),
  ];

  // 1. Outline
  if (
    !pointInPolygon(seg.a, outline.outer) ||
    !pointInPolygon(seg.b, outline.outer) ||
    !pointInPolygon(mid, outline.outer)
  ) {
    return false;
  }
  if (segmentToPolygonEdgeDist(seg.a, seg.b, outline.outer) < edgeReq) {
    return false;
  }

  // 2. Cutouts
  for (const cut of outline.cutouts) {
    if (
      pointInPolygon(seg.a, cut) ||
      pointInPolygon(seg.b, cut) ||
      pointInPolygon(mid, cut) ||
      segmentToPolygonEdgeDist(seg.a, seg.b, cut) < edgeReq
    ) {
      return false;
    }
  }

  // 3. Keepouts
  for (const ko of board.keepouts ?? []) {
    if (!ko.block_copper) continue;
    if (!keepoutCoversLayer(ko, seg.layer)) continue;
    const dKo =
      ko.shape.kind === "rect"
        ? segmentToRectDist(seg.a, seg.b, ko.shape.rect)
        : Math.max(0, pointToSegmentDist(ko.shape.center, seg.a, seg.b) - ko.shape.radius_nm);
    if (dKo < hw + margin) {
      return false;
    }
  }

  // 4. Component pads
  for (const comp of board.components) {
    for (const pad of comp.pads) {
      if (pad.hole_type === "npth") {
        const holeR = Math.max(pad.drill_nm / 2, Math.min(pad.size[0], pad.size[1]) / 2);
        if (
          pointToSegmentDist(pad.world_pos, seg.a, seg.b) <
          holeR + hw + rules.min_npth_to_copper_nm + margin
        ) {
          return false;
        }
        continue;
      }
      const padNet = pad.net ?? "";
      if (padNet === seg.net) continue;

      const clr = pairClearanceNm(board, seg.net, padNet);
      if (padOccupiesLayer(pad, comp.side, seg.layer)) {
        if (segmentToPadDist(seg.a, seg.b, pad) < hw + clr + margin) {
          return false;
        }
      }
      if (pad.hole_type === "pth" && pad.drill_nm > 0) {
        if (
          pointToSegmentDist(pad.world_pos, seg.a, seg.b) <
          hw + pad.drill_nm / 2 + rules.min_pth_to_copper_nm + margin
        ) {
          return false;
        }
      }
    }
  }

  // 5. Tracks
  const ignorePts = options?.ignoreSameNetEndpoints ?? [];
  const checkTrack = (t: TrackObstacleCandidate): boolean => {
    if (t.layer !== seg.layer) return true;
    const sameNet = t.net === seg.net;
    if (sameNet && !options?.checkSameNetTracks) return true;
    if (sameNet && ignorePts.length > 0) {
      const touchesIgnored = ignorePts.some(
        (pt) => distPt(pt, t.a) < 10_000 || distPt(pt, t.b) < 10_000,
      );
      if (touchesIgnored) return true;
    }
    const clr = sameNet
      ? Math.max(netClearanceNm(board, seg.net), seg.width_nm)
      : pairClearanceNm(board, seg.net, t.net);
    const req = hw + t.width_nm / 2 + clr + margin;
    return segmentToSegmentDist(seg.a, seg.b, t.a, t.b) >= req;
  };
  for (let i = 0; i < board.tracks.length; i++) {
    if (options?.ignoreTrackIndices?.has(i)) continue;
    if (!checkTrack(board.tracks[i]!)) return false;
  }
  for (const t of extraTracks) {
    if (!checkTrack(t)) return false;
  }

  // 6. Vias
  const checkVia = (v: ViaObstacleCandidate): boolean => {
    if (v.net === seg.net) return true;
    if (!viaSpansLayer(v.start_layer, v.end_layer, seg.layer, lc)) return true;
    const clr = pairClearanceNm(board, seg.net, v.net);
    const req = hw + v.outer_dia_nm / 2 + clr + margin;
    return pointToSegmentDist(v.pos, seg.a, seg.b) >= req;
  };
  for (const v of getAllVias(board)) {
    if (!checkVia(v)) return false;
  }
  for (const v of extraVias) {
    if (!checkVia(v)) return false;
  }

  return true;
}

// ---------------------------------------------------------------------------
// Declarative `.trc` Delta Emitters (Strictly route / via / unroute only)
// ---------------------------------------------------------------------------

export function formatRouteCmd(opts: {
  net: string;
  layer: LayerName;
  widthNm: number;
  pts: PtNm[];
  lock?: boolean;
  tag?: string;
}): string {
  const ptsStr = opts.pts
    .map(([x, y]) => `(${fmtMm(x)}, ${fmtMm(y)})`)
    .join(", ");
  const parts = [
    quoteTrcStr(opts.net),
    `layer=${quoteTrcStr(opts.layer)}`,
    `width=${fmtMm(opts.widthNm)}`,
    `pts=[${ptsStr}]`,
  ];
  if (opts.tag) {
    parts.push(`tag=${quoteTrcStr(opts.tag)}`);
  }
  if (opts.lock !== undefined) {
    parts.push(`lock=${opts.lock ? "true" : "false"}`);
  }
  return `route(${parts.join(", ")})`;
}

export function formatViaCmd(opts: {
  pos: PtNm;
  net: string;
  drillNm: number;
  odNm: number;
  span?: [LayerName, LayerName];
  kind?: ViaKindName;
  filledCapped?: boolean;
  tentedTop?: boolean;
  tentedBottom?: boolean;
  lock?: boolean;
}): string {
  const parts = [
    fmtMm(opts.pos[0]),
    fmtMm(opts.pos[1]),
    `net=${quoteTrcStr(opts.net)}`,
    `drill=${fmtMm(opts.drillNm)}`,
    `od=${fmtMm(opts.odNm)}`,
  ];
  if (opts.span) {
    parts.push(`span=(${quoteTrcStr(opts.span[0])}, ${quoteTrcStr(opts.span[1])})`);
  }
  if (opts.kind) {
    parts.push(`kind=${quoteTrcStr(opts.kind)}`);
  }
  if (opts.filledCapped) {
    parts.push("filled_capped=true");
  }
  if (opts.tentedTop !== undefined) {
    parts.push(`tented_top=${opts.tentedTop ? "true" : "false"}`);
  }
  if (opts.tentedBottom !== undefined) {
    parts.push(`tented_bottom=${opts.tentedBottom ? "true" : "false"}`);
  }
  if (opts.lock !== undefined) {
    parts.push(`lock=${opts.lock ? "true" : "false"}`);
  }
  return `via(${parts.join(", ")})`;
}

export function findComponent(board: BoardIrV1, ref: string): ComponentIr | undefined {
  return board.components.find((c) => c.refdes === ref);
}
