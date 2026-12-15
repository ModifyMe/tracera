/**
 * Exact `board_ir_v1` TypeScript types, coordinate transforms, and exact-integer
 * BigInt 2D polygon / hole-joining / ear-clipping triangulation utilities.
 *
 * Matches `crates/tracera-core/src/ir_json.rs` and `crates/tracera-core/src/geom_exact.rs`.
 */

export const NM_PER_MM = 1_000_000;
export const COPPER_THICKNESS_NM = 35_000; // 0.035 mm (1 oz copper)

export type Pt2 = [number, number];
export type RectNm = [number, number, number, number]; // [min_x, min_y, max_x, max_y]

export interface DielectricIr {
  thickness_nm: number;
  er_x100: number;
  is_core: boolean;
}

export interface BoardOutlineIr {
  width_nm: number;
  height_nm: number;
  corner_radius_nm?: number;
  thickness_nm: number;
  copper_oz?: number;
  layer_count?: number;
  stackup?: string;
  dielectrics?: DielectricIr[];
  outer: Pt2[];
  cutouts: Pt2[][];
  vscore_lines?: [Pt2, Pt2][];
}

export interface PadIr {
  id: string;
  pos: Pt2;
  world_pos?: Pt2;
  size: Pt2; // [w_nm, h_nm]
  rot_mdeg?: number;
  world_rot_mdeg?: number;
  shape?: "rect" | "rounded_rect" | "circle" | "obround" | string;
  radius_nm?: number;
  hole_type?: "none" | "pth" | "npth" | string;
  drill_nm?: number;
  slot_nm?: Pt2 | null;
  mask_expansion_nm?: number | null;
  pin_type?: string;
  thermal_relief?: boolean;
  fine_pitch?: boolean;
  net?: string | null;
}

export interface ComponentIr {
  refdes: string;
  footprint_name: string;
  value?: string;
  lcsc?: string | null;
  mpn?: string | null;
  mount_type?: "smd" | "tht" | "mech" | string;
  dnp?: boolean;
  side?: "top" | "bottom" | string;
  pos: Pt2;
  rot_mdeg?: number;
  height_nm?: number | null;
  courtyard?: RectNm;
  body: RectNm;
  pads: PadIr[];
  pin_aliases?: Record<string, string[]>;
  nc_pads?: string[];
}

export interface TrackIr {
  layer: string;
  a: Pt2;
  b: Pt2;
  width_nm: number;
  net?: string;
}

export interface ViaIr {
  pos: Pt2;
  drill_nm: number;
  outer_dia_nm: number;
  net?: string;
  start_layer?: string;
  end_layer?: string;
  kind?: string;
  filled_capped?: boolean;
}

export interface PourSpokeIr {
  layer: string;
  a: Pt2;
  b: Pt2;
  width_nm: number;
  net?: string;
}

export interface PourShapeIr {
  outer: Pt2[];
  holes?: Pt2[][];
}

export interface PourIr {
  net: string;
  layer: string;
  clearance_nm: number;
  shapes?: PourShapeIr[];
  spokes?: PourSpokeIr[];
}

export interface PlaneIntentIr {
  net: string;
  layer: string;
  clearance_nm: number;
  bounds?: RectNm | null;
}

export interface BoardIrV1 {
  ir_version?: number;
  outline: BoardOutlineIr | null;
  components?: ComponentIr[];
  tracks?: TrackIr[];
  vias?: ViaIr[];
  all_vias?: ViaIr[];
  pours?: PourIr[];
  plane_intents?: PlaneIntentIr[];
}

export type LayerKey =
  | "top"
  | "in1"
  | "in2"
  | "in3"
  | "in4"
  | "in5"
  | "in6"
  | "bottom";

export interface StackupLayerInfo {
  key: LayerKey;
  label: string;
  shortLabel: string;
  index: number;
  zCenterNm: number;
  z0Nm: number;
  z1Nm: number;
  colorHex: string;
  colorLin: [number, number, number];
}

export function normalizeLayerKey(layer?: string): LayerKey {
  if (!layer) return "top";
  const s = layer.toLowerCase().trim();
  if (s === "top" || s === "f.cu") return "top";
  if (s === "bottom" || s === "b.cu") return "bottom";
  if (s === "in1" || s === "in1.cu") return "in1";
  if (s === "in2" || s === "in2.cu") return "in2";
  if (s === "in3" || s === "in3.cu") return "in3";
  if (s === "in4" || s === "in4.cu") return "in4";
  if (s === "in5" || s === "in5.cu") return "in5";
  if (s === "in6" || s === "in6.cu") return "in6";
  return "top";
}

function hexToLinRgb(hex: string): [number, number, number] {
  const h = hex.replace("#", "");
  const r = parseInt(h.slice(0, 2), 16) / 255;
  const g = parseInt(h.slice(2, 4), 16) / 255;
  const b = parseInt(h.slice(4, 6), 16) / 255;
  return [
    Math.round(Math.pow(r, 2.2) * 1000) / 1000,
    Math.round(Math.pow(g, 2.2) * 1000) / 1000,
    Math.round(Math.pow(b, 2.2) * 1000) / 1000,
  ];
}

const LAYER_META: Record<LayerKey, { label: string; colorHex: string }> = {
  top: { label: "F.Cu", colorHex: "#ff4d4f" },
  in1: { label: "In1.Cu", colorHex: "#f59e0b" },
  in2: { label: "In2.Cu", colorHex: "#10b981" },
  in3: { label: "In3.Cu", colorHex: "#06b6d4" },
  in4: { label: "In4.Cu", colorHex: "#a855f7" },
  in5: { label: "In5.Cu", colorHex: "#ec4899" },
  in6: { label: "In6.Cu", colorHex: "#eab308" },
  bottom: { label: "B.Cu", colorHex: "#3b82f6" },
};

function layerKeyMinCount(key: LayerKey): number {
  switch (key) {
    case "in5":
    case "in6":
      return 8;
    case "in3":
    case "in4":
      return 6;
    case "in1":
    case "in2":
      return 4;
    case "bottom":
      return 2;
    default:
      return 1;
  }
}

/**
 * Compute physical top-to-bottom copper layer stackup and exact Z elevations in nm.
 */
export function computeStackupLayers(board: BoardIrV1): StackupLayerInfo[] {
  const outline = board.outline;
  const thicknessNm = Math.max(100_000, Math.round(outline?.thickness_nm || 1_600_000));
  const halfT = Math.round(thicknessNm / 2);

  let inferredCount = outline?.layer_count ?? 2;
  if (inferredCount < 1) inferredCount = 2;

  const bump = (layer?: string) => {
    if (!layer) return;
    const minC = layerKeyMinCount(normalizeLayerKey(layer));
    if (minC > inferredCount) inferredCount = minC;
  };
  for (const t of board.tracks ?? []) bump(t.layer);
  for (const p of board.pours ?? []) bump(p.layer);
  for (const pi of board.plane_intents ?? []) bump(pi.layer);
  for (const v of board.all_vias ?? board.vias ?? []) {
    bump(v.start_layer);
    bump(v.end_layer);
  }
  for (const c of board.components ?? []) {
    if (isBottomSide(c.side) && inferredCount < 2) inferredCount = 2;
  }

  let keys: LayerKey[];
  if (inferredCount >= 8) {
    keys = ["top", "in1", "in2", "in3", "in4", "in5", "in6", "bottom"];
  } else if (inferredCount >= 6) {
    keys = ["top", "in1", "in2", "in3", "in4", "bottom"];
  } else if (inferredCount >= 4) {
    keys = ["top", "in1", "in2", "bottom"];
  } else if (inferredCount === 1) {
    keys = ["top"];
  } else {
    keys = ["top", "bottom"];
  }

  const n = keys.length;
  const dielectrics = outline?.dielectrics;
  let totalDiel = 0;
  const useDiel =
    Array.isArray(dielectrics) &&
    dielectrics.length === n - 1 &&
    dielectrics.every((d) => typeof d.thickness_nm === "number" && d.thickness_nm > 0);
  if (useDiel && dielectrics) {
    for (const d of dielectrics) totalDiel += d.thickness_nm;
  }

  const halfCu = Math.round(COPPER_THICKNESS_NM / 2);
  const innerLimit = Math.max(20_000, halfT - 45_000);
  const out: StackupLayerInfo[] = [];

  let accDiel = 0;
  for (let i = 0; i < n; i++) {
    const key = keys[i];
    const meta = LAYER_META[key];
    let z0Nm: number;
    let z1Nm: number;
    let zCenterNm: number;

    if (key === "top") {
      z0Nm = halfT + 1_000;
      z1Nm = halfT + COPPER_THICKNESS_NM;
      zCenterNm = Math.round((z0Nm + z1Nm) / 2);
    } else if (key === "bottom") {
      z0Nm = -halfT - COPPER_THICKNESS_NM;
      z1Nm = -halfT - 1_000;
      zCenterNm = Math.round((z0Nm + z1Nm) / 2);
    } else {
      let frac: number;
      if (useDiel && dielectrics && totalDiel > 0) {
        frac = accDiel / totalDiel;
      } else {
        frac = i / Math.max(1, n - 1);
      }
      const rawZ = Math.round(halfT - frac * thicknessNm);
      zCenterNm = Math.max(-innerLimit, Math.min(innerLimit, rawZ));
      z0Nm = zCenterNm - halfCu;
      z1Nm = zCenterNm + halfCu;
    }

    if (useDiel && dielectrics && i < dielectrics.length) {
      accDiel += dielectrics[i].thickness_nm;
    }

    out.push({
      key,
      label: meta.label,
      shortLabel: `L${i + 1} · ${meta.label}`,
      index: i,
      zCenterNm,
      z0Nm,
      z1Nm,
      colorHex: meta.colorHex,
      colorLin: hexToLinRgb(meta.colorHex),
    });
  }

  return out;
}

export function isBottomSide(side?: string): boolean {
  if (!side) return false;
  const s = side.toLowerCase();
  return s === "bottom" || s === "b.cu";
}

export function isTopLayer(layer?: string): boolean {
  if (!layer) return true;
  const s = layer.toLowerCase();
  return s === "top" || s === "f.cu";
}

export function isBottomLayer(layer?: string): boolean {
  if (!layer) return false;
  const s = layer.toLowerCase();
  return s === "bottom" || s === "b.cu";
}

/**
 * Exact match to `tracera_core::geom_exact::rotate_pt` (CCW by rot_mdeg).
 */
export function rotatePtNm(p: Pt2, rotMdeg: number): Pt2 {
  const norm = ((rotMdeg % 360_000) + 360_000) % 360_000;
  if (norm === 0) return [p[0], p[1]];
  if (norm === 90_000) return [-p[1], p[0]];
  if (norm === 180_000) return [-p[0], -p[1]];
  if (norm === 270_000) return [p[1], -p[0]];
  const rad = (norm * Math.PI) / 180_000;
  const c = Math.cos(rad);
  const s = Math.sin(rad);
  return [
    Math.round(p[0] * c - p[1] * s),
    Math.round(p[0] * s + p[1] * c),
  ];
}

/**
 * Exact match to `tracera_core::geom_exact::local_to_board`.
 * On Bottom side, local X is mirrored (`-local.x`) before CCW rotation by `compRotMdeg`.
 */
export function localToBoardNm(
  local: Pt2,
  compPos: Pt2,
  compRotMdeg: number,
  mirroredBottom: boolean,
): Pt2 {
  const px = mirroredBottom ? -local[0] : local[0];
  const py = local[1];
  const r = rotatePtNm([px, py], compRotMdeg);
  return [compPos[0] + r[0], compPos[1] + r[1]];
}

/**
 * Floating-point variant of `localToBoardNm` for smooth procedural 3D coordinates (nm -> nm).
 */
export function localToBoardFloatNm(
  lx: number,
  ly: number,
  compPos: Pt2,
  compRotMdeg: number,
  mirroredBottom: boolean,
): [number, number] {
  const px = mirroredBottom ? -lx : lx;
  const py = ly;
  const norm = ((compRotMdeg % 360_000) + 360_000) % 360_000;
  if (norm === 0) return [compPos[0] + px, compPos[1] + py];
  if (norm === 90_000) return [compPos[0] - py, compPos[1] + px];
  if (norm === 180_000) return [compPos[0] - px, compPos[1] - py];
  if (norm === 270_000) return [compPos[0] + py, compPos[1] - px];
  const rad = (norm * Math.PI) / 180_000;
  const c = Math.cos(rad);
  const s = Math.sin(rad);
  return [
    compPos[0] + px * c - py * s,
    compPos[1] + px * s + py * c,
  ];
}

/**
 * Compute world-space corners (CCW in XY!) of an oriented rectangle in board coordinates.
 */
export function rectLocalToWorldCcw(
  rect: RectNm,
  compPos: Pt2,
  compRotMdeg: number,
  mirroredBottom: boolean,
): Pt2[] {
  const [x0, y0, x1, y1] = rect;
  const localPts: Pt2[] = mirroredBottom
    ? [
        [x1, y0],
        [x0, y0],
        [x0, y1],
        [x1, y1],
      ]
    : [
        [x0, y0],
        [x1, y0],
        [x1, y1],
        [x0, y1],
      ];
  return localPts.map((p) => localToBoardNm(p, compPos, compRotMdeg, mirroredBottom));
}

export function padWorldPosNm(comp: ComponentIr, pad: PadIr): Pt2 {
  if (pad.world_pos && pad.world_pos.length === 2) {
    return [pad.world_pos[0], pad.world_pos[1]];
  }
  return localToBoardNm(
    pad.pos,
    comp.pos,
    comp.rot_mdeg ?? 0,
    isBottomSide(comp.side),
  );
}

export function padWorldRotMdeg(comp: ComponentIr, pad: PadIr): number {
  if (typeof pad.world_rot_mdeg === "number") {
    return ((pad.world_rot_mdeg % 360_000) + 360_000) % 360_000;
  }
  const cr = comp.rot_mdeg ?? 0;
  const pr = pad.rot_mdeg ?? 0;
  const r = isBottomSide(comp.side) ? cr - pr : cr + pr;
  return ((r % 360_000) + 360_000) % 360_000;
}

export function padHasCopper(pad: PadIr): boolean {
  if (pad.hole_type === "npth") return false;
  return pad.size[0] > 0 && pad.size[1] > 0;
}

export function padOccupiesTop(pad: PadIr, compSide?: string): boolean {
  if (!padHasCopper(pad)) return false;
  if (pad.hole_type === "pth") return true;
  return !isBottomSide(compSide);
}

export function padOccupiesBottom(pad: PadIr, compSide?: string): boolean {
  if (!padHasCopper(pad)) return false;
  if (pad.hole_type === "pth") return true;
  return isBottomSide(compSide);
}

/**
 * Compute regular N-gon CCW points around center `(cx, cy)` with radius `rNm`.
 */
export function regularPolygonCcw(
  cx: number,
  cy: number,
  rNm: number,
  sides: number,
): Pt2[] {
  const r = Math.max(10_000, rNm);
  const pts: Pt2[] = [];
  for (let i = 0; i < sides; i++) {
    const ang = (i * 2 * Math.PI) / sides;
    pts.push([
      Math.round(cx + r * Math.cos(ang)),
      Math.round(cy + r * Math.sin(ang)),
    ]);
  }
  return pts;
}

/**
 * Exact 2x signed polygon area using BigInt (positive = CCW, negative = CW).
 */
export function polygonArea2x(poly: readonly Pt2[]): bigint {
  const n = poly.length;
  if (n < 3) return 0n;
  let sum = 0n;
  for (let i = 0; i < n; i++) {
    const a = poly[i];
    const b = poly[(i + 1) % n];
    sum += BigInt(Math.round(a[0])) * BigInt(Math.round(b[1])) - BigInt(Math.round(b[0])) * BigInt(Math.round(a[1]));
  }
  return sum;
}

/**
 * Normalize a 2D integer polygon to strictly CCW winding with no consecutive duplicate vertices.
 */
export function normalizeCcw(poly: readonly Pt2[]): Pt2[] {
  const pts: Pt2[] = [];
  for (const raw of poly) {
    const p: Pt2 = [Math.round(raw[0]), Math.round(raw[1])];
    if (
      pts.length === 0 ||
      pts[pts.length - 1][0] !== p[0] ||
      pts[pts.length - 1][1] !== p[1]
    ) {
      pts.push(p);
    }
  }
  if (
    pts.length >= 2 &&
    pts[0][0] === pts[pts.length - 1][0] &&
    pts[0][1] === pts[pts.length - 1][1]
  ) {
    pts.pop();
  }
  if (pts.length >= 3 && polygonArea2x(pts) < 0n) {
    pts.reverse();
  }
  return pts;
}

function cross2Big(a: Pt2, b: Pt2, c: Pt2): bigint {
  return (
    (BigInt(b[0]) - BigInt(a[0])) * (BigInt(c[1]) - BigInt(a[1])) -
    (BigInt(b[1]) - BigInt(a[1])) * (BigInt(c[0]) - BigInt(a[0]))
  );
}

function ptsEq(a: Pt2, b: Pt2): boolean {
  return a[0] === b[0] && a[1] === b[1];
}

function segsProperlyIntersect(a: Pt2, b: Pt2, c: Pt2, d: Pt2): boolean {
  const d1 = cross2Big(a, b, c);
  const d2 = cross2Big(a, b, d);
  if ((d1 >= 0n && d2 >= 0n) || (d1 <= 0n && d2 <= 0n)) return false;
  const d3 = cross2Big(c, d, a);
  const d4 = cross2Big(c, d, b);
  return (d3 > 0n && d4 < 0n) || (d3 < 0n && d4 > 0n);
}

function inInteriorCone(poly: readonly Pt2[], idx: number, q: Pt2): boolean {
  const n = poly.length;
  const prev = poly[(idx + n - 1) % n];
  const curr = poly[idx];
  const next = poly[(idx + 1) % n];
  if (cross2Big(prev, curr, next) >= 0n) {
    return cross2Big(prev, curr, q) > 0n && cross2Big(curr, next, q) > 0n;
  }
  return cross2Big(prev, curr, q) > 0n || cross2Big(curr, next, q) > 0n;
}

function inInteriorConeInclusive(poly: readonly Pt2[], idx: number, q: Pt2): boolean {
  const n = poly.length;
  const prev = poly[(idx + n - 1) % n];
  const curr = poly[idx];
  const next = poly[(idx + 1) % n];
  if (cross2Big(prev, curr, next) >= 0n) {
    return cross2Big(prev, curr, q) >= 0n && cross2Big(curr, next, q) >= 0n;
  }
  return cross2Big(prev, curr, q) >= 0n || cross2Big(curr, next, q) >= 0n;
}

/**
 * Exact BigInt +X ray cast to find a mutually visible bridge vertex on `outer` (CCW)
 * from rightmost hole vertex `m`. Faithful port of `crates/tracera-export/src/model3d.rs`.
 */
function findVisibleBridgeVertex(outer: readonly Pt2[], m: Pt2): number | null {
  const n = outer.length;
  if (n < 3) return null;
  const mx = BigInt(m[0]);
  const my = BigInt(m[1]);

  let best: { num: bigint; den: bigint; edgeIdx: number; hitVertex: boolean } | null = null;

  for (let i = 0; i < n; i++) {
    const a = outer[i];
    const b = outer[(i + 1) % n];
    if (a[1] === m[1] && b[1] === m[1]) {
      if (Math.max(a[0], b[0]) < m[0]) continue;
      const hx = BigInt(Math.max(Math.min(a[0], b[0]), m[0]));
      const hitVertex = hx === BigInt(a[0]) || hx === BigInt(b[0]);
      const replace =
        best === null ||
        hx * best.den < best.num ||
        (hx * best.den === best.num && hitVertex && !best.hitVertex);
      if (replace) {
        best = { num: hx, den: 1n, edgeIdx: i, hitVertex };
      }
      continue;
    }

    const ay = BigInt(a[1]);
    const by = BigInt(b[1]);
    if ((ay <= my && by >= my) || (by <= my && ay >= my)) {
      const dy = by - ay;
      let num: bigint;
      let den: bigint;
      if (dy > 0n) {
        num = BigInt(a[0]) * dy + (my - ay) * (BigInt(b[0]) - BigInt(a[0]));
        den = dy;
      } else {
        const ady = -dy;
        num = BigInt(a[0]) * ady - (my - ay) * (BigInt(b[0]) - BigInt(a[0]));
        den = ady;
      }
      if (num < mx * den) continue;
      const hitVertex = a[1] === m[1] || b[1] === m[1];
      const replace =
        best === null ||
        num * best.den < best.num * den ||
        (num * best.den === best.num * den && hitVertex && !best.hitVertex);
      if (replace) {
        best = { num, den, edgeIdx: i, hitVertex };
      }
    }
  }

  if (best === null) return null;

  const pickOccurrence = (target: Pt2): number | null => {
    let inclusive: number | null = null;
    let fallback: number | null = null;
    for (let idx = 0; idx < outer.length; idx++) {
      if (!ptsEq(outer[idx], target)) continue;
      if (inInteriorCone(outer, idx, m)) return idx;
      if (inclusive === null && inInteriorConeInclusive(outer, idx, m)) {
        inclusive = idx;
      }
      if (fallback === null) fallback = idx;
    }
    return inclusive ?? fallback;
  };

  if (best.hitVertex && best.num % best.den === 0n) {
    const target: Pt2 = [Number(best.num / best.den), m[1]];
    const vIdx = pickOccurrence(target);
    if (vIdx !== null) return vIdx;
  }

  const a = outer[best.edgeIdx];
  const b = outer[(best.edgeIdx + 1) % n];
  const pIdx = a[0] >= b[0] ? best.edgeIdx : (best.edgeIdx + 1) % n;
  const p = outer[pIdx];

  const ixNum = best.num - mx * best.den;
  const px = BigInt(p[0] - m[0]);
  const py = BigInt(p[1] - m[1]);

  let bestCand: { pt: Pt2; rx: bigint; absRy: bigint; dist2: bigint } | null = null;
  for (const r of outer) {
    if (ptsEq(r, p) || ptsEq(r, m)) continue;
    const rx = BigInt(r[0] - m[0]);
    const ry = BigInt(r[1] - m[1]);
    if (rx < 0n) continue;
    let inTri = false;
    if (py > 0n) {
      if (ry >= 0n && ry <= py) {
        const cOp = px * ry - py * rx;
        const cIp = (px * best.den - ixNum) * ry - py * (rx * best.den - ixNum);
        inTri = cOp <= 0n && cIp >= 0n;
      }
    } else if (py < 0n) {
      if (ry <= 0n && ry >= py) {
        const cOp = px * ry - py * rx;
        const cIp = (px * best.den - ixNum) * ry - py * (rx * best.den - ixNum);
        inTri = cOp >= 0n && cIp <= 0n;
      }
    }
    if (!inTri) continue;
    const absRy = ry < 0n ? -ry : ry;
    const dist2 = rx * rx + ry * ry;
    const better =
      bestCand === null ||
      absRy * bestCand.rx < bestCand.absRy * rx ||
      (absRy * bestCand.rx === bestCand.absRy * rx && dist2 < bestCand.dist2);
    if (better) {
      bestCand = { pt: r, rx, absRy, dist2 };
    }
  }

  const target = bestCand ? bestCand.pt : p;
  return pickOccurrence(target);
}

/**
 * Merge all non-degenerate cutouts into `outerCcw` via keyhole bridge edges
 * (descending max-X order) before ear-clipping triangulation.
 */
export function joinHolesIntoOuter(outerCcw: readonly Pt2[], cutouts: readonly Pt2[][]): Pt2[] {
  const holes: { maxX: number; maxY: number; mIdx: number; pts: Pt2[] }[] = [];
  for (const cut of cutouts) {
    const h = normalizeCcw(cut);
    if (h.length < 3 || polygonArea2x(h) === 0n) continue;
    h.reverse(); // CW hole
    let mIdx = 0;
    for (let i = 1; i < h.length; i++) {
      if (h[i][0] > h[mIdx][0] || (h[i][0] === h[mIdx][0] && h[i][1] > h[mIdx][1])) {
        mIdx = i;
      }
    }
    holes.push({ maxX: h[mIdx][0], maxY: h[mIdx][1], mIdx, pts: h });
  }
  holes.sort((a, b) => b.maxX - a.maxX || b.maxY - a.maxY);

  let poly: Pt2[] = outerCcw.map((p) => [p[0], p[1]]);
  for (const hole of holes) {
    const m = hole.pts[hole.mIdx];
    const vIdx = findVisibleBridgeVertex(poly, m);
    if (vIdx === null) continue;
    const merged: Pt2[] = [];
    for (let i = 0; i <= vIdx; i++) merged.push(poly[i]);
    for (let step = 0; step <= hole.pts.length; step++) {
      merged.push(hole.pts[(hole.mIdx + step) % hole.pts.length]);
    }
    merged.push(poly[vIdx]);
    for (let i = vIdx + 1; i < poly.length; i++) merged.push(poly[i]);
    poly = merged;
  }
  return poly;
}

/**
 * Deterministic ear-clipping triangulator for simple or keyhole-bridged CCW 2D polygons
 * using exact BigInt orientation predicates.
 */
export function triangulateCcw(poly: readonly Pt2[]): [number, number, number][] {
  const n = poly.length;
  if (n < 3) return [];
  if (n === 3) {
    return cross2Big(poly[0], poly[1], poly[2]) > 0n ? [[0, 1, 2]] : [];
  }

  const idx: number[] = Array.from({ length: n }, (_, i) => i);
  const tris: [number, number, number][] = [];

  const ptInTri = (p: Pt2, a: Pt2, b: Pt2, c: Pt2): boolean =>
    cross2Big(a, b, p) >= 0n && cross2Big(b, c, p) >= 0n && cross2Big(c, a, p) >= 0n;

  let guard = n * n + 16;
  while (idx.length > 3 && guard > 0) {
    guard--;
    const m = idx.length;

    let pruned = false;
    for (let i = 0; i < m; i++) {
      const a = poly[idx[(i + m - 1) % m]];
      const b = poly[idx[i]];
      const c = poly[idx[(i + 1) % m]];
      if (ptsEq(b, c) || ptsEq(a, c)) {
        idx.splice(i, 1);
        pruned = true;
        break;
      }
    }
    if (pruned) continue;

    let clipped = false;
    for (let i = 0; i < m; i++) {
      const iPrev = idx[(i + m - 1) % m];
      const iCurr = idx[i];
      const iNext = idx[(i + 1) % m];
      const a = poly[iPrev];
      const b = poly[iCurr];
      const c = poly[iNext];
      if (cross2Big(a, b, c) <= 0n) continue;

      let blocked = false;
      for (const k of idx) {
        if (k === iPrev || k === iCurr || k === iNext) continue;
        const p = poly[k];
        if (ptsEq(p, a) || ptsEq(p, b) || ptsEq(p, c)) continue;
        if (ptInTri(p, a, b, c)) {
          blocked = true;
          break;
        }
      }
      if (!blocked) {
        for (let j = 0; j < m; j++) {
          const u = poly[idx[j]];
          const v = poly[idx[(j + 1) % m]];
          if (segsProperlyIntersect(a, c, u, v)) {
            blocked = true;
            break;
          }
        }
      }
      if (!blocked) {
        tris.push([iPrev, iCurr, iNext]);
        idx.splice(i, 1);
        clipped = true;
        break;
      }
    }

    if (!clipped) {
      let removed = false;
      for (let i = 0; i < m; i++) {
        const iPrev = idx[(i + m - 1) % m];
        const iCurr = idx[i];
        const iNext = idx[(i + 1) % m];
        const cr = cross2Big(poly[iPrev], poly[iCurr], poly[iNext]);
        if (cr >= 0n) {
          if (cr > 0n) tris.push([iPrev, iCurr, iNext]);
          idx.splice(i, 1);
          removed = true;
          break;
        }
      }
      if (!removed) break;
    }
  }

  if (idx.length === 3 && cross2Big(poly[idx[0]], poly[idx[1]], poly[idx[2]]) > 0n) {
    tris.push([idx[0], idx[1], idx[2]]);
  }
  return tris;
}

/**
 * Remove consecutive duplicate, collinear, and sub-tolerance micro-chord vertices from a CCW
 * polygon so curved KiCad copper pours triangulate fast and cleanly in 3D.
 */
export function stripCollinearCcw(poly: readonly Pt2[], tolNm = 0): Pt2[] {
  const norm = normalizeCcw(poly);
  const n = norm.length;
  if (n <= 3) return norm;
  const out: Pt2[] = [];
  for (let i = 0; i < n; i++) {
    const a = norm[(i + n - 1) % n];
    const b = norm[i];
    const c = norm[(i + 1) % n];
    const cr =
      (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    if (cr === 0) continue;
    if (tolNm > 0 && out.length > 0) {
      const prev = out[out.length - 1];
      const dx = b[0] - prev[0];
      const dy = b[1] - prev[1];
      if (dx * dx + dy * dy < tolNm * tolNm) continue;
    }
    out.push(b);
  }
  if (out.length < 3) return norm;
  return out;
}

/**
 * Fast AABB-culled doubly-linked ear-clipping triangulator for copper pour polygons.
 * Maintains incremental reflex status (O(1) per ear clip) instead of rebuilding arrays.
 */
export function triangulateFastCcw(poly: readonly Pt2[]): [number, number, number][] {
  const n = poly.length;
  if (n < 3) return [];
  if (n <= 48) return triangulateCcw(poly);

  const crossF = (a: Pt2, b: Pt2, c: Pt2): number =>
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);

  const prev = new Int32Array(n);
  const next = new Int32Array(n);
  const isReflex = new Uint8Array(n);
  const alive = new Uint8Array(n);
  for (let i = 0; i < n; i++) {
    prev[i] = (i + n - 1) % n;
    next[i] = (i + 1) % n;
    alive[i] = 1;
  }

  const updateReflex = (v: number) => {
    isReflex[v] = crossF(poly[prev[v]], poly[v], poly[next[v]]) <= 0 ? 1 : 0;
  };
  for (let i = 0; i < n; i++) updateReflex(i);

  const tris: [number, number, number][] = [];
  let remaining = n;
  let curr = 0;
  let guard = n * 4 + 32;
  let stepsSinceClip = 0;

  while (remaining > 3 && guard > 0) {
    guard--;
    const iPrev = prev[curr];
    const iCurr = curr;
    const iNext = next[curr];
    const a = poly[iPrev];
    const b = poly[iCurr];
    const c = poly[iNext];

    const degenerate = ptsEq(b, c) || ptsEq(a, c) || ptsEq(a, b);
    let canClip = false;
    const area = degenerate ? 0 : crossF(a, b, c);

    if (degenerate) {
      canClip = true;
    } else if (area > 0) {
      const minX = a[0] < b[0] ? (a[0] < c[0] ? a[0] : c[0]) : (b[0] < c[0] ? b[0] : c[0]);
      const maxX = a[0] > b[0] ? (a[0] > c[0] ? a[0] : c[0]) : (b[0] > c[0] ? b[0] : c[0]);
      const minY = a[1] < b[1] ? (a[1] < c[1] ? a[1] : c[1]) : (b[1] < c[1] ? b[1] : c[1]);
      const maxY = a[1] > b[1] ? (a[1] > c[1] ? a[1] : c[1]) : (b[1] > c[1] ? b[1] : c[1]);

      let blocked = false;
      let k = next[iNext];
      while (k !== iPrev) {
        if (isReflex[k]) {
          const p = poly[k];
          if (p[0] >= minX && p[0] <= maxX && p[1] >= minY && p[1] <= maxY) {
            if (!ptsEq(p, a) && !ptsEq(p, b) && !ptsEq(p, c)) {
              if (crossF(a, b, p) >= 0 && crossF(b, c, p) >= 0 && crossF(c, a, p) >= 0) {
                blocked = true;
                break;
              }
            }
          }
        }
        k = next[k];
      }
      if (!blocked) canClip = true;
    }

    if (canClip) {
      if (!degenerate && area > 0) {
        tris.push([iPrev, iCurr, iNext]);
      }
      alive[iCurr] = 0;
      next[iPrev] = iNext;
      prev[iNext] = iPrev;
      updateReflex(iPrev);
      updateReflex(iNext);
      remaining--;
      curr = iNext;
      stepsSinceClip = 0;
    } else {
      curr = iNext;
      stepsSinceClip++;
      if (stepsSinceClip >= remaining) {
        // Fallback: force-clip any non-negative corner to guarantee termination
        let forced = false;
        let v = curr;
        for (let s = 0; s < remaining; s++) {
          const vp = prev[v];
          const vn = next[v];
          const cr = crossF(poly[vp], poly[v], poly[vn]);
          if (cr >= 0) {
            if (cr > 0) tris.push([vp, v, vn]);
            alive[v] = 0;
            next[vp] = vn;
            prev[vn] = vp;
            updateReflex(vp);
            updateReflex(vn);
            remaining--;
            curr = vn;
            stepsSinceClip = 0;
            forced = true;
            break;
          }
          v = vn;
        }
        if (!forced) break;
      }
    }
  }

  if (remaining === 3) {
    const iPrev = prev[curr];
    const iNext = next[curr];
    if (crossF(poly[iPrev], poly[curr], poly[iNext]) > 0) {
      tris.push([iPrev, curr, iNext]);
    }
  }
  return tris;
}
