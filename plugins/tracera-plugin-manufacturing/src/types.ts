/**
 * Canonical `board_ir_v1` TypeScript schema (matching `crates/tracera-core/src/ir_json.rs`)
 * plus deterministic integer/geometry helpers shared across IPC-D-356A, Fab/Assembly SVG,
 * and DFM/DFA checks.
 */

export type Pt = [number, number]; // exact integer nanometers
export type RectNm = [number, number, number, number]; // [min_x, min_y, max_x, max_y] nm
export type LayerName = "top" | "bottom" | "in1" | "in2" | "in3" | "in4" | "in5" | "in6";
export type MountType = "smd" | "tht" | "mech";
export type HoleType = "none" | "pth" | "npth";
export type PadShape = "rect" | "rounded_rect" | "circle" | "obround";
export type ViaKind = "through" | "blind" | "buried" | "micro";

export interface DielectricLayer {
  thickness_nm: number;
  er_x100: number;
  is_core: boolean;
}

export interface BoardOutlineIr {
  width_nm: number;
  height_nm: number;
  corner_radius_nm: number;
  thickness_nm: number;
  copper_oz: number;
  layer_count: number;
  stackup: string;
  dielectrics: DielectricLayer[];
  outer: Pt[];
  cutouts: Pt[][];
  vscore_lines: [Pt, Pt][];
}

export interface DesignRulesIr {
  name: string;
  min_trace_nm: number;
  min_clearance_nm: number;
  min_via_drill_nm: number;
  min_via_od_nm: number;
  min_via_annular_nm: number;
  min_tht_annular_nm: number;
  min_pth_to_copper_nm: number;
  min_npth_to_copper_nm: number;
  min_drill_to_drill_diff_nm: number;
  min_drill_to_drill_same_nm: number;
  min_copper_to_edge_nm: number;
  min_mask_bridge_nm: number;
  warn_mask_bridge_nm: number;
  mask_expansion_nm: number;
  min_pour_width_nm: number;
  min_slot_width_nm: number;
  min_cutout_width_nm: number;
  min_silk_width_nm: number;
  min_silk_height_nm: number;
  min_silk_to_mask_nm: number;
  min_microvia_drill_nm: number;
  min_microvia_od_nm: number;
  min_microvia_annular_nm: number;
  min_microvia_drill_to_drill_nm: number;
  max_microvia_aspect_pct: number;
  allow_stacked_microvias: boolean;
}

export interface PanelConfigIr {
  cols: number;
  rows: number;
  rail_nm: number;
  gap_nm: number;
  style: string;
}

export interface PadIr {
  id: string;
  pos: Pt;
  world_pos: Pt;
  size: [number, number];
  rot_mdeg: number;
  world_rot_mdeg: number;
  shape: PadShape;
  radius_nm: number;
  hole_type: HoleType;
  drill_nm: number;
  slot_nm: [number, number] | null;
  has_copper?: boolean;
  mask_expansion_nm: number | null;
  paste_apertures: RectNm[];
  pin_type: string;
  thermal_relief: boolean;
  fine_pitch: boolean;
  net: string | null;
}

export interface SilkLineIr {
  kind: "line";
  a: Pt;
  b: Pt;
  width_nm: number;
}

export interface SilkCircleIr {
  kind: "circle";
  center: Pt;
  radius_nm: number;
  width_nm: number;
  filled: boolean;
}

export type SilkPrimitiveIr = SilkLineIr | SilkCircleIr;

export interface LocalThermalViaIr {
  local_pos: Pt;
  drill_nm: number;
  outer_dia_nm: number;
  net: string;
  tented_top: boolean;
  tented_bottom: boolean;
}

export interface ComponentIr {
  refdes: string;
  footprint_name: string;
  value: string;
  lcsc: string | null;
  mpn: string | null;
  voltage_rating_mv: number | null;
  power_rating_mw: number | null;
  sch_group: string | null;
  mount_type: MountType;
  dnp: boolean;
  side: LayerName;
  pos: Pt;
  rot_mdeg: number;
  locked: boolean;
  allow_edge_overhang: boolean;
  edge_datum_local: Pt;
  cpl_rot_offset_mdeg: number;
  cpl_xy_offset_nm: Pt;
  height_nm: number | null;
  courtyard: RectNm;
  body: RectNm;
  pads: PadIr[];
  pin_aliases: Record<string, string[]>;
  nc_pads: string[];
  silk: SilkPrimitiveIr[];
  thermal_vias: LocalThermalViaIr[];
}

export interface NetPadRefIr {
  refdes: string;
  pad_id: string;
}

export interface NetClassIr {
  width_nm: number | null;
  clearance_nm: number | null;
  via_drill_nm: number | null;
  via_od_nm: number | null;
  priority: number;
  voltage_coated_warn_v: number | null;
  voltage_mv: number | null;
  current_ma: number | null;
}

export interface NetIr {
  name: string;
  power_source: boolean;
  pads: NetPadRefIr[];
  class: NetClassIr;
}

export interface DiffPairIr {
  net_p: string;
  net_n: string;
  max_skew_nm: number;
}

export interface PlaneIntentIr {
  net: string;
  layer: LayerName;
  clearance_nm: number;
  thermal: boolean;
  spoke_width_nm: number;
  bounds: RectNm | null;
}

export interface TrackSegmentIr {
  layer: LayerName;
  a: Pt;
  b: Pt;
  width_nm: number;
  net: string;
  origin: string;
  locked: boolean;
}

export interface ViaIr {
  pos: Pt;
  drill_nm: number;
  outer_dia_nm: number;
  net: string;
  origin: string;
  tented_top: boolean;
  tented_bottom: boolean;
  locked: boolean;
  start_layer: LayerName;
  end_layer: LayerName;
  kind: ViaKind;
  filled_capped: boolean;
}

export interface PourShapeIr {
  outer: Pt[];
  holes: Pt[][];
}

export interface PourSpokeIr {
  layer: LayerName;
  a: Pt;
  b: Pt;
  width_nm: number;
  net: string;
}

export interface PourIr {
  net: string;
  layer: LayerName;
  clearance_nm: number;
  shapes: PourShapeIr[];
  spokes: PourSpokeIr[];
}

export interface TeardropIr {
  layer: LayerName;
  net: string;
  poly: Pt[];
}

export interface KeepoutIr {
  label: string;
  shape:
    | { kind: "rect"; rect: RectNm }
    | { kind: "circle"; center: Pt; radius_nm: number };
  layers: string;
  layer_mask: number;
  block_copper: boolean;
  block_vias: boolean;
  block_components: boolean;
}

export interface LabelIr {
  text: string;
  pos: Pt;
  layer: LayerName;
  size_nm: number;
  stroke_nm: number;
  rot_mdeg: number;
  auto_refdes: string | null;
}

export interface BoardIrV1 {
  ir_version: number;
  outline: BoardOutlineIr | null;
  rules: DesignRulesIr;
  panel: PanelConfigIr | null;
  components: ComponentIr[];
  nets: NetIr[];
  diff_pairs: DiffPairIr[];
  plane_intents: PlaneIntentIr[];
  tracks: TrackSegmentIr[];
  vias: ViaIr[];
  all_vias?: ViaIr[];
  pours: PourIr[];
  teardrops: TeardropIr[];
  keepouts: KeepoutIr[];
  labels: LabelIr[];
}

export interface PluginDrcViolation {
  severity: "error" | "warning";
  code: string;
  message: string;
  hint: string | null;
  layer: LayerName | null;
  pos: Pt | null;
  refdes: string | null;
  pad_id: string | null;
  net: string | null;
}

export interface ExportFileArtifact {
  rel_path: string;
  content_b64: string;
}

export class RpcError extends Error {
  constructor(
    public readonly code: number,
    message: string,
  ) {
    super(message);
  }
}

// ---------------------------------------------------------------------------
// Deterministic Numeric, String & Geometry Utilities
// ---------------------------------------------------------------------------

export function normMdeg(mdeg: number): number {
  if (!Number.isFinite(mdeg)) return 0;
  const r = Math.trunc(mdeg) % 360_000;
  return r < 0 ? r + 360_000 : r;
}

export function rotatePt(p: Pt, rotMdeg: number): Pt {
  const m = normMdeg(rotMdeg);
  const [x, y] = p;
  if (m === 0) return [x, y];
  if (m === 90_000) return [-y, x];
  if (m === 180_000) return [-x, -y];
  if (m === 270_000) return [y, -x];
  const rad = (m * Math.PI) / 180_000;
  const c = Math.cos(rad);
  const s = Math.sin(rad);
  return [Math.round(x * c - y * s), Math.round(x * s + y * c)];
}

export function localToBoard(
  local: Pt,
  compPos: Pt,
  compRotMdeg: number,
  isBottom: boolean,
): Pt {
  const p: Pt = isBottom ? [-local[0], local[1]] : [local[0], local[1]];
  const r = rotatePt(p, compRotMdeg);
  return [compPos[0] + r[0], compPos[1] + r[1]];
}

export function rectCorners(r: RectNm): [Pt, Pt, Pt, Pt] {
  return [
    [r[0], r[1]],
    [r[2], r[1]],
    [r[2], r[3]],
    [r[0], r[3]],
  ];
}

export function compRectWorldPoly(comp: ComponentIr, rect: RectNm): [Pt, Pt, Pt, Pt] {
  const isBottom = comp.side === "bottom";
  const r: RectNm = Array.isArray(rect) && rect.length >= 4 ? rect : [0, 0, 0, 0];
  const pos: Pt = Array.isArray(comp.pos) && comp.pos.length >= 2 ? comp.pos : [0, 0];
  const rot = typeof comp.rot_mdeg === "number" && Number.isFinite(comp.rot_mdeg) ? comp.rot_mdeg : 0;
  const c = rectCorners(r);
  return [
    localToBoard(c[0], pos, rot, isBottom),
    localToBoard(c[1], pos, rot, isBottom),
    localToBoard(c[2], pos, rot, isBottom),
    localToBoard(c[3], pos, rot, isBottom),
  ];
}

/** Deterministic integer formatter of nanometers as mm (avoids "-0.000", guards non-finite/overflow). */
export function fmtNmMm(nm: number, decimals = 3): string {
  if (typeof nm !== "number" || !Number.isFinite(nm)) {
    throw new RpcError(-32602, `Invalid nanometer value: ${String(nm)}`);
  }
  const dec = Math.max(0, Math.min(6, Math.trunc(decimals)));
  const divisor = Math.pow(10, 6 - dec);
  const rounded = nm >= 0 ? Math.floor((nm + divisor / 2) / divisor) : -Math.floor((-nm + divisor / 2) / divisor);
  if (!Number.isFinite(rounded) || Math.abs(rounded) > Number.MAX_SAFE_INTEGER) {
    throw new RpcError(-32602, `Nanometer value out of safe range: ${nm}`);
  }
  if (rounded === 0) {
    return dec === 0 ? "0" : `0.${"0".repeat(dec)}`;
  }
  const neg = rounded < 0;
  const abs = Math.abs(rounded);
  const scale = Math.pow(10, dec);
  const whole = Math.floor(abs / scale);
  const frac = abs % scale;
  const sign = neg ? "-" : "";
  if (dec === 0) return `${sign}${whole}`;
  return `${sign}${whole}.${String(frac).padStart(dec, "0")}`;
}

/** Strict ASCII lexicographical comparator (locale-independent, 100% deterministic). */
export function cmpAscii(a: string, b: string): number {
  if (a === b) return 0;
  return a < b ? -1 : 1;
}

/** Natural RefDes comparator (R1 < R2 < R10, P1x1_C2 < P1x1_C10). */
export function cmpNaturalRef(a: string, b: string): number {
  const saRaw = typeof a === "string" ? a : String(a ?? "");
  const sbRaw = typeof b === "string" ? b : String(b ?? "");
  const re = /(\d+|\D+)/g;
  const pa = saRaw.match(re) ?? [saRaw];
  const pb = sbRaw.match(re) ?? [sbRaw];
  const n = Math.min(pa.length, pb.length);
  for (let i = 0; i < n; i++) {
    const sa = pa[i]!;
    const sb = pb[i]!;
    if (sa === sb) continue;
    const na = /^\d+$/.test(sa);
    const nb = /^\d+$/.test(sb);
    if (na && nb) {
      const da = parseInt(sa, 10) - parseInt(sb, 10);
      if (da !== 0) return da;
      if (sa.length !== sb.length) return sa.length - sb.length;
    } else {
      return cmpAscii(sa, sb);
    }
  }
  return pa.length - pb.length;
}

/** Return physical 1-based stackup position of a layer (Top=1, In1=2, ..., Bottom=layerCount). */
export function layerPhysPos(layer: LayerName | null | undefined, layerCount: number): number | null {
  if (typeof layer !== "string") return null;
  if (layer === "top") return 1;
  if (layer === "bottom") return layerCount;
  if (layer.startsWith("in")) {
    const idx = parseInt(layer.slice(2), 10);
    if (idx >= 1 && idx <= layerCount - 2) {
      return idx + 1;
    }
  }
  return null;
}

/** Return canonical ordered list of active copper layers from Top to Bottom. */
export function activeCopperLayers(layerCount: number): LayerName[] {
  const lc = Math.max(2, Math.min(8, layerCount));
  const out: LayerName[] = ["top"];
  for (let i = 1; i <= lc - 2; i++) {
    out.push(`in${i}` as LayerName);
  }
  out.push("bottom");
  return out;
}

/** True if `via` physically spans `layer` on a board with `layerCount` layers. */
export function viaSpansLayer(via: ViaIr, layer: LayerName, layerCount: number): boolean {
  const pos = layerPhysPos(layer, layerCount);
  if (pos === null) return false;
  if (via.kind === "through") return true;
  const s = layerPhysPos(via.start_layer ?? "top", layerCount);
  const e = layerPhysPos(via.end_layer ?? "bottom", layerCount);
  if (s === null || e === null) return false;
  const lo = Math.min(s, e);
  const hi = Math.max(s, e);
  return pos >= lo && pos <= hi;
}

/** Canonical `all_vias` accessor (falls back to `board.vias` if `all_vias` absent). */
export function getAllVias(board: BoardIrV1): ViaIr[] {
  return board.all_vias ?? board.vias ?? [];
}

/** Point-in-polygon test (even-odd ray casting, deterministic). */
export function pointInPolygon(px: number, py: number, poly: Pt[]): boolean {
  const n = poly.length;
  if (n < 3) return false;
  let inside = false;
  for (let i = 0, j = n - 1; i < n; j = i++) {
    const xi = poly[i]![0];
    const yi = poly[i]![1];
    const xj = poly[j]![0];
    const yj = poly[j]![1];
    const intersect =
      (yi > py) !== (yj > py) &&
      px < ((xj - xi) * (py - yi)) / (yj - yi) + xi;
    if (intersect) inside = !inside;
  }
  return inside;
}

export function pointToSegmentDistSq(px: number, py: number, a: Pt, b: Pt): number {
  const vx = b[0] - a[0];
  const vy = b[1] - a[1];
  const wx = px - a[0];
  const wy = py - a[1];
  const lenSq = vx * vx + vy * vy;
  if (lenSq <= 0) {
    return wx * wx + wy * wy;
  }
  let t = (wx * vx + wy * vy) / lenSq;
  if (t < 0) t = 0;
  else if (t > 1) t = 1;
  const cx = a[0] + t * vx - px;
  const cy = a[1] + t * vy - py;
  return cx * cx + cy * cy;
}

export function pointToSegmentDist(px: number, py: number, a: Pt, b: Pt): number {
  return Math.sqrt(pointToSegmentDistSq(px, py, a, b));
}

function orient2d(a: Pt, b: Pt, c: Pt): number {
  return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
}

function onSegment(a: Pt, b: Pt, p: Pt): boolean {
  return (
    p[0] >= Math.min(a[0], b[0]) &&
    p[0] <= Math.max(a[0], b[0]) &&
    p[1] >= Math.min(a[1], b[1]) &&
    p[1] <= Math.max(a[1], b[1])
  );
}

export function segmentsIntersect(a0: Pt, a1: Pt, b0: Pt, b1: Pt): boolean {
  const o1 = orient2d(a0, a1, b0);
  const o2 = orient2d(a0, a1, b1);
  const o3 = orient2d(b0, b1, a0);
  const o4 = orient2d(b0, b1, a1);
  if (((o1 > 0 && o2 < 0) || (o1 < 0 && o2 > 0)) && ((o3 > 0 && o4 < 0) || (o3 < 0 && o4 > 0))) {
    return true;
  }
  if (o1 === 0 && onSegment(a0, a1, b0)) return true;
  if (o2 === 0 && onSegment(a0, a1, b1)) return true;
  if (o3 === 0 && onSegment(b0, b1, a0)) return true;
  if (o4 === 0 && onSegment(b0, b1, a1)) return true;
  return false;
}

export function segmentToSegmentDist(a0: Pt, a1: Pt, b0: Pt, b1: Pt): number {
  if (segmentsIntersect(a0, a1, b0, b1)) return 0;
  return Math.sqrt(
    Math.min(
      pointToSegmentDistSq(a0[0], a0[1], b0, b1),
      pointToSegmentDistSq(a1[0], a1[1], b0, b1),
      pointToSegmentDistSq(b0[0], b0[1], a0, a1),
      pointToSegmentDistSq(b1[0], b1[1], a0, a1),
    ),
  );
}

/** Exact distance between a convex polygon and a line segment (0 if intersecting or inside). */
export function convexPolyToSegmentDist(poly: Pt[], a: Pt, b: Pt): number {
  if (pointInPolygon(a[0], a[1], poly) || pointInPolygon(b[0], b[1], poly)) {
    return 0;
  }
  let best = Number.POSITIVE_INFINITY;
  const n = poly.length;
  for (let i = 0; i < n; i++) {
    const p0 = poly[i]!;
    const p1 = poly[(i + 1) % n]!;
    const d = segmentToSegmentDist(p0, p1, a, b);
    if (d === 0) return 0;
    if (d < best) best = d;
  }
  return best;
}

/** Exact distance between two convex polygons (0 if touching/overlapping). */
export function convexPolyToPolyDist(polyA: Pt[], polyB: Pt[]): number {
  for (const p of polyA) {
    if (pointInPolygon(p[0], p[1], polyB)) return 0;
  }
  for (const p of polyB) {
    if (pointInPolygon(p[0], p[1], polyA)) return 0;
  }
  let best = Number.POSITIVE_INFINITY;
  const na = polyA.length;
  const nb = polyB.length;
  for (let i = 0; i < na; i++) {
    const a0 = polyA[i]!;
    const a1 = polyA[(i + 1) % na]!;
    for (let j = 0; j < nb; j++) {
      const b0 = polyB[j]!;
      const b1 = polyB[(j + 1) % nb]!;
      const d = segmentToSegmentDist(a0, a1, b0, b1);
      if (d === 0) return 0;
      if (d < best) best = d;
    }
  }
  return best;
}

/** Exact distance from a point to a convex polygon (0 if inside). */
export function pointToConvexPolyDist(px: number, py: number, poly: Pt[]): number {
  if (pointInPolygon(px, py, poly)) return 0;
  let bestSq = Number.POSITIVE_INFINITY;
  const n = poly.length;
  for (let i = 0; i < n; i++) {
    const p0 = poly[i]!;
    const p1 = poly[(i + 1) % n]!;
    const d2 = pointToSegmentDistSq(px, py, p0, p1);
    if (d2 < bestSq) bestSq = d2;
  }
  return Math.sqrt(bestSq);
}

/** Oriented rounded-rectangle representation (Minkowski sum of core rectangle + disk radius). */
export interface OrientedRoundRect {
  center: Pt;
  width_nm: number;
  height_nm: number;
  radius_nm: number;
  rot_mdeg: number;
  core_poly: Pt[];
  bbox: RectNm;
}

export function makeOrientedRoundRect(
  center: Pt,
  widthNm: number,
  heightNm: number,
  radiusNm: number,
  rotMdeg: number,
): OrientedRoundRect {
  const w = Math.max(0, Math.round(widthNm));
  const h = Math.max(0, Math.round(heightNm));
  const r = Math.max(0, Math.min(Math.round(radiusNm), Math.floor(Math.min(w, h) / 2)));
  const coreHw = Math.max(0, w / 2 - r);
  const coreHh = Math.max(0, h / 2 - r);

  let core_poly: Pt[];
  if (coreHw <= 0 && coreHh <= 0) {
    core_poly = [[center[0], center[1]]];
  } else if (coreHw <= 0) {
    const p0 = rotatePt([0, -coreHh], rotMdeg);
    const p1 = rotatePt([0, coreHh], rotMdeg);
    core_poly = [
      [center[0] + p0[0], center[1] + p0[1]],
      [center[0] + p1[0], center[1] + p1[1]],
    ];
  } else if (coreHh <= 0) {
    const p0 = rotatePt([-coreHw, 0], rotMdeg);
    const p1 = rotatePt([coreHw, 0], rotMdeg);
    core_poly = [
      [center[0] + p0[0], center[1] + p0[1]],
      [center[0] + p1[0], center[1] + p1[1]],
    ];
  } else {
    const local: Pt[] = [
      [-coreHw, -coreHh],
      [coreHw, -coreHh],
      [coreHw, coreHh],
      [-coreHw, coreHh],
    ];
    core_poly = local.map((pt) => {
      const rp = rotatePt(pt, rotMdeg);
      return [center[0] + rp[0], center[1] + rp[1]] as Pt;
    });
  }

  let minX = Number.POSITIVE_INFINITY;
  let minY = Number.POSITIVE_INFINITY;
  let maxX = Number.NEGATIVE_INFINITY;
  let maxY = Number.NEGATIVE_INFINITY;
  for (const pt of core_poly) {
    if (pt[0] < minX) minX = pt[0];
    if (pt[1] < minY) minY = pt[1];
    if (pt[0] > maxX) maxX = pt[0];
    if (pt[1] > maxY) maxY = pt[1];
  }
  return {
    center,
    width_nm: w,
    height_nm: h,
    radius_nm: r,
    rot_mdeg: normMdeg(rotMdeg),
    core_poly,
    bbox: [minX - r, minY - r, maxX + r, maxY + r],
  };
}

/** Exact signed clearance between two `OrientedRoundRect`s (negative when overlapping). */
export function orientedRoundRectDist(a: OrientedRoundRect, b: OrientedRoundRect): number {
  const coreDist = coreFeatureDist(a.core_poly, b.core_poly);
  return coreDist - a.radius_nm - b.radius_nm;
}

/** Exact signed clearance between an `OrientedRoundRect` and a circle `(cx, cy, radius)`. */
export function orientedRoundRectCircleDist(
  a: OrientedRoundRect,
  cx: number,
  cy: number,
  circleRadius: number,
): number {
  const coreDist = coreFeatureDist(a.core_poly, [[cx, cy]]);
  return coreDist - a.radius_nm - circleRadius;
}

function coreFeatureDist(pa: Pt[], pb: Pt[]): number {
  if (pa.length === 1 && pb.length === 1) {
    return Math.hypot(pa[0]![0] - pb[0]![0], pa[0]![1] - pb[0]![1]);
  }
  if (pa.length === 1 && pb.length === 2) {
    return pointToSegmentDist(pa[0]![0], pa[0]![1], pb[0]!, pb[1]!);
  }
  if (pa.length === 2 && pb.length === 1) {
    return pointToSegmentDist(pb[0]![0], pb[0]![1], pa[0]!, pa[1]!);
  }
  if (pa.length === 2 && pb.length === 2) {
    return segmentToSegmentDist(pa[0]!, pa[1]!, pb[0]!, pb[1]!);
  }
  if (pa.length === 1) {
    return pointToConvexPolyDist(pa[0]![0], pa[0]![1], pb);
  }
  if (pb.length === 1) {
    return pointToConvexPolyDist(pb[0]![0], pb[0]![1], pa);
  }
  if (pa.length === 2) {
    return convexPolyToSegmentDist(pb, pa[0]!, pa[1]!);
  }
  if (pb.length === 2) {
    return convexPolyToSegmentDist(pa, pb[0]!, pb[1]!);
  }
  return convexPolyToPolyDist(pa, pb);
}

export function bboxGap(a: RectNm, b: RectNm): number {
  const dx = Math.max(0, Math.max(a[0] - b[2], b[0] - a[2]));
  const dy = Math.max(0, Math.max(a[1] - b[3], b[1] - a[3]));
  return Math.hypot(dx, dy);
}

/** Strict XML 1.0 escaping for SVG text and attribute values. */
export function escapeXml(raw: string): string {
  const s = typeof raw === "string" ? raw : String(raw ?? "");
  let out = "";
  for (let i = 0; i < s.length; i++) {
    const code = s.charCodeAt(i);
    // Strip illegal XML 1.0 control characters
    if (code < 0x20 && code !== 0x09 && code !== 0x0a && code !== 0x0d) {
      continue;
    }
    const ch = s[i]!;
    switch (ch) {
      case "&":
        out += "&amp;";
        break;
      case "<":
        out += "&lt;";
        break;
      case ">":
        out += "&gt;";
        break;
      case '"':
        out += "&quot;";
        break;
      case "'":
        out += "&apos;";
        break;
      default:
        out += ch;
        break;
    }
  }
  return out;
}

/** Sanitize text for Tracera plugin DRC violation strings (strip < 0x20, cap <= maxChars). */
export function sanitizePluginText(raw: string, maxChars = 256): string {
  const s = typeof raw === "string" ? raw : String(raw ?? "");
  let out = "";
  let count = 0;
  for (const ch of s) {
    const cp = ch.codePointAt(0) ?? 0;
    if (cp < 0x20) continue;
    if (count >= maxChars) break;
    out += ch;
    count++;
  }
  return out;
}
