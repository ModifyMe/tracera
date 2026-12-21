/**
 * Interactive HTML BOM & Browser PCB Inspector (`format: "ibom"` -> `board_ibom.html`).
 *
 * Generates a 100% self-contained, deterministic, zero-CDN offline HTML5 application:
 *  - High-DPI HTML5 Canvas PCB viewer with smooth pan/zoom, Front / Back (X-mirrored) / Both views,
 *    multi-layer toggles (F.Cu, B.Cu, auto-detected In1..In6, Silkscreen, Courtyards, Vias/Drills,
 *    Board Outline/Cutouts, DFM Pins), accurate pad shapes (rect/roundrect/circle/obround, SMD/PTH/NPTH),
 *    copper pours/tracks, and blind/buried/microvia color coding.
 *  - Responsive split-pane Inspector with Grouped BOM table (Value + Footprint + LCSC/MPN + Side),
 *    expandable per-RefDes spotlight chips, Net list & cross-layer net highlighting, automatic DFM/DFA
 *    warning overlay pins from `runDfmChecks`, live search (`/`), `localStorage` Sourced/Placed
 *    assembly checklist with progress bar keyed by deterministic board fingerprint hash, and
 *    Dark / Light theme toggle.
 *  - Strict XSS-safe escaping in both embedded JSON (`safeJsonForScript`) and client DOM rendering.
 */

import { runDfmChecks } from "./dfm.ts";
import {
  BoardIrV1,
  BoardOutlineIr,
  ComponentIr,
  LayerName,
  PadIr,
  PluginDrcViolation,
  Pt,
  ViaIr,
  ViaKind,
  activeCopperLayers,
  cmpAscii,
  cmpNaturalRef,
  compRectWorldPoly,
  getAllVias,
  localToBoard,
} from "./types.ts";

// ---------------------------------------------------------------------------
// Escaping & Deterministic Numeric/Hash Helpers
// ---------------------------------------------------------------------------

/** Strict HTML escaping for text and attribute values outside `<script>`. */
export function escapeHtml(raw: string): string {
  let out = "";
  for (let i = 0; i < raw.length; i++) {
    const ch = raw[i]!;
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
        out += "&#39;";
        break;
      default:
        out += ch;
        break;
    }
  }
  return out;
}

/**
 * XSS-safe JSON serializer for embedding inside an HTML `<script>` element.
 * Escapes `<`, `>`, `&`, and Unicode line/paragraph separators so `</script>`,
 * `<!--`, and raw HTML tags can never break out of the script context.
 */
export function safeJsonForScript(value: unknown): string {
  return JSON.stringify(value)
    .replace(/</g, "\\u003c")
    .replace(/>/g, "\\u003e")
    .replace(/&/g, "\\u0026")
    .replace(/\u2028/g, "\\u2028")
    .replace(/\u2029/g, "\\u2029");
}

/** Convert integer nanometers to deterministic millimeters rounded to 1 um (avoids -0). */
function nmToMm(nm: number): number {
  const v = Math.round(nm / 1000) / 1000;
  return Object.is(v, -0) ? 0 : v;
}

/** Convert integer millidegrees to degrees rounded to 0.01 deg (avoids -0). */
function mdegToDeg(mdeg: number): number {
  const v = Math.round(mdeg / 10) / 100;
  return Object.is(v, -0) ? 0 : v;
}

/** Deterministic 64-bit hex fingerprint (dual 32-bit FNV-1a with distinct seeds). */
function deterministicHashHex(text: string): string {
  let h1 = 0x811c9dc5;
  let h2 = 0x9e3779b9;
  for (let i = 0; i < text.length; i++) {
    const c = text.charCodeAt(i);
    h1 ^= c;
    h1 = Math.imul(h1, 0x01000193) >>> 0;
    h2 ^= c ^ (i & 0xff);
    h2 = Math.imul(h2, 0x85ebca6b) >>> 0;
  }
  return h1.toString(16).padStart(8, "0") + h2.toString(16).padStart(8, "0");
}

// ---------------------------------------------------------------------------
// Compact Embedded Board Payload Schema
// ---------------------------------------------------------------------------

/** Compact pad tuple: [id, x, y, w, h, rotDeg, shapeCode, radMm, holeCode, drillMm, slotW, slotH, netIdx] */
type CompactPad = [
  string,
  number,
  number,
  number,
  number,
  number,
  string,
  number,
  string,
  number,
  number,
  number,
  number,
];

/** Compact silk tuple: line [0, x1, y1, x2, y2, w] or circle [1, cx, cy, r, w, filled] */
type CompactSilk =
  | [0, number, number, number, number, number]
  | [1, number, number, number, number, 0 | 1];

/** Compact track tuple: [layerIdx, x1, y1, x2, y2, widthMm, netIdx] */
type CompactTrack = [number, number, number, number, number, number, number];

/** Compact via tuple: [x, y, odMm, drillMm, netIdx, kindCode, startLayerIdx, endLayerIdx, tentFlags] */
type CompactVia = [number, number, number, number, number, number, number, number, number];

/** Compact pour tuple: [layerIdx, netIdx, outerFlatMm, holesFlatMm] */
type CompactPour = [number, number, number[], number[][]];

export interface IbomComponentData {
  r: string;
  v: string;
  f: string;
  l: string;
  m: string;
  s: "top" | "bottom";
  mt: string;
  dnp: 0 | 1;
  x: number;
  y: number;
  rot: number;
  cy: number[];
  bd: number[];
  p1: [number, number] | null;
  sk: CompactSilk[];
  pads: CompactPad[];
}

export interface IbomNetData {
  n: string;
  p: number;
  t: number;
  v: number;
  pwr: 0 | 1;
}

export interface IbomBomRow {
  k: string;
  qty: number;
  refs: number[];
  v: string;
  f: string;
  l: string;
  m: string;
  s: "top" | "bottom";
  mt: string;
  dnp: 0 | 1;
}

export interface IbomDfmItem {
  sev: "error" | "warning";
  code: string;
  msg: string;
  hint: string;
  layer: string;
  x: number | null;
  y: number | null;
  ref: string;
  pad: string;
  net: string;
}

export interface IbomPayload {
  meta: {
    w: number;
    h: number;
    th: number;
    oz: number;
    lc: number;
    stackup: string;
    rules: string;
    hash: string;
    parts: number;
    dnp: number;
    nets: number;
    vias: number;
    tracks: number;
    dfmErr: number;
    dfmWarn: number;
  };
  layers: LayerName[];
  outline: {
    minX: number;
    minY: number;
    maxX: number;
    maxY: number;
    cr: number;
    outer: number[];
    cutouts: number[][];
    vscores: [number, number, number, number][];
  };
  nets: IbomNetData[];
  comps: IbomComponentData[];
  tracks: CompactTrack[];
  vias: CompactVia[];
  pours: CompactPour[];
  bom: IbomBomRow[];
  dfm: IbomDfmItem[];
}

function flattenPts(pts: Pt[]): number[] {
  const out: number[] = new Array(pts.length * 2);
  for (let i = 0; i < pts.length; i++) {
    out[i * 2] = nmToMm(pts[i]![0]);
    out[i * 2 + 1] = nmToMm(pts[i]![1]);
  }
  return out;
}

function resolveOutline(board: BoardIrV1): BoardOutlineIr {
  if (board.outline) {
    const o = board.outline;
    return {
      ...o,
      width_nm: o.width_nm ?? 50_000_000,
      height_nm: o.height_nm ?? 40_000_000,
      corner_radius_nm: o.corner_radius_nm ?? 0,
      thickness_nm: o.thickness_nm ?? 1_600_000,
      copper_oz: o.copper_oz ?? 1,
      layer_count: o.layer_count ?? 2,
      stackup: o.stackup ?? `${o.layer_count ?? 2}l`,
      dielectrics: Array.isArray(o.dielectrics) ? o.dielectrics : [],
      outer: Array.isArray(o.outer) ? o.outer : [],
      cutouts: Array.isArray(o.cutouts) ? o.cutouts : [],
      vscore_lines: Array.isArray(o.vscore_lines) ? o.vscore_lines : [],
    };
  }
  // Derive sensible fallback bounds from geometry if outline is omitted
  let minX = Number.POSITIVE_INFINITY;
  let minY = Number.POSITIVE_INFINITY;
  let maxX = Number.NEGATIVE_INFINITY;
  let maxY = Number.NEGATIVE_INFINITY;
  const expand = (p: Pt) => {
    if (!Array.isArray(p) || p.length < 2) return;
    if (p[0] < minX) minX = p[0];
    if (p[1] < minY) minY = p[1];
    if (p[0] > maxX) maxX = p[0];
    if (p[1] > maxY) maxY = p[1];
  };
  for (const c of board.components) {
    if (Array.isArray(c.pos)) expand(c.pos);
    for (const p of c.pads ?? []) if (Array.isArray(p.world_pos)) expand(p.world_pos);
  }
  for (const t of board.tracks) {
    if (Array.isArray(t.a)) expand(t.a);
    if (Array.isArray(t.b)) expand(t.b);
  }
  for (const v of getAllVias(board)) {
    if (Array.isArray(v.pos)) expand(v.pos);
  }
  if (!Number.isFinite(minX)) {
    minX = 0;
    minY = 0;
    maxX = 50_000_000;
    maxY = 40_000_000;
  } else {
    minX -= 3_000_000;
    minY -= 3_000_000;
    maxX += 3_000_000;
    maxY += 3_000_000;
  }
  const w = Math.max(10_000_000, maxX - minX);
  const h = Math.max(10_000_000, maxY - minY);
  return {
    width_nm: w,
    height_nm: h,
    corner_radius_nm: 0,
    thickness_nm: 1_600_000,
    copper_oz: 1,
    layer_count: 2,
    stackup: "2l",
    dielectrics: [{ thickness_nm: 1_530_000, er_x100: 450, is_core: true }],
    outer: [
      [minX, minY],
      [minX + w, minY],
      [minX + w, minY + h],
      [minX, minY + h],
    ],
    cutouts: [],
    vscore_lines: [],
  };
}

function findPin1WorldMm(comp: ComponentIr): [number, number] | null {
  const pads = Array.isArray(comp.pads) ? comp.pads : [];
  if (pads.length === 0) return null;
  const preferred = pads.find((p) => {
    const id = (p.id ?? "").toUpperCase();
    return id === "1" || id === "A1" || id === "K" || id === "C" || id === "A";
  });
  const target = preferred ?? (pads.length >= 3 ? pads[0] : undefined);
  if (!target || !Array.isArray(target.world_pos)) return null;
  return [nmToMm(target.world_pos[0]), nmToMm(target.world_pos[1])];
}

function encodePadShape(shape: PadIr["shape"]): string {
  switch (shape) {
    case "rounded_rect":
      return "rr";
    case "circle":
      return "c";
    case "obround":
      return "o";
    case "rect":
    default:
      return "r";
  }
}

function encodeHoleType(ht: PadIr["hole_type"]): string {
  switch (ht) {
    case "pth":
      return "p";
    case "npth":
      return "np";
    case "none":
    default:
      return "n";
  }
}

function encodeViaKind(kind: ViaKind): number {
  switch (kind) {
    case "blind":
      return 1;
    case "buried":
      return 2;
    case "micro":
      return 3;
    case "through":
    default:
      return 0;
  }
}

function inferLayerCount(board: BoardIrV1, outline: BoardOutlineIr): number {
  let lc = Math.max(2, Math.min(8, Math.trunc(outline.layer_count || 2)));
  const bumpLayer = (layer: LayerName | null | undefined) => {
    if (typeof layer !== "string") return;
    if (layer.startsWith("in")) {
      const idx = parseInt(layer.slice(2), 10);
      if (Number.isFinite(idx) && idx >= 1 && idx <= 6) {
        lc = Math.max(lc, idx + 2);
      }
    }
  };
  for (const t of board.tracks) bumpLayer(t.layer);
  for (const p of board.pours) bumpLayer(p.layer);
  for (const v of getAllVias(board)) {
    bumpLayer(v.start_layer ?? "top");
    bumpLayer(v.end_layer ?? "bottom");
  }
  return Math.max(2, Math.min(8, lc));
}

function collectAllVias(board: BoardIrV1): ViaIr[] {
  const base = getAllVias(board);
  if (board.all_vias && board.all_vias.length > 0) {
    return base;
  }
  // If `all_vias` wasn't pre-populated, also merge component thermal_vias deterministically
  const seen = new Set<string>();
  const out: ViaIr[] = [];
  for (const v of base) {
    if (!Array.isArray(v.pos)) continue;
    const key = `${v.pos[0]}|${v.pos[1]}|${v.drill_nm ?? 0}|${v.start_layer ?? "top"}|${v.end_layer ?? "bottom"}`;
    if (!seen.has(key)) {
      seen.add(key);
      out.push(v);
    }
  }
  for (const comp of board.components) {
    if (!comp.thermal_vias || comp.thermal_vias.length === 0) continue;
    const isBottom = comp.side === "bottom";
    const cPos: Pt = Array.isArray(comp.pos) ? comp.pos : [0, 0];
    for (const tv of comp.thermal_vias) {
      if (!Array.isArray(tv.local_pos)) continue;
      const wp = localToBoard(tv.local_pos, cPos, comp.rot_mdeg ?? 0, isBottom);
      const key = `${wp[0]}|${wp[1]}|${tv.drill_nm}|top|bottom`;
      if (!seen.has(key)) {
        seen.add(key);
        out.push({
          pos: wp,
          drill_nm: tv.drill_nm,
          outer_dia_nm: tv.outer_dia_nm,
          net: tv.net,
          origin: "thermal",
          tented_top: tv.tented_top,
          tented_bottom: tv.tented_bottom,
          locked: false,
          start_layer: "top",
          end_layer: "bottom",
          kind: "through",
          filled_capped: false,
        });
      }
    }
  }
  return out;
}

/** Build the deterministic, compact `IbomPayload` from `BoardIrV1`. */
export function buildIbomData(board: BoardIrV1): IbomPayload {
  const outline = resolveOutline(board);
  const layerCount = inferLayerCount(board, outline);
  const layers = activeCopperLayers(layerCount);
  const layerIdxMap = new Map<LayerName, number>();
  layers.forEach((l, idx) => layerIdxMap.set(l, idx));
  const resolveLayerIdx = (l: LayerName): number => layerIdxMap.get(l) ?? 0;

  // Outline bounds
  let minXNm = 0;
  let minYNm = 0;
  let maxXNm = Math.max(1_000_000, outline.width_nm);
  let maxYNm = Math.max(1_000_000, outline.height_nm);
  let outerPts: Pt[] = Array.isArray(outline.outer) ? outline.outer : [];
  if (outerPts.length >= 3) {
    minXNm = Number.POSITIVE_INFINITY;
    minYNm = Number.POSITIVE_INFINITY;
    maxXNm = Number.NEGATIVE_INFINITY;
    maxYNm = Number.NEGATIVE_INFINITY;
    for (const p of outerPts) {
      if (p[0] < minXNm) minXNm = p[0];
      if (p[1] < minYNm) minYNm = p[1];
      if (p[0] > maxXNm) maxXNm = p[0];
      if (p[1] > maxYNm) maxYNm = p[1];
    }
  } else {
    outerPts = [
      [0, 0],
      [maxXNm, 0],
      [maxXNm, maxYNm],
      [0, maxYNm],
    ];
  }

  // Unified net registry across nets, pads, tracks, vias, pours
  const netPower = new Map<string, boolean>();
  const netPadCnt = new Map<string, number>();
  const netTrackCnt = new Map<string, number>();
  const netViaCnt = new Map<string, number>();
  const touchNet = (name: string | null | undefined) => {
    if (!name || name.trim() === "") return;
    if (!netPower.has(name)) netPower.set(name, false);
  };
  for (const n of board.nets) {
    touchNet(n.name);
    if (n.power_source) netPower.set(n.name, true);
  }
  const sortedComps = [...board.components].sort((a, b) => cmpNaturalRef(a.refdes ?? "", b.refdes ?? ""));
  for (const c of sortedComps) {
    for (const p of c.pads ?? []) {
      if (p.net) {
        touchNet(p.net);
        netPadCnt.set(p.net, (netPadCnt.get(p.net) ?? 0) + 1);
      }
    }
  }
  for (const t of board.tracks) {
    if (t.net) {
      touchNet(t.net);
      netTrackCnt.set(t.net, (netTrackCnt.get(t.net) ?? 0) + 1);
    }
  }
  const allVias = collectAllVias(board);
  for (const v of allVias) {
    if (v.net) {
      touchNet(v.net);
      netViaCnt.set(v.net, (netViaCnt.get(v.net) ?? 0) + 1);
    }
  }
  for (const pr of board.pours) {
    if (pr.net) touchNet(pr.net);
  }

  const sortedNetNames = Array.from(netPower.keys()).sort(cmpAscii);
  const netIdxMap = new Map<string, number>();
  const nets: IbomNetData[] = sortedNetNames.map((name, idx) => {
    netIdxMap.set(name, idx);
    return {
      n: name,
      p: netPadCnt.get(name) ?? 0,
      t: netTrackCnt.get(name) ?? 0,
      v: netViaCnt.get(name) ?? 0,
      pwr: netPower.get(name) ? 1 : 0,
    };
  });
  const resolveNetIdx = (name: string | null | undefined): number => {
    if (!name) return -1;
    const idx = netIdxMap.get(name);
    return idx === undefined ? -1 : idx;
  };

  // Components + RefDes lookup for DFM pin fallback
  const compPosByRef = new Map<string, [number, number]>();
  const comps: IbomComponentData[] = sortedComps.map((c) => {
    const isBottom = c.side === "bottom";
    const cPos: Pt = Array.isArray(c.pos) ? c.pos : [0, 0];
    const cx = nmToMm(cPos[0]);
    const cy = nmToMm(cPos[1]);
    const refdes = c.refdes ?? "";
    compPosByRef.set(refdes, [cx, cy]);

    const silk: CompactSilk[] = [];
    for (const sk of c.silk ?? []) {
      if (sk.kind === "line") {
        if (!Array.isArray(sk.a) || !Array.isArray(sk.b)) continue;
        const wa = localToBoard(sk.a, cPos, c.rot_mdeg ?? 0, isBottom);
        const wb = localToBoard(sk.b, cPos, c.rot_mdeg ?? 0, isBottom);
        silk.push([0, nmToMm(wa[0]), nmToMm(wa[1]), nmToMm(wb[0]), nmToMm(wb[1]), nmToMm(sk.width_nm ?? 0)]);
      } else {
        if (!Array.isArray(sk.center)) continue;
        const wc = localToBoard(sk.center, cPos, c.rot_mdeg ?? 0, isBottom);
        silk.push([1, nmToMm(wc[0]), nmToMm(wc[1]), nmToMm(sk.radius_nm ?? 0), nmToMm(sk.width_nm ?? 0), sk.filled ? 1 : 0]);
      }
    }

    const pads: CompactPad[] = (c.pads ?? []).map((p) => {
      const wp: Pt = Array.isArray(p.world_pos) ? p.world_pos : Array.isArray(p.pos) ? p.pos : [0, 0];
      const sz = Array.isArray(p.size) ? p.size : [0, 0];
      return [
        p.id ?? "",
        nmToMm(wp[0]),
        nmToMm(wp[1]),
        nmToMm(sz[0] ?? 0),
        nmToMm(sz[1] ?? 0),
        mdegToDeg(p.world_rot_mdeg ?? 0),
        encodePadShape(p.shape),
        nmToMm(p.radius_nm ?? 0),
        encodeHoleType(p.hole_type),
        nmToMm(p.drill_nm ?? 0),
        Array.isArray(p.slot_nm) ? nmToMm(p.slot_nm[0]) : 0,
        Array.isArray(p.slot_nm) ? nmToMm(p.slot_nm[1]) : 0,
        resolveNetIdx(p.net),
      ];
    });

    return {
      r: refdes,
      v: c.value || "-",
      f: c.footprint_name ?? "",
      l: c.lcsc ?? "",
      m: c.mpn ?? "",
      s: isBottom ? "bottom" : "top",
      mt: c.mount_type ?? "smd",
      dnp: c.dnp ? 1 : 0,
      x: cx,
      y: cy,
      rot: mdegToDeg(c.rot_mdeg ?? 0),
      cy: flattenPts(compRectWorldPoly(c, c.courtyard ?? c.body)),
      bd: flattenPts(compRectWorldPoly(c, c.body)),
      p1: findPin1WorldMm(c),
      sk: silk,
      pads,
    };
  });

  // Tracks (sorted deterministically)
  const tracks: CompactTrack[] = board.tracks
    .filter((t) => Array.isArray(t.a) && Array.isArray(t.b))
    .map((t): CompactTrack => [
      resolveLayerIdx(t.layer ?? "top"),
      nmToMm(t.a[0]),
      nmToMm(t.a[1]),
      nmToMm(t.b[0]),
      nmToMm(t.b[1]),
      nmToMm(t.width_nm ?? 0),
      resolveNetIdx(t.net),
    ])
    .sort(
      (a, b) =>
        a[0] - b[0] ||
        a[6] - b[6] ||
        a[1] - b[1] ||
        a[2] - b[2] ||
        a[3] - b[3] ||
        a[4] - b[4] ||
        a[5] - b[5],
    );

  // Vias (sorted deterministically)
  const vias: CompactVia[] = allVias
    .filter((v) => Array.isArray(v.pos))
    .map((v): CompactVia => [
      nmToMm(v.pos[0]),
      nmToMm(v.pos[1]),
      nmToMm(v.outer_dia_nm ?? 0),
      nmToMm(v.drill_nm ?? 0),
      resolveNetIdx(v.net),
      encodeViaKind(v.kind ?? "through"),
      resolveLayerIdx(v.start_layer ?? "top"),
      resolveLayerIdx(v.end_layer ?? "bottom"),
      (v.tented_top ? 1 : 0) | (v.tented_bottom ? 2 : 0),
    ])
    .sort(
      (a, b) =>
        a[5] - b[5] ||
        a[0] - b[0] ||
        a[1] - b[1] ||
        a[3] - b[3] ||
        a[2] - b[2] ||
        a[4] - b[4] ||
        a[6] - b[6] ||
        a[7] - b[7] ||
        a[8] - b[8],
    );

  // Copper Pours
  const pours: CompactPour[] = [];
  for (const pr of board.pours) {
    const li = resolveLayerIdx(pr.layer ?? "top");
    const ni = resolveNetIdx(pr.net);
    for (const sh of pr.shapes ?? []) {
      if (!Array.isArray(sh.outer) || sh.outer.length < 3) continue;
      pours.push([
        li,
        ni,
        flattenPts(sh.outer),
        (Array.isArray(sh.holes) ? sh.holes : []).filter((h) => Array.isArray(h) && h.length >= 3).map(flattenPts),
      ]);
    }
  }
  pours.sort((a, b) => a[0] - b[0] || a[1] - b[1] || (a[2][0] ?? 0) - (b[2][0] ?? 0));

  // BOM Grouping: Value + Footprint + LCSC + MPN + Side + Mount + DNP
  const bomMap = new Map<string, IbomBomRow>();
  let totalPopulated = 0;
  let totalDnp = 0;
  comps.forEach((c, compIdx) => {
    if (c.dnp) totalDnp++;
    else totalPopulated++;
    const rawKey = JSON.stringify([c.dnp, c.v, c.f, c.l, c.m, c.s, c.mt]);
    let row = bomMap.get(rawKey);
    if (!row) {
      row = {
        k: deterministicHashHex(rawKey).slice(0, 12),
        qty: 0,
        refs: [],
        v: c.v,
        f: c.f,
        l: c.l,
        m: c.m,
        s: c.s,
        mt: c.mt,
        dnp: c.dnp,
      };
      bomMap.set(rawKey, row);
    }
    row.qty++;
    row.refs.push(compIdx);
  });
  const bom = Array.from(bomMap.values()).sort((a, b) => {
    if (a.dnp !== b.dnp) return a.dnp - b.dnp;
    const ra = comps[a.refs[0]!]?.r ?? "";
    const rb = comps[b.refs[0]!]?.r ?? "";
    return cmpNaturalRef(ra, rb);
  });

  // DFM Findings from existing manufacturing rule pack
  const violations: PluginDrcViolation[] = runDfmChecks(board);
  let dfmErr = 0;
  let dfmWarn = 0;
  const dfm: IbomDfmItem[] = violations.map((v) => {
    if (v.severity === "error") dfmErr++;
    else dfmWarn++;
    let x: number | null = v.pos ? nmToMm(v.pos[0]) : null;
    let y: number | null = v.pos ? nmToMm(v.pos[1]) : null;
    if ((x === null || y === null) && v.refdes) {
      const fb = compPosByRef.get(v.refdes);
      if (fb) {
        x = fb[0];
        y = fb[1];
      }
    }
    return {
      sev: v.severity,
      code: v.code,
      msg: v.message,
      hint: v.hint ?? "",
      layer: v.layer ?? "",
      x,
      y,
      ref: v.refdes ?? "",
      pad: v.pad_id ?? "",
      net: v.net ?? "",
    };
  });

  const payload: IbomPayload = {
    meta: {
      w: nmToMm(maxXNm - minXNm),
      h: nmToMm(maxYNm - minYNm),
      th: nmToMm(outline.thickness_nm),
      oz: outline.copper_oz,
      lc: layerCount,
      stackup: outline.stackup || `${layerCount}L`,
      rules: board.rules?.name || "default",
      hash: "",
      parts: totalPopulated,
      dnp: totalDnp,
      nets: nets.length,
      vias: vias.length,
      tracks: tracks.length,
      dfmErr,
      dfmWarn,
    },
    layers,
    outline: {
      minX: nmToMm(minXNm),
      minY: nmToMm(minYNm),
      maxX: nmToMm(maxXNm),
      maxY: nmToMm(maxYNm),
      cr: nmToMm(outline.corner_radius_nm),
      outer: flattenPts(outerPts),
      cutouts: (Array.isArray(outline.cutouts) ? outline.cutouts : []).filter((c) => Array.isArray(c) && c.length >= 3).map(flattenPts),
      vscores: (Array.isArray(outline.vscore_lines) ? outline.vscore_lines : [])
        .filter((pair) => Array.isArray(pair) && Array.isArray(pair[0]) && Array.isArray(pair[1]))
        .map(([a, b]) => [
          nmToMm(a[0]),
          nmToMm(a[1]),
          nmToMm(b[0]),
          nmToMm(b[1]),
        ]),
    },
    nets,
    comps,
    tracks,
    vias,
    pours,
    bom,
    dfm,
  };

  payload.meta.hash = deterministicHashHex(JSON.stringify(payload));
  return payload;
}

// ---------------------------------------------------------------------------
// Self-Contained HTML5 / CSS / JS Template
// ---------------------------------------------------------------------------

const IBOM_CSS = `
:root{
  --bg:#0b1120;--panel:#111827;--panel2:#182235;--border:#26334d;
  --text:#e2e8f0;--muted:#94a3b8;--accent:#38bdf8;--accent-bg:rgba(56,189,248,.14);
  --ok:#22c55e;--warn:#f59e0b;--err:#ef4444;--chip:#1e293b;--row-hover:#1b2840;
  --row-sel:#153352;--canvas:#070c17;--shadow:0 8px 24px rgba(0,0,0,.45);
}
html[data-theme="light"]{
  --bg:#f1f5f9;--panel:#ffffff;--panel2:#f8fafc;--border:#cbd5e1;
  --text:#0f172a;--muted:#475569;--accent:#0284c7;--accent-bg:rgba(2,132,199,.12);
  --ok:#16a34a;--warn:#d97706;--err:#dc2626;--chip:#e2e8f0;--row-hover:#f1f5f9;
  --row-sel:#dbeafe;--canvas:#e2e8f0;--shadow:0 8px 24px rgba(15,23,42,.15);
}
*{box-sizing:border-box}
html,body{margin:0;padding:0;height:100%;overflow:hidden;background:var(--bg);color:var(--text);
  font:13px/1.4 ui-sans-serif,system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
.mono{font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace}
.app{display:flex;flex-direction:column;height:100vh;height:100dvh;width:100vw}
.topbar{display:flex;align-items:center;gap:8px;padding:6px 10px;background:var(--panel);
  border-bottom:1px solid var(--border);flex-wrap:wrap;z-index:20;flex-shrink:0}
.mobile-nav{display:none;background:var(--panel2);border-bottom:1px solid var(--border);flex-shrink:0;z-index:19}
.mnav-btn{flex:1;border:0;background:transparent;color:var(--muted);padding:8px 4px;font-size:12px;font-weight:600;
  cursor:pointer;border-bottom:2px solid transparent;display:flex;align-items:center;justify-content:center;gap:4px;white-space:nowrap}
.mnav-btn.active{color:var(--accent);border-bottom-color:var(--accent);background:var(--panel)}
.mnav-btn.active .badge{background:var(--accent-bg);color:var(--accent)}
.mobile-show-board{display:none;flex-shrink:0}
.brand{display:flex;align-items:center;gap:6px;font-weight:700;font-size:14px;letter-spacing:.2px}
.brand-dot{width:9px;height:9px;border-radius:50%;background:var(--accent);box-shadow:0 0 8px var(--accent)}
.meta-chips{display:flex;gap:5px;flex-wrap:wrap;align-items:center}
.chip{background:var(--chip);border:1px solid var(--border);border-radius:5px;padding:2px 6px;
  font-size:11px;color:var(--muted);white-space:nowrap}
.chip strong{color:var(--text);font-weight:600}
.chip.err{color:var(--err);border-color:rgba(239,68,68,.45);background:rgba(239,68,68,.1)}
.chip.warn{color:var(--warn);border-color:rgba(245,158,11,.45);background:rgba(245,158,11,.1)}
.chip.ok{color:var(--ok);border-color:rgba(34,197,94,.4);background:rgba(34,197,94,.1)}
.spacer{flex:1}
.btn-group{display:inline-flex;border:1px solid var(--border);border-radius:6px;overflow:hidden;background:var(--panel2)}
.btn{appearance:none;border:0;background:transparent;color:var(--text);padding:4px 9px;font-size:12px;
  cursor:pointer;display:inline-flex;align-items:center;gap:4px;white-space:nowrap;transition:background .12s}
.btn:hover{background:var(--row-hover)}
.btn.active{background:var(--accent);color:#fff;font-weight:600}
.btn.standalone{border:1px solid var(--border);border-radius:6px;background:var(--panel2)}
.btn.standalone.active{background:var(--accent-bg);border-color:var(--accent);color:var(--accent)}
.main{display:flex;flex:1;min-height:0;overflow:hidden}
.sidebar{width:460px;min-width:300px;max-width:60vw;display:flex;flex-direction:column;
  background:var(--panel);border-right:1px solid var(--border);min-height:0}
.search-wrap{display:flex;align-items:center;gap:6px;padding:8px 10px;border-bottom:1px solid var(--border);background:var(--panel2)}
.search-box{position:relative;flex:1;display:flex;align-items:center}
.search-box input{width:100%;background:var(--bg);color:var(--text);border:1px solid var(--border);
  border-radius:6px;padding:6px 28px 6px 9px;font-size:12.5px;outline:none}
.search-box input:focus{border-color:var(--accent)}
.search-clear{position:absolute;right:6px;border:0;background:transparent;color:var(--muted);
  cursor:pointer;font-size:14px;padding:2px 4px;display:none}
.search-clear.vis{display:block}
.progress-bar-wrap{padding:7px 10px;border-bottom:1px solid var(--border);background:var(--panel)}
.progress-head{display:flex;justify-content:space-between;align-items:center;font-size:11.5px;margin-bottom:4px;color:var(--muted)}
.progress-head strong{color:var(--text)}
.progress-track{height:6px;border-radius:99px;background:var(--chip);overflow:hidden;display:flex}
.progress-fill-placed{background:var(--ok);transition:width .18s}
.progress-fill-sourced{background:rgba(56,189,248,.45);transition:width .18s}
.link-btn{border:0;background:none;color:var(--muted);font-size:11px;cursor:pointer;text-decoration:underline;padding:0}
.link-btn:hover{color:var(--text)}
.tabs{display:flex;border-bottom:1px solid var(--border);background:var(--panel2)}
.tab{flex:1;border:0;background:transparent;color:var(--muted);padding:7px 8px;font-size:12px;font-weight:600;
  cursor:pointer;border-bottom:2px solid transparent;display:flex;align-items:center;justify-content:center;gap:5px}
.tab:hover{color:var(--text)}
.tab.active{color:var(--accent);border-bottom-color:var(--accent);background:var(--panel)}
.badge{font-size:10.5px;padding:1px 5px;border-radius:99px;background:var(--chip);color:var(--muted)}
.tab.active .badge{background:var(--accent-bg);color:var(--accent)}
.pane-body{flex:1;overflow:auto;min-height:0}
table{width:100%;border-collapse:collapse;font-size:12px}
thead th{position:sticky;top:0;z-index:5;background:var(--panel2);color:var(--muted);font-weight:600;
  text-align:left;padding:6px 6px;border-bottom:1px solid var(--border);font-size:11px;white-space:nowrap}
tbody tr{border-bottom:1px solid var(--border);cursor:pointer;transition:background .08s}
tbody tr:hover{background:var(--row-hover)}
tbody tr.selected{background:var(--row-sel)}
tbody tr.placed-row{opacity:.68}
tbody tr.dnp-row td{color:var(--muted)}
td{padding:5px 6px;vertical-align:top}
.cb-cell{width:28px;text-align:center}
.cb-cell input{cursor:pointer;accent-color:var(--ok);width:14px;height:14px;margin:1px 0 0}
.cb-src input{accent-color:var(--accent)}
.exp-btn{border:0;background:transparent;color:var(--muted);cursor:pointer;padding:0 3px;font-size:11px;line-height:1}
.exp-btn:hover{color:var(--text)}
.ref-chips{display:flex;flex-wrap:wrap;gap:3px;margin-top:4px}
.ref-chip{font-size:11px;padding:1px 5px;border-radius:4px;border:1px solid var(--border);
  background:var(--chip);color:var(--text);cursor:pointer}
.ref-chip:hover,.ref-chip.active{border-color:var(--accent);background:var(--accent-bg);color:var(--accent)}
.side-pill{font-size:10px;padding:1px 5px;border-radius:4px;font-weight:700;text-transform:uppercase}
.side-top{background:rgba(239,68,68,.18);color:#f87171}
.side-bot{background:rgba(59,130,246,.18);color:#60a5fa}
html[data-theme="light"] .side-top{color:#dc2626}
html[data-theme="light"] .side-bot{color:#2563eb}
.dnp-pill{font-size:10px;padding:1px 4px;border-radius:3px;background:rgba(239,68,68,.16);color:var(--err);font-weight:700;margin-left:3px}
.net-row,.dfm-row{padding:7px 10px;border-bottom:1px solid var(--border);cursor:pointer;transition:background .08s}
.net-row:hover,.dfm-row:hover{background:var(--row-hover)}
.net-row.selected,.dfm-row.selected{background:var(--row-sel)}
.net-head{display:flex;align-items:center;justify-content:space-between;gap:6px}
.net-name{font-weight:600;word-break:break-all}
.net-stats{font-size:11px;color:var(--muted);display:flex;gap:8px;margin-top:2px}
.pwr-pill{font-size:9.5px;padding:1px 4px;border-radius:3px;background:rgba(245,158,11,.2);color:var(--warn);font-weight:700}
.dfm-head{display:flex;align-items:center;gap:6px;margin-bottom:2px}
.sev-pill{font-size:10px;padding:1px 5px;border-radius:3px;font-weight:700;text-transform:uppercase}
.sev-error{background:rgba(239,68,68,.2);color:var(--err)}
.sev-warning{background:rgba(245,158,11,.2);color:var(--warn)}
.dfm-msg{font-size:12px;color:var(--text)}
.dfm-hint{font-size:11px;color:var(--muted);margin-top:2px}
.empty-msg{padding:24px 14px;text-align:center;color:var(--muted);font-size:12.5px}
.viewport-col{flex:1;display:flex;flex-direction:column;min-width:0;min-height:0;position:relative;background:var(--canvas)}
.layer-bar{display:flex;align-items:center;gap:5px;padding:5px 8px;background:var(--panel2);
  border-bottom:1px solid var(--border);flex-wrap:wrap;z-index:10}
.layer-btn{display:inline-flex;align-items:center;gap:4px;border:1px solid var(--border);border-radius:5px;
  background:var(--panel);color:var(--muted);padding:2px 7px;font-size:11px;cursor:pointer;opacity:.55;transition:all .12s}
.layer-btn.on{opacity:1;color:var(--text);border-color:var(--accent);background:var(--accent-bg)}
.swatch{width:8px;height:8px;border-radius:2px;display:inline-block}
.canvas-wrap{flex:1;position:relative;overflow:hidden;min-height:0}
#pcb-canvas{display:block;width:100%;height:100%;cursor:grab;touch-action:none;user-select:none;-webkit-user-select:none}
#pcb-canvas.dragging{cursor:grabbing}
.hud-tooltip{position:absolute;top:10px;right:10px;width:270px;max-width:calc(100% - 20px);
  background:var(--panel);border:1px solid var(--border);border-radius:8px;padding:9px 11px;
  box-shadow:var(--shadow);z-index:15;display:none;font-size:12px}
.hud-tooltip.vis{display:block}
.hud-title{display:flex;align-items:center;justify-content:space-between;gap:6px;font-weight:700;font-size:13px;
  margin-bottom:5px;padding-bottom:5px;border-bottom:1px solid var(--border)}
.hud-kv{display:grid;grid-template-columns:76px 1fr;gap:3px 6px;font-size:11.5px}
.hud-k{color:var(--muted)}
.hud-v{color:var(--text);word-break:break-word}
.hud-net-btn{border:1px solid var(--accent);background:var(--accent-bg);color:var(--accent);border-radius:4px;
  padding:1px 5px;font-size:11px;cursor:pointer;font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace}
.hud-net-btn:hover{background:var(--accent);color:#fff}
.statusbar{display:flex;align-items:center;justify-content:space-between;gap:10px;padding:4px 10px;
  background:var(--panel);border-top:1px solid var(--border);font-size:11px;color:var(--muted);flex-wrap:wrap}
.via-legend{position:absolute;bottom:10px;right:10px;background:var(--panel);border:1px solid var(--border);
  border-radius:6px;padding:4px 8px;font-size:10.5px;color:var(--muted);display:flex;gap:8px;
  align-items:center;opacity:.9;pointer-events:none}
.via-dot{width:8px;height:8px;border-radius:50%;display:inline-block;margin-right:3px;vertical-align:middle}
.sel-banner{display:none;align-items:center;gap:6px;padding:2px 7px;border-radius:5px;
  background:var(--accent-bg);border:1px solid var(--accent);color:var(--accent);font-size:11px}
.sel-banner.vis{display:inline-flex}
@media (max-width:900px){
  .topbar{flex-wrap:nowrap;overflow-x:auto;gap:5px;padding:5px 8px;-webkit-overflow-scrolling:touch;scrollbar-width:none}
  .topbar::-webkit-scrollbar,.layer-bar::-webkit-scrollbar{display:none}
  .meta-chips,.spacer,#zoom-label,.kbd-hints,.sidebar .tabs{display:none}
  .brand{font-size:13px;flex-shrink:0}
  .btn-group,.btn.standalone{flex-shrink:0}
  .btn{padding:4px 7px;font-size:11.5px}
  .mobile-nav{display:flex}
  .main{flex-direction:column;flex:1;min-height:0;overflow:hidden}
  .app[data-mobile-view="board"] .sidebar{display:none}
  .app[data-mobile-view="board"] .viewport-col{display:flex;flex:1;min-height:0;height:auto;width:100%}
  .app:not([data-mobile-view="board"]) .viewport-col{display:none}
  .app:not([data-mobile-view="board"]) .sidebar{display:flex;flex:1;width:100%;max-width:100%;min-width:0;height:auto;min-height:0;border-right:0;border-top:0}
  .layer-bar{flex-wrap:nowrap;overflow-x:auto;-webkit-overflow-scrolling:touch;scrollbar-width:none;flex-shrink:0;padding:5px 8px}
  .layer-btn{flex-shrink:0;white-space:nowrap;padding:4px 8px}
  .pane-body{flex:1;min-height:0;overflow-y:auto;overflow-x:auto;-webkit-overflow-scrolling:touch;touch-action:pan-y pan-x}
  td,thead th{padding:6px 5px}
  .cb-cell input{width:17px;height:17px}
  .mobile-show-board.vis{display:inline-flex}
  .statusbar{padding:3px 8px;font-size:10.5px}
  .via-legend{bottom:6px;right:6px;padding:3px 6px;font-size:9.5px;gap:5px}
}
`;

const IBOM_JS = `
(function(){
"use strict";
const DATA = JSON.parse(document.getElementById("ibom-data").textContent);

const LAYER_LABELS = {
  top:"F.Cu", bottom:"B.Cu",
  in1:"In1.Cu", in2:"In2.Cu", in3:"In3.Cu", in4:"In4.Cu", in5:"In5.Cu", in6:"In6.Cu"
};
const VIA_KIND_NAMES = ["Through","Blind","Buried","Microvia"];
const PAD_SHAPE_NAMES = {r:"Rect", rr:"RoundRect", c:"Circle", o:"Obround"};
const HOLE_TYPE_NAMES = {n:"SMD", p:"PTH", np:"NPTH"};

const PALETTES = {
  dark: {
    bg:"#070c17", boardFill:"#0d1e1b", boardEdge:"#eab308", cutoutFill:"#070c17",
    cutoutStroke:"#94a3b8", vscore:"#e879f9", grid:"rgba(148,163,184,0.06)",
    silk:"#e2e8f0", bodyFill:"rgba(30,41,59,0.58)", bodyStroke:"#94a3b8",
    dnpStroke:"#ef4444", dnpFill:"rgba(239,68,68,0.14)", courtyard:"rgba(148,163,184,0.42)",
    refText:"#f8fafc", pin1:"#38bdf8", drill:"#070c17", pthRing:"#eab308", npthRing:"#94a3b8",
    netHi:"#fde047", netHalo:"rgba(253,224,71,0.38)", spotStroke:"#22d3ee",
    spotFill:"rgba(34,211,238,0.18)", placedStroke:"#22c55e",
    dfmErr:"#ef4444", dfmWarn:"#f59e0b",
    layers:{top:"#ef4444",bottom:"#3b82f6",in1:"#f59e0b",in2:"#10b981",in3:"#a855f7",in4:"#06b6d4",in5:"#ec4899",in6:"#84cc16"},
    via:{0:"#cbd5e1",1:"#f59e0b",2:"#a855f7",3:"#06b6d4"}
  },
  light: {
    bg:"#e2e8f0", boardFill:"#f0fdf4", boardEdge:"#0f172a", cutoutFill:"#e2e8f0",
    cutoutStroke:"#64748b", vscore:"#a21caf", grid:"rgba(15,23,42,0.06)",
    silk:"#1e293b", bodyFill:"rgba(241,245,249,0.78)", bodyStroke:"#475569",
    dnpStroke:"#dc2626", dnpFill:"rgba(220,38,38,0.12)", courtyard:"rgba(100,116,139,0.55)",
    refText:"#0f172a", pin1:"#0284c7", drill:"#f8fafc", pthRing:"#ca8a04", npthRing:"#475569",
    netHi:"#f97316", netHalo:"rgba(249,115,22,0.32)", spotStroke:"#0284c7",
    spotFill:"rgba(2,132,199,0.16)", placedStroke:"#16a34a",
    dfmErr:"#dc2626", dfmWarn:"#d97706",
    layers:{top:"#dc2626",bottom:"#2563eb",in1:"#d97706",in2:"#059669",in3:"#7c3aed",in4:"#0891b2",in5:"#db2777",in6:"#65a30d"},
    via:{0:"#475569",1:"#d97706",2:"#7c3aed",3:"#0891b2"}
  }
};

function esc(s){
  return String(s == null ? "" : s)
    .replace(/&/g,"&amp;").replace(/</g,"&lt;").replace(/>/g,"&gt;")
    .replace(/"/g,"&quot;").replace(/'/g,"&#39;");
}

// Precompute searchable net strings per component + BOM group lookup
const compNetSet = DATA.comps.map(c => {
  const s = new Set();
  for(const p of c.pads){ if(p[12] >= 0) s.add(DATA.nets[p[12]].n); }
  return s;
});
const compToBomIdx = new Int32Array(DATA.comps.length).fill(-1);
DATA.bom.forEach((row, bi) => { for(const ci of row.refs) compToBomIdx[ci] = bi; });

// State & localStorage persistence
const STORAGE_KEY = "tracera_ibom_v1_" + DATA.meta.hash;
const THEME_KEY = "tracera_ibom_theme";
function loadChecks(){
  try {
    const raw = localStorage.getItem(STORAGE_KEY);
    if(!raw) return {s:{},p:{}};
    const obj = JSON.parse(raw);
    return { s: obj && obj.s && typeof obj.s === "object" ? obj.s : {}, p: obj && obj.p && typeof obj.p === "object" ? obj.p : {} };
  } catch(_) { return {s:{},p:{}}; }
}
function saveChecks(){
  try { localStorage.setItem(STORAGE_KEY, JSON.stringify(state.checks)); } catch(_){}
}

const innerLayers = DATA.layers.filter(l => l.startsWith("in"));
const visLayers = {};
for(const l of DATA.layers) visLayers[l] = true;

const state = {
  theme: (function(){ try { return localStorage.getItem(THEME_KEY) === "light" ? "light" : "dark"; } catch(_) { return "dark"; } })(),
  view: "front", // "front" | "both" | "back"
  tab: "bom",    // "bom" | "nets" | "dfm"
  mobileView: "board", // "board" | "bom" | "nets" | "dfm"
  query: "",
  autoPan: true,
  vis: {
    layers: visLayers,
    silk: true,
    courtyard: true,
    vias: true,
    outline: true,
    dfm: false
  },
  expandedBom: new Set(),
  selectedBomIdx: -1,
  spotlightComps: new Set(),
  highlightNetIdx: -1,
  selectedDfmIdx: -1,
  pinnedInspect: null,
  hoverInspect: null,
  checks: loadChecks(),
  cam: { x: 0, y: 0, zoom: 10 },
  mouseBoard: null
};

// DOM references
const appEl = document.getElementById("app");
const canvas = document.getElementById("pcb-canvas");
const ctx = canvas.getContext("2d");
const searchInput = document.getElementById("search-input");
const searchClear = document.getElementById("search-clear");
const paneBody = document.getElementById("pane-body");
const layerBar = document.getElementById("layer-bar");
const hudTooltip = document.getElementById("hud-tooltip");
const statusCoords = document.getElementById("status-coords");
const statusView = document.getElementById("status-view");
const zoomLabel = document.getElementById("zoom-label");
const selBanner = document.getElementById("sel-banner");
const selBannerText = document.getElementById("sel-banner-text");
const btnShowBoard = document.getElementById("btn-show-board");

function isMobileLayout(){
  return typeof window.innerWidth === "number" && window.innerWidth <= 900;
}

function setMobileView(mv){
  state.mobileView = mv;
  if(appEl) appEl.setAttribute("data-mobile-view", mv);
  document.querySelectorAll("[data-mview]").forEach(el => {
    el.classList.toggle("active", el.getAttribute("data-mview") === mv);
  });
  if(mv === "bom" || mv === "nets" || mv === "dfm"){
    state.tab = mv;
    document.querySelectorAll("[data-tab]").forEach(el => {
      el.classList.toggle("active", el.getAttribute("data-tab") === mv);
    });
    if(mv === "dfm" && !state.vis.dfm){
      state.vis.dfm = true;
      renderLayerBar();
    }
    renderPane();
  } else {
    renderCanvas();
    if(typeof requestAnimationFrame === "function"){
      requestAnimationFrame(() => renderCanvas());
    }
  }
}

function setTab(tab){
  state.tab = tab;
  document.querySelectorAll("[data-tab]").forEach(el => {
    el.classList.toggle("active", el.getAttribute("data-tab") === tab);
  });
  if(tab === "dfm" && !state.vis.dfm){
    state.vis.dfm = true;
    renderLayerBar();
    renderCanvas();
  }
  renderPane();
}

function pal(){ return PALETTES[state.theme]; }
function isMirrored(){ return state.view === "back"; }
function boardMidX(){ return (DATA.outline.minX + DATA.outline.maxX) * 0.5; }
function boardMidY(){ return (DATA.outline.minY + DATA.outline.maxY) * 0.5; }

function boardToScreen(bx, by){
  const w = canvas.clientWidth || 1, h = canvas.clientHeight || 1;
  const vx = isMirrored() ? (DATA.outline.minX + DATA.outline.maxX - bx) : bx;
  return [w * 0.5 + (vx - state.cam.x) * state.cam.zoom, h * 0.5 - (by - state.cam.y) * state.cam.zoom];
}
function screenToBoard(sx, sy){
  const w = canvas.clientWidth || 1, h = canvas.clientHeight || 1;
  const vx = state.cam.x + (sx - w * 0.5) / state.cam.zoom;
  const bx = isMirrored() ? (DATA.outline.minX + DATA.outline.maxX - vx) : vx;
  const by = state.cam.y - (sy - h * 0.5) / state.cam.zoom;
  return [bx, by];
}

function fitBoard(){
  const w = canvas.clientWidth || 600, h = canvas.clientHeight || 400;
  const bw = Math.max(1, DATA.outline.maxX - DATA.outline.minX);
  const bh = Math.max(1, DATA.outline.maxY - DATA.outline.minY);
  const pad = 0.86;
  state.cam.zoom = Math.max(0.5, Math.min((w * pad) / bw, (h * pad) / bh));
  state.cam.x = boardMidX();
  state.cam.y = boardMidY();
  updateZoomLabel();
  renderCanvas();
}

function panToBox(minX, minY, maxX, maxY, force){
  if(!state.autoPan && !force) return;
  const w = canvas.clientWidth || 600, h = canvas.clientHeight || 400;
  const cx = (minX + maxX) * 0.5;
  const cy = (minY + maxY) * 0.5;
  const vx = isMirrored() ? (DATA.outline.minX + DATA.outline.maxX - cx) : cx;
  const bw = Math.max(6, maxX - minX + 6);
  const bh = Math.max(6, maxY - minY + 6);
  const targetZoom = Math.min(80, Math.max(state.cam.zoom, Math.min((w * 0.65) / bw, (h * 0.65) / bh)));
  // If bounding box is larger than current viewport, zoom out to fit it
  const fitZoom = Math.min((w * 0.72) / bw, (h * 0.72) / bh);
  state.cam.x = vx;
  state.cam.y = cy;
  state.cam.zoom = Math.max(0.5, Math.min(targetZoom, fitZoom));
  updateZoomLabel();
}

function panToComps(compIndices, force){
  if((!state.autoPan && !force) || compIndices.length === 0) return;
  let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
  for(const ci of compIndices){
    const c = DATA.comps[ci];
    if(!c) continue;
    for(let i = 0; i < c.cy.length; i += 2){
      const x = c.cy[i], y = c.cy[i+1];
      if(x < minX) minX = x; if(y < minY) minY = y;
      if(x > maxX) maxX = x; if(y > maxY) maxY = y;
    }
  }
  if(Number.isFinite(minX)) panToBox(minX, minY, maxX, maxY, force);
}

function panToNet(ni, force){
  if((!state.autoPan && !force) || ni < 0) return;
  let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
  const add = (x, y) => { if(x < minX) minX = x; if(y < minY) minY = y; if(x > maxX) maxX = x; if(y > maxY) maxY = y; };
  for(const c of DATA.comps) for(const p of c.pads) if(p[12] === ni) add(p[1], p[2]);
  for(const t of DATA.tracks) if(t[6] === ni){ add(t[1], t[2]); add(t[3], t[4]); }
  for(const v of DATA.vias) if(v[4] === ni) add(v[0], v[1]);
  if(Number.isFinite(minX)) panToBox(minX, minY, maxX, maxY, force);
}

function panToCurrentSelection(){
  setMobileView("board");
  if(state.selectedDfmIdx >= 0){
    const d = DATA.dfm[state.selectedDfmIdx];
    if(d && d.x !== null && d.y !== null) panToBox(d.x - 4, d.y - 4, d.x + 4, d.y + 4, true);
  } else if(state.spotlightComps.size > 0){
    panToComps(Array.from(state.spotlightComps), true);
  } else if(state.highlightNetIdx >= 0){
    panToNet(state.highlightNetIdx, true);
  }
  renderCanvas();
}

function updateZoomLabel(){
  const bw = Math.max(1, DATA.outline.maxX - DATA.outline.minX);
  const baseZoom = Math.max(0.5, ((canvas.clientWidth || 600) * 0.86) / bw);
  const pct = Math.round((state.cam.zoom / baseZoom) * 100);
  zoomLabel.textContent = pct + "%";
}

function applyTheme(){
  document.documentElement.setAttribute("data-theme", state.theme);
  const btn = document.getElementById("btn-theme");
  btn.textContent = state.theme === "dark" ? "Light" : "Dark";
  try { localStorage.setItem(THEME_KEY, state.theme); } catch(_){}
  renderLayerBar();
  renderCanvas();
}

function setView(v){
  const prevMirror = isMirrored();
  state.view = v;
  if(prevMirror !== isMirrored()){
    state.cam.x = DATA.outline.minX + DATA.outline.maxX - state.cam.x;
  }
  document.querySelectorAll("[data-view]").forEach(el => {
    el.classList.toggle("active", el.getAttribute("data-view") === v);
  });
  statusView.textContent = v === "front" ? "View: Front (Top)" : v === "back" ? "View: Back (X-Mirrored)" : "View: Both Sides";
  renderCanvas();
}

function isSideVisible(side){
  if(state.view === "both") return true;
  if(state.view === "front") return side === "top";
  return side === "bottom";
}

function isCompPlaced(ci){
  const bi = compToBomIdx[ci];
  if(bi < 0) return false;
  return !!state.checks.p[DATA.bom[bi].k];
}

// ---------------------------------------------------------------------------
// Progress Bar & Selection Banner
// ---------------------------------------------------------------------------

function updateProgress(){
  let totalPop = 0, placed = 0, sourced = 0, sourcedOnly = 0;
  for(const row of DATA.bom){
    if(row.dnp) continue;
    totalPop += row.qty;
    const isPlaced = !!state.checks.p[row.k];
    const isSourced = !!state.checks.s[row.k];
    if(isPlaced) placed += row.qty;
    if(isSourced) sourced += row.qty;
    if(isSourced && !isPlaced) sourcedOnly += row.qty;
  }
  document.getElementById("prog-placed").textContent = placed + " / " + totalPop + " placed";
  document.getElementById("prog-sourced").textContent = sourced + " / " + totalPop + " sourced";
  const pPct = totalPop > 0 ? (placed / totalPop) * 100 : 0;
  const sPct = totalPop > 0 ? (sourcedOnly / totalPop) * 100 : 0;
  document.getElementById("prog-fill-p").style.width = pPct.toFixed(1) + "%";
  document.getElementById("prog-fill-s").style.width = sPct.toFixed(1) + "%";
}

function updateSelectionBanner(){
  const parts = [];
  if(state.highlightNetIdx >= 0){
    parts.push("Net: " + DATA.nets[state.highlightNetIdx].n);
  }
  if(state.spotlightComps.size > 0){
    const refs = Array.from(state.spotlightComps).slice(0, 4).map(i => DATA.comps[i].r);
    const extra = state.spotlightComps.size > 4 ? " +" + (state.spotlightComps.size - 4) : "";
    parts.push("Parts: " + refs.join(", ") + extra);
  }
  if(state.selectedDfmIdx >= 0){
    parts.push("DFM: " + DATA.dfm[state.selectedDfmIdx].code);
  }
  if(parts.length > 0){
    selBannerText.textContent = parts.join(" | ");
    selBanner.classList.add("vis");
    if(btnShowBoard) btnShowBoard.classList.add("vis");
  } else {
    selBanner.classList.remove("vis");
    if(btnShowBoard) btnShowBoard.classList.remove("vis");
  }
}

function clearSelection(){
  state.selectedBomIdx = -1;
  state.spotlightComps.clear();
  state.highlightNetIdx = -1;
  state.selectedDfmIdx = -1;
  state.pinnedInspect = null;
  updateSelectionBanner();
  renderTooltip();
  renderPane();
  renderCanvas();
}

// ---------------------------------------------------------------------------
// Layer Visibility Bar
// ---------------------------------------------------------------------------

function renderLayerBar(){
  const p = pal();
  const btns = [];
  const makeBtn = (key, label, color, on) =>
    '<button class="layer-btn' + (on ? ' on' : '') + '" data-layer-toggle="' + esc(key) + '">' +
    '<span class="swatch" style="background:' + esc(color) + '"></span>' + esc(label) + '</button>';

  btns.push(makeBtn("cu:top", "F.Cu", p.layers.top, !!state.vis.layers.top));
  btns.push(makeBtn("cu:bottom", "B.Cu", p.layers.bottom, !!state.vis.layers.bottom));
  if(innerLayers.length > 0){
    const anyInner = innerLayers.some(l => !!state.vis.layers[l]);
    btns.push(makeBtn("cu:inner_all", "Inner (" + innerLayers.length + ")", p.layers.in1, anyInner));
    for(const l of innerLayers){
      btns.push(makeBtn("cu:" + l, LAYER_LABELS[l] || l, p.layers[l] || "#f59e0b", !!state.vis.layers[l]));
    }
  }
  btns.push(makeBtn("silk", "Silkscreen", p.silk, state.vis.silk));
  btns.push(makeBtn("courtyard", "Courtyards", p.bodyStroke, state.vis.courtyard));
  btns.push(makeBtn("vias", "Vias/Drills", p.via[3], state.vis.vias));
  btns.push(makeBtn("outline", "Outline/Cutouts", p.boardEdge, state.vis.outline));
  if(DATA.dfm.length > 0){
    btns.push(makeBtn("dfm", "DFM (" + DATA.dfm.length + ")", p.dfmWarn, state.vis.dfm));
  }
  layerBar.innerHTML = btns.join("");
}

layerBar.addEventListener("click", e => {
  const btn = e.target.closest("[data-layer-toggle]");
  if(!btn) return;
  const k = btn.getAttribute("data-layer-toggle");
  if(k === "cu:inner_all"){
    const anyOn = innerLayers.some(l => !!state.vis.layers[l]);
    for(const l of innerLayers) state.vis.layers[l] = !anyOn;
  } else if(k.startsWith("cu:")){
    const l = k.slice(3);
    state.vis.layers[l] = !state.vis.layers[l];
  } else {
    state.vis[k] = !state.vis[k];
  }
  renderLayerBar();
  renderCanvas();
});

// ---------------------------------------------------------------------------
// Left Pane: BOM / Nets / DFM
// ---------------------------------------------------------------------------

function matchesQueryBom(row, q){
  if(!q) return true;
  if(row.v.toLowerCase().includes(q)) return true;
  if(row.f.toLowerCase().includes(q)) return true;
  if(row.l.toLowerCase().includes(q)) return true;
  if(row.m.toLowerCase().includes(q)) return true;
  if(row.s.toLowerCase().includes(q)) return true;
  for(const ci of row.refs){
    if(DATA.comps[ci].r.toLowerCase().includes(q)) return true;
    for(const netName of compNetSet[ci]){
      if(netName.toLowerCase().includes(q)) return true;
    }
  }
  return false;
}

function renderPane(){
  const q = state.query.trim().toLowerCase();
  if(state.tab === "bom"){
    const rows = [];
    DATA.bom.forEach((row, bi) => {
      if(!matchesQueryBom(row, q)) return;
      const isSrc = !!state.checks.s[row.k];
      const isPlc = !!state.checks.p[row.k];
      const hiNetName = state.highlightNetIdx >= 0 ? DATA.nets[state.highlightNetIdx].n : null;
      const isSel =
        state.selectedBomIdx === bi ||
        (state.spotlightComps.size > 0 && row.refs.some(ci => state.spotlightComps.has(ci))) ||
        (hiNetName !== null && row.refs.some(ci => compNetSet[ci].has(hiNetName)));
      const isExp = state.expandedBom.has(bi);
      const refStr = row.refs.map(ci => DATA.comps[ci].r).join(", ");
      const partId = [row.l, row.m].filter(Boolean).join(" / ") || "-";
      const cls = [isSel ? "selected" : "", isPlc ? "placed-row" : "", row.dnp ? "dnp-row" : ""].filter(Boolean).join(" ");
      let chipsHtml = "";
      if(isExp){
        chipsHtml = '<div class="ref-chips">' + row.refs.map(ci => {
          const act = state.spotlightComps.size === 1 && state.spotlightComps.has(ci) ? " active" : "";
          return '<span class="ref-chip mono' + act + '" data-comp-idx="' + ci + '">' + esc(DATA.comps[ci].r) + '</span>';
        }).join("") + '</div>';
      }
      rows.push(
        '<tr class="' + cls + '" data-bom-idx="' + bi + '">' +
        '<td class="cb-cell cb-src"><input type="checkbox" data-chk="s" data-bkey="' + esc(row.k) + '"' + (isSrc ? " checked" : "") + ' title="Sourced"/></td>' +
        '<td class="cb-cell"><input type="checkbox" data-chk="p" data-bkey="' + esc(row.k) + '"' + (isPlc ? " checked" : "") + ' title="Placed"/></td>' +
        '<td class="mono">' + row.qty + '</td>' +
        '<td class="mono"><button class="exp-btn" data-exp="' + bi + '" title="Expand RefDes">' + (isExp ? "&#9662;" : "&#9656;") + '</button>' +
          esc(refStr) + (row.dnp ? '<span class="dnp-pill">DNP</span>' : '') + chipsHtml + '</td>' +
        '<td>' + esc(row.v) + '</td>' +
        '<td class="mono">' + esc(row.f) + '</td>' +
        '<td class="mono">' + esc(partId) + '</td>' +
        '<td><span class="side-pill ' + (row.s === "top" ? "side-top" : "side-bot") + '">' + (row.s === "top" ? "Top" : "Bot") + '</span></td>' +
        '</tr>'
      );
    });
    if(rows.length === 0){
      paneBody.innerHTML = '<div class="empty-msg">No BOM items match filter.</div>';
      return;
    }
    paneBody.innerHTML =
      '<table><thead><tr>' +
      '<th class="cb-cell" title="Sourced">Src</th><th class="cb-cell" title="Placed">Plc</th>' +
      '<th>Qty</th><th>RefDes</th><th>Value</th><th>Footprint</th><th>LCSC / MPN</th><th>Side</th>' +
      '</tr></thead><tbody>' + rows.join("") + '</tbody></table>';
  } else if(state.tab === "nets"){
    const items = [];
    DATA.nets.forEach((net, ni) => {
      if(q && !net.n.toLowerCase().includes(q)) return;
      const sel = state.highlightNetIdx === ni ? " selected" : "";
      items.push(
        '<div class="net-row' + sel + '" data-net-idx="' + ni + '">' +
        '<div class="net-head"><span class="net-name mono">' + esc(net.n) + '</span>' +
        (net.pwr ? '<span class="pwr-pill">PWR</span>' : '') + '</div>' +
        '<div class="net-stats"><span>Pads: ' + net.p + '</span><span>Tracks: ' + net.t + '</span><span>Vias: ' + net.v + '</span></div>' +
        '</div>'
      );
    });
    paneBody.innerHTML = items.length ? items.join("") : '<div class="empty-msg">No nets match filter.</div>';
  } else {
    const items = [];
    DATA.dfm.forEach((d, di) => {
      if(q && !(d.code + " " + d.msg + " " + d.ref + " " + d.net).toLowerCase().includes(q)) return;
      const sel = state.selectedDfmIdx === di ? " selected" : "";
      const loc = (d.x !== null && d.y !== null) ? ("(" + d.x.toFixed(2) + ", " + d.y.toFixed(2) + ") mm") : "Board-wide";
      const meta = [d.ref, d.net, d.layer ? (LAYER_LABELS[d.layer] || d.layer) : "", loc].filter(Boolean).join(" · ");
      items.push(
        '<div class="dfm-row' + sel + '" data-dfm-idx="' + di + '">' +
        '<div class="dfm-head"><span class="sev-pill sev-' + esc(d.sev) + '">' + esc(d.sev) + '</span>' +
        '<span class="mono" style="font-weight:600">' + esc(d.code) + '</span></div>' +
        '<div class="dfm-msg">' + esc(d.msg) + '</div>' +
        (d.hint ? '<div class="dfm-hint">' + esc(d.hint) + '</div>' : '') +
        '<div class="dfm-hint mono">' + esc(meta) + '</div>' +
        '</div>'
      );
    });
    paneBody.innerHTML = items.length ? items.join("") : '<div class="empty-msg">' + (DATA.dfm.length === 0 ? "Zero DFM issues detected." : "No DFM findings match filter.") + '</div>';
  }
}

paneBody.addEventListener("change", e => {
  const inp = e.target.closest("input[data-chk]");
  if(!inp) return;
  const kind = inp.getAttribute("data-chk");
  const key = inp.getAttribute("data-bkey");
  if(inp.checked) state.checks[kind][key] = 1;
  else delete state.checks[kind][key];
  saveChecks();
  updateProgress();
  renderPane();
  renderCanvas();
});

paneBody.addEventListener("click", e => {
  if(e.target.closest("input[data-chk]")) return;
  const exp = e.target.closest("[data-exp]");
  if(exp){
    e.stopPropagation();
    const bi = parseInt(exp.getAttribute("data-exp"), 10);
    if(state.expandedBom.has(bi)) state.expandedBom.delete(bi);
    else state.expandedBom.add(bi);
    renderPane();
    return;
  }
  const chip = e.target.closest("[data-comp-idx]");
  if(chip){
    e.stopPropagation();
    const ci = parseInt(chip.getAttribute("data-comp-idx"), 10);
    selectComponent(ci, null, true);
    return;
  }
  const bomTr = e.target.closest("tr[data-bom-idx]");
  if(bomTr){
    const bi = parseInt(bomTr.getAttribute("data-bom-idx"), 10);
    const row = DATA.bom[bi];
    if(!row) return;
    if(state.selectedBomIdx === bi && state.spotlightComps.size === row.refs.length){
      clearSelection();
      return;
    }
    state.selectedBomIdx = bi;
    state.spotlightComps = new Set(row.refs);
    state.highlightNetIdx = -1;
    state.selectedDfmIdx = -1;
    // Automatically switch view if all parts in group are on the hidden side
    if(state.view === "front" && row.s === "bottom") setView("back");
    else if(state.view === "back" && row.s === "top") setView("front");
    const first = DATA.comps[row.refs[0]];
    state.pinnedInspect = first ? { kind: "comp", ci: row.refs[0] } : null;
    if(isMobileLayout() && state.autoPan && state.mobileView !== "board"){
      setMobileView("board");
    }
    panToComps(row.refs);
    updateSelectionBanner();
    renderTooltip();
    renderPane();
    renderCanvas();
    return;
  }
  const netRow = e.target.closest("[data-net-idx]");
  if(netRow){
    const ni = parseInt(netRow.getAttribute("data-net-idx"), 10);
    if(state.highlightNetIdx === ni){ clearSelection(); return; }
    selectNet(ni, true);
    return;
  }
  const dfmRow = e.target.closest("[data-dfm-idx]");
  if(dfmRow){
    const di = parseInt(dfmRow.getAttribute("data-dfm-idx"), 10);
    selectDfm(di, true);
  }
});

function selectComponent(ci, padIdx, doPan){
  const c = DATA.comps[ci];
  if(!c) return;
  if(doPan){
    if(state.view === "front" && c.s === "bottom") setView("back");
    else if(state.view === "back" && c.s === "top") setView("front");
  }
  state.spotlightComps = new Set([ci]);
  state.selectedBomIdx = compToBomIdx[ci];
  state.selectedDfmIdx = -1;
  if(padIdx !== null && c.pads[padIdx] && c.pads[padIdx][12] >= 0){
    state.highlightNetIdx = c.pads[padIdx][12];
  } else {
    state.highlightNetIdx = -1;
  }
  state.pinnedInspect = padIdx !== null ? { kind: "pad", ci, pi: padIdx } : { kind: "comp", ci };
  if(doPan && isMobileLayout() && state.autoPan && state.mobileView !== "board"){
    setMobileView("board");
  }
  if(doPan) panToComps([ci]);
  updateSelectionBanner();
  renderTooltip();
  renderPane();
  scrollBomRowIntoView(state.selectedBomIdx);
  renderCanvas();
}

function selectNet(ni, doPan){
  state.highlightNetIdx = ni;
  state.selectedDfmIdx = -1;
  state.spotlightComps.clear();
  state.selectedBomIdx = -1;
  state.pinnedInspect = { kind: "net", ni };
  if(doPan && isMobileLayout() && state.autoPan && state.mobileView !== "board"){
    setMobileView("board");
  }
  if(doPan) panToNet(ni);
  updateSelectionBanner();
  renderTooltip();
  renderPane();
  renderCanvas();
}

function selectDfm(di, doPan){
  const d = DATA.dfm[di];
  if(!d) return;
  state.selectedDfmIdx = di;
  state.spotlightComps.clear();
  state.selectedBomIdx = -1;
  state.highlightNetIdx = -1;
  if(d.ref){
    const ci = DATA.comps.findIndex(c => c.r === d.ref);
    if(ci >= 0){ state.spotlightComps.add(ci); state.selectedBomIdx = compToBomIdx[ci]; }
  }
  if(d.net){
    const ni = DATA.nets.findIndex(n => n.n === d.net);
    if(ni >= 0) state.highlightNetIdx = ni;
  }
  state.vis.dfm = true;
  state.pinnedInspect = { kind: "dfm", di };
  if(doPan && isMobileLayout() && state.autoPan && state.mobileView !== "board"){
    setMobileView("board");
  }
  if(doPan && d.x !== null && d.y !== null){
    panToBox(d.x - 4, d.y - 4, d.x + 4, d.y + 4);
  }
  renderLayerBar();
  updateSelectionBanner();
  renderTooltip();
  renderPane();
  renderCanvas();
}

function scrollBomRowIntoView(bi){
  if(state.tab !== "bom" || bi < 0) return;
  const tr = paneBody.querySelector('tr[data-bom-idx="' + bi + '"]');
  if(tr && typeof tr.scrollIntoView === "function"){
    tr.scrollIntoView({ block: "nearest" });
  }
}

// ---------------------------------------------------------------------------
// Inspector Tooltip HUD
// ---------------------------------------------------------------------------

function renderTooltip(){
  const item = state.pinnedInspect || state.hoverInspect;
  if(!item){
    hudTooltip.classList.remove("vis");
    return;
  }
  const pinned = !!state.pinnedInspect;
  const closeBtn = pinned ? '<button class="btn" id="hud-close" title="Close">x</button>' : '<span class="chip">Hover</span>';
  let title = "";
  const kv = [];

  if(item.kind === "pad" || item.kind === "comp"){
    const c = DATA.comps[item.ci];
    if(!c) return;
    const p = item.kind === "pad" ? c.pads[item.pi] : null;
    title = p ? (c.r + " · Pad " + p[0]) : c.r;
    if(p){
      const netName = p[12] >= 0 ? DATA.nets[p[12]].n : "(unconnected)";
      kv.push(["Net", p[12] >= 0 ? ('<button class="hud-net-btn" data-hud-net="' + p[12] + '">' + esc(netName) + '</button>') : esc(netName)]);
      kv.push(["Pad", esc((HOLE_TYPE_NAMES[p[8]] || "SMD") + " " + (PAD_SHAPE_NAMES[p[6]] || "Rect") + " " + p[3].toFixed(2) + "x" + p[4].toFixed(2) + " mm")]);
      const hasSlot = p[10] > 0 && p[11] > 0;
      if(p[9] > 0 && hasSlot){
        kv.push(["Drill", esc(p[9].toFixed(2) + " mm (slot " + p[10].toFixed(2) + "x" + p[11].toFixed(2) + " mm)")]);
      } else if(hasSlot){
        kv.push(["Slot", esc(p[10].toFixed(2) + "x" + p[11].toFixed(2) + " mm")]);
      } else if(p[9] > 0){
        kv.push(["Drill", esc(p[9].toFixed(2) + " mm")]);
      }
      kv.push(["Coords", esc("(" + p[1].toFixed(3) + ", " + p[2].toFixed(3) + ") mm")]);
    } else {
      kv.push(["Coords", esc("(" + c.x.toFixed(3) + ", " + c.y.toFixed(3) + ") mm · " + c.rot + " deg")]);
      const netList = Array.from(compNetSet[item.ci]).slice(0, 6);
      if(netList.length){
        kv.push(["Nets", netList.map(n => {
          const ni = DATA.nets.findIndex(x => x.n === n);
          return '<button class="hud-net-btn" data-hud-net="' + ni + '">' + esc(n) + '</button>';
        }).join(" ")]);
      }
    }
    kv.push(["Value", esc(c.v)]);
    kv.push(["Footprint", esc(c.f)]);
    if(c.l) kv.push(["LCSC", esc(c.l)]);
    if(c.m) kv.push(["MPN", esc(c.m)]);
    kv.push(["Layer", esc((c.s === "top" ? "Top (F.Cu)" : "Bottom (B.Cu)") + " · " + c.mt.toUpperCase() + (c.dnp ? " · DNP" : ""))]);
  } else if(item.kind === "track"){
    const t = DATA.tracks[item.ti];
    const lname = LAYER_LABELS[DATA.layers[t[0]]] || DATA.layers[t[0]];
    const netName = t[6] >= 0 ? DATA.nets[t[6]].n : "(unconnected)";
    title = "Copper Track";
    kv.push(["Net", t[6] >= 0 ? ('<button class="hud-net-btn" data-hud-net="' + t[6] + '">' + esc(netName) + '</button>') : esc(netName)]);
    kv.push(["Layer", esc(lname)]);
    kv.push(["Width", esc(t[5].toFixed(3) + " mm")]);
    kv.push(["Span", esc("(" + t[1].toFixed(2) + "," + t[2].toFixed(2) + ") -> (" + t[3].toFixed(2) + "," + t[4].toFixed(2) + ") mm")]);
  } else if(item.kind === "via"){
    const v = DATA.vias[item.vi];
    const netName = v[4] >= 0 ? DATA.nets[v[4]].n : "(unconnected)";
    const sL = LAYER_LABELS[DATA.layers[v[6]]] || DATA.layers[v[6]];
    const eL = LAYER_LABELS[DATA.layers[v[7]]] || DATA.layers[v[7]];
    title = (VIA_KIND_NAMES[v[5]] || "Through") + " Via";
    kv.push(["Net", v[4] >= 0 ? ('<button class="hud-net-btn" data-hud-net="' + v[4] + '">' + esc(netName) + '</button>') : esc(netName)]);
    kv.push(["Layers", esc(sL + " -> " + eL)]);
    kv.push(["OD / Drill", esc(v[2].toFixed(3) + " / " + v[3].toFixed(3) + " mm")]);
    kv.push(["Coords", esc("(" + v[0].toFixed(3) + ", " + v[1].toFixed(3) + ") mm")]);
  } else if(item.kind === "net"){
    const n = DATA.nets[item.ni];
    title = "Net: " + n.n;
    kv.push(["Pads", esc(n.p)]);
    kv.push(["Tracks", esc(n.t)]);
    kv.push(["Vias", esc(n.v)]);
    if(n.pwr) kv.push(["Type", "Power Source"]);
  } else if(item.kind === "dfm"){
    const d = DATA.dfm[item.di];
    title = d.sev.toUpperCase() + ": " + d.code;
    kv.push(["Message", esc(d.msg)]);
    if(d.hint) kv.push(["Hint", esc(d.hint)]);
    if(d.ref) kv.push(["RefDes", esc(d.ref + (d.pad ? " Pad " + d.pad : ""))]);
    if(d.net) kv.push(["Net", esc(d.net)]);
    if(d.layer) kv.push(["Layer", esc(LAYER_LABELS[d.layer] || d.layer)]);
    if(d.x !== null && d.y !== null) kv.push(["Coords", esc("(" + d.x.toFixed(3) + ", " + d.y.toFixed(3) + ") mm")]);
  }

  hudTooltip.innerHTML =
    '<div class="hud-title"><span class="mono">' + esc(title) + '</span>' + closeBtn + '</div>' +
    '<div class="hud-kv">' + kv.map(([k, v]) => '<div class="hud-k">' + esc(k) + '</div><div class="hud-v">' + v + '</div>').join("") + '</div>';
  hudTooltip.classList.add("vis");
}

hudTooltip.addEventListener("click", e => {
  if(e.target.closest("#hud-close")){
    state.pinnedInspect = null;
    renderTooltip();
    return;
  }
  const nb = e.target.closest("[data-hud-net]");
  if(nb){
    const ni = parseInt(nb.getAttribute("data-hud-net"), 10);
    if(ni >= 0) selectNet(ni, true);
  }
});

// ---------------------------------------------------------------------------
// Canvas 2D PCB Renderer
// ---------------------------------------------------------------------------

function tracePolyFlat(flat){
  if(flat.length < 6) return;
  const p0 = boardToScreen(flat[0], flat[1]);
  ctx.moveTo(p0[0], p0[1]);
  for(let i = 2; i < flat.length; i += 2){
    const p = boardToScreen(flat[i], flat[i+1]);
    ctx.lineTo(p[0], p[1]);
  }
  ctx.closePath();
}

function drawRoundedRectLocal(w, h, r){
  const hw = w * 0.5, hh = h * 0.5;
  const rad = Math.max(0, Math.min(r, hw, hh));
  ctx.beginPath();
  if(rad <= 0.001){
    ctx.rect(-hw, -hh, w, h);
    return;
  }
  ctx.moveTo(-hw + rad, -hh);
  ctx.lineTo(hw - rad, -hh);
  ctx.arcTo(hw, -hh, hw, -hh + rad, rad);
  ctx.lineTo(hw, hh - rad);
  ctx.arcTo(hw, hh, hw - rad, hh, rad);
  ctx.lineTo(-hw + rad, hh);
  ctx.arcTo(-hw, hh, -hw, hh - rad, rad);
  ctx.lineTo(-hw, -hh + rad);
  ctx.arcTo(-hw, -hh, -hw + rad, -hh, rad);
  ctx.closePath();
}

function drawPadShape(pad, zoom, fillStyle, strokeStyle, lineWidth){
  const [sx, sy] = boardToScreen(pad[1], pad[2]);
  const wPx = Math.max(1.5, pad[3] * zoom);
  const hPx = Math.max(1.5, pad[4] * zoom);
  const rotRad = ((isMirrored() ? 1 : -1) * pad[5] * Math.PI) / 180;
  ctx.save();
  ctx.translate(sx, sy);
  if(rotRad) ctx.rotate(rotRad);
  const sh = pad[6];
  if(sh === "c"){
    ctx.beginPath();
    ctx.arc(0, 0, Math.min(wPx, hPx) * 0.5, 0, Math.PI * 2);
  } else if(sh === "o"){
    drawRoundedRectLocal(wPx, hPx, Math.min(wPx, hPx) * 0.5);
  } else if(sh === "rr"){
    drawRoundedRectLocal(wPx, hPx, pad[7] * zoom);
  } else {
    drawRoundedRectLocal(wPx, hPx, 0);
  }
  if(fillStyle){ ctx.fillStyle = fillStyle; ctx.fill(); }
  if(strokeStyle){ ctx.strokeStyle = strokeStyle; ctx.lineWidth = lineWidth || 1; ctx.stroke(); }

  // Drill hole / slot for PTH & NPTH (supports routed slots with drill_nm == 0)
  const hasSlot = pad[10] > 0 && pad[11] > 0;
  if((pad[8] === "p" || pad[8] === "np") && (hasSlot || pad[9] > 0)){
    ctx.fillStyle = pal().drill;
    if(hasSlot){
      drawRoundedRectLocal(Math.max(1.2, pad[10] * zoom), Math.max(1.2, pad[11] * zoom), Math.min(pad[10], pad[11]) * zoom * 0.5);
      ctx.fill();
    } else {
      ctx.beginPath();
      ctx.arc(0, 0, Math.max(0.8, pad[9] * zoom * 0.5), 0, Math.PI * 2);
      ctx.fill();
    }
  }
  ctx.restore();
}

function layerDrawOrder(){
  const idxs = [];
  for(let i = 0; i < DATA.layers.length; i++) idxs.push(i);
  // Front/Both: draw bottom -> inner -> top (so top renders on top).
  // Back: draw top -> inner -> bottom (so bottom renders on top).
  return state.view === "back" ? idxs : idxs.reverse();
}

function layerOpacity(layerName){
  if(state.view === "both") return 0.92;
  if(state.view === "front"){
    if(layerName === "top") return 0.96;
    if(layerName === "bottom") return 0.28;
    return 0.55;
  }
  if(layerName === "bottom") return 0.96;
  if(layerName === "top") return 0.28;
  return 0.55;
}

function renderCanvas(){
  const dpr = Math.max(1, window.devicePixelRatio || 1);
  const cw = canvas.clientWidth || 1;
  const ch = canvas.clientHeight || 1;
  if(canvas.width !== Math.round(cw * dpr) || canvas.height !== Math.round(ch * dpr)){
    canvas.width = Math.round(cw * dpr);
    canvas.height = Math.round(ch * dpr);
  }
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

  const p = pal();
  const z = state.cam.zoom;
  const hiNet = state.highlightNetIdx;
  const hasSpot = state.spotlightComps.size > 0;

  // Clear background
  ctx.fillStyle = p.bg;
  ctx.fillRect(0, 0, cw, ch);

  // Subtle mm grid when zoomed in
  const gridStepMm = z > 25 ? 1 : z > 8 ? 5 : 10;
  if(gridStepMm * z >= 14){
    const [b0x, b0y] = screenToBoard(0, ch);
    const [b1x, b1y] = screenToBoard(cw, 0);
    const gx0 = Math.floor(Math.min(b0x, b1x) / gridStepMm) * gridStepMm;
    const gx1 = Math.ceil(Math.max(b0x, b1x) / gridStepMm) * gridStepMm;
    const gy0 = Math.floor(Math.min(b0y, b1y) / gridStepMm) * gridStepMm;
    const gy1 = Math.ceil(Math.max(b0y, b1y) / gridStepMm) * gridStepMm;
    ctx.strokeStyle = p.grid;
    ctx.lineWidth = 1;
    ctx.beginPath();
    for(let x = gx0; x <= gx1; x += gridStepMm){
      const sx = boardToScreen(x, 0)[0];
      ctx.moveTo(sx, 0); ctx.lineTo(sx, ch);
    }
    for(let y = gy0; y <= gy1; y += gridStepMm){
      const sy = boardToScreen(0, y)[1];
      ctx.moveTo(0, sy); ctx.lineTo(cw, sy);
    }
    ctx.stroke();
  }

  // 1. Board Outline, Cutouts, V-Score
  if(state.vis.outline && DATA.outline.outer.length >= 6){
    ctx.save();
    ctx.beginPath();
    tracePolyFlat(DATA.outline.outer);
    ctx.fillStyle = p.boardFill;
    ctx.fill();
    ctx.strokeStyle = p.boardEdge;
    ctx.lineWidth = 1.6;
    ctx.stroke();

    for(const cut of DATA.outline.cutouts){
      ctx.beginPath();
      tracePolyFlat(cut);
      ctx.fillStyle = p.cutoutFill;
      ctx.fill();
      ctx.setLineDash([4, 3]);
      ctx.strokeStyle = p.cutoutStroke;
      ctx.lineWidth = 1.1;
      ctx.stroke();
      ctx.setLineDash([]);
    }
    if(DATA.outline.vscores.length){
      ctx.setLineDash([7, 4]);
      ctx.strokeStyle = p.vscore;
      ctx.lineWidth = 1.3;
      ctx.beginPath();
      for(const vs of DATA.outline.vscores){
        const a = boardToScreen(vs[0], vs[1]);
        const b = boardToScreen(vs[2], vs[3]);
        ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]);
      }
      ctx.stroke();
      ctx.setLineDash([]);
    }
    ctx.restore();
  }

  // 2. Copper Layers (Pours + Tracks) in stackup order
  const order = layerDrawOrder();
  for(const li of order){
    const lname = DATA.layers[li];
    if(!state.vis.layers[lname]) continue;
    const col = p.layers[lname] || "#ef4444";
    const alpha = layerOpacity(lname);

    // Pours on layer
    for(const pr of DATA.pours){
      if(pr[0] !== li) continue;
      const isHi = hiNet >= 0 && pr[1] === hiNet;
      ctx.save();
      ctx.beginPath();
      tracePolyFlat(pr[2]);
      for(const hole of pr[3]) tracePolyFlat(hole);
      ctx.fillStyle = isHi ? p.netHi : col;
      ctx.globalAlpha = isHi ? 0.42 : alpha * 0.22;
      ctx.fill("evenodd");
      ctx.restore();
    }

    // Tracks on layer (non-highlighted first, then highlighted on top)
    ctx.save();
    ctx.lineCap = "round";
    ctx.strokeStyle = col;
    ctx.globalAlpha = hiNet >= 0 ? alpha * 0.35 : alpha;
    for(const t of DATA.tracks){
      if(t[0] !== li || (hiNet >= 0 && t[6] === hiNet)) continue;
      const a = boardToScreen(t[1], t[2]);
      const b = boardToScreen(t[3], t[4]);
      ctx.lineWidth = Math.max(1, t[5] * z);
      ctx.beginPath();
      ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]);
      ctx.stroke();
    }
    if(hiNet >= 0){
      for(const t of DATA.tracks){
        if(t[0] !== li || t[6] !== hiNet) continue;
        const a = boardToScreen(t[1], t[2]);
        const b = boardToScreen(t[3], t[4]);
        ctx.globalAlpha = 1;
        ctx.strokeStyle = p.netHalo;
        ctx.lineWidth = Math.max(4, t[5] * z + 5);
        ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
        ctx.strokeStyle = p.netHi;
        ctx.lineWidth = Math.max(1.8, t[5] * z);
        ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
      }
    }
    ctx.restore();
  }

  // 3. Component Courtyards
  if(state.vis.courtyard){
    ctx.save();
    ctx.setLineDash([4, 3]);
    ctx.lineWidth = 1;
    for(let ci = 0; ci < DATA.comps.length; ci++){
      const c = DATA.comps[ci];
      if(!isSideVisible(c.s)) continue;
      ctx.strokeStyle = p.courtyard;
      ctx.beginPath();
      tracePolyFlat(c.cy);
      ctx.stroke();
    }
    ctx.setLineDash([]);
    ctx.restore();
  }

  // 4. Pads (SMD + PTH + NPTH)
  for(let ci = 0; ci < DATA.comps.length; ci++){
    const c = DATA.comps[ci];
    const sideVis = isSideVisible(c.s);
    const cuVis = !!state.vis.layers[c.s];
    const isSpot = state.spotlightComps.has(ci);
    for(const pad of c.pads){
      const isPth = pad[8] === "p";
      const isNpth = pad[8] === "np";
      if(!isPth && !isNpth){
        if(!cuVis) continue;
        if(!sideVis && state.view !== "both") continue;
      } else if(isNpth && !state.vis.vias && !state.vis.outline){
        continue;
      }
      const isNetHi = hiNet >= 0 && pad[12] === hiNet;
      let fill = isNpth ? p.npthRing : isPth ? p.pthRing : (p.layers[c.s] || "#ef4444");
      let stroke = null;
      let lw = 1;
      if(isNetHi){
        fill = p.netHi;
        stroke = "#ffffff";
        lw = 1.6;
      } else if(isSpot){
        stroke = p.spotStroke;
        lw = 1.8;
      }
      ctx.save();
      if(hasSpot && !isSpot && !isNetHi) ctx.globalAlpha = 0.42;
      else if(hiNet >= 0 && !isNetHi && !isSpot) ctx.globalAlpha = 0.38;
      drawPadShape(pad, z, fill, stroke, lw);
      ctx.restore();
    }
  }

  // 5. Vias / Drills (color coded: through / blind / buried / microvia)
  if(state.vis.vias){
    for(const v of DATA.vias){
      const [sx, sy] = boardToScreen(v[0], v[1]);
      const odR = Math.max(1.8, v[2] * z * 0.5);
      const drR = Math.max(0.8, v[3] * z * 0.5);
      const isNetHi = hiNet >= 0 && v[4] === hiNet;
      ctx.save();
      if(hiNet >= 0 && !isNetHi) ctx.globalAlpha = 0.35;
      if(isNetHi){
        ctx.beginPath(); ctx.arc(sx, sy, odR + 3, 0, Math.PI * 2);
        ctx.fillStyle = p.netHalo; ctx.fill();
      }
      ctx.beginPath(); ctx.arc(sx, sy, odR, 0, Math.PI * 2);
      ctx.fillStyle = isNetHi ? p.netHi : (p.via[v[5]] || p.via[0]);
      ctx.fill();
      ctx.beginPath(); ctx.arc(sx, sy, drR, 0, Math.PI * 2);
      ctx.fillStyle = p.drill;
      ctx.fill();
      ctx.restore();
    }
  }

  // 6. Silkscreen, Component Bodies, Pin-1 Dots, Placed Indicator, RefDes
  if(state.vis.silk){
    for(let ci = 0; ci < DATA.comps.length; ci++){
      const c = DATA.comps[ci];
      if(!isSideVisible(c.s)) continue;
      const isSpot = state.spotlightComps.has(ci);
      const placed = isCompPlaced(ci);
      ctx.save();
      if(hasSpot && !isSpot) ctx.globalAlpha = 0.38;

      // Body
      ctx.beginPath();
      tracePolyFlat(c.bd);
      ctx.fillStyle = c.dnp ? p.dnpFill : p.bodyFill;
      ctx.fill();
      ctx.strokeStyle = c.dnp ? p.dnpStroke : placed ? p.placedStroke : p.bodyStroke;
      ctx.lineWidth = placed ? 1.6 : 1.1;
      if(c.dnp) ctx.setLineDash([3, 2]);
      ctx.stroke();
      ctx.setLineDash([]);

      // DNP red X
      if(c.dnp && c.bd.length >= 8){
        const p0 = boardToScreen(c.bd[0], c.bd[1]);
        const p1 = boardToScreen(c.bd[2], c.bd[3]);
        const p2 = boardToScreen(c.bd[4], c.bd[5]);
        const p3 = boardToScreen(c.bd[6], c.bd[7]);
        ctx.strokeStyle = p.dnpStroke;
        ctx.lineWidth = 1.4;
        ctx.beginPath();
        ctx.moveTo(p0[0], p0[1]); ctx.lineTo(p2[0], p2[1]);
        ctx.moveTo(p1[0], p1[1]); ctx.lineTo(p3[0], p3[1]);
        ctx.stroke();
      }

      // Silkscreen primitives
      ctx.strokeStyle = p.silk;
      ctx.fillStyle = p.silk;
      for(const sk of c.sk){
        if(sk[0] === 0){
          const a = boardToScreen(sk[1], sk[2]);
          const b = boardToScreen(sk[3], sk[4]);
          ctx.lineWidth = Math.max(0.9, sk[5] * z);
          ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
        } else {
          const ct = boardToScreen(sk[1], sk[2]);
          ctx.lineWidth = Math.max(0.9, sk[4] * z);
          ctx.beginPath(); ctx.arc(ct[0], ct[1], Math.max(1, sk[3] * z), 0, Math.PI * 2);
          if(sk[5]) ctx.fill(); else ctx.stroke();
        }
      }

      // Pin-1 dot
      if(c.p1){
        const p1s = boardToScreen(c.p1[0], c.p1[1]);
        ctx.beginPath(); ctx.arc(p1s[0], p1s[1], Math.max(1.8, Math.min(3.2, z * 0.16)), 0, Math.PI * 2);
        ctx.fillStyle = p.pin1; ctx.fill();
      }

      // RefDes label (always upright even in Back view)
      if(c.bd.length >= 8){
        const b0 = boardToScreen(c.bd[0], c.bd[1]);
        const b1 = boardToScreen(c.bd[2], c.bd[3]);
        const b3 = boardToScreen(c.bd[6], c.bd[7]);
        const bwPx = Math.hypot(b1[0] - b0[0], b1[1] - b0[1]);
        const bhPx = Math.hypot(b3[0] - b0[0], b3[1] - b0[1]);
        const fontPx = Math.min(13, Math.max(5, Math.min(bwPx, bhPx) * 0.44));
        if(fontPx >= 5.5){
          const [cx, cy] = boardToScreen(c.x, c.y);
          ctx.font = "700 " + fontPx.toFixed(1) + "px ui-monospace,SFMono-Regular,Menlo,Consolas,monospace";
          ctx.textAlign = "center";
          ctx.textBaseline = "middle";
          ctx.fillStyle = placed ? p.placedStroke : p.refText;
          ctx.fillText(c.r, cx, cy);
        }
      }
      ctx.restore();
    }
  }

  // 7. Spotlight Halo for selected BOM group / component(s)
  if(hasSpot){
    ctx.save();
    for(const ci of state.spotlightComps){
      const c = DATA.comps[ci];
      if(!c) continue;
      ctx.beginPath();
      tracePolyFlat(c.cy);
      ctx.fillStyle = p.spotFill;
      ctx.fill();
      ctx.strokeStyle = p.spotStroke;
      ctx.lineWidth = 2.4;
      ctx.stroke();
    }
    ctx.restore();
  }

  // 8. Clickable DFM Warning/Error Overlay Pins
  if(state.vis.dfm && DATA.dfm.length){
    for(let di = 0; di < DATA.dfm.length; di++){
      const d = DATA.dfm[di];
      if(d.x === null || d.y === null) continue;
      const [sx, sy] = boardToScreen(d.x, d.y);
      const col = d.sev === "error" ? p.dfmErr : p.dfmWarn;
      const isSel = state.selectedDfmIdx === di;
      const r = isSel ? 10 : 8;
      ctx.save();
      if(isSel){
        ctx.beginPath(); ctx.arc(sx, sy, r + 5, 0, Math.PI * 2);
        ctx.strokeStyle = col; ctx.lineWidth = 2; ctx.stroke();
      }
      ctx.beginPath();
      ctx.moveTo(sx, sy - r);
      ctx.lineTo(sx + r, sy);
      ctx.lineTo(sx, sy + r);
      ctx.lineTo(sx - r, sy);
      ctx.closePath();
      ctx.fillStyle = col;
      ctx.fill();
      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 1.3;
      ctx.stroke();
      ctx.fillStyle = "#ffffff";
      ctx.font = "800 10px ui-sans-serif,system-ui,sans-serif";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText("!", sx, sy + 0.5);
      ctx.restore();
    }
  }
}

// ---------------------------------------------------------------------------
// Hit Testing (DFM Pins -> Pads -> Vias -> Tracks -> Components)
// ---------------------------------------------------------------------------

function ptInPolyFlat(px, py, flat){
  const n = flat.length >> 1;
  if(n < 3) return false;
  let inside = false;
  for(let i = 0, j = n - 1; i < n; j = i++){
    const xi = flat[i*2], yi = flat[i*2+1], xj = flat[j*2], yj = flat[j*2+1];
    if(((yi > py) !== (yj > py)) && (px < ((xj - xi) * (py - yi)) / (yj - yi) + xi)){
      inside = !inside;
    }
  }
  return inside;
}

function ptToSegDistMm(px, py, ax, ay, bx, by){
  const vx = bx - ax, vy = by - ay;
  const wx = px - ax, wy = py - ay;
  const l2 = vx * vx + vy * vy;
  let t = l2 > 0 ? (wx * vx + wy * vy) / l2 : 0;
  if(t < 0) t = 0; else if(t > 1) t = 1;
  return Math.hypot(ax + t * vx - px, ay + t * vy - py);
}

function hitTest(sx, sy){
  const [bx, by] = screenToBoard(sx, sy);
  const tolMm = 5 / state.cam.zoom;

  // 1. DFM pins
  if(state.vis.dfm){
    for(let di = DATA.dfm.length - 1; di >= 0; di--){
      const d = DATA.dfm[di];
      if(d.x === null || d.y === null) continue;
      const [px, py] = boardToScreen(d.x, d.y);
      if(Math.hypot(px - sx, py - sy) <= 11) return { kind: "dfm", di };
    }
  }

  // 2. Pads (oriented rect/circle hit)
  for(let ci = 0; ci < DATA.comps.length; ci++){
    const c = DATA.comps[ci];
    const sideVis = isSideVisible(c.s);
    const cuVis = !!state.vis.layers[c.s];
    for(let pi = 0; pi < c.pads.length; pi++){
      const pad = c.pads[pi];
      const isPth = pad[8] === "p";
      const isNpth = pad[8] === "np";
      if(!isPth && !isNpth){
        if(!cuVis || (!sideVis && state.view !== "both")) continue;
      } else if(isNpth && !state.vis.vias && !state.vis.outline){
        continue;
      }
      const dx = bx - pad[1], dy = by - pad[2];
      const rad = -(pad[5] * Math.PI) / 180;
      const lx = dx * Math.cos(rad) - dy * Math.sin(rad);
      const ly = dx * Math.sin(rad) + dy * Math.cos(rad);
      const hw = pad[3] * 0.5 + tolMm * 0.5;
      const hh = pad[4] * 0.5 + tolMm * 0.5;
      if(pad[6] === "c"){
        if(Math.hypot(lx, ly) <= Math.min(hw, hh)) return { kind: "pad", ci, pi };
      } else if(Math.abs(lx) <= hw && Math.abs(ly) <= hh){
        return { kind: "pad", ci, pi };
      }
    }
  }

  // 3. Vias
  if(state.vis.vias){
    for(let vi = 0; vi < DATA.vias.length; vi++){
      const v = DATA.vias[vi];
      if(Math.hypot(bx - v[0], by - v[1]) <= v[2] * 0.5 + tolMm * 0.6){
        return { kind: "via", vi };
      }
    }
  }

  // 4. Tracks (front-most visible layer first)
  const order = layerDrawOrder().reverse();
  for(const li of order){
    if(!state.vis.layers[DATA.layers[li]]) continue;
    for(let ti = 0; ti < DATA.tracks.length; ti++){
      const t = DATA.tracks[ti];
      if(t[0] !== li) continue;
      if(ptToSegDistMm(bx, by, t[1], t[2], t[3], t[4]) <= t[5] * 0.5 + tolMm * 0.75){
        return { kind: "track", ti };
      }
    }
  }

  // 5. Component bodies / courtyards
  for(let ci = 0; ci < DATA.comps.length; ci++){
    const c = DATA.comps[ci];
    if(!isSideVisible(c.s)) continue;
    if(ptInPolyFlat(bx, by, c.bd) || ptInPolyFlat(bx, by, c.cy)){
      return { kind: "comp", ci };
    }
  }
  return null;
}

// ---------------------------------------------------------------------------
// Canvas Pointer & Wheel Interaction
// ---------------------------------------------------------------------------

let dragging = false, moved = false, dragStartX = 0, dragStartY = 0, lastX = 0, lastY = 0;

canvas.addEventListener("mousedown", e => {
  if(e.button !== 0 && e.button !== 1) return;
  dragging = true; moved = false;
  dragStartX = lastX = e.clientX;
  dragStartY = lastY = e.clientY;
  canvas.classList.add("dragging");
});

window.addEventListener("mousemove", e => {
  const rect = canvas.getBoundingClientRect();
  const mx = e.clientX - rect.left;
  const my = e.clientY - rect.top;
  if(dragging){
    const dx = e.clientX - lastX;
    const dy = e.clientY - lastY;
    lastX = e.clientX; lastY = e.clientY;
    if(Math.hypot(e.clientX - dragStartX, e.clientY - dragStartY) > 4) moved = true;
    state.cam.x -= dx / state.cam.zoom;
    state.cam.y += dy / state.cam.zoom;
    renderCanvas();
    return;
  }
  if(mx >= 0 && my >= 0 && mx <= rect.width && my <= rect.height){
    const [bx, by] = screenToBoard(mx, my);
    state.mouseBoard = [bx, by];
    statusCoords.textContent = "X: " + bx.toFixed(2) + " mm  Y: " + by.toFixed(2) + " mm";
    if(!state.pinnedInspect){
      state.hoverInspect = hitTest(mx, my);
      renderTooltip();
    }
  }
});

window.addEventListener("mouseup", e => {
  if(!dragging) return;
  dragging = false;
  canvas.classList.remove("dragging");
  if(!moved){
    const rect = canvas.getBoundingClientRect();
    const mx = e.clientX - rect.left;
    const my = e.clientY - rect.top;
    if(mx >= 0 && my >= 0 && mx <= rect.width && my <= rect.height){
      const hit = hitTest(mx, my);
      if(!hit){
        clearSelection();
      } else if(hit.kind === "dfm"){
        selectDfm(hit.di, false);
      } else if(hit.kind === "pad"){
        selectComponent(hit.ci, hit.pi, false);
      } else if(hit.kind === "comp"){
        selectComponent(hit.ci, null, false);
      } else if(hit.kind === "via"){
        const v = DATA.vias[hit.vi];
        state.highlightNetIdx = v[4];
        state.spotlightComps.clear();
        state.selectedBomIdx = -1;
        state.selectedDfmIdx = -1;
        state.pinnedInspect = hit;
        updateSelectionBanner(); renderTooltip(); renderPane(); renderCanvas();
      } else if(hit.kind === "track"){
        const t = DATA.tracks[hit.ti];
        state.highlightNetIdx = t[6];
        state.spotlightComps.clear();
        state.selectedBomIdx = -1;
        state.selectedDfmIdx = -1;
        state.pinnedInspect = hit;
        updateSelectionBanner(); renderTooltip(); renderPane(); renderCanvas();
      }
    }
  }
});

canvas.addEventListener("wheel", e => {
  e.preventDefault();
  const rect = canvas.getBoundingClientRect();
  const mx = e.clientX - rect.left;
  const my = e.clientY - rect.top;
  const cw = canvas.clientWidth || 1, ch = canvas.clientHeight || 1;
  const vx0 = state.cam.x + (mx - cw * 0.5) / state.cam.zoom;
  const by0 = state.cam.y - (my - ch * 0.5) / state.cam.zoom;
  const factor = e.deltaY < 0 ? 1.18 : 1 / 1.18;
  const z1 = Math.max(0.5, Math.min(350, state.cam.zoom * factor));
  state.cam.zoom = z1;
  state.cam.x = vx0 - (mx - cw * 0.5) / z1;
  state.cam.y = by0 + (my - ch * 0.5) / z1;
  updateZoomLabel();
  renderCanvas();
}, { passive: false });

canvas.addEventListener("dblclick", fitBoard);

// Dedicated mobile touch pan, pinch-to-zoom, and tap-to-inspect
let touchMode = "none", tLastX = 0, tLastY = 0, tStartX = 0, tStartY = 0, tMoved = false, tPinchDist = 0;
function applyTapAt(clientX, clientY){
  const rect = canvas.getBoundingClientRect();
  const mx = clientX - rect.left;
  const my = clientY - rect.top;
  if(mx < 0 || my < 0 || mx > rect.width || my > rect.height) return;
  const hit = hitTest(mx, my);
  if(!hit){
    clearSelection();
  } else if(hit.kind === "dfm"){
    selectDfm(hit.di, false);
  } else if(hit.kind === "pad"){
    selectComponent(hit.ci, hit.pi, false);
  } else if(hit.kind === "comp"){
    selectComponent(hit.ci, null, false);
  } else if(hit.kind === "via"){
    const v = DATA.vias[hit.vi];
    state.highlightNetIdx = v[4];
    state.spotlightComps.clear();
    state.selectedBomIdx = -1;
    state.selectedDfmIdx = -1;
    state.pinnedInspect = hit;
    updateSelectionBanner(); renderTooltip(); renderPane(); renderCanvas();
  } else if(hit.kind === "track"){
    const t = DATA.tracks[hit.ti];
    state.highlightNetIdx = t[6];
    state.spotlightComps.clear();
    state.selectedBomIdx = -1;
    state.selectedDfmIdx = -1;
    state.pinnedInspect = hit;
    updateSelectionBanner(); renderTooltip(); renderPane(); renderCanvas();
  }
}
canvas.addEventListener("touchstart", e => {
  e.preventDefault();
  if(e.touches.length === 1){
    touchMode = "pan"; tMoved = false;
    tStartX = tLastX = e.touches[0].clientX;
    tStartY = tLastY = e.touches[0].clientY;
  } else if(e.touches.length >= 2){
    touchMode = "pinch"; tMoved = true;
    const a = e.touches[0], b = e.touches[1];
    tLastX = (a.clientX + b.clientX) * 0.5;
    tLastY = (a.clientY + b.clientY) * 0.5;
    tPinchDist = Math.hypot(b.clientX - a.clientX, b.clientY - a.clientY) || 1;
  }
}, { passive: false });
canvas.addEventListener("touchmove", e => {
  e.preventDefault();
  if(touchMode === "pan" && e.touches.length === 1){
    const t = e.touches[0];
    const dx = t.clientX - tLastX, dy = t.clientY - tLastY;
    tLastX = t.clientX; tLastY = t.clientY;
    if(Math.hypot(t.clientX - tStartX, t.clientY - tStartY) > 6) tMoved = true;
    state.cam.x -= dx / state.cam.zoom;
    state.cam.y += dy / state.cam.zoom;
    renderCanvas();
  } else if(e.touches.length >= 2){
    const a = e.touches[0], b = e.touches[1];
    const mxC = (a.clientX + b.clientX) * 0.5;
    const myC = (a.clientY + b.clientY) * 0.5;
    const dist = Math.hypot(b.clientX - a.clientX, b.clientY - a.clientY) || 1;
    const rect = canvas.getBoundingClientRect();
    const mx = mxC - rect.left, my = myC - rect.top;
    const cw = canvas.clientWidth || 1, ch = canvas.clientHeight || 1;
    const vx0 = state.cam.x + (mx - cw * 0.5) / state.cam.zoom;
    const by0 = state.cam.y - (my - ch * 0.5) / state.cam.zoom;
    const factor = dist / (tPinchDist || dist);
    const z1 = Math.max(0.5, Math.min(350, state.cam.zoom * factor));
    state.cam.zoom = z1;
    state.cam.x = vx0 - (mx - cw * 0.5) / z1 - (mxC - tLastX) / z1;
    state.cam.y = by0 + (my - ch * 0.5) / z1 + (myC - tLastY) / z1;
    tLastX = mxC; tLastY = myC; tPinchDist = dist; tMoved = true;
    updateZoomLabel();
    renderCanvas();
  }
}, { passive: false });
canvas.addEventListener("touchend", e => {
  e.preventDefault();
  if(e.touches.length === 0){
    if(touchMode === "pan" && !tMoved && e.changedTouches && e.changedTouches.length > 0){
      applyTapAt(e.changedTouches[0].clientX, e.changedTouches[0].clientY);
    }
    touchMode = "none";
  } else if(e.touches.length === 1){
    touchMode = "pan"; tMoved = true;
    tLastX = e.touches[0].clientX; tLastY = e.touches[0].clientY;
  }
}, { passive: false });
canvas.addEventListener("touchcancel", () => { touchMode = "none"; });

// ---------------------------------------------------------------------------
// Toolbar, Tabs, Search & Keyboard Shortcuts
// ---------------------------------------------------------------------------

document.querySelectorAll("[data-view]").forEach(btn => {
  btn.addEventListener("click", () => setView(btn.getAttribute("data-view")));
});
document.getElementById("btn-zoom-in").addEventListener("click", () => {
  state.cam.zoom = Math.min(350, state.cam.zoom * 1.25);
  updateZoomLabel(); renderCanvas();
});
document.getElementById("btn-zoom-out").addEventListener("click", () => {
  state.cam.zoom = Math.max(0.5, state.cam.zoom / 1.25);
  updateZoomLabel(); renderCanvas();
});
document.getElementById("btn-fit").addEventListener("click", fitBoard);
document.getElementById("btn-autopan").addEventListener("click", function(){
  state.autoPan = !state.autoPan;
  this.classList.toggle("active", state.autoPan);
});
document.getElementById("btn-theme").addEventListener("click", () => {
  state.theme = state.theme === "dark" ? "light" : "dark";
  applyTheme();
});
document.getElementById("btn-clear-sel").addEventListener("click", clearSelection);
document.getElementById("btn-reset-checks").addEventListener("click", () => {
  state.checks = { s: {}, p: {} };
  saveChecks();
  updateProgress();
  renderPane();
  renderCanvas();
});

document.querySelectorAll("[data-tab]").forEach(btn => {
  btn.addEventListener("click", () => {
    setTab(btn.getAttribute("data-tab"));
  });
});

document.querySelectorAll("[data-mview]").forEach(btn => {
  btn.addEventListener("click", () => {
    setMobileView(btn.getAttribute("data-mview"));
  });
});

if(btnShowBoard){
  btnShowBoard.addEventListener("click", panToCurrentSelection);
}

searchInput.addEventListener("input", () => {
  state.query = searchInput.value;
  searchClear.classList.toggle("vis", state.query.length > 0);
  renderPane();
});
searchClear.addEventListener("click", () => {
  searchInput.value = "";
  state.query = "";
  searchClear.classList.remove("vis");
  renderPane();
  searchInput.focus();
});

window.addEventListener("keydown", e => {
  const tag = (e.target && e.target.tagName) ? e.target.tagName.toUpperCase() : "";
  const inInput = tag === "INPUT" || tag === "TEXTAREA";
  if(e.key === "/" && !inInput){
    e.preventDefault();
    searchInput.focus();
    searchInput.select();
    return;
  }
  if(e.key === "Escape"){
    if(inInput){
      searchInput.blur();
      if(state.query){
        searchInput.value = ""; state.query = "";
        searchClear.classList.remove("vis"); renderPane();
      }
    } else {
      clearSelection();
    }
    return;
  }
  if(inInput) return;
  if(e.key === "r" || e.key === "R"){ fitBoard(); }
  else if(e.key === "f" || e.key === "F"){ setView(state.view === "back" ? "front" : "back"); }
  else if(e.key === "+" || e.key === "="){ state.cam.zoom = Math.min(350, state.cam.zoom * 1.25); updateZoomLabel(); renderCanvas(); }
  else if(e.key === "-"){ state.cam.zoom = Math.max(0.5, state.cam.zoom / 1.25); updateZoomLabel(); renderCanvas(); }
});

if(typeof ResizeObserver !== "undefined"){
  new ResizeObserver(() => renderCanvas()).observe(canvas.parentElement);
} else {
  window.addEventListener("resize", renderCanvas);
}

// Initial boot
applyTheme();
updateProgress();
renderLayerBar();
renderPane();
fitBoard();
})();
`;

/**
 * Generate a 100% self-contained, deterministic Interactive HTML BOM & PCB Inspector
 * (`board_ibom.html`) for the given `BoardIrV1`.
 */
export function generateIbomHtml(board: BoardIrV1): string {
  const data = buildIbomData(board);
  const m = data.meta;
  const title = `Tracera iBOM — ${m.w.toFixed(1)}x${m.h.toFixed(1)}mm ${m.lc}L (${m.rules})`;
  const dfmChipClass = m.dfmErr > 0 ? "err" : m.dfmWarn > 0 ? "warn" : "ok";
  const dfmChipLabel =
    m.dfmErr === 0 && m.dfmWarn === 0
      ? "DFM Clean"
      : `DFM: ${m.dfmErr}E / ${m.dfmWarn}W`;

  const viaLegendHtml =
    m.vias > 0
      ? `<div class="via-legend"><span><i class="via-dot" style="background:#cbd5e1"></i>Through</span><span><i class="via-dot" style="background:#f59e0b"></i>Blind</span><span><i class="via-dot" style="background:#a855f7"></i>Buried</span><span><i class="via-dot" style="background:#06b6d4"></i>Micro</span></div>`
      : "";

  return [
    `<!DOCTYPE html>`,
    `<html lang="en" data-theme="dark">`,
    `<head>`,
    `<meta charset="utf-8"/>`,
    `<meta name="viewport" content="width=device-width,initial-scale=1"/>`,
    `<title>${escapeHtml(title)}</title>`,
    `<style>${IBOM_CSS}</style>`,
    `</head>`,
    `<body>`,
    `<div class="app" id="app" data-mobile-view="board">`,
    `<header class="topbar">`,
    `<div class="brand"><span class="brand-dot"></span>Tracera iBOM</div>`,
    `<div class="meta-chips">`,
    `<span class="chip mono"><strong>${m.w.toFixed(1)} &times; ${m.h.toFixed(1)}</strong> mm</span>`,
    `<span class="chip mono"><strong>${m.lc}L</strong> &middot; ${m.th.toFixed(2)} mm</span>`,
    `<span class="chip"><strong>${m.parts}</strong> parts${m.dnp > 0 ? ` (+${m.dnp} DNP)` : ""}</span>`,
    `<span class="chip"><strong>${m.nets}</strong> nets</span>`,
    `<span class="chip"><strong>${m.vias}</strong> vias</span>`,
    `<span class="chip ${dfmChipClass}">${escapeHtml(dfmChipLabel)}</span>`,
    `<span class="chip mono" title="Board Fingerprint">#${escapeHtml(m.hash.slice(0, 8))}</span>`,
    `</div>`,
    `<div class="spacer"></div>`,
    `<div class="sel-banner" id="sel-banner"><span class="mono" id="sel-banner-text"></span><button class="btn" id="btn-clear-sel" title="Clear selection (Esc)">&times;</button></div>`,
    `<div class="btn-group" role="group" aria-label="Board Side View">`,
    `<button class="btn active" data-view="front" title="Front / Top view">Front</button>`,
    `<button class="btn" data-view="both" title="Both sides simultaneously">Both</button>`,
    `<button class="btn" data-view="back" title="Back / Bottom view (X-mirrored, shortcut F)">Back</button>`,
    `</div>`,
    `<div class="btn-group" role="group" aria-label="Zoom">`,
    `<button class="btn" id="btn-zoom-out" title="Zoom out (-)">&minus;</button>`,
    `<span class="btn mono" id="zoom-label" style="cursor:default">100%</span>`,
    `<button class="btn" id="btn-zoom-in" title="Zoom in (+)">+</button>`,
    `<button class="btn" id="btn-fit" title="Reset view (R)">Fit</button>`,
    `</div>`,
    `<button class="btn standalone active" id="btn-autopan" title="Auto-pan canvas on BOM/Net click">Auto-Pan</button>`,
    `<button class="btn standalone" id="btn-theme" title="Toggle Dark/Light theme">Light</button>`,
    `</header>`,
    `<nav class="mobile-nav" id="mobile-nav" role="tablist" aria-label="Mobile View">`,
    `<button class="mnav-btn active" data-mview="board" role="tab">Board</button>`,
    `<button class="mnav-btn" data-mview="bom" role="tab">BOM <span class="badge">${data.bom.length}</span></button>`,
    `<button class="mnav-btn" data-mview="nets" role="tab">Nets <span class="badge">${data.nets.length}</span></button>`,
    `<button class="mnav-btn" data-mview="dfm" role="tab">DFM <span class="badge">${data.dfm.length}</span></button>`,
    `</nav>`,
    `<div class="main">`,
    `<aside class="sidebar side-pane">`,
    `<div class="search-wrap">`,
    `<div class="search-box">`,
    `<input id="search-input" type="text" placeholder="Filter RefDes, Value, Footprint, LCSC, MPN, Net (/)" autocomplete="off" spellcheck="false"/>`,
    `<button class="search-clear" id="search-clear" title="Clear filter">&times;</button>`,
    `</div>`,
    `<button class="btn standalone active mobile-show-board" id="btn-show-board" title="Show selection on Board">Show on Board</button>`,
    `</div>`,
    `<div class="progress-bar-wrap">`,
    `<div class="progress-head"><span><strong id="prog-placed">0 / 0 placed</strong> &middot; <span id="prog-sourced">0 / 0 sourced</span></span><button class="link-btn" id="btn-reset-checks">Reset</button></div>`,
    `<div class="progress-track"><div class="progress-fill-placed" id="prog-fill-p" style="width:0%"></div><div class="progress-fill-sourced" id="prog-fill-s" style="width:0%"></div></div>`,
    `</div>`,
    `<div class="tabs" role="tablist">`,
    `<button class="tab active" data-tab="bom" role="tab">BOM <span class="badge">${data.bom.length}</span></button>`,
    `<button class="tab" data-tab="nets" role="tab">Nets <span class="badge">${data.nets.length}</span></button>`,
    `<button class="tab" data-tab="dfm" role="tab">DFM <span class="badge">${data.dfm.length}</span></button>`,
    `</div>`,
    `<div class="pane-body" id="pane-body"></div>`,
    `</aside>`,
    `<section class="viewport-col">`,
    `<div class="layer-bar" id="layer-bar"></div>`,
    `<div class="canvas-wrap">`,
    `<canvas id="pcb-canvas"></canvas>`,
    `<div class="hud-tooltip" id="hud-tooltip"></div>`,
    viaLegendHtml,
    `</div>`,
    `<footer class="statusbar">`,
    `<span class="mono" id="status-coords">X: 0.00 mm  Y: 0.00 mm</span>`,
    `<span id="status-view">View: Front (Top)</span>`,
    `<span class="kbd-hints">Shortcuts: <strong>/</strong> search &middot; <strong>F</strong> flip &middot; <strong>R</strong> fit &middot; <strong>+/-</strong> zoom &middot; <strong>Esc</strong> clear</span>`,
    `</footer>`,
    `</section>`,
    `</div>`,
    `</div>`,
    `<script id="ibom-data" type="application/json">${safeJsonForScript(data)}</script>`,
    `<script>${IBOM_JS}</script>`,
    `</body>`,
    `</html>`,
    ``,
  ].join("\n");
}
