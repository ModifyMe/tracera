/**
 * Engineering Fabrication & Assembly SVG Drawing Generator.
 *
 * - Sheet 1 (`fab_drawing.svg`, format `"fab-drawing"`):
 *   IPC-6012 Class 2 engineering sheet with dimensioned board outline (W x H mm,
 *   corner radius, cutouts, V-score lines), deterministic drill hit map symbols
 *   (`+`, `×`, `△`, `□`, `◇`, `○`, `A..Z`), Drill Chart Table (`SYM | SIZE | TOL | TYPE | QTY`
 *   + total/min drill/aspect ratio), Stackup Cross-Section diagram & table driven directly
 *   from `board.outline.dielectrics`, Controlled Impedance Table (`50Ω SE`, `90Ω Diff`,
 *   `100Ω Diff`), and numbered IPC-6012 Class 2 fabrication notes.
 *
 * - Sheet 2 (`assembly_drawing.svg`, format `"assembly-drawing"`):
 *   Top (+ Bottom mirrored X if populated) assembly view with dashed courtyards,
 *   solid component bodies, Pin-1 polarity dots & corner chamfers, clean RefDes,
 *   bold red `×` + `DNP` badge on DNP parts, and grouped BOM summary table
 *   (`Item | Qty | RefDes | Value | Footprint | LCSC | Mount`).
 */

import {
  BoardIrV1,
  BoardOutlineIr,
  ComponentIr,
  DielectricLayer,
  Pt,
  RpcError,
  activeCopperLayers,
  cmpAscii,
  cmpNaturalRef,
  compRectWorldPoly,
  escapeXml,
  fmtNmMm,
  getAllVias,
  localToBoard,
} from "./types.ts";

const SHEET_W = 1200;
const SHEET_H = 840;
const MAX_COORD_NM = 2_000_000_000;

function assertFiniteRange(val: unknown, field: string, opts?: { nonNegative?: boolean; maxAbs?: number }): number {
  const maxAbs = opts?.maxAbs ?? MAX_COORD_NM;
  if (typeof val !== "number" || !Number.isFinite(val) || Math.abs(val) > maxAbs) {
    throw new RpcError(-32602, `Invalid coordinate or size for ${field}: must be finite within +/-${maxAbs} nm`);
  }
  if (opts?.nonNegative && val < 0) {
    throw new RpcError(-32602, `Invalid size for ${field}: must be >= 0`);
  }
  return val;
}

function assertPointNm(pt: unknown, field: string): void {
  if (!Array.isArray(pt) || pt.length < 2) {
    throw new RpcError(-32602, `Invalid point for ${field}: expected [x, y] nanometer tuple`);
  }
  assertFiniteRange(pt[0], `${field}[0]`);
  assertFiniteRange(pt[1], `${field}[1]`);
}

function assertRectNm(rect: unknown, field: string): void {
  if (!Array.isArray(rect) || rect.length < 4) {
    throw new RpcError(-32602, `Invalid rect for ${field}: expected [x0, y0, x1, y1] nanometer tuple`);
  }
  for (let i = 0; i < 4; i++) {
    assertFiniteRange(rect[i], `${field}[${i}]`);
  }
}

function validateDrawingBoard(board: BoardIrV1, outline: BoardOutlineIr): void {
  assertFiniteRange(outline.width_nm, "outline.width_nm", { nonNegative: true });
  assertFiniteRange(outline.height_nm, "outline.height_nm", { nonNegative: true });
  if (outline.corner_radius_nm !== undefined) {
    assertFiniteRange(outline.corner_radius_nm, "outline.corner_radius_nm", { nonNegative: true });
  }
  assertFiniteRange(outline.thickness_nm, "outline.thickness_nm", { nonNegative: true });
  if (outline.copper_oz !== undefined) {
    assertFiniteRange(outline.copper_oz, "outline.copper_oz", { nonNegative: true, maxAbs: 100 });
  }
  for (let i = 0; i < (outline.outer ?? []).length; i++) {
    assertPointNm(outline.outer[i], `outline.outer[${i}]`);
  }
  for (let ci = 0; ci < (outline.cutouts ?? []).length; ci++) {
    const cut = outline.cutouts[ci];
    if (!Array.isArray(cut)) continue;
    for (let i = 0; i < cut.length; i++) {
      assertPointNm(cut[i], `outline.cutouts[${ci}][${i}]`);
    }
  }
  for (let vi = 0; vi < (outline.vscore_lines ?? []).length; vi++) {
    const line = outline.vscore_lines[vi];
    if (!Array.isArray(line) || line.length < 2) continue;
    assertPointNm(line[0], `outline.vscore_lines[${vi}][0]`);
    assertPointNm(line[1], `outline.vscore_lines[${vi}][1]`);
  }
  for (let ci = 0; ci < board.components.length; ci++) {
    const comp = board.components[ci]!;
    const label = comp.refdes ?? `components[${ci}]`;
    if (comp.pos !== undefined) assertPointNm(comp.pos, `${label}.pos`);
    if (comp.rot_mdeg !== undefined && (typeof comp.rot_mdeg !== "number" || !Number.isFinite(comp.rot_mdeg))) {
      throw new RpcError(-32602, `Invalid rotation for ${label}.rot_mdeg`);
    }
    if (comp.body !== undefined) assertRectNm(comp.body, `${label}.body`);
    if (comp.courtyard !== undefined) assertRectNm(comp.courtyard, `${label}.courtyard`);
    const pads = comp.pads ?? [];
    for (let pi = 0; pi < pads.length; pi++) {
      const pad = pads[pi]!;
      const pLabel = `${label}.pads[${pi}]`;
      if (pad.world_pos !== undefined) assertPointNm(pad.world_pos, `${pLabel}.world_pos`);
      if (pad.size !== undefined) {
        if (!Array.isArray(pad.size) || pad.size.length < 2) {
          throw new RpcError(-32602, `Invalid size for ${pLabel}.size`);
        }
        assertFiniteRange(pad.size[0], `${pLabel}.size[0]`, { nonNegative: true });
        assertFiniteRange(pad.size[1], `${pLabel}.size[1]`, { nonNegative: true });
      }
      if (pad.drill_nm !== undefined) {
        assertFiniteRange(pad.drill_nm, `${pLabel}.drill_nm`, { nonNegative: true });
      }
      if (pad.slot_nm !== undefined && pad.slot_nm !== null) {
        if (!Array.isArray(pad.slot_nm) || pad.slot_nm.length < 2) {
          throw new RpcError(-32602, `Invalid slot for ${pLabel}.slot_nm`);
        }
        assertFiniteRange(pad.slot_nm[0], `${pLabel}.slot_nm[0]`, { nonNegative: true });
        assertFiniteRange(pad.slot_nm[1], `${pLabel}.slot_nm[1]`, { nonNegative: true });
      }
      if (pad.world_rot_mdeg !== undefined && (typeof pad.world_rot_mdeg !== "number" || !Number.isFinite(pad.world_rot_mdeg))) {
        throw new RpcError(-32602, `Invalid rotation for ${pLabel}.world_rot_mdeg`);
      }
    }
  }
  const allVias = getAllVias(board);
  for (let vi = 0; vi < allVias.length; vi++) {
    const via = allVias[vi]!;
    if (via.pos !== undefined) assertPointNm(via.pos, `vias[${vi}].pos`);
    if (via.drill_nm !== undefined) assertFiniteRange(via.drill_nm, `vias[${vi}].drill_nm`, { nonNegative: true });
    if (via.outer_dia_nm !== undefined) assertFiniteRange(via.outer_dia_nm, `vias[${vi}].outer_dia_nm`, { nonNegative: true });
  }
}

const DRILL_SYMBOLS: readonly string[] = [
  "+",
  "×",
  "△",
  "□",
  "◇",
  "○",
  "A",
  "B",
  "C",
  "D",
  "E",
  "F",
  "G",
  "H",
  "I",
  "J",
  "K",
  "L",
  "M",
  "N",
  "O",
  "P",
  "Q",
  "R",
  "S",
  "T",
  "U",
  "V",
  "W",
  "X",
  "Y",
  "Z",
];

function drillSymbolForIndex(idx: number): string {
  if (idx < DRILL_SYMBOLS.length) return DRILL_SYMBOLS[idx]!;
  return `D${idx - DRILL_SYMBOLS.length + 1}`;
}

function f2(v: number): string {
  if (!Number.isFinite(v)) {
    throw new RpcError(-32602, `Invalid non-finite SVG coordinate: ${v}`);
  }
  const r = Math.round(v * 100) / 100;
  return Object.is(r, -0) ? "0" : r.toFixed(2).replace(/\.00$/, "");
}

function defaultOutline(board: BoardIrV1): BoardOutlineIr {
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
  return {
    width_nm: 50_000_000,
    height_nm: 40_000_000,
    corner_radius_nm: 0,
    thickness_nm: 1_600_000,
    copper_oz: 1,
    layer_count: 2,
    stackup: "2l",
    dielectrics: [{ thickness_nm: 1_530_000, er_x100: 450, is_core: true }],
    outer: [
      [0, 0],
      [50_000_000, 0],
      [50_000_000, 40_000_000],
      [0, 40_000_000],
    ],
    cutouts: [],
    vscore_lines: [],
  };
}

function outlineBounds(outline: BoardOutlineIr): {
  minX: number;
  minY: number;
  maxX: number;
  maxY: number;
  w: number;
  h: number;
} {
  if (outline.outer.length >= 3) {
    let minX = Number.POSITIVE_INFINITY;
    let minY = Number.POSITIVE_INFINITY;
    let maxX = Number.NEGATIVE_INFINITY;
    let maxY = Number.NEGATIVE_INFINITY;
    for (const p of outline.outer) {
      if (p[0] < minX) minX = p[0];
      if (p[1] < minY) minY = p[1];
      if (p[0] > maxX) maxX = p[0];
      if (p[1] > maxY) maxY = p[1];
    }
    const w = Math.max(1_000_000, maxX - minX);
    const h = Math.max(1_000_000, maxY - minY);
    return { minX, minY, maxX, maxY, w, h };
  }
  const w = Math.max(1_000_000, outline.width_nm);
  const h = Math.max(1_000_000, outline.height_nm);
  return { minX: 0, minY: 0, maxX: w, maxY: h, w, h };
}

function renderSheetFrame(sheetLabel: string): string {
  const parts: string[] = [];
  parts.push(`<rect x="0" y="0" width="${SHEET_W}" height="${SHEET_H}" fill="#ffffff"/>`);
  // Outer and inner engineering border
  parts.push(
    `<rect x="14" y="14" width="${SHEET_W - 28}" height="${SHEET_H - 28}" fill="none" stroke="#0f172a" stroke-width="1.6"/>`,
  );
  parts.push(
    `<rect x="24" y="24" width="${SHEET_W - 48}" height="${SHEET_H - 48}" fill="none" stroke="#0f172a" stroke-width="0.9"/>`,
  );
  // Zone ticks & markers (1..6 horizontal, A..D vertical)
  const hZones = 6;
  const vZones = 4;
  const innerX = 24;
  const innerY = 24;
  const innerW = SHEET_W - 48;
  const innerH = SHEET_H - 48;
  for (let i = 1; i < hZones; i++) {
    const x = innerX + (innerW * i) / hZones;
    parts.push(`<line x1="${f2(x)}" y1="14" x2="${f2(x)}" y2="24" stroke="#0f172a" stroke-width="0.7"/>`);
    parts.push(
      `<line x1="${f2(x)}" y1="${SHEET_H - 24}" x2="${f2(x)}" y2="${SHEET_H - 14}" stroke="#0f172a" stroke-width="0.7"/>`,
    );
  }
  for (let i = 0; i < hZones; i++) {
    const cx = innerX + (innerW * (i + 0.5)) / hZones;
    const lbl = String(i + 1);
    parts.push(
      `<text x="${f2(cx)}" y="21.5" text-anchor="middle" font-family="monospace" font-size="8" fill="#334155">${lbl}</text>`,
    );
    parts.push(
      `<text x="${f2(cx)}" y="${SHEET_H - 16}" text-anchor="middle" font-family="monospace" font-size="8" fill="#334155">${lbl}</text>`,
    );
  }
  const vLabels = ["D", "C", "B", "A"];
  for (let i = 1; i < vZones; i++) {
    const y = innerY + (innerH * i) / vZones;
    parts.push(`<line x1="14" y1="${f2(y)}" x2="24" y2="${f2(y)}" stroke="#0f172a" stroke-width="0.7"/>`);
    parts.push(
      `<line x1="${SHEET_W - 24}" y1="${f2(y)}" x2="${SHEET_W - 14}" y2="${f2(y)}" stroke="#0f172a" stroke-width="0.7"/>`,
    );
  }
  for (let i = 0; i < vZones; i++) {
    const cy = innerY + (innerH * (i + 0.5)) / vZones + 3;
    const lbl = vLabels[i]!;
    parts.push(
      `<text x="19" y="${f2(cy)}" text-anchor="middle" font-family="monospace" font-size="8" fill="#334155">${lbl}</text>`,
    );
    parts.push(
      `<text x="${SHEET_W - 19}" y="${f2(cy)}" text-anchor="middle" font-family="monospace" font-size="8" fill="#334155">${lbl}</text>`,
    );
  }
  parts.push(
    `<text x="${SHEET_W - 32}" y="36" text-anchor="end" font-family="monospace" font-size="8.5" fill="#64748b">${escapeXml(sheetLabel)}</text>`,
  );
  return parts.join("\n");
}

function renderTitleBlock(
  x: number,
  y: number,
  w: number,
  h: number,
  title: string,
  sheetNo: string,
  outline: BoardOutlineIr,
  rulesName: string,
  scaleRatio: number,
  specification: string = "IPC-6012 CLASS 2",
): string {
  const parts: string[] = [];
  parts.push(`<g id="title-block">`);
  parts.push(`<rect x="${x}" y="${y}" width="${w}" height="${h}" fill="#f8fafc" stroke="#0f172a" stroke-width="1.3"/>`);
  // Header band
  parts.push(`<rect x="${x}" y="${y}" width="${w}" height="28" fill="#0f172a"/>`);
  parts.push(
    `<text x="${x + 10}" y="${y + 18}" font-family="sans-serif" font-size="12" font-weight="bold" fill="#ffffff">${escapeXml(title)}</text>`,
  );
  parts.push(
    `<text x="${x + w - 10}" y="${y + 18}" text-anchor="end" font-family="monospace" font-size="9.5" fill="#cbd5e1">${escapeXml(sheetNo)}</text>`,
  );

  // Horizontal dividers
  const r1 = y + 60;
  const r2 = y + 92;
  const r3 = y + 124;
  parts.push(`<line x1="${x}" y1="${r1}" x2="${x + w}" y2="${r1}" stroke="#0f172a" stroke-width="0.8"/>`);
  parts.push(`<line x1="${x}" y1="${r2}" x2="${x + w}" y2="${r2}" stroke="#0f172a" stroke-width="0.8"/>`);
  parts.push(`<line x1="${x}" y1="${r3}" x2="${x + w}" y2="${r3}" stroke="#0f172a" stroke-width="0.8"/>`);
  const midX = x + Math.round(w * 0.56);
  parts.push(`<line x1="${midX}" y1="${y + 28}" x2="${midX}" y2="${y + h}" stroke="#0f172a" stroke-width="0.8"/>`);

  // Row 1
  parts.push(`<text x="${x + 8}" y="${y + 40}" font-family="sans-serif" font-size="7.5" fill="#64748b">SPECIFICATION</text>`);
  parts.push(`<text x="${x + 8}" y="${y + 54}" font-family="monospace" font-size="10" font-weight="bold" fill="#0f172a">${escapeXml(specification)}</text>`);
  parts.push(`<text x="${midX + 8}" y="${y + 40}" font-family="sans-serif" font-size="7.5" fill="#64748b">UNITS / PROJECTION</text>`);
  parts.push(`<text x="${midX + 8}" y="${y + 54}" font-family="monospace" font-size="10" fill="#0f172a">MM / THIRD ANGLE</text>`);

  // Row 2
  const dimStr = `${fmtNmMm(outline.width_nm, 2)} x ${fmtNmMm(outline.height_nm, 2)} mm`;
  parts.push(`<text x="${x + 8}" y="${r1 + 12}" font-family="sans-serif" font-size="7.5" fill="#64748b">BOARD DIMENSIONS</text>`);
  parts.push(`<text x="${x + 8}" y="${r1 + 26}" font-family="monospace" font-size="10" fill="#0f172a">${escapeXml(dimStr)}</text>`);
  parts.push(`<text x="${midX + 8}" y="${r1 + 12}" font-family="sans-serif" font-size="7.5" fill="#64748b">LAYERS / THICKNESS</text>`);
  parts.push(
    `<text x="${midX + 8}" y="${r1 + 26}" font-family="monospace" font-size="10" fill="#0f172a">${outline.layer_count}L / ${fmtNmMm(outline.thickness_nm, 2)} mm (${outline.copper_oz}oz)</text>`,
  );

  // Row 3
  parts.push(`<text x="${x + 8}" y="${r2 + 12}" font-family="sans-serif" font-size="7.5" fill="#64748b">STACKUP / RULES</text>`);
  parts.push(
    `<text x="${x + 8}" y="${r2 + 26}" font-family="monospace" font-size="9.5" fill="#0f172a">${escapeXml(outline.stackup)} / ${escapeXml(rulesName)}</text>`,
  );
  parts.push(`<text x="${midX + 8}" y="${r2 + 12}" font-family="sans-serif" font-size="7.5" fill="#64748b">SCALE / REV</text>`);
  parts.push(
    `<text x="${midX + 8}" y="${r2 + 26}" font-family="monospace" font-size="10" fill="#0f172a">${f2(scaleRatio)}:1 / REV A</text>`,
  );

  // Row 4
  parts.push(`<text x="${x + 8}" y="${r3 + 13}" font-family="sans-serif" font-size="7.5" fill="#64748b">GENERATED BY</text>`);
  parts.push(`<text x="${x + 8}" y="${r3 + 27}" font-family="monospace" font-size="9.5" fill="#0f172a">TRACERA MANUFACTURING 1.0.0</text>`);
  parts.push(`<text x="${midX + 8}" y="${r3 + 13}" font-family="sans-serif" font-size="7.5" fill="#64748b">TOLERANCE</text>`);
  parts.push(`<text x="${midX + 8}" y="${r3 + 27}" font-family="monospace" font-size="9.5" fill="#0f172a">OUTLINE +/-0.15 mm</text>`);

  parts.push(`</g>`);
  return parts.join("\n");
}

// ---------------------------------------------------------------------------
// Impedance Calculator (matches `crates/tracera-core/src/rules.rs`)
// ---------------------------------------------------------------------------

function calcOuterImpedanceWidthNm(stackup: string, zOhm: number, diff: boolean): number {
  let wMm: number;
  if (stackup === "7628") {
    wMm = diff
      ? 0.23 * Math.exp(-0.029 * (zOhm - 90.0))
      : 0.31 * Math.exp(-0.032 * (zOhm - 50.0));
  } else if (stackup === "3313" || stackup === "6l_3313" || stackup === "8l_3313") {
    wMm = diff
      ? 0.13 * Math.exp(-0.024 * (zOhm - 90.0))
      : 0.16 * Math.exp(-0.032 * (zOhm - 50.0));
  } else if (stackup === "6l_2116") {
    wMm = diff
      ? 0.15 * Math.exp(-0.025 * (zOhm - 90.0))
      : 0.18 * Math.exp(-0.032 * (zOhm - 50.0));
  } else {
    wMm = diff
      ? 1.85 * Math.exp(-0.025 * (zOhm - 90.0))
      : 2.90 * Math.exp(-0.032 * (zOhm - 50.0));
  }
  const nm = Math.round(wMm * 1_000_000);
  return Math.floor((nm + 5_000) / 10_000) * 10_000;
}

function calcInnerStriplineWidthNm(
  dielectrics: DielectricLayer[],
  layerIdx1Based: number,
  zOhm: number,
  diff: boolean,
  gapMm = 0.15,
): number | null {
  const k = layerIdx1Based - 1;
  if (k <= 0 || k >= dielectrics.length) return null;
  const h1 = dielectrics[k - 1]!.thickness_nm / 1_000_000;
  const h2 = dielectrics[k]!.thickness_nm / 1_000_000;
  if (h1 <= 0 || h2 <= 0) return null;
  const er1 = dielectrics[k - 1]!.er_x100 / 100;
  const er2 = dielectrics[k]!.er_x100 / 100;
  const erEff = (er1 * h2 + er2 * h1) / (h1 + h2);
  const t = 0.0152;
  const b1 = 2 * h1 + t;
  const b2 = 2 * h2 + t;
  const b = h1 + h2 + t;
  const zEval = (w: number): number => {
    const dEq = 0.67 * (0.8 * w + t);
    const zSs = (bs: number): number => {
      const u = (4 * bs) / (Math.PI * dEq);
      return (30 / Math.sqrt(erEff)) * Math.log(1 + 0.5 * u * (u + Math.sqrt(u * u + 6.27)));
    };
    const z1 = zSs(b1);
    const z2 = zSs(b2);
    const z0 = (2 * z1 * z2) / (z1 + z2);
    return diff ? 2 * z0 * (1 - 0.347 * Math.exp((-2.9 * gapMm) / b)) : z0;
  };
  let lo = 0.02;
  let hi = 10.0;
  if (zOhm < zEval(hi) || zOhm > zEval(lo)) return null;
  for (let i = 0; i < 40; i++) {
    const mid = 0.5 * (lo + hi);
    if (zEval(mid) > zOhm) lo = mid;
    else hi = mid;
  }
  const nm = Math.round(0.5 * (lo + hi) * 1_000_000);
  return Math.floor((nm + 5_000) / 10_000) * 10_000;
}

// ---------------------------------------------------------------------------
// Sheet 1: Fabrication Drawing (`fab_drawing.svg`)
// ---------------------------------------------------------------------------

interface DrillHit {
  xNm: number;
  yNm: number;
  drillNm: number;
  slotNm: [number, number] | null;
  type: "PTH" | "NPTH" | "PTH (VIA)" | "PTH (BLIND)" | "PTH (BURIED)" | "PTH (uVIA)";
  tol: string;
  isThroughPth: boolean;
}

interface DrillGroup {
  key: string;
  symbol: string;
  drillNm: number;
  slotNm: [number, number] | null;
  type: DrillHit["type"];
  tol: string;
  qty: number;
  hits: DrillHit[];
}

function collectDrillGroups(board: BoardIrV1): {
  groups: DrillGroup[];
  totalHoles: number;
  minThroughPthNm: number | null;
} {
  const hits: DrillHit[] = [];

  for (const comp of board.components) {
    for (const pad of comp.pads ?? []) {
      if ((pad.hole_type ?? "none") === "none") continue;
      const drillNm =
        (pad.drill_nm ?? 0) > 0
          ? pad.drill_nm
          : pad.slot_nm
            ? Math.min(pad.slot_nm[0], pad.slot_nm[1])
            : 0;
      if (drillNm <= 0) continue;
      const wp = Array.isArray(pad.world_pos) ? pad.world_pos : [0, 0];
      const isPth = pad.hole_type === "pth";
      hits.push({
        xNm: wp[0],
        yNm: wp[1],
        drillNm,
        slotNm: pad.slot_nm ?? null,
        type: isPth ? "PTH" : "NPTH",
        tol: isPth ? "±0.08" : "±0.05",
        isThroughPth: isPth,
      });
    }
  }

  for (const via of getAllVias(board)) {
    if ((via.drill_nm ?? 0) <= 0 || !Array.isArray(via.pos)) continue;
    let type: DrillHit["type"] = "PTH (VIA)";
    let tol = "±0.08";
    let isThroughPth = true;
    if (via.kind === "blind") {
      type = "PTH (BLIND)";
      isThroughPth = false;
    } else if (via.kind === "buried") {
      type = "PTH (BURIED)";
      isThroughPth = false;
    } else if (via.kind === "micro") {
      type = "PTH (uVIA)";
      tol = "±0.05";
      isThroughPth = false;
    }
    hits.push({
      xNm: via.pos[0],
      yNm: via.pos[1],
      drillNm: via.drill_nm,
      slotNm: null,
      type,
      tol,
      isThroughPth,
    });
  }

  // Group deterministically
  const map = new Map<string, Omit<DrillGroup, "symbol">>();
  let minThroughPthNm: number | null = null;

  for (const h of hits) {
    if (h.isThroughPth) {
      if (minThroughPthNm === null || h.drillNm < minThroughPthNm) {
        minThroughPthNm = h.drillNm;
      }
    }
    const slotKey = h.slotNm ? `${h.slotNm[0]}x${h.slotNm[1]}` : "";
    const key = `${String(h.drillNm).padStart(10, "0")}|${h.type}|${slotKey}`;
    let g = map.get(key);
    if (!g) {
      g = {
        key,
        drillNm: h.drillNm,
        slotNm: h.slotNm,
        type: h.type,
        tol: h.tol,
        qty: 0,
        hits: [],
      };
      map.set(key, g);
    }
    g.qty++;
    g.hits.push(h);
  }

  const sorted = Array.from(map.values()).sort((a, b) => cmpAscii(a.key, b.key));
  const groups: DrillGroup[] = sorted.map((g, idx) => {
    g.hits.sort((a, b) => (a.xNm !== b.xNm ? a.xNm - b.xNm : a.yNm - b.yNm));
    return {
      ...g,
      symbol: drillSymbolForIndex(idx),
    };
  });

  return { groups, totalHoles: hits.length, minThroughPthNm };
}

function renderDrillGlyph(sym: string, cx: number, cy: number, r: number): string {
  const s = Math.max(3.2, Math.min(6.5, r));
  const color = "#0369a1";
  switch (sym) {
    case "+":
      return `<g data-sym="${escapeXml(sym)}" stroke="${color}" stroke-width="1.1"><line x1="${f2(cx - s)}" y1="${f2(cy)}" x2="${f2(cx + s)}" y2="${f2(cy)}"/><line x1="${f2(cx)}" y1="${f2(cy - s)}" x2="${f2(cx)}" y2="${f2(cy + s)}"/></g>`;
    case "×":
      return `<g data-sym="${escapeXml(sym)}" stroke="${color}" stroke-width="1.1"><line x1="${f2(cx - s * 0.78)}" y1="${f2(cy - s * 0.78)}" x2="${f2(cx + s * 0.78)}" y2="${f2(cy + s * 0.78)}"/><line x1="${f2(cx - s * 0.78)}" y1="${f2(cy + s * 0.78)}" x2="${f2(cx + s * 0.78)}" y2="${f2(cy - s * 0.78)}"/></g>`;
    case "△":
      return `<polygon data-sym="${escapeXml(sym)}" points="${f2(cx)},${f2(cy - s)} ${f2(cx + s * 0.9)},${f2(cy + s * 0.75)} ${f2(cx - s * 0.9)},${f2(cy + s * 0.75)}" fill="none" stroke="${color}" stroke-width="1.05"/>`;
    case "□":
      return `<rect data-sym="${escapeXml(sym)}" x="${f2(cx - s * 0.8)}" y="${f2(cy - s * 0.8)}" width="${f2(s * 1.6)}" height="${f2(s * 1.6)}" fill="none" stroke="${color}" stroke-width="1.05"/>`;
    case "◇":
      return `<polygon data-sym="${escapeXml(sym)}" points="${f2(cx)},${f2(cy - s)} ${f2(cx + s)},${f2(cy)} ${f2(cx)},${f2(cy + s)} ${f2(cx - s)},${f2(cy)}" fill="none" stroke="${color}" stroke-width="1.05"/>`;
    case "○":
      return `<circle data-sym="${escapeXml(sym)}" cx="${f2(cx)}" cy="${f2(cy)}" r="${f2(s * 0.85)}" fill="none" stroke="${color}" stroke-width="1.05"/>`;
    default:
      return `<g data-sym="${escapeXml(sym)}"><circle cx="${f2(cx)}" cy="${f2(cy)}" r="${f2(s * 0.95)}" fill="#ffffff" stroke="${color}" stroke-width="0.9"/><text x="${f2(cx)}" y="${f2(cy + 2.8)}" text-anchor="middle" font-family="monospace" font-size="7.5" font-weight="bold" fill="${color}">${escapeXml(sym)}</text></g>`;
  }
}

export function generateFabDrawingSvg(board: BoardIrV1): string {
  const outline = defaultOutline(board);
  validateDrawingBoard(board, outline);
  const bounds = outlineBounds(outline);
  const { groups: drillGroups, totalHoles, minThroughPthNm } = collectDrillGroups(board);

  // Main viewport for dimensioned board outline + drill map
  const vpX = 42;
  const vpY = 44;
  const vpW = 636;
  const vpH = 496;
  const padLeft = 72;
  const padRight = 46;
  const padTop = 64;
  const padBottom = 46;
  const availW = vpW - padLeft - padRight;
  const availH = vpH - padTop - padBottom;
  const scaleNm = Math.min(availW / bounds.w, availH / bounds.h); // px per nm
  const scaleMm = scaleNm * 1_000_000; // px per mm
  const drawW = bounds.w * scaleNm;
  const drawH = bounds.h * scaleNm;
  const boardSvgX = vpX + padLeft + (availW - drawW) / 2;
  const boardSvgY = vpY + padTop + (availH - drawH) / 2;

  const toSvg = (pt: Pt): [number, number] => [
    boardSvgX + (pt[0] - bounds.minX) * scaleNm,
    boardSvgY + (bounds.maxY - pt[1]) * scaleNm,
  ];

  const parts: string[] = [];
  parts.push(`<?xml version="1.0" encoding="UTF-8"?>`);
  parts.push(
    `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 ${SHEET_W} ${SHEET_H}" width="${SHEET_W}" height="${SHEET_H}">`,
  );
  parts.push(`<title>PCB Fabrication Drawing - IPC-6012 Class 2</title>`);
  parts.push(`<defs>`);
  parts.push(
    `<marker id="arrow-start" viewBox="0 0 8 8" refX="1" refY="4" markerWidth="6" markerHeight="6" orient="auto"><path d="M8,1 L1,4 L8,7 Z" fill="#0f172a"/></marker>`,
  );
  parts.push(
    `<marker id="arrow-end" viewBox="0 0 8 8" refX="7" refY="4" markerWidth="6" markerHeight="6" orient="auto"><path d="M0,1 L7,4 L0,7 Z" fill="#0f172a"/></marker>`,
  );
  parts.push(`</defs>`);

  parts.push(renderSheetFrame("SHEET 1 OF 2 — FABRICATION DRAWING"));

  // --- 1. Main Board Outline & Drill Map Viewport ---
  parts.push(`<g id="fab-board-view">`);
  parts.push(
    `<rect x="${vpX}" y="${vpY}" width="${vpW}" height="${vpH}" fill="#ffffff" stroke="#cbd5e1" stroke-width="0.9"/>`,
  );
  parts.push(
    `<text x="${vpX + 10}" y="${vpY + 18}" font-family="sans-serif" font-size="10.5" font-weight="bold" fill="#0f172a">BOARD PROFILE &amp; DRILL MAP (TOP VIEW)</text>`,
  );

  // Outer profile polygon
  if (outline.outer.length >= 3) {
    const ptsAttr = outline.outer
      .map((p) => {
        const [sx, sy] = toSvg(p);
        return `${f2(sx)},${f2(sy)}`;
      })
      .join(" ");
    parts.push(`<polygon points="${ptsAttr}" fill="#f8fafc" stroke="#0f172a" stroke-width="1.6"/>`);
  } else {
    const rx = Math.max(0, outline.corner_radius_nm * scaleNm);
    parts.push(
      `<rect x="${f2(boardSvgX)}" y="${f2(boardSvgY)}" width="${f2(drawW)}" height="${f2(drawH)}" rx="${f2(rx)}" ry="${f2(rx)}" fill="#f8fafc" stroke="#0f172a" stroke-width="1.6"/>`,
    );
  }

  // Cutouts
  for (const cutout of outline.cutouts) {
    if (cutout.length < 3) continue;
    const ptsAttr = cutout
      .map((p) => {
        const [sx, sy] = toSvg(p);
        return `${f2(sx)},${f2(sy)}`;
      })
      .join(" ");
    parts.push(
      `<polygon points="${ptsAttr}" fill="#ffffff" stroke="#0f172a" stroke-width="1.2" stroke-dasharray="4,2"/>`,
    );
  }

  // V-score lines
  for (let vi = 0; vi < outline.vscore_lines.length; vi++) {
    const [a, b] = outline.vscore_lines[vi]!;
    const [ax, ay] = toSvg(a);
    const [bx, by] = toSvg(b);
    parts.push(
      `<line x1="${f2(ax)}" y1="${f2(ay)}" x2="${f2(bx)}" y2="${f2(by)}" stroke="#dc2626" stroke-width="1.2" stroke-dasharray="8,3,2,3"/>`,
    );
    const mx = (ax + bx) / 2;
    const my = (ay + by) / 2;
    parts.push(
      `<text x="${f2(mx + 4)}" y="${f2(my - 4)}" font-family="monospace" font-size="7.5" fill="#dc2626">V-SCORE</text>`,
    );
  }

  // Origin datum crosshair at (0, 0)
  const [ox, oy] = toSvg([0, 0]);
  parts.push(
    `<g id="origin-datum" stroke="#64748b" stroke-width="0.8"><circle cx="${f2(ox)}" cy="${f2(oy)}" r="4.5" fill="none"/><line x1="${f2(ox - 8)}" y1="${f2(oy)}" x2="${f2(ox + 8)}" y2="${f2(oy)}"/><line x1="${f2(ox)}" y1="${f2(oy - 8)}" x2="${f2(ox)}" y2="${f2(oy + 8)}"/></g>`,
  );
  parts.push(
    `<text x="${f2(ox + 6)}" y="${f2(oy + 12)}" font-family="monospace" font-size="7.5" fill="#475569">DATUM (0,0)</text>`,
  );

  // Dimension: Overall Width (top)
  const dimTopY = boardSvgY - 22;
  parts.push(
    `<line x1="${f2(boardSvgX)}" y1="${f2(boardSvgY - 3)}" x2="${f2(boardSvgX)}" y2="${f2(dimTopY - 5)}" stroke="#334155" stroke-width="0.7"/>`,
  );
  parts.push(
    `<line x1="${f2(boardSvgX + drawW)}" y1="${f2(boardSvgY - 3)}" x2="${f2(boardSvgX + drawW)}" y2="${f2(dimTopY - 5)}" stroke="#334155" stroke-width="0.7"/>`,
  );
  parts.push(
    `<line x1="${f2(boardSvgX + 2)}" y1="${f2(dimTopY)}" x2="${f2(boardSvgX + drawW - 2)}" y2="${f2(dimTopY)}" stroke="#0f172a" stroke-width="0.9" marker-start="url(#arrow-start)" marker-end="url(#arrow-end)"/>`,
  );
  parts.push(
    `<text x="${f2(boardSvgX + drawW / 2)}" y="${f2(dimTopY - 5)}" text-anchor="middle" font-family="monospace" font-size="9.5" font-weight="bold" fill="#0f172a">${fmtNmMm(outline.width_nm, 2)} mm ±0.15</text>`,
  );

  // Dimension: Overall Height (left)
  const dimLeftX = boardSvgX - 24;
  parts.push(
    `<line x1="${f2(boardSvgX - 3)}" y1="${f2(boardSvgY)}" x2="${f2(dimLeftX - 5)}" y2="${f2(boardSvgY)}" stroke="#334155" stroke-width="0.7"/>`,
  );
  parts.push(
    `<line x1="${f2(boardSvgX - 3)}" y1="${f2(boardSvgY + drawH)}" x2="${f2(dimLeftX - 5)}" y2="${f2(boardSvgY + drawH)}" stroke="#334155" stroke-width="0.7"/>`,
  );
  parts.push(
    `<line x1="${f2(dimLeftX)}" y1="${f2(boardSvgY + 2)}" x2="${f2(dimLeftX)}" y2="${f2(boardSvgY + drawH - 2)}" stroke="#0f172a" stroke-width="0.9" marker-start="url(#arrow-start)" marker-end="url(#arrow-end)"/>`,
  );
  parts.push(
    `<text x="${f2(dimLeftX - 6)}" y="${f2(boardSvgY + drawH / 2)}" text-anchor="middle" font-family="monospace" font-size="9.5" font-weight="bold" fill="#0f172a" transform="rotate(-90 ${f2(dimLeftX - 6)} ${f2(boardSvgY + drawH / 2)})">${fmtNmMm(outline.height_nm, 2)} mm ±0.15</text>`,
  );

  // Corner radius callout
  if (outline.corner_radius_nm > 0) {
    parts.push(
      `<text x="${f2(boardSvgX + drawW - 4)}" y="${f2(boardSvgY + drawH + 15)}" text-anchor="end" font-family="monospace" font-size="8.5" fill="#334155">CORNER RADIUS: R${fmtNmMm(outline.corner_radius_nm, 2)} mm (4X)</text>`,
    );
  }

  // Stamp deterministic drill hit symbols onto board
  parts.push(`<g id="drill-hits">`);
  for (const grp of drillGroups) {
    const rPx = Math.max(3.5, (grp.drillNm / 2) * scaleNm);
    for (const h of grp.hits) {
      const [hx, hy] = toSvg([h.xNm, h.yNm]);
      if (h.slotNm) {
        const sw = h.slotNm[0] * scaleNm;
        const sh = h.slotNm[1] * scaleNm;
        const sr = Math.min(sw, sh) / 2;
        parts.push(
          `<rect x="${f2(hx - sw / 2)}" y="${f2(hy - sh / 2)}" width="${f2(sw)}" height="${f2(sh)}" rx="${f2(sr)}" ry="${f2(sr)}" fill="none" stroke="#0369a1" stroke-width="0.9"/>`,
        );
      }
      parts.push(renderDrillGlyph(grp.symbol, hx, hy, rPx));
    }
  }
  parts.push(`</g>`);
  parts.push(`</g>`);

  // --- 2. Drill Chart Table (Top-Right) ---
  const dcX = 694;
  const dcY = 44;
  const dcW = 466;
  const dcH = 290;
  parts.push(`<g id="drill-chart">`);
  parts.push(`<rect x="${dcX}" y="${dcY}" width="${dcW}" height="${dcH}" fill="#ffffff" stroke="#0f172a" stroke-width="1.1"/>`);
  parts.push(`<rect x="${dcX}" y="${dcY}" width="${dcW}" height="22" fill="#0f172a"/>`);
  parts.push(
    `<text x="${dcX + 8}" y="${dcY + 15}" font-family="sans-serif" font-size="10" font-weight="bold" fill="#ffffff">DRILL CHART (FINISHED HOLE SIZES IN MM)</text>`,
  );

  // Table headers
  const hdrY = dcY + 38;
  parts.push(`<rect x="${dcX + 1}" y="${dcY + 22}" width="${dcW - 2}" height="20" fill="#e2e8f0"/>`);
  const cols = [dcX + 24, dcX + 98, dcX + 214, dcX + 304, dcX + 432];
  parts.push(`<text x="${cols[0]}" y="${hdrY - 2}" text-anchor="middle" font-family="monospace" font-size="9" font-weight="bold" fill="#0f172a">SYM</text>`);
  parts.push(`<text x="${cols[1]}" y="${hdrY - 2}" text-anchor="middle" font-family="monospace" font-size="9" font-weight="bold" fill="#0f172a">SIZE</text>`);
  parts.push(`<text x="${cols[2]}" y="${hdrY - 2}" text-anchor="middle" font-family="monospace" font-size="9" font-weight="bold" fill="#0f172a">TOL</text>`);
  parts.push(`<text x="${cols[3]}" y="${hdrY - 2}" text-anchor="middle" font-family="monospace" font-size="9" font-weight="bold" fill="#0f172a">TYPE</text>`);
  parts.push(`<text x="${cols[4]}" y="${hdrY - 2}" text-anchor="middle" font-family="monospace" font-size="9" font-weight="bold" fill="#0f172a">QTY</text>`);

  const maxDrillRows = 11;
  const rowH = 18;
  const shownGroups = drillGroups.slice(0, maxDrillRows);
  for (let i = 0; i < shownGroups.length; i++) {
    const g = shownGroups[i]!;
    const ry = dcY + 42 + i * rowH;
    if (i % 2 === 1) {
      parts.push(`<rect x="${dcX + 1}" y="${ry}" width="${dcW - 2}" height="${rowH}" fill="#f8fafc"/>`);
    }
    const sizeStr = g.slotNm
      ? `${fmtNmMm(g.slotNm[0], 2)}x${fmtNmMm(g.slotNm[1], 2)}`
      : `${fmtNmMm(g.drillNm, 2)}`;
    const typeStr = g.slotNm ? `${g.type} SLOT` : g.type;
    parts.push(`<text x="${cols[0]}" y="${ry + 13}" text-anchor="middle" font-family="monospace" font-size="10" font-weight="bold" fill="#0369a1">${escapeXml(g.symbol)}</text>`);
    parts.push(`<text x="${cols[1]}" y="${ry + 13}" text-anchor="middle" font-family="monospace" font-size="9" fill="#0f172a">${escapeXml(sizeStr)}</text>`);
    parts.push(`<text x="${cols[2]}" y="${ry + 13}" text-anchor="middle" font-family="monospace" font-size="9" fill="#334155">${escapeXml(g.tol)}</text>`);
    parts.push(`<text x="${cols[3]}" y="${ry + 13}" text-anchor="middle" font-family="monospace" font-size="9" fill="#0f172a">${escapeXml(typeStr)}</text>`);
    parts.push(`<text x="${cols[4]}" y="${ry + 13}" text-anchor="middle" font-family="monospace" font-size="9" font-weight="bold" fill="#0f172a">${g.qty}</text>`);
  }
  if (drillGroups.length === 0) {
    parts.push(
      `<text x="${dcX + dcW / 2}" y="${dcY + 76}" text-anchor="middle" font-family="monospace" font-size="9.5" fill="#64748b">NO DRILLED HOLES</text>`,
    );
  } else if (drillGroups.length > maxDrillRows) {
    parts.push(
      `<text x="${dcX + 10}" y="${dcY + 42 + maxDrillRows * rowH + 11}" font-family="monospace" font-size="8" fill="#64748b">+ ${drillGroups.length - maxDrillRows} additional drill tool(s)</text>`,
    );
  }

  // Drill chart footer summary
  const footY = dcY + dcH - 36;
  parts.push(`<line x1="${dcX}" y1="${footY}" x2="${dcX + dcW}" y2="${footY}" stroke="#0f172a" stroke-width="0.9"/>`);
  const minStr = minThroughPthNm !== null ? `${fmtNmMm(minThroughPthNm, 2)} mm` : "N/A";
  const aspectStr =
    minThroughPthNm !== null && minThroughPthNm > 0
      ? `${(outline.thickness_nm / minThroughPthNm).toFixed(2)}:1`
      : "N/A";
  parts.push(
    `<text x="${dcX + 10}" y="${footY + 14}" font-family="monospace" font-size="9" font-weight="bold" fill="#0f172a">TOTAL HOLES: ${totalHoles}   |   MIN PTH DRILL: ${escapeXml(minStr)}</text>`,
  );
  parts.push(
    `<text x="${dcX + 10}" y="${footY + 28}" font-family="monospace" font-size="9" fill="#334155">DRILL ASPECT RATIO: ${escapeXml(aspectStr)} (${fmtNmMm(outline.thickness_nm, 2)} mm / ${escapeXml(minStr)})</text>`,
  );
  parts.push(`</g>`);

  // --- 3. Stackup Cross-Section Diagram & Table (Middle-Right) ---
  const stX = 694;
  const stY = 348;
  const stW = 466;
  const stH = 276;
  parts.push(`<g id="stackup-diagram">`);
  parts.push(`<rect x="${stX}" y="${stY}" width="${stW}" height="${stH}" fill="#ffffff" stroke="#0f172a" stroke-width="1.1"/>`);
  parts.push(`<rect x="${stX}" y="${stY}" width="${stW}" height="22" fill="#0f172a"/>`);
  parts.push(
    `<text x="${stX + 8}" y="${stY + 15}" font-family="sans-serif" font-size="10" font-weight="bold" fill="#ffffff">STACKUP CROSS-SECTION (${outline.layer_count}L — ${escapeXml(outline.stackup.toUpperCase())})</text>`,
  );

  // Build alternating layer rows from `outline.dielectrics`
  interface StackRow {
    label: string;
    kind: "mask" | "copper" | "prepreg" | "core";
    material: string;
    thickMm: string;
    erStr: string;
  }
  const copperLayers = activeCopperLayers(outline.layer_count);
  const dielectrics: DielectricLayer[] =
    outline.dielectrics.length > 0
      ? outline.dielectrics
      : [{ thickness_nm: Math.max(100_000, outline.thickness_nm - 70_000), er_x100: 450, is_core: true }];

  const stackRows: StackRow[] = [];
  stackRows.push({
    label: "Top Mask",
    kind: "mask",
    material: "LPI Green",
    thickMm: "0.015",
    erStr: "3.80",
  });
  const outerCuMm = (outline.copper_oz * 0.035).toFixed(3);
  const innerCuMm = "0.015";
  for (let i = 0; i < copperLayers.length; i++) {
    const lName = copperLayers[i]!;
    const isOuter = lName === "top" || lName === "bottom";
    const niceName =
      lName === "top"
        ? "L1 F.Cu"
        : lName === "bottom"
          ? `L${copperLayers.length} B.Cu`
          : `L${i + 1} ${lName.toUpperCase()}.Cu`;
    stackRows.push({
      label: niceName,
      kind: "copper",
      material: isOuter ? `${outline.copper_oz} oz Cu` : "0.5 oz Cu",
      thickMm: isOuter ? outerCuMm : innerCuMm,
      erStr: "-",
    });
    if (i < dielectrics.length) {
      const d = dielectrics[i]!;
      stackRows.push({
        label: d.is_core ? `Core ${i + 1}` : `PP ${i + 1}`,
        kind: d.is_core ? "core" : "prepreg",
        material: d.is_core ? "FR-4 Core" : "Prepreg",
        thickMm: fmtNmMm(d.thickness_nm, 3),
        erStr: (d.er_x100 / 100).toFixed(2),
      });
    }
  }
  stackRows.push({
    label: "Bot Mask",
    kind: "mask",
    material: "LPI Green",
    thickMm: "0.015",
    erStr: "3.80",
  });

  // Table header inside stackup box
  const sTblX = stX + 94;
  parts.push(`<rect x="${sTblX}" y="${stY + 22}" width="${stW - 95}" height="18" fill="#e2e8f0"/>`);
  parts.push(`<text x="${sTblX + 6}" y="${stY + 34}" font-family="monospace" font-size="8.5" font-weight="bold" fill="#0f172a">LAYER</text>`);
  parts.push(`<text x="${sTblX + 106}" y="${stY + 34}" font-family="monospace" font-size="8.5" font-weight="bold" fill="#0f172a">MATERIAL</text>`);
  parts.push(`<text x="${sTblX + 236}" y="${stY + 34}" text-anchor="end" font-family="monospace" font-size="8.5" font-weight="bold" fill="#0f172a">THICK(mm)</text>`);
  parts.push(`<text x="${sTblX + 356}" y="${stY + 34}" text-anchor="end" font-family="monospace" font-size="8.5" font-weight="bold" fill="#0f172a">Er</text>`);

  const usableStackH = stH - 64;
  const sRowH = Math.min(18, usableStackH / stackRows.length);
  const fontSz = sRowH < 13 ? 7.5 : 8.5;

  for (let i = 0; i < stackRows.length; i++) {
    const r = stackRows[i]!;
    const ry = stY + 42 + i * sRowH;
    const fillCol =
      r.kind === "mask"
        ? "#16a34a"
        : r.kind === "copper"
          ? "#d97706"
          : r.kind === "core"
            ? "#d6d3d1"
            : "#bbf7d0";
    // Visual cross-section strip
    const barH = Math.max(4, sRowH - 1.5);
    parts.push(
      `<rect x="${stX + 10}" y="${f2(ry + 0.75)}" width="74" height="${f2(barH)}" fill="${fillCol}" stroke="#334155" stroke-width="0.5"/>`,
    );
    // Table text
    const ty = ry + sRowH * 0.74;
    parts.push(`<text x="${sTblX + 6}" y="${f2(ty)}" font-family="monospace" font-size="${fontSz}" fill="#0f172a">${escapeXml(r.label)}</text>`);
    parts.push(`<text x="${sTblX + 106}" y="${f2(ty)}" font-family="monospace" font-size="${fontSz}" fill="#334155">${escapeXml(r.material)}</text>`);
    parts.push(`<text x="${sTblX + 236}" y="${f2(ty)}" text-anchor="end" font-family="monospace" font-size="${fontSz}" fill="#0f172a">${escapeXml(r.thickMm)}</text>`);
    parts.push(`<text x="${sTblX + 356}" y="${f2(ty)}" text-anchor="end" font-family="monospace" font-size="${fontSz}" fill="#0f172a">${escapeXml(r.erStr)}</text>`);
  }

  parts.push(
    `<line x1="${stX}" y1="${stY + stH - 20}" x2="${stX + stW}" y2="${stY + stH - 20}" stroke="#cbd5e1" stroke-width="0.8"/>`,
  );
  parts.push(
    `<text x="${stX + 10}" y="${stY + stH - 6}" font-family="monospace" font-size="8.5" font-weight="bold" fill="#0f172a">NOMINAL FINISHED THICKNESS: ${fmtNmMm(outline.thickness_nm, 2)} mm ±10%</text>`,
  );
  parts.push(`</g>`);

  // --- 4. Numbered IPC-6012 Class 2 Fabrication Notes (Bottom-Left) ---
  const fnX = 42;
  const fnY = 554;
  const fnW = 368;
  const fnH = 248;
  const fabNotes: string[] = [
    "1. FABRICATE PER IPC-6012 CLASS 2; MATERIAL FR-4 TG150+ (UL94 V-0).",
    `2. FINISHED THICKNESS: ${fmtNmMm(outline.thickness_nm, 2)} mm ±10%, ${outline.layer_count} LAYERS, ${outline.copper_oz} oz OUTER CU.`,
    "3. SURFACE FINISH: ENIG (2u\" Au / 120u\" Ni) OR LEAD-FREE HASL (RoHS).",
    "4. SOLDER MASK: LPI GREEN BOTH SIDES PER IPC-SM-840 CLASS H.",
    "5. SILKSCREEN: WHITE EPOXY NON-CONDUCTIVE INK, CLIP OFF PADS.",
    "6. ELECTRICAL TEST: 100% IPC-D-356A CONTINUITY & ISOLATION TEST.",
    `7. MIN TRACE / SPACE: ${fmtNmMm(board.rules?.min_trace_nm ?? 150_000, 3)} / ${fmtNmMm(board.rules?.min_clearance_nm ?? 150_000, 3)} mm.`,
    "8. ALL DIMENSIONS IN MM; PROFILE TOLERANCE ±0.15 mm UNLESS NOTED.",
  ];
  if (outline.vscore_lines.length > 0 || board.panel) {
    fabNotes.push("9. PANEL V-SCORE: 30° BLADE, RESIDUAL WEB 0.30 ±0.10 mm.");
  }

  parts.push(`<g id="fab-notes">`);
  parts.push(`<rect x="${fnX}" y="${fnY}" width="${fnW}" height="${fnH}" fill="#ffffff" stroke="#0f172a" stroke-width="1.1"/>`);
  parts.push(`<rect x="${fnX}" y="${fnY}" width="${fnW}" height="22" fill="#0f172a"/>`);
  parts.push(
    `<text x="${fnX + 8}" y="${fnY + 15}" font-family="sans-serif" font-size="10" font-weight="bold" fill="#ffffff">FABRICATION NOTES (IPC-6012 CLASS 2)</text>`,
  );
  for (let i = 0; i < fabNotes.length; i++) {
    parts.push(
      `<text x="${fnX + 8}" y="${fnY + 40 + i * 21}" font-family="monospace" font-size="8.2" fill="#0f172a">${escapeXml(fabNotes[i]!)}</text>`,
    );
  }
  parts.push(`</g>`);

  // --- 5. Controlled Impedance Table (Bottom-Middle) ---
  const impX = 424;
  const impY = 554;
  const impW = 354;
  const impH = 248;
  const outerRef = outline.layer_count >= 4 ? "In1/InN" : "B.Cu";
  const w50Se = calcOuterImpedanceWidthNm(outline.stackup, 50, false);
  const w90Diff = calcOuterImpedanceWidthNm(outline.stackup, 90, true);
  const w100Diff = calcOuterImpedanceWidthNm(outline.stackup, 100, true);

  interface ImpRow {
    target: string;
    mode: string;
    layer: string;
    ref: string;
    width: string;
    gap: string;
  }
  const impRows: ImpRow[] = [
    {
      target: "50Ω",
      mode: "SE",
      layer: "F.Cu / B.Cu",
      ref: outerRef,
      width: `${fmtNmMm(w50Se, 3)}`,
      gap: "-",
    },
    {
      target: "90Ω",
      mode: "Diff",
      layer: "F.Cu / B.Cu",
      ref: outerRef,
      width: `${fmtNmMm(w90Diff, 3)}`,
      gap: "0.150",
    },
    {
      target: "100Ω",
      mode: "Diff",
      layer: "F.Cu / B.Cu",
      ref: outerRef,
      width: `${fmtNmMm(w100Diff, 3)}`,
      gap: "0.150",
    },
  ];
  if (outline.layer_count >= 6) {
    const wIn2Se = calcInnerStriplineWidthNm(dielectrics, 3, 50, false);
    if (wIn2Se !== null) {
      impRows.push({
        target: "50Ω",
        mode: "SE (SL)",
        layer: "In2.Cu",
        ref: "In1 / In3",
        width: `${fmtNmMm(wIn2Se, 3)}`,
        gap: "-",
      });
    }
    const wIn2Diff = calcInnerStriplineWidthNm(dielectrics, 3, 100, true, 0.15);
    if (wIn2Diff !== null) {
      impRows.push({
        target: "100Ω",
        mode: "Diff (SL)",
        layer: "In2.Cu",
        ref: "In1 / In3",
        width: `${fmtNmMm(wIn2Diff, 3)}`,
        gap: "0.150",
      });
    }
  }

  parts.push(`<g id="impedance-table">`);
  parts.push(`<rect x="${impX}" y="${impY}" width="${impW}" height="${impH}" fill="#ffffff" stroke="#0f172a" stroke-width="1.1"/>`);
  parts.push(`<rect x="${impX}" y="${impY}" width="${impW}" height="22" fill="#0f172a"/>`);
  parts.push(
    `<text x="${impX + 8}" y="${impY + 15}" font-family="sans-serif" font-size="10" font-weight="bold" fill="#ffffff">CONTROLLED IMPEDANCE TABLE (±10%)</text>`,
  );
  parts.push(`<rect x="${impX + 1}" y="${impY + 22}" width="${impW - 2}" height="20" fill="#e2e8f0"/>`);
  const ic = [impX + 10, impX + 56, impX + 120, impX + 202, impX + 294, impX + 344];
  parts.push(`<text x="${ic[0]}" y="${impY + 35}" font-family="monospace" font-size="8.5" font-weight="bold" fill="#0f172a">Z0</text>`);
  parts.push(`<text x="${ic[1]}" y="${impY + 35}" font-family="monospace" font-size="8.5" font-weight="bold" fill="#0f172a">MODE</text>`);
  parts.push(`<text x="${ic[2]}" y="${impY + 35}" font-family="monospace" font-size="8.5" font-weight="bold" fill="#0f172a">LAYER</text>`);
  parts.push(`<text x="${ic[3]}" y="${impY + 35}" font-family="monospace" font-size="8.5" font-weight="bold" fill="#0f172a">REF</text>`);
  parts.push(`<text x="${ic[4]}" y="${impY + 35}" text-anchor="end" font-family="monospace" font-size="8.5" font-weight="bold" fill="#0f172a">W(mm)</text>`);
  parts.push(`<text x="${ic[5]}" y="${impY + 35}" text-anchor="end" font-family="monospace" font-size="8.5" font-weight="bold" fill="#0f172a">GAP</text>`);

  for (let i = 0; i < impRows.length; i++) {
    const r = impRows[i]!;
    const ry = impY + 42 + i * 24;
    if (i % 2 === 1) {
      parts.push(`<rect x="${impX + 1}" y="${ry}" width="${impW - 2}" height="24" fill="#f8fafc"/>`);
    }
    parts.push(`<text x="${ic[0]}" y="${ry + 16}" font-family="monospace" font-size="8.5" font-weight="bold" fill="#0f172a">${escapeXml(r.target)}</text>`);
    parts.push(`<text x="${ic[1]}" y="${ry + 16}" font-family="monospace" font-size="8.5" fill="#334155">${escapeXml(r.mode)}</text>`);
    parts.push(`<text x="${ic[2]}" y="${ry + 16}" font-family="monospace" font-size="8.5" fill="#0f172a">${escapeXml(r.layer)}</text>`);
    parts.push(`<text x="${ic[3]}" y="${ry + 16}" font-family="monospace" font-size="8.5" fill="#334155">${escapeXml(r.ref)}</text>`);
    parts.push(`<text x="${ic[4]}" y="${ry + 16}" text-anchor="end" font-family="monospace" font-size="8.5" font-weight="bold" fill="#0f172a">${escapeXml(r.width)}</text>`);
    parts.push(`<text x="${ic[5]}" y="${ry + 16}" text-anchor="end" font-family="monospace" font-size="8.5" fill="#0f172a">${escapeXml(r.gap)}</text>`);
  }
  parts.push(
    `<text x="${impX + 8}" y="${impY + impH - 14}" font-family="monospace" font-size="8" fill="#475569">FAB TO ADJUST TRACE WIDTH ±10% TO HIT TARGET Z0 ON COUPON.</text>`,
  );
  parts.push(`</g>`);

  // --- 6. Title Block (Bottom-Right) ---
  parts.push(
    renderTitleBlock(
      792,
      638,
      368,
      164,
      "FABRICATION DRAWING",
      "SHEET 1 OF 2",
      outline,
      board.rules?.name ?? "default",
      scaleMm / 3.78, // approximate drawing scale relative to 96dpi mm
    ),
  );

  parts.push(`</svg>`);
  return parts.join("\n") + "\n";
}

// ---------------------------------------------------------------------------
// Sheet 2: Assembly Drawing (`assembly_drawing.svg`)
// ---------------------------------------------------------------------------

interface BomRow {
  item: number;
  qty: number;
  refdesList: string[];
  value: string;
  footprint: string;
  lcsc: string;
  mount: string;
  dnp: boolean;
}

function buildGroupedBom(components: ComponentIr[]): {
  rows: BomRow[];
  totalPopulated: number;
  totalDnp: number;
} {
  const groups = new Map<string, BomRow>();
  let totalPopulated = 0;
  let totalDnp = 0;

  const sortedComps = [...components].sort((a, b) => cmpNaturalRef(a.refdes ?? "", b.refdes ?? ""));
  for (const c of sortedComps) {
    if (c.dnp) totalDnp++;
    else totalPopulated++;

    const val = c.value || "-";
    const fp = c.footprint_name ?? "";
    const lcsc = c.lcsc ?? "";
    const mpn = c.mpn ?? "";
    const mount = (c.mount_type ?? "smd").toUpperCase();
    const key = `${c.dnp ? "1" : "0"}|${val}|${fp}|${lcsc}|${mpn}|${mount}`;
    let row = groups.get(key);
    if (!row) {
      row = {
        item: 0,
        qty: 0,
        refdesList: [],
        value: val,
        footprint: fp,
        lcsc: lcsc || mpn || "-",
        mount: c.dnp ? `${mount} (DNP)` : mount,
        dnp: Boolean(c.dnp),
      };
      groups.set(key, row);
    }
    row.qty++;
    row.refdesList.push(c.refdes ?? "");
  }

  const rows = Array.from(groups.values());
  for (const r of rows) {
    r.refdesList.sort(cmpNaturalRef);
  }
  rows.sort((a, b) => {
    if (a.dnp !== b.dnp) return a.dnp ? 1 : -1;
    const ra = a.refdesList[0] ?? "";
    const rb = b.refdesList[0] ?? "";
    return cmpNaturalRef(ra, rb);
  });
  rows.forEach((r, idx) => {
    r.item = idx + 1;
  });

  return { rows, totalPopulated, totalDnp };
}

function findPin1Pad(comp: ComponentIr): Pt | null {
  const pads = Array.isArray(comp.pads) ? comp.pads : [];
  if (pads.length === 0) return null;
  const preferred = pads.find((p) => {
    const id = (p.id ?? "").toUpperCase();
    return id === "1" || id === "A1" || id === "K" || id === "C" || id === "A";
  });
  const target = preferred ?? (pads.length >= 3 ? pads[0] : undefined);
  return target && Array.isArray(target.world_pos) ? target.world_pos : null;
}

function renderAssemblyViewport(
  id: string,
  label: string,
  vpX: number,
  vpY: number,
  vpW: number,
  vpH: number,
  outline: BoardOutlineIr,
  comps: ComponentIr[],
  mirrorX: boolean,
): { svg: string; scaleMm: number } {
  const bounds = outlineBounds(outline);
  const padX = 28;
  const padTop = 34;
  const padBottom = 20;
  const availW = vpW - padX * 2;
  const availH = vpH - padTop - padBottom;
  const scaleNm = Math.min(availW / bounds.w, availH / bounds.h);
  const drawW = bounds.w * scaleNm;
  const drawH = bounds.h * scaleNm;
  const bx = vpX + padX + (availW - drawW) / 2;
  const by = vpY + padTop + (availH - drawH) / 2;

  const toSvg = (pt: Pt): [number, number] => {
    const xCoord = mirrorX ? bounds.maxX - pt[0] : pt[0] - bounds.minX;
    return [bx + xCoord * scaleNm, by + (bounds.maxY - pt[1]) * scaleNm];
  };

  const parts: string[] = [];
  parts.push(`<g id="${escapeXml(id)}">`);
  parts.push(`<rect x="${vpX}" y="${vpY}" width="${vpW}" height="${vpH}" fill="#ffffff" stroke="#cbd5e1" stroke-width="0.9"/>`);
  parts.push(
    `<text x="${vpX + 10}" y="${vpY + 18}" font-family="sans-serif" font-size="10.5" font-weight="bold" fill="#0f172a">${escapeXml(label)}</text>`,
  );

  // Board outline
  if (outline.outer.length >= 3) {
    const ptsAttr = outline.outer
      .map((p) => {
        const [sx, sy] = toSvg(p);
        return `${f2(sx)},${f2(sy)}`;
      })
      .join(" ");
    parts.push(`<polygon points="${ptsAttr}" fill="#f8fafc" stroke="#0f172a" stroke-width="1.4"/>`);
  } else {
    const rx = Math.max(0, outline.corner_radius_nm * scaleNm);
    parts.push(
      `<rect x="${f2(bx)}" y="${f2(by)}" width="${f2(drawW)}" height="${f2(drawH)}" rx="${f2(rx)}" ry="${f2(rx)}" fill="#f8fafc" stroke="#0f172a" stroke-width="1.4"/>`,
    );
  }

  for (const cutout of outline.cutouts) {
    if (cutout.length < 3) continue;
    const ptsAttr = cutout
      .map((p) => {
        const [sx, sy] = toSvg(p);
        return `${f2(sx)},${f2(sy)}`;
      })
      .join(" ");
    parts.push(
      `<polygon points="${ptsAttr}" fill="#ffffff" stroke="#64748b" stroke-width="1" stroke-dasharray="3,2"/>`,
    );
  }

  const sortedComps = [...comps].sort((a, b) => cmpNaturalRef(a.refdes ?? "", b.refdes ?? ""));
  for (const comp of sortedComps) {
    const refdes = comp.refdes ?? "";
    parts.push(`<g data-refdes="${escapeXml(refdes)}"${comp.dnp ? ' data-dnp="true"' : ""}>`);

    // 1. Dashed courtyard
    const cyCorners = compRectWorldPoly(comp, comp.courtyard ?? comp.body).map(toSvg);
    const cyPts = cyCorners.map(([x, y]) => `${f2(x)},${f2(y)}`).join(" ");
    parts.push(
      `<polygon points="${cyPts}" fill="none" stroke="#94a3b8" stroke-width="0.7" stroke-dasharray="3,2"/>`,
    );

    // 2. Subtle pads
    for (const pad of comp.pads ?? []) {
      const wp: Pt = Array.isArray(pad.world_pos) ? pad.world_pos : [0, 0];
      const sz = Array.isArray(pad.size) ? pad.size : [0, 0];
      const [px, py] = toSvg(wp);
      const pw = Math.max(1.2, (sz[0] ?? 0) * scaleNm);
      const ph = Math.max(1.2, (sz[1] ?? 0) * scaleNm);
      if (pad.shape === "circle") {
        parts.push(
          `<circle cx="${f2(px)}" cy="${f2(py)}" r="${f2(Math.min(pw, ph) / 2)}" fill="#e2e8f0" stroke="#94a3b8" stroke-width="0.5"/>`,
        );
      } else {
        const rotDeg = ((mirrorX ? 1 : -1) * (pad.world_rot_mdeg ?? 0)) / 1000;
        parts.push(
          `<rect x="${f2(px - pw / 2)}" y="${f2(py - ph / 2)}" width="${f2(pw)}" height="${f2(ph)}" fill="#e2e8f0" stroke="#94a3b8" stroke-width="0.5" transform="rotate(${f2(rotDeg)} ${f2(px)} ${f2(py)})"/>`,
        );
      }
    }

    // 3. Solid body outline
    const bodyCorners = compRectWorldPoly(comp, comp.body).map(toSvg);
    const bodyPts = bodyCorners.map(([x, y]) => `${f2(x)},${f2(y)}`).join(" ");
    parts.push(
      `<polygon points="${bodyPts}" fill="${comp.dnp ? "#fef2f2" : "#f1f5f9"}" stroke="${comp.dnp ? "#dc2626" : "#0f172a"}" stroke-width="1.1"/>`,
    );

    // 4. Pin-1 polarity dot + corner chamfer indicator
    const pin1World = findPin1Pad(comp);
    if (pin1World) {
      const [p1x, p1y] = toSvg(pin1World);
      // Find closest body corner to Pin-1 to draw chamfer tick
      let bestIdx = 0;
      let bestD = Number.POSITIVE_INFINITY;
      for (let i = 0; i < 4; i++) {
        const dx = bodyCorners[i]![0] - p1x;
        const dy = bodyCorners[i]![1] - p1y;
        const d = dx * dx + dy * dy;
        if (d < bestD) {
          bestD = d;
          bestIdx = i;
        }
      }
      const c0 = bodyCorners[bestIdx]!;
      const cPrev = bodyCorners[(bestIdx + 3) % 4]!;
      const cNext = bodyCorners[(bestIdx + 1) % 4]!;
      const lerp = (a: [number, number], b: [number, number], t: number): [number, number] => [
        a[0] + (b[0] - a[0]) * t,
        a[1] + (b[1] - a[1]) * t,
      ];
      const chA = lerp(c0, cPrev, 0.25);
      const chB = lerp(c0, cNext, 0.25);
      parts.push(
        `<polygon points="${f2(c0[0])},${f2(c0[1])} ${f2(chA[0])},${f2(chA[1])} ${f2(chB[0])},${f2(chB[1])}" fill="#0f172a"/>`,
      );
      parts.push(`<circle cx="${f2(p1x)}" cy="${f2(p1y)}" r="2.2" fill="#2563eb"/>`);
    }

    // 5. Clean RefDes label centered on body
    const [cx, cy] = toSvg(Array.isArray(comp.pos) ? comp.pos : [0, 0]);
    const bodyWpx = Math.hypot(
      bodyCorners[1]![0] - bodyCorners[0]![0],
      bodyCorners[1]![1] - bodyCorners[0]![1],
    );
    const bodyHpx = Math.hypot(
      bodyCorners[3]![0] - bodyCorners[0]![0],
      bodyCorners[3]![1] - bodyCorners[0]![1],
    );
    const minDim = Math.min(bodyWpx, bodyHpx);
    const refFont = Math.max(5.5, Math.min(10, minDim * 0.42));
    parts.push(
      `<text x="${f2(cx)}" y="${f2(cy + refFont * 0.35)}" text-anchor="middle" font-family="monospace" font-size="${f2(refFont)}" font-weight="bold" fill="#0f172a">${escapeXml(refdes)}</text>`,
    );

    // 6. Bold Red X + DNP Badge on DNP parts
    if (comp.dnp) {
      parts.push(
        `<line x1="${f2(bodyCorners[0]![0])}" y1="${f2(bodyCorners[0]![1])}" x2="${f2(bodyCorners[2]![0])}" y2="${f2(bodyCorners[2]![1])}" stroke="#dc2626" stroke-width="2.0"/>`,
      );
      parts.push(
        `<line x1="${f2(bodyCorners[1]![0])}" y1="${f2(bodyCorners[1]![1])}" x2="${f2(bodyCorners[3]![0])}" y2="${f2(bodyCorners[3]![1])}" stroke="#dc2626" stroke-width="2.0"/>`,
      );
      const badgeW = 24;
      const badgeH = 10;
      const byBadge = Math.min(bodyCorners[0]![1], bodyCorners[1]![1], bodyCorners[2]![1], bodyCorners[3]![1]) - badgeH - 2;
      parts.push(
        `<rect x="${f2(cx - badgeW / 2)}" y="${f2(byBadge)}" width="${badgeW}" height="${badgeH}" rx="2" fill="#dc2626"/>`,
      );
      parts.push(
        `<text x="${f2(cx)}" y="${f2(byBadge + 7.8)}" text-anchor="middle" font-family="sans-serif" font-size="7" font-weight="bold" fill="#ffffff">DNP</text>`,
      );
    }

    parts.push(`</g>`);
  }

  // Keep reference to localToBoard unused warning clean if needed
  void localToBoard;

  parts.push(`</g>`);
  return { svg: parts.join("\n"), scaleMm: scaleNm * 1_000_000 };
}

export function generateAssemblyDrawingSvg(board: BoardIrV1): string {
  const outline = defaultOutline(board);
  validateDrawingBoard(board, outline);
  const topComps = board.components.filter((c) => c.side !== "bottom");
  const bottomComps = board.components.filter((c) => c.side === "bottom");
  const hasBottom = bottomComps.length > 0;
  const bom = buildGroupedBom(board.components);

  const parts: string[] = [];
  parts.push(`<?xml version="1.0" encoding="UTF-8"?>`);
  parts.push(
    `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 ${SHEET_W} ${SHEET_H}" width="${SHEET_W}" height="${SHEET_H}">`,
  );
  parts.push(`<title>PCB Assembly Drawing - IPC-A-610 Class 2</title>`);
  parts.push(renderSheetFrame("SHEET 2 OF 2 — ASSEMBLY DRAWING"));

  // Left side: Top (+ Bottom mirrored if populated)
  let mainScaleMm = 1;
  if (hasBottom) {
    const topRes = renderAssemblyViewport(
      "assembly-top-view",
      `TOP ASSEMBLY VIEW (PRIMARY SIDE — ${topComps.length} PARTS)`,
      42,
      44,
      628,
      372,
      outline,
      topComps,
      false,
    );
    const botRes = renderAssemblyViewport(
      "assembly-bottom-view",
      `BOTTOM ASSEMBLY VIEW (SECONDARY SIDE, MIRRORED X — ${bottomComps.length} PARTS)`,
      42,
      430,
      628,
      372,
      outline,
      bottomComps,
      true,
    );
    parts.push(topRes.svg);
    parts.push(botRes.svg);
    mainScaleMm = topRes.scaleMm;
  } else {
    const topRes = renderAssemblyViewport(
      "assembly-top-view",
      `TOP ASSEMBLY VIEW (PRIMARY SIDE — ${topComps.length} PARTS)`,
      42,
      44,
      628,
      758,
      outline,
      topComps,
      false,
    );
    parts.push(topRes.svg);
    mainScaleMm = topRes.scaleMm;
  }

  // Right side: Grouped BOM Summary Table
  const bomX = 686;
  const bomY = 44;
  const bomW = 474;
  const bomH = 516;
  parts.push(`<g id="bom-table">`);
  parts.push(`<rect x="${bomX}" y="${bomY}" width="${bomW}" height="${bomH}" fill="#ffffff" stroke="#0f172a" stroke-width="1.1"/>`);
  parts.push(`<rect x="${bomX}" y="${bomY}" width="${bomW}" height="22" fill="#0f172a"/>`);
  parts.push(
    `<text x="${bomX + 8}" y="${bomY + 15}" font-family="sans-serif" font-size="10" font-weight="bold" fill="#ffffff">BILL OF MATERIALS (GROUPED SUMMARY)</text>`,
  );

  // Header row
  parts.push(`<rect x="${bomX + 1}" y="${bomY + 22}" width="${bomW - 2}" height="20" fill="#e2e8f0"/>`);
  const bc = [
    bomX + 18, // Item
    bomX + 46, // Qty
    bomX + 66, // RefDes
    bomX + 168, // Value
    bomX + 242, // Footprint
    bomX + 344, // LCSC
    bomX + 418, // Mount
  ];
  parts.push(`<text x="${bc[0]}" y="${bomY + 35}" text-anchor="middle" font-family="monospace" font-size="8" font-weight="bold" fill="#0f172a">ITEM</text>`);
  parts.push(`<text x="${bc[1]}" y="${bomY + 35}" text-anchor="middle" font-family="monospace" font-size="8" font-weight="bold" fill="#0f172a">QTY</text>`);
  parts.push(`<text x="${bc[2]}" y="${bomY + 35}" font-family="monospace" font-size="8" font-weight="bold" fill="#0f172a">REFDES</text>`);
  parts.push(`<text x="${bc[3]}" y="${bomY + 35}" font-family="monospace" font-size="8" font-weight="bold" fill="#0f172a">VALUE</text>`);
  parts.push(`<text x="${bc[4]}" y="${bomY + 35}" font-family="monospace" font-size="8" font-weight="bold" fill="#0f172a">FOOTPRINT</text>`);
  parts.push(`<text x="${bc[5]}" y="${bomY + 35}" font-family="monospace" font-size="8" font-weight="bold" fill="#0f172a">LCSC</text>`);
  parts.push(`<text x="${bc[6]}" y="${bomY + 35}" font-family="monospace" font-size="8" font-weight="bold" fill="#0f172a">MOUNT</text>`);

  const trunc = (s: string, max: number): string => (s.length <= max ? s : s.slice(0, max - 1) + "…");
  const maxBomRows = 23;
  const rowH = 19;
  const shownBom = bom.rows.slice(0, maxBomRows);
  for (let i = 0; i < shownBom.length; i++) {
    const r = shownBom[i]!;
    const ry = bomY + 42 + i * rowH;
    const bg = r.dnp ? "#fef2f2" : i % 2 === 1 ? "#f8fafc" : "#ffffff";
    if (bg !== "#ffffff") {
      parts.push(`<rect x="${bomX + 1}" y="${ry}" width="${bomW - 2}" height="${rowH}" fill="${bg}"/>`);
    }
    const textCol = r.dnp ? "#b91c1c" : "#0f172a";
    const refsStr = trunc(r.refdesList.join(", "), 18);
    parts.push(`<text x="${bc[0]}" y="${ry + 13}" text-anchor="middle" font-family="monospace" font-size="8" fill="${textCol}">${r.item}</text>`);
    parts.push(`<text x="${bc[1]}" y="${ry + 13}" text-anchor="middle" font-family="monospace" font-size="8" font-weight="bold" fill="${textCol}">${r.qty}</text>`);
    parts.push(`<text x="${bc[2]}" y="${ry + 13}" font-family="monospace" font-size="8" fill="${textCol}">${escapeXml(refsStr)}</text>`);
    parts.push(`<text x="${bc[3]}" y="${ry + 13}" font-family="monospace" font-size="8" fill="${textCol}">${escapeXml(trunc(r.value, 13))}</text>`);
    parts.push(`<text x="${bc[4]}" y="${ry + 13}" font-family="monospace" font-size="8" fill="#334155">${escapeXml(trunc(r.footprint, 17))}</text>`);
    parts.push(`<text x="${bc[5]}" y="${ry + 13}" font-family="monospace" font-size="8" fill="${textCol}">${escapeXml(trunc(r.lcsc, 12))}</text>`);
    parts.push(`<text x="${bc[6]}" y="${ry + 13}" font-family="monospace" font-size="8" fill="${textCol}">${escapeXml(trunc(r.mount, 10))}</text>`);
  }
  if (bom.rows.length > maxBomRows) {
    parts.push(
      `<text x="${bomX + 10}" y="${bomY + 42 + maxBomRows * rowH + 11}" font-family="monospace" font-size="8" fill="#64748b">+ ${bom.rows.length - maxBomRows} additional BOM line(s) — see full BOM CSV</text>`,
    );
  }

  const bfY = bomY + bomH - 22;
  parts.push(`<line x1="${bomX}" y1="${bfY}" x2="${bomX + bomW}" y2="${bfY}" stroke="#0f172a" stroke-width="0.9"/>`);
  parts.push(
    `<text x="${bomX + 10}" y="${bfY + 14}" font-family="monospace" font-size="8.5" font-weight="bold" fill="#0f172a">UNIQUE LINES: ${bom.rows.length}   |   POPULATED: ${bom.totalPopulated}   |   DNP: ${bom.totalDnp}</text>`,
  );
  parts.push(`</g>`);

  // Assembly Notes Strip
  const anX = 686;
  const anY = 572;
  const anW = 474;
  const anH = 56;
  parts.push(`<g id="assembly-notes">`);
  parts.push(`<rect x="${anX}" y="${anY}" width="${anW}" height="${anH}" fill="#ffffff" stroke="#0f172a" stroke-width="1"/>`);
  parts.push(
    `<text x="${anX + 8}" y="${anY + 15}" font-family="monospace" font-size="8.2" fill="#0f172a">1. ASSEMBLE PER IPC-A-610 CLASS 2; LEAD-FREE SAC305 REFLOW (RoHS).</text>`,
  );
  parts.push(
    `<text x="${anX + 8}" y="${anY + 31}" font-family="monospace" font-size="8.2" fill="#0f172a">2. VERIFY PIN-1 POLARITY DOT &amp; CORNER CHAMFER ON ALL ICs/DIODES.</text>`,
  );
  parts.push(
    `<text x="${anX + 8}" y="${anY + 47}" font-family="monospace" font-size="8.2" fill="#b91c1c">3. PARTS MARKED WITH RED "X" + DNP BADGE ARE DO NOT POPULATE.</text>`,
  );
  parts.push(`</g>`);

  // Title Block
  parts.push(
    renderTitleBlock(
      686,
      638,
      474,
      164,
      "ASSEMBLY DRAWING",
      "SHEET 2 OF 2",
      outline,
      board.rules?.name ?? "default",
      mainScaleMm / 3.78,
      "IPC-A-610 CLASS 2",
    ),
  );

  parts.push(`</svg>`);
  return parts.join("\n") + "\n";
}
