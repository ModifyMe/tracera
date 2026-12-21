/**
 * IPC-D-356A Bare-Board Electrical Test Netlist Generator (`board.ipc`).
 *
 * Emits exact 80-column fixed-width IPC-D-356A records in metric (`P  UNITS CUST 1`,
 * 0.001 mm resolution, integer CCW degrees), automatically falling back to imperial
 * (`P  UNITS CUST 0`, 0.0001 in) if any drilled hole exceeds 9.999 mm.
 *
 * Guarantees deterministic, collision-free aliasing for:
 *  - Net names > 14 chars (`P  NNAME NNAME0001 <full_net>`)
 *  - Component RefDes > 6 chars (`C  REFMAP C0001 <full_refdes>`)
 *  - Pin identifiers > 4 chars (`C  PINMAP P001 <full_pin>`) so col 32 (`M`) never overflows
 */

import {
  BoardIrV1,
  PadIr,
  RpcError,
  ViaIr,
  cmpAscii,
  fmtNmMm,
  getAllVias,
  normMdeg,
} from "./types.ts";

const MAX_METRIC_DRILL_NM = 9_999_000; // 9.999 mm (4-digit D9999 in CUST 1)
const MAX_COORD_NM = 2_000_000_000; // +/- 2 m sanity limit matching fab_drawing.ts

function assertIpcRange(val: unknown, field: string, nonNegative = false): number {
  if (typeof val !== "number" || !Number.isFinite(val) || Math.abs(val) > MAX_COORD_NM) {
    throw new RpcError(-32602, `Invalid coordinate or size for ${field}: must be finite within +/-${MAX_COORD_NM} nm`);
  }
  if (nonNegative && val < 0) {
    throw new RpcError(-32602, `Invalid size for ${field}: must be >= 0`);
  }
  return val;
}

function formatSlottedWarning(
  kind: "PTH" | "NPTH",
  ref: string,
  pin: string,
  slotW: number,
  slotH: number,
  drillNm: number,
): string {
  const line = `C  WARN SLOTTED ${kind} ${ref}-${pin} ${fmtNmMm(slotW, 3)}x${fmtNmMm(slotH, 3)}MM (MIN DRILL ${fmtNmMm(drillNm, 3)}MM)`;
  return line.slice(0, 80);
}

interface RawRecord {
  opCode: "317" | "327" | "367";
  rawNet: string; // "" for N/C
  rawRef: string; // "VIA" for vias
  isVia: boolean;
  rawPin: string; // "" for vias
  drillNm: number;
  plating: "P" | "U" | " ";
  access: string; // "A00" | "A01" | "A02" | "A04" | ...
  xNm: number;
  yNm: number;
  padXNm: number;
  padYNm: number; // 0 for round pads/vias
  rotMdeg: number;
  maskCode: "S0" | "S1" | "S2" | "S3";
}

function sanitizeToken(raw: string): string {
  let out = "";
  for (let i = 0; i < raw.length; i++) {
    const c = raw.charCodeAt(i);
    if (c > 0x20 && c < 0x7f) {
      out += raw[i]!;
    } else if (c === 0x20) {
      out += "_";
    }
  }
  return out;
}

/** True iff `raw` is non-empty printable ASCII with no spaces or control characters (safe unaliased in IPC-D-356A). */
function isDirectAsciiNet(raw: string): boolean {
  if (raw.length === 0) return false;
  for (let i = 0; i < raw.length; i++) {
    const c = raw.charCodeAt(i);
    if (c <= 0x20 || c >= 0x7f) return false;
  }
  return true;
}

/** Strip control chars (`< 0x20`, `0x7f`) so `P  NNAME` / `C  ...` lines can never inject forged IPC records. */
function sanitizeCommentField(raw: string): string {
  return raw.replace(/[\x00-\x1f\x7f]+/g, " ");
}

function padRight(s: string, width: number): string {
  if (s.length >= width) return s.slice(0, width);
  return s + " ".repeat(width - s.length);
}

function fmtCoord7(nm: number, metric: boolean): string {
  const units = metric ? Math.round(nm / 1_000) : Math.round(nm / 2_540);
  const sign = units < 0 ? "-" : "+";
  const clamped = Math.min(999_999, Math.abs(units));
  return sign + String(clamped).padStart(6, "0");
}

function fmtDim4(nm: number, metric: boolean): string {
  const units = metric ? Math.round(nm / 1_000) : Math.round(nm / 2_540);
  const clamped = Math.max(0, Math.min(9_999, units));
  return String(clamped).padStart(4, "0");
}

function fmtRot3(rotMdeg: number): string {
  const deg = Math.round(normMdeg(rotMdeg) / 1_000) % 360;
  return String(deg).padStart(3, "0");
}

function viaSoldermaskCode(v: ViaIr): "S0" | "S1" | "S2" | "S3" {
  if (v.tented_top && v.tented_bottom) return "S3";
  if (v.tented_top && !v.tented_bottom) return "S1";
  if (!v.tented_top && v.tented_bottom) return "S2";
  return "S0";
}

function effectivePadDrillNm(pad: PadIr): number {
  if (pad.drill_nm > 0) return pad.drill_nm;
  if (pad.slot_nm && pad.slot_nm[0] > 0 && pad.slot_nm[1] > 0) {
    return Math.min(pad.slot_nm[0], pad.slot_nm[1]);
  }
  return 0;
}

function buildAliasTable(
  values: string[],
  maxLen: number,
  prefix: string,
  digits: number,
  reserved: Set<string>,
  forceAlias: (v: string) => boolean = () => false,
): { map: Map<string, string>; entries: [string, string][] } {
  const unique = Array.from(new Set(values)).sort(cmpAscii);
  const taken = new Set<string>(reserved);
  for (const v of unique) {
    if (v.length <= maxLen && !reserved.has(v) && !forceAlias(v)) {
      taken.add(v);
    }
  }
  const map = new Map<string, string>();
  const entries: [string, string][] = [];
  let seq = 1;
  for (const v of unique) {
    if (v.length <= maxLen && !reserved.has(v) && !forceAlias(v)) continue;
    let alias = "";
    while (true) {
      const candidate = `${prefix}${String(seq).padStart(digits, "0")}`;
      seq++;
      if (!taken.has(candidate)) {
        alias = candidate;
        taken.add(candidate);
        break;
      }
    }
    map.set(v, alias);
    entries.push([alias, v]);
  }
  return { map, entries };
}

function formatDataRecord80(
  rec: RawRecord,
  netAlias: string,
  refAlias: string,
  pinAlias: string,
  metric: boolean,
): string {
  // Cols 1-3: Op code
  const c01_03 = rec.opCode;
  // Cols 4-17: Net name (14 chars, left-aligned)
  const c04_17 = padRight(netAlias, 14);
  // Cols 18-20: 3 blanks
  const c18_20 = "   ";
  // Cols 21-26: RefDes (6 chars, left-aligned)
  const c21_26 = padRight(refAlias, 6);
  // Col 27: Hyphen for component pins, space for vias
  const c27 = rec.isVia ? " " : "-";
  // Cols 28-31: Pin number (4 chars, left-aligned; blank for vias)
  const c28_31 = rec.isVia ? "    " : padRight(pinAlias, 4);
  // Col 32: Midpoint indicator (always blank for pads/vias; never overflowed!)
  const c32 = " ";
  // Cols 33-37: Hole diameter (`Dnnnn` for 317/367, 5 blanks for 327)
  const c33_37 = rec.opCode === "327" ? "     " : `D${fmtDim4(rec.drillNm, metric)}`;
  // Col 38: Plating (`P` / `U` / ` `)
  const c38 = rec.plating;
  // Cols 39-41: Access code (`A00`, `A01`, `A02`, `A04`, ...)
  const c39_41 = rec.access;
  // Cols 42-49: X coordinate (`X±nnnnnn`)
  const c42_49 = `X${fmtCoord7(rec.xNm, metric)}`;
  // Cols 50-57: Y coordinate (`Y±nnnnnn`)
  const c50_57 = `Y${fmtCoord7(rec.yNm, metric)}`;
  // Cols 58-62: Pad X dimension (`Xnnnn`)
  const c58_62 = `X${fmtDim4(rec.padXNm, metric)}`;
  // Cols 63-67: Pad Y dimension (`Ynnnn`, `Y0000` for circular pads/vias)
  const c63_67 = `Y${fmtDim4(rec.padYNm, metric)}`;
  // Cols 68-71: Rotation (`Rnnn`, integer CCW degrees 000..359)
  const c68_71 = `R${fmtRot3(rec.rotMdeg)}`;
  // Col 72: Blank
  const c72 = " ";
  // Cols 73-74: Soldermask tenting (`S0`..`S3`)
  const c73_74 = rec.maskCode;
  // Cols 75-80: 6 reserved blanks
  const c75_80 = "      ";

  const line =
    c01_03 +
    c04_17 +
    c18_20 +
    c21_26 +
    c27 +
    c28_31 +
    c32 +
    c33_37 +
    c38 +
    c39_41 +
    c42_49 +
    c50_57 +
    c58_62 +
    c63_67 +
    c68_71 +
    c72 +
    c73_74 +
    c75_80;

  if (line.length !== 80) {
    throw new Error(`Internal IPC-D-356A alignment error: expected 80 cols, got ${line.length}`);
  }
  return line;
}

export function generateIpc356(board: BoardIrV1): string {
  const outline = board.outline;
  if (outline) {
    assertIpcRange(outline.width_nm, "outline.width_nm", true);
    assertIpcRange(outline.height_nm, "outline.height_nm", true);
    assertIpcRange(outline.thickness_nm, "outline.thickness_nm", true);
  }
  const layerCount = Math.max(2, Math.min(99, outline?.layer_count ?? 2));
  const bottomAccess = `A${String(layerCount).padStart(2, "0")}`;

  const rawRecords: RawRecord[] = [];
  const slottedHoleWarnings: string[] = [];
  let maxDrillNm = 0;
  let maxPadXNm = 0;
  let maxPadYNm = 0;

  // 1. Component pads (PTH -> 317, SMD -> 327, NPTH -> 367)
  for (let ci = 0; ci < board.components.length; ci++) {
    const comp = board.components[ci]!;
    const cleanRef = sanitizeToken(comp.refdes ?? "") || "COMP";
    const pads = comp.pads ?? [];
    for (let pi = 0; pi < pads.length; pi++) {
      const pad = pads[pi]!;
      const padLabel = `${cleanRef}.pads[${pi}]`;
      if (pad.size !== undefined) {
        if (!Array.isArray(pad.size)) {
          throw new RpcError(-32602, `Invalid size for ${padLabel}.size: expected [w, h]`);
        }
        if (pad.size[0] !== undefined) assertIpcRange(pad.size[0], `${padLabel}.size[0]`, true);
        if (pad.size[1] !== undefined) assertIpcRange(pad.size[1], `${padLabel}.size[1]`, true);
      }
      if (pad.drill_nm !== undefined) assertIpcRange(pad.drill_nm, `${padLabel}.drill_nm`, true);
      if (pad.slot_nm !== null && pad.slot_nm !== undefined) {
        if (!Array.isArray(pad.slot_nm) || pad.slot_nm.length < 2) {
          throw new RpcError(-32602, `Invalid slot for ${padLabel}.slot_nm: expected [w, h]`);
        }
        assertIpcRange(pad.slot_nm[0], `${padLabel}.slot_nm[0]`, true);
        assertIpcRange(pad.slot_nm[1], `${padLabel}.slot_nm[1]`, true);
      }
      const padW = Array.isArray(pad.size) ? (pad.size[0] ?? 0) : 0;
      const padH = Array.isArray(pad.size) ? (pad.size[1] ?? 0) : 0;
      const drillNm = effectivePadDrillNm(pad);
      // Skip paste-only stencil apertures (never emit bogus zero-size 327 probe records),
      // while preserving drilled NPTH tooling/mounting holes (367).
      if (pad.hole_type !== "npth" && pad.has_copper === false) {
        continue;
      }
      if (padW <= 0 && padH <= 0 && drillNm <= 0) {
        continue;
      }
      if ((pad.hole_type ?? "none") === "none" && (padW <= 0 || padH <= 0)) {
        continue;
      }
      const wp = Array.isArray(pad.world_pos) ? pad.world_pos : Array.isArray(pad.pos) ? pad.pos : [0, 0];
      assertIpcRange(wp[0] ?? 0, `${padLabel}.pos[0]`);
      assertIpcRange(wp[1] ?? 0, `${padLabel}.pos[1]`);
      if (pad.world_rot_mdeg !== undefined && (typeof pad.world_rot_mdeg !== "number" || !Number.isFinite(pad.world_rot_mdeg))) {
        throw new RpcError(-32602, `Invalid rotation for ${padLabel}.world_rot_mdeg`);
      }
      const cleanPin = sanitizeToken(pad.id ?? "") || "1";
      // Preserve exact original non-empty net name so non-ASCII/space nets route through P  NNAME
      // aliasing instead of colliding with stripped ASCII names or becoming empty N/C.
      const rawNet = typeof pad.net === "string" && pad.net.length > 0 ? pad.net : "";
      if (drillNm > maxDrillNm) maxDrillNm = drillNm;

      const isCircle = pad.shape === "circle" && padW === padH;
      const padXNm = padW;
      const padYNm = isCircle ? 0 : padH;

      if (pad.hole_type === "pth") {
        if (padXNm > maxPadXNm) maxPadXNm = padXNm;
        if (padYNm > maxPadYNm) maxPadYNm = padYNm;
        if (pad.slot_nm && pad.slot_nm[0] > 0 && pad.slot_nm[1] > 0 && pad.slot_nm[0] !== pad.slot_nm[1]) {
          slottedHoleWarnings.push(
            formatSlottedWarning("PTH", cleanRef, cleanPin, pad.slot_nm[0], pad.slot_nm[1], drillNm),
          );
        }
        rawRecords.push({
          opCode: "317",
          rawNet,
          rawRef: cleanRef,
          isVia: false,
          rawPin: cleanPin,
          drillNm,
          plating: "P",
          access: "A00",
          xNm: wp[0] ?? 0,
          yNm: wp[1] ?? 0,
          padXNm,
          padYNm,
          rotMdeg: isCircle ? 0 : (pad.world_rot_mdeg ?? 0),
          maskCode: "S0",
        });
      } else if (pad.hole_type === "npth") {
        if (pad.slot_nm && pad.slot_nm[0] > 0 && pad.slot_nm[1] > 0 && pad.slot_nm[0] !== pad.slot_nm[1]) {
          slottedHoleWarnings.push(
            formatSlottedWarning("NPTH", cleanRef, cleanPin, pad.slot_nm[0], pad.slot_nm[1], drillNm),
          );
        }
        rawRecords.push({
          opCode: "367",
          rawNet: "",
          rawRef: cleanRef,
          isVia: false,
          rawPin: cleanPin,
          drillNm,
          plating: "U",
          access: "A00",
          xNm: wp[0] ?? 0,
          yNm: wp[1] ?? 0,
          padXNm: 0,
          padYNm: 0,
          rotMdeg: 0,
          maskCode: "S0",
        });
      } else {
        // SMD pad (hole_type === "none")
        if (padXNm > maxPadXNm) maxPadXNm = padXNm;
        if (padYNm > maxPadYNm) maxPadYNm = padYNm;
        const access = comp.side === "bottom" ? bottomAccess : "A01";
        rawRecords.push({
          opCode: "327",
          rawNet,
          rawRef: cleanRef,
          isVia: false,
          rawPin: cleanPin,
          drillNm: 0,
          plating: " ",
          access,
          xNm: wp[0] ?? 0,
          yNm: wp[1] ?? 0,
          padXNm,
          padYNm,
          rotMdeg: isCircle ? 0 : (pad.world_rot_mdeg ?? 0),
          maskCode: "S0",
        });
      }
    }
  }

  // 2. Vias from `all_vias` (through & outer-accessible blind/micro -> 317; skip buried!)
  const allVias = getAllVias(board);
  for (let vi = 0; vi < allVias.length; vi++) {
    const via = allVias[vi]!;
    if (!Array.isArray(via.pos)) continue;
    assertIpcRange(via.pos[0] ?? 0, `vias[${vi}].pos[0]`);
    assertIpcRange(via.pos[1] ?? 0, `vias[${vi}].pos[1]`);
    if (via.drill_nm !== undefined) assertIpcRange(via.drill_nm, `vias[${vi}].drill_nm`, true);
    if (via.outer_dia_nm !== undefined) assertIpcRange(via.outer_dia_nm, `vias[${vi}].outer_dia_nm`, true);
    const touchesTop =
      via.kind === "through" || (via.start_layer ?? "top") === "top" || (via.end_layer ?? "bottom") === "top";
    const touchesBottom =
      via.kind === "through" || (via.start_layer ?? "top") === "bottom" || (via.end_layer ?? "bottom") === "bottom";

    // Buried vias have zero outer-surface test probe access — must be skipped!
    if (via.kind === "buried" || (!touchesTop && !touchesBottom)) {
      continue;
    }

    if (via.drill_nm > maxDrillNm) maxDrillNm = via.drill_nm;
    if (via.outer_dia_nm > maxPadXNm) maxPadXNm = via.outer_dia_nm;

    let access: string;
    if (touchesTop && touchesBottom) {
      access = "A00";
    } else if (touchesTop) {
      access = "A01";
    } else {
      access = bottomAccess;
    }

    const rawNet = typeof via.net === "string" && via.net.length > 0 ? via.net : "";
    rawRecords.push({
      opCode: "317",
      rawNet,
      rawRef: "VIA",
      isVia: true,
      rawPin: "",
      drillNm: via.drill_nm ?? 0,
      plating: "P",
      access,
      xNm: via.pos[0] ?? 0,
      yNm: via.pos[1] ?? 0,
      padXNm: via.outer_dia_nm ?? 0,
      padYNm: 0, // circular via pad
      rotMdeg: 0,
      maskCode: viaSoldermaskCode(via),
    });
  }

  // 3. Auto-select metric CUST 1 vs imperial CUST 0 fallback (> 9.999 mm drill or pad dimension)
  const metric = Math.max(maxDrillNm, maxPadXNm, maxPadYNm) <= MAX_METRIC_DRILL_NM;

  // 4. Build deterministic collision-free alias tables (escape literal "N/C" and non-ASCII/space nets so they never collide)
  const allNets = rawRecords.filter((r) => r.rawNet !== "").map((r) => r.rawNet);
  const allRefs = rawRecords.filter((r) => !r.isVia).map((r) => r.rawRef);
  const allPins = rawRecords.filter((r) => !r.isVia).map((r) => r.rawPin);

  const netTable = buildAliasTable(
    allNets,
    14,
    "NNAME",
    4,
    new Set(["N/C"]),
    (v) => !isDirectAsciiNet(v),
  );
  const refTable = buildAliasTable(allRefs, 6, "C", 4, new Set(["VIA"]));
  const pinTable = buildAliasTable(allPins, 4, "P", 3, new Set());

  // 5. Resolve aliases and deterministically sort data records
  const resolved = rawRecords.map((rec) => {
    const netAlias = rec.rawNet === "" ? "N/C" : (netTable.map.get(rec.rawNet) ?? rec.rawNet);
    const refAlias = rec.isVia ? "VIA" : (refTable.map.get(rec.rawRef) ?? rec.rawRef);
    const pinAlias = rec.isVia ? "" : (pinTable.map.get(rec.rawPin) ?? rec.rawPin);
    return { rec, netAlias, refAlias, pinAlias };
  });

  resolved.sort((a, b) => {
    // Electrical features (317/327) grouped by net, then tooling holes (367) at end
    const groupA = a.rec.opCode === "367" ? 1 : 0;
    const groupB = b.rec.opCode === "367" ? 1 : 0;
    if (groupA !== groupB) return groupA - groupB;
    const nCmp = cmpAscii(a.netAlias, b.netAlias);
    if (nCmp !== 0) return nCmp;
    const opCmp = cmpAscii(a.rec.opCode, b.rec.opCode);
    if (opCmp !== 0) return opCmp;
    const viaCmp = (a.rec.isVia ? 1 : 0) - (b.rec.isVia ? 1 : 0);
    if (viaCmp !== 0) return viaCmp;
    const rCmp = cmpAscii(a.refAlias, b.refAlias);
    if (rCmp !== 0) return rCmp;
    const pCmp = cmpAscii(a.pinAlias, b.pinAlias);
    if (pCmp !== 0) return pCmp;
    if (a.rec.xNm !== b.rec.xNm) return a.rec.xNm - b.rec.xNm;
    if (a.rec.yNm !== b.rec.yNm) return a.rec.yNm - b.rec.yNm;
    return a.rec.drillNm - b.rec.drillNm;
  });

  // 6. Emit deterministic IPC-D-356A file (zero timestamps!)
  const lines: string[] = [];
  lines.push("C  IPC-D-356A BARE-BOARD ELECTRICAL TEST NETLIST");
  lines.push("C  GENERATOR: TRACERA MANUFACTURING PLUGIN 1.0.0");
  if (outline) {
    lines.push(
      `C  BOARD: ${fmtNmMm(outline.width_nm, 2)}x${fmtNmMm(outline.height_nm, 2)}MM ${layerCount}L THICK ${fmtNmMm(outline.thickness_nm, 2)}MM`,
    );
  }
  if (!metric) {
    lines.push("C  UNITS FALLBACK: CUST 0 (INCHES) DUE TO DRILL OR PAD DIMENSION > 9.999MM");
  }
  for (const w of slottedHoleWarnings.sort(cmpAscii)) {
    lines.push(w);
  }
  for (const [alias, orig] of refTable.entries) {
    lines.push(`C  REFMAP ${alias} ${orig}`);
  }
  for (const [alias, orig] of pinTable.entries) {
    lines.push(`C  PINMAP ${alias} ${orig}`);
  }

  lines.push("P  JOB TRACERA_BOARD");
  lines.push("P  CODE 00");
  lines.push(metric ? "P  UNITS CUST 1" : "P  UNITS CUST 0");
  lines.push("P  DIM N");
  lines.push("P  VER IPC-D-356A");
  lines.push("P  IMAGE PRIMARY");

  for (const [alias, fullNet] of netTable.entries) {
    lines.push(`P  NNAME ${alias} ${sanitizeCommentField(fullNet)}`);
  }

  for (const item of resolved) {
    lines.push(
      formatDataRecord80(
        item.rec,
        item.netAlias,
        item.refAlias,
        item.pinAlias,
        metric,
      ),
    );
  }

  lines.push("999");
  return lines.join("\n") + "\n";
}
