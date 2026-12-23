/**
 * Curated "80/20" catalog: common castellated wireless modules, workhorse MCUs and the
 * power / USB / comms / LED / motor ICs that appear on most hobby & product boards.
 *
 * Every pin number, alias, NC pin, EPAD offset, pad pitch and voltage rating below was
 * verified against the official EasyEDA (JLCEDA) symbol + footprint for the listed LCSC
 * code (fetched through `plugins/tracera-mcp-datasheets`) and the manufacturer datasheet
 * text (pin-function tables, recommended land patterns, absolute maximum ratings):
 *
 * - Module pads are the EasyEDA land patterns, rotated antenna-up and re-centered on the
 *   module body (Y-up). Multi-segment ground pads (3x3 sub-pads) are merged into ONE `EPAD`
 *   pad (union bbox) carrying one paste window per original sub-pad, so the board can use
 *   `| thermal_vias(...)` exactly like a QFN ePad.
 * - QFP/QFN/SOIC land patterns follow the datasheet "recommended footprint" figures where the
 *   vendor publishes one (RP2040 7.75/6.00 mm, ST LQFP48 9.70 mm, ST LQFP64 12.7 mm), else
 *   the EasyEDA land pattern. Pin 1 is always at the top of the west side, numbered CCW.
 * - `mpn` / `lcsc` are fixed per package name; a `value` override only changes the displayed value.
 * - `voltage_rating_mv` is the highest absolute-maximum pin voltage the part is normally wired
 *   to (what `CircuitVoltageDerating` compares against the hottest known net on any pin; one
 *   number per part, so e.g. INA219 carries its 26 V IN+/IN- rating, not the 6 V VS limit, and
 *   STM32 carries 4.0 V VDD even though FT I/Os tolerate 5 V), except where noted (ATmega328P summary datasheet: max operating 5.5 V; MP1584EN: 28 V, LCSC
 *   ships no machine-readable datasheet; RAK3172: 3.6 V max operating, no abs-max table).
 *
 * All dimensions are exact integer nanometers.
 */

import {
  type ComponentSpec,
  type PadSpec,
  type PinType,
  type RectNm,
  type SilkPrimitive,
  SILK_W_NM,
  computeCourtyard,
  makeComponentSpec,
  rectFromCenterSize,
  smdPad,
} from "./types.ts";
import { buildGullwingSpec, buildSot23Spec } from "./packages.ts";

/** Millimeters -> exact integer nanometers (rounded to 1 nm). */
const mm = (v: number): number => Math.round(v * 1_000_000);

/** Silk-to-pad clearance (edge to silk stroke edge). */
const SILK_CLEAR_NM = 250_000;

interface PadDef {
  id: string;
  x: number;
  y: number;
  w: number;
  h: number;
  paste?: RectNm[];
  shape?: "rect" | "rounded_rect";
}

/** `count` pads in a straight run starting at (x0, y0), stepping (dx, dy). */
function run(
  firstId: number,
  count: number,
  x0: number,
  y0: number,
  dx: number,
  dy: number,
  w: number,
  h: number
): PadDef[] {
  const out: PadDef[] = [];
  for (let i = 0; i < count; i++) {
    out.push({ id: String(firstId + i), x: x0 + i * dx, y: y0 + i * dy, w, h });
  }
  return out;
}

/**
 * Standard CCW quad-flat pad ring (QFN/QFP): pin 1 at the top of the west side,
 * west (top->bottom), south (left->right), east (bottom->top), north (right->left).
 */
export function quadPadDefs(n: number, pitch: number, row: number, len: number, wid: number): PadDef[] {
  const k = n / 4;
  const yTop = Math.round(((k - 1) * pitch) / 2);
  return [
    ...run(1, k, -row, yTop, 0, -pitch, len, wid),
    ...run(k + 1, k, -yTop, -row, pitch, 0, wid, len),
    ...run(2 * k + 1, k, row, -yTop, 0, pitch, len, wid),
    ...run(3 * k + 1, k, yTop, row, -pitch, 0, wid, len),
  ];
}

/** Standard dual-row (SOIC/ESOP/HTSSOP) pads: west 1..n/2 top->bottom, east n/2+1..n bottom->top. */
export function dualPadDefs(n: number, pitch: number, row: number, len: number, wid: number): PadDef[] {
  const half = n / 2;
  const yTop = Math.round(((half - 1) * pitch) / 2);
  return [
    ...run(1, half, -row, yTop, 0, -pitch, len, wid),
    ...run(half + 1, half, row, -yTop, 0, pitch, len, wid),
  ];
}

/** One merged exposed pad with an `nx * ny` grid of paste windows of size `cell` at `step` pitch. */
function epad(id: string, x: number, y: number, size: number, cell: number, step: number, nGrid = 3): PadDef {
  const paste: RectNm[] = [];
  const off = ((nGrid - 1) * step) / 2;
  for (let r = 0; r < nGrid; r++) {
    for (let c = 0; c < nGrid; c++) {
      paste.push(rectFromCenterSize(Math.round(-off + c * step), Math.round(-off + r * step), cell, cell));
    }
  }
  return { id, x, y, w: size, h: size, paste, shape: "rect" };
}

/** Exposed pad with explicit width/height and a 2x2 paste window split (~60% coverage). */
function epadRect(id: string, x: number, y: number, w: number, h: number): PadDef {
  const gx = 200_000;
  const cw = Math.round((w - 3 * gx) / 2);
  const ch = Math.round((h - 3 * gx) / 2);
  const ox = Math.round((cw + gx) / 2);
  const oy = Math.round((ch + gx) / 2);
  return {
    id,
    x,
    y,
    w,
    h,
    shape: "rect",
    paste: [
      rectFromCenterSize(-ox, -oy, cw, ch),
      rectFromCenterSize(ox, -oy, cw, ch),
      rectFromCenterSize(-ox, oy, cw, ch),
      rectFromCenterSize(ox, oy, cw, ch),
    ],
  };
}

/**
 * Parse a compact alias table: `"1:GND 2:3V3/VDD 3:EN"` -> {GND:["1"], "3V3":["2"], VDD:["2"], EN:["3"]}.
 * The same name on several pins accumulates (e.g. GND on 1/15/38/39).
 */
export function parseAliases(table: string): Record<string, string[]> {
  const out: Record<string, string[]> = {};
  for (const tok of table.trim().split(/\s+/)) {
    const i = tok.indexOf(":");
    if (i <= 0) throw new Error(`bad alias token '${tok}'`);
    const pad = tok.slice(0, i);
    for (const name of tok.slice(i + 1).split("/")) {
      if (!name) continue;
      const list = (out[name] ??= []);
      if (!list.includes(pad)) list.push(pad);
    }
  }
  return out;
}

/** Silk strokes along a rect's 4 edges, skipping any span within SILK_CLEAR_NM of a pad. */
function clearedRectSilk(r: RectNm, pads: PadDef[]): SilkPrimitive[] {
  const out: SilkPrimitive[] = [];
  const keep = SILK_CLEAR_NM + Math.floor(SILK_W_NM / 2);
  const edge = (horizontal: boolean, fixed: number, a: number, b: number) => {
    const blocked: [number, number][] = [];
    for (const p of pads) {
      const [x0, x1] = [p.x - p.w / 2 - keep, p.x + p.w / 2 + keep];
      const [y0, y1] = [p.y - p.h / 2 - keep, p.y + p.h / 2 + keep];
      if (horizontal ? fixed >= y0 && fixed <= y1 : fixed >= x0 && fixed <= x1) {
        blocked.push(horizontal ? [x0, x1] : [y0, y1]);
      }
    }
    blocked.sort((m, n) => m[0] - n[0]);
    let cur = a;
    const emit = (s: number, e: number) => {
      if (e - s >= 300_000) {
        out.push(
          horizontal
            ? { kind: "line", a: [Math.round(s), fixed], b: [Math.round(e), fixed], width_nm: SILK_W_NM }
            : { kind: "line", a: [fixed, Math.round(s)], b: [fixed, Math.round(e)], width_nm: SILK_W_NM }
        );
      }
    };
    for (const [s, e] of blocked) {
      if (e < cur) continue;
      if (s > cur) emit(cur, Math.min(s, b));
      cur = Math.max(cur, e);
      if (cur >= b) break;
    }
    if (cur < b) emit(cur, b);
  };
  edge(true, r[3], r[0], r[2]);
  edge(true, r[1], r[0], r[2]);
  edge(false, r[0], r[1], r[3]);
  edge(false, r[2], r[1], r[3]);
  return out;
}

interface CatalogDef {
  footprint_name: string;
  value: string;
  mpn: string;
  lcsc: string;
  voltage_rating_mv: number;
  height_nm: number;
  body: RectNm;
  pads: PadDef[];
  aliases: string;
  nc?: string[];
  /** Pin type per pad id; default `bidir` for modules/MCUs, `passive` for analog/power ICs. */
  types?: Partial<Record<PinType, string[]>>;
  defaultType?: PinType;
  fine?: boolean;
  allow_edge_overhang?: boolean;
  /** Y (local) of an antenna keep-out separator line drawn across the module silk. */
  antennaY?: number;
}

function buildCatalogSpec(def: CatalogDef): ComponentSpec {
  const typeOf = new Map<string, PinType>();
  for (const [t, ids] of Object.entries(def.types ?? {})) {
    for (const id of ids ?? []) typeOf.set(id, t as PinType);
  }
  const nc = new Set(def.nc ?? []);
  const pads: PadSpec[] = def.pads.map((p) =>
    smdPad(p.id, p.x, p.y, p.w, p.h, {
      shape: p.shape,
      fine_pitch: Boolean(def.fine),
      pin_type: nc.has(p.id) ? "nc" : typeOf.get(p.id) ?? def.defaultType ?? "passive",
      thermal_relief: p.paste ? false : undefined,
      paste_apertures: p.paste,
    })
  );

  const silk = clearedRectSilk(def.body, def.pads);
  if (def.antennaY !== undefined) {
    const y = def.antennaY;
    const seen = new Set<string>();
    for (const s of clearedRectSilk([def.body[0], y, def.body[2], y], def.pads)) {
      if (s.kind !== "line" || s.a[1] !== y || s.b[1] !== y) continue;
      const key = `${s.a[0]},${s.b[0]}`;
      if (!seen.has(key)) {
        seen.add(key);
        silk.push(s);
      }
    }
  }
  // Pin-1 dot just outside pad 1 (always on the west side in this catalog).
  const p1 = def.pads.find((p) => p.id === "1");
  const courtyard = computeCourtyard(pads, def.body);
  if (p1) {
    const r = 150_000;
    const cx = Math.round(p1.x - p1.w / 2 - SILK_CLEAR_NM - r - Math.floor(SILK_W_NM / 2));
    silk.push({ kind: "circle", center: [cx, p1.y], radius_nm: r, width_nm: SILK_W_NM, filled: true });
    courtyard[0] = Math.min(courtyard[0], cx - r - Math.floor(SILK_W_NM / 2));
  }

  const pin_aliases = parseAliases(def.aliases);
  for (const [k, ids] of Object.entries(pin_aliases)) {
    for (const id of ids) {
      if (!pads.some((p) => p.id === id)) throw new Error(`${def.footprint_name}: alias ${k} -> missing pad ${id}`);
    }
  }
  return makeComponentSpec({
    footprint_name: def.footprint_name,
    value: def.value,
    lcsc: def.lcsc,
    mpn: def.mpn,
    voltage_rating_mv: def.voltage_rating_mv,
    height_nm: def.height_nm,
    mount_type: "smd",
    allow_edge_overhang: Boolean(def.allow_edge_overhang),
    body: def.body,
    courtyard,
    pads,
    pin_aliases,
    nc_pads: [...nc],
    silk,
  });
}

const ids = (a: number, b: number): string[] => Array.from({ length: b - a + 1 }, (_, i) => String(a + i));

// =====================================================================================
// 1. Castellated wireless / RF modules (antenna up, origin = module body center)
// =====================================================================================

/** ESP32-WROOM-32E (18.0 x 25.5 x 3.1 mm): 38 castellated pads @1.27 mm + 3.7 mm GND EPAD 39. LCSC C701341. */
export function buildEsp32Wroom32eSpec(
  value = "ESP32-WROOM-32E-N4",
  lcsc = "C701341",
  mpn = "ESP32-WROOM-32E-N4"
): ComponentSpec {
  const p = 1_270_000;
  return buildCatalogSpec({
    footprint_name: "ESP32-WROOM-32E",
    value,
    mpn,
    lcsc,
    voltage_rating_mv: 3_600,
    height_nm: mm(3.1),
    body: [mm(-9), mm(-12.75), mm(9), mm(12.75)],
    allow_edge_overhang: true,
    antennaY: mm(6.25),
    pads: [
      ...run(1, 14, mm(-9), mm(5.276), 0, -p, mm(2.1), mm(0.95)),
      ...run(15, 10, mm(-5.715), mm(-12.73), p, 0, mm(0.95), mm(2.1)),
      ...run(25, 14, mm(9), mm(-11.234), 0, p, mm(2.1), mm(0.95)),
      epad("39", mm(-1.5), mm(-2.405), mm(3.7), mm(0.9), mm(1.4)),
    ],
    aliases:
      "1:GND 2:3V3/VDD 3:EN 4:SENSOR_VP/IO36 5:SENSOR_VN/IO39 6:IO34 7:IO35 8:IO32 9:IO33 10:IO25 " +
      "11:IO26 12:IO27 13:IO14 14:IO12 15:GND 16:IO13 23:IO15 24:IO2 25:IO0/BOOT 26:IO4 27:IO16 " +
      "28:IO17 29:IO5 30:IO18 31:IO19 33:IO21 34:RXD0/RX0/IO3 35:TXD0/TX0/IO1 36:IO22 37:IO23 38:GND 39:GND/EPAD",
    nc: ["17", "18", "19", "20", "21", "22", "32"],
    defaultType: "bidir",
    types: { pwr_in: ["1", "2", "15", "38", "39"], in: ["3", "4", "5", "6", "7"] },
  });
}

/** ESP32-C3-WROOM-02 (18.0 x 20.0 x 3.2 mm): 18 pads @1.5 mm + 2.9 mm GND EPAD 19. LCSC C2934560. */
export function buildEsp32C3Wroom02Spec(value = "ESP32-C3-WROOM-02-N4"): ComponentSpec {
  const p = 1_500_000;
  return buildCatalogSpec({
    footprint_name: "ESP32-C3-WROOM-02",
    value,
    mpn: "ESP32-C3-WROOM-02-N4",
    lcsc: "C2934560",
    voltage_rating_mv: 3_600,
    height_nm: mm(3.2),
    body: [mm(-9), mm(-10), mm(9), mm(10)],
    allow_edge_overhang: true,
    antennaY: mm(3.9),
    pads: [
      ...run(1, 9, mm(-8.75), mm(2.9), 0, -p, mm(2.0), mm(1.0)),
      ...run(10, 9, mm(8.75), mm(-9.1), 0, p, mm(2.0), mm(1.0)),
      epad("19", mm(0.96), mm(-3.3), mm(2.9), mm(0.7), mm(1.1)),
    ],
    aliases:
      "1:3V3/VDD 2:EN 3:IO4 4:IO5 5:IO6 6:IO7 7:IO8 8:IO9/BOOT 9:GND 10:IO10 11:RXD/RXD0/RX0/IO20 " +
      "12:TXD/TXD0/TX0/IO21 13:IO18/USB_DN/USB_DM 14:IO19/USB_DP 15:IO3 16:IO2 17:IO1 18:IO0 19:GND/EPAD/EP",
    defaultType: "bidir",
    types: { pwr_in: ["1", "9", "19"], in: ["2"] },
  });
}

/** ESP32-C3-MINI-1 (13.2 x 16.6 x 2.4 mm LGA): 53 pads (48 @0.8 mm, 4 corner GND, 5.4 mm EPAD 49). LCSC C2838502. */
export function buildEsp32C3Mini1Spec(value = "ESP32-C3-MINI-1-N4"): ComponentSpec {
  const p = 800_000;
  const w = mm(0.8);
  const h = mm(0.4);
  return buildCatalogSpec({
    footprint_name: "ESP32-C3-MINI-1",
    value,
    mpn: "ESP32-C3-MINI-1-N4",
    lcsc: "C2838502",
    voltage_rating_mv: 3_600,
    height_nm: mm(2.4),
    body: [mm(-6.6), mm(-8.3), mm(6.6), mm(8.3)],
    allow_edge_overhang: true,
    antennaY: mm(2.95),
    fine: true,
    pads: [
      ...run(1, 11, mm(-5.9), mm(1.3), 0, -p, w, h),
      ...run(12, 13, mm(-4.8), mm(-7.6), p, 0, h, w),
      ...run(25, 11, mm(5.9), mm(-6.7), 0, p, w, h),
      ...run(36, 13, mm(4.8), mm(2.2), -p, 0, h, w),
      epad("49", 0, mm(-2.7), mm(5.4), mm(1.45), mm(1.975)),
      { id: "50", x: mm(5.95), y: mm(2.25), w: mm(0.7), h: mm(0.7) },
      { id: "51", x: mm(5.95), y: mm(-7.65), w: mm(0.7), h: mm(0.7) },
      { id: "52", x: mm(-5.95), y: mm(-7.65), w: mm(0.7), h: mm(0.7) },
      { id: "53", x: mm(-5.95), y: mm(2.25), w: mm(0.7), h: mm(0.7) },
    ],
    aliases:
      "1:GND 2:GND 3:3V3/VDD 5:IO2 6:IO3 8:EN 11:GND 12:IO0 13:IO1 14:GND 16:IO10 18:IO4 19:IO5 20:IO6 " +
      "21:IO7 22:IO8 23:IO9/BOOT 26:IO18/USB_DN/USB_DM 27:IO19/USB_DP 30:RXD0/RX0/IO20 31:TXD0/TX0/IO21 " +
      ids(36, 48).map((i) => `${i}:GND`).join(" ") +
      " 49:GND/EPAD 50:GND 51:GND 52:GND 53:GND",
    nc: ["4", "7", "9", "10", "15", "17", "24", "25", "28", "29", "32", "33", "34", "35"],
    defaultType: "bidir",
    types: { pwr_in: ["1", "2", "3", "11", "14", ...ids(36, 53)], in: ["8"] },
  });
}

/** ESP32-C6-WROOM-1 (18.0 x 25.5 x 3.2 mm): 28 pads @1.27 mm + 9 GND thermal sub-pads merged into one EPAD 29
 * (the datasheet numbers them all as pin 29; EasyEDA's 30..37 are intentionally not aliased so a typo can't bind to GND). LCSC C5366877. */
export function buildEsp32C6Wroom1Spec(value = "ESP32-C6-WROOM-1-N8"): ComponentSpec {
  const p = 1_270_000;
  return buildCatalogSpec({
    footprint_name: "ESP32-C6-WROOM-1",
    value,
    mpn: "ESP32-C6-WROOM-1-N8",
    lcsc: "C5366877",
    voltage_rating_mv: 3_600,
    height_nm: mm(3.2),
    body: [mm(-9), mm(-12.75), mm(9), mm(12.75)],
    allow_edge_overhang: true,
    antennaY: mm(6.25),
    pads: [
      ...run(1, 14, mm(-8.75), mm(5.305), 0, -p, mm(1.5), mm(0.9)),
      ...run(15, 14, mm(8.75), mm(-11.205), 0, p, mm(1.5), mm(0.9)),
      epad("29", mm(-1.505), mm(-0.415), mm(3.3), mm(0.8), mm(1.25)),
    ],
    aliases:
      "1:GND 2:3V3/VDD 3:EN 4:IO4 5:IO5 6:IO6 7:IO7 8:IO0 9:IO1 10:IO8 11:IO10 12:IO11 " +
      "13:IO12/USB_DN/USB_DM 14:IO13/USB_DP 15:IO9/BOOT 16:IO18 17:IO19 18:IO20 19:IO21 20:IO22 21:IO23 " +
      "23:IO15 24:RXD0/RX0/IO17 25:TXD0/TX0/IO16 26:IO3 27:IO2 28:GND 29:GND/EPAD",
    nc: ["22"],
    defaultType: "bidir",
    types: { pwr_in: ["1", "2", "28", "29"], in: ["3"] },
  });
}

/** ESP32-S3-MINI-1 (15.4 x 20.5 x 2.4 mm LGA): 65 pads (60 @0.85 mm, EPAD 61, corner GND 62..65). LCSC C2913206. */
export function buildEsp32S3Mini1Spec(value = "ESP32-S3-MINI-1-N8"): ComponentSpec {
  const p = 850_000;
  const w = mm(0.8);
  const h = mm(0.4);
  return buildCatalogSpec({
    footprint_name: "ESP32-S3-MINI-1",
    value,
    mpn: "ESP32-S3-MINI-1-N8",
    lcsc: "C2913206",
    voltage_rating_mv: 3_600,
    height_nm: mm(2.4),
    body: [mm(-7.7), mm(-10.25), mm(7.7), mm(10.25)],
    allow_edge_overhang: true,
    antennaY: mm(5.3),
    fine: true,
    pads: [
      ...run(1, 15, mm(-6.975), mm(3.4), 0, -p, w, h),
      ...run(16, 15, mm(-5.95), mm(-9.575), p, 0, h, w),
      ...run(31, 15, mm(6.975), mm(-8.5), 0, p, w, h),
      ...run(46, 15, mm(5.95), mm(4.475), -p, 0, h, w),
      epad("61", 0, mm(-2.55), mm(4.5), mm(1.2), mm(1.65)),
      { id: "62", x: mm(-7.0), y: mm(4.45), w: mm(0.8), h: mm(0.8) },
      { id: "63", x: mm(-7.0), y: mm(-9.55), w: mm(0.8), h: mm(0.8) },
      { id: "64", x: mm(7.0), y: mm(-9.55), w: mm(0.8), h: mm(0.8) },
      { id: "65", x: mm(7.0), y: mm(4.45), w: mm(0.8), h: mm(0.8) },
    ],
    aliases:
      "1:GND 2:GND 3:3V3/VDD 4:IO0/BOOT 5:IO1 6:IO2 7:IO3 8:IO4 9:IO5 10:IO6 11:IO7 12:IO8 13:IO9 " +
      "14:IO10 15:IO11 16:IO12 17:IO13 18:IO14 19:IO15 20:IO16 21:IO17 22:IO18 23:IO19/USB_DN/USB_DM " +
      "24:IO20/USB_DP 25:IO21 26:IO26 27:IO47 28:IO33 29:IO34 30:IO48 31:IO35 32:IO36 33:IO37 34:IO38 " +
      "35:IO39 36:IO40 37:IO41 38:IO42 39:TXD0/TX0/IO43 40:RXD0/RX0/IO44 41:IO45 42:GND 43:GND 44:IO46 45:EN " +
      ids(46, 60).map((i) => `${i}:GND`).join(" ") +
      " 61:GND/EPAD 62:GND 63:GND 64:GND 65:GND",
    defaultType: "bidir",
    types: { pwr_in: ["1", "2", "3", "42", "43", ...ids(46, 65)], in: ["45"] },
  });
}

/** RAKwireless RAK3172 (15.0 x 15.5 mm) STM32WLE5CC LoRa castellated module, 32 pads @1.0 mm. LCSC C5452091. */
export function buildRak3172Spec(value = "RAK3172"): ComponentSpec {
  const p = 1_000_000;
  const side = { w: mm(1.8), h: mm(0.8) };
  return buildCatalogSpec({
    footprint_name: "RAK3172_LoRa_Module",
    value,
    mpn: "RAK3172-8-SM-NI",
    lcsc: "C5452091",
    voltage_rating_mv: 3_600,
    // Datasheet gives the outline only as a drawing; 2.5 mm is RAKwireless' nominal module height.
    height_nm: mm(2.5),
    body: [mm(-7.5), mm(-7.75), mm(7.5), mm(7.75)],
    allow_edge_overhang: true,
    pads: [
      ...run(1, 12, mm(-7.288), mm(5.68), 0, -p, side.w, side.h),
      ...run(13, 4, mm(0.5), mm(-7.569), p, 0, side.h, side.w),
      ...run(17, 3, mm(7.288), mm(-5.32), 0, p, side.w, side.h),
      ...run(20, 5, mm(7.288), mm(1.68), 0, p, side.w, side.h),
      ...run(25, 8, mm(3.5), mm(7.569), -p, 0, side.h, side.w),
    ],
    aliases:
      "1:PA3/UART2_RX 2:PA2/UART2_TX 3:PA15/PIN_A4 4:PB6/UART1_TX 5:PB7/UART1_RX 6:PA1 7:PA13/SWDIO " +
      "8:PA14/SWCLK 9:PA12/I2C_SCL 10:PA11/I2C_SDA 11:GND 12:RF 13:PA7/SPI1_MOSI 14:PA6/SPI1_MISO " +
      "15:PA5/SPI1_CLK 16:PA4/SPI1_NSS 17:GND 18:GND 19:PA8 20:PA9 21:BOOT0 22:RST/NRST 23:GND 24:VDD/3V3 " +
      "25:PA10/PIN_A3 26:PB2/PIN_A2 27:PB12 28:GND 29:PA0 30:PB5 31:PB4/PIN_A1 32:PB3/PIN_A0",
    defaultType: "bidir",
    types: { pwr_in: ["11", "17", "18", "23", "24", "28"], in: ["21", "22"], passive: ["12"] },
  });
}

// =====================================================================================
// 2. Workhorse bare MCUs
// =====================================================================================

/** Raspberry Pi RP2040, QFN-56 7x7 mm 0.4 mm pitch, 3.2 mm EPAD 57 (datasheet Fig. 165 land pattern). LCSC C2040. */
export function buildRp2040Spec(value = "RP2040"): ComponentSpec {
  const gpio = (first: number, pinStart: number, n: number) =>
    Array.from({ length: n }, (_, i) => `${pinStart + i}:GPIO${first + i}`).join(" ");
  return buildCatalogSpec({
    footprint_name: "QFN-56-1EP_7x7mm_P0.4mm_EP3.2x3.2mm",
    value,
    mpn: "RP2040",
    lcsc: "C2040",
    voltage_rating_mv: 3_630,
    height_nm: mm(0.9),
    body: [mm(-3.5), mm(-3.5), mm(3.5), mm(3.5)],
    fine: true,
    pads: [...quadPadDefs(56, mm(0.4), mm(3.4375), mm(0.875), mm(0.2)), epadRect("57", 0, 0, mm(3.2), mm(3.2))],
    aliases:
      "1:IOVDD/VDD 10:IOVDD/VDD 22:IOVDD/VDD 33:IOVDD/VDD 42:IOVDD/VDD 49:IOVDD/VDD " +
      `${gpio(0, 2, 8)} ${gpio(8, 11, 8)} 19:TESTEN 20:XIN 21:XOUT 23:DVDD 50:DVDD 24:SWCLK 25:SWDIO/SWD ` +
      `26:RUN/NRST ${gpio(16, 27, 6)} ${gpio(22, 34, 4)} 38:GPIO26/ADC0 39:GPIO27/ADC1 40:GPIO28/ADC2 ` +
      "41:GPIO29/ADC3 43:ADC_AVDD/VDDA 44:VREG_IN/VREG_VIN 45:VREG_VOUT 46:USB_DM/USB_DN 47:USB_DP " +
      "48:USB_VDD 51:QSPI_SD3 52:QSPI_SCLK 53:QSPI_SD0 54:QSPI_SD2 55:QSPI_SD1 56:QSPI_SS/BOOTSEL 57:GND/EPAD",
    defaultType: "bidir",
    types: {
      pwr_in: ["1", "10", "22", "33", "42", "49", "23", "50", "43", "44", "48", "57"],
      pwr_out: ["45"],
      in: ["19", "20", "24", "26"],
      passive: ["21"],
    },
  });
}

const STM32_LQFP48_ALIASES =
  "1:VBAT 2:PC13 3:PC14/OSC32_IN 4:PC15/OSC32_OUT 5:PD0/OSC_IN 6:PD1/OSC_OUT 7:NRST 8:VSSA/GND 9:VDDA " +
  "10:PA0 11:PA1 12:PA2 13:PA3 14:PA4 15:PA5 16:PA6 17:PA7 18:PB0 19:PB1 20:PB2/BOOT1 21:PB10 22:PB11 " +
  "23:VSS/VSS_1/GND 24:VDD/VDD_1 25:PB12 26:PB13 27:PB14 28:PB15 29:PA8 30:PA9 31:PA10 " +
  "32:PA11/USB_DM/USB_DN 33:PA12/USB_DP 34:PA13/SWDIO 35:VSS/VSS_2/GND 36:VDD/VDD_2 37:PA14/SWCLK 38:PA15 " +
  "39:PB3 40:PB4 41:PB5 42:PB6 43:PB7 44:BOOT0 45:PB8 46:PB9 47:VSS/VSS_3/GND 48:VDD/VDD_3";

/** ST STM32F103C8T6 LQFP-48 7x7 mm 0.5 mm (ST recommended footprint: 9.70 mm span, 1.20 x 0.30 mm pads). LCSC C8734. */
export function buildStm32f103c8t6Spec(value = "STM32F103C8T6", mpn = "STM32F103C8T6", lcsc = "C8734"): ComponentSpec {
  return buildCatalogSpec({
    footprint_name: "LQFP-48_7x7mm_P0.5mm",
    value,
    mpn,
    lcsc,
    voltage_rating_mv: 4_000,
    height_nm: mm(1.6),
    body: [mm(-3.5), mm(-3.5), mm(3.5), mm(3.5)],
    fine: true,
    pads: quadPadDefs(48, mm(0.5), mm(4.25), mm(1.2), mm(0.3)),
    aliases: STM32_LQFP48_ALIASES,
    defaultType: "bidir",
    types: { pwr_in: ["1", "8", "9", "23", "24", "35", "36", "47", "48"], in: ["7", "44"] },
  });
}

/** ST STM32F405RGT6 LQFP-64 10x10 mm 0.5 mm (ST recommended footprint: 12.7 mm span, 1.2 x 0.3 mm pads). LCSC C15742. */
export function buildStm32f405rgt6Spec(value = "STM32F405RGT6"): ComponentSpec {
  return buildCatalogSpec({
    footprint_name: "LQFP-64_10x10mm_P0.5mm",
    value,
    mpn: "STM32F405RGT6",
    lcsc: "C15742",
    voltage_rating_mv: 4_000,
    height_nm: mm(1.6),
    body: [mm(-5), mm(-5), mm(5), mm(5)],
    fine: true,
    pads: quadPadDefs(64, mm(0.5), mm(5.75), mm(1.2), mm(0.3)),
    aliases:
      "1:VBAT 2:PC13 3:PC14/OSC32_IN 4:PC15/OSC32_OUT 5:PH0/OSC_IN 6:PH1/OSC_OUT 7:NRST 8:PC0 9:PC1 " +
      "10:PC2 11:PC3 12:VSSA/GND 13:VDDA 14:PA0 15:PA1 16:PA2 17:PA3 18:VSS/GND 19:VDD 20:PA4 21:PA5 " +
      "22:PA6 23:PA7 24:PC4 25:PC5 26:PB0 27:PB1 28:PB2/BOOT1 29:PB10 30:PB11 31:VCAP_1 32:VDD 33:PB12 " +
      "34:PB13 35:PB14 36:PB15 37:PC6 38:PC7 39:PC8 40:PC9 41:PA8 42:PA9 43:PA10 44:PA11/USB_DM/USB_DN " +
      "45:PA12/USB_DP 46:PA13/SWDIO 47:VCAP_2 48:VDD 49:PA14/SWCLK 50:PA15 51:PC10 52:PC11 53:PC12 " +
      "54:PD2 55:PB3/SWO 56:PB4 57:PB5 58:PB6 59:PB7 60:BOOT0 61:PB8 62:PB9 63:VSS/GND 64:VDD",
    defaultType: "bidir",
    types: {
      pwr_in: ["1", "12", "13", "18", "19", "32", "48", "63", "64"],
      passive: ["31", "47"],
      in: ["7", "60"],
    },
  });
}

/** Microchip ATmega328P-AU TQFP-32 7x7 mm 0.8 mm. LCSC C14877. */
export function buildAtmega328pSpec(value = "ATMEGA328P-AU"): ComponentSpec {
  return buildCatalogSpec({
    footprint_name: "TQFP-32_7x7mm_P0.8mm",
    value,
    mpn: "ATMEGA328P-AU",
    lcsc: "C14877",
    voltage_rating_mv: 5_500,
    height_nm: mm(1.2),
    body: [mm(-3.5), mm(-3.5), mm(3.5), mm(3.5)],
    pads: quadPadDefs(32, mm(0.8), mm(4.375), mm(1.65), mm(0.45)),
    aliases:
      "1:PD3/INT1 2:PD4 3:GND 4:VCC/VDD 5:GND 6:VCC/VDD 7:PB6/XTAL1 8:PB7/XTAL2 9:PD5 10:PD6 11:PD7 " +
      "12:PB0 13:PB1 14:PB2/SS 15:PB3/MOSI 16:PB4/MISO 17:PB5/SCK 18:AVCC/VDDA 19:ADC6 20:AREF 21:GND " +
      "22:ADC7 23:PC0/ADC0 24:PC1/ADC1 25:PC2/ADC2 26:PC3/ADC3 27:PC4/ADC4/SDA 28:PC5/ADC5/SCL " +
      "29:PC6/RESET/NRST 30:PD0/RXD 31:PD1/TXD 32:PD2/INT0",
    defaultType: "bidir",
    types: { pwr_in: ["3", "4", "5", "6", "18", "21"], passive: ["20"], in: ["29"] },
  });
}

// =====================================================================================
// 3. Power / USB / comms / LED / motor & sensor ICs
// =====================================================================================

/** TI TPS5430DDAR 3 A step-down (5.5-36 V in), SOIC-8 PowerPAD (DDA), EPAD 9. LCSC C9864. */
export function buildTps5430Spec(value = "TPS5430DDAR"): ComponentSpec {
  return buildCatalogSpec({
    footprint_name: "SOIC-8-1EP_3.9x4.9mm_P1.27mm_EP2.5x3.5mm",
    value,
    mpn: "TPS5430DDAR",
    lcsc: "C9864",
    voltage_rating_mv: 40_000,
    height_nm: mm(1.7),
    body: [mm(-1.95), mm(-2.45), mm(1.95), mm(2.45)],
    pads: [...dualPadDefs(8, mm(1.27), mm(2.7), mm(1.3), mm(0.6)), epadRect("9", 0, 0, mm(2.5), mm(3.5))],
    aliases: "1:BOOT 4:VSENSE/FB 5:ENA/EN 6:GND 7:VIN 8:PH/SW 9:GND/EPAD/PowerPAD",
    nc: ["2", "3"],
    types: { pwr_in: ["6", "7", "9"] },
  });
}

/** MPS MP1584EN 3 A step-down (4.5-28 V in), SOIC-8E, EPAD 9. LCSC C15051. */
export function buildMp1584enSpec(value = "MP1584EN-LF-Z"): ComponentSpec {
  return buildCatalogSpec({
    footprint_name: "SOIC-8-1EP_3.9x4.9mm_P1.27mm_EP2x2mm",
    value,
    mpn: "MP1584EN-LF-Z",
    lcsc: "C15051",
    voltage_rating_mv: 28_000,
    height_nm: mm(1.7),
    body: [mm(-1.95), mm(-2.45), mm(1.95), mm(2.45)],
    pads: [...dualPadDefs(8, mm(1.27), mm(2.769), mm(2.038), mm(0.574)), epadRect("9", 0, 0, mm(2.0), mm(2.0))],
    aliases: "1:SW 2:EN 3:COMP 4:FB 5:GND 6:FREQ/RT 7:VIN 8:BST/BOOT 9:GND/EPAD",
    types: { pwr_in: ["5", "7", "9"] },
  });
}

/** TOPPOWER TP4056 1 A single-cell Li-ion linear charger, ESOP-8, EPAD 9. LCSC C16581. */
export function buildTp4056Spec(value = "TP4056"): ComponentSpec {
  return buildCatalogSpec({
    footprint_name: "SOIC-8-1EP_3.9x4.9mm_P1.27mm_EP2.4x3.3mm",
    value,
    mpn: "TP4056-42-ESOP8",
    lcsc: "C16581",
    voltage_rating_mv: 8_000,
    height_nm: mm(1.7),
    body: [mm(-1.95), mm(-2.45), mm(1.95), mm(2.45)],
    pads: [...dualPadDefs(8, mm(1.27), mm(2.908), mm(1.2), mm(0.6)), epadRect("9", 0, 0, mm(2.4), mm(3.3))],
    aliases: "1:TEMP 2:PROG 3:GND 4:VCC/VIN 5:BAT 6:STDBY 7:CHRG 8:CE 9:GND/EPAD",
    types: { pwr_in: ["3", "4", "9"] },
  });
}

/** Diodes AP2112K-3.3 600 mA LDO, SOT-23-5 (1=VIN 2=GND 3=EN 4=NC 5=VOUT). LCSC C51118. */
export function buildAp2112k33Spec(value = "AP2112K-3.3"): ComponentSpec {
  const base = buildSot23Spec(5, {
    footprint_name: "SOT-23-5",
    value,
    lcsc: "C51118",
    mpn: "AP2112K-3.3TRG1",
    pin_aliases: parseAliases("1:VIN 2:GND 3:EN 5:VOUT/3V3"),
  });
  const pt: Record<string, PinType> = { "1": "pwr_in", "2": "pwr_in", "3": "in", "4": "nc", "5": "pwr_out" };
  return makeComponentSpec({
    ...base,
    pads: base.pads.map((p) => ({ ...p, pin_type: pt[p.id] ?? p.pin_type })),
    nc_pads: ["4"],
    voltage_rating_mv: 6_500,
  });
}

/** WCH CH340N USB-UART bridge, SOP-8 (internal oscillator). LCSC C2977777. */
export function buildCh340nSpec(value = "CH340N"): ComponentSpec {
  const base = buildGullwingSpec("SOIC", 8, 1_270_000, 3_900_000, {
    footprint_name: "SOIC-8_3.9x4.9mm_P1.27mm",
    value,
    lcsc: "C2977777",
    mpn: "CH340N",
    height_nm: 1_750_000,
    pin_aliases: parseAliases("1:UD+/USB_DP 2:UD-/USB_DN/USB_DM 3:GND 4:RTS 5:VCC/VDD 6:TXD 7:RXD 8:V3"),
    pin_types: { "3": "pwr_in", "5": "pwr_in", "6": "out", "7": "in" },
  });
  return makeComponentSpec({ ...base, voltage_rating_mv: 6_000 });
}

/** Silicon Labs CP2102N-A02-GQFN24R USB-UART bridge, QFN-24 4x4 mm 0.5 mm, EPAD 25. LCSC C969151. */
export function buildCp2102nSpec(value = "CP2102N-A02-GQFN24R"): ComponentSpec {
  return buildCatalogSpec({
    footprint_name: "QFN-24-1EP_4x4mm_P0.5mm_EP2.7x2.7mm",
    value,
    mpn: "CP2102N-A02-GQFN24R",
    lcsc: "C969151",
    voltage_rating_mv: 5_800,
    height_nm: mm(0.9),
    body: [mm(-2), mm(-2), mm(2), mm(2)],
    fine: true,
    pads: [...quadPadDefs(24, mm(0.5), mm(2.0), mm(0.8), mm(0.28)), epadRect("25", 0, 0, mm(2.7), mm(2.7))],
    aliases:
      "1:RI/CLK 2:GND 3:D+/USB_DP 4:D-/USB_DN/USB_DM 5:VIO 6:VDD 7:VREGIN 8:VBUS 9:RSTB/NRST " +
      "11:GPIO3/WAKEUP 12:GPIO2/RS485 13:GPIO1/RXT 14:GPIO0/TXT 15:SUSPEND 17:SUSPENDB 18:CTS 19:RTS " +
      "20:RXD 21:TXD 22:DSR 23:DTR 24:DCD 25:GND/EPAD",
    nc: ["10", "16"],
    defaultType: "bidir",
    types: { pwr_in: ["2", "7", "25"], passive: ["5", "6"], in: ["8", "9", "20"], out: ["21"] },
  });
}

/** ST USBLC6-2SC6 2-line USB ESD array, SOT-23-6 flow-through (I/O1 = pins 1 & 6, I/O2 = pins 3 & 4). LCSC C7519. */
export function buildUsblc62sc6Spec(value = "USBLC6-2SC6"): ComponentSpec {
  const base = buildSot23Spec(6, {
    footprint_name: "SOT-23-6",
    value,
    lcsc: "C7519",
    mpn: "USBLC6-2SC6",
    pin_aliases: parseAliases("1:IO1 6:IO1 3:IO2 4:IO2 2:GND 5:VBUS"),
    pin_types: {
      "1": "bidir",
      "2": "pwr_in",
      "3": "bidir",
      "4": "bidir",
      "5": "pwr_in",
      "6": "bidir",
    },
    internal_groups: [
      ["1", "6"],
      ["3", "4"],
    ],
  });
  return makeComponentSpec({ ...base, voltage_rating_mv: 5_250 });
}

/** TI SN65HVD230DR 3.3 V CAN transceiver, SOIC-8. LCSC C12084. */
export function buildSn65hvd230Spec(value = "SN65HVD230DR"): ComponentSpec {
  const base = buildGullwingSpec("SOIC", 8, 1_270_000, 3_900_000, {
    footprint_name: "SOIC-8_3.9x4.9mm_P1.27mm",
    value,
    lcsc: "C12084",
    mpn: "SN65HVD230DR",
    height_nm: 1_750_000,
    pin_aliases: parseAliases("1:D/TXD 2:GND 3:VCC/VDD 4:R/RXD 5:VREF 6:CANL 7:CANH 8:RS"),
    pin_types: { "1": "in", "2": "pwr_in", "3": "pwr_in", "4": "out" },
  });
  return makeComponentSpec({ ...base, voltage_rating_mv: 6_000 });
}

/** TI INA219AIDR I2C high-side current/power monitor (26 V bus), SOIC-8. LCSC C138706. */
export function buildIna219Spec(value = "INA219AIDR"): ComponentSpec {
  const base = buildGullwingSpec("SOIC", 8, 1_270_000, 3_900_000, {
    footprint_name: "SOIC-8_3.9x4.9mm_P1.27mm",
    value,
    lcsc: "C138706",
    mpn: "INA219AIDR",
    height_nm: 1_750_000,
    pin_aliases: parseAliases("1:A1 2:A0 3:SDA 4:SCL 5:VS/VDD 6:GND 7:VIN-/VIN_N 8:VIN+/VIN_P"),
    pin_types: { "5": "pwr_in", "6": "pwr_in" },
  });
  return makeComponentSpec({ ...base, voltage_rating_mv: 26_000 });
}

/** TI DRV8833PWPR dual H-bridge (2.7-10.8 V), HTSSOP-16 PowerPAD 0.65 mm, EPAD 17. LCSC C50506. */
export function buildDrv8833Spec(value = "DRV8833PWPR"): ComponentSpec {
  return buildCatalogSpec({
    footprint_name: "HTSSOP-16-1EP_4.4x5mm_P0.65mm_EP2.74x2.74mm",
    value,
    mpn: "DRV8833PWPR",
    lcsc: "C50506",
    voltage_rating_mv: 11_800,
    height_nm: mm(1.2),
    body: [mm(-2.2), mm(-2.5), mm(2.2), mm(2.5)],
    fine: true,
    pads: [...dualPadDefs(16, mm(0.65), mm(2.85), mm(1.3), mm(0.35)), epadRect("17", 0, 0, mm(2.74), mm(2.74))],
    aliases:
      "1:NSLEEP 2:AOUT1 3:AISEN 4:AOUT2 5:BOUT2 6:BISEN 7:BOUT1 8:NFAULT 9:BIN1 10:BIN2 11:VCP 12:VM " +
      "13:GND 14:VINT 15:AIN2 16:AIN1 17:GND/EPAD",
    types: { pwr_in: ["12", "13", "17"], in: ["1", "9", "10", "15", "16"] },
  });
}

/**
 * Worldsemi WS2812B 5050 addressable RGB LED (1=VDD 2=DOUT 3=VSS 4=DIN). LCSC C114586.
 * The package's cut corner is at pin 3 (VSS, bottom-right in the datasheet top view,
 * "Mechanical Dimensions" + "PIN Configuration"), so the silk chamfer marks that corner.
 */
export function buildWs2812bSpec(value = "WS2812B"): ComponentSpec {
  const pads: PadDef[] = [
    { id: "1", x: mm(-2.5), y: mm(1.65), w: mm(1.5), h: mm(1.0) },
    { id: "2", x: mm(-2.5), y: mm(-1.65), w: mm(1.5), h: mm(1.0) },
    { id: "3", x: mm(2.5), y: mm(-1.65), w: mm(1.5), h: mm(1.0) },
    { id: "4", x: mm(2.5), y: mm(1.65), w: mm(1.5), h: mm(1.0) },
  ];
  const typeOf: Record<string, PinType> = { "1": "pwr_in", "2": "out", "3": "pwr_in", "4": "in" };
  const spPads = pads.map((p) => smdPad(p.id, p.x, p.y, p.w, p.h, { pin_type: typeOf[p.id] }));
  const body: RectNm = [mm(-2.5), mm(-2.5), mm(2.5), mm(2.5)];
  // Top / bottom body edges plus a 45-degree chamfer at the package's cut (pin-3, VSS) corner.
  const yT = mm(2.9);
  const silk: SilkPrimitive[] = [
    { kind: "line", a: [mm(-3.3), yT], b: [mm(3.3), yT], width_nm: SILK_W_NM },
    { kind: "line", a: [mm(-3.3), -yT], b: [mm(3.0), -yT], width_nm: SILK_W_NM },
    { kind: "line", a: [mm(3.0), -yT], b: [mm(3.6), mm(-2.3)], width_nm: SILK_W_NM },
  ];
  const courtyard = computeCourtyard(spPads, body);
  courtyard[2] = Math.max(courtyard[2], mm(3.6) + Math.floor(SILK_W_NM / 2));
  courtyard[1] = Math.min(courtyard[1], -yT - Math.floor(SILK_W_NM / 2));
  courtyard[3] = Math.max(courtyard[3], yT + Math.floor(SILK_W_NM / 2));
  return makeComponentSpec({
    footprint_name: "LED_WS2812B_PLCC4_5.0x5.0mm_P3.3mm",
    value,
    lcsc: "C114586",
    mpn: "WS2812B-B/W",
    voltage_rating_mv: 5_300,
    height_nm: mm(1.57),
    mount_type: "smd",
    body,
    courtyard,
    pads: spPads,
    pin_aliases: parseAliases("1:VDD/VCC 2:DOUT/DO 3:VSS/GND 4:DIN/DI"),
    silk,
  });
}

// =====================================================================================
// Registry
// =====================================================================================

/** Canonical catalog `pkg:` names (added to EXTENDED_PACKAGE_NAMES). */
export const IC_CATALOG_NAMES = [
  "esp32_wroom_32e",
  "esp32_c3_wroom_02",
  "esp32_c3_mini_1",
  "esp32_c6_wroom_1",
  "esp32_s3_mini_1",
  "rak3172",
  "rp2040",
  "stm32f103c8t6",
  "stm32f405rgt6",
  "atmega328p",
  "tps5430ddar",
  "mp1584en",
  "tp4056",
  "ap2112k_3v3",
  "ch340n",
  "cp2102n",
  "usblc6_2sc6",
  "sn65hvd230",
  "ws2812b_5050",
  "drv8833",
  "ina219",
] as const;

type Builder = (value?: string) => ComponentSpec;

const CATALOG: Record<string, Builder> = {
  esp32_wroom_32e: (v) => buildEsp32Wroom32eSpec(v),
  esp32_wroom_32: (v) => buildEsp32Wroom32eSpec(v),
  esp32_wroom_32d: (v) => buildEsp32Wroom32eSpec(v),
  esp32_wroom_32e_n4: (v) => buildEsp32Wroom32eSpec(v),
  esp32_wroom_32e_n8: (v) => buildEsp32Wroom32eSpec(v ?? "ESP32-WROOM-32E-N8", "C701342", "ESP32-WROOM-32E-N8"),
  esp32_c3_wroom_02: buildEsp32C3Wroom02Spec,
  esp32_c3_wroom: buildEsp32C3Wroom02Spec,
  esp32_c3_wroom_02_n4: buildEsp32C3Wroom02Spec,
  esp32_c3_mini_1: buildEsp32C3Mini1Spec,
  esp32_c3_mini: buildEsp32C3Mini1Spec,
  esp32_c6_wroom_1: buildEsp32C6Wroom1Spec,
  esp32_c6_wroom: buildEsp32C6Wroom1Spec,
  esp32_s3_mini_1: buildEsp32S3Mini1Spec,
  esp32_s3_mini: buildEsp32S3Mini1Spec,
  rak3172: buildRak3172Spec,
  rp2040: buildRp2040Spec,
  stm32f103c8t6: buildStm32f103c8t6Spec,
  stm32f103c8: buildStm32f103c8t6Spec,
  stm32f103cbt6: (v) => buildStm32f103c8t6Spec(v ?? "STM32F103CBT6", "STM32F103CBT6", "C8304"),
  lqfp_48: buildStm32f103c8t6Spec,
  stm32f405rgt6: buildStm32f405rgt6Spec,
  stm32f405: buildStm32f405rgt6Spec,
  lqfp_64: buildStm32f405rgt6Spec,
  atmega328p: buildAtmega328pSpec,
  atmega328p_au: buildAtmega328pSpec,
  atmega328p_tqfp32: buildAtmega328pSpec,
  tqfp_32: buildAtmega328pSpec,
  tps5430ddar: buildTps5430Spec,
  tps5430: buildTps5430Spec,
  mp1584en: buildMp1584enSpec,
  mp1584: buildMp1584enSpec,
  tp4056: buildTp4056Spec,
  ap2112k_3v3: buildAp2112k33Spec,
  ap2112k: buildAp2112k33Spec,
  ch340n: buildCh340nSpec,
  cp2102n: buildCp2102nSpec,
  cp2102n_qfn24: buildCp2102nSpec,
  usblc6_2sc6: buildUsblc62sc6Spec,
  usblc6: buildUsblc62sc6Spec,
  sn65hvd230: buildSn65hvd230Spec,
  ws2812b_5050: buildWs2812bSpec,
  ws2812b: buildWs2812bSpec,
  drv8833: buildDrv8833Spec,
  ina219: buildIna219Spec,
};

/** Resolve a normalized catalog package name (or alias); `undefined` when not in the catalog. */
export function resolveCatalogPackage(name: string, value?: string): ComponentSpec | undefined {
  const b = CATALOG[name];
  return b ? b(value) : undefined;
}

/** All accepted catalog names including aliases (for tests / discovery). */
export const IC_CATALOG_ALIASES: readonly string[] = Object.keys(CATALOG).sort();
