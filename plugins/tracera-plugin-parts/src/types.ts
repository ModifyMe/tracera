/**
 * Canonical exact-integer ComponentSpec types & validator mirroring
 * `crates/tracera-core/src/ir_json.rs::component_from_spec_json` 100%.
 *
 * All coordinates and dimensions are exact integer nanometers (i64),
 * rotations are exact integer millidegrees (i32) in [0, 360_000).
 */

export const MAX_COORD_NM = 1_000_000_000; // 1.0 m (matches tracera-core MAX_COORD_NM)
export const MAX_DIM_NM = 200_000_000; // 200 mm
export const MAX_SPEC_PADS = 1_024;
export const MAX_SPEC_SILK = 512;
export const MAX_SPEC_PIN_ALIASES = 512;
export const MAX_SPEC_STR_CHARS = 128;
export const MAX_THERMAL_VIAS = 64;
export const MAX_PASTE_APERTURES = 64;

export const SILK_W_NM = 150_000; // 0.15 mm
export const CRTYD_MARGIN_NM = 250_000; // 0.25 mm IPC-7351B nominal

export type PtNm = [number, number];
export type RectNm = [number, number, number, number]; // [min_x, min_y, max_x, max_y]

export type PadShape = "rect" | "rounded_rect" | "circle" | "obround";
export type HoleType = "none" | "pth" | "npth";
export type PinType = "passive" | "in" | "out" | "bidir" | "pwr_in" | "pwr_out" | "nc";
export type MountType = "smd" | "tht" | "mech";

export interface PadSpec {
  id: string;
  pos: PtNm;
  size: [number, number];
  rot_mdeg: number;
  shape: PadShape;
  radius_nm?: number;
  hole_type: HoleType;
  drill_nm: number;
  slot_nm: [number, number] | null;
  mask_expansion_nm: number | null;
  paste_apertures: RectNm[];
  pin_type: PinType;
  thermal_relief: boolean;
  fine_pitch: boolean;
}

export interface SilkLine {
  kind: "line";
  a: PtNm;
  b: PtNm;
  width_nm: number;
}

export interface SilkCircle {
  kind: "circle";
  center: PtNm;
  radius_nm: number;
  width_nm: number;
  filled: boolean;
}

export type SilkPrimitive = SilkLine | SilkCircle;

export interface ThermalViaSpec {
  local_pos: PtNm;
  drill_nm: number;
  outer_dia_nm: number;
  net: string;
  tented_top: boolean;
  tented_bottom: boolean;
}

export interface ComponentSpec {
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
  side: "top" | "bottom";
  pos: PtNm;
  rot_mdeg: number;
  locked: boolean;
  allow_edge_overhang: boolean;
  edge_datum_local: PtNm;
  cpl_rot_offset_mdeg: number;
  cpl_xy_offset_nm: PtNm;
  height_nm: number | null;
  body: RectNm;
  courtyard: RectNm;
  pads: PadSpec[];
  pin_aliases: Record<string, string[]>;
  nc_pads: string[];
  internal_groups?: string[][];
  silk: SilkPrimitive[];
  thermal_vias: ThermalViaSpec[];
}

export function toInt(v: number): number {
  if (!Number.isFinite(v)) {
    throw new Error(`non-finite integer value: ${v}`);
  }
  const r = Math.round(v);
  return r === 0 ? 0 : r;
}

export function mmToNm(mm: number): number {
  return toInt(mm * 1_000_000);
}

export function normMdeg(mdeg: number): number {
  const n = toInt(mdeg) % 360_000;
  const r = n < 0 ? n + 360_000 : n;
  return r === 0 ? 0 : r;
}

export function truncStr(s: string, maxChars = MAX_SPEC_STR_CHARS): string {
  const clean = s.replace(/[\x00-\x1f]/g, "").trim();
  const chars = Array.from(clean);
  return chars.length <= maxChars ? clean : chars.slice(0, maxChars).join("");
}

export function rectFromCenterSize(cx: number, cy: number, w: number, h: number): RectNm {
  const hw = Math.floor(toInt(w) / 2);
  const hh = Math.floor(toInt(h) / 2);
  const x = toInt(cx);
  const y = toInt(cy);
  return [x - hw, y - hh, x + hw, y + hh];
}

export function rectUnion(a: RectNm, b: RectNm): RectNm {
  return [
    Math.min(a[0], b[0]),
    Math.min(a[1], b[1]),
    Math.max(a[2], b[2]),
    Math.max(a[3], b[3]),
  ];
}

export function rectExpand(r: RectNm, marginNm: number): RectNm {
  const m = toInt(marginNm);
  return [r[0] - m, r[1] - m, r[2] + m, r[3] + m];
}

export function padLocalBbox(p: PadSpec): RectNm {
  const rot = normMdeg(p.rot_mdeg);
  const [px, py] = p.pos;
  const [sw, sh] = p.size;
  if (rot === 0 || rot === 180_000) {
    return rectFromCenterSize(px, py, sw, sh);
  }
  if (rot === 90_000 || rot === 270_000) {
    return rectFromCenterSize(px, py, sh, sw);
  }
  const rad = (rot * Math.PI) / 180_000;
  const c = Math.abs(Math.cos(rad));
  const s = Math.abs(Math.sin(rad));
  const bw = toInt(sw * c + sh * s);
  const bh = toInt(sw * s + sh * c);
  return rectFromCenterSize(px, py, bw, bh);
}

export function computeCourtyard(pads: PadSpec[], body: RectNm, marginNm = CRTYD_MARGIN_NM): RectNm {
  let acc: RectNm = [body[0], body[1], body[2], body[3]];
  for (const p of pads) {
    acc = rectUnion(acc, padLocalBbox(p));
  }
  return rectExpand(acc, marginNm);
}

export function rectOutlineSilk(r: RectNm, widthNm = SILK_W_NM): SilkLine[] {
  const w = toInt(widthNm);
  return [
    { kind: "line", a: [r[0], r[1]], b: [r[2], r[1]], width_nm: w },
    { kind: "line", a: [r[2], r[1]], b: [r[2], r[3]], width_nm: w },
    { kind: "line", a: [r[2], r[3]], b: [r[0], r[3]], width_nm: w },
    { kind: "line", a: [r[0], r[3]], b: [r[0], r[1]], width_nm: w },
  ];
}

export function smdPad(
  id: string,
  x: number,
  y: number,
  w: number,
  h: number,
  opts?: {
    rot_mdeg?: number;
    shape?: PadShape;
    radius_nm?: number;
    pin_type?: PinType;
    fine_pitch?: boolean;
    thermal_relief?: boolean;
    paste_apertures?: RectNm[];
    mask_expansion_nm?: number | null;
  }
): PadSpec {
  const sw = Math.max(1, toInt(w));
  const sh = Math.max(1, toInt(h));
  const shape: PadShape = opts?.shape ?? "rounded_rect";
  const maxR = Math.floor(Math.min(sw, sh) / 2);
  const defaultR = Math.min(Math.floor(Math.min(sw, sh) / 5), 120_000, maxR);
  const radius =
    shape === "rounded_rect"
      ? Math.max(0, Math.min(toInt(opts?.radius_nm ?? defaultR), maxR))
      : undefined;
  const paste: RectNm[] =
    opts?.paste_apertures !== undefined
      ? opts.paste_apertures
      : [rectFromCenterSize(0, 0, sw, sh)];
  const pad: PadSpec = {
    id,
    pos: [toInt(x), toInt(y)],
    size: [sw, sh],
    rot_mdeg: normMdeg(opts?.rot_mdeg ?? 0),
    shape,
    hole_type: "none",
    drill_nm: 0,
    slot_nm: null,
    mask_expansion_nm: opts?.mask_expansion_nm ?? null,
    paste_apertures: paste,
    pin_type: opts?.pin_type ?? "passive",
    thermal_relief: opts?.thermal_relief ?? true,
    fine_pitch: opts?.fine_pitch ?? false,
  };
  if (radius !== undefined) {
    pad.radius_nm = radius;
  }
  return pad;
}

export function thtPad(
  id: string,
  x: number,
  y: number,
  od: number,
  drill: number,
  opts?: {
    size?: [number, number];
    square?: boolean;
    shape?: PadShape;
    rot_mdeg?: number;
    pin_type?: PinType;
    thermal_relief?: boolean;
  }
): PadSpec {
  const d = Math.max(1, toInt(drill));
  const sw = Math.max(d, toInt(opts?.size ? opts.size[0] : od));
  const sh = Math.max(d, toInt(opts?.size ? opts.size[1] : od));
  const shape: PadShape = opts?.shape ?? (opts?.square ? "rect" : "circle");
  return {
    id,
    pos: [toInt(x), toInt(y)],
    size: [sw, sh],
    rot_mdeg: normMdeg(opts?.rot_mdeg ?? 0),
    shape,
    hole_type: "pth",
    drill_nm: d,
    slot_nm: null,
    mask_expansion_nm: null,
    paste_apertures: [],
    pin_type: opts?.pin_type ?? "passive",
    thermal_relief: opts?.thermal_relief ?? true,
    fine_pitch: false,
  };
}

export function slotPad(
  id: string,
  x: number,
  y: number,
  padW: number,
  padH: number,
  slotW: number,
  slotH: number,
  opts?: {
    hole_type?: "pth" | "npth";
    rot_mdeg?: number;
    pin_type?: PinType;
    thermal_relief?: boolean;
  }
): PadSpec {
  const sx = Math.max(1, toInt(slotW));
  const sy = Math.max(1, toInt(slotH));
  const sw = Math.max(sx, toInt(padW));
  const sh = Math.max(sy, toInt(padH));
  const ht = opts?.hole_type ?? "pth";
  return {
    id,
    pos: [toInt(x), toInt(y)],
    size: [sw, sh],
    rot_mdeg: normMdeg(opts?.rot_mdeg ?? 0),
    shape: "obround",
    hole_type: ht,
    drill_nm: Math.min(sx, sy),
    slot_nm: [sx, sy],
    mask_expansion_nm: null,
    paste_apertures: [],
    pin_type: opts?.pin_type ?? (ht === "npth" ? "nc" : "passive"),
    thermal_relief: opts?.thermal_relief ?? false,
    fine_pitch: false,
  };
}

export function npthHole(id: string, x: number, y: number, drill: number): PadSpec {
  const d = Math.max(1, toInt(drill));
  return {
    id,
    pos: [toInt(x), toInt(y)],
    size: [d, d],
    rot_mdeg: 0,
    shape: "circle",
    hole_type: "npth",
    drill_nm: d,
    slot_nm: null,
    mask_expansion_nm: null,
    paste_apertures: [],
    pin_type: "nc",
    thermal_relief: false,
    fine_pitch: false,
  };
}

export function makeComponentSpec(
  partial: Partial<ComponentSpec> & {
    footprint_name: string;
    pads: PadSpec[];
    body: RectNm;
  }
): ComponentSpec {
  const pads = partial.pads;
  const body = partial.body;
  const courtyard = partial.courtyard ?? computeCourtyard(pads, body);
  const mountType: MountType =
    partial.mount_type ??
    (pads.some((p) => p.hole_type !== "none") ? "tht" : "smd");

  const sortedAliases: Record<string, string[]> = {};
  if (partial.pin_aliases) {
    for (const k of Object.keys(partial.pin_aliases).sort()) {
      const vals = partial.pin_aliases[k];
      if (vals && vals.length > 0) {
        sortedAliases[truncStr(k)] = vals.map((v) => truncStr(v));
      }
    }
  }
  const ncPads = Array.from(new Set((partial.nc_pads ?? []).map((s) => truncStr(s)))).sort();

  const spec: ComponentSpec = {
    refdes: truncStr(partial.refdes ?? ""),
    footprint_name: truncStr(partial.footprint_name),
    value: truncStr(partial.value ?? ""),
    lcsc: partial.lcsc ? truncStr(partial.lcsc) : null,
    mpn: partial.mpn ? truncStr(partial.mpn) : null,
    voltage_rating_mv:
      partial.voltage_rating_mv != null ? toInt(partial.voltage_rating_mv) : null,
    power_rating_mw:
      partial.power_rating_mw != null ? toInt(partial.power_rating_mw) : null,
    sch_group: partial.sch_group ? truncStr(partial.sch_group) : null,
    mount_type: mountType,
    dnp: Boolean(partial.dnp ?? false),
    side: partial.side ?? "top",
    pos: partial.pos ? [toInt(partial.pos[0]), toInt(partial.pos[1])] : [0, 0],
    rot_mdeg: normMdeg(partial.rot_mdeg ?? 0),
    locked: Boolean(partial.locked ?? false),
    allow_edge_overhang: Boolean(partial.allow_edge_overhang ?? false),
    edge_datum_local: partial.edge_datum_local
      ? [toInt(partial.edge_datum_local[0]), toInt(partial.edge_datum_local[1])]
      : [0, 0],
    cpl_rot_offset_mdeg: normMdeg(partial.cpl_rot_offset_mdeg ?? 0),
    cpl_xy_offset_nm: partial.cpl_xy_offset_nm
      ? [toInt(partial.cpl_xy_offset_nm[0]), toInt(partial.cpl_xy_offset_nm[1])]
      : [0, 0],
    height_nm: partial.height_nm != null ? toInt(partial.height_nm) : null,
    body: [toInt(body[0]), toInt(body[1]), toInt(body[2]), toInt(body[3])],
    courtyard: [
      toInt(courtyard[0]),
      toInt(courtyard[1]),
      toInt(courtyard[2]),
      toInt(courtyard[3]),
    ],
    pads,
    pin_aliases: sortedAliases,
    nc_pads: ncPads,
    ...(partial.internal_groups && partial.internal_groups.length > 0
      ? { internal_groups: partial.internal_groups.map((g) => g.map((id) => truncStr(id))) }
      : {}),
    silk: (partial.silk ?? []).slice(0, MAX_SPEC_SILK),
    thermal_vias: (partial.thermal_vias ?? []).slice(0, MAX_THERMAL_VIAS),
  };

  validateComponentSpec(spec);
  return spec;
}

function assertExactInt(v: number, name: string): void {
  if (typeof v !== "number" || !Number.isInteger(v) || !Number.isSafeInteger(v)) {
    throw new Error(`'${name}' must be an exact integer (got ${v})`);
  }
}

function assertCoord(v: number, name: string): void {
  assertExactInt(v, name);
  if (v < -MAX_COORD_NM || v > MAX_COORD_NM) {
    throw new Error(`'${name}' value ${v} exceeds MAX_COORD_NM (${MAX_COORD_NM})`);
  }
}

function assertDim(v: number, name: string, allowZero = false): void {
  assertExactInt(v, name);
  const minV = allowZero ? 0 : 1;
  if (v < minV || v > MAX_DIM_NM) {
    throw new Error(`'${name}' value ${v} must be in ${minV}..=${MAX_DIM_NM}`);
  }
}

function assertRect(r: RectNm, name: string): void {
  if (!Array.isArray(r) || r.length !== 4) {
    throw new Error(`'${name}' must be [min_x, min_y, max_x, max_y]`);
  }
  assertCoord(r[0], `${name}[0]`);
  assertCoord(r[1], `${name}[1]`);
  assertCoord(r[2], `${name}[2]`);
  assertCoord(r[3], `${name}[3]`);
  if (r[0] > r[2] || r[1] > r[3]) {
    throw new Error(`'${name}' has inverted bounds [${r.join(",")}]`);
  }
}

function assertStrLen(s: string, name: string, maxChars = MAX_SPEC_STR_CHARS): void {
  if (Array.from(s).length > maxChars) {
    throw new Error(`'${name}' exceeds max length ${maxChars} chars`);
  }
}

/**
 * Mirrors `crates/tracera-core/src/ir_json.rs::component_from_spec_json` exact guardrails.
 */
export function validateComponentSpec(spec: ComponentSpec): void {
  if (!spec.footprint_name || spec.footprint_name.trim().length === 0) {
    throw new Error("component 'footprint_name' must be non-empty");
  }
  assertStrLen(spec.footprint_name, "footprint_name");
  assertStrLen(spec.refdes, "refdes");
  assertStrLen(spec.value, "value");
  if (spec.lcsc !== null) assertStrLen(spec.lcsc, "lcsc");
  if (spec.mpn !== null) assertStrLen(spec.mpn, "mpn");
  if (spec.sch_group !== null) assertStrLen(spec.sch_group, "sch_group");

  if (spec.voltage_rating_mv !== null) {
    assertExactInt(spec.voltage_rating_mv, "voltage_rating_mv");
    if (spec.voltage_rating_mv <= 0 || spec.voltage_rating_mv > 10_000_000) {
      throw new Error("'voltage_rating_mv' out of range");
    }
  }
  if (spec.power_rating_mw !== null) {
    assertExactInt(spec.power_rating_mw, "power_rating_mw");
    if (spec.power_rating_mw <= 0 || spec.power_rating_mw > 10_000_000) {
      throw new Error("'power_rating_mw' out of range");
    }
  }
  if (spec.height_nm !== null) {
    assertDim(spec.height_nm, "height_nm", true);
  }
  assertCoord(spec.pos[0], "pos[0]");
  assertCoord(spec.pos[1], "pos[1]");
  assertExactInt(spec.rot_mdeg, "rot_mdeg");
  assertCoord(spec.edge_datum_local[0], "edge_datum_local[0]");
  assertCoord(spec.edge_datum_local[1], "edge_datum_local[1]");
  assertExactInt(spec.cpl_rot_offset_mdeg, "cpl_rot_offset_mdeg");
  assertCoord(spec.cpl_xy_offset_nm[0], "cpl_xy_offset_nm[0]");
  assertCoord(spec.cpl_xy_offset_nm[1], "cpl_xy_offset_nm[1]");
  assertRect(spec.body, "body");
  assertRect(spec.courtyard, "courtyard");

  if (!Array.isArray(spec.pads) || spec.pads.length === 0 || spec.pads.length > MAX_SPEC_PADS) {
    throw new Error(`component pad count ${spec.pads?.length ?? 0} must be in 1..=${MAX_SPEC_PADS}`);
  }
  const seen = new Set<string>();
  for (const p of spec.pads) {
    if (!p.id || p.id.trim().length === 0) {
      throw new Error("pad 'id' must be non-empty");
    }
    assertStrLen(p.id, "pad.id");
    if (seen.has(p.id)) {
      throw new Error(`duplicate pad id '${p.id}'`);
    }
    seen.add(p.id);
    assertCoord(p.pos[0], `pad.${p.id}.pos[0]`);
    assertCoord(p.pos[1], `pad.${p.id}.pos[1]`);
    assertDim(p.size[0], `pad.${p.id}.size[0]`, false);
    assertDim(p.size[1], `pad.${p.id}.size[1]`, false);
    assertExactInt(p.rot_mdeg, `pad.${p.id}.rot_mdeg`);

    if (p.shape === "rounded_rect") {
      if (p.radius_nm === undefined) {
        throw new Error(`pad '${p.id}' rounded_rect missing radius_nm`);
      }
      assertCoord(p.radius_nm, `pad.${p.id}.radius_nm`);
      const maxR = Math.floor(Math.min(p.size[0], p.size[1]) / 2);
      if (p.radius_nm < 0 || p.radius_nm > maxR) {
        throw new Error(`pad '${p.id}' radius_nm ${p.radius_nm} exceeds half min dim ${maxR}`);
      }
    }
    assertDim(p.drill_nm, `pad.${p.id}.drill_nm`, true);
    if (p.slot_nm !== null) {
      assertDim(p.slot_nm[0], `pad.${p.id}.slot_nm[0]`, false);
      assertDim(p.slot_nm[1], `pad.${p.id}.slot_nm[1]`, false);
    }
    if (p.hole_type === "none" && (p.drill_nm > 0 || p.slot_nm !== null)) {
      throw new Error(`pad '${p.id}' has hole_type 'none' but non-zero drill/slot`);
    }
    if (p.mask_expansion_nm !== null) {
      assertCoord(p.mask_expansion_nm, `pad.${p.id}.mask_expansion_nm`);
    }
    if (p.paste_apertures.length > MAX_PASTE_APERTURES) {
      throw new Error(`pad '${p.id}' paste_apertures exceeds ${MAX_PASTE_APERTURES}`);
    }
    for (const pa of p.paste_apertures) {
      assertRect(pa, `pad.${p.id}.paste_apertures`);
    }
  }

  const aliasKeys = Object.keys(spec.pin_aliases);
  if (aliasKeys.length > MAX_SPEC_PIN_ALIASES) {
    throw new Error(`pin_aliases exceeds ${MAX_SPEC_PIN_ALIASES}`);
  }
  for (const k of aliasKeys) {
    assertStrLen(k, "pin_aliases key");
    for (const target of spec.pin_aliases[k]) {
      assertStrLen(target, "pin_aliases value");
    }
  }

  if (spec.nc_pads.length > MAX_SPEC_PADS) {
    throw new Error("nc_pads exceeds pad limit");
  }
  for (const nc of spec.nc_pads) {
    assertStrLen(nc, "nc_pads");
  }

  if (spec.internal_groups !== undefined) {
    for (const grp of spec.internal_groups) {
      if (!Array.isArray(grp)) {
        throw new Error("internal_groups entry must be an array of pad IDs");
      }
      for (const id of grp) {
        assertStrLen(id, "internal_groups");
      }
    }
  }

  if (spec.silk.length > MAX_SPEC_SILK) {
    throw new Error(`silk count ${spec.silk.length} exceeds ${MAX_SPEC_SILK}`);
  }
  for (const s of spec.silk) {
    if (s.kind === "line") {
      assertCoord(s.a[0], "silk.a[0]");
      assertCoord(s.a[1], "silk.a[1]");
      assertCoord(s.b[0], "silk.b[0]");
      assertCoord(s.b[1], "silk.b[1]");
      assertDim(s.width_nm, "silk.width_nm", false);
    } else if (s.kind === "circle") {
      assertCoord(s.center[0], "silk.center[0]");
      assertCoord(s.center[1], "silk.center[1]");
      assertDim(s.radius_nm, "silk.radius_nm", false);
      assertDim(s.width_nm, "silk.width_nm", true);
    }
  }

  if (spec.thermal_vias.length > MAX_THERMAL_VIAS) {
    throw new Error(`thermal_vias count exceeds ${MAX_THERMAL_VIAS}`);
  }
  for (const tv of spec.thermal_vias) {
    assertCoord(tv.local_pos[0], "thermal_via.local_pos[0]");
    assertCoord(tv.local_pos[1], "thermal_via.local_pos[1]");
    assertDim(tv.drill_nm, "thermal_via.drill_nm", false);
    assertDim(tv.outer_dia_nm, "thermal_via.outer_dia_nm", false);
    if (tv.outer_dia_nm < tv.drill_nm) {
      throw new Error("thermal_via requires 0 < drill_nm <= outer_dia_nm");
    }
    assertStrLen(tv.net, "thermal_via.net");
  }
}

/**
 * Deterministic single-line canonical JSON serializer (sorted object keys, no -0).
 */
export function canonicalJsonStringify(value: unknown): string {
  if (value === null) return "null";
  const t = typeof value;
  if (t === "boolean") return value ? "true" : "false";
  if (t === "number") {
    if (!Number.isFinite(value as number)) {
      throw new Error(`Cannot serialize non-finite number: ${value}`);
    }
    const n = (value as number) === 0 ? 0 : (value as number);
    return JSON.stringify(n);
  }
  if (t === "string") return JSON.stringify(value);
  if (Array.isArray(value)) {
    return "[" + value.map((item) => canonicalJsonStringify(item)).join(",") + "]";
  }
  if (t === "object") {
    const obj = value as Record<string, unknown>;
    const keys = Object.keys(obj)
      .filter((k) => obj[k] !== undefined)
      .sort();
    const parts = keys.map((k) => `${JSON.stringify(k)}:${canonicalJsonStringify(obj[k])}`);
    return "{" + parts.join(",") + "}";
  }
  throw new Error(`Unsupported JSON value type: ${t}`);
}
