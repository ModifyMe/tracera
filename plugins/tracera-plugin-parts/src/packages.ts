/**
 * Parametric IPC-7351B footprint generator for extended packages (`pkg:<name>`)
 * plus shared standard package builders (chip, SOT-23, SOT-223, SOIC/TSSOP, USB-C)
 * used by `basic:` and `kicad_sym:` resolvers.
 *
 * All dimensions are exact integer nanometers (i64), Y-up, CCW rotation in mdeg.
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
  npthHole,
  rectFromCenterSize,
  rectOutlineSilk,
  slotPad,
  smdPad,
  thtPad,
  toInt,
} from "./types.ts";
import { resolveCatalogPackage } from "./ic_catalog.ts";

export const EXTENDED_PACKAGE_NAMES = [
  "0201",
  "smc",
  "sod523",
  "sot89",
  "sot323",
  "d2pak",
  "to220",
  "to92",
  "dip",
  "xtal_2pin",
  "inductor_shielded",
  "electrolytic_smd",
  "electrolytic_radial",
  "microsd",
  "rj45",
  "barrel_jack",
  "esp32_s3_wroom_1",
  // Curated 80/20 catalog (src/ic_catalog.ts): wireless modules, MCUs, power/USB/comms ICs.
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

export type ExtendedPackageName = (typeof EXTENDED_PACKAGE_NAMES)[number];

export interface ChipGeom {
  padW: number;
  padH: number;
  span: number;
  bodyW: number;
  bodyH: number;
  heightNm: number;
  finePitch?: boolean;
}

export const CHIP_GEOMS: Record<string, ChipGeom> = {
  "0201": { padW: 300_000, padH: 340_000, span: 550_000, bodyW: 600_000, bodyH: 300_000, heightNm: 250_000, finePitch: true },
  "0402": { padW: 550_000, padH: 600_000, span: 1_000_000, bodyW: 1_000_000, bodyH: 500_000, heightNm: 550_000 },
  "0603": { padW: 850_000, padH: 950_000, span: 1_600_000, bodyW: 1_600_000, bodyH: 800_000, heightNm: 800_000 },
  "0805": { padW: 1_000_000, padH: 1_400_000, span: 1_950_000, bodyW: 2_000_000, bodyH: 1_250_000, heightNm: 1_250_000 },
  "1206": { padW: 1_150_000, padH: 1_750_000, span: 3_050_000, bodyW: 3_200_000, bodyH: 1_600_000, heightNm: 1_400_000 },
  "1210": { padW: 1_150_000, padH: 2_650_000, span: 3_050_000, bodyW: 3_200_000, bodyH: 2_500_000, heightNm: 1_600_000 },
  "2512": { padW: 1_300_000, padH: 3_200_000, span: 5_900_000, bodyW: 6_300_000, bodyH: 3_200_000, heightNm: 700_000 },
  "sod523": { padW: 500_000, padH: 600_000, span: 1_400_000, bodyW: 1_200_000, bodyH: 800_000, heightNm: 650_000 },
  "sod323": { padW: 700_000, padH: 800_000, span: 2_150_000, bodyW: 1_700_000, bodyH: 1_250_000, heightNm: 1_100_000 },
  "sod123": { padW: 1_000_000, padH: 1_200_000, span: 3_250_000, bodyW: 2_700_000, bodyH: 1_600_000, heightNm: 1_250_000 },
  "sma": { padW: 1_500_000, padH: 1_700_000, span: 4_000_000, bodyW: 4_500_000, bodyH: 2_600_000, heightNm: 2_250_000 },
  "smb": { padW: 1_800_000, padH: 2_200_000, span: 4_300_000, bodyW: 4_500_000, bodyH: 3_600_000, heightNm: 2_440_000 },
  "smc": { padW: 1_800_000, padH: 3_300_000, span: 6_800_000, bodyW: 6_800_000, bodyH: 5_900_000, heightNm: 2_620_000 },
};

/**
 * Shared 2-pin SMD passive/diode/LED builder matching Tracera's `smd_chip` conventions.
 */
export function buildChipSpec(
  kind: "res" | "cap" | "ind" | "led" | "diode",
  pkgKey: string,
  value: string,
  meta?: {
    footprint_name?: string;
    lcsc?: string | null;
    mpn?: string | null;
    voltage_rating_mv?: number | null;
    power_rating_mw?: number | null;
    height_nm?: number | null;
  }
): ComponentSpec {
  const norm = pkgKey.toLowerCase().replace(/[^a-z0-9]/g, "");
  const g = CHIP_GEOMS[norm];
  if (!g) {
    throw new Error(`unknown 2-pin SMD chip package '${pkgKey}'`);
  }
  const hx = Math.floor(g.span / 2);
  const p1 = smdPad("1", -hx, 0, g.padW, g.padH, { fine_pitch: Boolean(g.finePitch) });
  const p2 = smdPad("2", hx, 0, g.padW, g.padH, { fine_pitch: Boolean(g.finePitch) });
  const body = rectFromCenterSize(0, 0, g.bodyW, g.bodyH);

  const silkY = Math.max(Math.floor(g.padH / 2), Math.floor(g.bodyH / 2)) + 285_000;
  const silkX = Math.floor((g.span - g.padW) / 2) - 100_000;
  const silk: SilkPrimitive[] = [];
  if (silkX > 100_000) {
    silk.push({ kind: "line", a: [-silkX, silkY], b: [silkX, silkY], width_nm: SILK_W_NM });
    silk.push({ kind: "line", a: [-silkX, -silkY], b: [silkX, -silkY], width_nm: SILK_W_NM });
  }
  const isDiode = kind === "led" || kind === "diode";
  const barX = hx + Math.floor(g.padW / 2) + 300_000;
  if (isDiode) {
    silk.push({ kind: "line", a: [barX, -silkY], b: [barX, silkY], width_nm: SILK_W_NM });
  }

  const pads = [p1, p2];
  const courtyard = computeCourtyard(pads, body);
  courtyard[1] = Math.min(courtyard[1], -silkY - Math.floor(SILK_W_NM / 2));
  courtyard[3] = Math.max(courtyard[3], silkY + Math.floor(SILK_W_NM / 2));
  if (isDiode) {
    courtyard[2] = Math.max(courtyard[2], barX + Math.floor(SILK_W_NM / 2));
  }

  const pin_aliases: Record<string, string[]> = {};
  if (isDiode) {
    pin_aliases["A"] = ["1"];
    pin_aliases["K"] = ["2"];
  } else if (kind === "cap") {
    pin_aliases["P"] = ["1"];
    pin_aliases["N"] = ["2"];
  }

  const fpDefault = `${kind.toUpperCase()}_${pkgKey.toUpperCase()}`;
  return makeComponentSpec({
    footprint_name: meta?.footprint_name ?? fpDefault,
    value,
    lcsc: meta?.lcsc ?? null,
    mpn: meta?.mpn ?? null,
    voltage_rating_mv: meta?.voltage_rating_mv ?? null,
    power_rating_mw: meta?.power_rating_mw ?? null,
    height_nm: meta?.height_nm ?? g.heightNm,
    mount_type: "smd",
    body,
    courtyard,
    pads,
    pin_aliases,
    silk,
  });
}

export function buildSot23Spec(
  pins: 3 | 5 | 6,
  meta?: {
    footprint_name?: string;
    value?: string;
    lcsc?: string | null;
    mpn?: string | null;
    height_nm?: number;
    pin_aliases?: Record<string, string[]>;
    pin_types?: Record<string, PinType>;
    internal_groups?: string[][];
  }
): ComponentSpec {
  const pitch = 950_000;
  const padW = 600_000;
  const padH = 1_100_000;
  const rowY = 1_100_000;
  const body = rectFromCenterSize(0, 0, 2_900_000, 1_600_000);
  const pt = (id: string): PinType => meta?.pin_types?.[id] ?? "passive";

  const pads: PadSpec[] = [];
  if (pins === 3) {
    pads.push(smdPad("1", -pitch, -rowY, padW, padH, { pin_type: pt("1") }));
    pads.push(smdPad("2", pitch, -rowY, padW, padH, { pin_type: pt("2") }));
    pads.push(smdPad("3", 0, rowY, padW, padH, { pin_type: pt("3") }));
  } else if (pins === 5) {
    pads.push(smdPad("1", -pitch, -rowY, padW, padH, { pin_type: pt("1") }));
    pads.push(smdPad("2", 0, -rowY, padW, padH, { pin_type: pt("2") }));
    pads.push(smdPad("3", pitch, -rowY, padW, padH, { pin_type: pt("3") }));
    pads.push(smdPad("4", pitch, rowY, padW, padH, { pin_type: pt("4") }));
    pads.push(smdPad("5", -pitch, rowY, padW, padH, { pin_type: pt("5") }));
  } else {
    pads.push(smdPad("1", -pitch, -rowY, padW, padH, { pin_type: pt("1") }));
    pads.push(smdPad("2", 0, -rowY, padW, padH, { pin_type: pt("2") }));
    pads.push(smdPad("3", pitch, -rowY, padW, padH, { pin_type: pt("3") }));
    pads.push(smdPad("4", pitch, rowY, padW, padH, { pin_type: pt("4") }));
    pads.push(smdPad("5", 0, rowY, padW, padH, { pin_type: pt("5") }));
    pads.push(smdPad("6", -pitch, rowY, padW, padH, { pin_type: pt("6") }));
  }

  const pin1X = -pitch - 735_000;
  const pin1R = 150_000;
  const silk: SilkPrimitive[] = [
    { kind: "circle", center: [pin1X, -rowY], radius_nm: pin1R, width_nm: SILK_W_NM, filled: true },
    { kind: "line", a: [-1_540_000, -465_000], b: [-1_540_000, 465_000], width_nm: SILK_W_NM },
    { kind: "line", a: [1_540_000, -465_000], b: [1_540_000, 465_000], width_nm: SILK_W_NM },
  ];
  const courtyard = computeCourtyard(pads, body);
  courtyard[0] = Math.min(courtyard[0], pin1X - pin1R);

  return makeComponentSpec({
    footprint_name: meta?.footprint_name ?? `SOT-23-${pins}`,
    value: meta?.value ?? "",
    lcsc: meta?.lcsc ?? null,
    mpn: meta?.mpn ?? null,
    height_nm: meta?.height_nm ?? 1_150_000,
    mount_type: "smd",
    body,
    courtyard,
    pads,
    pin_aliases: meta?.pin_aliases ?? {},
    internal_groups: meta?.internal_groups,
    silk,
  });
}

export function buildSot223Spec(meta?: {
  footprint_name?: string;
  value?: string;
  lcsc?: string | null;
  mpn?: string | null;
  height_nm?: number;
  pin_aliases?: Record<string, string[]>;
  pin_types?: Record<string, PinType>;
  internal_groups?: string[][];
}): ComponentSpec {
  const pitch = 2_300_000;
  const body = rectFromCenterSize(0, 0, 6_500_000, 3_500_000);
  const pt = (id: string): PinType => meta?.pin_types?.[id] ?? "passive";
  const pads: PadSpec[] = [
    smdPad("1", -pitch, -3_150_000, 1_100_000, 1_600_000, { pin_type: pt("1") }),
    smdPad("2", 0, -3_150_000, 1_100_000, 1_600_000, { pin_type: pt("2") }),
    smdPad("3", pitch, -3_150_000, 1_100_000, 1_600_000, { pin_type: pt("3") }),
    smdPad("4", 0, 3_150_000, 3_300_000, 1_600_000, { pin_type: pt("4") }),
  ];
  const silk: SilkPrimitive[] = [
    ...rectOutlineSilk(rectFromCenterSize(0, 0, 6_700_000, 3_700_000)),
    { kind: "circle", center: [-pitch - 1_050_000, -3_150_000], radius_nm: 200_000, width_nm: SILK_W_NM, filled: true },
  ];
  return makeComponentSpec({
    footprint_name: meta?.footprint_name ?? "SOT-223",
    value: meta?.value ?? "",
    lcsc: meta?.lcsc ?? null,
    mpn: meta?.mpn ?? null,
    height_nm: meta?.height_nm ?? 1_800_000,
    mount_type: "smd",
    body,
    pads,
    pin_aliases: meta?.pin_aliases ?? {},
    internal_groups: meta?.internal_groups,
    silk,
  });
}

export function buildGullwingSpec(
  family: string,
  pins: number,
  pitchNm: number,
  bodyWNm: number,
  meta?: {
    footprint_name?: string;
    value?: string;
    lcsc?: string | null;
    mpn?: string | null;
    height_nm?: number;
    pin_aliases?: Record<string, string[]>;
    pin_types?: Record<string, PinType>;
    nc_pads?: string[];
  }
): ComponentSpec {
  if (pins < 4 || pins % 2 !== 0 || pins > 128) {
    throw new Error(`${family} pin count must be even in 4..=128 (got ${pins})`);
  }
  const half = pins / 2;
  const fine = pitchNm < 800_000;
  const padH = Math.max(240_000, Math.min(650_000, toInt(pitchNm * 0.52)));
  const padW = fine ? 1_350_000 : 1_550_000;
  const padX = Math.floor(bodyWNm / 2) + 750_000;
  const bodyH = (half - 1) * pitchNm + pitchNm + 400_000;
  const body = rectFromCenterSize(0, 0, bodyWNm, bodyH);
  const yTop = Math.floor(((half - 1) * pitchNm) / 2);
  const pt = (id: string): PinType => meta?.pin_types?.[id] ?? "passive";

  const pads: PadSpec[] = [];
  for (let i = 0; i < half; i++) {
    const id = String(i + 1);
    const y = yTop - i * pitchNm;
    pads.push(smdPad(id, -padX, y, padW, padH, { fine_pitch: fine, pin_type: pt(id) }));
  }
  for (let i = 0; i < half; i++) {
    const id = String(half + i + 1);
    const y = -yTop + i * pitchNm;
    pads.push(smdPad(id, padX, y, padW, padH, { fine_pitch: fine, pin_type: pt(id) }));
  }

  const hw = Math.floor(bodyWNm / 2);
  const hh = Math.floor(bodyH / 2);
  const silk: SilkPrimitive[] = [
    { kind: "line", a: [-hw, hh], b: [hw, hh], width_nm: SILK_W_NM },
    { kind: "line", a: [-hw, -hh], b: [hw, -hh], width_nm: SILK_W_NM },
    { kind: "circle", center: [-padX - Math.floor(padW / 2) - 450_000, yTop], radius_nm: 175_000, width_nm: SILK_W_NM, filled: true },
  ];

  const courtyard = computeCourtyard(pads, body);
  courtyard[0] = Math.min(courtyard[0], -padX - Math.floor(padW / 2) - 650_000);

  return makeComponentSpec({
    footprint_name: meta?.footprint_name ?? `${family}-${pins}`,
    value: meta?.value ?? "",
    lcsc: meta?.lcsc ?? null,
    mpn: meta?.mpn ?? null,
    height_nm: meta?.height_nm ?? (fine ? 1_200_000 : 1_750_000),
    mount_type: "smd",
    body,
    courtyard,
    pads,
    pin_aliases: meta?.pin_aliases ?? {},
    nc_pads: meta?.nc_pads ?? [],
    silk,
  });
}

export function buildUsbc16pSpec(): ComponentSpec {
  // Exact KiCad USB_C_Receptacle_HRO_TYPE-C-31-M-12 geometry (mouth pointing -Y, PCB-edge datum y = 0)
  const padY = 6_300_000;
  const padH = 1_150_000;
  const pads: PadSpec[] = [
    smdPad("A1B12", -3_200_000, padY, 600_000, padH, { radius_nm: 60_000, pin_type: "pwr_out", thermal_relief: false }),
    smdPad("A4B9", -2_400_000, padY, 550_000, padH, { radius_nm: 60_000, pin_type: "pwr_out", thermal_relief: false }),
    smdPad("B8", -1_750_000, padY, 280_000, padH, { radius_nm: 60_000, fine_pitch: true, pin_type: "bidir" }),
    smdPad("A5", -1_250_000, padY, 280_000, padH, { radius_nm: 60_000, fine_pitch: true, pin_type: "bidir" }),
    smdPad("B7", -750_000, padY, 280_000, padH, { radius_nm: 60_000, fine_pitch: true, pin_type: "bidir" }),
    smdPad("A6", -250_000, padY, 280_000, padH, { radius_nm: 60_000, fine_pitch: true, pin_type: "bidir" }),
    smdPad("A7", 250_000, padY, 280_000, padH, { radius_nm: 60_000, fine_pitch: true, pin_type: "bidir" }),
    smdPad("B6", 750_000, padY, 280_000, padH, { radius_nm: 60_000, fine_pitch: true, pin_type: "bidir" }),
    smdPad("A8", 1_250_000, padY, 280_000, padH, { radius_nm: 60_000, fine_pitch: true, pin_type: "bidir" }),
    smdPad("B5", 1_750_000, padY, 280_000, padH, { radius_nm: 60_000, fine_pitch: true, pin_type: "bidir" }),
    smdPad("B4A9", 2_400_000, padY, 550_000, padH, { radius_nm: 60_000, pin_type: "pwr_out", thermal_relief: false }),
    smdPad("B1A12", 3_200_000, padY, 600_000, padH, { radius_nm: 60_000, pin_type: "pwr_out", thermal_relief: false }),
    slotPad("SH1", -4_320_000, padY - 5_095_000, 1_000_000, 1_600_000, 600_000, 1_200_000),
    slotPad("SH2", 4_320_000, padY - 5_095_000, 1_000_000, 1_600_000, 600_000, 1_200_000),
    slotPad("SH3", -4_320_000, padY - 915_000, 1_000_000, 2_100_000, 600_000, 1_700_000),
    slotPad("SH4", 4_320_000, padY - 915_000, 1_000_000, 2_100_000, 600_000, 1_700_000),
    npthHole("PEG1", -2_890_000, padY - 1_445_000, 650_000),
    npthHole("PEG2", 2_890_000, padY - 1_445_000, 650_000),
  ];

  const body: RectNm = [-4_470_000, -700_000, 4_470_000, 6_650_000];
  const courtyard: RectNm = [-5_150_000, -1_000_000, 5_150_000, 7_150_000];
  const silk: SilkPrimitive[] = [
    { kind: "line", a: [-3_800_000, 2_500_000], b: [-3_800_000, 3_800_000], width_nm: SILK_W_NM },
    { kind: "line", a: [3_800_000, 2_500_000], b: [3_800_000, 3_800_000], width_nm: SILK_W_NM },
  ];

  return makeComponentSpec({
    footprint_name: "USB_C_Receptacle_HRO_TYPE-C-31-M-12",
    value: "USB-C-16P",
    lcsc: "C165948",
    mpn: "TYPE-C-31-M-12",
    mount_type: "smd",
    allow_edge_overhang: true,
    cpl_rot_offset_mdeg: 180_000,
    cpl_xy_offset_nm: [0, 3_000_000],
    height_nm: 3_260_000,
    body,
    courtyard,
    pads,
    pin_aliases: {
      GND: ["A1B12", "B1A12"],
      VBUS: ["A4B9", "B4A9"],
      DP: ["A6", "B6"],
      DN: ["A7", "B7"],
      DM: ["A7", "B7"],
      CC1: ["A5"],
      CC2: ["B5"],
      SBU1: ["A8"],
      SBU2: ["B8"],
      SHIELD: ["SH1", "SH2", "SH3", "SH4"],
    },
    nc_pads: ["PEG1", "PEG2"],
    internal_groups: [
      ["A1B12", "B1A12"],
      ["A4B9", "B4A9"],
      ["SH1", "SH2", "SH3", "SH4"],
    ],
    silk,
  });
}

// ---------------------------------------------------------------------------
// Extended 16 IPC-7351B Packages (`pkg:<name>[:<variant>]`)
// ---------------------------------------------------------------------------

export function buildSot89Spec(value = "SOT-89"): ComponentSpec {
  const pitch = 1_500_000;
  const body = rectFromCenterSize(0, 0, 4_500_000, 2_500_000);
  const pads: PadSpec[] = [
    smdPad("1", -pitch, -1_950_000, 580_000, 1_300_000),
    smdPad("2", 0, -1_950_000, 640_000, 1_300_000),
    smdPad("3", pitch, -1_950_000, 580_000, 1_300_000),
    smdPad("4", 0, 1_650_000, 1_900_000, 1_800_000),
  ];
  const silk: SilkPrimitive[] = [
    // Side body rails clear of pads 1..3 (-Y) and tab pad 4 (+Y) by >= 0.25 mm from mask edge
    { kind: "line", a: [-2_350_000, -1_050_000], b: [-2_350_000, 1_350_000], width_nm: SILK_W_NM },
    { kind: "line", a: [2_350_000, -1_050_000], b: [2_350_000, 1_350_000], width_nm: SILK_W_NM },
    // Top shoulders split clear of tab pad 4 (mask x in [-1.00, +1.00] mm)
    { kind: "line", a: [-2_350_000, 1_350_000], b: [-1_350_000, 1_350_000], width_nm: SILK_W_NM },
    { kind: "line", a: [1_350_000, 1_350_000], b: [2_350_000, 1_350_000], width_nm: SILK_W_NM },
    { kind: "circle", center: [-pitch - 750_000, -1_950_000], radius_nm: 175_000, width_nm: SILK_W_NM, filled: true },
  ];
  return makeComponentSpec({
    footprint_name: "SOT-89-3",
    value,
    height_nm: 1_500_000,
    mount_type: "smd",
    body,
    pads,
    pin_aliases: { TAB: ["4"] },
    silk,
  });
}

export function buildSot323Spec(value = "SOT-323"): ComponentSpec {
  const pitch = 650_000;
  const rowY = 875_000;
  const body = rectFromCenterSize(0, 0, 2_100_000, 1_250_000);
  const pads: PadSpec[] = [
    smdPad("1", -pitch, -rowY, 500_000, 850_000, { fine_pitch: true }),
    smdPad("2", pitch, -rowY, 500_000, 850_000, { fine_pitch: true }),
    smdPad("3", 0, rowY, 500_000, 850_000, { fine_pitch: true }),
  ];
  const silk: SilkPrimitive[] = [
    { kind: "circle", center: [-pitch - 600_000, -rowY], radius_nm: 140_000, width_nm: SILK_W_NM, filled: true },
    { kind: "line", a: [-1_150_000, -350_000], b: [-1_150_000, 350_000], width_nm: SILK_W_NM },
    { kind: "line", a: [1_150_000, -350_000], b: [1_150_000, 350_000], width_nm: SILK_W_NM },
  ];
  const courtyard = computeCourtyard(pads, body);
  courtyard[0] = Math.min(courtyard[0], -pitch - 800_000);
  return makeComponentSpec({
    footprint_name: "SOT-323_SC-70",
    value,
    height_nm: 1_000_000,
    mount_type: "smd",
    body,
    courtyard,
    pads,
    silk,
  });
}

export function buildD2pakSpec(value = "D2PAK"): ComponentSpec {
  const body: RectNm = [-5_080_000, -3_200_000, 5_080_000, 6_000_000];
  // 2x2 segmented paste apertures (~65% area) on large thermal tab pad 2
  const tabPaste: RectNm[] = [
    [-4_400_000, 350_000, -350_000, 3_600_000],
    [350_000, 350_000, 4_400_000, 3_600_000],
    [-4_400_000, -3_600_000, -350_000, -350_000],
    [350_000, -3_600_000, 4_400_000, -350_000],
  ];
  const pads: PadSpec[] = [
    smdPad("1", -2_540_000, -6_200_000, 1_600_000, 3_500_000),
    smdPad("2", 0, 1_800_000, 10_600_000, 8_800_000, { paste_apertures: tabPaste, thermal_relief: false }),
    smdPad("3", 2_540_000, -6_200_000, 1_600_000, 3_500_000),
  ];
  const silk: SilkPrimitive[] = [
    { kind: "line", a: [-5_400_000, -3_200_000], b: [-5_400_000, -4_800_000], width_nm: SILK_W_NM },
    { kind: "line", a: [5_400_000, -3_200_000], b: [5_400_000, -4_800_000], width_nm: SILK_W_NM },
    { kind: "circle", center: [-4_000_000, -6_200_000], radius_nm: 250_000, width_nm: SILK_W_NM, filled: true },
  ];
  return makeComponentSpec({
    footprint_name: "TO-263-2_D2PAK",
    value,
    height_nm: 4_500_000,
    mount_type: "smd",
    body,
    pads,
    pin_aliases: { TAB: ["2"] },
    silk,
  });
}

export function buildTo220Spec(value = "TO-220"): ComponentSpec {
  const pitch = 2_540_000;
  const body: RectNm = [-5_100_000, -1_300_000, 5_100_000, 3_300_000];
  const pads: PadSpec[] = [
    thtPad("1", -pitch, 0, 1_800_000, 1_000_000, { square: true }),
    thtPad("2", 0, 0, 1_800_000, 1_000_000),
    thtPad("3", pitch, 0, 1_800_000, 1_000_000),
  ];
  const silk: SilkPrimitive[] = [
    ...rectOutlineSilk(body),
    // Heatsink metal tab indicator bar along +Y edge
    { kind: "line", a: [-5_100_000, 2_000_000], b: [5_100_000, 2_000_000], width_nm: 250_000 },
    { kind: "circle", center: [-pitch, -1_750_000], radius_nm: 200_000, width_nm: SILK_W_NM, filled: true },
  ];
  return makeComponentSpec({
    footprint_name: "TO-220-3_Vertical",
    value,
    height_nm: 19_500_000,
    mount_type: "tht",
    body,
    pads,
    silk,
  });
}

export function buildTo92Spec(variant?: string, value = "TO-92"): ComponentSpec {
  const wide = variant?.toLowerCase() === "wide";
  const pitch = wide ? 2_540_000 : 1_270_000;
  // 1.00 mm OD / 0.60 mm drill gives 0.20 mm annular ring (>= 0.15 mm),
  // 0.27 mm pad-to-pad clearance (>= 0.15 mm), and 0.17 mm solder mask dam (>= 0.10 mm) at 1.27 mm pitch.
  const padOd = wide ? 1_200_000 : 1_000_000;
  const padDrill = wide ? 650_000 : 600_000;
  const bx = wide ? 3_600_000 : 2_400_000;
  const byMid = wide ? 1_250_000 : 600_000;
  const byTop = wide ? 2_600_000 : 2_300_000;
  const body: RectNm = [-bx, -1_500_000, bx, byTop];
  const pads: PadSpec[] = [
    thtPad("1", -pitch, 0, padOd, padDrill, { square: true }),
    thtPad("2", 0, wide ? 1_270_000 : 0, padOd, padDrill),
    thtPad("3", pitch, 0, padOd, padDrill),
  ];
  const silk: SilkPrimitive[] = [
    // Flat face on -Y, rounded back approximated by 5 segments on +Y
    { kind: "line", a: [-bx, -1_500_000], b: [bx, -1_500_000], width_nm: SILK_W_NM },
    { kind: "line", a: [-bx, -1_500_000], b: [-bx, byMid], width_nm: SILK_W_NM },
    { kind: "line", a: [-bx, byMid], b: [-1_400_000, byTop], width_nm: SILK_W_NM },
    { kind: "line", a: [-1_400_000, byTop], b: [1_400_000, byTop], width_nm: SILK_W_NM },
    { kind: "line", a: [1_400_000, byTop], b: [bx, byMid], width_nm: SILK_W_NM },
    { kind: "line", a: [bx, byMid], b: [bx, -1_500_000], width_nm: SILK_W_NM },
  ];
  return makeComponentSpec({
    footprint_name: wide ? "TO-92_Inline_Wide" : "TO-92_Inline",
    value,
    height_nm: 4_800_000,
    mount_type: "tht",
    body,
    pads,
    silk,
  });
}

export function buildDipSpec(
  pins = 8,
  wide = false,
  meta?: {
    footprint_name?: string;
    value?: string;
    lcsc?: string | null;
    mpn?: string | null;
    pin_aliases?: Record<string, string[]>;
    pin_types?: Record<string, PinType>;
    nc_pads?: string[];
  }
): ComponentSpec {
  if (pins < 4 || pins % 2 !== 0 || pins > 64) {
    throw new Error(`DIP pin count must be even in 4..=64 (got ${pins})`);
  }
  const pitch = 2_540_000;
  const rowSpan = wide || pins >= 32 ? 15_240_000 : 7_620_000;
  const rowHalf = Math.floor(rowSpan / 2);
  const half = pins / 2;
  const yTop = Math.floor(((half - 1) * pitch) / 2);
  const pt = (id: string): PinType => meta?.pin_types?.[id] ?? "passive";

  const pads: PadSpec[] = [];
  for (let i = 0; i < half; i++) {
    const id = String(i + 1);
    const y = yTop - i * pitch;
    pads.push(thtPad(id, -rowHalf, y, 1_600_000, 850_000, { square: i === 0, pin_type: pt(id) }));
  }
  for (let i = 0; i < half; i++) {
    const id = String(half + i + 1);
    const y = -yTop + i * pitch;
    pads.push(thtPad(id, rowHalf, y, 1_600_000, 850_000, { pin_type: pt(id) }));
  }

  const bodyW = rowSpan - 1_200_000;
  const bodyH = half * pitch;
  const body = rectFromCenterSize(0, 0, bodyW, bodyH);
  // Inset silkscreen outline inside pad inner mask edge (rowHalf - 850_000) by >= 0.225 mm
  const silkHw = rowHalf - 1_150_000;
  const hh = Math.floor(bodyH / 2);
  const silkRect: RectNm = [-silkHw, -hh, silkHw, hh];
  const silk: SilkPrimitive[] = [
    ...rectOutlineSilk(silkRect),
    // Pin 1 notch on top edge (+Y)
    { kind: "line", a: [-800_000, hh], b: [0, hh - 700_000], width_nm: SILK_W_NM },
    { kind: "line", a: [0, hh - 700_000], b: [800_000, hh], width_nm: SILK_W_NM },
    { kind: "circle", center: [-rowHalf - 1_300_000, yTop], radius_nm: 200_000, width_nm: SILK_W_NM, filled: true },
  ];
  const courtyard = computeCourtyard(pads, body);
  courtyard[0] = Math.min(courtyard[0], -rowHalf - 1_650_000);

  return makeComponentSpec({
    footprint_name:
      meta?.footprint_name ??
      `DIP-${pins}_W${rowSpan === 15_240_000 ? "15.24" : "7.62"}mm`,
    value: meta?.value ?? `DIP-${pins}`,
    lcsc: meta?.lcsc ?? null,
    mpn: meta?.mpn ?? null,
    height_nm: 4_500_000,
    mount_type: "tht",
    body,
    courtyard,
    pads,
    pin_aliases: meta?.pin_aliases ?? {},
    nc_pads: meta?.nc_pads ?? [],
    silk,
  });
}

export function buildXtal2PinSpec(variant = "3225", value = "XTAL"): ComponentSpec {
  const presets: Record<string, { bw: number; bh: number; pw: number; ph: number; span: number; h: number }> = {
    "2016": { bw: 2_000_000, bh: 1_600_000, pw: 850_000, ph: 1_450_000, span: 1_400_000, h: 600_000 },
    "3225": { bw: 3_200_000, bh: 2_500_000, pw: 1_200_000, ph: 2_000_000, span: 2_200_000, h: 800_000 },
    "5032": { bw: 5_000_000, bh: 3_200_000, pw: 1_800_000, ph: 2_400_000, span: 3_600_000, h: 1_000_000 },
  };
  const g = presets[variant] ?? presets["3225"];
  const hx = Math.floor(g.span / 2);
  const body = rectFromCenterSize(0, 0, g.bw, g.bh);
  const pads: PadSpec[] = [
    smdPad("1", -hx, 0, g.pw, g.ph),
    smdPad("2", hx, 0, g.pw, g.ph),
  ];
  const sy = Math.floor(Math.max(g.bh, g.ph) / 2) + 300_000;
  const sx = Math.floor(g.bw / 2);
  const silk: SilkPrimitive[] = [
    { kind: "line", a: [-sx, sy], b: [sx, sy], width_nm: SILK_W_NM },
    { kind: "line", a: [-sx, -sy], b: [sx, -sy], width_nm: SILK_W_NM },
  ];
  const courtyard = computeCourtyard(pads, body);
  courtyard[1] = Math.min(courtyard[1], -sy - 150_000);
  courtyard[3] = Math.max(courtyard[3], sy + 150_000);

  return makeComponentSpec({
    footprint_name: `Crystal_SMD_${variant}_2Pin`,
    value,
    height_nm: g.h,
    mount_type: "smd",
    body,
    courtyard,
    pads,
    silk,
  });
}

export function buildInductorShieldedSpec(variant = "0630", value = "10uH"): ComponentSpec {
  const presets: Record<string, { bw: number; bh: number; pw: number; ph: number; span: number; h: number }> = {
    "0420": { bw: 4_200_000, bh: 4_200_000, pw: 1_400_000, ph: 2_200_000, span: 3_400_000, h: 2_000_000 },
    "0530": { bw: 5_200_000, bh: 5_200_000, pw: 1_600_000, ph: 2_500_000, span: 4_200_000, h: 3_000_000 },
    "0630": { bw: 6_600_000, bh: 6_600_000, pw: 1_900_000, ph: 3_400_000, span: 5_500_000, h: 3_000_000 },
    "1040": { bw: 10_500_000, bh: 10_200_000, pw: 3_000_000, ph: 4_000_000, span: 8_200_000, h: 4_000_000 },
  };
  const g = presets[variant] ?? presets["0630"];
  const hx = Math.floor(g.span / 2);
  const body = rectFromCenterSize(0, 0, g.bw, g.bh);
  const pads: PadSpec[] = [
    smdPad("1", -hx, 0, g.pw, g.ph),
    smdPad("2", hx, 0, g.pw, g.ph),
  ];
  const hw = Math.floor(g.bw / 2) + 150_000;
  const hh = Math.floor(g.bh / 2) + 150_000;
  const silk: SilkPrimitive[] = [
    { kind: "line", a: [-hw, hh], b: [hw, hh], width_nm: SILK_W_NM },
    { kind: "line", a: [-hw, -hh], b: [hw, -hh], width_nm: SILK_W_NM },
  ];
  return makeComponentSpec({
    footprint_name: `Inductor_SMD_Shielded_${variant}`,
    value,
    height_nm: g.h,
    mount_type: "smd",
    body,
    pads,
    silk,
  });
}

export function buildElectrolyticSmdSpec(variant = "6.3x7.7", value = "100uF"): ComponentSpec {
  const presets: Record<string, { b: number; pw: number; ph: number; span: number; h: number }> = {
    "4x5.4": { b: 4_300_000, pw: 2_600_000, ph: 1_600_000, span: 3_600_000, h: 5_400_000 },
    "5x5.4": { b: 5_300_000, pw: 3_000_000, ph: 1_600_000, span: 4_400_000, h: 5_400_000 },
    "6.3x7.7": { b: 6_600_000, pw: 3_300_000, ph: 1_600_000, span: 5_300_000, h: 7_700_000 },
    "8x10.2": { b: 8_300_000, pw: 4_000_000, ph: 2_000_000, span: 7_100_000, h: 10_200_000 },
    "10x10.2": { b: 10_300_000, pw: 4_500_000, ph: 2_200_000, span: 8_900_000, h: 10_200_000 },
  };
  const g = presets[variant] ?? presets["6.3x7.7"];
  const hx = Math.floor(g.span / 2);
  const body = rectFromCenterSize(0, 0, g.b, g.b);
  const pads: PadSpec[] = [
    smdPad("1", -hx, 0, g.pw, g.ph),
    smdPad("2", hx, 0, g.pw, g.ph),
  ];
  const hb = Math.floor(g.b / 2) + 150_000;
  const ch = Math.floor(g.b / 6);
  const silk: SilkPrimitive[] = [
    // Chamfered +X/-X polarity box (chamfers on -X positive side per IPC-7351B)
    { kind: "line", a: [-hb + ch, hb], b: [hb, hb], width_nm: SILK_W_NM },
    { kind: "line", a: [-hb + ch, -hb], b: [hb, -hb], width_nm: SILK_W_NM },
    { kind: "line", a: [-hb + ch, hb], b: [-hb, hb - ch], width_nm: SILK_W_NM },
    { kind: "line", a: [-hb + ch, -hb], b: [-hb, -hb + ch], width_nm: SILK_W_NM },
    // '+' mark near pad 1 (-X)
    { kind: "line", a: [-hx - 300_000, hb + 450_000], b: [-hx + 300_000, hb + 450_000], width_nm: SILK_W_NM },
    { kind: "line", a: [-hx, hb + 150_000], b: [-hx, hb + 750_000], width_nm: SILK_W_NM },
  ];
  const courtyard = computeCourtyard(pads, body);
  courtyard[3] = Math.max(courtyard[3], hb + 900_000);

  return makeComponentSpec({
    footprint_name: `CP_Elec_${variant}`,
    value,
    height_nm: g.h,
    mount_type: "smd",
    body,
    courtyard,
    pads,
    pin_aliases: { P: ["1"], N: ["2"] },
    silk,
  });
}

export function buildElectrolyticRadialSpec(variant = "8x11.5", value = "470uF"): ComponentSpec {
  const presets: Record<string, { dia: number; pitch: number; drill: number; od: number; h: number }> = {
    "5x11": { dia: 5_000_000, pitch: 2_000_000, drill: 700_000, od: 1_400_000, h: 11_000_000 },
    "6.3x11": { dia: 6_300_000, pitch: 2_500_000, drill: 750_000, od: 1_500_000, h: 11_000_000 },
    "8x11.5": { dia: 8_000_000, pitch: 3_500_000, drill: 800_000, od: 1_600_000, h: 11_500_000 },
    "10x16": { dia: 10_000_000, pitch: 5_000_000, drill: 850_000, od: 1_800_000, h: 16_000_000 },
  };
  const g = presets[variant] ?? presets["8x11.5"];
  const hx = Math.floor(g.pitch / 2);
  const rad = Math.floor(g.dia / 2);
  const body = rectFromCenterSize(0, 0, g.dia, g.dia);
  const pads: PadSpec[] = [
    thtPad("1", -hx, 0, g.od, g.drill, { square: true }),
    thtPad("2", hx, 0, g.od, g.drill),
  ];
  const silk: SilkPrimitive[] = [
    { kind: "circle", center: [0, 0], radius_nm: rad + 150_000, width_nm: SILK_W_NM, filled: false },
    // '+' indicator on -X side
    { kind: "line", a: [-hx - 400_000, rad - 800_000], b: [-hx + 200_000, rad - 800_000], width_nm: SILK_W_NM },
    { kind: "line", a: [-hx - 100_000, rad - 1_100_000], b: [-hx - 100_000, rad - 500_000], width_nm: SILK_W_NM },
  ];
  return makeComponentSpec({
    footprint_name: `CP_Radial_D${variant.replace("x", "mm_H")}mm`,
    value,
    height_nm: g.h,
    mount_type: "tht",
    body,
    pads,
    pin_aliases: { P: ["1"], N: ["2"] },
    silk,
  });
}

export function buildMicroSdSpec(value = "MicroSD"): ComponentSpec {
  // Push-Push microSD TF slot (mouth faces SOUTH -Y, PCB edge datum at y = 0)
  const pitch = 1_100_000;
  const startX = -3_850_000; // 8 pins centered around x = 0
  const padY = 12_900_000;
  const pads: PadSpec[] = [];
  for (let i = 0; i < 8; i++) {
    pads.push(smdPad(String(i + 1), startX + i * pitch, padY, 700_000, 1_500_000, { pin_type: "bidir" }));
  }
  // Card detect switch pad 9
  pads.push(smdPad("9", 5_400_000, padY, 800_000, 1_500_000, { pin_type: "bidir" }));
  // 4 metal shell hold-down SMD tabs
  pads.push(smdPad("SH1", -6_900_000, 1_800_000, 1_400_000, 2_000_000, { thermal_relief: false }));
  pads.push(smdPad("SH2", 6_900_000, 1_800_000, 1_400_000, 2_000_000, { thermal_relief: false }));
  pads.push(smdPad("SH3", -6_900_000, 13_200_000, 1_400_000, 2_000_000, { thermal_relief: false }));
  pads.push(smdPad("SH4", 6_900_000, 13_200_000, 1_400_000, 2_000_000, { thermal_relief: false }));

  const body: RectNm = [-7_000_000, 0, 7_000_000, 15_000_000];
  const silk: SilkPrimitive[] = [
    { kind: "line", a: [-7_100_000, 3_200_000], b: [-7_100_000, 11_800_000], width_nm: SILK_W_NM },
    { kind: "line", a: [7_100_000, 3_200_000], b: [7_100_000, 11_800_000], width_nm: SILK_W_NM },
    { kind: "line", a: [-5_500_000, 15_100_000], b: [5_500_000, 15_100_000], width_nm: SILK_W_NM },
  ];

  return makeComponentSpec({
    footprint_name: "MicroSD_PushPush_TF",
    value,
    height_nm: 1_850_000,
    mount_type: "smd",
    allow_edge_overhang: true,
    body,
    pads,
    pin_aliases: {
      DAT2: ["1"],
      CS: ["2"],
      CD_DAT3: ["2"],
      MOSI: ["3"],
      CMD: ["3"],
      VDD: ["4"],
      SCK: ["5"],
      CLK: ["5"],
      GND: ["6"],
      VSS: ["6"],
      MISO: ["7"],
      DAT0: ["7"],
      DAT1: ["8"],
      CD: ["9"],
      SHIELD: ["SH1", "SH2", "SH3", "SH4"],
    },
    silk,
  });
}

export function buildRj45Spec(value = "RJ45"): ComponentSpec {
  // 8P8C modular Ethernet jack, mouth faces SOUTH (-Y), edge datum at y = 0
  const pitch = 1_270_000;
  const startX = -4_445_000; // -3.5 * 1.27 mm
  const pads: PadSpec[] = [];
  for (let i = 0; i < 8; i++) {
    const id = String(i + 1);
    const x = startX + i * pitch;
    const y = i % 2 === 0 ? 11_430_000 : 13_970_000;
    pads.push(thtPad(id, x, y, 1_450_000, 900_000, { square: i === 0, pin_type: "bidir" }));
  }
  // Shield PTH pins
  pads.push(thtPad("SH1", -7_870_000, 11_430_000, 2_400_000, 1_600_000, { thermal_relief: false }));
  pads.push(thtPad("SH2", 7_870_000, 11_430_000, 2_400_000, 1_600_000, { thermal_relief: false }));
  // Plastic alignment NPTH pegs
  pads.push(npthHole("PEG1", -5_715_000, 6_350_000, 3_250_000));
  pads.push(npthHole("PEG2", 5_715_000, 6_350_000, 3_250_000));

  const body: RectNm = [-8_000_000, 0, 8_000_000, 15_800_000];
  // Split left/right silkscreen edges around SH1/SH2 shield pads (y = 11.43 +/- 1.25 mm mask)
  const silk: SilkPrimitive[] = [
    { kind: "line", a: [-8_000_000, 0], b: [8_000_000, 0], width_nm: SILK_W_NM },
    { kind: "line", a: [-8_000_000, 15_800_000], b: [8_000_000, 15_800_000], width_nm: SILK_W_NM },
    { kind: "line", a: [-8_000_000, 0], b: [-8_000_000, 9_800_000], width_nm: SILK_W_NM },
    { kind: "line", a: [-8_000_000, 13_050_000], b: [-8_000_000, 15_800_000], width_nm: SILK_W_NM },
    { kind: "line", a: [8_000_000, 0], b: [8_000_000, 9_800_000], width_nm: SILK_W_NM },
    { kind: "line", a: [8_000_000, 13_050_000], b: [8_000_000, 15_800_000], width_nm: SILK_W_NM },
  ];

  return makeComponentSpec({
    footprint_name: "RJ45_8P8C_Shielded_THT",
    value,
    height_nm: 13_500_000,
    mount_type: "tht",
    allow_edge_overhang: true,
    body,
    pads,
    pin_aliases: {
      SHIELD: ["SH1", "SH2"],
    },
    nc_pads: ["PEG1", "PEG2"],
    silk,
  });
}

export function buildBarrelJackSpec(value = "DC-005_5.5x2.1mm"): ComponentSpec {
  // Standard DC-005 5.5x2.1mm barrel jack; mouth faces SOUTH (-Y), edge datum at y = 0
  const pads: PadSpec[] = [
    // Center positive pin (rear)
    slotPad("1", 0, 13_700_000, 2_200_000, 4_200_000, 1_000_000, 3_000_000, { pin_type: "pwr_out" }),
    // Outer sleeve GND pin (front)
    slotPad("2", 0, 7_700_000, 2_200_000, 4_200_000, 1_000_000, 3_000_000, { pin_type: "pwr_out" }),
    // Shunt / switched sleeve pin (side)
    slotPad("3", -4_700_000, 10_700_000, 4_200_000, 2_200_000, 3_000_000, 1_000_000, { pin_type: "passive" }),
  ];
  const body: RectNm = [-4_500_000, 0, 4_500_000, 14_400_000];
  // Split top edge around Pad 1 (mask x in [-1.15, +1.15] mm) and left edge around Pad 3 (mask y in [9.55, 11.85] mm)
  const silk: SilkPrimitive[] = [
    { kind: "line", a: [-4_500_000, 0], b: [4_500_000, 0], width_nm: SILK_W_NM },
    { kind: "line", a: [4_500_000, 0], b: [4_500_000, 14_400_000], width_nm: SILK_W_NM },
    { kind: "line", a: [-4_500_000, 14_400_000], b: [-1_500_000, 14_400_000], width_nm: SILK_W_NM },
    { kind: "line", a: [1_500_000, 14_400_000], b: [4_500_000, 14_400_000], width_nm: SILK_W_NM },
    { kind: "line", a: [-4_500_000, 0], b: [-4_500_000, 9_200_000], width_nm: SILK_W_NM },
    { kind: "line", a: [-4_500_000, 12_200_000], b: [-4_500_000, 14_400_000], width_nm: SILK_W_NM },
  ];

  return makeComponentSpec({
    footprint_name: "BarrelJack_DC005_5.5x2.1mm",
    value,
    height_nm: 11_000_000,
    mount_type: "tht",
    allow_edge_overhang: true,
    body,
    pads,
    pin_aliases: {
      VIN: ["1"],
      POS: ["1"],
      GND: ["2"],
      SHUNT: ["3"],
    },
    silk,
  });
}

/**
 * Espressif ESP32-S3-WROOM-1 / N8R8 (LCSC C2913201) / N16R8 (LCSC C2913202) 41-pad 18.0 x 25.5 mm
 * castellated Wi-Fi/BLE module (verified against Espressif datasheet & EasyEDA C2913201).
 * - Top 7.0 mm (+5.75..+12.75 mm) is the pad-free PCB antenna section (place near board edge!).
 * - Left column (1..14, top->bottom), bottom row (15..26, left->right), right column (27..40, bottom->top)
 *   at 1.27 mm pitch; pin 27 (`IO0`/`BOOT`) is the bottom-most pad on the right column.
 * - Pad 41 = off-center (-1.50, -2.47 mm) 3.7 x 3.7 mm thermal ground EPAD (3x3 0.9 mm paste grid @ 1.4 mm);
 *   `GND` alias maps to `["1", "40", "41"]`.
 * - `voltage_rating_mv: 3_600` (3.6 V abs-max VDD) triggers circuit_lint if hooked to 5V/24V.
 */
export function buildEsp32S3Wroom1Spec(
  value = "ESP32-S3-WROOM-1-N8R8",
  lcsc = "C2913201",
  mpn = "ESP32-S3-WROOM-1-N8R8"
): ComponentSpec {
  const pitch = 1_270_000;
  const sideX = 8_750_000; // 1.50 mm pad extending 0.50 mm past +/-9.00 mm body edge (inner edge +/-8.00 mm)
  const sidePadW = 1_500_000;
  const sidePadH = 900_000;
  const yTopPin = 5_250_000; // 7.50 mm below top antenna edge (+12.75 mm); pin 14/27 at -11.26 mm

  const botY = -12_500_000; // 1.50 mm pad extending 0.50 mm past -12.75 mm bottom edge (inner edge -11.75 mm)
  const botPadW = 900_000;
  const botPadH = 1_500_000;

  const pads: PadSpec[] = [];

  // Left column: Pins 1..14 (top to bottom)
  for (let i = 0; i < 14; i++) {
    const id = String(i + 1);
    const y = yTopPin - i * pitch;
    const pt: PinType =
      id === "1" || id === "2" ? "pwr_in" : id === "3" ? "in" : "bidir";
    pads.push(smdPad(id, -sideX, y, sidePadW, sidePadH, { pin_type: pt }));
  }

  // Bottom row: Pins 15..26 (left to right, 12 pins centered at x=0: +/-6.985 mm)
  for (let i = 0; i < 12; i++) {
    const id = String(15 + i);
    const x = Math.round((i - 5.5) * pitch);
    pads.push(smdPad(id, x, botY, botPadW, botPadH, { pin_type: "bidir" }));
  }

  // Right column: Pins 27..40 (bottom to top, 14 pins mirroring 1..14; pin 27 = IO0/BOOT)
  for (let i = 0; i < 14; i++) {
    const id = String(27 + i);
    const y = yTopPin - (13 - i) * pitch;
    const pt: PinType = id === "40" ? "pwr_in" : "bidir";
    pads.push(smdPad(id, sideX, y, sidePadW, sidePadH, { pin_type: pt }));
  }

  // Off-center exposed thermal ground pad 41 (3.7 x 3.7 mm @ (-1.50, -2.47 mm), 3x3 0.9 mm paste grid)
  const epadPaste: RectNm[] = [];
  for (let r = -1; r <= 1; r++) {
    for (let c = -1; c <= 1; c++) {
      epadPaste.push(rectFromCenterSize(c * 1_400_000, r * 1_400_000, 900_000, 900_000));
    }
  }
  pads.push(
    smdPad("41", -1_500_000, -2_470_000, 3_700_000, 3_700_000, {
      shape: "rect",
      pin_type: "pwr_in",
      thermal_relief: false,
      paste_apertures: epadPaste,
    })
  );

  const body: RectNm = [-9_000_000, -12_750_000, 9_000_000, 12_750_000];
  // Top antenna boundary & side shield outline clear of all pad masks (>= 0.25 mm; pad 1/40 top edge at +5.70 mm)
  const silk: SilkPrimitive[] = [
    { kind: "line", a: [-9_000_000, 12_750_000], b: [9_000_000, 12_750_000], width_nm: SILK_W_NM },
    { kind: "line", a: [-9_000_000, 6_250_000], b: [-9_000_000, 12_750_000], width_nm: SILK_W_NM },
    { kind: "line", a: [9_000_000, 6_250_000], b: [9_000_000, 12_750_000], width_nm: SILK_W_NM },
    { kind: "line", a: [-7_500_000, 6_250_000], b: [7_500_000, 6_250_000], width_nm: SILK_W_NM },
    { kind: "circle", center: [-10_200_000, yTopPin], radius_nm: 250_000, width_nm: SILK_W_NM, filled: true },
  ];

  const pinAliases: Record<string, string[]> = {
    GND: ["1", "40", "41"],
    EPAD: ["41"],
    "3V3": ["2"],
    VDD: ["2"],
    EN: ["3"],
    IO4: ["4"],
    IO5: ["5"],
    IO6: ["6"],
    IO7: ["7"],
    IO15: ["8"],
    IO16: ["9"],
    IO17: ["10"],
    IO18: ["11"],
    IO8: ["12"],
    IO19: ["13"],
    USB_DN: ["13"],
    USB_DM: ["13"],
    IO20: ["14"],
    USB_DP: ["14"],
    IO3: ["15"],
    IO46: ["16"],
    IO9: ["17"],
    IO10: ["18"],
    IO11: ["19"],
    IO12: ["20"],
    IO13: ["21"],
    IO14: ["22"],
    IO21: ["23"],
    IO47: ["24"],
    IO48: ["25"],
    IO45: ["26"],
    IO0: ["27"],
    BOOT: ["27"],
    IO35: ["28"],
    IO36: ["29"],
    IO37: ["30"],
    IO38: ["31"],
    IO39: ["32"],
    IO40: ["33"],
    IO41: ["34"],
    IO42: ["35"],
    RXD0: ["36"],
    RX0: ["36"],
    TXD0: ["37"],
    TX0: ["37"],
    IO2: ["38"],
    IO1: ["39"],
  };

  return makeComponentSpec({
    footprint_name: "ESP32-S3-WROOM-1",
    value,
    lcsc,
    mpn,
    voltage_rating_mv: 3_600,
    height_nm: 3_200_000,
    mount_type: "smd",
    allow_edge_overhang: true,
    body,
    pads,
    pin_aliases: pinAliases,
    silk,
  });
}

/**
 * Resolve `pkg:<name>[:<variant>]` into a validated exact-integer ComponentSpec.
 */
export function resolvePackageUri(
  uri: string,
  params?: Record<string, unknown>
): ComponentSpec {
  const raw = uri.startsWith("pkg:") ? uri.slice(4) : uri;
  const parts = raw.split(":").filter((s) => s.length > 0);
  if (parts.length === 0) {
    throw new Error("pkg: URI requires a package name (e.g. pkg:to220, pkg:dip:16)");
  }
  const pkgName = parts[0].toLowerCase().replace(/-/g, "_");
  const variant =
    parts[1] ??
    (typeof params?.variant === "string" ? params.variant : undefined);
  const value =
    typeof params?.value === "string" && params.value.trim().length > 0
      ? params.value.trim()
      : undefined;

  switch (pkgName) {
    case "0201":
      return buildChipSpec("res", "0201", value ?? "0201", { footprint_name: "CHIP_0201" });
    case "smc":
    case "do214ab":
      return buildChipSpec("diode", "smc", value ?? "SMC", { footprint_name: "D_SMC_DO-214AB" });
    case "sod523":
    case "sod_523":
      return buildChipSpec("diode", "sod523", value ?? "SOD-523", { footprint_name: "D_SOD-523" });
    case "sot89":
    case "sot_89":
      return buildSot89Spec(value ?? "SOT-89");
    case "sot323":
    case "sot_323":
    case "sc70":
      return buildSot323Spec(value ?? "SOT-323");
    case "d2pak":
    case "to263":
      return buildD2pakSpec(value ?? "D2PAK");
    case "to220":
    case "to_220":
      return buildTo220Spec(value ?? "TO-220");
    case "to92":
    case "to_92":
      return buildTo92Spec(variant, value ?? "TO-92");
    case "dip": {
      const pinsRaw =
        variant && /^\d+$/.test(variant)
          ? Number.parseInt(variant, 10)
          : typeof params?.pins === "number"
            ? Math.trunc(params.pins)
            : 8;
      const wide =
        parts.includes("wide") ||
        params?.wide === true;
      return buildDipSpec(pinsRaw, wide, { value: value ?? `DIP-${pinsRaw}` });
    }
    case "xtal_2pin":
    case "xtal2pin":
      return buildXtal2PinSpec(variant ?? "3225", value ?? "XTAL");
    case "inductor_shielded":
    case "ind_shielded":
      return buildInductorShieldedSpec(variant ?? "0630", value ?? "10uH");
    case "electrolytic_smd":
    case "cp_smd":
      return buildElectrolyticSmdSpec(variant ?? "6.3x7.7", value ?? "100uF");
    case "electrolytic_radial":
    case "cp_radial":
      return buildElectrolyticRadialSpec(variant ?? "8x11.5", value ?? "470uF");
    case "microsd":
    case "tf_card":
      return buildMicroSdSpec(value ?? "MicroSD");
    case "rj45":
    case "8p8c":
      return buildRj45Spec(value ?? "RJ45");
    case "barrel_jack":
    case "dc_jack":
      return buildBarrelJackSpec(value ?? "DC-005_5.5x2.1mm");
    case "esp32_s3_wroom_1":
    case "esp32_s3_wroom":
    case "esp32_s3_wroom_1_n8r8":
      return buildEsp32S3Wroom1Spec(
        value ?? "ESP32-S3-WROOM-1-N8R8",
        "C2913201",
        "ESP32-S3-WROOM-1-N8R8"
      );
    case "esp32_s3_wroom_1_n16r8":
      return buildEsp32S3Wroom1Spec(
        value ?? "ESP32-S3-WROOM-1-N16R8",
        "C2913202",
        "ESP32-S3-WROOM-1-N16R8"
      );
    default: {
      const cat = resolveCatalogPackage(pkgName, value);
      if (cat) return cat;
      throw new Error(
        `unknown package '${pkgName}' (supported: ${EXTENDED_PACKAGE_NAMES.join(", ")})`
      );
    }
  }
}
