/**
 * Deterministic component archetype classifier, height heuristics, and
 * mechanical XY envelope helpers for Tracera Plugin 3D.
 */

import {
  ComponentIr,
  isBottomSide,
  NM_PER_MM,
  PadIr,
  RectNm,
  rotatePtNm,
} from "./ir.ts";

export type ComponentArchetype =
  | "ChipPassive"
  | "ChipLed"
  | "GullwingIc"
  | "LeadlessIc"
  | "BgaPackage"
  | "ElectrolyticCan"
  | "UsbCReceptacle"
  | "HeaderJstTerminal"
  | "TactSwitch"
  | "Crystal";

export const ALL_ARCHETYPES: readonly ComponentArchetype[] = [
  "ChipPassive",
  "ChipLed",
  "GullwingIc",
  "LeadlessIc",
  "BgaPackage",
  "ElectrolyticCan",
  "UsbCReceptacle",
  "HeaderJstTerminal",
  "TactSwitch",
  "Crystal",
] as const;

export type PassiveSubKind = "resistor" | "capacitor" | "inductor" | "diode";
export type HeaderSubKind = "pin_header" | "jst" | "terminal";

export interface ClassifiedComponent {
  archetype: ComponentArchetype;
  heightNm: number;
  passiveKind: PassiveSubKind;
  headerKind: HeaderSubKind;
  hasThtPins: boolean;
  thtTailNm: number;
}

/**
 * Strip panel prefix (`P1x1_`, `P2x3_`, etc.) from a refdes to inspect the base prefix.
 */
export function baseRefdes(refdes: string): string {
  const up = (refdes || "").toUpperCase();
  const idx = up.lastIndexOf("_");
  return idx >= 0 ? up.slice(idx + 1) : up;
}

/**
 * Check whether a component should be rendered in 3D / STEP mechanical exports.
 * Skips `dnp` components, unwired `mech` components, and zero-height fab/test artifacts.
 */
export function isPhysicalComponent(comp: ComponentIr): boolean {
  if (comp.dnp) return false;

  const mt = (comp.mount_type ?? "smd").toLowerCase();
  const fp = (comp.footprint_name ?? "").toLowerCase();

  // Always skip pure fab/test features
  if (
    fp.includes("fiducial") ||
    fp.includes("mountinghole") ||
    fp.includes("toolinghole") ||
    fp.includes("mousebite") ||
    fp.startsWith("hole") ||
    fp.startsWith("testpoint")
  ) {
    return false;
  }

  // Skip unwired Mech components (keep wired Mech brackets/shields that connect to a net)
  if (mt === "mech") {
    const hasWiredPad = (comp.pads ?? []).some(
      (p) => typeof p.net === "string" && p.net.trim().length > 0,
    );
    if (!hasWiredPad) return false;
  }

  const [x0, y0, x1, y1] = comp.body ?? [0, 0, 0, 0];
  const hasBody = x1 > x0 && y1 > y0;
  const hasPads = (comp.pads ?? []).length > 0;
  return hasBody || hasPads;
}

/**
 * Check if a component has any plated through-hole pins (THT).
 */
export function hasThtPins(comp: ComponentIr): boolean {
  if ((comp.mount_type ?? "").toLowerCase() === "tht") {
    return (comp.pads ?? []).some((p) => (p.hole_type ?? "none") !== "npth");
  }
  return (comp.pads ?? []).some((p) => (p.hole_type ?? "none") === "pth");
}

/**
 * Compute component-local mechanical XY envelope: `body ∪ pad_extents`.
 */
export function localMechanicalEnvelope(comp: ComponentIr): RectNm {
  let minX = comp.body ? comp.body[0] : Number.POSITIVE_INFINITY;
  let minY = comp.body ? comp.body[1] : Number.POSITIVE_INFINITY;
  let maxX = comp.body ? comp.body[2] : Number.NEGATIVE_INFINITY;
  let maxY = comp.body ? comp.body[3] : Number.NEGATIVE_INFINITY;

  if (!(maxX > minX && maxY > minY)) {
    minX = Number.POSITIVE_INFINITY;
    minY = Number.POSITIVE_INFINITY;
    maxX = Number.NEGATIVE_INFINITY;
    maxY = Number.NEGATIVE_INFINITY;
  }

  for (const pad of comp.pads ?? []) {
    const hw = pad.size[0] / 2;
    const hh = pad.size[1] / 2;
    const rot = pad.rot_mdeg ?? 0;
    const corners: [number, number][] = [
      [-hw, -hh],
      [hw, -hh],
      [hw, hh],
      [-hw, hh],
    ];
    for (const c of corners) {
      const rc = rotatePtNm(c, rot);
      const px = pad.pos[0] + rc[0];
      const py = pad.pos[1] + rc[1];
      if (px < minX) minX = px;
      if (py < minY) minY = py;
      if (px > maxX) maxX = px;
      if (py > maxY) maxY = py;
    }
  }

  if (!Number.isFinite(minX) || maxX <= minX || maxY <= minY) {
    return [-500_000, -500_000, 500_000, 500_000];
  }
  return [Math.round(minX), Math.round(minY), Math.round(maxX), Math.round(maxY)];
}

/**
 * Compute local XY bounding box of PTH pads (for THT pin-tail keepout solids).
 */
export function localPthEnvelope(comp: ComponentIr): RectNm | null {
  let minX = Number.POSITIVE_INFINITY;
  let minY = Number.POSITIVE_INFINITY;
  let maxX = Number.NEGATIVE_INFINITY;
  let maxY = Number.NEGATIVE_INFINITY;
  let count = 0;

  for (const pad of comp.pads ?? []) {
    if ((pad.hole_type ?? "none") !== "pth") continue;
    count++;
    const r = Math.max(
      pad.drill_nm ? pad.drill_nm / 2 : 0,
      Math.min(pad.size[0], pad.size[1]) / 2,
      350_000, // >= 0.35 mm half-width
    );
    if (pad.pos[0] - r < minX) minX = pad.pos[0] - r;
    if (pad.pos[1] - r < minY) minY = pad.pos[1] - r;
    if (pad.pos[0] + r > maxX) maxX = pad.pos[0] + r;
    if (pad.pos[1] + r > maxY) maxY = pad.pos[1] + r;
  }

  if (count === 0) return null;
  // Ensure at least 1.0 mm x 1.0 mm solid keepout
  if (maxX - minX < NM_PER_MM) {
    const cx = (minX + maxX) / 2;
    minX = cx - NM_PER_MM / 2;
    maxX = cx + NM_PER_MM / 2;
  }
  if (maxY - minY < NM_PER_MM) {
    const cy = (minY + maxY) / 2;
    minY = cy - NM_PER_MM / 2;
    maxY = cy + NM_PER_MM / 2;
  }
  return [Math.round(minX), Math.round(minY), Math.round(maxX), Math.round(maxY)];
}

function classifyPassiveKind(fp: string, baseRef: string, val: string): PassiveSubKind {
  if (
    baseRef.startsWith("D") ||
    fp.includes("diode") ||
    fp.includes("sod") ||
    fp.includes("sma") ||
    fp.includes("smb") ||
    fp.includes("smc") ||
    val.includes("tvs") ||
    val.includes("schottky") ||
    val.includes("zener")
  ) {
    return "diode";
  }
  if (
    baseRef.startsWith("L") ||
    baseRef.startsWith("FB") ||
    fp.includes("inductor") ||
    fp.includes("ferrite") ||
    fp.includes("bead") ||
    fp.includes("choke")
  ) {
    return "inductor";
  }
  if (baseRef.startsWith("C") || fp.includes("cap") || fp.startsWith("c_")) {
    return "capacitor";
  }
  return "resistor";
}

function classifyHeaderKind(fp: string): HeaderSubKind {
  if (
    fp.includes("jst") ||
    fp.includes("molex") ||
    fp.includes("picoblade") ||
    fp.includes("shroud") ||
    fp.includes("gh_") ||
    fp.includes("sh_") ||
    fp.includes("ph_") ||
    fp.includes("xh_")
  ) {
    return "jst";
  }
  if (fp.includes("screw") || fp.includes("terminal") || fp.includes("tb_") || fp.includes("phoenix")) {
    return "terminal";
  }
  return "pin_header";
}

function chipSizeHeightNm(fp: string, minDimNm: number): number {
  if (fp.includes("0201")) return 300_000;
  if (fp.includes("0402")) return 550_000;
  if (fp.includes("0603")) return 800_000;
  if (fp.includes("0805")) return 1_000_000;
  if (fp.includes("1206") || fp.includes("1210")) return 1_200_000;
  if (fp.includes("2010") || fp.includes("2512")) return 1_250_000;
  if (fp.includes("sod")) return 1_100_000;
  if (fp.includes("sma") || fp.includes("smb") || fp.includes("smc")) return 2_100_000;
  if (fp.includes("inductor") || fp.includes("shielded")) {
    return Math.round(Math.max(1_200_000, Math.min(4_500_000, minDimNm * 0.55)));
  }
  return 900_000;
}

export interface ClassificationInput {
  refdes?: string;
  footprint_name: string;
  value?: string;
  mpn?: string | null;
  mount_type?: string;
  height_nm?: number | null;
  body_w_nm: number;
  body_h_nm: number;
  pads?: PadIr[];
}

/**
 * Deterministic classifier shared by glTF exporter, STEP exporter, and `model3d/resolve_batch`.
 */
export function classifyPart(input: ClassificationInput): ClassifiedComponent {
  const fp = (input.footprint_name || "").toLowerCase();
  const baseRef = baseRefdes(input.refdes || "");
  const val = (input.value || "").toLowerCase();
  const mpn = (input.mpn || "").toLowerCase();
  const mt = (input.mount_type || "smd").toLowerCase();
  const pads = input.pads ?? [];
  const bw = Math.max(0, input.body_w_nm);
  const bh = Math.max(0, input.body_h_nm);
  const minDim = Math.min(bw, bh);
  const maxDim = Math.max(bw, bh);

  const pthPresent =
    mt === "tht" || pads.some((p) => (p.hole_type ?? "none") === "pth");

  let archetype: ComponentArchetype;
  let defaultHeightNm = 1_200_000;
  const passiveKind = classifyPassiveKind(fp, baseRef, val);
  const headerKind = classifyHeaderKind(fp);

  // 1. USB-C / USB Receptacle
  if (
    fp.includes("usb-c") ||
    fp.includes("usbc") ||
    fp.includes("usb_c") ||
    fp.includes("type-c") ||
    fp.includes("typec") ||
    fp.includes("usb_type_c") ||
    fp.includes("usb")
  ) {
    archetype = "UsbCReceptacle";
    defaultHeightNm = 3_200_000;
  }
  // 2. Electrolytic Can
  else if (
    fp.includes("elec") ||
    fp.includes("cp_") ||
    fp.includes("c_elec") ||
    fp.includes("alum") ||
    fp.includes("radial_d") ||
    (baseRef.startsWith("C") && (fp.includes("can") || fp.includes("cyl") || fp.includes("radial")))
  ) {
    archetype = "ElectrolyticCan";
    defaultHeightNm =
      maxDim > 0
        ? Math.round(Math.max(4_500_000, Math.min(12_000_000, maxDim * 1.1)))
        : 6_500_000;
  }
  // 3. Tactile Switch
  else if (
    fp.includes("tact") ||
    fp.includes("switch") ||
    fp.includes("pushbutton") ||
    fp.includes("button") ||
    baseRef.startsWith("SW") ||
    baseRef.startsWith("BTN")
  ) {
    archetype = "TactSwitch";
    defaultHeightNm = 3_500_000;
  }
  // 4. Crystal / Oscillator
  else if (
    fp.includes("xtal") ||
    fp.includes("crystal") ||
    fp.includes("resonator") ||
    fp.includes("osc") ||
    fp.includes("3225") ||
    fp.includes("2016") ||
    fp.includes("2520") ||
    fp.includes("5032") ||
    fp.includes("hc49") ||
    baseRef.startsWith("Y") ||
    (baseRef.startsWith("X") && /^X\d/.test(baseRef))
  ) {
    archetype = "Crystal";
    defaultHeightNm = fp.includes("hc49") ? 3_500_000 : 900_000;
  }
  // 5. BGA Package
  else if (
    fp.includes("bga") ||
    fp.includes("fbga") ||
    fp.includes("tfbga") ||
    fp.includes("wfbga") ||
    fp.includes("pbga") ||
    fp.includes("wlcsp") ||
    fp.includes("csp")
  ) {
    archetype = "BgaPackage";
    defaultHeightNm = fp.includes("wlcsp") ? 650_000 : 1_200_000;
  }
  // 6. Leadless IC (QFN / DFN / LGA / SON)
  else if (
    fp.includes("qfn") ||
    fp.includes("dfn") ||
    fp.includes("lga") ||
    fp.includes("wson") ||
    fp.includes("vson") ||
    fp.includes("son") ||
    fp.includes("mlf")
  ) {
    archetype = "LeadlessIc";
    defaultHeightNm = fp.includes("lga") ? 1_000_000 : 900_000;
  }
  // 7. Gull-wing IC (SOIC / SSOP / TSSOP / MSOP / LQFP / QFP / SOT / DPAK / TO-252 / TO-263)
  else if (
    fp.includes("soic") ||
    fp.includes("ssop") ||
    fp.includes("tssop") ||
    fp.includes("msop") ||
    fp.includes("qsop") ||
    fp.includes("sop") ||
    fp.includes("lqfp") ||
    fp.includes("tqfp") ||
    fp.includes("qfp") ||
    fp.includes("sot-23") ||
    fp.includes("sot23") ||
    fp.includes("sot-223") ||
    fp.includes("sot223") ||
    fp.includes("sot-89") ||
    fp.includes("sot89") ||
    fp.includes("sot-323") ||
    fp.includes("sot323") ||
    fp.includes("sot-363") ||
    fp.includes("sot363") ||
    fp.includes("sc-70") ||
    fp.includes("sc70") ||
    fp.includes("dpak") ||
    fp.includes("d2pak") ||
    fp.includes("to-252") ||
    fp.includes("to252") ||
    fp.includes("to-263") ||
    fp.includes("to263")
  ) {
    archetype = "GullwingIc";
    if (fp.includes("d2pak") || fp.includes("to-263") || fp.includes("to263")) {
      defaultHeightNm = 4_400_000;
    } else if (fp.includes("dpak") || fp.includes("to-252") || fp.includes("to252")) {
      defaultHeightNm = 2_300_000;
    } else if (
      fp.includes("sot-23") ||
      fp.includes("sot23") ||
      fp.includes("sot-323") ||
      fp.includes("sot323") ||
      fp.includes("sc-70") ||
      fp.includes("sc70")
    ) {
      defaultHeightNm = 1_100_000;
    } else {
      defaultHeightNm = 1_600_000;
    }
  }
  // 8. Chip LED
  else if (
    fp.includes("led") ||
    baseRef.startsWith("LED") ||
    val.includes("ws2812") ||
    val.includes("sk6812") ||
    (baseRef.startsWith("D") &&
      (val.includes("led") ||
        val.includes("red") ||
        val.includes("green") ||
        val.includes("blue") ||
        val.includes("amber") ||
        val.includes("yellow") ||
        val.includes("white") ||
        mpn.includes("led")))
  ) {
    archetype = "ChipLed";
    if (fp.includes("0402")) defaultHeightNm = 550_000;
    else if (fp.includes("0603")) defaultHeightNm = 800_000;
    else if (fp.includes("0805")) defaultHeightNm = 1_000_000;
    else if (fp.includes("1206") || fp.includes("3528") || fp.includes("5050")) {
      defaultHeightNm = 1_400_000;
    } else {
      defaultHeightNm = 900_000;
    }
  }
  // 9. Header / JST / Screw Terminal / Connectors
  else if (
    fp.includes("header") ||
    fp.includes("pinheader") ||
    fp.includes("pin_header") ||
    fp.includes("jst") ||
    fp.includes("molex") ||
    fp.includes("screw") ||
    fp.includes("terminal") ||
    fp.includes("conn") ||
    fp.includes("rj45") ||
    fp.includes("barrel") ||
    fp.includes("dip") ||
    fp.includes("sip") ||
    fp.includes("socket") ||
    baseRef.startsWith("J") ||
    baseRef.startsWith("P") ||
    baseRef.startsWith("CN") ||
    baseRef.startsWith("CON")
  ) {
    archetype = "HeaderJstTerminal";
    if (headerKind === "jst") defaultHeightNm = 4_500_000;
    else if (headerKind === "terminal") defaultHeightNm = 10_000_000;
    else if (fp.includes("dip")) defaultHeightNm = 4_000_000;
    else defaultHeightNm = 8_500_000;
  }
  // 10. Chip Passive (R / C / L / Diode / 0201..2512)
  else if (
    fp.includes("0201") ||
    fp.includes("0402") ||
    fp.includes("0603") ||
    fp.includes("0805") ||
    fp.includes("1206") ||
    fp.includes("1210") ||
    fp.includes("2010") ||
    fp.includes("2512") ||
    fp.includes("sod") ||
    fp.includes("sma") ||
    fp.includes("smb") ||
    fp.includes("smc") ||
    fp.includes("diode") ||
    fp.includes("inductor") ||
    fp.includes("ferrite") ||
    baseRef.startsWith("R") ||
    baseRef.startsWith("C") ||
    baseRef.startsWith("L") ||
    baseRef.startsWith("FB") ||
    baseRef.startsWith("D")
  ) {
    archetype = "ChipPassive";
    defaultHeightNm = chipSizeHeightNm(fp, minDim);
  }
  // Structural fallbacks from pads
  else if (pthPresent) {
    archetype = "HeaderJstTerminal";
    defaultHeightNm = 8_500_000;
  } else if (pads.length === 2) {
    archetype = "ChipPassive";
    defaultHeightNm = chipSizeHeightNm(fp, minDim);
  } else if (pads.length >= 4 && pads.some((p) => Math.abs(p.pos[0]) > bw * 0.45 || Math.abs(p.pos[1]) > bh * 0.45)) {
    archetype = "GullwingIc";
    defaultHeightNm = 1_600_000;
  } else {
    archetype = "LeadlessIc";
    defaultHeightNm = 1_200_000;
  }

  const heightNm =
    typeof input.height_nm === "number" && Number.isFinite(input.height_nm) && input.height_nm > 0
      ? Math.round(input.height_nm)
      : defaultHeightNm;

  const thtTailNm = pthPresent ? 2_500_000 : 0; // 2.5 mm STEP keepout protrusion

  return {
    archetype,
    heightNm,
    passiveKind,
    headerKind,
    hasThtPins: pthPresent,
    thtTailNm,
  };
}

export function classifyComponent(comp: ComponentIr): ClassifiedComponent {
  const [x0, y0, x1, y1] = comp.body ?? [0, 0, 0, 0];
  return classifyPart({
    refdes: comp.refdes,
    footprint_name: comp.footprint_name,
    value: comp.value,
    mpn: comp.mpn,
    mount_type: comp.mount_type,
    height_nm: comp.height_nm,
    body_w_nm: Math.max(0, x1 - x0),
    body_h_nm: Math.max(0, y1 - y0),
    pads: comp.pads,
  });
}

export function componentZBoundsNm(
  comp: ComponentIr,
  cls: ClassifiedComponent,
  boardThicknessNm: number,
  copperOffsetNm = 35_000,
): { zMinNm: number; zMaxNm: number } {
  const halfT = Math.round(boardThicknessNm / 2);
  const zTopCu = halfT + copperOffsetNm;
  const zBotCu = -halfT - copperOffsetNm;
  if (isBottomSide(comp.side)) {
    const zMinNm = zBotCu - cls.heightNm;
    const zMaxNm = cls.hasThtPins ? zTopCu + cls.thtTailNm : zBotCu;
    return { zMinNm, zMaxNm };
  }
  const zMinNm = cls.hasThtPins ? zBotCu - cls.thtTailNm : zTopCu;
  const zMaxNm = zTopCu + cls.heightNm;
  return { zMinNm, zMaxNm };
}
