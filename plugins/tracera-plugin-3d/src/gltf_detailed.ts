/**
 * Detailed Procedural glTF 2.0 Exporter (`gltf-detailed`) for Tracera Plugin 3D.
 *
 * - Consumes `board_ir_v1` JSON (`outline`, `components`, `pads`, `vias`, `tracks`).
 * - 12 PBR metallic-roughness materials (including translucent `Led_Lens` with `alphaMode: "BLEND"`).
 * - All 9 watertight closed-solid procedural component archetypes with outward normals,
 *   Top/Bottom rigid transforms, `comp.height_nm` override support, and DNP/unwired-Mech filtering.
 * - Single 4-byte-aligned embedded RFC 4648 base64 binary buffer with exact `f32` `min`/`max` bounds.
 * - 100% deterministic output (zero timestamps, stable component sorting, clean f32 formatting).
 */

import {
  classifyComponent,
  ClassifiedComponent,
  ComponentArchetype,
  isPhysicalComponent,
  localMechanicalEnvelope,
} from "./classify.ts";
import { earcutPolygon } from "./earcut.ts";
import {
  BoardIrV1,
  ComponentIr,
  computeStackupLayers,
  COPPER_THICKNESS_NM,
  isBottomLayer,
  isBottomSide,
  isTopLayer,
  LayerKey,
  localToBoardNm,
  normalizeLayerKey,
  PadIr,
  padOccupiesBottom,
  padOccupiesTop,
  padWorldPosNm,
  padWorldRotMdeg,
  Pt2,
  RectNm,
  regularPolygonCcw,
  rotatePtNm,
} from "./ir.ts";
import { cleanF32, LocalTransform, nmToM, PrimMesh, transformLocalNmToWorldM, Vec3 } from "./mesh.ts";
import {
  affineFlipsWinding,
  applyAffine,
  BoardModelResolution,
  ModelMaterial,
  ModelResolveOptions,
  ResolvedComponentModel,
  resolveBoardModels,
} from "./model_loader.ts";

// ---------------------------------------------------------------------------
// 12 PBR Materials
// ---------------------------------------------------------------------------

export const MAT_FR4_GREEN = 0;
export const MAT_COPPER_ENIG = 1;
export const MAT_IC_CHARCOAL = 2;
export const MAT_CAP_CERAMIC_TAN = 3;
export const MAT_METAL_SILVER = 4;
export const MAT_PLASTIC_IVORY = 5;
export const MAT_PLASTIC_BLACK = 6;
export const MAT_GOLD_PIN = 7;
export const MAT_PIN1_MARK = 8;
export const MAT_LED_LENS = 9;
export const MAT_ALUM_CAN = 10;
export const MAT_FERRITE_DARK = 11;
export const NUM_MATERIALS = 12;

export interface MaterialDef {
  name: string;
  baseColorFactor: [number, number, number, number];
  metallicFactor: number;
  roughnessFactor: number;
  alphaMode?: "BLEND";
}

export const PBR_MATERIALS: readonly MaterialDef[] = [
  { name: "FR4_Green", baseColorFactor: [0.06, 0.34, 0.16, 1.0], metallicFactor: 0.05, roughnessFactor: 0.45 },
  { name: "Copper_ENIG", baseColorFactor: [0.85, 0.68, 0.28, 1.0], metallicFactor: 0.90, roughnessFactor: 0.25 },
  { name: "IC_Charcoal", baseColorFactor: [0.12, 0.13, 0.15, 1.0], metallicFactor: 0.05, roughnessFactor: 0.55 },
  { name: "Cap_Ceramic_Tan", baseColorFactor: [0.72, 0.56, 0.34, 1.0], metallicFactor: 0.05, roughnessFactor: 0.42 },
  { name: "Metal_Silver", baseColorFactor: [0.78, 0.80, 0.83, 1.0], metallicFactor: 0.88, roughnessFactor: 0.24 },
  { name: "Plastic_Ivory", baseColorFactor: [0.88, 0.86, 0.78, 1.0], metallicFactor: 0.02, roughnessFactor: 0.52 },
  { name: "Plastic_Black", baseColorFactor: [0.09, 0.09, 0.10, 1.0], metallicFactor: 0.04, roughnessFactor: 0.58 },
  { name: "Gold_Pin", baseColorFactor: [0.92, 0.75, 0.26, 1.0], metallicFactor: 0.95, roughnessFactor: 0.20 },
  { name: "Pin1_Mark", baseColorFactor: [0.90, 0.90, 0.88, 1.0], metallicFactor: 0.02, roughnessFactor: 0.60 },
  { name: "Led_Lens", baseColorFactor: [0.96, 0.92, 0.55, 0.55], metallicFactor: 0.02, roughnessFactor: 0.15, alphaMode: "BLEND" },
  { name: "Alum_Can", baseColorFactor: [0.82, 0.84, 0.87, 1.0], metallicFactor: 0.92, roughnessFactor: 0.22 },
  { name: "Ferrite_Dark", baseColorFactor: [0.22, 0.23, 0.25, 1.0], metallicFactor: 0.18, roughnessFactor: 0.62 },
] as const;

export interface GltfExportOptions {
  include_copper?: boolean;
  include_tracks?: boolean;
  layer_groups?: boolean;
  /** Emit separate glTF nodes per board/copper/mask/silk layer and 1-to-1 per component with deduplicated part meshes. */
  gltf_parts?: boolean;
  /** Alias for `gltf_parts`. */
  parts?: boolean;
  /** Import real manufacturer models from `comp.model3d` (default true). */
  external_models?: boolean;
  /** Extra allowed model roots (absolute dirs), searched before env / bundled roots. */
  model_roots?: string[];
  /** Environment override for model search vars (tests); defaults to `process.env`. */
  model_env?: Record<string, string | undefined>;
  /** Bundled models dir override (`null` disables it). */
  bundled_models_dir?: string | null;
  /** Pre-resolved models (shared between exporters). */
  resolved_models?: BoardModelResolution;
}

export interface ExternalModelStats {
  loaded: number;
  fallbacks: number;
  triangles: number;
  parts: { refdes: string; file: string; format: string; triangles: number; decimated: boolean; notes: string[] }[];
  fallback_notes: { refdes: string; path: string; reason: string }[];
}

export function modelResolveOptionsFrom(options: GltfExportOptions): ModelResolveOptions & { enabled?: boolean } {
  return {
    enabled: options.external_models ?? true,
    roots: options.model_roots,
    env: options.model_env,
    bundledDir: options.bundled_models_dir,
  };
}

export function resolveModelsForBoard(board: BoardIrV1, options: GltfExportOptions): BoardModelResolution {
  return options.resolved_models ?? resolveBoardModels(board.components ?? [], modelResolveOptionsFrom(options));
}

export function externalModelStats(res: BoardModelResolution, rendered: Set<string>): ExternalModelStats {
  const parts: ExternalModelStats["parts"] = [];
  let tris = 0;
  for (const [refdes, m] of [...res.models.entries()].sort((a, b) => (a[0] < b[0] ? -1 : 1))) {
    if (!m.mesh || !rendered.has(refdes)) continue;
    tris += m.mesh.triangleCount;
    parts.push({
      refdes,
      file: (m.meshPath ?? m.requestedPath).split(/[\\/]/).pop() ?? m.requestedPath,
      format: m.mesh.format,
      triangles: m.mesh.triangleCount,
      decimated: Boolean(m.mesh.decimated),
      notes: m.notes,
    });
  }
  const fallback_notes = [...res.fallbacks];
  for (const [refdes, m] of res.models) {
    if (!m.mesh) fallback_notes.push({ refdes, path: m.requestedPath, reason: m.notes.join("; ") || "no renderable mesh" });
  }
  fallback_notes.sort((a, b) => (a.refdes < b.refdes ? -1 : a.refdes > b.refdes ? 1 : 0));
  return { loaded: parts.length, fallbacks: fallback_notes.length, triangles: tris, parts, fallback_notes };
}

export interface LayerSummaryInfo {
  key: LayerKey;
  label: string;
  shortLabel: string;
  index: number;
  zCenterM: number;
  colorHex: string;
  colorLin: [number, number, number];
  trackCount: number;
  padCount: number;
  pourCount: number;
  pourNets: string[];
  viaCount: number;
}

export interface GltfExportResult {
  gltf: string;
  stats: {
    component_count: number;
    skipped_count: number;
    primitive_count: number;
    triangle_count: number;
    vertex_count: number;
    binary_bytes: number;
    archetypes: Record<string, number>;
    layers?: LayerSummaryInfo[];
    external_models: ExternalModelStats;
  };
}

function clamp(v: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, v));
}

function effectiveBodyRect(comp: ComponentIr): RectNm {
  const b = comp.body;
  if (b && b.length === 4 && b[2] > b[0] && b[3] > b[1]) {
    return [b[0], b[1], b[2], b[3]];
  }
  return localMechanicalEnvelope(comp);
}

/**
 * Helper to create a 2D canonical frame `(u, v)` rotated by `rotDeg` (0, 90, 180, 270)
 * around `(cx, cy)` with `det = +1` (orientation preserving).
 */
function makeFrame2D(
  cx: number,
  cy: number,
  rotQuad: 0 | 1 | 2 | 3,
): (u: number, v: number) => [number, number] {
  if (rotQuad === 0) return (u, v) => [cx + u, cy + v];
  if (rotQuad === 1) return (u, v) => [cx - v, cy + u];
  if (rotQuad === 2) return (u, v) => [cx - u, cy - v];
  return (u, v) => [cx + v, cy - u];
}

function addFramedBox(
  mesh: PrimMesh,
  frame: (u: number, v: number) => [number, number],
  u0: number,
  v0: number,
  z0: number,
  u1: number,
  v1: number,
  z1: number,
  xform: LocalTransform,
): void {
  const au0 = Math.min(u0, u1);
  const au1 = Math.max(u0, u1);
  const av0 = Math.min(v0, v1);
  const av1 = Math.max(v0, v1);
  const az0 = Math.min(z0, z1);
  const az1 = Math.max(z0, z1);
  if (au1 - au0 < 100 || av1 - av0 < 100 || az1 - az0 < 100) return;

  const ring: [number, number][] = [
    frame(au0, av0),
    frame(au1, av0),
    frame(au1, av1),
    frame(au0, av1),
  ];
  mesh.addLoftedRings(
    [
      { z: az0, pts: ring },
      { z: az1, pts: ring },
    ],
    xform,
  );
}

function findPin1Pad(comp: ComponentIr): PadIr | null {
  const pads = comp.pads ?? [];
  if (pads.length === 0) return null;
  for (const id of ["1", "A1", "K", "C", "+"]) {
    const found = pads.find((p) => p.id.toUpperCase() === id);
    if (found) return found;
  }
  return pads[0];
}

function findCathodePad(comp: ComponentIr): PadIr | null {
  const pads = comp.pads ?? [];
  for (const id of ["K", "C", "CAT", "-", "2", "1"]) {
    const found = pads.find((p) => p.id.toUpperCase() === id);
    if (found) return found;
  }
  return pads[0] ?? null;
}

function isCentralThermalPad(pad: PadIr, body: RectNm): boolean {
  const bw = body[2] - body[0];
  const bh = body[3] - body[1];
  const bcx = (body[0] + body[2]) / 2;
  const bcy = (body[1] + body[3]) / 2;
  const idUp = pad.id.toUpperCase();
  if (idUp === "EP" || idUp === "EPAD" || idUp === "GND_PAD" || idUp === "THERMAL") {
    return true;
  }
  const nearCenter =
    Math.abs(pad.pos[0] - bcx) < bw * 0.22 &&
    Math.abs(pad.pos[1] - bcy) < bh * 0.22;
  const largeEnough = pad.size[0] * pad.size[1] >= bw * bh * 0.14;
  return nearCenter && largeEnough;
}

// ---------------------------------------------------------------------------
// Archetype 1: ChipPassive (R / C / L / Diode)
// ---------------------------------------------------------------------------

function buildChipPassive(
  meshes: PrimMesh[],
  comp: ComponentIr,
  cls: ClassifiedComponent,
  xform: LocalTransform,
): void {
  const body = effectiveBodyRect(comp);
  const bx0 = body[0];
  const by0 = body[1];
  const bx1 = body[2];
  const by1 = body[3];
  const bcx = (bx0 + bx1) / 2;
  const bcy = (by0 + by1) / 2;
  const bw = bx1 - bx0;
  const bh = by1 - by0;
  const H = cls.heightNm;

  // Determine major axis (u = length between end-caps, v = width)
  let vertical = bh > bw * 1.05;
  const smdPads = (comp.pads ?? []).filter((p) => (p.hole_type ?? "none") !== "npth");
  if (smdPads.length === 2) {
    const dx = Math.abs(smdPads[0].pos[0] - smdPads[1].pos[0]);
    const dy = Math.abs(smdPads[0].pos[1] - smdPads[1].pos[1]);
    if (dy > dx * 1.1) vertical = true;
    else if (dx > dy * 1.1) vertical = false;
  }

  const L = vertical ? bh : bw;
  const W = vertical ? bw : bh;
  const frame = makeFrame2D(bcx, bcy, vertical ? 1 : 0);

  const capL = clamp(L * 0.22, 100_000, L * 0.30);
  const bodyMat =
    cls.passiveKind === "capacitor"
      ? MAT_CAP_CERAMIC_TAN
      : cls.passiveKind === "inductor"
        ? MAT_FERRITE_DARK
        : MAT_IC_CHARCOAL;

  const sideOver = Math.min(18_000, W * 0.03);
  // Two metallic end-caps
  addFramedBox(
    meshes[MAT_METAL_SILVER],
    frame,
    -L / 2,
    -W / 2 - sideOver,
    5_000,
    -L / 2 + capL,
    W / 2 + sideOver,
    H,
    xform,
  );
  addFramedBox(
    meshes[MAT_METAL_SILVER],
    frame,
    L / 2 - capL,
    -W / 2 - sideOver,
    5_000,
    L / 2,
    W / 2 + sideOver,
    H,
    xform,
  );

  // Central passive body (5 µm gap from end-caps -> zero coincident faces)
  const gap = Math.min(5_000, L * 0.01);
  addFramedBox(
    meshes[bodyMat],
    frame,
    -L / 2 + capL + gap,
    -W / 2,
    20_000,
    L / 2 - capL - gap,
    W / 2,
    Math.max(40_000, H - 15_000),
    xform,
  );

  // Diode cathode polarity band
  if (cls.passiveKind === "diode") {
    const catPad = findCathodePad(comp);
    let negSide = true;
    if (catPad) {
      const proj = vertical ? catPad.pos[1] - bcy : catPad.pos[0] - bcx;
      negSide = proj <= 0;
    }
    const bandW = clamp(L * 0.13, 80_000, Math.max(90_000, (L - 2 * capL) * 0.32));
    const uStart = negSide ? -L / 2 + capL + 30_000 : L / 2 - capL - 30_000 - bandW;
    addFramedBox(
      meshes[MAT_PIN1_MARK],
      frame,
      uStart,
      -W / 2 - 5_000,
      Math.max(45_000, H - 10_000),
      uStart + bandW,
      W / 2 + 5_000,
      H + 18_000,
      xform,
    );
  }
}

// ---------------------------------------------------------------------------
// Archetype 2: ChipLed (Ceramic Carrier + End-Caps + Translucent Lens Frustum)
// ---------------------------------------------------------------------------

function buildChipLed(
  meshes: PrimMesh[],
  comp: ComponentIr,
  cls: ClassifiedComponent,
  xform: LocalTransform,
): void {
  const body = effectiveBodyRect(comp);
  const bcx = (body[0] + body[2]) / 2;
  const bcy = (body[1] + body[3]) / 2;
  const bw = body[2] - body[0];
  const bh = body[3] - body[1];
  const H = cls.heightNm;

  const vertical = bh > bw * 1.05;
  const L = vertical ? bh : bw;
  const W = vertical ? bw : bh;
  const frame = makeFrame2D(bcx, bcy, vertical ? 1 : 0);

  const baseH = clamp(Math.round(H * 0.38), 140_000, Math.max(180_000, H - 200_000));
  const capL = clamp(L * 0.20, 90_000, L * 0.28);
  const gap = Math.min(5_000, L * 0.01);

  // Two silver end-caps
  addFramedBox(
    meshes[MAT_METAL_SILVER],
    frame,
    -L / 2,
    -W / 2 - 12_000,
    5_000,
    -L / 2 + capL,
    W / 2 + 12_000,
    baseH + 12_000,
    xform,
  );
  addFramedBox(
    meshes[MAT_METAL_SILVER],
    frame,
    L / 2 - capL,
    -W / 2 - 12_000,
    5_000,
    L / 2,
    W / 2 + 12_000,
    baseH + 12_000,
    xform,
  );

  // Ceramic carrier
  addFramedBox(
    meshes[MAT_PLASTIC_IVORY],
    frame,
    -L / 2 + capL + gap,
    -W / 2,
    12_000,
    L / 2 - capL - gap,
    W / 2,
    baseH,
    xform,
  );

  // Translucent lens frustum (8-gon chamfered dome, BLEND material)
  const makeOctRect = (hu: number, hv: number, ch: number): [number, number][] => [
    frame(-hu + ch, -hv),
    frame(hu - ch, -hv),
    frame(hu, -hv + ch),
    frame(hu, hv - ch),
    frame(hu - ch, hv),
    frame(-hu + ch, hv),
    frame(-hu, hv - ch),
    frame(-hu, -hv + ch),
  ];

  const hu0 = Math.max(80_000, (L - 2 * capL) * 0.48);
  const hv0 = Math.max(80_000, W * 0.44);
  const zLens0 = baseH + 10_000;
  const zLensMid = zLens0 + (H - zLens0) * 0.55;
  const ch0 = Math.min(hu0, hv0) * 0.28;

  meshes[MAT_LED_LENS].addLoftedRings(
    [
      { z: zLens0, pts: makeOctRect(hu0, hv0, ch0) },
      { z: zLensMid, pts: makeOctRect(hu0 * 0.88, hv0 * 0.88, ch0 * 0.9) },
      { z: H, pts: makeOctRect(hu0 * 0.62, hv0 * 0.62, ch0 * 0.7) },
    ],
    xform,
  );
}

// ---------------------------------------------------------------------------
// Archetype 3: GullwingIc (Beveled Epoxy Body + Pin-1 Mark + 3-Segment Leads)
// ---------------------------------------------------------------------------

function buildGullwingLead(
  mesh: PrimMesh,
  bcx: number,
  bcy: number,
  bx0: number,
  by0: number,
  bx1: number,
  by1: number,
  pad: PadIr,
  zShoulder: number,
  leadThick: number,
  xform: LocalTransform,
): void {
  const bw = bx1 - bx0;
  const bh = by1 - by0;
  const dx = pad.pos[0] - bcx;
  const dy = pad.pos[1] - bcy;

  // Determine which of the 4 body sides this pad faces
  const normX = bw > 0 ? Math.abs(dx) / (bw * 0.5) : 0;
  const normY = bh > 0 ? Math.abs(dy) / (bh * 0.5) : 0;

  let ux: number;
  let uy: number;
  let edgeS: number;
  let padS: number;
  let padT: number;
  let padSizeAlongS: number;
  let padSizeAlongT: number;

  // Pad local size rotated by pad.rot_mdeg
  const pr = (((pad.rot_mdeg ?? 0) % 180_000) + 180_000) % 180_000;
  const padWx = pr >= 45_000 && pr <= 135_000 ? pad.size[1] : pad.size[0];
  const padWy = pr >= 45_000 && pr <= 135_000 ? pad.size[0] : pad.size[1];

  if (normX >= normY) {
    ux = dx >= 0 ? 1 : -1;
    uy = 0;
    edgeS = ux > 0 ? bx1 - bcx : bcx - bx0;
    padS = Math.abs(dx);
    padT = ux > 0 ? dy : -dy; // v = (-uy, ux) -> (0, ux)
    padSizeAlongS = padWx;
    padSizeAlongT = padWy;
  } else {
    ux = 0;
    uy = dy >= 0 ? 1 : -1;
    edgeS = uy > 0 ? by1 - bcy : bcy - by0;
    padS = Math.abs(dy);
    padT = uy > 0 ? -dx : dx; // v = (-uy, ux) -> (-uy, 0)
    padSizeAlongS = padWy;
    padSizeAlongT = padWx;
  }

  // Tangent unit vector v = (-uy, ux) so u × v = +Z
  const vx = -uy;
  const vy = ux;

  const halfW = clamp(padSizeAlongT * 0.36, 65_000, Math.min(padSizeAlongT * 0.44, 1_400_000));
  const halfT = leadThick * 0.5;
  const zFoot = 8_000 + halfT;
  const zSh = Math.max(zFoot + leadThick * 1.1, zShoulder);

  // Exact planar-miter 4-section 3-segment gull-wing lead:
  // Guarantees constant metal thickness `2 * halfT`, planar quads, and zero self-intersection
  // even on short-span pads (e.g., DPAK / SOT-223 tabs).
  const s0 = Math.max(0, edgeS - halfT * 1.4 - 40_000);
  const footToe = Math.max(edgeS + halfT * 3.5 + 220_000, padS + padSizeAlongS * 0.42);
  const sKnee = Math.max(s0 + halfT * 1.3 + 40_000, edgeS + Math.min(220_000, (footToe - edgeS) * 0.22));
  const sHeelMax = footToe - halfT * 1.3 - 60_000;
  const sHeel = clamp(
    Math.max(sKnee + Math.max(80_000, (zSh - zFoot) * 0.35), padS - padSizeAlongS * 0.10),
    sKnee + 60_000,
    Math.max(sKnee + 60_000, sHeelMax),
  );
  const finalToe = Math.max(footToe, sHeel + halfT * 1.3 + 60_000);

  const legDs = Math.max(1, sHeel - sKnee);
  const legDz = Math.max(1, zSh - zFoot);
  const alpha = Math.atan2(legDz, legDs);
  const miter = Math.min(halfT * 0.92, halfT * Math.tan(alpha * 0.5));

  // Profile pairs: [sBot, zBot, sTop, zTop] along (u, z)
  const profile: [number, number, number, number][] = [
    [s0, zSh - halfT, s0, zSh + halfT],
    [sKnee - miter, zSh - halfT, sKnee + miter, zSh + halfT],
    [sHeel - miter, zFoot - halfT, sHeel + miter, zFoot + halfT],
    [finalToe, zFoot - halfT, finalToe, zFoot + halfT],
  ];

  const sections: [number, number, number][][] = profile.map(([sb, zb, st, zt]) => [
    [bcx + sb * ux + (padT - halfW) * vx, bcy + sb * uy + (padT - halfW) * vy, zb],
    [bcx + sb * ux + (padT + halfW) * vx, bcy + sb * uy + (padT + halfW) * vy, zb],
    [bcx + st * ux + (padT + halfW) * vx, bcy + st * uy + (padT + halfW) * vy, zt],
    [bcx + st * ux + (padT - halfW) * vx, bcy + st * uy + (padT - halfW) * vy, zt],
  ]);

  mesh.addSweptTube(sections, xform);
}

function buildGullwingIc(
  meshes: PrimMesh[],
  comp: ComponentIr,
  cls: ClassifiedComponent,
  xform: LocalTransform,
): void {
  const body = effectiveBodyRect(comp);
  const bx0 = body[0];
  const by0 = body[1];
  const bx1 = body[2];
  const by1 = body[3];
  const bcx = (bx0 + bx1) / 2;
  const bcy = (by0 + by1) / 2;
  const bw = bx1 - bx0;
  const bh = by1 - by0;
  const H = cls.heightNm;

  const standoff = clamp(Math.round(H * 0.10), 60_000, 260_000);
  const bevelTop = clamp(Math.min(bw, bh) * 0.07, 60_000, 320_000);
  const bevelBot = clamp(Math.min(bw, bh) * 0.04, 40_000, 200_000);

  // Beveled epoxy body
  meshes[MAT_IC_CHARCOAL].addBeveledBox(
    bx0,
    by0,
    standoff,
    bx1,
    by1,
    H,
    bevelTop,
    bevelBot,
    xform,
  );

  // Pin-1 mark on top face near pad 1
  const pin1 = findPin1Pad(comp);
  const markR = clamp(Math.min(bw, bh) * 0.08, 120_000, 420_000);
  const mx = pin1
    ? clamp(pin1.pos[0], bx0 + bevelTop + markR * 1.4, bx1 - bevelTop - markR * 1.4)
    : bx0 + bevelTop + markR * 1.6;
  const my = pin1
    ? clamp(pin1.pos[1], by0 + bevelTop + markR * 1.4, by1 - bevelTop - markR * 1.4)
    : by1 - bevelTop - markR * 1.6;
  meshes[MAT_PIN1_MARK].addCylinder(mx, my, markR, H + 5_000, H + 35_000, 10, xform);

  // Pad-driven 3-segment gull-wing leads
  const leadThick = clamp(Math.round(H * 0.11), 100_000, 220_000);
  const zShoulder = standoff + (H - standoff) * 0.42;

  for (const pad of comp.pads ?? []) {
    if ((pad.hole_type ?? "none") !== "none") continue;
    if (isCentralThermalPad(pad, body)) continue;
    buildGullwingLead(
      meshes[MAT_METAL_SILVER],
      bcx,
      bcy,
      bx0,
      by0,
      bx1,
      by1,
      pad,
      zShoulder,
      leadThick,
      xform,
    );
  }
}

// ---------------------------------------------------------------------------
// Archetype 4: LeadlessIc (QFN / DFN / LGA + Wettable-Flank Side Castellations)
// ---------------------------------------------------------------------------

function buildLeadlessIc(
  meshes: PrimMesh[],
  comp: ComponentIr,
  cls: ClassifiedComponent,
  xform: LocalTransform,
): void {
  const body = effectiveBodyRect(comp);
  const bx0 = body[0];
  const by0 = body[1];
  const bx1 = body[2];
  const by1 = body[3];
  const bcx = (bx0 + bx1) / 2;
  const bcy = (by0 + by1) / 2;
  const bw = bx1 - bx0;
  const bh = by1 - by0;
  const H = cls.heightNm;

  const bevelTop = clamp(Math.min(bw, bh) * 0.05, 40_000, 220_000);
  meshes[MAT_IC_CHARCOAL].addBeveledBox(bx0, by0, 15_000, bx1, by1, H, bevelTop, 0, xform);

  // Pin-1 dot
  const pin1 = findPin1Pad(comp);
  const markR = clamp(Math.min(bw, bh) * 0.075, 100_000, 360_000);
  const mx = pin1
    ? clamp(pin1.pos[0], bx0 + bevelTop + markR * 1.4, bx1 - bevelTop - markR * 1.4)
    : bx0 + bevelTop + markR * 1.6;
  const my = pin1
    ? clamp(pin1.pos[1], by0 + bevelTop + markR * 1.4, by1 - bevelTop - markR * 1.4)
    : by1 - bevelTop - markR * 1.6;
  meshes[MAT_PIN1_MARK].addCylinder(mx, my, markR, H + 5_000, H + 35_000, 10, xform);

  // Wettable-flank side castellations
  const flankH = clamp(Math.round(H * 0.40), 120_000, Math.max(150_000, H - 80_000));
  const flankOut = 38_000;
  const flankIn = 25_000;

  for (const pad of comp.pads ?? []) {
    if ((pad.hole_type ?? "none") !== "none") continue;
    if (isCentralThermalPad(pad, body)) continue;

    const dx = pad.pos[0] - bcx;
    const dy = pad.pos[1] - bcy;
    const normX = bw > 0 ? Math.abs(dx) / (bw * 0.5) : 0;
    const normY = bh > 0 ? Math.abs(dy) / (bh * 0.5) : 0;

    const pr = (((pad.rot_mdeg ?? 0) % 180_000) + 180_000) % 180_000;
    const padWx = pr >= 45_000 && pr <= 135_000 ? pad.size[1] : pad.size[0];
    const padWy = pr >= 45_000 && pr <= 135_000 ? pad.size[0] : pad.size[1];

    if (normX >= normY) {
      const hw = clamp(padWy * 0.36, 55_000, 260_000);
      const ex = dx >= 0 ? bx1 : bx0;
      const fx0 = dx >= 0 ? ex - flankIn : ex - flankOut;
      const fx1 = dx >= 0 ? ex + flankOut : ex + flankIn;
      meshes[MAT_METAL_SILVER].addBox(
        fx0,
        pad.pos[1] - hw,
        5_000,
        fx1,
        pad.pos[1] + hw,
        flankH,
        xform,
      );
    } else {
      const hw = clamp(padWx * 0.36, 55_000, 260_000);
      const ey = dy >= 0 ? by1 : by0;
      const fy0 = dy >= 0 ? ey - flankIn : ey - flankOut;
      const fy1 = dy >= 0 ? ey + flankOut : ey + flankIn;
      meshes[MAT_METAL_SILVER].addBox(
        pad.pos[0] - hw,
        fy0,
        5_000,
        pad.pos[0] + hw,
        fy1,
        flankH,
        xform,
      );
    }
  }
}

// ---------------------------------------------------------------------------
// Archetype 4b: RfShieldModule (Dark PCB Carrier + Brushed Silver RF Shield Can)
// ---------------------------------------------------------------------------

function buildRfShieldModule(
  meshes: PrimMesh[],
  comp: ComponentIr,
  cls: ClassifiedComponent,
  xform: LocalTransform,
): void {
  const body = effectiveBodyRect(comp);
  const bx0 = body[0];
  const by0 = body[1];
  const bx1 = body[2];
  const by1 = body[3];
  const bcx = (bx0 + bx1) / 2;
  const bcy = (by0 + by1) / 2;
  const bw = bx1 - bx0;
  const bh = by1 - by0;
  const H = cls.heightNm;

  const carrierH = clamp(Math.round(H * 0.25), 500_000, Math.max(550_000, Math.min(900_000, H - 500_000)));

  // Dark PCB carrier base (watertight closed box)
  meshes[MAT_IC_CHARCOAL].addBox(bx0, by0, 15_000, bx1, by1, carrierH, xform);

  // Subtle castellated side tabs on peripheral SMD pads (skip PTH thermal vias & central ePad)
  const smdEdgePads = (comp.pads ?? []).filter(
    (p) => (p.hole_type ?? "none") === "none" && !isCentralThermalPad(p, body),
  );
  const tabH = Math.max(120_000, carrierH - 12_000);
  const tabOut = 45_000;
  const tabIn = 35_000;
  for (const pad of smdEdgePads) {
    const dx = pad.pos[0] - bcx;
    const dy = pad.pos[1] - bcy;
    const normX = bw > 0 ? Math.abs(dx) / (bw * 0.5) : 0;
    const normY = bh > 0 ? Math.abs(dy) / (bh * 0.5) : 0;
    if (Math.max(normX, normY) < 0.72) continue;

    const pr = (((pad.rot_mdeg ?? 0) % 180_000) + 180_000) % 180_000;
    const padWx = pr >= 45_000 && pr <= 135_000 ? pad.size[1] : pad.size[0];
    const padWy = pr >= 45_000 && pr <= 135_000 ? pad.size[0] : pad.size[1];

    if (normX >= normY) {
      const hw = clamp(padWy * 0.34, 90_000, 320_000);
      const ex = dx >= 0 ? bx1 : bx0;
      const fx0 = dx >= 0 ? ex - tabIn : ex - tabOut;
      const fx1 = dx >= 0 ? ex + tabOut : ex + tabIn;
      meshes[MAT_METAL_SILVER].addBox(fx0, pad.pos[1] - hw, 5_000, fx1, pad.pos[1] + hw, tabH, xform);
    } else {
      const hw = clamp(padWx * 0.34, 90_000, 320_000);
      const ey = dy >= 0 ? by1 : by0;
      const fy0 = dy >= 0 ? ey - tabIn : ey - tabOut;
      const fy1 = dy >= 0 ? ey + tabOut : ey + tabIn;
      meshes[MAT_METAL_SILVER].addBox(pad.pos[0] - hw, fy0, 5_000, pad.pos[0] + hw, fy1, tabH, xform);
    }
  }

  // Brushed silver metal RF shield can sitting cleanly atop the carrier PCB.
  // For elongated RF modules (e.g., ESP32-WROOM), leave the pad-free PCB antenna end exposed.
  const margin = clamp(Math.min(bw, bh) * 0.055, 220_000, 1_100_000);
  let canX0 = bx0 + margin;
  let canY0 = by0 + margin;
  let canX1 = bx1 - margin;
  let canY1 = by1 - margin;

  if (bh > bw * 1.15 && smdEdgePads.length >= 6) {
    const antZone = bh * 0.22;
    const topZonePads = smdEdgePads.filter((p) => p.pos[1] > by1 - antZone).length;
    const botZonePads = smdEdgePads.filter((p) => p.pos[1] < by0 + antZone).length;
    if (topZonePads === 0 && botZonePads > 0) {
      canY1 = by1 - Math.round(bh * 0.24);
    } else if (botZonePads === 0 && topZonePads > 0) {
      canY0 = by0 + Math.round(bh * 0.24);
    }
  } else if (bw > bh * 1.15 && smdEdgePads.length >= 6) {
    const antZone = bw * 0.22;
    const rightZonePads = smdEdgePads.filter((p) => p.pos[0] > bx1 - antZone).length;
    const leftZonePads = smdEdgePads.filter((p) => p.pos[0] < bx0 + antZone).length;
    if (rightZonePads === 0 && leftZonePads > 0) {
      canX1 = bx1 - Math.round(bw * 0.24);
    } else if (leftZonePads === 0 && rightZonePads > 0) {
      canX0 = bx0 + Math.round(bw * 0.24);
    }
  }

  // Ensure valid non-degenerate shield can bounds
  if (canX1 - canX0 < 600_000) {
    canX0 = bx0 + Math.min(margin, bw * 0.12);
    canX1 = bx1 - Math.min(margin, bw * 0.12);
  }
  if (canY1 - canY0 < 600_000) {
    canY0 = by0 + Math.min(margin, bh * 0.12);
    canY1 = by1 - Math.min(margin, bh * 0.12);
  }

  const canBevel = clamp(Math.min(canX1 - canX0, canY1 - canY0) * 0.04, 80_000, 320_000);
  meshes[MAT_METAL_SILVER].addBeveledBox(
    canX0,
    canY0,
    carrierH + 5_000,
    canX1,
    canY1,
    H,
    canBevel,
    0,
    xform,
  );

  // Pin-1 laser dot on top of shield can
  const pin1 = findPin1Pad(comp);
  const markR = clamp(Math.min(canX1 - canX0, canY1 - canY0) * 0.045, 160_000, 520_000);
  const mx = pin1
    ? clamp(pin1.pos[0], canX0 + canBevel + markR * 1.5, canX1 - canBevel - markR * 1.5)
    : canX0 + canBevel + markR * 1.8;
  const my = pin1
    ? clamp(pin1.pos[1], canY0 + canBevel + markR * 1.5, canY1 - canBevel - markR * 1.5)
    : canY1 - canBevel - markR * 1.8;
  meshes[MAT_PIN1_MARK].addCylinder(mx, my, markR, H + 5_000, H + 35_000, 12, xform);
}

// ---------------------------------------------------------------------------
// Archetype 5: BgaPackage (Interposer + Dark Overmold + Pin-A1 + Solder Balls)
// ---------------------------------------------------------------------------

function buildBgaPackage(
  meshes: PrimMesh[],
  comp: ComponentIr,
  cls: ClassifiedComponent,
  xform: LocalTransform,
): void {
  const body = effectiveBodyRect(comp);
  const bx0 = body[0];
  const by0 = body[1];
  const bx1 = body[2];
  const by1 = body[3];
  const bw = bx1 - bx0;
  const bh = by1 - by0;
  const H = cls.heightNm;

  const ballH = clamp(Math.round(H * 0.28), 140_000, 450_000);
  const subH = clamp(Math.round(H * 0.22), 120_000, 380_000);
  const overZ0 = ballH + subH + 5_000;

  // Solder ball columns at every pad (3-ring barrel/sphere approximation)
  for (const pad of comp.pads ?? []) {
    if ((pad.hole_type ?? "none") === "npth") continue;
    const minPad = Math.min(pad.size[0], pad.size[1]);
    const rEq = clamp(minPad * 0.56, 75_000, ballH * 0.58);
    const rPole = rEq * 0.72;
    const sides = 10;
    const makeBallRing = (r: number): [number, number][] => {
      const pts: [number, number][] = [];
      for (let i = 0; i < sides; i++) {
        const ang = (i * 2 * Math.PI) / sides;
        pts.push([pad.pos[0] + r * Math.cos(ang), pad.pos[1] + r * Math.sin(ang)]);
      }
      return pts;
    };
    meshes[MAT_METAL_SILVER].addLoftedRings(
      [
        { z: 5_000, pts: makeBallRing(rPole) },
        { z: ballH * 0.5, pts: makeBallRing(rEq) },
        { z: ballH - 5_000, pts: makeBallRing(rPole) },
      ],
      xform,
    );
  }

  // Substrate interposer (FR4_Green)
  meshes[MAT_FR4_GREEN].addBox(bx0, by0, ballH, bx1, by1, ballH + subH, xform);

  // Dark overmold cap (IC_Charcoal)
  const inset = clamp(Math.min(bw, bh) * 0.03, 40_000, 220_000);
  const bevelTop = clamp(Math.min(bw, bh) * 0.04, 40_000, 200_000);
  meshes[MAT_IC_CHARCOAL].addBeveledBox(
    bx0 + inset,
    by0 + inset,
    overZ0,
    bx1 - inset,
    by1 - inset,
    Math.max(overZ0 + 100_000, H),
    bevelTop,
    0,
    xform,
  );

  // Pin-A1 dot
  const pinA1 =
    (comp.pads ?? []).find((p) => p.id.toUpperCase() === "A1") ?? findPin1Pad(comp);
  const markR = clamp(Math.min(bw, bh) * 0.06, 120_000, 420_000);
  const margin = inset + bevelTop + markR * 1.4;
  const mx = pinA1
    ? clamp(pinA1.pos[0], bx0 + margin, bx1 - margin)
    : bx0 + margin;
  const my = pinA1
    ? clamp(pinA1.pos[1], by0 + margin, by1 - margin)
    : by1 - margin;
  const topZ = Math.max(overZ0 + 100_000, H);
  meshes[MAT_PIN1_MARK].addCylinder(mx, my, markR, topZ + 5_000, topZ + 35_000, 10, xform);
}

// ---------------------------------------------------------------------------
// Archetype 6: ElectrolyticCan (Baseplate + 16-gon Aluminum Cylinder + Cathode Stripe)
// ---------------------------------------------------------------------------

function buildElectrolyticCan(
  meshes: PrimMesh[],
  comp: ComponentIr,
  cls: ClassifiedComponent,
  xform: LocalTransform,
): void {
  const body = effectiveBodyRect(comp);
  const bcx = (body[0] + body[2]) / 2;
  const bcy = (body[1] + body[3]) / 2;
  const bw = body[2] - body[0];
  const bh = body[3] - body[1];
  const H = cls.heightNm;

  const baseH = clamp(Math.round(H * 0.12), 350_000, 900_000);
  const hw = bw * 0.5;
  const hh = bh * 0.5;
  const ch = Math.min(hw, hh) * 0.28;

  // Polarized chamfered baseplate (chamfers on +X anode side)
  const baseRing: [number, number][] = [
    [bcx - hw, bcy - hh],
    [bcx + hw - ch, bcy - hh],
    [bcx + hw, bcy - hh + ch],
    [bcx + hw, bcy + hh - ch],
    [bcx + hw - ch, bcy + hh],
    [bcx - hw, bcy + hh],
  ];
  meshes[MAT_PLASTIC_BLACK].addLoftedRings(
    [
      { z: 5_000, pts: baseRing },
      { z: baseH, pts: baseRing },
    ],
    xform,
  );

  // 16-gon aluminum cylinder with subtle rolled top rim
  const canR = Math.max(400_000, Math.min(bw, bh) * 0.45);
  meshes[MAT_ALUM_CAN].addCylinder(
    bcx,
    bcy,
    canR,
    baseH + 5_000,
    H,
    16,
    xform,
    0.05,
  );

  // Cathode polarity stripe on top of can
  const catPad = findCathodePad(comp);
  let catAngle = Math.PI; // default -X
  if (catPad) {
    const dx = catPad.pos[0] - bcx;
    const dy = catPad.pos[1] - bcy;
    if (Math.hypot(dx, dy) > 10_000) {
      catAngle = Math.atan2(dy, dx);
    }
  }
  const topR = canR * 0.93;
  const arcHalf = (55 * Math.PI) / 180;
  const arcSteps = 6;
  const stripeRing: [number, number][] = [];
  for (let i = 0; i <= arcSteps; i++) {
    const ang = catAngle - arcHalf + (2 * arcHalf * i) / arcSteps;
    stripeRing.push([bcx + topR * Math.cos(ang), bcy + topR * Math.sin(ang)]);
  }
  meshes[MAT_PLASTIC_BLACK].addLoftedRings(
    [
      { z: H + 5_000, pts: stripeRing },
      { z: H + 35_000, pts: stripeRing },
    ],
    xform,
  );
}

// ---------------------------------------------------------------------------
// Archetype 7: UsbCReceptacle (Closed Thick-Walled Hollow Shell + Mid-Tongue + Shield Legs)
// ---------------------------------------------------------------------------

function buildUsbCReceptacle(
  meshes: PrimMesh[],
  comp: ComponentIr,
  cls: ClassifiedComponent,
  boardThicknessNm: number,
  xform: LocalTransform,
): void {
  const body = effectiveBodyRect(comp);
  const bcx = (body[0] + body[2]) / 2;
  const bcy = (body[1] + body[3]) / 2;
  const bw = body[2] - body[0];
  const bh = body[3] - body[1];
  const H = cls.heightNm;

  // Determine mating opening direction (+v in canonical frame)
  // Signal SMD pads sit toward the REAR (-v); cavity opens away from signal pads.
  const smdPads = (comp.pads ?? []).filter((p) => (p.hole_type ?? "none") === "none");
  let rotQuad: 0 | 1 | 2 | 3 = 2; // default: wider along X, opens toward -Y
  if (bw >= bh) {
    let avgDy = 0;
    for (const p of smdPads) avgDy += p.pos[1] - bcy;
    // If signal pads are at +Y, open toward -Y (rotQuad=2); if at -Y, open toward +Y (rotQuad=0)
    rotQuad = avgDy >= 0 ? 2 : 0;
  } else {
    let avgDx = 0;
    for (const p of smdPads) avgDx += p.pos[0] - bcx;
    // If signal pads are at -X, open toward +X (rotQuad=3); if at +X, open toward -X (rotQuad=1)
    rotQuad = avgDx <= 0 ? 3 : 1;
  }

  const shellW = rotQuad === 0 || rotQuad === 2 ? bw : bh;
  const shellD = rotQuad === 0 || rotQuad === 2 ? bh : bw;
  const frame = makeFrame2D(bcx, bcy, rotQuad);

  const z0 = 80_000;
  const z1 = Math.max(z0 + 800_000, H);
  const shellH = z1 - z0;
  const tWall = clamp(Math.min(shellW, shellH) * 0.11, 200_000, 360_000);
  const chOut = clamp(shellH * 0.28, 250_000, Math.min(shellW * 0.25, shellH * 0.40));
  const chIn = Math.max(80_000, chOut - tWall * 0.6);

  // Build 8-vertex chamfered stadium loop in (u, z) plane, CCW viewed from +v toward -v
  // (Recall e_z × e_u = +e_v, so (-u, z0) -> (-u, z1) -> (+u, z1) -> (+u, z0) faces +v!)
  const makeStadiumLoop = (
    vCoord: number,
    hu: number,
    zlo: number,
    zhi: number,
    ch: number,
  ): [number, number, number][] => {
    const uz: [number, number][] = [
      [-hu + ch, zlo],
      [-hu, zlo + ch],
      [-hu, zhi - ch],
      [-hu + ch, zhi],
      [hu - ch, zhi],
      [hu, zhi - ch],
      [hu, zlo + ch],
      [hu - ch, zlo],
    ];
    return uz.map(([u, z]) => {
      const [lx, ly] = frame(u, vCoord);
      return [lx, ly, z];
    });
  };

  const huOut = shellW * 0.5;
  const huIn = Math.max(400_000, huOut - tWall);
  const vBack = -shellD * 0.5;
  const vFront = shellD * 0.5;
  const vInnerBack = vBack + tWall;

  // Closed thick-walled hollow metal shell cavity
  meshes[MAT_METAL_SILVER].addHollowShell(
    makeStadiumLoop(vBack, huOut, z0, z1, chOut),
    makeStadiumLoop(vFront, huOut, z0, z1, chOut),
    makeStadiumLoop(vFront, huIn, z0 + tWall, z1 - tWall, chIn),
    makeStadiumLoop(vInnerBack, huIn, z0 + tWall, z1 - tWall, chIn),
    xform,
  );

  // Black mid-tongue centered inside the hollow cavity
  const tongueW = Math.max(400_000, huIn * 1.45);
  const tongueThick = clamp(shellH * 0.22, 450_000, 720_000);
  const zMid = (z0 + z1) * 0.5;
  addFramedBox(
    meshes[MAT_PLASTIC_BLACK],
    frame,
    -tongueW * 0.5,
    vInnerBack + 40_000,
    zMid - tongueThick * 0.5,
    tongueW * 0.5,
    vFront - clamp(shellD * 0.08, 200_000, 600_000),
    zMid + tongueThick * 0.5,
    xform,
  );

  // Shield legs (PTH/NPTH shield tabs or 4 corner posts)
  const shieldPads = (comp.pads ?? []).filter(
    (p) => (p.hole_type ?? "none") !== "none" || p.id.toUpperCase().startsWith("S") || p.id.toUpperCase().startsWith("SH"),
  );
  const legTopZ = z0 - 10_000; // 10 µm below shell bottom -> zero coincident edges
  const thtLegBotZ = -(boardThicknessNm + 2 * COPPER_THICKNESS_NM + 1_200_000);

  if (shieldPads.length > 0) {
    for (const sp of shieldPads) {
      const legW = clamp(sp.size[0] * 0.55, 220_000, 750_000);
      const legH = clamp(sp.size[1] * 0.55, 220_000, 1_400_000);
      const zBot = (sp.hole_type ?? "none") !== "none" ? thtLegBotZ : 5_000;
      meshes[MAT_METAL_SILVER].addBox(
        sp.pos[0] - legW * 0.5,
        sp.pos[1] - legH * 0.5,
        zBot,
        sp.pos[0] + legW * 0.5,
        sp.pos[1] + legH * 0.5,
        legTopZ,
        xform,
      );
    }
  } else {
    const legOffU = huOut - 350_000;
    const legOffV = shellD * 0.32;
    for (const su of [-1, 1]) {
      for (const sv of [-1, 1]) {
        addFramedBox(
          meshes[MAT_METAL_SILVER],
          frame,
          su * legOffU - 180_000,
          sv * legOffV - 300_000,
          5_000,
          su * legOffU + 180_000,
          sv * legOffV + 300_000,
          legTopZ,
          xform,
        );
      }
    }
  }
}

// ---------------------------------------------------------------------------
// Archetype 8: HeaderJstTerminal (Plastic Insulator/Shroud + Gold 0.64x0.64 mm Posts)
// ---------------------------------------------------------------------------

function buildHeaderJstTerminal(
  meshes: PrimMesh[],
  comp: ComponentIr,
  cls: ClassifiedComponent,
  boardThicknessNm: number,
  xform: LocalTransform,
): void {
  const body = effectiveBodyRect(comp);
  const bx0 = body[0];
  const by0 = body[1];
  const bx1 = body[2];
  const by1 = body[3];
  const bw = bx1 - bx0;
  const bh = by1 - by0;
  const H = cls.heightNm;

  const isThtComp = (comp.mount_type ?? "").toLowerCase() === "tht";
  const thtTailBotZ = -(boardThicknessNm + 2 * COPPER_THICKNESS_NM + 3_000_000); // -3.0 mm through board

  if (cls.headerKind === "jst") {
    // Hollow vertical ivory shroud cavity (watertight addHollowShell opening upward +Z)
    const wall = clamp(Math.min(bw, bh) * 0.14, 300_000, 750_000);
    const floorH = clamp(Math.round(H * 0.24), 450_000, 1_200_000);
    const ob: [number, number, number][] = [
      [bx0, by0, 10_000],
      [bx1, by0, 10_000],
      [bx1, by1, 10_000],
      [bx0, by1, 10_000],
    ];
    const of: [number, number, number][] = [
      [bx0, by0, H],
      [bx1, by0, H],
      [bx1, by1, H],
      [bx0, by1, H],
    ];
    const inf: [number, number, number][] = [
      [bx0 + wall, by0 + wall, H],
      [bx1 - wall, by0 + wall, H],
      [bx1 - wall, by1 - wall, H],
      [bx0 + wall, by1 - wall, H],
    ];
    const inb: [number, number, number][] = [
      [bx0 + wall, by0 + wall, floorH],
      [bx1 - wall, by0 + wall, floorH],
      [bx1 - wall, by1 - wall, floorH],
      [bx0 + wall, by1 - wall, floorH],
    ];
    if (bx1 - bx0 > wall * 2.4 && by1 - by0 > wall * 2.4) {
      meshes[MAT_PLASTIC_IVORY].addHollowShell(ob, of, inf, inb, xform);
    } else {
      meshes[MAT_PLASTIC_IVORY].addBox(bx0, by0, 10_000, bx1, by1, H, xform);
    }
  } else if (cls.headerKind === "terminal") {
    // Screw terminal housing + silver screw heads
    meshes[MAT_PLASTIC_BLACK].addBox(bx0, by0, 10_000, bx1, by1, H, xform);
    const screwR = clamp(Math.min(bw, bh) * 0.18, 450_000, 1_300_000);
    for (const pad of comp.pads ?? []) {
      if ((pad.hole_type ?? "none") === "npth") continue;
      meshes[MAT_METAL_SILVER].addCylinder(
        pad.pos[0],
        pad.pos[1],
        screwR,
        H + 5_000,
        H + 140_000,
        12,
        xform,
      );
    }
  } else {
    // Classic 2.54 mm / fine-pitch pin header black insulator base
    const insH = clamp(2_540_000, 1_200_000, Math.max(1_300_000, Math.round(H * 0.40)));
    meshes[MAT_PLASTIC_BLACK].addBox(bx0, by0, 10_000, bx1, by1, insH, xform);
  }

  // Gold posts / contacts at electrical pads:
  // - Only emit tall vertical posts (zTop = H) for genuine pin headers (PTH / THT / explicit header).
  // - Never emit 8.5 mm spikes or back-side tails on SMD connectors (JST / Molex / SH1.0 / GH1.25 / FPC / SD).
  const fp = (comp.footprint_name ?? "").toLowerCase();
  const val = (comp.value ?? "").toLowerCase();
  const hay = `${fp} ${val}`;
  const smdPadCount = (comp.pads ?? []).filter((p) => (p.hole_type ?? "none") === "none").length;
  const pthPadCount = (comp.pads ?? []).filter((p) => (p.hole_type ?? "none") === "pth").length;
  const isSmdConnector =
    (cls.headerKind === "jst" ||
      hay.includes("jst") ||
      hay.includes("molex") ||
      hay.includes("sh1.0") ||
      hay.includes("gh1.25") ||
      hay.includes("fpc") ||
      hay.includes("ffc") ||
      hay.includes("tf-smd") ||
      hay.includes("sd") ||
      hay.includes("sim") ||
      hay.includes("card")) &&
    (smdPadCount > pthPadCount || (!isThtComp && pthPadCount === 0));

  for (const pad of comp.pads ?? []) {
    if ((pad.hole_type ?? "none") === "npth") continue;
    const minPad = Math.min(pad.size[0], pad.size[1]);
    const postW = clamp(minPad * 0.72, 240_000, 640_000);
    const padIsPth = (pad.hole_type ?? "none") === "pth";
    const isTallPinHeaderPost =
      cls.headerKind === "pin_header" &&
      !isSmdConnector &&
      (padIsPth || isThtComp || fp.includes("header"));
    const zBot = !isSmdConnector && (padIsPth || isThtComp) ? thtTailBotZ : 5_000;
    let zTop: number;
    if (isSmdConnector) {
      zTop = Math.min(1_200_000, Math.max(400_000, Math.round(H * 0.45)));
    } else if (cls.headerKind === "jst") {
      zTop = Math.min(1_200_000, Math.max(450_000, Math.round(H * 0.60)));
    } else if (cls.headerKind === "terminal") {
      zTop = Math.max(500_000, Math.round(H * 0.35));
    } else if (isTallPinHeaderPost) {
      zTop = H;
    } else {
      zTop = Math.min(1_200_000, Math.max(450_000, Math.round(H * 0.45)));
    }
    meshes[MAT_GOLD_PIN].addBox(
      pad.pos[0] - postW * 0.5,
      pad.pos[1] - postW * 0.5,
      zBot,
      pad.pos[0] + postW * 0.5,
      pad.pos[1] + postW * 0.5,
      zTop,
      xform,
    );
  }
}

// ---------------------------------------------------------------------------
// Archetype 9a: TactSwitch (Base + Metal Cover + Corner Tabs + Cylindrical Actuator)
// ---------------------------------------------------------------------------

function buildTactSwitch(
  meshes: PrimMesh[],
  comp: ComponentIr,
  cls: ClassifiedComponent,
  boardThicknessNm: number,
  xform: LocalTransform,
): void {
  const body = effectiveBodyRect(comp);
  const bx0 = body[0];
  const by0 = body[1];
  const bx1 = body[2];
  const by1 = body[3];
  const bcx = (bx0 + bx1) / 2;
  const bcy = (by0 + by1) / 2;
  const bw = bx1 - bx0;
  const bh = by1 - by0;
  const H = cls.heightNm;

  const baseH = clamp(Math.round(H * 0.54), 1_000_000, Math.max(1_200_000, H - 700_000));
  const coverH = 180_000;

  // Switch plastic base
  meshes[MAT_PLASTIC_BLACK].addBox(bx0, by0, 10_000, bx1, by1, baseH, xform);

  // Metal retainer cover plate on top of base
  const inset = clamp(Math.min(bw, bh) * 0.04, 50_000, 200_000);
  meshes[MAT_METAL_SILVER].addBox(
    bx0 + inset,
    by0 + inset,
    baseH + 5_000,
    bx1 - inset,
    by1 - inset,
    baseH + coverH,
    xform,
  );

  // Corner tabs / terminals at pads
  const thtTailBotZ = -(boardThicknessNm + 2 * COPPER_THICKNESS_NM + 2_500_000);
  const tabTopZ = Math.min(baseH * 0.45, 700_000);
  for (const pad of comp.pads ?? []) {
    if ((pad.hole_type ?? "none") === "npth") continue;
    const tw = clamp(pad.size[0] * 0.65, 250_000, 950_000);
    const th = clamp(pad.size[1] * 0.65, 250_000, 950_000);
    const zBot = (pad.hole_type ?? "none") === "pth" ? thtTailBotZ : 5_000;
    meshes[MAT_METAL_SILVER].addBox(
      pad.pos[0] - tw * 0.5,
      pad.pos[1] - th * 0.5,
      zBot,
      pad.pos[0] + tw * 0.5,
      pad.pos[1] + th * 0.5,
      tabTopZ,
      xform,
    );
  }

  // Cylindrical button actuator (16-gon)
  const btnR = clamp(Math.min(bw, bh) * 0.28, 500_000, 1_900_000);
  const actZ0 = baseH + coverH + 8_000;
  meshes[MAT_PLASTIC_BLACK].addCylinder(
    bcx,
    bcy,
    btnR,
    actZ0,
    Math.max(actZ0 + 350_000, H),
    16,
    xform,
    0.08,
  );
}

// ---------------------------------------------------------------------------
// Archetype 9b: Crystal (Ceramic Base + Corner Pads + Beveled Metal Hermetic Lid)
// ---------------------------------------------------------------------------

function buildCrystal(
  meshes: PrimMesh[],
  comp: ComponentIr,
  cls: ClassifiedComponent,
  xform: LocalTransform,
): void {
  const body = effectiveBodyRect(comp);
  const bx0 = body[0];
  const by0 = body[1];
  const bx1 = body[2];
  const by1 = body[3];
  const bw = bx1 - bx0;
  const bh = by1 - by0;
  const H = cls.heightNm;

  const baseH = clamp(Math.round(H * 0.46), 180_000, Math.max(220_000, H - 200_000));

  // Ceramic base
  meshes[MAT_CAP_CERAMIC_TAN].addBox(bx0, by0, 15_000, bx1, by1, baseH, xform);

  // Corner metallization tabs
  for (const pad of comp.pads ?? []) {
    if ((pad.hole_type ?? "none") === "npth") continue;
    const tw = clamp(pad.size[0] * 0.55, 180_000, 650_000);
    const th = clamp(pad.size[1] * 0.55, 180_000, 650_000);
    meshes[MAT_METAL_SILVER].addBox(
      pad.pos[0] - tw * 0.5,
      pad.pos[1] - th * 0.5,
      5_000,
      pad.pos[0] + tw * 0.5,
      pad.pos[1] + th * 0.5,
      Math.max(60_000, baseH - 12_000),
      xform,
    );
  }

  // Beveled metal hermetic lid
  const lidInset = clamp(Math.min(bw, bh) * 0.055, 50_000, 200_000);
  const lidBevel = clamp(Math.min(bw, bh) * 0.06, 50_000, 180_000);
  meshes[MAT_METAL_SILVER].addBeveledBox(
    bx0 + lidInset,
    by0 + lidInset,
    baseH + 5_000,
    bx1 - lidInset,
    by1 - lidInset,
    H,
    lidBevel,
    0,
    xform,
  );
}

// ---------------------------------------------------------------------------
// Copper Feature Watertight Prisms (Pads, Vias, Tracks)
// ---------------------------------------------------------------------------

function addCopperPadPrism(
  mesh: PrimMesh,
  comp: ComponentIr,
  pad: PadIr,
  z0Nm: number,
  z1Nm: number,
): void {
  const center = padWorldPosNm(comp, pad);
  const shape = (pad.shape ?? "rect").toLowerCase();
  if (shape === "circle") {
    const r = Math.min(pad.size[0], pad.size[1]) * 0.5;
    const poly = regularPolygonCcw(center[0], center[1], r, 12);
    mesh.addWorldPolygonPrism(poly, [], z0Nm, z1Nm);
    return;
  }
  const hw = pad.size[0] * 0.5;
  const hh = pad.size[1] * 0.5;
  const rot = padWorldRotMdeg(comp, pad);
  const localCorners: Pt2[] = [
    [-hw, -hh],
    [hw, -hh],
    [hw, hh],
    [-hw, hh],
  ];
  const worldCorners: Pt2[] = localCorners.map((c) => {
    const rc = rotatePtNm(c, rot);
    return [center[0] + rc[0], center[1] + rc[1]];
  });
  mesh.addWorldPolygonPrism(worldCorners, [], z0Nm, z1Nm);
}

function addCopperTrackPrism(
  mesh: PrimMesh,
  a: Pt2,
  b: Pt2,
  widthNm: number,
  z0Nm: number,
  z1Nm: number,
): void {
  const hw = Math.max(10_000, Math.round(widthNm * 0.5));
  const dx = b[0] - a[0];
  const dy = b[1] - a[1];
  const len = Math.hypot(dx, dy);
  if (len < 100) {
    const poly = regularPolygonCcw(a[0], a[1], hw, 8);
    mesh.addWorldPolygonPrism(poly, [], z0Nm, z1Nm);
    return;
  }
  const ux = dx / len;
  const uy = dy / len;
  const px = Math.round(-uy * hw);
  const py = Math.round(ux * hw);
  const ex = Math.round(ux * hw * 0.45);
  const ey = Math.round(uy * hw * 0.45);
  const ax = a[0] - ex;
  const ay = a[1] - ey;
  const bx = b[0] + ex;
  const by = b[1] + ey;
  const corners: Pt2[] = [
    [ax - px, ay - py],
    [bx - px, by - py],
    [bx + px, by + py],
    [ax + px, ay + py],
  ];
  mesh.addWorldPolygonPrism(corners, [], z0Nm, z1Nm);
}

// ---------------------------------------------------------------------------
// Main Exporter: `exportGltfDetailed`
// ---------------------------------------------------------------------------

/**
 * Place an imported model's triangles: model space -> footprint local (KiCad model transform, mm)
 * -> world via the same rigid Top/Bottom transform as the procedural archetypes (det = +1).
 */
export function placeExternalModel(
  ext: ResolvedComponentModel,
  xform: LocalTransform | undefined,
  meshFor: (mat: ModelMaterial) => PrimMesh,
): number {
  const mesh = ext.mesh;
  if (!mesh) return 0;
  const flip = affineFlipsWinding(ext.toLocal);
  let tris = 0;
  for (const g of mesh.groups) {
    const target = meshFor(mesh.materials[g.material]);
    const P = g.positions;
    for (let i = 0; i < P.length; i += 9) {
      const w: Vec3[] = [];
      for (let k = 0; k < 9; k += 3) {
        const l = applyAffine(ext.toLocal, P[i + k], P[i + k + 1], P[i + k + 2]);
        w.push(transformLocalNmToWorldM(l[0] * 1e6, l[1] * 1e6, l[2] * 1e6, xform));
      }
      target.pushTri(w[0], w[1], w[2], flip);
      tris++;
    }
  }
  return tris;
}

export function exportGltfDetailed(
  board: BoardIrV1,
  options: GltfExportOptions = {},
): GltfExportResult {
  if (!board.outline || !board.outline.outer || board.outline.outer.length < 3) {
    throw new Error("board_ir_v1 requires a valid outline.outer polygon (>= 3 vertices) for glTF export");
  }

  if (options.gltf_parts || options.parts) {
    return exportGltfDetailedParts(board, options);
  }

  const includeCopper = options.include_copper ?? true;
  const includeTracks = options.include_tracks ?? true;
  const layerGroups = options.layer_groups ?? false;

  const outline = board.outline;
  const thicknessNm = Math.max(100_000, Math.round(outline.thickness_nm || 1_600_000));
  const halfT = Math.trunc(thicknessNm / 2);
  const zTopCu = halfT + COPPER_THICKNESS_NM;
  const zBotCu = -halfT - COPPER_THICKNESS_NM;

  interface PrimitiveBucket {
    matIdx: number;
    mesh: PrimMesh;
    extras?: Record<string, unknown>;
  }

  // Deterministic sorted component list
  const components = [...(board.components ?? [])].sort((a, b) =>
    a.refdes < b.refdes ? -1 : a.refdes > b.refdes ? 1 : 0,
  );

  const buckets: PrimitiveBucket[] = [];
  let layerSummaries: LayerSummaryInfo[] | undefined;

  // Component builders write into a 12-material PrimMesh array
  const legacyMeshes: PrimMesh[] = layerGroups
    ? []
    : Array.from({ length: NUM_MATERIALS }, () => new PrimMesh());
  const topCompMeshes: PrimMesh[] = layerGroups
    ? Array.from({ length: NUM_MATERIALS }, () => new PrimMesh())
    : [];
  const botCompMeshes: PrimMesh[] = layerGroups
    ? Array.from({ length: NUM_MATERIALS }, () => new PrimMesh())
    : [];

  if (!layerGroups) {
    // 1. Watertight FR-4 PCB Substrate prism with cutouts
    legacyMeshes[MAT_FR4_GREEN].addWorldPolygonPrism(
      outline.outer,
      outline.cutouts ?? [],
      -halfT,
      halfT,
    );

    // 2. Copper pads, vias, and outer-layer tracks (all thin closed 3D prisms)
    if (includeCopper) {
      for (const comp of components) {
        for (const pad of comp.pads ?? []) {
          if (padOccupiesTop(pad, comp.side)) {
            addCopperPadPrism(legacyMeshes[MAT_COPPER_ENIG], comp, pad, halfT + 2_000, zTopCu);
          }
          if (padOccupiesBottom(pad, comp.side)) {
            addCopperPadPrism(legacyMeshes[MAT_COPPER_ENIG], comp, pad, zBotCu, -halfT - 2_000);
          }
        }
      }

      const vias = board.all_vias ?? board.vias ?? [];
      for (const via of vias) {
        const r = Math.max(50_000, Math.round((via.outer_dia_nm || 450_000) * 0.5));
        const startL = via.start_layer ?? "top";
        const endL = via.end_layer ?? "bottom";
        const onTop = isTopLayer(startL) || isTopLayer(endL);
        const onBot = isBottomLayer(startL) || isBottomLayer(endL);
        if (onTop) {
          const poly = regularPolygonCcw(via.pos[0], via.pos[1], r, 10);
          legacyMeshes[MAT_COPPER_ENIG].addWorldPolygonPrism(poly, [], halfT + 4_000, zTopCu + 2_000);
        }
        if (onBot) {
          const poly = regularPolygonCcw(via.pos[0], via.pos[1], r, 10);
          legacyMeshes[MAT_COPPER_ENIG].addWorldPolygonPrism(poly, [], zBotCu - 2_000, -halfT - 4_000);
        }
      }

      if (includeTracks) {
        for (const trk of board.tracks ?? []) {
          if (isTopLayer(trk.layer)) {
            addCopperTrackPrism(
              legacyMeshes[MAT_COPPER_ENIG],
              trk.a,
              trk.b,
              trk.width_nm,
              halfT + 1_000,
              zTopCu - 2_000,
            );
          } else if (isBottomLayer(trk.layer)) {
            addCopperTrackPrism(
              legacyMeshes[MAT_COPPER_ENIG],
              trk.a,
              trk.b,
              trk.width_nm,
              zBotCu + 2_000,
              -halfT - 1_000,
            );
          }
        }
      }
    }
  } else {
    // Layer-grouped 3D build: FR-4 + all physical copper layers (1L/2L/4L/6L/8L) + pours + via barrels + Top/Bot components
    const fr4Mesh = new PrimMesh();
    fr4Mesh.addWorldPolygonPrism(
      outline.outer,
      outline.cutouts ?? [],
      -halfT,
      halfT,
    );
    buckets.push({
      matIdx: MAT_FR4_GREEN,
      mesh: fr4Mesh,
      extras: { group: "fr4", zCenterM: 0 },
    });

    const stackup = computeStackupLayers(board);
    const layerByKey = new Map<LayerKey, number>();
    for (const l of stackup) layerByKey.set(l.key, l.index);
    const resolveLayerIdx = (name?: string, fallbackIdx = 0): number => {
      const k = normalizeLayerKey(name);
      const found = layerByKey.get(k);
      if (typeof found === "number") return found;
      return Math.max(0, Math.min(stackup.length - 1, fallbackIdx));
    };

    const copperMeshes = stackup.map(() => new PrimMesh());
    const pourMeshes = stackup.map(() => new PrimMesh());
    const trackCounts = stackup.map(() => 0);
    const padCounts = stackup.map(() => 0);
    const pourCounts = stackup.map(() => 0);
    const pourNetSets = stackup.map(() => new Set<string>());
    const viaCounts = stackup.map(() => 0);
    const viaSpanMeshes = new Map<
      string,
      { startIdx: number; endIdx: number; mesh: PrimMesh }
    >();

    if (includeCopper) {
      const topIdx = 0;
      const botIdx = stackup.length - 1;

      // Pads on outer layers + PTH annular rings on inner layers
      for (const comp of components) {
        for (const pad of comp.pads ?? []) {
          const isPth = pad.hole_type === "pth";
          if (padOccupiesTop(pad, comp.side)) {
            const L = stackup[topIdx];
            addCopperPadPrism(copperMeshes[topIdx], comp, pad, L.z0Nm + 1_000, L.z1Nm);
            padCounts[topIdx]++;
          }
          if (botIdx > 0 && padOccupiesBottom(pad, comp.side)) {
            const L = stackup[botIdx];
            addCopperPadPrism(copperMeshes[botIdx], comp, pad, L.z0Nm, L.z1Nm - 1_000);
            padCounts[botIdx]++;
          }
          if (isPth && stackup.length > 2) {
            for (let li = 1; li < botIdx; li++) {
              const L = stackup[li];
              addCopperPadPrism(copperMeshes[li], comp, pad, L.z0Nm, L.z1Nm);
              padCounts[li]++;
            }
          }
        }
      }

      // Vias: annular pads on every spanned copper layer + vertical copper barrels per (start, end) span
      const vias = board.all_vias ?? board.vias ?? [];
      for (const via of vias) {
        const rOuter = Math.max(50_000, Math.round((via.outer_dia_nm || 450_000) * 0.5));
        const rDrill = Math.max(30_000, Math.round((via.drill_nm || 200_000) * 0.5));
        const rBarrel = Math.max(45_000, Math.min(rOuter, Math.round(Math.max(rDrill + 35_000, rOuter * 0.62))));
        const idxA = resolveLayerIdx(via.start_layer ?? "top", topIdx);
        const idxB = resolveLayerIdx(via.end_layer ?? "bottom", botIdx);
        const sIdx = Math.min(idxA, idxB);
        const eIdx = Math.max(idxA, idxB);

        for (let li = sIdx; li <= eIdx; li++) {
          const L = stackup[li];
          const zPad = L.key === "top" ? L.z1Nm + 1_000 : L.key === "bottom" ? L.z0Nm - 1_000 : L.zCenterNm + 5_000;
          copperMeshes[li].addWorldCopperDisc(
            via.pos[0],
            via.pos[1],
            rOuter,
            zPad,
            8,
          );
          viaCounts[li]++;
        }

        if (eIdx > sIdx) {
          const spanKey = `${sIdx}_${eIdx}`;
          let entry = viaSpanMeshes.get(spanKey);
          if (!entry) {
            entry = { startIdx: sIdx, endIdx: eIdx, mesh: new PrimMesh() };
            viaSpanMeshes.set(spanKey, entry);
          }
          const zHi = stackup[sIdx].zCenterNm;
          const zLo = stackup[eIdx].zCenterNm;
          if (zHi - zLo > 1_000) {
            const barrelPoly = regularPolygonCcw(via.pos[0], via.pos[1], rBarrel, 6);
            entry.mesh.addWorldPolygonPrism(barrelPoly, [], zLo, zHi);
          }
        }
      }

      // All tracks across ALL layers (F.Cu, In1.Cu..In6.Cu, B.Cu)
      if (includeTracks) {
        for (const trk of board.tracks ?? []) {
          const li = resolveLayerIdx(trk.layer, topIdx);
          const L = stackup[li];
          const zTrk = L.key === "top" ? L.z1Nm - 2_000 : L.key === "bottom" ? L.z0Nm + 2_000 : L.zCenterNm + 3_000;
          copperMeshes[li].addWorldCopperTrackQuad(trk.a, trk.b, trk.width_nm, zTrk);
          trackCounts[li]++;
        }
      }

      // Copper pours & thermal spokes across ALL layers
      for (const pour of board.pours ?? []) {
        const li = resolveLayerIdx(pour.layer, topIdx);
        const L = stackup[li];
        const zPour0 = L.key === "top" ? L.z0Nm : L.key === "bottom" ? L.z0Nm + 10_000 : L.zCenterNm - 6_000;
        const zPour1 = L.key === "top" ? L.z1Nm - 10_000 : L.key === "bottom" ? L.z1Nm : L.zCenterNm - 2_000;
        const shapes = pour.shapes ?? [];
        if (shapes.length > 0) {
          pourCounts[li]++;
          if (pour.net) pourNetSets[li].add(pour.net);
          for (const sh of shapes) {
            if (!sh.outer || sh.outer.length < 3) continue;
            pourMeshes[li].addWorldCopperPourSheet(sh.outer, sh.holes ?? [], zPour0, zPour1);
          }
        }
        for (const sp of pour.spokes ?? []) {
          const sLi = resolveLayerIdx(sp.layer ?? pour.layer, li);
          const sL = stackup[sLi];
          const zSp = sL.key === "top" ? sL.z1Nm - 3_000 : sL.key === "bottom" ? sL.z0Nm + 3_000 : sL.zCenterNm + 2_000;
          copperMeshes[sLi].addWorldCopperTrackQuad(sp.a, sp.b, sp.width_nm, zSp);
        }
      }
    }

    layerSummaries = stackup.map((L, i) => ({
      key: L.key,
      label: L.label,
      shortLabel: L.shortLabel,
      index: i,
      zCenterM: nmToM(L.zCenterNm),
      colorHex: L.colorHex,
      colorLin: L.colorLin,
      trackCount: trackCounts[i],
      padCount: padCounts[i],
      pourCount: pourCounts[i],
      pourNets: Array.from(pourNetSets[i]).sort(),
      viaCount: viaCounts[i],
    }));

    for (let i = 0; i < stackup.length; i++) {
      const L = stackup[i];
      if (copperMeshes[i].indices.length > 0) {
        buckets.push({
          matIdx: MAT_COPPER_ENIG,
          mesh: copperMeshes[i],
          extras: {
            group: "copper",
            layerKey: L.key,
            layerIndex: i,
            label: L.label,
            zCenterM: nmToM(L.zCenterNm),
            colorHex: L.colorHex,
            colorLin: L.colorLin,
          },
        });
      }
      if (pourMeshes[i].indices.length > 0) {
        buckets.push({
          matIdx: MAT_COPPER_ENIG,
          mesh: pourMeshes[i],
          extras: {
            group: "pour",
            layerKey: L.key,
            layerIndex: i,
            label: `${L.label} Pour`,
            zCenterM: nmToM(L.zCenterNm),
            colorHex: L.colorHex,
            colorLin: L.colorLin,
          },
        });
      }
    }

    const sortedViaSpans = Array.from(viaSpanMeshes.entries()).sort((a, b) =>
      a[0] < b[0] ? -1 : a[0] > b[0] ? 1 : 0,
    );
    for (const [, entry] of sortedViaSpans) {
      if (entry.mesh.indices.length > 0) {
        buckets.push({
          matIdx: MAT_COPPER_ENIG,
          mesh: entry.mesh,
          extras: {
            group: "via",
            startIdx: entry.startIdx,
            endIdx: entry.endIdx,
            label: `Vias ${stackup[entry.startIdx].label}-${stackup[entry.endIdx].label}`,
          },
        });
      }
    }
  }

  // 3. Detailed procedural 3D components (all 9 closed-solid archetypes) or real imported models
  let componentCount = 0;
  let skippedCount = 0;
  const archetypeCounts: Record<string, number> = {};

  const modelRes = resolveModelsForBoard(board, options);
  const extMaterials: MaterialDef[] = [];
  const extMatIndex = new Map<string, number>();
  // matIdx -> [legacy/top mesh, bottom mesh]
  const extMeshes = new Map<number, { top: PrimMesh; bot: PrimMesh }>();
  const renderedExternal = new Set<string>();
  const extMaterialFor = (m: { name: string; baseColorFactor: [number, number, number, number]; metallicFactor: number; roughnessFactor: number }): number => {
    const key = `${m.baseColorFactor.join(",")}|${m.metallicFactor}|${m.roughnessFactor}`;
    const hit = extMatIndex.get(key);
    if (hit !== undefined) return hit;
    const idx = NUM_MATERIALS + extMaterials.length;
    const def: MaterialDef = {
      name: `Ext_${extMaterials.length}_${m.name.replace(/[^A-Za-z0-9_]/g, "_").slice(0, 32)}`,
      baseColorFactor: m.baseColorFactor,
      metallicFactor: m.metallicFactor,
      roughnessFactor: m.roughnessFactor,
    };
    if (m.baseColorFactor[3] < 0.99) def.alphaMode = "BLEND";
    extMaterials.push(def);
    extMatIndex.set(key, idx);
    extMeshes.set(idx, { top: new PrimMesh(), bot: new PrimMesh() });
    return idx;
  };

  for (const comp of components) {
    if (!isPhysicalComponent(comp)) {
      skippedCount++;
      continue;
    }

    const ext = modelRes.models.get(comp.refdes);
    if (ext && ext.mesh) {
      componentCount++;
      archetypeCounts.ExternalModel = (archetypeCounts.ExternalModel ?? 0) + 1;
      const bottomExt = isBottomSide(comp.side);
      placeExternalModel(ext, {
        compPos: comp.pos,
        compRotMdeg: comp.rot_mdeg ?? 0,
        isBottom: bottomExt,
        zSurfaceNm: bottomExt ? zBotCu : zTopCu,
      }, (mat) => {
        const e = extMeshes.get(extMaterialFor(mat))!;
        return bottomExt && layerGroups ? e.bot : e.top;
      });
      renderedExternal.add(comp.refdes);
      continue;
    }

    const cls = classifyComponent(comp);
    componentCount++;
    archetypeCounts[cls.archetype] = (archetypeCounts[cls.archetype] ?? 0) + 1;

    const bottom = isBottomSide(comp.side);
    const targetMeshes = layerGroups
      ? bottom
        ? botCompMeshes
        : topCompMeshes
      : legacyMeshes;
    const xform: LocalTransform = {
      compPos: comp.pos,
      compRotMdeg: comp.rot_mdeg ?? 0,
      isBottom: bottom,
      zSurfaceNm: bottom ? zBotCu : zTopCu,
    };

    switch (cls.archetype as ComponentArchetype) {
      case "ChipPassive":
        buildChipPassive(targetMeshes, comp, cls, xform);
        break;
      case "ChipLed":
        buildChipLed(targetMeshes, comp, cls, xform);
        break;
      case "GullwingIc":
        buildGullwingIc(targetMeshes, comp, cls, xform);
        break;
      case "LeadlessIc":
        buildLeadlessIc(targetMeshes, comp, cls, xform);
        break;
      case "RfShieldModule":
        buildRfShieldModule(targetMeshes, comp, cls, xform);
        break;
      case "BgaPackage":
        buildBgaPackage(targetMeshes, comp, cls, xform);
        break;
      case "ElectrolyticCan":
        buildElectrolyticCan(targetMeshes, comp, cls, xform);
        break;
      case "UsbCReceptacle":
        buildUsbCReceptacle(targetMeshes, comp, cls, thicknessNm, xform);
        break;
      case "HeaderJstTerminal":
        buildHeaderJstTerminal(targetMeshes, comp, cls, thicknessNm, xform);
        break;
      case "TactSwitch":
        buildTactSwitch(targetMeshes, comp, cls, thicknessNm, xform);
        break;
      case "Crystal":
        buildCrystal(targetMeshes, comp, cls, xform);
        break;
    }
  }

  // External (non-procedural, possibly open-surface) models get their own primitives tagged
  // `extras.external = true`, so watertightness proofs of procedural solids stay meaningful.
  const extEntries = [...extMeshes.entries()].sort((a, b) => a[0] - b[0]);

  if (!layerGroups) {
    for (let matIdx = 0; matIdx < NUM_MATERIALS; matIdx++) {
      const mesh = legacyMeshes[matIdx];
      if (mesh.indices.length > 0 && mesh.positions.length > 0) {
        buckets.push({ matIdx, mesh });
      }
    }
    for (const [matIdx, e] of extEntries) {
      if (e.top.indices.length > 0) buckets.push({ matIdx, mesh: e.top, extras: { external: true } });
    }
  } else {
    const zTopM = nmToM(zTopCu);
    const zBotM = nmToM(zBotCu);
    for (let matIdx = 0; matIdx < NUM_MATERIALS; matIdx++) {
      const m = topCompMeshes[matIdx];
      if (m.indices.length > 0 && m.positions.length > 0) {
        buckets.push({
          matIdx,
          mesh: m,
          extras: { group: "comp_top", zCenterM: zTopM },
        });
      }
    }
    for (let matIdx = 0; matIdx < NUM_MATERIALS; matIdx++) {
      const m = botCompMeshes[matIdx];
      if (m.indices.length > 0 && m.positions.length > 0) {
        buckets.push({
          matIdx,
          mesh: m,
          extras: { group: "comp_bot", zCenterM: zBotM },
        });
      }
    }
    for (const [matIdx, e] of extEntries) {
      if (e.top.indices.length > 0) {
        buckets.push({ matIdx, mesh: e.top, extras: { group: "comp_top", zCenterM: zTopM, external: true } });
      }
    }
    for (const [matIdx, e] of extEntries) {
      if (e.bot.indices.length > 0) {
        buckets.push({ matIdx, mesh: e.bot, extras: { group: "comp_bot", zCenterM: zBotM, external: true } });
      }
    }
  }

  // 4. Pack non-empty primitive buckets into a single 4-byte-aligned binary buffer
  let totalBytes = 0;
  for (const b of buckets) {
    if (b.mesh.indices.length === 0 || b.mesh.positions.length === 0) continue;
    totalBytes += b.mesh.positions.length * 4;
    totalBytes += b.mesh.normals.length * 4;
    totalBytes += b.mesh.indices.length * 4;
  }
  if (totalBytes === 0) {
    throw new Error("cannot export empty 3D mesh to glTF");
  }

  const bin = new Uint8Array(totalBytes);
  const view = new DataView(bin.buffer);
  let byteOffset = 0;

  interface BufferViewMeta {
    buffer: number;
    byteOffset: number;
    byteLength: number;
    target: number;
  }
  interface AccessorMeta {
    bufferView: number;
    componentType: number;
    count: number;
    type: "VEC3" | "SCALAR";
    min?: [number, number, number];
    max?: [number, number, number];
  }
  interface PrimMeta {
    attributes: { POSITION: number; NORMAL: number };
    indices: number;
    material: number;
    mode: 4;
    extras?: Record<string, unknown>;
  }

  const bufferViews: BufferViewMeta[] = [];
  const accessors: AccessorMeta[] = [];
  const primitives: PrimMeta[] = [];

  let totalVertices = 0;
  let totalTriangles = 0;

  for (const b of buckets) {
    const mesh = b.mesh;
    if (mesh.indices.length === 0 || mesh.positions.length === 0) continue;

    totalVertices += mesh.vertexCount;
    totalTriangles += mesh.triangleCount;

    // Positions (ARRAY_BUFFER = 34962, FLOAT = 5126)
    const posOffset = byteOffset;
    let minX = Number.POSITIVE_INFINITY;
    let minY = Number.POSITIVE_INFINITY;
    let minZ = Number.POSITIVE_INFINITY;
    let maxX = Number.NEGATIVE_INFINITY;
    let maxY = Number.NEGATIVE_INFINITY;
    let maxZ = Number.NEGATIVE_INFINITY;

    for (let i = 0; i < mesh.positions.length; i += 3) {
      const px = cleanF32(mesh.positions[i]);
      const py = cleanF32(mesh.positions[i + 1]);
      const pz = cleanF32(mesh.positions[i + 2]);
      if (px < minX) minX = px;
      if (py < minY) minY = py;
      if (pz < minZ) minZ = pz;
      if (px > maxX) maxX = px;
      if (py > maxY) maxY = py;
      if (pz > maxZ) maxZ = pz;
      view.setFloat32(byteOffset, px, true);
      view.setFloat32(byteOffset + 4, py, true);
      view.setFloat32(byteOffset + 8, pz, true);
      byteOffset += 12;
    }
    const posViewIdx = bufferViews.length;
    bufferViews.push({
      buffer: 0,
      byteOffset: posOffset,
      byteLength: byteOffset - posOffset,
      target: 34962,
    });
    const posAccIdx = accessors.length;
    accessors.push({
      bufferView: posViewIdx,
      componentType: 5126,
      count: mesh.vertexCount,
      type: "VEC3",
      min: [cleanF32(minX), cleanF32(minY), cleanF32(minZ)],
      max: [cleanF32(maxX), cleanF32(maxY), cleanF32(maxZ)],
    });

    // Normals (ARRAY_BUFFER = 34962, FLOAT = 5126)
    const normOffset = byteOffset;
    for (let i = 0; i < mesh.normals.length; i++) {
      view.setFloat32(byteOffset, cleanF32(mesh.normals[i]), true);
      byteOffset += 4;
    }
    const normViewIdx = bufferViews.length;
    bufferViews.push({
      buffer: 0,
      byteOffset: normOffset,
      byteLength: byteOffset - normOffset,
      target: 34962,
    });
    const normAccIdx = accessors.length;
    accessors.push({
      bufferView: normViewIdx,
      componentType: 5126,
      count: mesh.vertexCount,
      type: "VEC3",
    });

    // Indices (ELEMENT_ARRAY_BUFFER = 34963, UNSIGNED_INT = 5125)
    const idxOffset = byteOffset;
    for (let i = 0; i < mesh.indices.length; i++) {
      view.setUint32(byteOffset, mesh.indices[i] >>> 0, true);
      byteOffset += 4;
    }
    const idxViewIdx = bufferViews.length;
    bufferViews.push({
      buffer: 0,
      byteOffset: idxOffset,
      byteLength: byteOffset - idxOffset,
      target: 34963,
    });
    const idxAccIdx = accessors.length;
    accessors.push({
      bufferView: idxViewIdx,
      componentType: 5125,
      count: mesh.indices.length,
      type: "SCALAR",
    });

    const prim: PrimMeta = {
      attributes: { POSITION: posAccIdx, NORMAL: normAccIdx },
      indices: idxAccIdx,
      material: b.matIdx,
      mode: 4,
    };
    if (b.extras) {
      prim.extras = b.extras;
    }
    primitives.push(prim);
  }

  const b64 = Buffer.from(bin).toString("base64");

  const materialsJson = [...PBR_MATERIALS, ...extMaterials].map((m) => {
    const obj: Record<string, unknown> = {
      name: m.name,
      pbrMetallicRoughness: {
        baseColorFactor: m.baseColorFactor,
        metallicFactor: m.metallicFactor,
        roughnessFactor: m.roughnessFactor,
      },
    };
    if (m.alphaMode) {
      obj.alphaMode = m.alphaMode;
    }
    return obj;
  });

  const gltfDoc = {
    asset: {
      version: "2.0",
      generator: "Tracera Plugin 3D 1.0.0",
    },
    scene: 0,
    scenes: [{ name: "PCB", nodes: [0] }],
    nodes: [{ name: "Board_Detailed", mesh: 0 }],
    materials: materialsJson,
    meshes: [
      {
        name: "PCB_Assembly_Detailed",
        primitives,
      },
    ],
    accessors,
    bufferViews,
    buffers: [
      {
        byteLength: bin.byteLength,
        uri: `data:application/octet-stream;base64,${b64}`,
      },
    ],
  };

  // Sort archetype stats deterministically
  const sortedArchetypes: Record<string, number> = {};
  for (const k of Object.keys(archetypeCounts).sort()) {
    sortedArchetypes[k] = archetypeCounts[k];
  }

  return {
    gltf: JSON.stringify(gltfDoc, null, 2) + "\n",
    stats: {
      component_count: componentCount,
      skipped_count: skippedCount,
      primitive_count: primitives.length,
      triangle_count: totalTriangles,
      vertex_count: totalVertices,
      binary_bytes: bin.byteLength,
      archetypes: sortedArchetypes,
      ...(layerSummaries ? { layers: layerSummaries } : {}),
      external_models: externalModelStats(modelRes, renderedExternal),
    },
  };
}

// ---------------------------------------------------------------------------
// Multi-Node Parts Exporter (`--gltf-parts`)
// ---------------------------------------------------------------------------

interface SilkPrimitiveIr {
  kind: "line" | "circle" | string;
  a?: Pt2;
  b?: Pt2;
  center?: Pt2;
  radius_nm?: number;
  width_nm?: number;
  filled?: boolean;
}

interface SilkLabelIr {
  text: string;
  pos: Pt2;
  layer: string;
  size_nm: number;
  stroke_nm: number;
  rot_mdeg?: number;
}

interface TeardropIr {
  layer: string;
  net?: string;
  poly: Pt2[];
}

const MAT_PARTS_SOLDERMASK = NUM_MATERIALS; // 12
const MAT_PARTS_SILKSCREEN = NUM_MATERIALS + 1; // 13
const NUM_PARTS_BASE_MATERIALS = NUM_MATERIALS + 2; // 14

const PARTS_EXTRA_MATERIALS: readonly MaterialDef[] = [
  {
    name: "SolderMask_Green",
    baseColorFactor: [0.05, 0.42, 0.18, 0.72],
    metallicFactor: 0.02,
    roughnessFactor: 0.38,
    alphaMode: "BLEND",
  },
  {
    name: "Silkscreen_White",
    baseColorFactor: [0.95, 0.95, 0.94, 1.0],
    metallicFactor: 0.02,
    roughnessFactor: 0.65,
  },
];

// Compact 4x6 grid stroke font for silkscreen labels (grid x in 0..4, y in 0..6)
const SILK_GLYPHS: Record<string, readonly [number, number, number, number][]> = {
  "0": [[0, 0, 4, 0], [4, 0, 4, 6], [4, 6, 0, 6], [0, 6, 0, 0], [0, 1, 4, 5]],
  "1": [[1, 5, 2, 6], [2, 6, 2, 0], [1, 0, 3, 0]],
  "2": [[0, 5, 1, 6], [1, 6, 3, 6], [3, 6, 4, 5], [4, 5, 0, 0], [0, 0, 4, 0]],
  "3": [[0, 6, 4, 6], [4, 6, 2, 3], [2, 3, 4, 1], [4, 1, 3, 0], [3, 0, 0, 0]],
  "4": [[3, 0, 3, 6], [3, 6, 0, 2], [0, 2, 4, 2]],
  "5": [[4, 6, 0, 6], [0, 6, 0, 3], [0, 3, 3, 3], [3, 3, 4, 2], [4, 2, 4, 1], [4, 1, 3, 0], [3, 0, 0, 0]],
  "6": [[3, 6, 0, 6], [0, 6, 0, 0], [0, 0, 4, 0], [4, 0, 4, 3], [4, 3, 0, 3]],
  "7": [[0, 6, 4, 6], [4, 6, 1, 0]],
  "8": [[0, 0, 4, 0], [4, 0, 4, 6], [4, 6, 0, 6], [0, 6, 0, 0], [0, 3, 4, 3]],
  "9": [[4, 3, 0, 3], [0, 3, 0, 6], [0, 6, 4, 6], [4, 6, 4, 0], [4, 0, 1, 0]],
  A: [[0, 0, 0, 4], [0, 4, 2, 6], [2, 6, 4, 4], [4, 4, 4, 0], [0, 2, 4, 2]],
  B: [[0, 0, 0, 6], [0, 6, 3, 6], [3, 6, 4, 5], [4, 5, 3, 3], [3, 3, 0, 3], [3, 3, 4, 1], [4, 1, 3, 0], [3, 0, 0, 0]],
  C: [[4, 5, 3, 6], [3, 6, 1, 6], [1, 6, 0, 5], [0, 5, 0, 1], [0, 1, 1, 0], [1, 0, 3, 0], [3, 0, 4, 1]],
  D: [[0, 0, 0, 6], [0, 6, 3, 6], [3, 6, 4, 5], [4, 5, 4, 1], [4, 1, 3, 0], [3, 0, 0, 0]],
  E: [[4, 6, 0, 6], [0, 6, 0, 0], [0, 0, 4, 0], [0, 3, 3, 3]],
  F: [[4, 6, 0, 6], [0, 6, 0, 0], [0, 3, 3, 3]],
  G: [[4, 5, 3, 6], [3, 6, 0, 6], [0, 6, 0, 0], [0, 0, 4, 0], [4, 0, 4, 3], [4, 3, 2, 3]],
  H: [[0, 0, 0, 6], [4, 0, 4, 6], [0, 3, 4, 3]],
  I: [[1, 6, 3, 6], [2, 6, 2, 0], [1, 0, 3, 0]],
  J: [[1, 6, 4, 6], [3, 6, 3, 1], [3, 1, 2, 0], [2, 0, 0, 0]],
  K: [[0, 0, 0, 6], [4, 6, 0, 3], [0, 3, 4, 0]],
  L: [[0, 6, 0, 0], [0, 0, 4, 0]],
  M: [[0, 0, 0, 6], [0, 6, 2, 3], [2, 3, 4, 6], [4, 6, 4, 0]],
  N: [[0, 0, 0, 6], [0, 6, 4, 0], [4, 0, 4, 6]],
  O: [[0, 0, 4, 0], [4, 0, 4, 6], [4, 6, 0, 6], [0, 6, 0, 0]],
  P: [[0, 0, 0, 6], [0, 6, 4, 6], [4, 6, 4, 3], [4, 3, 0, 3]],
  Q: [[0, 0, 4, 0], [4, 0, 4, 6], [4, 6, 0, 6], [0, 6, 0, 0], [2, 2, 4, 0]],
  R: [[0, 0, 0, 6], [0, 6, 4, 6], [4, 6, 4, 3], [4, 3, 0, 3], [2, 3, 4, 0]],
  S: [[4, 6, 0, 6], [0, 6, 0, 3], [0, 3, 4, 3], [4, 3, 4, 0], [4, 0, 0, 0]],
  T: [[0, 6, 4, 6], [2, 6, 2, 0]],
  U: [[0, 6, 0, 0], [0, 0, 4, 0], [4, 0, 4, 6]],
  V: [[0, 6, 2, 0], [2, 0, 4, 6]],
  W: [[0, 6, 1, 0], [1, 0, 2, 3], [2, 3, 3, 0], [3, 0, 4, 6]],
  X: [[0, 6, 4, 0], [4, 6, 0, 0]],
  Y: [[0, 6, 2, 3], [4, 6, 2, 3], [2, 3, 2, 0]],
  Z: [[0, 6, 4, 6], [4, 6, 0, 0], [0, 0, 4, 0]],
  "-": [[0, 3, 4, 3]],
  "_": [[0, 0, 4, 0]],
  ".": [[2, 1, 2, 0]],
  "/": [[0, 0, 4, 6]],
  "+": [[0, 3, 4, 3], [2, 1, 2, 5]],
  ":": [[2, 5, 2, 4], [2, 2, 2, 1]],
  "(": [[3, 6, 1, 4], [1, 4, 1, 2], [1, 2, 3, 0]],
  ")": [[1, 6, 3, 4], [3, 4, 3, 2], [3, 2, 1, 0]],
};

function layoutSilkLabelSegments(
  text: string,
  pos: Pt2,
  sizeNm: number,
  rotMdeg: number,
  mirrorX: boolean,
): [Pt2, Pt2][] {
  const chars = Array.from(text);
  if (chars.length === 0) return [];
  const scale = sizeNm / 6;
  const step = 5.5 * scale;
  const totalW = chars.length * step - 1.5 * scale;
  const xStart = -totalW / 2;
  const yStart = -3 * scale;
  const segs: [Pt2, Pt2][] = [];
  for (let ci = 0; ci < chars.length; ci++) {
    const ch = chars[ci].toUpperCase();
    const strokes = SILK_GLYPHS[ch];
    if (!strokes) continue;
    const gx = xStart + ci * step;
    for (const [x0, y0, x1, y1] of strokes) {
      let ax = Math.round(gx + x0 * scale);
      const ay = Math.round(yStart + y0 * scale);
      let bx = Math.round(gx + x1 * scale);
      const by = Math.round(yStart + y1 * scale);
      if (mirrorX) {
        ax = -ax;
        bx = -bx;
      }
      const ra = rotatePtNm([ax, ay], rotMdeg);
      const rb = rotatePtNm([bx, by], rotMdeg);
      segs.push([
        [pos[0] + ra[0], pos[1] + ra[1]],
        [pos[0] + rb[0], pos[1] + rb[1]],
      ]);
    }
  }
  return segs;
}

function addOrientedFlatDisc(
  mesh: PrimMesh,
  cxNm: number,
  cyNm: number,
  rNm: number,
  zNm: number,
  facingTop: boolean,
  sides = 8,
): void {
  const r = Math.max(20_000, rNm);
  const z = nmToM(zNm);
  const nz = facingTop ? 1 : -1;
  const base = mesh.positions.length / 3;
  for (let i = 0; i < sides; i++) {
    const ang = (i * 2 * Math.PI) / sides;
    mesh.positions.push(
      nmToM(Math.round(cxNm + r * Math.cos(ang))),
      nmToM(Math.round(cyNm + r * Math.sin(ang))),
      z,
    );
    mesh.normals.push(0, 0, nz);
  }
  for (let i = 1; i < sides - 1; i++) {
    if (facingTop) {
      mesh.indices.push(base, base + i, base + i + 1);
    } else {
      mesh.indices.push(base, base + i + 1, base + i);
    }
  }
}

function addOrientedFlatQuad(
  mesh: PrimMesh,
  a: Pt2,
  b: Pt2,
  widthNm: number,
  zNm: number,
  facingTop: boolean,
): void {
  const hw = Math.max(25_000, Math.round(widthNm * 0.5));
  const dx = b[0] - a[0];
  const dy = b[1] - a[1];
  const len = Math.hypot(dx, dy);
  if (len < 100) {
    addOrientedFlatDisc(mesh, a[0], a[1], hw, zNm, facingTop, 8);
    return;
  }
  const ux = dx / len;
  const uy = dy / len;
  const px = Math.round(-uy * hw);
  const py = Math.round(ux * hw);
  const ex = Math.round(ux * hw * 0.45);
  const ey = Math.round(uy * hw * 0.45);
  const ax = a[0] - ex;
  const ay = a[1] - ey;
  const bx = b[0] + ex;
  const by = b[1] + ey;
  const z = nmToM(zNm);
  const nz = facingTop ? 1 : -1;
  const base = mesh.positions.length / 3;
  mesh.positions.push(
    nmToM(ax - px), nmToM(ay - py), z,
    nmToM(bx - px), nmToM(by - py), z,
    nmToM(bx + px), nmToM(by + py), z,
    nmToM(ax + px), nmToM(ay + py), z,
  );
  mesh.normals.push(0, 0, nz, 0, 0, nz, 0, 0, nz, 0, 0, nz);
  if (facingTop) {
    mesh.indices.push(base, base + 1, base + 2, base, base + 2, base + 3);
  } else {
    mesh.indices.push(base, base + 2, base + 1, base, base + 3, base + 2);
  }
}

function addOrientedPourSheet(
  mesh: PrimMesh,
  outerPoly: readonly Pt2[],
  cutouts: readonly Pt2[][],
  zNm: number,
  facingTop: boolean,
): void {
  if (outerPoly.length < 3) return;
  const { vertices, indices } = earcutPolygon(outerPoly, cutouts);
  if (indices.length === 0) return;
  const z = nmToM(zNm);
  const nz = facingTop ? 1 : -1;
  const remap = new Int32Array(vertices.length).fill(-1);
  let nextLocal = mesh.positions.length / 3;
  for (let k = 0; k < indices.length; k += 3) {
    const tri = facingTop
      ? [indices[k], indices[k + 1], indices[k + 2]]
      : [indices[k], indices[k + 2], indices[k + 1]];
    for (const origIdx of tri) {
      let mapped = remap[origIdx];
      if (mapped < 0) {
        mapped = nextLocal++;
        remap[origIdx] = mapped;
        const p = vertices[origIdx];
        mesh.positions.push(nmToM(p[0]), nmToM(p[1]), z);
        mesh.normals.push(0, 0, nz);
      }
      mesh.indices.push(mapped);
    }
  }
}

function componentPartQuaternion(rotMdeg: number, isBottom: boolean): [number, number, number, number] {
  const halfRad = (rotMdeg * Math.PI) / 360_000;
  const snap = (v: number): number => (Math.abs(v) < 1e-12 ? 0 : cleanF32(v));
  const s = snap(Math.sin(halfRad));
  const c = snap(Math.cos(halfRad));
  return isBottom ? [cleanF32(-s), c, 0, 0] : [0, 0, s, c];
}

function buildProceduralArchetype(
  targetMeshes: PrimMesh[],
  comp: ComponentIr,
  cls: ClassifiedComponent,
  thicknessNm: number,
  xform: LocalTransform,
): void {
  switch (cls.archetype as ComponentArchetype) {
    case "ChipPassive":
      buildChipPassive(targetMeshes, comp, cls, xform);
      break;
    case "ChipLed":
      buildChipLed(targetMeshes, comp, cls, xform);
      break;
    case "GullwingIc":
      buildGullwingIc(targetMeshes, comp, cls, xform);
      break;
    case "LeadlessIc":
      buildLeadlessIc(targetMeshes, comp, cls, xform);
      break;
    case "RfShieldModule":
      buildRfShieldModule(targetMeshes, comp, cls, xform);
      break;
    case "BgaPackage":
      buildBgaPackage(targetMeshes, comp, cls, xform);
      break;
    case "ElectrolyticCan":
      buildElectrolyticCan(targetMeshes, comp, cls, xform);
      break;
    case "UsbCReceptacle":
      buildUsbCReceptacle(targetMeshes, comp, cls, thicknessNm, xform);
      break;
    case "HeaderJstTerminal":
      buildHeaderJstTerminal(targetMeshes, comp, cls, thicknessNm, xform);
      break;
    case "TactSwitch":
      buildTactSwitch(targetMeshes, comp, cls, thicknessNm, xform);
      break;
    case "Crystal":
      buildCrystal(targetMeshes, comp, cls, xform);
      break;
  }
}

function proceduralPartDedupKey(comp: ComponentIr, cls: ClassifiedComponent): string {
  const body = effectiveBodyRect(comp);
  const padsSig = (comp.pads ?? [])
    .map(
      (p) =>
        `${p.id}:${p.pos[0]},${p.pos[1]}:${p.size[0]},${p.size[1]}:${p.rot_mdeg ?? 0}:${p.hole_type ?? "none"}`,
    )
    .join(";");
  const mount = (comp.mount_type ?? "").toLowerCase();
  let extra = "";
  if (cls.archetype === "HeaderJstTerminal") {
    const fp = (comp.footprint_name ?? "").toLowerCase();
    const val = (comp.value ?? "").toLowerCase();
    const hay = `${fp} ${val}`;
    const smdPadCount = (comp.pads ?? []).filter((p) => (p.hole_type ?? "none") === "none").length;
    const pthPadCount = (comp.pads ?? []).filter((p) => (p.hole_type ?? "none") === "pth").length;
    const isSmdConn =
      (cls.headerKind === "jst" ||
        hay.includes("jst") ||
        hay.includes("molex") ||
        hay.includes("sh1.0") ||
        hay.includes("gh1.25") ||
        hay.includes("fpc") ||
        hay.includes("ffc") ||
        hay.includes("tf-smd") ||
        hay.includes("sd") ||
        hay.includes("sim") ||
        hay.includes("card")) &&
      (smdPadCount > pthPadCount || (mount !== "tht" && pthPadCount === 0));
    extra = `|${isSmdConn ? 1 : 0}|${fp.includes("header") ? 1 : 0}`;
  }
  return `proc|${cls.archetype}|${cls.heightNm}|${cls.passiveKind ?? ""}|${cls.headerKind ?? ""}|${mount}|${body.join(",")}${extra}|${padsSig}`;
}

function exportGltfDetailedParts(
  board: BoardIrV1,
  options: GltfExportOptions,
): GltfExportResult {
  const outline = board.outline!;
  const includeCopper = options.include_copper ?? true;
  const includeTracks = options.include_tracks ?? true;

  const thicknessNm = Math.max(100_000, Math.round(outline.thickness_nm || 1_600_000));
  const halfT = Math.trunc(thicknessNm / 2);
  const zTopCu = halfT + COPPER_THICKNESS_NM;
  const zBotCu = -halfT - COPPER_THICKNESS_NM;

  const components = [...(board.components ?? [])].sort((a, b) =>
    a.refdes < b.refdes ? -1 : a.refdes > b.refdes ? 1 : 0,
  );

  interface MeshSpec {
    name: string;
    prims: { matIdx: number; mesh: PrimMesh; extras?: Record<string, unknown> }[];
  }
  interface NodeSpec {
    name: string;
    mesh?: number;
    translation?: [number, number, number];
    rotation?: [number, number, number, number];
    extras?: Record<string, unknown>;
  }

  const meshSpecs: MeshSpec[] = [];
  const nodeSpecs: NodeSpec[] = [];

  const pushLayerNode = (name: string, mesh: PrimMesh, matIdx: number): void => {
    if (mesh.indices.length > 0 && mesh.positions.length > 0) {
      const meshIdx = meshSpecs.length;
      meshSpecs.push({ name, prims: [{ matIdx, mesh }] });
      nodeSpecs.push({ name, mesh: meshIdx });
    } else {
      nodeSpecs.push({ name });
    }
  };

  // 1. Bare FR-4 substrate
  const fr4Mesh = new PrimMesh();
  fr4Mesh.addWorldPolygonPrism(outline.outer, outline.cutouts ?? [], -halfT, halfT);
  pushLayerNode("Board_FR4", fr4Mesh, MAT_FR4_GREEN);

  // 2. Per-layer Copper nodes (pads, tracks, vias, teardrops, pours & spokes)
  const stackup = computeStackupLayers(board);
  const layerByKey = new Map<LayerKey, number>();
  for (const l of stackup) layerByKey.set(l.key, l.index);
  const resolveLayerIdx = (name?: string, fallbackIdx = 0): number => {
    const k = normalizeLayerKey(name);
    const found = layerByKey.get(k);
    if (typeof found === "number") return found;
    return Math.max(0, Math.min(stackup.length - 1, fallbackIdx));
  };

  const copperMeshes = stackup.map(() => new PrimMesh());
  const trackCounts = stackup.map(() => 0);
  const padCounts = stackup.map(() => 0);
  const pourCounts = stackup.map(() => 0);
  const pourNetSets = stackup.map(() => new Set<string>());
  const viaCounts = stackup.map(() => 0);

  if (includeCopper) {
    const topIdx = 0;
    const botIdx = stackup.length - 1;

    for (const comp of components) {
      for (const pad of comp.pads ?? []) {
        const isPth = pad.hole_type === "pth";
        if (padOccupiesTop(pad, comp.side)) {
          const L = stackup[topIdx];
          addCopperPadPrism(copperMeshes[topIdx], comp, pad, L.z0Nm + 1_000, L.z1Nm);
          padCounts[topIdx]++;
        }
        if (botIdx > 0 && padOccupiesBottom(pad, comp.side)) {
          const L = stackup[botIdx];
          addCopperPadPrism(copperMeshes[botIdx], comp, pad, L.z0Nm, L.z1Nm - 1_000);
          padCounts[botIdx]++;
        }
        if (isPth && stackup.length > 2) {
          for (let li = 1; li < botIdx; li++) {
            const L = stackup[li];
            addCopperPadPrism(copperMeshes[li], comp, pad, L.z0Nm, L.z1Nm);
            padCounts[li]++;
          }
        }
      }
    }

    const vias = board.all_vias ?? board.vias ?? [];
    for (const via of vias) {
      const rOuter = Math.max(50_000, Math.round((via.outer_dia_nm || 450_000) * 0.5));
      const idxA = resolveLayerIdx(via.start_layer ?? "top", topIdx);
      const idxB = resolveLayerIdx(via.end_layer ?? "bottom", botIdx);
      const sIdx = Math.min(idxA, idxB);
      const eIdx = Math.max(idxA, idxB);
      for (let li = sIdx; li <= eIdx; li++) {
        const L = stackup[li];
        const facingTop = L.key !== "bottom";
        const zPad = L.key === "top" ? L.z1Nm + 1_000 : L.key === "bottom" ? L.z0Nm - 1_000 : L.zCenterNm + 5_000;
        addOrientedFlatDisc(copperMeshes[li], via.pos[0], via.pos[1], rOuter, zPad, facingTop, 10);
        viaCounts[li]++;
      }
    }

    if (includeTracks) {
      for (const trk of board.tracks ?? []) {
        const li = resolveLayerIdx(trk.layer, topIdx);
        const L = stackup[li];
        addCopperTrackPrism(copperMeshes[li], trk.a, trk.b, trk.width_nm, L.z0Nm, L.z1Nm);
        trackCounts[li]++;
      }
    }

    const teardrops = (board as { teardrops?: TeardropIr[] }).teardrops ?? [];
    for (const td of teardrops) {
      if (!td.poly || td.poly.length < 3) continue;
      const li = resolveLayerIdx(td.layer, topIdx);
      const L = stackup[li];
      addOrientedPourSheet(copperMeshes[li], td.poly, [], L.zCenterNm, L.key !== "bottom");
    }

    for (const pour of board.pours ?? []) {
      const li = resolveLayerIdx(pour.layer, topIdx);
      const L = stackup[li];
      const facingTop = L.key !== "bottom";
      const zPour = L.key === "top" ? L.z1Nm - 8_000 : L.key === "bottom" ? L.z0Nm + 8_000 : L.zCenterNm - 4_000;
      const shapes = pour.shapes ?? [];
      if (shapes.length > 0) {
        pourCounts[li]++;
        if (pour.net) pourNetSets[li].add(pour.net);
        for (const sh of shapes) {
          if (!sh.outer || sh.outer.length < 3) continue;
          addOrientedPourSheet(copperMeshes[li], sh.outer, sh.holes ?? [], zPour, facingTop);
        }
      }
      for (const sp of pour.spokes ?? []) {
        const sLi = resolveLayerIdx(sp.layer ?? pour.layer, li);
        const sL = stackup[sLi];
        addCopperTrackPrism(copperMeshes[sLi], sp.a, sp.b, sp.width_nm, sL.z0Nm, sL.z1Nm);
      }
    }
  }

  const layerSummaries: LayerSummaryInfo[] = stackup.map((L, i) => ({
    key: L.key,
    label: L.label,
    shortLabel: L.shortLabel,
    index: i,
    zCenterM: nmToM(L.zCenterNm),
    colorHex: L.colorHex,
    colorLin: L.colorLin,
    trackCount: trackCounts[i],
    padCount: padCounts[i],
    pourCount: pourCounts[i],
    pourNets: Array.from(pourNetSets[i]).sort(),
    viaCount: viaCounts[i],
  }));

  for (let i = 0; i < stackup.length; i++) {
    pushLayerNode(`Copper_${stackup[i].key}`, copperMeshes[i], MAT_COPPER_ENIG);
  }

  // 3. SolderMask_top & SolderMask_bottom (translucent green film with cutouts)
  const maskTopMesh = new PrimMesh();
  maskTopMesh.addWorldPolygonPrism(outline.outer, outline.cutouts ?? [], halfT + 12_000, halfT + 22_000);
  pushLayerNode("SolderMask_top", maskTopMesh, MAT_PARTS_SOLDERMASK);

  const maskBotMesh = new PrimMesh();
  maskBotMesh.addWorldPolygonPrism(outline.outer, outline.cutouts ?? [], -halfT - 22_000, -halfT - 12_000);
  pushLayerNode("SolderMask_bottom", maskBotMesh, MAT_PARTS_SOLDERMASK);

  // 4. Silkscreen_top & Silkscreen_bottom (component silk + board labels)
  const zSilkTop = halfT + 55_000;
  const zSilkBot = -halfT - 55_000;
  const silkTopMesh = new PrimMesh();
  const silkBotMesh = new PrimMesh();

  for (const comp of components) {
    const compSilk = (comp as { silk?: SilkPrimitiveIr[] }).silk ?? [];
    if (compSilk.length === 0) continue;
    const bottom = isBottomSide(comp.side);
    const mesh = bottom ? silkBotMesh : silkTopMesh;
    const zSilk = bottom ? zSilkBot : zSilkTop;
    const rot = comp.rot_mdeg ?? 0;
    for (const sp of compSilk) {
      if (sp.kind === "line" && sp.a && sp.b) {
        const wa = localToBoardNm(sp.a, comp.pos, rot, bottom);
        const wb = localToBoardNm(sp.b, comp.pos, rot, bottom);
        addOrientedFlatQuad(mesh, wa, wb, Math.max(100_000, sp.width_nm ?? 150_000), zSilk, !bottom);
      } else if (sp.kind === "circle" && sp.center) {
        const wc = localToBoardNm(sp.center, comp.pos, rot, bottom);
        const r = Math.max(50_000, sp.radius_nm ?? 150_000);
        if (sp.filled) {
          addOrientedFlatDisc(mesh, wc[0], wc[1], r, zSilk, !bottom, 8);
        } else {
          const w = Math.max(100_000, sp.width_nm ?? 150_000);
          const ring = regularPolygonCcw(wc[0], wc[1], r, 12);
          for (let i = 0; i < ring.length; i++) {
            addOrientedFlatQuad(mesh, ring[i], ring[(i + 1) % ring.length], w, zSilk, !bottom);
          }
        }
      }
    }
  }

  const boardExt = board as { labels?: SilkLabelIr[]; silk_labels?: SilkLabelIr[] };
  const labels = boardExt.labels ?? boardExt.silk_labels ?? [];
  for (const lbl of labels) {
    const bottom = isBottomLayer(lbl.layer);
    const mesh = bottom ? silkBotMesh : silkTopMesh;
    const zSilk = bottom ? zSilkBot : zSilkTop;
    const w = Math.max(100_000, lbl.stroke_nm || 150_000);
    const segs = layoutSilkLabelSegments(
      lbl.text,
      lbl.pos,
      lbl.size_nm || 1_000_000,
      lbl.rot_mdeg ?? 0,
      bottom,
    );
    for (const [a, b] of segs) {
      addOrientedFlatQuad(mesh, a, b, w, zSilk, !bottom);
    }
  }

  pushLayerNode("Silkscreen_top", silkTopMesh, MAT_PARTS_SILKSCREEN);
  pushLayerNode("Silkscreen_bottom", silkBotMesh, MAT_PARTS_SILKSCREEN);

  // 5. One independently transformable node per component with shared deduplicated local meshes
  let componentCount = 0;
  let skippedCount = 0;
  const archetypeCounts: Record<string, number> = {};

  const modelRes = resolveModelsForBoard(board, options);
  const extMaterials: MaterialDef[] = [];
  const extMatIndex = new Map<string, number>();
  const renderedExternal = new Set<string>();
  const extMaterialFor = (m: {
    name: string;
    baseColorFactor: [number, number, number, number];
    metallicFactor: number;
    roughnessFactor: number;
  }): number => {
    const key = `${m.baseColorFactor.join(",")}|${m.metallicFactor}|${m.roughnessFactor}`;
    const hit = extMatIndex.get(key);
    if (hit !== undefined) return hit;
    const idx = NUM_PARTS_BASE_MATERIALS + extMaterials.length;
    const def: MaterialDef = {
      name: `Ext_${extMaterials.length}_${m.name.replace(/[^A-Za-z0-9_]/g, "_").slice(0, 32)}`,
      baseColorFactor: m.baseColorFactor,
      metallicFactor: m.metallicFactor,
      roughnessFactor: m.roughnessFactor,
    };
    if (m.baseColorFactor[3] < 0.99) def.alphaMode = "BLEND";
    extMaterials.push(def);
    extMatIndex.set(key, idx);
    return idx;
  };

  const IDENTITY_XFORM: LocalTransform = {
    compPos: [0, 0],
    compRotMdeg: 0,
    isBottom: false,
    zSurfaceNm: 0,
  };
  const partMeshCache = new Map<string, number>();

  for (const comp of components) {
    const bottom = isBottomSide(comp.side);
    const zSurfaceNm = bottom ? zBotCu : zTopCu;
    const translation: [number, number, number] = [
      nmToM(comp.pos[0]),
      nmToM(comp.pos[1]),
      nmToM(zSurfaceNm),
    ];
    const rotation = componentPartQuaternion(comp.rot_mdeg ?? 0, bottom);

    if (!isPhysicalComponent(comp)) {
      skippedCount++;
      nodeSpecs.push({
        name: comp.refdes,
        translation,
        rotation,
        extras: { dnp: Boolean(comp.dnp) },
      });
      continue;
    }

    const ext = modelRes.models.get(comp.refdes);
    if (ext && ext.mesh) {
      componentCount++;
      archetypeCounts.ExternalModel = (archetypeCounts.ExternalModel ?? 0) + 1;
      renderedExternal.add(comp.refdes);
      const extKey = `ext|${ext.meshPath ?? ext.requestedPath}|${ext.toLocal.join(",")}`;
      let meshIdx = partMeshCache.get(extKey);
      if (meshIdx === undefined) {
        const localExtMeshes = new Map<number, PrimMesh>();
        placeExternalModel(ext, undefined, (mat) => {
          const matIdx = extMaterialFor(mat);
          let pm = localExtMeshes.get(matIdx);
          if (!pm) {
            pm = new PrimMesh();
            localExtMeshes.set(matIdx, pm);
          }
          return pm;
        });
        const prims: MeshSpec["prims"] = [];
        for (const [matIdx, pm] of [...localExtMeshes.entries()].sort((a, b) => a[0] - b[0])) {
          if (pm.indices.length > 0 && pm.positions.length > 0) {
            prims.push({ matIdx, mesh: pm, extras: { external: true } });
          }
        }
        if (prims.length > 0) {
          meshIdx = meshSpecs.length;
          meshSpecs.push({ name: `PartExt_${partMeshCache.size}`, prims });
          partMeshCache.set(extKey, meshIdx);
        }
      }
      const node: NodeSpec = { name: comp.refdes, translation, rotation };
      if (meshIdx !== undefined) node.mesh = meshIdx;
      else node.extras = { dnp: Boolean(comp.dnp) };
      nodeSpecs.push(node);
      continue;
    }

    const cls = classifyComponent(comp);
    componentCount++;
    archetypeCounts[cls.archetype] = (archetypeCounts[cls.archetype] ?? 0) + 1;

    const dedupKey = proceduralPartDedupKey(comp, cls);
    let meshIdx = partMeshCache.get(dedupKey);
    if (meshIdx === undefined) {
      const localMeshes: PrimMesh[] = Array.from({ length: NUM_MATERIALS }, () => new PrimMesh());
      buildProceduralArchetype(localMeshes, comp, cls, thicknessNm, IDENTITY_XFORM);
      const prims: MeshSpec["prims"] = [];
      for (let matIdx = 0; matIdx < NUM_MATERIALS; matIdx++) {
        const pm = localMeshes[matIdx];
        if (pm.indices.length > 0 && pm.positions.length > 0) {
          prims.push({ matIdx, mesh: pm });
        }
      }
      if (prims.length > 0) {
        meshIdx = meshSpecs.length;
        meshSpecs.push({ name: `PartBody_${partMeshCache.size}`, prims });
        partMeshCache.set(dedupKey, meshIdx);
      }
    }

    const node: NodeSpec = { name: comp.refdes, translation, rotation };
    if (meshIdx !== undefined) node.mesh = meshIdx;
    else node.extras = { dnp: Boolean(comp.dnp) };
    nodeSpecs.push(node);
  }

  // 6. Pack all unique meshes into a single 4-byte-aligned binary buffer
  let totalBytes = 0;
  for (const ms of meshSpecs) {
    for (const p of ms.prims) {
      totalBytes += p.mesh.positions.length * 4;
      totalBytes += p.mesh.normals.length * 4;
      totalBytes += p.mesh.indices.length * 4;
    }
  }
  if (totalBytes === 0 || meshSpecs.length === 0) {
    throw new Error("cannot export empty 3D mesh to glTF");
  }

  const bin = new Uint8Array(totalBytes);
  const view = new DataView(bin.buffer);
  let byteOffset = 0;

  const bufferViews: { buffer: number; byteOffset: number; byteLength: number; target: number }[] = [];
  const accessors: {
    bufferView: number;
    componentType: number;
    count: number;
    type: "VEC3" | "SCALAR";
    min?: [number, number, number];
    max?: [number, number, number];
  }[] = [];
  const gltfMeshes: {
    name: string;
    primitives: {
      attributes: { POSITION: number; NORMAL: number };
      indices: number;
      material: number;
      mode: 4;
      extras?: Record<string, unknown>;
    }[];
  }[] = [];

  let totalVertices = 0;
  let totalTriangles = 0;
  let totalPrimitives = 0;

  for (const ms of meshSpecs) {
    const primsOut: (typeof gltfMeshes)[number]["primitives"] = [];
    for (const p of ms.prims) {
      const mesh = p.mesh;
      totalVertices += mesh.vertexCount;
      totalTriangles += mesh.triangleCount;
      totalPrimitives++;

      const posOffset = byteOffset;
      let minX = Number.POSITIVE_INFINITY;
      let minY = Number.POSITIVE_INFINITY;
      let minZ = Number.POSITIVE_INFINITY;
      let maxX = Number.NEGATIVE_INFINITY;
      let maxY = Number.NEGATIVE_INFINITY;
      let maxZ = Number.NEGATIVE_INFINITY;
      for (let i = 0; i < mesh.positions.length; i += 3) {
        const px = cleanF32(mesh.positions[i]);
        const py = cleanF32(mesh.positions[i + 1]);
        const pz = cleanF32(mesh.positions[i + 2]);
        if (px < minX) minX = px;
        if (py < minY) minY = py;
        if (pz < minZ) minZ = pz;
        if (px > maxX) maxX = px;
        if (py > maxY) maxY = py;
        if (pz > maxZ) maxZ = pz;
        view.setFloat32(byteOffset, px, true);
        view.setFloat32(byteOffset + 4, py, true);
        view.setFloat32(byteOffset + 8, pz, true);
        byteOffset += 12;
      }
      const posViewIdx = bufferViews.length;
      bufferViews.push({
        buffer: 0,
        byteOffset: posOffset,
        byteLength: byteOffset - posOffset,
        target: 34962,
      });
      const posAccIdx = accessors.length;
      accessors.push({
        bufferView: posViewIdx,
        componentType: 5126,
        count: mesh.vertexCount,
        type: "VEC3",
        min: [cleanF32(minX), cleanF32(minY), cleanF32(minZ)],
        max: [cleanF32(maxX), cleanF32(maxY), cleanF32(maxZ)],
      });

      const normOffset = byteOffset;
      for (let i = 0; i < mesh.normals.length; i++) {
        view.setFloat32(byteOffset, cleanF32(mesh.normals[i]), true);
        byteOffset += 4;
      }
      const normViewIdx = bufferViews.length;
      bufferViews.push({
        buffer: 0,
        byteOffset: normOffset,
        byteLength: byteOffset - normOffset,
        target: 34962,
      });
      const normAccIdx = accessors.length;
      accessors.push({
        bufferView: normViewIdx,
        componentType: 5126,
        count: mesh.vertexCount,
        type: "VEC3",
      });

      const idxOffset = byteOffset;
      for (let i = 0; i < mesh.indices.length; i++) {
        view.setUint32(byteOffset, mesh.indices[i] >>> 0, true);
        byteOffset += 4;
      }
      const idxViewIdx = bufferViews.length;
      bufferViews.push({
        buffer: 0,
        byteOffset: idxOffset,
        byteLength: byteOffset - idxOffset,
        target: 34963,
      });
      const idxAccIdx = accessors.length;
      accessors.push({
        bufferView: idxViewIdx,
        componentType: 5125,
        count: mesh.indices.length,
        type: "SCALAR",
      });

      const primObj: (typeof primsOut)[number] = {
        attributes: { POSITION: posAccIdx, NORMAL: normAccIdx },
        indices: idxAccIdx,
        material: p.matIdx,
        mode: 4,
      };
      if (p.extras) primObj.extras = p.extras;
      primsOut.push(primObj);
    }
    gltfMeshes.push({ name: ms.name, primitives: primsOut });
  }

  const b64 = Buffer.from(bin).toString("base64");
  const materialsJson = [...PBR_MATERIALS, ...PARTS_EXTRA_MATERIALS, ...extMaterials].map((m) => {
    const obj: Record<string, unknown> = {
      name: m.name,
      pbrMetallicRoughness: {
        baseColorFactor: m.baseColorFactor,
        metallicFactor: m.metallicFactor,
        roughnessFactor: m.roughnessFactor,
      },
    };
    if (m.alphaMode) obj.alphaMode = m.alphaMode;
    return obj;
  });

  const gltfDoc = {
    asset: {
      version: "2.0",
      generator: "Tracera Plugin 3D 1.0.0",
    },
    scene: 0,
    scenes: [{ name: "PCB", nodes: nodeSpecs.map((_, i) => i) }],
    nodes: nodeSpecs,
    materials: materialsJson,
    meshes: gltfMeshes,
    accessors,
    bufferViews,
    buffers: [
      {
        byteLength: bin.byteLength,
        uri: `data:application/octet-stream;base64,${b64}`,
      },
    ],
  };

  const sortedArchetypes: Record<string, number> = {};
  for (const k of Object.keys(archetypeCounts).sort()) {
    sortedArchetypes[k] = archetypeCounts[k];
  }

  return {
    gltf: JSON.stringify(gltfDoc, null, 2) + "\n",
    stats: {
      component_count: componentCount,
      skipped_count: skippedCount,
      primitive_count: totalPrimitives,
      triangle_count: totalTriangles,
      vertex_count: totalVertices,
      binary_bytes: bin.byteLength,
      archetypes: sortedArchetypes,
      layers: layerSummaries,
      external_models: externalModelStats(modelRes, renderedExternal),
    },
  };
}
