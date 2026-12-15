/**
 * Detailed ISO-10303-21 STEP AP214 (`AUTOMOTIVE_DESIGN`) Mechanical Envelope Exporter
 * (`step-detailed`) for Tracera Plugin 3D.
 *
 * Emits strictly watertight `MANIFOLD_SOLID_BREP` -> `CLOSED_SHELL` B-Rep solids:
 * - Exact extruded PCB substrate slab with `FACE_BOUND` cutout holes
 * - True mechanical XY component envelopes (`body ∪ pad_extents`)
 * - 16-gon cylindrical solids for electrolytic cans
 * - Stepped dual-solids for tact switches (base + 16-gon actuator), pin headers/JST/terminals,
 *   and USB-C receptacles (shell + terminal step)
 * - Bottom THT pin-tail protrusion keepout solids (-2.5 mm below bottom surface) for enclosure fit-checks
 * - Real manufacturer models (`comp.model3d`): exact placed bounding envelope solid (mesh bbox or STEP
 *   `CARTESIAN_POINT` extents, KiCad offset/rotation applied) + verbatim STEP passthrough files
 *   (`models/*.step`) with a `board_detailed_assembly.json` placement manifest for CAD re-assembly
 *
 * Every emitted CLOSED_SHELL satisfies:
 * - Euler invariant `V - E + F = 2` (for both genus-0 solids and multi-bound cutout prisms)
 * - Every `EDGE_CURVE` shared by exactly 2 `ORIENTED_EDGE`s with opposite `.T.`/`.F.` orientation
 * - 100% deterministic output (fixed `1980-01-01T00:00:00` header, zero timestamps, mm units)
 */

import {
  classifyComponent,
  isPhysicalComponent,
  localMechanicalEnvelope,
  localPthEnvelope,
} from "./classify.ts";
import {
  BoardIrV1,
  ComponentIr,
  isBottomSide,
  localToBoardNm,
  NM_PER_MM,
  normalizeCcw,
  polygonArea2x,
  Pt2,
  RectNm,
  rectLocalToWorldCcw,
  regularPolygonCcw,
} from "./ir.ts";
import { GltfExportOptions, resolveModelsForBoard } from "./gltf_detailed.ts";
import {
  MAX_STEP_PASSTHROUGH_BYTES,
  placedLocalEnvelopeMm,
  ResolvedComponentModel,
} from "./model_loader.ts";
import { readFileSync } from "node:fs";
import { basename, extname } from "node:path";

export const THT_PINTAIL_KEEPOUT_MM = 2.5;

export interface StepExportOptions extends Pick<
  GltfExportOptions,
  "external_models" | "model_roots" | "model_env" | "bundled_models_dir" | "resolved_models"
> {
  include_tht_keepouts?: boolean;
  /** Copy referenced manufacturer `.step` files verbatim into `models/` (default true). */
  include_step_passthrough?: boolean;
}

export interface StepPassthroughFile {
  rel_path: string;
  bytes: Uint8Array;
}

export interface StepAssemblyPart {
  refdes: string;
  model: string;
  source_rel: string;
  side: "top" | "bottom";
  position_mm: [number, number, number];
  rotation_deg: number;
  model_offset_mm: [number, number, number];
  model_rotation_deg: [number, number, number];
}

export interface StepExportResult {
  step: string;
  passthrough: StepPassthroughFile[];
  assembly: { schema: string; units: "mm"; board: string; board_thickness_mm: number; parts: StepAssemblyPart[] } | null;
  stats: {
    solid_count: number;
    component_count: number;
    skipped_count: number;
    tht_keepout_count: number;
    entity_count: number;
    external_envelope_count: number;
    passthrough_count: number;
    passthrough_skipped: string[];
  };
}

function nmToMm(nm: number): number {
  const v = nm / NM_PER_MM;
  return v === 0 ? 0 : v;
}

export function fmtStepNum(v: number): string {
  const c = !Number.isFinite(v) || Math.abs(v) < 1e-9 ? 0 : v;
  let s = c.toFixed(6);
  // Strip trailing zeros while preserving at least one digit after '.'
  let end = s.length;
  while (end > 0 && s[end - 1] === "0") {
    end--;
  }
  s = s.slice(0, end);
  if (s.endsWith(".")) {
    s += "0";
  }
  if (s === "-0.0") return "0.0";
  return s;
}

function stepEscape(s: string): string {
  let out = "";
  for (let i = 0; i < s.length; i++) {
    const ch = s[i];
    const code = s.charCodeAt(i);
    if (ch === "'") {
      out += "''";
    } else if (ch === "\n" || ch === "\r") {
      out += " ";
    } else if (code >= 0x20 && code <= 0x7e) {
      out += ch;
    } else {
      out += "_";
    }
  }
  return out;
}

class StepWriter {
  nextId = 1;
  readonly lines: string[] = [];

  emit(entity: string): number {
    const id = this.nextId++;
    this.lines.push(`#${id} = ${entity};`);
    return id;
  }

  pt3(x: number, y: number, z: number): number {
    return this.emit(
      `CARTESIAN_POINT('',(${fmtStepNum(x)},${fmtStepNum(y)},${fmtStepNum(z)}))`,
    );
  }

  dir3(x: number, y: number, z: number): number {
    return this.emit(
      `DIRECTION('',(${fmtStepNum(x)},${fmtStepNum(y)},${fmtStepNum(z)}))`,
    );
  }

  edgeCurve(
    v0: number,
    v1: number,
    p0: [number, number, number],
    p1: [number, number, number],
  ): number {
    const dx = p1[0] - p0[0];
    const dy = p1[1] - p0[1];
    const dz = p1[2] - p0[2];
    const len = Math.max(1e-9, Math.hypot(dx, dy, dz));
    const origin = this.pt3(p0[0], p0[1], p0[2]);
    const dir = this.dir3(dx / len, dy / len, dz / len);
    const vec = this.emit(`VECTOR('',#${dir},1.0)`);
    const line = this.emit(`LINE('',#${origin},#${vec})`);
    return this.emit(`EDGE_CURVE('',#${v0},#${v1},#${line},.T.)`);
  }

  plane(
    origin: [number, number, number],
    normal: [number, number, number],
    refDir: [number, number, number],
  ): number {
    const o = this.pt3(origin[0], origin[1], origin[2]);
    const n = this.dir3(normal[0], normal[1], normal[2]);
    const r = this.dir3(refDir[0], refDir[1], refDir[2]);
    const ax = this.emit(`AXIS2_PLACEMENT_3D('',#${o},#${n},#${r})`);
    return this.emit(`PLANE('',#${ax})`);
  }

  /**
   * Emit a watertight `MANIFOLD_SOLID_BREP` extruded from CCW `outer` polygon
   * (plus optional CCW `holes`) over `[z0Mm, z1Mm]`.
   */
  emitPrismSolid(
    name: string,
    outer: readonly Pt2[],
    holes: readonly Pt2[][],
    z0Mm: number,
    z1Mm: number,
  ): number | null {
    const poly = normalizeCcw(outer);
    const n = poly.length;
    if (n < 3 || z1Mm - z0Mm < 1e-4 || polygonArea2x(poly) === 0n) {
      return null;
    }

    const faces: number[] = [];

    // Outer vertices
    const pb: [number, number, number][] = [];
    const ptTop: [number, number, number][] = [];
    const vb: number[] = [];
    const vt: number[] = [];

    for (const p of poly) {
      const x = nmToMm(p[0]);
      const y = nmToMm(p[1]);
      pb.push([x, y, z0Mm]);
      ptTop.push([x, y, z1Mm]);
      const cb = this.pt3(x, y, z0Mm);
      vb.push(this.emit(`VERTEX_POINT('',#${cb})`));
      const ct = this.pt3(x, y, z1Mm);
      vt.push(this.emit(`VERTEX_POINT('',#${ct})`));
    }

    // Outer edges
    const eb: number[] = [];
    const et: number[] = [];
    const ev: number[] = [];
    for (let i = 0; i < n; i++) {
      const j = (i + 1) % n;
      eb.push(this.edgeCurve(vb[i], vb[j], pb[i], pb[j]));
      et.push(this.edgeCurve(vt[i], vt[j], ptTop[i], ptTop[j]));
      ev.push(this.edgeCurve(vb[i], vt[i], pb[i], ptTop[i]));
    }

    // Outer side wall faces (outward normals)
    for (let i = 0; i < n; i++) {
      const j = (i + 1) % n;
      const dx = pb[j][0] - pb[i][0];
      const dy = pb[j][1] - pb[i][1];
      const len = Math.max(1e-9, Math.hypot(dx, dy));
      const nx = dy / len;
      const ny = -dx / len;
      const rx = dx / len;
      const ry = dy / len;
      const oe0 = this.emit(`ORIENTED_EDGE('',*,*,#${eb[i]},.T.)`);
      const oe1 = this.emit(`ORIENTED_EDGE('',*,*,#${ev[j]},.T.)`);
      const oe2 = this.emit(`ORIENTED_EDGE('',*,*,#${et[i]},.F.)`);
      const oe3 = this.emit(`ORIENTED_EDGE('',*,*,#${ev[i]},.F.)`);
      const el = this.emit(`EDGE_LOOP('',(#${oe0},#${oe1},#${oe2},#${oe3}))`);
      const fb = this.emit(`FACE_OUTER_BOUND('',#${el},.T.)`);
      const pl = this.plane(pb[i], [nx, ny, 0], [rx, ry, 0]);
      faces.push(this.emit(`ADVANCED_FACE('',(#${fb}),#${pl},.T.)`));
    }

    // Top & bottom outer bounds
    const topBounds: number[] = [];
    const botBounds: number[] = [];

    const topOes = et.map((e) => `#${this.emit(`ORIENTED_EDGE('',*,*,#${e},.T.)`)}`);
    const topLoop = this.emit(`EDGE_LOOP('',(${topOes.join(",")}))`);
    topBounds.push(this.emit(`FACE_OUTER_BOUND('',#${topLoop},.T.)`));

    const botOes = [...eb]
      .reverse()
      .map((e) => `#${this.emit(`ORIENTED_EDGE('',*,*,#${e},.F.)`)}`);
    const botLoop = this.emit(`EDGE_LOOP('',(${botOes.join(",")}))`);
    botBounds.push(this.emit(`FACE_OUTER_BOUND('',#${botLoop},.T.)`));

    // Optional interior cutout holes (inner FACE_BOUNDs + inward wall faces)
    for (const hole of holes) {
      const hpoly = normalizeCcw(hole);
      const hn = hpoly.length;
      if (hn < 3 || polygonArea2x(hpoly) === 0n) continue;

      const hpb: [number, number, number][] = [];
      const hpt: [number, number, number][] = [];
      const hvb: number[] = [];
      const hvt: number[] = [];
      for (const p of hpoly) {
        const x = nmToMm(p[0]);
        const y = nmToMm(p[1]);
        hpb.push([x, y, z0Mm]);
        hpt.push([x, y, z1Mm]);
        const cb = this.pt3(x, y, z0Mm);
        hvb.push(this.emit(`VERTEX_POINT('',#${cb})`));
        const ct = this.pt3(x, y, z1Mm);
        hvt.push(this.emit(`VERTEX_POINT('',#${ct})`));
      }

      const heb: number[] = [];
      const het: number[] = [];
      const hev: number[] = [];
      for (let i = 0; i < hn; i++) {
        const j = (i + 1) % hn;
        heb.push(this.edgeCurve(hvb[i], hvb[j], hpb[i], hpb[j]));
        het.push(this.edgeCurve(hvt[i], hvt[j], hpt[i], hpt[j]));
        hev.push(this.edgeCurve(hvb[i], hvt[i], hpb[i], hpt[i]));
      }

      // Inward cutout walls
      for (let i = 0; i < hn; i++) {
        const j = (i + 1) % hn;
        const dx = hpb[j][0] - hpb[i][0];
        const dy = hpb[j][1] - hpb[i][1];
        const len = Math.max(1e-9, Math.hypot(dx, dy));
        const nx = -dy / len;
        const ny = dx / len;
        const rx = -dx / len;
        const ry = -dy / len;
        const oe0 = this.emit(`ORIENTED_EDGE('',*,*,#${heb[i]},.F.)`);
        const oe1 = this.emit(`ORIENTED_EDGE('',*,*,#${hev[i]},.T.)`);
        const oe2 = this.emit(`ORIENTED_EDGE('',*,*,#${het[i]},.T.)`);
        const oe3 = this.emit(`ORIENTED_EDGE('',*,*,#${hev[j]},.F.)`);
        const el = this.emit(`EDGE_LOOP('',(#${oe0},#${oe1},#${oe2},#${oe3}))`);
        const fb = this.emit(`FACE_OUTER_BOUND('',#${el},.T.)`);
        const pl = this.plane(hpb[j], [nx, ny, 0], [rx, ry, 0]);
        faces.push(this.emit(`ADVANCED_FACE('',(#${fb}),#${pl},.T.)`));
      }

      // Top hole inner bound (CW looking from +Z -> reverse het with .F.)
      const hTopOes = [...het]
        .reverse()
        .map((e) => `#${this.emit(`ORIENTED_EDGE('',*,*,#${e},.F.)`)}`);
      const hTopLoop = this.emit(`EDGE_LOOP('',(${hTopOes.join(",")}))`);
      topBounds.push(this.emit(`FACE_BOUND('',#${hTopLoop},.T.)`));

      // Bottom hole inner bound (CW looking from -Z -> forward heb with .T.)
      const hBotOes = heb.map((e) => `#${this.emit(`ORIENTED_EDGE('',*,*,#${e},.T.)`)}`);
      const hBotLoop = this.emit(`EDGE_LOOP('',(${hBotOes.join(",")}))`);
      botBounds.push(this.emit(`FACE_BOUND('',#${hBotLoop},.T.)`));
    }

    // Top (+Z) and Bottom (-Z) faces
    const topPlane = this.plane(ptTop[0], [0, 0, 1], [1, 0, 0]);
    const topBStr = topBounds.map((id) => `#${id}`).join(",");
    faces.push(this.emit(`ADVANCED_FACE('',(${topBStr}),#${topPlane},.T.)`));

    const botPlane = this.plane(pb[0], [0, 0, -1], [1, 0, 0]);
    const botBStr = botBounds.map((id) => `#${id}`).join(",");
    faces.push(this.emit(`ADVANCED_FACE('',(${botBStr}),#${botPlane},.T.)`));

    const faceRefs = faces.map((id) => `#${id}`).join(",");
    const shell = this.emit(`CLOSED_SHELL('',(${faceRefs}))`);
    return this.emit(`MANIFOLD_SOLID_BREP('${stepEscape(name)}',#${shell})`);
  }
}

function zSpanMm(
  isBottom: boolean,
  halfTMm: number,
  loMm: number,
  hiMm: number,
): [number, number] {
  if (isBottom) {
    return [-halfTMm - hiMm, -halfTMm - loMm];
  }
  return [halfTMm + loMm, halfTMm + hiMm];
}

function clamp(v: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, v));
}

function insetRectNm(r: RectNm, frac: number): RectNm {
  const w = r[2] - r[0];
  const h = r[3] - r[1];
  const dx = Math.round(w * frac);
  const dy = Math.round(h * frac);
  if (w - 2 * dx < 200_000 || h - 2 * dy < 200_000) return r;
  return [r[0] + dx, r[1] + dy, r[2] - dx, r[3] - dy];
}

function emitComponentSolids(
  w: StepWriter,
  comp: ComponentIr,
  halfTMm: number,
  includeThtKeepouts: boolean,
  ext?: ResolvedComponentModel,
): { solids: number[]; thtKeepouts: number } {
  const cls = classifyComponent(comp);
  const bottom = isBottomSide(comp.side);
  const rot = comp.rot_mdeg ?? 0;
  const env = localMechanicalEnvelope(comp); // body ∪ pad_extents
  const body =
    comp.body && comp.body[2] > comp.body[0] && comp.body[3] > comp.body[1]
      ? comp.body
      : env;

  const hMm = nmToMm(cls.heightNm);
  const solids: number[] = [];
  let thtKeepouts = 0;

  const emitRectStep = (name: string, rect: RectNm, loMm: number, hiMm: number) => {
    const corners = rectLocalToWorldCcw(rect, comp.pos, rot, bottom);
    const [z0, z1] = zSpanMm(bottom, halfTMm, loMm, hiMm);
    const sid = w.emitPrismSolid(name, corners, [], z0, z1);
    if (sid !== null) solids.push(sid);
  };

  const emitCylStep = (
    name: string,
    localCenter: Pt2,
    radiusNm: number,
    sides: number,
    loMm: number,
    hiMm: number,
  ) => {
    const wc = localToBoardNm(localCenter, comp.pos, rot, bottom);
    const poly = regularPolygonCcw(wc[0], wc[1], radiusNm, sides);
    const [z0, z1] = zSpanMm(bottom, halfTMm, loMm, hiMm);
    const sid = w.emitPrismSolid(name, poly, [], z0, z1);
    if (sid !== null) solids.push(sid);
  };

  if (ext) {
    // Exact placed envelope of the real manufacturer model (component-local, KiCad transform applied).
    const e = placedLocalEnvelopeMm(ext);
    const rect: RectNm = [
      Math.round(e.min[0] * NM_PER_MM),
      Math.round(e.min[1] * NM_PER_MM),
      Math.round(e.max[0] * NM_PER_MM),
      Math.round(e.max[1] * NM_PER_MM),
    ];
    const lo = Math.max(0, e.min[2]);
    const hi = Math.max(lo + 0.05, e.max[2]);
    if (rect[2] - rect[0] >= 10_000 && rect[3] - rect[1] >= 10_000) {
      const stem = basename(ext.stepPath ?? ext.meshPath ?? ext.requestedPath).replace(/[^A-Za-z0-9_.-]/g, "_");
      emitRectStep(`${comp.refdes}_EXT_${stem}`, rect, lo, hi);
    } else {
      emitRectStep(`${comp.refdes}_${comp.footprint_name}`, env, 0, hMm);
    }
  } else if (cls.archetype === "ElectrolyticCan") {
    // Baseplate envelope + 16-gon cylindrical aluminum can solid
    const baseHMm = clamp(hMm * 0.12, 0.35, Math.min(0.9, hMm * 0.4));
    emitRectStep(`${comp.refdes}_Baseplate`, env, 0, baseHMm);
    const cx = Math.round((body[0] + body[2]) / 2);
    const cy = Math.round((body[1] + body[3]) / 2);
    const canR = Math.max(400_000, Math.round(Math.min(body[2] - body[0], body[3] - body[1]) * 0.46));
    emitCylStep(`${comp.refdes}_Can_16gon`, [cx, cy], canR, 16, baseHMm, hMm);
  } else if (cls.archetype === "TactSwitch") {
    // Stepped dual-solid: switch base envelope + 16-gon cylindrical button actuator
    const baseHMm = clamp(hMm * 0.56, 0.8, Math.max(0.9, hMm - 0.5));
    emitRectStep(`${comp.refdes}_Switch_Base`, env, 0, baseHMm);
    const cx = Math.round((body[0] + body[2]) / 2);
    const cy = Math.round((body[1] + body[3]) / 2);
    const actR = clamp(
      Math.round(Math.min(body[2] - body[0], body[3] - body[1]) * 0.28),
      500_000,
      1_900_000,
    );
    emitCylStep(`${comp.refdes}_Switch_Actuator_16gon`, [cx, cy], actR, 16, baseHMm, hMm);
  } else if (cls.archetype === "HeaderJstTerminal") {
    // Stepped dual-solid: insulator/base envelope + upper pin-field/shroud envelope
    const baseHMm =
      cls.headerKind === "pin_header"
        ? clamp(2.54, 1.0, Math.max(1.1, hMm * 0.40))
        : clamp(hMm * 0.35, 0.8, Math.max(1.0, hMm - 0.5));
    emitRectStep(`${comp.refdes}_Header_Base`, env, 0, baseHMm);
    const upperRect =
      cls.headerKind === "pin_header"
        ? localPthEnvelope(comp) ?? insetRectNm(body, 0.15)
        : body;
    emitRectStep(`${comp.refdes}_Header_Upper`, upperRect, baseHMm, hMm);
  } else if (cls.archetype === "RfShieldModule") {
    // Stepped dual-solid: PCB carrier envelope + brushed metal RF shield can envelope
    const carrierHMm = clamp(hMm * 0.25, 0.5, Math.max(0.55, Math.min(0.9, hMm - 0.5)));
    emitRectStep(`${comp.refdes}_Module_Carrier`, env, 0, carrierHMm);
    emitRectStep(`${comp.refdes}_RF_Shield_Can`, insetRectNm(body, 0.06), carrierHMm, hMm);
  } else if (cls.archetype === "UsbCReceptacle") {
    // Stepped dual-solid: full footprint terminal step + upper metal shell envelope
    const stepHMm = clamp(hMm * 0.22, 0.4, 0.8);
    emitRectStep(`${comp.refdes}_USBC_Footprint`, env, 0, stepHMm);
    emitRectStep(`${comp.refdes}_USBC_Shell`, body, stepHMm, hMm);
  } else {
    // True mechanical XY envelope (`body ∪ pad_extents`)
    const solidName = `${comp.refdes}_${comp.footprint_name}`;
    emitRectStep(solidName, env, 0, hMm);
  }

  // Bottom THT pin-tail protrusion keepout solid (-2.5 mm below opposite board surface)
  if (includeThtKeepouts && cls.hasThtPins) {
    const pthRect = localPthEnvelope(comp) ?? env;
    const corners = rectLocalToWorldCcw(pthRect, comp.pos, rot, bottom);
    const [kz0, kz1] = bottom
      ? [halfTMm, halfTMm + THT_PINTAIL_KEEPOUT_MM]
      : [-halfTMm - THT_PINTAIL_KEEPOUT_MM, -halfTMm];
    const kid = w.emitPrismSolid(
      `${comp.refdes}_THT_PinTail_Keepout`,
      corners,
      [],
      kz0,
      kz1,
    );
    if (kid !== null) {
      solids.push(kid);
      thtKeepouts++;
    }
  }

  return { solids, thtKeepouts };
}

export function exportStepDetailed(
  board: BoardIrV1,
  options: StepExportOptions = {},
): StepExportResult {
  if (!board.outline || !board.outline.outer || board.outline.outer.length < 3) {
    throw new Error("board_ir_v1 requires a valid outline.outer polygon (>= 3 vertices) for STEP export");
  }

  const includeThtKeepouts = options.include_tht_keepouts ?? true;
  const outline = board.outline;
  const thicknessNm = Math.max(100_000, Math.round(outline.thickness_nm || 1_600_000));
  const halfTMm = nmToMm(thicknessNm) * 0.5;

  const w = new StepWriter();

  // AP214 Product Definition & Geometric Representation Context (mm, rad, sr)
  const appCtx = w.emit("APPLICATION_CONTEXT('automotive design')");
  w.emit(
    `APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#${appCtx})`,
  );
  const prodCtx = w.emit(`PRODUCT_CONTEXT('',#${appCtx},'mechanical')`);
  const prod = w.emit(`PRODUCT('PCB_Detailed','Tracera Detailed PCB','',(#${prodCtx}))`);
  const pdf = w.emit(`PRODUCT_DEFINITION_FORMATION('',$,#${prod})`);
  const pdCtx = w.emit(`PRODUCT_DEFINITION_CONTEXT('part definition',#${appCtx},'design')`);
  const pd = w.emit(`PRODUCT_DEFINITION('design','',#${pdf},#${pdCtx})`);
  const pds = w.emit(`PRODUCT_DEFINITION_SHAPE('','',#${pd})`);

  const lenUnit = w.emit("( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) )");
  const angUnit = w.emit("( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) )");
  const srUnit = w.emit("( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() )");
  const unc = w.emit(
    `UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-04),#${lenUnit},'distance_accuracy_value','confusion accuracy')`,
  );
  const geomCtx = w.emit(
    `( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#${unc})) GLOBAL_UNIT_ASSIGNED_CONTEXT((#${lenUnit},#${angUnit},#${srUnit})) REPRESENTATION_CONTEXT('Context #1','3D Context with UNIT and UNCERTAINTY') )`,
  );

  const origin = w.pt3(0, 0, 0);
  const zDir = w.dir3(0, 0, 1);
  const xDir = w.dir3(1, 0, 0);
  const rootAxis = w.emit(`AXIS2_PLACEMENT_3D('Origin',#${origin},#${zDir},#${xDir})`);

  const items: number[] = [rootAxis];
  let solidCount = 0;

  // 1. PCB Substrate solid (with FACE_BOUND cutout holes)
  const subId = w.emitPrismSolid(
    "PCB_Substrate",
    outline.outer,
    outline.cutouts ?? [],
    -halfTMm,
    halfTMm,
  );
  if (subId !== null) {
    items.push(subId);
    solidCount++;
  }

  // 2. Deterministic sorted physical components -> detailed mechanical B-Rep solids
  const components = [...(board.components ?? [])].sort((a, b) =>
    a.refdes < b.refdes ? -1 : a.refdes > b.refdes ? 1 : 0,
  );

  let componentCount = 0;
  let skippedCount = 0;
  let thtKeepoutCount = 0;
  let externalEnvelopeCount = 0;
  const modelRes = resolveModelsForBoard(board, options);

  for (const comp of components) {
    if (!isPhysicalComponent(comp)) {
      skippedCount++;
      continue;
    }
    componentCount++;
    const ext = modelRes.models.get(comp.refdes);
    if (ext) externalEnvelopeCount++;
    const res = emitComponentSolids(w, comp, halfTMm, includeThtKeepouts, ext);
    for (const sid of res.solids) {
      items.push(sid);
      solidCount++;
    }
    thtKeepoutCount += res.thtKeepouts;
  }

  if (solidCount === 0) {
    throw new Error("cannot export empty 3D B-Rep to STEP");
  }

  const itemRefs = items.map((id) => `#${id}`).join(",");
  const rep = w.emit(`ADVANCED_BREP_SHAPE_REPRESENTATION('PCB_Detailed',(${itemRefs}),#${geomCtx})`);
  w.emit(`SHAPE_DEFINITION_REPRESENTATION(#${pds},#${rep})`);

  const header = [
    "ISO-10303-21;",
    "HEADER;",
    "FILE_DESCRIPTION(('Tracera Detailed 3D PCB Mechanical Envelope Model'),'2;1');",
    "FILE_NAME('board_detailed.step','1980-01-01T00:00:00',('Tracera'),('Tracera'),'Tracera Plugin 3D 1.0.0','Tracera','');",
    "FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));",
    "ENDSEC;",
    "DATA;",
  ];
  const footer = ["ENDSEC;", "END-ISO-10303-21;", ""];

  // STEP passthrough: verbatim manufacturer STEP files + placement manifest (KiCad model semantics).
  const passthrough: StepPassthroughFile[] = [];
  const passthroughSkipped: string[] = [];
  const parts: StepAssemblyPart[] = [];
  if (options.include_step_passthrough ?? true) {
    const relBySource = new Map<string, string>();
    const usedNames = new Set<string>();
    let budget = MAX_STEP_PASSTHROUGH_BYTES;
    for (const comp of components) {
      const ext = modelRes.models.get(comp.refdes);
      if (!ext || !ext.stepPath || !isPhysicalComponent(comp)) continue;
      let rel = relBySource.get(ext.stepPath);
      if (!rel) {
        let bytes: Uint8Array;
        try {
          bytes = new Uint8Array(readFileSync(ext.stepPath));
        } catch (e) {
          passthroughSkipped.push(`${comp.refdes}: ${(e as Error).message}`);
          continue;
        }
        if (bytes.byteLength > budget || passthrough.length >= 12) {
          passthroughSkipped.push(`${comp.refdes}: STEP passthrough budget exhausted`);
          continue;
        }
        budget -= bytes.byteLength;
        const stem = basename(ext.stepPath, extname(ext.stepPath)).replace(/[^A-Za-z0-9_.-]/g, "_").slice(0, 80) || "model";
        let name = `${stem}.step`;
        for (let k = 2; usedNames.has(name.toLowerCase()); k++) name = `${stem}_${k}.step`;
        usedNames.add(name.toLowerCase());
        rel = `models/${name}`;
        relBySource.set(ext.stepPath, rel);
        passthrough.push({ rel_path: rel, bytes });
      }
      const bottom = isBottomSide(comp.side);
      const m3 = comp.model3d!;
      const off = m3.offset_nm ?? [0, 0, 0];
      const rot = m3.rot_mdeg ?? [0, 0, 0];
      parts.push({
        refdes: comp.refdes,
        model: rel,
        source_rel: ext.stepRel ?? basename(ext.stepPath),
        side: bottom ? "bottom" : "top",
        position_mm: [
          Number(fmtStepNum(comp.pos[0] / NM_PER_MM)),
          Number(fmtStepNum(comp.pos[1] / NM_PER_MM)),
          Number(fmtStepNum(bottom ? -halfTMm : halfTMm)),
        ],
        rotation_deg: (comp.rot_mdeg ?? 0) / 1000,
        model_offset_mm: [off[0] / 1e6, off[1] / 1e6, off[2] / 1e6],
        model_rotation_deg: [rot[0] / 1000, rot[1] / 1000, rot[2] / 1000],
      });
    }
  }

  return {
    step: [...header, ...w.lines, ...footer].join("\n"),
    passthrough,
    assembly:
      parts.length > 0
        ? {
            schema: "tracera.step_assembly.v1 (KiCad model transform: T(offset)*Rz(-rz)*Ry(-ry)*Rx(-rx); bottom = rotate 180 deg about local Y)",
            units: "mm",
            board: "board_detailed.step",
            board_thickness_mm: Number(fmtStepNum(halfTMm * 2)),
            parts,
          }
        : null,
    stats: {
      solid_count: solidCount,
      component_count: componentCount,
      skipped_count: skippedCount,
      tht_keepout_count: thtKeepoutCount,
      entity_count: w.nextId - 1,
      external_envelope_count: externalEnvelopeCount,
      passthrough_count: passthrough.length,
      passthrough_skipped: passthroughSkipped,
    },
  };
}
