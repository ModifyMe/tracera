/**
 * Real 3D manufacturer model import (zero npm dependencies, pure TypeScript).
 *
 * Formats:
 *  - VRML 2.0 / VRML97 (`.wrl`, optionally gzip-compressed): `Transform` (translation, rotation,
 *    scale, center, scaleOrientation), `Group`/`Collision`/`Anchor`/`Billboard`/`Switch`/`LOD`,
 *    `Shape` + `Appearance`/`Material` (diffuseColor, specularColor, shininess, transparency),
 *    `IndexedFaceSet` (coord.point + coordIndex, convex polygon fan triangulation, `ccw`), `Box`,
 *    and `DEF`/`USE` sharing. Units: KiCad's `1 unit = 0.1 inch = 2.54 mm` (auto-detected; meter
 *    files — the VRML97 standard unit — are detected by their tiny extents and scaled x1000).
 *  - STL (`.stl`): binary (`84 + 50 n` bytes) and ASCII (`solid ... facet ... vertex`), mm.
 *  - Wavefront OBJ (`.obj`): `v`, `f` (triangles / quads / n-gons, `v/vt/vn`, negative indices),
 *    `usemtl` + sibling `mtllib` (`Kd`, `Ks`, `Ns`, `d`/`Tr`), mm.
 *  - STEP (`.step`/`.stp`): B-rep is not tessellated here. A sibling `.wrl`/`.stl`/`.obj` with the same
 *    stem (the KiCad library convention) is used for rendering; the STEP itself provides an exact
 *    `CARTESIAN_POINT` bounding envelope and is passed through verbatim by the STEP exporter.
 *
 * Placement follows KiCad's 3D model semantics so `.trc` `model3d(path, offset, rot)` renders the same
 * as in KiCad: `local = T(offset) * Rz(-rz) * Ry(-ry) * Rx(-rx) * S(scale) * p` (mm, footprint frame,
 * Z-up, z = 0 on the board surface). KiCad-convention files (`.wrl`, `.step`) keep their origin; generic
 * meshes (`.stl`, `.obj`) are aligned onto the footprint body center with their bottom on the board.
 *
 * Path resolution is strictly sandboxed: only files inside the allowed roots (explicit roots,
 * `TRACERA_3D_MODEL_DIRS`, `KICAD9/8/7_3DMODEL_DIR`, bundled `models/`) are ever read, `..` segments
 * are refused, symlinks are resolved before the containment check, and size/triangle caps apply.
 */

import { existsSync, readFileSync, realpathSync, statSync } from "node:fs";
import { basename, dirname, extname, isAbsolute, join, resolve, sep } from "node:path";
import { gunzipSync } from "node:zlib";
import { earcutPolygon } from "./earcut.ts";
import type { Pt2 } from "./ir.ts";

export const MAX_MODEL_FILE_BYTES = 5 * 1024 * 1024;
export const MAX_MODEL_TRIANGLES = 12_000;
export const MAX_VRML_VISITED_NODES = 50_000;
export const MAX_VRML_TRIANGLES = MAX_MODEL_TRIANGLES * 4; // 48_000
/** Whole-board external triangle budget (keeps `board_3d.html` far below the 16 MiB plugin stdout cap). */
export const MAX_TOTAL_EXTERNAL_TRIANGLES = 60_000;
/** Raw STEP passthrough budget for `step-detailed` (base64 inflates by 4/3 inside the 16 MiB stdout cap). */
export const MAX_STEP_PASSTHROUGH_BYTES = 8 * 1024 * 1024;
export const KICAD_VRML_UNIT_MM = 2.54;

export type ModelFormat = "wrl" | "stl" | "obj" | "step";
export type Vec3 = [number, number, number];

export interface ModelMaterial {
  name: string;
  baseColorFactor: [number, number, number, number];
  metallicFactor: number;
  roughnessFactor: number;
}

/** Unindexed triangle soup per material: 9 numbers (3 vertices x XYZ, mm, Z-up) per triangle. */
export interface ModelGroup {
  material: number;
  positions: number[];
}

export interface LoadedModel {
  format: ModelFormat;
  materials: ModelMaterial[];
  groups: ModelGroup[];
  triangleCount: number;
  bboxMm: { min: Vec3; max: Vec3 };
  /** mm per file unit that was applied (VRML 2.54 / 1000 / 1; STL/OBJ 1). */
  unitScaleMm: number;
  notes: string[];
  decimated?: boolean;
  originalTriangleCount?: number;
}

export class ModelError extends Error {}

// ---------------------------------------------------------------------------------------------
// Small affine math (row-major 3x4: [a b c tx; d e f ty; g h i tz])
// ---------------------------------------------------------------------------------------------

export type Affine = number[];

export const IDENTITY: Affine = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0];

export function mulAffine(A: Affine, B: Affine): Affine {
  const r: number[] = new Array(12);
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      r[i * 4 + j] = A[i * 4] * B[j] + A[i * 4 + 1] * B[4 + j] + A[i * 4 + 2] * B[8 + j];
    }
    r[i * 4 + 3] = A[i * 4] * B[3] + A[i * 4 + 1] * B[7] + A[i * 4 + 2] * B[11] + A[i * 4 + 3];
  }
  return r;
}

export function applyAffine(M: Affine, x: number, y: number, z: number): Vec3 {
  return [
    M[0] * x + M[1] * y + M[2] * z + M[3],
    M[4] * x + M[5] * y + M[6] * z + M[7],
    M[8] * x + M[9] * y + M[10] * z + M[11],
  ];
}

function det3(M: Affine): number {
  return (
    M[0] * (M[5] * M[10] - M[6] * M[9]) -
    M[1] * (M[4] * M[10] - M[6] * M[8]) +
    M[2] * (M[4] * M[9] - M[5] * M[8])
  );
}

export function translation(x: number, y: number, z: number): Affine {
  return [1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z];
}

export function scaling(x: number, y: number, z: number): Affine {
  return [x, 0, 0, 0, 0, y, 0, 0, 0, 0, z, 0];
}

/** Rodrigues rotation about axis (x, y, z) by `angle` radians (right-hand rule). */
export function axisAngle(x: number, y: number, z: number, angle: number): Affine {
  const len = Math.hypot(x, y, z);
  if (len < 1e-12 || angle === 0) return [...IDENTITY];
  const ux = x / len;
  const uy = y / len;
  const uz = z / len;
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  const t = 1 - c;
  return [
    t * ux * ux + c, t * ux * uy - s * uz, t * ux * uz + s * uy, 0,
    t * ux * uy + s * uz, t * uy * uy + c, t * uy * uz - s * ux, 0,
    t * ux * uz - s * uy, t * uy * uz + s * ux, t * uz * uz + c, 0,
  ];
}

// ---------------------------------------------------------------------------------------------
// Material helpers
// ---------------------------------------------------------------------------------------------

const clamp01 = (v: number) => (Number.isFinite(v) ? Math.max(0, Math.min(1, v)) : 0);
const srgbToLinear = (c: number) => Math.pow(clamp01(c), 2.2);
const round4 = (v: number) => Math.round(v * 10_000) / 10_000;

/** Convert classic Phong-style (VRML/MTL) parameters into a glTF metallic-roughness material. */
export function phongToPbr(
  name: string,
  diffuse: Vec3,
  specular: Vec3,
  shininess01: number,
  transparency01: number,
): ModelMaterial {
  const specLum = 0.2126 * clamp01(specular[0]) + 0.7152 * clamp01(specular[1]) + 0.0722 * clamp01(specular[2]);
  const metallic = specLum >= 0.5 ? 0.85 : specLum >= 0.25 ? 0.4 : 0.05;
  const roughness = Math.max(0.12, Math.min(0.9, 1 - Math.sqrt(clamp01(shininess01))));
  return {
    name,
    baseColorFactor: [
      round4(srgbToLinear(diffuse[0])),
      round4(srgbToLinear(diffuse[1])),
      round4(srgbToLinear(diffuse[2])),
      round4(Math.max(0.05, 1 - clamp01(transparency01))),
    ],
    metallicFactor: round4(metallic),
    roughnessFactor: round4(roughness),
  };
}

const DEFAULT_MESH_MATERIAL: ModelMaterial = {
  name: "Mesh_Default",
  baseColorFactor: [0.36, 0.37, 0.4, 1],
  metallicFactor: 0.1,
  roughnessFactor: 0.5,
};

function finalizeModel(
  format: ModelFormat,
  materials: ModelMaterial[],
  groups: ModelGroup[],
  unitScaleMm: number,
  notes: string[],
): LoadedModel {
  const min: Vec3 = [Infinity, Infinity, Infinity];
  const max: Vec3 = [-Infinity, -Infinity, -Infinity];
  let tris = 0;
  const kept: ModelGroup[] = [];
  for (const g of groups) {
    if (g.positions.length === 0) continue;
    for (let i = 0; i < g.positions.length; i += 3) {
      for (let k = 0; k < 3; k++) {
        const v = g.positions[i + k];
        if (!Number.isFinite(v)) throw new ModelError(`${format}: non-finite vertex coordinate`);
        if (v < min[k]) min[k] = v;
        if (v > max[k]) max[k] = v;
      }
    }
    tris += g.positions.length / 9;
    kept.push(g);
  }
  if (tris === 0) throw new ModelError(`${format}: model contains no triangles`);
  // Drop unused materials and remap indices deterministically.
  const used = [...new Set(kept.map((g) => g.material))].sort((a, b) => a - b);
  const remap = new Map(used.map((m, i) => [m, i]));
  return {
    format,
    materials: used.map((m) => materials[m]),
    groups: kept.map((g) => ({ material: remap.get(g.material)!, positions: g.positions })),
    triangleCount: tris,
    bboxMm: { min, max },
    unitScaleMm,
    notes,
  };
}

function pushTriangle(out: number[], a: Vec3, b: Vec3, c: Vec3): boolean {
  const abx = b[0] - a[0], aby = b[1] - a[1], abz = b[2] - a[2];
  const acx = c[0] - a[0], acy = c[1] - a[1], acz = c[2] - a[2];
  const nx = aby * acz - abz * acy;
  const ny = abz * acx - abx * acz;
  const nz = abx * acy - aby * acx;
  if (!(Math.hypot(nx, ny, nz) > 1e-14)) return false; // degenerate
  out.push(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]);
  return true;
}

// ---------------------------------------------------------------------------------------------
// VRML97 tokenizer + generic node parser
// ---------------------------------------------------------------------------------------------

type VVal = number[] | VNode | VNode[] | string[] | boolean | null;

interface VNode {
  type: string;
  fields: Map<string, VVal>;
}

function tokenizeVrml(src: string): string[] {
  const toks: string[] = [];
  const n = src.length;
  let i = 0;
  while (i < n) {
    const ch = src.charCodeAt(i);
    // whitespace + commas
    if (ch <= 32 || ch === 44) {
      i++;
      continue;
    }
    if (ch === 35) {
      // '#' comment to end of line
      while (i < n && src.charCodeAt(i) !== 10 && src.charCodeAt(i) !== 13) i++;
      continue;
    }
    if (ch === 123 || ch === 125 || ch === 91 || ch === 93) {
      toks.push(src[i]);
      i++;
      continue;
    }
    if (ch === 34) {
      let j = i + 1;
      let s = "";
      while (j < n && src.charCodeAt(j) !== 34) {
        if (src.charCodeAt(j) === 92 && j + 1 < n) j++;
        s += src[j];
        j++;
      }
      toks.push("\u0000" + s); // string marker
      i = j + 1;
      continue;
    }
    let j = i;
    while (j < n) {
      const c = src.charCodeAt(j);
      if (c <= 32 || c === 44 || c === 35 || c === 123 || c === 125 || c === 91 || c === 93 || c === 34) break;
      j++;
    }
    toks.push(src.slice(i, j));
    i = j;
  }
  return toks;
}

const NUM_RE = /^[+-]?(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?$/;
const MAX_VRML_DEPTH = 64;

class VrmlParser {
  private pos = 0;
  private readonly defs = new Map<string, VNode>();
  constructor(private readonly toks: string[]) {}

  private peek(k = 0): string | undefined {
    return this.toks[this.pos + k];
  }

  private next(): string {
    const t = this.toks[this.pos++];
    if (t === undefined) throw new ModelError("wrl: unexpected end of file");
    return t;
  }

  private expect(t: string): void {
    const got = this.next();
    if (got !== t) throw new ModelError(`wrl: expected '${t}' but found '${got.replace("\u0000", '"')}'`);
  }

  parseScene(): VNode[] {
    const nodes: VNode[] = [];
    while (this.pos < this.toks.length) {
      const t = this.peek()!;
      if (t === "ROUTE") {
        this.pos += 4; // ROUTE a.b TO c.d
        continue;
      }
      if (t === "PROTO" || t === "EXTERNPROTO") {
        this.skipProto();
        continue;
      }
      const node = this.parseNodeRef(0);
      if (node) nodes.push(node);
    }
    return nodes;
  }

  private skipProto(): void {
    this.next(); // PROTO
    this.next(); // name
    // interface [ ... ] and (PROTO) body { ... } or (EXTERNPROTO) url
    let depth = 0;
    let seenBody = false;
    while (this.pos < this.toks.length) {
      const t = this.next();
      if (t === "[" || t === "{") depth++;
      else if (t === "]" || t === "}") {
        depth--;
        if (depth === 0 && t === "}") seenBody = true;
      }
      if (depth === 0 && (seenBody || t.startsWith("\u0000"))) break;
    }
  }

  private isNodeStart(): boolean {
    const t = this.peek();
    if (t === undefined) return false;
    if (t === "DEF" || t === "USE") return true;
    return this.peek(1) === "{" && /^[A-Za-z_]/.test(t);
  }

  /** Parses `DEF name Node {..}`, `USE name`, or `Node {..}`. Returns null for USE of unknown DEF. */
  private parseNodeRef(depth: number): VNode | null {
    const t = this.next();
    if (t === "USE") {
      const name = this.next();
      return this.defs.get(name) ?? null;
    }
    if (t === "DEF") {
      const name = this.next();
      const type = this.next();
      const node = this.parseNodeBody(type, depth);
      this.defs.set(name, node);
      return node;
    }
    return this.parseNodeBody(t, depth);
  }

  private parseNodeBody(type: string, depth: number): VNode {
    if (depth > MAX_VRML_DEPTH) throw new ModelError("wrl: node nesting too deep");
    this.expect("{");
    const fields = new Map<string, VVal>();
    while (true) {
      const t = this.peek();
      if (t === undefined) throw new ModelError(`wrl: unterminated ${type} node`);
      if (t === "}") {
        this.pos++;
        break;
      }
      const fieldName = this.next();
      if (fieldName === "ROUTE") {
        this.pos += 3;
        continue;
      }
      fields.set(fieldName, this.parseFieldValue(depth));
    }
    return { type, fields };
  }

  private parseFieldValue(depth: number): VVal {
    const t = this.peek();
    if (t === undefined) throw new ModelError("wrl: missing field value");
    if (t === "[") {
      this.pos++;
      const nums: number[] = [];
      const nodes: VNode[] = [];
      const strs: string[] = [];
      while (true) {
        const u = this.peek();
        if (u === undefined) throw new ModelError("wrl: unterminated '[' list");
        if (u === "]") {
          this.pos++;
          break;
        }
        if (NUM_RE.test(u)) {
          nums.push(Number(u));
          this.pos++;
        } else if (u.startsWith("\u0000")) {
          strs.push(u.slice(1));
          this.pos++;
        } else if (this.isNodeStart()) {
          const node = this.parseNodeRef(depth + 1);
          if (node) nodes.push(node);
        } else {
          strs.push(u);
          this.pos++;
        }
      }
      if (nodes.length > 0) return nodes;
      if (strs.length > 0 && nums.length === 0) return strs;
      return nums;
    }
    if (t === "TRUE" || t === "FALSE") {
      this.pos++;
      return t === "TRUE";
    }
    if (t === "NULL") {
      this.pos++;
      return null;
    }
    if (this.isNodeStart()) return this.parseNodeRef(depth + 1);
    if (NUM_RE.test(t)) {
      const nums: number[] = [];
      while (this.peek() !== undefined && NUM_RE.test(this.peek()!)) nums.push(Number(this.next()));
      return nums;
    }
    if (t.startsWith("\u0000")) {
      this.pos++;
      return [t.slice(1)];
    }
    this.pos++;
    return [t];
  }
}

function fNums(node: VNode, name: string): number[] | undefined {
  const v = node.fields.get(name);
  return Array.isArray(v) && (v.length === 0 || typeof v[0] === "number") ? (v as number[]) : undefined;
}

function fNode(node: VNode, name: string): VNode | undefined {
  const v = node.fields.get(name);
  return v && !Array.isArray(v) && typeof v === "object" ? (v as VNode) : undefined;
}

function fNodes(node: VNode, name: string): VNode[] {
  const v = node.fields.get(name);
  if (Array.isArray(v) && v.length > 0 && typeof v[0] === "object") return v as VNode[];
  if (v && !Array.isArray(v) && typeof v === "object") return [v as VNode];
  return [];
}

function fBool(node: VNode, name: string, dflt: boolean): boolean {
  const v = node.fields.get(name);
  return typeof v === "boolean" ? v : dflt;
}

export interface VrmlParseOptions {
  /** `auto` (default): KiCad 2.54 mm/unit unless the extents look like meters. */
  units?: "auto" | "kicad" | "m" | "mm" | "inch";
}

export function parseVrml(src: string, opts: VrmlParseOptions = {}): LoadedModel {
  const head = src.slice(0, 64);
  if (!/^#VRML\s+V2\.0/.test(head)) {
    throw new ModelError("wrl: missing '#VRML V2.0' header (VRML 1.0 is not supported)");
  }
  const nodes = new VrmlParser(tokenizeVrml(src)).parseScene();

  const materials: ModelMaterial[] = [];
  const matIndexByNode = new Map<VNode | null, number>();
  const groupsByMat = new Map<number, number[]>();
  const notes: string[] = [];
  let skippedGeom = 0;
  let visitedNodes = 0;
  let emittedTris = 0;

  const pushVrmlTri = (out: number[], a: Vec3, b: Vec3, c: Vec3) => {
    if (emittedTris >= MAX_VRML_TRIANGLES) {
      throw new ModelError(`wrl: triangle budget (${MAX_VRML_TRIANGLES}) exceeded (possible DEF/USE amplification)`);
    }
    if (pushTriangle(out, a, b, c)) {
      emittedTris++;
      if (emittedTris > MAX_VRML_TRIANGLES) {
        throw new ModelError(`wrl: triangle budget (${MAX_VRML_TRIANGLES}) exceeded (possible DEF/USE amplification)`);
      }
    }
  };

  const materialIndex = (appearance: VNode | undefined): number => {
    const mat = appearance ? fNode(appearance, "material") ?? null : null;
    const cached = matIndexByNode.get(mat);
    if (cached !== undefined) return cached;
    let m: ModelMaterial;
    if (!mat) {
      m = { ...DEFAULT_MESH_MATERIAL, name: "Wrl_Default" };
    } else {
      const d = fNums(mat, "diffuseColor") ?? [0.8, 0.8, 0.8];
      const sp = fNums(mat, "specularColor") ?? [0, 0, 0];
      const sh = fNums(mat, "shininess")?.[0] ?? 0.2;
      const tr = fNums(mat, "transparency")?.[0] ?? 0;
      m = phongToPbr(`Wrl_${materials.length}`, [d[0], d[1], d[2]], [sp[0], sp[1], sp[2]], sh, tr);
    }
    const idx = materials.length;
    materials.push(m);
    matIndexByNode.set(mat, idx);
    return idx;
  };

  const emitIfs = (geom: VNode, M: Affine, mi: number) => {
    const coordNode = fNode(geom, "coord");
    const pts = coordNode ? fNums(coordNode, "point") ?? [] : [];
    const idx = fNums(geom, "coordIndex") ?? [];
    const nPts = Math.floor(pts.length / 3);
    if (nPts === 0 || idx.length === 0) return;
    const flip = !fBool(geom, "ccw", true) !== det3(M) < 0;
    const world: Vec3[] = new Array(nPts);
    for (let i = 0; i < nPts; i++) world[i] = applyAffine(M, pts[i * 3], pts[i * 3 + 1], pts[i * 3 + 2]);
    let out = groupsByMat.get(mi);
    if (!out) groupsByMat.set(mi, (out = []));
    let poly: number[] = [];
    const flush = () => {
      const m = poly.length;
      if (m === 3) {
        const a = world[poly[0]];
        const b = world[poly[1]];
        const c = world[poly[2]];
        if (flip) pushVrmlTri(out!, a, c, b);
        else pushVrmlTri(out!, a, b, c);
      } else if (m >= 4) {
        // Project 3D polygon onto its dominant axis plane (preserving Newell normal orientation)
        // and triangulate with earcut so non-convex faces are exact.
        let nx = 0, ny = 0, nz = 0;
        for (let i = 0; i < m; i++) {
          const p = world[poly[i]];
          const q = world[poly[(i + 1) % m]];
          nx += (p[1] - q[1]) * (p[2] + q[2]);
          ny += (p[2] - q[2]) * (p[0] + q[0]);
          nz += (p[0] - q[0]) * (p[1] + q[1]);
        }
        const ax = Math.abs(nx), ay = Math.abs(ny), az = Math.abs(nz);
        const pts2d: Pt2[] = new Array(m);
        if (az >= ax && az >= ay) {
          for (let i = 0; i < m; i++) {
            const p = world[poly[i]];
            pts2d[i] = nz >= 0 ? [p[0], p[1]] : [p[1], p[0]];
          }
        } else if (ax >= ay && ax >= az) {
          for (let i = 0; i < m; i++) {
            const p = world[poly[i]];
            pts2d[i] = nx >= 0 ? [p[1], p[2]] : [p[2], p[1]];
          }
        } else {
          for (let i = 0; i < m; i++) {
            const p = world[poly[i]];
            pts2d[i] = ny >= 0 ? [p[2], p[0]] : [p[0], p[2]];
          }
        }
        const { indices } = earcutPolygon(pts2d);
        for (let k = 0; k + 2 < indices.length; k += 3) {
          const a = world[poly[indices[k]]];
          const b = world[poly[indices[k + 1]]];
          const c = world[poly[indices[k + 2]]];
          if (flip) pushVrmlTri(out!, a, c, b);
          else pushVrmlTri(out!, a, b, c);
        }
      }
      poly = [];
    };
    for (const raw of idx) {
      const v = Math.trunc(raw);
      if (v < 0) {
        flush();
        continue;
      }
      if (v >= nPts) throw new ModelError(`wrl: coordIndex ${v} out of range (${nPts} points)`);
      poly.push(v);
    }
    flush();
  };

  const emitBox = (geom: VNode, M: Affine, mi: number) => {
    const s = fNums(geom, "size") ?? [2, 2, 2];
    const [hx, hy, hz] = [s[0] / 2, s[1] / 2, s[2] / 2];
    const c: Vec3[] = [];
    for (const z of [-hz, hz]) for (const y of [-hy, hy]) for (const x of [-hx, hx]) c.push(applyAffine(M, x, y, z));
    const faces = [
      [0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5],
    ];
    let out = groupsByMat.get(mi);
    if (!out) groupsByMat.set(mi, (out = []));
    const flip = det3(M) < 0;
    for (const f of faces) {
      const [a, b, cc, d] = f.map((k) => c[k]);
      if (flip) {
        pushVrmlTri(out, a, cc, b);
        pushVrmlTri(out, a, d, cc);
      } else {
        pushVrmlTri(out, a, b, cc);
        pushVrmlTri(out, a, cc, d);
      }
    }
  };

  const visit = (node: VNode, M: Affine, depth: number) => {
    if (depth > MAX_VRML_DEPTH) throw new ModelError("wrl: scene graph too deep");
    if (++visitedNodes > MAX_VRML_VISITED_NODES) {
      throw new ModelError(`wrl: visited node budget (${MAX_VRML_VISITED_NODES}) exceeded (possible DEF/USE amplification)`);
    }
    switch (node.type) {
      case "Transform": {
        const t = fNums(node, "translation") ?? [0, 0, 0];
        const r = fNums(node, "rotation") ?? [0, 0, 1, 0];
        const s = fNums(node, "scale") ?? [1, 1, 1];
        const c = fNums(node, "center") ?? [0, 0, 0];
        const so = fNums(node, "scaleOrientation") ?? [0, 0, 1, 0];
        // VRML97: T * C * R * SR * S * -SR * -C
        let L = translation(t[0], t[1], t[2]);
        L = mulAffine(L, translation(c[0], c[1], c[2]));
        L = mulAffine(L, axisAngle(r[0], r[1], r[2], r[3]));
        L = mulAffine(L, axisAngle(so[0], so[1], so[2], so[3]));
        L = mulAffine(L, scaling(s[0], s[1], s[2]));
        L = mulAffine(L, axisAngle(so[0], so[1], so[2], -so[3]));
        L = mulAffine(L, translation(-c[0], -c[1], -c[2]));
        const M2 = mulAffine(M, L);
        for (const ch of fNodes(node, "children")) visit(ch, M2, depth + 1);
        break;
      }
      case "Group":
      case "Collision":
      case "Anchor":
      case "Billboard":
        for (const ch of fNodes(node, "children")) visit(ch, M, depth + 1);
        break;
      case "Switch": {
        const choices = fNodes(node, "choice");
        const which = fNums(node, "whichChoice")?.[0] ?? -1;
        if (which >= 0 && which < choices.length) visit(choices[which], M, depth + 1);
        break;
      }
      case "LOD": {
        const levels = fNodes(node, "level");
        if (levels.length > 0) visit(levels[0], M, depth + 1);
        break;
      }
      case "Shape": {
        const geom = fNode(node, "geometry");
        if (!geom) break;
        const mi = materialIndex(fNode(node, "appearance"));
        if (geom.type === "IndexedFaceSet") emitIfs(geom, M, mi);
        else if (geom.type === "Box") emitBox(geom, M, mi);
        else skippedGeom++;
        break;
      }
      default:
        break;
    }
  };

  for (const n of nodes) visit(n, IDENTITY, 0);
  if (skippedGeom > 0) notes.push(`wrl: skipped ${skippedGeom} unsupported geometry node(s)`);

  const groups: ModelGroup[] = [...groupsByMat.entries()]
    .sort((a, b) => a[0] - b[0])
    .map(([material, positions]) => ({ material, positions }));
  const raw = finalizeModel("wrl", materials, groups, 1, notes);

  // Unit detection + conversion to mm.
  const ext = Math.max(...raw.bboxMm.max.map((v, k) => v - raw.bboxMm.min[k]));
  const isKicadComment = /kicad/i.test(src.slice(0, 1024));
  const units = opts.units ?? "auto";
  let scale: number;
  if (units === "kicad") scale = KICAD_VRML_UNIT_MM;
  else if (units === "m") scale = 1000;
  else if (units === "mm") scale = 1;
  else if (units === "inch") scale = 25.4;
  else if (!isKicadComment && ext < 0.015) {
    scale = 1000;
    notes.push("wrl: extents < 0.015 units, treated as VRML97 meters (x1000 mm)");
  } else {
    scale = KICAD_VRML_UNIT_MM;
  }
  for (const g of raw.groups) for (let i = 0; i < g.positions.length; i++) g.positions[i] *= scale;
  raw.bboxMm.min = raw.bboxMm.min.map((v) => v * scale) as Vec3;
  raw.bboxMm.max = raw.bboxMm.max.map((v) => v * scale) as Vec3;
  raw.unitScaleMm = scale;
  return raw;
}

// ---------------------------------------------------------------------------------------------
// STL (binary + ASCII)
// ---------------------------------------------------------------------------------------------

export function parseStl(bytes: Uint8Array): LoadedModel {
  const materials: ModelMaterial[] = [{ ...DEFAULT_MESH_MATERIAL, name: "Stl_Default", baseColorFactor: [0.55, 0.57, 0.6, 1] }];
  const positions: number[] = [];
  const notes: string[] = [];
  const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const isBinary = bytes.byteLength >= 84 && 84 + 50 * dv.getUint32(80, true) === bytes.byteLength;
  if (isBinary) {
    const n = dv.getUint32(80, true);
    let degenerate = 0;
    for (let t = 0; t < n; t++) {
      const o = 84 + t * 50 + 12; // skip facet normal
      const v: Vec3[] = [];
      for (let k = 0; k < 3; k++) {
        v.push([dv.getFloat32(o + k * 12, true), dv.getFloat32(o + k * 12 + 4, true), dv.getFloat32(o + k * 12 + 8, true)]);
      }
      if (!pushTriangle(positions, v[0], v[1], v[2])) degenerate++;
    }
    if (degenerate > 0) notes.push(`stl: dropped ${degenerate} degenerate facet(s)`);
    return finalizeModel("stl", materials, [{ material: 0, positions }], 1, notes);
  }
  const text = new TextDecoder("utf-8", { fatal: false }).decode(bytes);
  if (!/^\s*solid\b/.test(text) || !/\bfacet\b/.test(text)) {
    throw new ModelError("stl: neither a valid binary STL (84 + 50n bytes) nor an ASCII 'solid ... facet' STL");
  }
  const re = /\bvertex\s+(\S+)\s+(\S+)\s+(\S+)/g;
  const verts: Vec3[] = [];
  let m: RegExpExecArray | null;
  while ((m = re.exec(text)) !== null) verts.push([Number(m[1]), Number(m[2]), Number(m[3])]);
  if (verts.length % 3 !== 0) throw new ModelError("stl: ASCII vertex count is not a multiple of 3");
  for (let i = 0; i < verts.length; i += 3) pushTriangle(positions, verts[i], verts[i + 1], verts[i + 2]);
  return finalizeModel("stl", materials, [{ material: 0, positions }], 1, notes);
}

// ---------------------------------------------------------------------------------------------
// Wavefront OBJ (+ MTL)
// ---------------------------------------------------------------------------------------------

/** Parse an MTL library into PBR materials keyed by `newmtl` name. */
export function parseMtl(src: string): Map<string, ModelMaterial> {
  const out = new Map<string, ModelMaterial>();
  let name: string | null = null;
  let kd: Vec3 = [0.8, 0.8, 0.8];
  let ks: Vec3 = [0, 0, 0];
  let ns = 0;
  let d = 1;
  const flush = () => {
    if (name !== null) out.set(name, phongToPbr(`Obj_${name}`, kd, ks, Math.min(1, ns / 1000), 1 - d));
  };
  for (const rawLine of src.split(/\r?\n/)) {
    const line = rawLine.trim();
    if (line === "" || line.startsWith("#")) continue;
    const parts = line.split(/\s+/);
    const key = parts[0];
    const nums = parts.slice(1).map(Number);
    if (key === "newmtl") {
      flush();
      name = parts.slice(1).join(" ");
      kd = [0.8, 0.8, 0.8];
      ks = [0, 0, 0];
      ns = 0;
      d = 1;
    } else if (key === "Kd" && nums.length >= 3) kd = [nums[0], nums[1], nums[2]];
    else if (key === "Ks" && nums.length >= 3) ks = [nums[0], nums[1], nums[2]];
    else if (key === "Ns" && nums.length >= 1) ns = nums[0];
    else if (key === "d" && nums.length >= 1) d = nums[0];
    else if (key === "Tr" && nums.length >= 1) d = 1 - nums[0];
  }
  flush();
  return out;
}

const NAMED_COLORS: [RegExp, ModelMaterial][] = [
  [/gold|pin/i, { name: "", baseColorFactor: [0.83, 0.6, 0.15, 1], metallicFactor: 0.9, roughnessFactor: 0.25 }],
  [/silver|metal|steel|tin|nickel/i, { name: "", baseColorFactor: [0.7, 0.72, 0.75, 1], metallicFactor: 0.85, roughnessFactor: 0.3 }],
  // Explicit color words win over generic part words ("red_body" is red, not black).
  [/red/i, { name: "", baseColorFactor: [0.6, 0.03, 0.03, 1], metallicFactor: 0.05, roughnessFactor: 0.45 }],
  [/green/i, { name: "", baseColorFactor: [0.03, 0.4, 0.08, 1], metallicFactor: 0.05, roughnessFactor: 0.45 }],
  [/blue/i, { name: "", baseColorFactor: [0.03, 0.08, 0.55, 1], metallicFactor: 0.05, roughnessFactor: 0.45 }],
  [/white|ivory/i, { name: "", baseColorFactor: [0.8, 0.78, 0.7, 1], metallicFactor: 0.02, roughnessFactor: 0.5 }],
  [/black|body|plastic/i, { name: "", baseColorFactor: [0.02, 0.02, 0.025, 1], metallicFactor: 0.04, roughnessFactor: 0.55 }],
];

export function parseObj(src: string, mtl?: Map<string, ModelMaterial>): LoadedModel {
  const verts: Vec3[] = [];
  const materials: ModelMaterial[] = [];
  const matIdx = new Map<string, number>();
  const groupsByMat = new Map<number, number[]>();
  const notes: string[] = [];
  let current = -1;
  const useMaterial = (name: string) => {
    const hit = matIdx.get(name);
    if (hit !== undefined) {
      current = hit;
      return;
    }
    let m = mtl?.get(name);
    if (!m) {
      const named = NAMED_COLORS.find(([re]) => re.test(name));
      m = named ? { ...named[1], name: `Obj_${name}` } : { ...DEFAULT_MESH_MATERIAL, name: `Obj_${name}` };
    }
    current = materials.length;
    materials.push(m);
    matIdx.set(name, current);
  };
  for (const rawLine of src.split(/\r?\n/)) {
    const line = rawLine.trim();
    if (line === "" || line.startsWith("#")) continue;
    const parts = line.split(/\s+/);
    const key = parts[0];
    if (key === "v") {
      if (parts.length < 4) throw new ModelError("obj: 'v' needs 3 coordinates");
      verts.push([Number(parts[1]), Number(parts[2]), Number(parts[3])]);
    } else if (key === "usemtl") {
      useMaterial(parts.slice(1).join(" ") || "default");
    } else if (key === "f") {
      if (current < 0) useMaterial("default");
      const ids = parts.slice(1).map((tok) => {
        const v = parseInt(tok.split("/")[0], 10);
        if (!Number.isFinite(v) || v === 0) throw new ModelError(`obj: invalid face index '${tok}'`);
        const idx = v > 0 ? v - 1 : verts.length + v;
        if (idx < 0 || idx >= verts.length) throw new ModelError(`obj: face index ${v} out of range`);
        return idx;
      });
      let out = groupsByMat.get(current);
      if (!out) groupsByMat.set(current, (out = []));
      for (let k = 1; k + 1 < ids.length; k++) pushTriangle(out, verts[ids[0]], verts[ids[k]], verts[ids[k + 1]]);
    }
  }
  const groups = [...groupsByMat.entries()].sort((a, b) => a[0] - b[0]).map(([material, positions]) => ({ material, positions }));
  return finalizeModel("obj", materials, groups, 1, notes);
}

// ---------------------------------------------------------------------------------------------
// STEP bounding envelope (exact CARTESIAN_POINT extents, unit aware)
// ---------------------------------------------------------------------------------------------

export function parseStepBbox(src: string): { min: Vec3; max: Vec3; unitScaleMm: number } | null {
  if (!/ISO-10303-21/.test(src.slice(0, 256))) return null;
  let unitScaleMm = 1;
  if (/CONVERSION_BASED_UNIT\s*\(\s*'INCH'/i.test(src)) unitScaleMm = 25.4;
  else if (/SI_UNIT\s*\(\s*\.MILLI\.\s*,\s*\.METRE\.\s*\)/i.test(src)) unitScaleMm = 1;
  else if (/SI_UNIT\s*\(\s*\.CENTI\.\s*,\s*\.METRE\.\s*\)/i.test(src)) unitScaleMm = 10;
  else if (/SI_UNIT\s*\(\s*\$\s*,\s*\.METRE\.\s*\)/i.test(src)) unitScaleMm = 1000;
  const re = /CARTESIAN_POINT\s*\(\s*'[^']*'\s*,\s*\(\s*([^,()]+)\s*,\s*([^,()]+)\s*,\s*([^,()]+)\s*\)\s*\)/gi;
  const min: Vec3 = [Infinity, Infinity, Infinity];
  const max: Vec3 = [-Infinity, -Infinity, -Infinity];
  let count = 0;
  let m: RegExpExecArray | null;
  while ((m = re.exec(src)) !== null) {
    const p = [Number(m[1]), Number(m[2]), Number(m[3])];
    if (!p.every(Number.isFinite)) continue;
    for (let k = 0; k < 3; k++) {
      const v = p[k] * unitScaleMm;
      if (v < min[k]) min[k] = v;
      if (v > max[k]) max[k] = v;
    }
    count++;
  }
  if (count < 2) return null;
  return { min, max, unitScaleMm };
}

// ---------------------------------------------------------------------------------------------
// Vertex-clustering decimation (Rossignac-Borrel) to respect the per-part triangle cap
// ---------------------------------------------------------------------------------------------

export function decimateModel(model: LoadedModel, maxTris: number): LoadedModel {
  if (model.triangleCount <= maxTris) return model;
  const { min, max } = model.bboxMm;
  const extent = Math.max(1e-6, ...max.map((v, k) => v - min[k]));
  for (const res of [256, 160, 112, 80, 56, 40, 28, 20, 14, 10]) {
    const cell = extent / res;
    const key = (x: number, y: number, z: number) =>
      `${Math.floor((x - min[0]) / cell)},${Math.floor((y - min[1]) / cell)},${Math.floor((z - min[2]) / cell)}`;
    // Pass 1: cluster representative = average of member vertices (global across groups).
    const acc = new Map<string, [number, number, number, number]>();
    for (const g of model.groups) {
      for (let i = 0; i < g.positions.length; i += 3) {
        const k = key(g.positions[i], g.positions[i + 1], g.positions[i + 2]);
        const a = acc.get(k);
        if (a) {
          a[0] += g.positions[i];
          a[1] += g.positions[i + 1];
          a[2] += g.positions[i + 2];
          a[3]++;
        } else acc.set(k, [g.positions[i], g.positions[i + 1], g.positions[i + 2], 1]);
      }
    }
    let total = 0;
    const groups: ModelGroup[] = [];
    for (const g of model.groups) {
      const out: number[] = [];
      const seen = new Set<string>();
      for (let i = 0; i < g.positions.length; i += 9) {
        const ks = [0, 3, 6].map((o) => key(g.positions[i + o], g.positions[i + o + 1], g.positions[i + o + 2]));
        if (ks[0] === ks[1] || ks[1] === ks[2] || ks[0] === ks[2]) continue;
        const sig = [...ks].sort().join("|") + (ks[0] < ks[1] ? "+" : "-");
        if (seen.has(sig)) continue;
        seen.add(sig);
        const v = ks.map((k) => {
          const a = acc.get(k)!;
          return [a[0] / a[3], a[1] / a[3], a[2] / a[3]] as Vec3;
        });
        if (pushTriangle(out, v[0], v[1], v[2])) total++;
      }
      if (out.length > 0) groups.push({ material: g.material, positions: out });
    }
    if (total > 0 && total <= maxTris) {
      return {
        ...model,
        groups,
        triangleCount: total,
        decimated: true,
        originalTriangleCount: model.triangleCount,
        notes: [...model.notes, `decimated ${model.triangleCount} -> ${total} triangles (vertex clustering, ${res}^3 grid)`],
      };
    }
  }
  throw new ModelError(`model has ${model.triangleCount} triangles and could not be decimated below ${maxTris}`);
}

// ---------------------------------------------------------------------------------------------
// Sandboxed path resolution
// ---------------------------------------------------------------------------------------------

export const BUNDLED_MODELS_DIR = resolve(import.meta.dir, "..", "models");

const KNOWN_VARS = ["KICAD9_3DMODEL_DIR", "KICAD8_3DMODEL_DIR", "KICAD7_3DMODEL_DIR", "KICAD6_3DMODEL_DIR", "KISYS3DMOD"];

export interface ModelResolveOptions {
  /** Extra allowed roots searched first (e.g. the workspace directory when running in-process). */
  roots?: string[];
  /** Environment used for `TRACERA_3D_MODEL_DIRS` / `KICAD*_3DMODEL_DIR` (defaults to `process.env`). */
  env?: Record<string, string | undefined>;
  /** Bundled models directory (defaults to `plugins/tracera-plugin-3d/models`). Set `null` to disable. */
  bundledDir?: string | null;
  maxBytes?: number;
}

export type ResolveResult =
  | { ok: true; path: string; root: string; rel: string }
  | { ok: false; reason: string };

function realDir(p: string): string | null {
  try {
    const r = realpathSync(p);
    return statSync(r).isDirectory() ? r : null;
  } catch {
    return null;
  }
}

/** Ordered, deduplicated, canonical (realpath) allowed roots. */
export function allowedModelRoots(opts: ModelResolveOptions = {}): string[] {
  const env = opts.env ?? (process.env as Record<string, string | undefined>);
  const raw: string[] = [...(opts.roots ?? [])];
  const listSep = process.platform === "win32" ? ";" : ":";
  for (const d of (env.TRACERA_3D_MODEL_DIRS ?? "").split(listSep)) if (d.trim()) raw.push(d.trim());
  for (const v of KNOWN_VARS) if (env[v]?.trim()) raw.push(env[v]!.trim());
  if (opts.bundledDir !== null) raw.push(opts.bundledDir ?? BUNDLED_MODELS_DIR);
  const out: string[] = [];
  for (const r of raw) {
    if (!isAbsolute(r)) continue; // relative roots are ambiguous under the host's isolated cwd
    const c = realDir(r);
    if (c && !out.includes(c)) out.push(c);
  }
  return out;
}

const within = (child: string, root: string) => child === root || child.startsWith(root.endsWith(sep) ? root : root + sep);

/**
 * Resolve a `model3d.path` to a real file strictly inside an allowed root.
 * Supports `${KICAD9_3DMODEL_DIR}` / `${KICAD8_3DMODEL_DIR}` / `${KICAD7_3DMODEL_DIR}` / `${KISYS3DMOD}`
 * prefixes: when the variable is set it is expanded, otherwise the remainder is searched in every root.
 */
export function resolveModelPath(rawPath: string, opts: ModelResolveOptions = {}): ResolveResult {
  const env = opts.env ?? (process.env as Record<string, string | undefined>);
  const p = String(rawPath ?? "").trim();
  if (p === "" || p.length > 512 || p.includes("\0")) return { ok: false, reason: "empty or invalid path" };
  let rest = p.replace(/\\/g, "/");
  let expandedBase: string | null = null;
  const varMatch = /^\$\{([A-Z0-9_]+)\}\/?(.*)$/.exec(rest) ?? /^\$([A-Z0-9_]+)\/(.*)$/.exec(rest);
  if (varMatch) {
    if (!KNOWN_VARS.includes(varMatch[1])) return { ok: false, reason: `unsupported path variable '${varMatch[1]}'` };
    expandedBase = env[varMatch[1]]?.trim() || null;
    rest = varMatch[2];
  } else if (rest.includes("${") || rest.includes("$(")) {
    return { ok: false, reason: "path variables are only supported as a leading ${KICAD*_3DMODEL_DIR}" };
  }
  const segs = rest.split("/");
  if (segs.some((s) => s === "..")) return { ok: false, reason: "path traversal ('..') refused" };

  const roots = allowedModelRoots(opts);
  if (roots.length === 0) return { ok: false, reason: "no 3D model search roots available" };

  const candidates: string[] = [];
  if (expandedBase) candidates.push(resolve(expandedBase, rest));
  if (isAbsolute(rest) && !expandedBase) candidates.push(resolve(rest));
  else for (const r of roots) candidates.push(resolve(r, rest.replace(/^\/+/, "")));

  let sawOutside = false;
  for (const cand of candidates) {
    if (!existsSync(cand)) continue;
    let real: string;
    try {
      real = realpathSync(cand);
    } catch {
      continue;
    }
    const root = roots.find((r) => within(real, r));
    if (!root) {
      sawOutside = true;
      continue;
    }
    let st;
    try {
      st = statSync(real);
    } catch {
      continue;
    }
    if (!st.isFile()) continue;
    const max = opts.maxBytes ?? MAX_MODEL_FILE_BYTES;
    if (st.size > max) return { ok: false, reason: `file is ${st.size} bytes (> ${max} byte cap)` };
    return { ok: true, path: real, root, rel: real.slice(root.length).replace(/^[/\\]+/, "") };
  }
  if (sawOutside) return { ok: false, reason: "path resolves outside the allowed 3D model roots" };
  return { ok: false, reason: "file not found in any allowed 3D model root" };
}

export function modelFormatOf(path: string): ModelFormat | null {
  const e = extname(path).toLowerCase();
  if (e === ".wrl" || e === ".wrz") return "wrl";
  if (e === ".stl") return "stl";
  if (e === ".obj") return "obj";
  if (e === ".step" || e === ".stp") return "step";
  return null;
}

function readBounded(path: string, max: number): Uint8Array {
  const buf = readFileSync(path);
  if (buf.byteLength > max) throw new ModelError(`file exceeds ${max} byte cap`);
  if (buf.byteLength >= 2 && buf[0] === 0x1f && buf[1] === 0x8b) {
    const out = gunzipSync(buf, { maxOutputLength: max });
    return new Uint8Array(out.buffer, out.byteOffset, out.byteLength);
  }
  return new Uint8Array(buf.buffer, buf.byteOffset, buf.byteLength);
}

/** Load + parse a resolved mesh file (`.wrl`/`.stl`/`.obj`). */
export function loadMeshFile(resolved: { path: string; root: string }, opts: ModelResolveOptions = {}): LoadedModel {
  const fmt = modelFormatOf(resolved.path);
  const max = opts.maxBytes ?? MAX_MODEL_FILE_BYTES;
  const bytes = readBounded(resolved.path, max);
  if (fmt === "wrl") return parseVrml(new TextDecoder().decode(bytes));
  if (fmt === "stl") return parseStl(bytes);
  if (fmt === "obj") {
    const text = new TextDecoder().decode(bytes);
    let mtl: Map<string, ModelMaterial> | undefined;
    const lib = /^\s*mtllib\s+(.+?)\s*$/m.exec(text)?.[1];
    if (lib && !lib.includes("..") && !isAbsolute(lib)) {
      const mtlPath = join(dirname(resolved.path), lib);
      try {
        const real = realpathSync(mtlPath);
        if (within(real, resolved.root)) {
          const st = statSync(real);
          if (st.isFile() && st.size <= 1024 * 1024) {
            mtl = parseMtl(readFileSync(real, "utf8"));
          }
        }
      } catch {
        // missing .mtl -> keyword/default colors
      }
    }
    return parseObj(text, mtl);
  }
  throw new ModelError(`unsupported mesh format '${extname(resolved.path)}'`);
}

// ---------------------------------------------------------------------------------------------
// Component-level resolution + placement (shared by glTF, 3D HTML and STEP exporters)
// ---------------------------------------------------------------------------------------------

export interface Model3dRefIr {
  path: string;
  offset_nm?: [number, number, number];
  rot_mdeg?: [number, number, number];
  scale?: [number, number, number];
}

export interface ResolvedComponentModel {
  refdes: string;
  requestedPath: string;
  /** Mesh used for rendering (null when only a STEP envelope is available). */
  mesh: LoadedModel | null;
  meshPath: string | null;
  /** STEP file found for passthrough (exact source bytes are read lazily by the STEP exporter). */
  stepPath: string | null;
  stepRel: string | null;
  /** Model-space envelope (mm) before placement: mesh bbox, else STEP CARTESIAN_POINT bbox. */
  envelopeMm: { min: Vec3; max: Vec3 };
  /** Model-space -> footprint-local (mm, Z-up, z=0 board surface). */
  toLocal: Affine;
  notes: string[];
}

export interface ModelFallbackNote {
  refdes: string;
  path: string;
  reason: string;
}

export interface BoardModelResolution {
  models: Map<string, ResolvedComponentModel>;
  fallbacks: ModelFallbackNote[];
}

interface CacheEntry {
  mtimeMs: number;
  size: number;
  model: LoadedModel | { step: { min: Vec3; max: Vec3 } };
}

const parseCache = new Map<string, CacheEntry>();

export function _getParseCacheSizeForTest(): number {
  return parseCache.size;
}

export function _clearParseCacheForTest(): void {
  parseCache.clear();
}

function cachedParse(path: string, root: string, opts: ModelResolveOptions): LoadedModel {
  const st = statSync(path);
  const hit = parseCache.get(path);
  if (hit && hit.mtimeMs === st.mtimeMs && hit.size === st.size && "groups" in hit.model) return hit.model;
  const model = decimateModel(loadMeshFile({ path, root }, opts), MAX_MODEL_TRIANGLES);
  if (parseCache.size >= 64) parseCache.clear();
  parseCache.set(path, { mtimeMs: st.mtimeMs, size: st.size, model });
  return model;
}

function cachedStepBbox(path: string, opts: ModelResolveOptions): { min: Vec3; max: Vec3 } {
  const st = statSync(path);
  const hit = parseCache.get(path);
  if (hit && hit.mtimeMs === st.mtimeMs && hit.size === st.size && "step" in hit.model) return hit.model.step;
  const text = new TextDecoder().decode(readBounded(path, opts.maxBytes ?? MAX_MODEL_FILE_BYTES));
  const bb = parseStepBbox(text);
  if (!bb) throw new ModelError("step: no ISO-10303-21 CARTESIAN_POINT geometry found");
  if (parseCache.size >= 64) parseCache.clear();
  parseCache.set(path, { mtimeMs: st.mtimeMs, size: st.size, model: { step: { min: bb.min, max: bb.max } } });
  return { min: bb.min, max: bb.max };
}

interface ComponentLike {
  refdes: string;
  body?: [number, number, number, number] | number[];
  model3d?: Model3dRefIr | null;
}

/**
 * KiCad model transform: `T(offset) * Rz(-rz) * Ry(-ry) * Rx(-rx) * S(scale) * A(align)` in mm,
 * where `A` aligns generic meshes (STL/OBJ) onto the body center with their bottom on the board.
 */
export function modelToLocalAffine(
  ref: Model3dRefIr,
  envelope: { min: Vec3; max: Vec3 },
  format: ModelFormat,
  bodyCenterMm: [number, number],
): Affine {
  let A: Affine = [...IDENTITY];
  if (format === "stl" || format === "obj") {
    const cx = (envelope.min[0] + envelope.max[0]) / 2;
    const cy = (envelope.min[1] + envelope.max[1]) / 2;
    A = translation(bodyCenterMm[0] - cx, bodyCenterMm[1] - cy, -envelope.min[2]);
  }
  const off = ref.offset_nm ?? [0, 0, 0];
  const rot = ref.rot_mdeg ?? [0, 0, 0];
  const sc = ref.scale ?? [1, 1, 1];
  const d2r = Math.PI / 180_000;
  let M = translation(off[0] / 1e6, off[1] / 1e6, off[2] / 1e6);
  M = mulAffine(M, axisAngle(0, 0, 1, -rot[2] * d2r));
  M = mulAffine(M, axisAngle(0, 1, 0, -rot[1] * d2r));
  M = mulAffine(M, axisAngle(1, 0, 0, -rot[0] * d2r));
  M = mulAffine(M, scaling(sc[0] || 1, sc[1] || 1, sc[2] || 1));
  return mulAffine(M, A);
}

export function affineFlipsWinding(M: Affine): boolean {
  return det3(M) < 0;
}

/** Local-frame (mm) axis-aligned envelope of a placed model (8 transformed envelope corners). */
export function placedLocalEnvelopeMm(r: ResolvedComponentModel): { min: Vec3; max: Vec3 } {
  const min: Vec3 = [Infinity, Infinity, Infinity];
  const max: Vec3 = [-Infinity, -Infinity, -Infinity];
  const e = r.envelopeMm;
  for (const x of [e.min[0], e.max[0]])
    for (const y of [e.min[1], e.max[1]])
      for (const z of [e.min[2], e.max[2]]) {
        const p = applyAffine(r.toLocal, x, y, z);
        for (let k = 0; k < 3; k++) {
          if (p[k] < min[k]) min[k] = p[k];
          if (p[k] > max[k]) max[k] = p[k];
        }
      }
  return { min, max };
}

function siblingCandidates(path: string): string[] {
  const ext = extname(path);
  const stem = path.slice(0, path.length - ext.length);
  return [".wrl", ".WRL", ".wrz", ".stl", ".STL", ".obj", ".OBJ"].map((e) => stem + e);
}

/**
 * Resolve every component `model3d` into a placed external model, or a fallback note.
 * Never throws for per-part problems: missing/invalid/oversized models fall back to the procedural archetype.
 */
export function resolveBoardModels(
  components: readonly ComponentLike[],
  opts: ModelResolveOptions & { enabled?: boolean; maxTotalTriangles?: number } = {},
): BoardModelResolution {
  const models = new Map<string, ResolvedComponentModel>();
  const fallbacks: ModelFallbackNote[] = [];
  if (opts.enabled === false) return { models, fallbacks };
  const budget = opts.maxTotalTriangles ?? MAX_TOTAL_EXTERNAL_TRIANGLES;
  let used = 0;
  const sorted = [...components].sort((a, b) => (a.refdes < b.refdes ? -1 : a.refdes > b.refdes ? 1 : 0));
  for (const comp of sorted) {
    const ref = comp.model3d;
    if (!ref || typeof ref.path !== "string" || ref.path.trim() === "") continue;
    const fail = (reason: string) => fallbacks.push({ refdes: comp.refdes, path: ref.path, reason });
    const fmt = modelFormatOf(ref.path);
    if (!fmt) {
      fail(`unsupported model extension '${extname(ref.path) || "(none)"}' (expected .wrl/.stl/.obj/.step)`);
      continue;
    }
    try {
      const notes: string[] = [];
      let mesh: LoadedModel | null = null;
      let meshPath: string | null = null;
      let stepPath: string | null = null;
      let stepRel: string | null = null;
      let envelope: { min: Vec3; max: Vec3 } | null = null;
      let meshFormat: ModelFormat = fmt;

      if (fmt === "step") {
        const st = resolveModelPath(ref.path, opts);
        if (st.ok) {
          stepPath = st.path;
          stepRel = st.rel;
        }
        for (const sib of siblingCandidates(ref.path)) {
          const r = resolveModelPath(sib, opts);
          if (r.ok) {
            mesh = cachedParse(r.path, r.root, opts);
            meshPath = r.path;
            meshFormat = mesh.format;
            notes.push(`rendering sibling mesh ${basename(r.path)} for ${basename(ref.path)}`);
            break;
          }
        }
        if (!mesh && !stepPath) {
          fail(st.ok ? "no usable model" : st.reason);
          continue;
        }
        if (stepPath) {
          try {
            envelope = cachedStepBbox(stepPath, opts);
          } catch (e) {
            notes.push(`STEP envelope unavailable: ${(e as Error).message}`);
            if (!mesh) {
              fail((e as Error).message);
              continue;
            }
          }
        }
        if (!mesh) notes.push("STEP B-rep is not tessellated; rendering procedural archetype, STEP passthrough + exact envelope in step-detailed");
      } else {
        const r = resolveModelPath(ref.path, opts);
        if (!r.ok) {
          fail(r.reason);
          continue;
        }
        mesh = cachedParse(r.path, r.root, opts);
        meshPath = r.path;
      }

      if (mesh && used + mesh.triangleCount > budget) {
        if (!stepPath) {
          fail(`board external triangle budget (${budget}) exhausted`);
          continue;
        }
        notes.push(`board external triangle budget (${budget}) exhausted; mesh not rendered`);
        mesh = null;
        meshPath = null;
      }
      if (mesh) used += mesh.triangleCount;
      const env = envelope ?? (mesh ? mesh.bboxMm : null);
      if (!env) {
        fail("no geometry");
        continue;
      }
      const b = comp.body;
      const bodyCenterMm: [number, number] =
        b && b.length === 4 && b[2] > b[0] && b[3] > b[1] ? [(b[0] + b[2]) / 2e6, (b[1] + b[3]) / 2e6] : [0, 0];
      models.set(comp.refdes, {
        refdes: comp.refdes,
        requestedPath: ref.path,
        mesh,
        meshPath,
        stepPath,
        stepRel,
        envelopeMm: mesh && !envelope ? mesh.bboxMm : env,
        toLocal: modelToLocalAffine(ref, mesh ? mesh.bboxMm : env, mesh ? meshFormat : fmt, bodyCenterMm),
        notes: [...notes, ...(mesh ? mesh.notes : [])],
      });
    } catch (e) {
      fail(e instanceof Error ? e.message : String(e));
    }
  }
  return { models, fallbacks };
}
