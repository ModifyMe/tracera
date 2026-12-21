/**
 * Zero-dependency KiCad 5/6/7/8/9 `.kicad_mod` S-expression footprint parser &
 * sandboxed local/cache library loader for `tracera-plugin-parts`.
 *
 * Coordinate convention (exact match to `crates/tracera-fp/src/kicad_mod.rs`):
 *   - KiCad local coords are Y-down (+X right, +Y down); positive angles are visual CCW.
 *   - Tracera local coords are Y-up (+X right, +Y up); positive angles are visual CCW.
 *   - Conversion: `x_nm = mmToNm(x_mm)`, `y_nm = -mmToNm(y_mm)`, `rot_mdeg = normMdeg(rot_deg * 1000)`.
 *
 * Real-world KiCad library fidelity:
 *   - Supports `(footprint ...)` (KiCad 6/7/8/9) and legacy `(module ...)` (KiCad 5).
 *   - Supports `smd`, `connect`, `thru_hole` (round + `oval` slotted drills), `np_thru_hole`.
 *   - Supports `rect`, `roundrect` (`roundrect_rratio`), `circle`, `oval`, `trapezoid`, `custom` (`primitives`).
 *   - Folds paste-only stencil aperture pads `(pad "" smd ... (layers "F.Paste"))` (used by
 *     official KiCad ESP32/QFN/LGA thermal pads) into their enclosing copper pad's `paste_apertures`
 *     in pad-local coordinates instead of creating phantom copper pads.
 *   - Extracts `fp_line`, `fp_rect`, `fp_circle`, `fp_arc`, and `fp_poly` across
 *     `F.SilkS`/`F.Silkscreen`, `F.CrtYd`/`F.Courtyard`, and `F.Fab`.
 *   - Auto-detects `allow_edge_overhang` for `RF_Module:*` and footprints with antenna keepout zones.
 */

import { existsSync, readdirSync, readFileSync, realpathSync, statSync } from "node:fs";
import { dirname, join, resolve, sep } from "node:path";
import { fileURLToPath } from "node:url";

import {
  type ComponentSpec,
  type HoleType,
  type MountType,
  type PadShape,
  type PadSpec,
  type PinType,
  type RectNm,
  type SilkPrimitive,
  CRTYD_MARGIN_NM,
  MAX_PASTE_APERTURES,
  MAX_SPEC_SILK,
  SILK_W_NM,
  makeComponentSpec,
  mmToNm,
  normMdeg,
  padLocalBbox,
  rectExpand,
  rectFromCenterSize,
  rectUnion,
  toInt,
  truncStr,
} from "./types.ts";

export type SExpr = string | SExpr[];

export const MAX_SEXPR_DEPTH = 64;
export const MAX_KICAD_MOD_BYTES = 4 * 1024 * 1024; // 4 MiB
export const MAX_KICAD_SYM_BYTES = 64 * 1024 * 1024; // 64 MiB
export const MAX_KICAD_MOD_TOKENS = 500_000;
export const MAX_KICAD_SYM_TOKENS = 4_000_000;

/** Strict safe segment name for KiCad library/footprint/symbol names (blocks traversal & control chars). */
export const SAFE_KICAD_SEG_RE = /^[A-Za-z0-9][A-Za-z0-9._+-]{0,127}$/;

const THIS_DIR = dirname(fileURLToPath(import.meta.url));
const BUNDLED_MOD_DIR = resolve(THIS_DIR, "..", "fixtures", "kicad_mod");

export function isSafeKicadSegment(seg: string): boolean {
  return SAFE_KICAD_SEG_RE.test(seg) && !seg.includes("..");
}

export function assertSafeKicadSegment(seg: string, kind: string): string {
  const s = seg.trim();
  if (!isSafeKicadSegment(s)) {
    throw new Error(
      `invalid KiCad ${kind} '${s}' (must match ${SAFE_KICAD_SEG_RE.source} without '..')`
    );
  }
  return s;
}

/**
 * Hardened iterative S-expression parser with UTF-8 BOM stripping, CR/LF `;` comment
 * handling, depth bound (64), byte cap, and token cap.
 */
export function parseKicadSExpr(
  rawSrc: string,
  opts?: { maxBytes?: number; maxTokens?: number; label?: string }
): SExpr[] {
  const label = opts?.label ?? "KiCad S-expr";
  const maxBytes = opts?.maxBytes ?? MAX_KICAD_MOD_BYTES;
  const maxTokens = opts?.maxTokens ?? MAX_KICAD_MOD_TOKENS;
  const src = rawSrc.startsWith("\uFEFF") ? rawSrc.slice(1) : rawSrc;

  if (Buffer.byteLength(src, "utf8") > maxBytes) {
    throw new Error(`${label} exceeds ${maxBytes} byte limit`);
  }

  const roots: SExpr[] = [];
  const stack: SExpr[][] = [];
  let tokenCount = 0;
  let i = 0;
  const n = src.length;

  const bumpToken = (): void => {
    tokenCount += 1;
    if (tokenCount > maxTokens) {
      throw new Error(`${label} token count exceeds ${maxTokens} limit`);
    }
  };

  const pushAtom = (atom: string): void => {
    bumpToken();
    if (stack.length > 0) {
      stack[stack.length - 1].push(atom);
    } else {
      roots.push(atom);
    }
  };

  while (i < n) {
    const ch = src[i];
    if (ch === " " || ch === "\t" || ch === "\r" || ch === "\n") {
      i += 1;
      continue;
    }
    if (ch === ";") {
      while (i < n && src[i] !== "\n" && src[i] !== "\r") i += 1;
      continue;
    }
    if (ch === "(") {
      bumpToken();
      if (stack.length >= MAX_SEXPR_DEPTH) {
        throw new Error(`${label} nesting depth exceeds ${MAX_SEXPR_DEPTH}`);
      }
      stack.push([]);
      i += 1;
      continue;
    }
    if (ch === ")") {
      bumpToken();
      const done = stack.pop();
      if (!done) {
        throw new Error(`${label} unexpected ')'`);
      }
      if (stack.length > 0) {
        stack[stack.length - 1].push(done);
      } else {
        roots.push(done);
      }
      i += 1;
      continue;
    }
    if (ch === '"') {
      i += 1;
      let out = "";
      while (i < n && src[i] !== '"') {
        if (src[i] === "\\" && i + 1 < n) {
          const nxt = src[i + 1];
          if (nxt === "n") out += "\n";
          else if (nxt === "r") out += "\r";
          else if (nxt === "t") out += "\t";
          else out += nxt;
          i += 2;
        } else {
          out += src[i];
          i += 1;
        }
      }
      if (i >= n || src[i] !== '"') {
        throw new Error(`${label} unterminated string literal`);
      }
      i += 1;
      pushAtom(out);
      continue;
    }
    const start = i;
    while (
      i < n &&
      src[i] !== " " &&
      src[i] !== "\t" &&
      src[i] !== "\r" &&
      src[i] !== "\n" &&
      src[i] !== "(" &&
      src[i] !== ")" &&
      src[i] !== '"' &&
      src[i] !== ";"
    ) {
      i += 1;
    }
    pushAtom(src.slice(start, i));
  }

  if (stack.length > 0) {
    throw new Error(`${label} unclosed '('`);
  }
  return roots;
}

function asAtom(node: SExpr | undefined): string | null {
  return typeof node === "string" ? node : null;
}

function asList(node: SExpr | undefined): SExpr[] | null {
  return Array.isArray(node) ? node : null;
}

function findChild(list: SExpr[], tag: string): SExpr[] | null {
  for (let i = 1; i < list.length; i++) {
    const sub = list[i];
    if (Array.isArray(sub) && sub[0] === tag) {
      return sub;
    }
  }
  return null;
}

function parseFiniteNum(node: SExpr | undefined, ctx: string): number {
  const s = asAtom(node);
  if (s === null) throw new Error(`kicad_mod: expected number for ${ctx}`);
  const v = Number.parseFloat(s);
  if (!Number.isFinite(v)) throw new Error(`kicad_mod: invalid number '${s}' for ${ctx}`);
  return v;
}

function parseMmNm(node: SExpr | undefined, ctx: string): number {
  return mmToNm(parseFiniteNum(node, ctx));
}

function parseKicadPt(node: SExpr[], ctx: string): [number, number] {
  if (node.length < 3) {
    throw new Error(`kicad_mod: expected 2 coordinates in (${ctx})`);
  }
  const x = parseMmNm(node[1], `${ctx}.x`);
  const y = -parseMmNm(node[2], `${ctx}.y`); // KiCad Y-down -> Tracera Y-up
  return [x, y === 0 ? 0 : y];
}

function parseStrokeWidthNm(items: SExpr[], defaultW = SILK_W_NM): number {
  const stroke = findChild(items, "stroke");
  if (stroke) {
    const wNode = findChild(stroke, "width");
    if (wNode && wNode.length >= 2) {
      const w = parseMmNm(wNode[1], "stroke.width");
      return w > 0 ? w : defaultW;
    }
  }
  const wNode = findChild(items, "width");
  if (wNode && wNode.length >= 2) {
    const w = parseMmNm(wNode[1], "width");
    return w > 0 ? w : defaultW;
  }
  return defaultW;
}

function parseFillSolid(items: SExpr[]): boolean {
  const fill = findChild(items, "fill");
  if (!fill) return false;
  const v = asAtom(fill[1]);
  return v === "solid" || v === "yes";
}

function isSilkLayer(layer: string): boolean {
  return layer === "F.SilkS" || layer === "F.Silkscreen";
}

function isCrtydLayer(layer: string): boolean {
  return layer === "F.CrtYd" || layer === "F.Courtyard";
}

function isFabLayer(layer: string): boolean {
  return layer === "F.Fab";
}

function sampleArc3Pt(
  start: [number, number],
  mid: [number, number],
  end: [number, number],
  segs = 10
): Array<[number, number]> {
  const [ax, ay] = start;
  const [bx, by] = mid;
  const [cx, cy] = end;
  const d = 2 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by));
  if (Math.abs(d) < 1e-3) return [start, mid, end];
  const a2 = ax * ax + ay * ay;
  const b2 = bx * bx + by * by;
  const c2 = cx * cx + cy * cy;
  const ux = (a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / d;
  const uy = (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / d;
  const r = Math.hypot(ax - ux, ay - uy);
  if (!Number.isFinite(r) || r < 1) return [start, mid, end];
  const angS = Math.atan2(ay - uy, ax - ux);
  const angM = Math.atan2(by - uy, bx - ux);
  const angE = Math.atan2(cy - uy, cx - ux);
  const tau = 2 * Math.PI;
  const norm = (a: number): number => ((a % tau) + tau) % tau;
  const ccwM = norm(angM - angS);
  const ccwE = norm(angE - angS);
  const sweep = ccwM <= ccwE ? ccwE : ccwE - tau;
  const out: Array<[number, number]> = [];
  for (let i = 0; i <= segs; i++) {
    const t = angS + (sweep * i) / segs;
    out.push([toInt(ux + r * Math.cos(t)), toInt(uy + r * Math.sin(t))]);
  }
  return out;
}

interface PasteOnlyAperture {
  pos: [number, number];
  size: [number, number];
  rotMdeg: number;
}

type ParsedPadResult =
  | { kind: "copper"; pad: PadSpec }
  | { kind: "paste_only"; aperture: PasteOnlyAperture }
  | { kind: "skip" };

function parsePadNode(items: SExpr[]): ParsedPadResult {
  if (items.length < 4) {
    throw new Error("kicad_mod: malformed (pad ...) expression");
  }
  const rawId = asAtom(items[1]);
  const padTypeS = asAtom(items[2]);
  const padShapeS = asAtom(items[3]);
  if (rawId === null || padTypeS === null || padShapeS === null) {
    throw new Error("kicad_mod: pad id, type, and shape must be atoms/strings");
  }

  let holeType: HoleType;
  if (padTypeS === "smd" || padTypeS === "connect") {
    holeType = "none";
  } else if (padTypeS === "thru_hole") {
    holeType = "pth";
  } else if (padTypeS === "np_thru_hole") {
    holeType = "npth";
  } else {
    throw new Error(`kicad_mod: unsupported pad type '${padTypeS}'`);
  }

  const atNode = findChild(items, "at");
  if (!atNode) throw new Error(`kicad_mod: pad '${rawId}' missing (at x y [rot])`);
  const pos = parseKicadPt(atNode, "pad.at");
  const rotMdeg =
    atNode.length >= 4 && asAtom(atNode[3]) !== null
      ? normMdeg(toInt(parseFiniteNum(atNode[3], "pad.at.rot") * 1000))
      : 0;

  const sizeNode = findChild(items, "size");
  if (!sizeNode || sizeNode.length < 3) {
    throw new Error(`kicad_mod: pad '${rawId}' missing (size w h)`);
  }
  let wNm = Math.abs(parseMmNm(sizeNode[1], "pad.size.w"));
  let hNm = Math.abs(parseMmNm(sizeNode[2], "pad.size.h"));

  if (padShapeS === "custom") {
    const prims = findChild(items, "primitives");
    if (prims) {
      let minX = -Math.floor(wNm / 2);
      let maxX = Math.floor(wNm / 2);
      let minY = -Math.floor(hNm / 2);
      let maxY = Math.floor(hNm / 2);
      for (let i = 1; i < prims.length; i++) {
        const pl = asList(prims[i]);
        if (!pl) continue;
        const ptag = asAtom(pl[0]);
        if (ptag === "gr_poly") {
          const ptsNode = findChild(pl, "pts");
          if (ptsNode) {
            for (let j = 1; j < ptsNode.length; j++) {
              const xy = asList(ptsNode[j]);
              if (xy && xy[0] === "xy") {
                const [px, py] = parseKicadPt(xy, "pad.custom.xy");
                minX = Math.min(minX, px);
                maxX = Math.max(maxX, px);
                minY = Math.min(minY, py);
                maxY = Math.max(maxY, py);
              }
            }
          }
        } else if (ptag === "gr_rect" || ptag === "gr_line") {
          const sn = findChild(pl, "start");
          const en = findChild(pl, "end");
          if (sn && en) {
            const [ax, ay] = parseKicadPt(sn, "pad.custom.start");
            const [bx, by] = parseKicadPt(en, "pad.custom.end");
            minX = Math.min(minX, ax, bx);
            maxX = Math.max(maxX, ax, bx);
            minY = Math.min(minY, ay, by);
            maxY = Math.max(maxY, ay, by);
          }
        }
      }
      wNm = Math.max(wNm, Math.abs(maxX - minX));
      hNm = Math.max(hNm, Math.abs(maxY - minY));
    }
  }

  // Inspect (layers ...)
  let hasFrontCu = false;
  let hasBackCu = false;
  let hasAnyCu = false;
  let hasPaste = false;
  const layersNode = findChild(items, "layers");
  if (holeType !== "none") {
    hasAnyCu = holeType === "pth";
    hasFrontCu = hasAnyCu;
    hasBackCu = hasAnyCu;
  } else if (layersNode) {
    for (let i = 1; i < layersNode.length; i++) {
      const l = asAtom(layersNode[i]);
      if (!l) continue;
      if (l === "F.Cu") {
        hasFrontCu = true;
        hasAnyCu = true;
      } else if (l === "B.Cu") {
        hasBackCu = true;
        hasAnyCu = true;
      } else if (l === "*.Cu") {
        hasFrontCu = true;
        hasBackCu = true;
        hasAnyCu = true;
      } else if (l === "F.Paste" || l === "B.Paste" || l === "*.Paste") {
        hasPaste = true;
      }
    }
  } else {
    hasFrontCu = true;
    hasAnyCu = true;
    hasPaste = padTypeS === "smd";
  }

  if (holeType === "none") {
    if (!hasAnyCu) {
      if (hasPaste && wNm > 0 && hNm > 0) {
        return {
          kind: "paste_only",
          aperture: { pos, size: [wNm, hNm], rotMdeg },
        };
      }
      return { kind: "skip" };
    }
    if (hasBackCu && !hasFrontCu) {
      throw new Error(
        `kicad_mod: bottom-only SMD pad '${rawId || "(unnamed)"}' (B.Cu without F.Cu) cannot be represented on a single-sided ComponentSpec`
      );
    }
  }

  // Drill & oval slots
  let drillNm = 0;
  let slotNm: [number, number] | null = null;
  const drillNode = findChild(items, "drill");
  if (drillNode && holeType !== "none") {
    let idx = 1;
    const isOval = asAtom(drillNode[idx]) === "oval";
    if (isOval) idx += 1;
    const nums: number[] = [];
    while (idx < drillNode.length) {
      if (asAtom(drillNode[idx]) !== null) {
        nums.push(Math.abs(parseMmNm(drillNode[idx], "pad.drill")));
      }
      idx += 1;
    }
    if (isOval && nums.length > 0) {
      const dx = nums[0];
      const dy = nums[1] ?? dx;
      drillNm = Math.min(dx, dy);
      if (dx > 0 && dy > 0 && dx !== dy) {
        slotNm = [dx, dy];
      }
    } else if (nums.length > 0) {
      drillNm = nums[0];
    }
  }

  // Guard minimum non-zero pad dimensions
  wNm = Math.max(1, wNm, holeType !== "none" ? drillNm : 0);
  hNm = Math.max(1, hNm, holeType !== "none" ? drillNm : 0);

  let rratio = 0.25;
  const rrNode = findChild(items, "roundrect_rratio");
  if (rrNode && rrNode.length >= 2) {
    rratio = Math.max(0, Math.min(0.5, parseFiniteNum(rrNode[1], "pad.roundrect_rratio")));
  }

  let shape: PadShape;
  let radiusNm: number | undefined;
  if (padShapeS === "roundrect") {
    shape = "rounded_rect";
    const minDim = Math.min(wNm, hNm);
    radiusNm = Math.max(0, Math.min(toInt(minDim * rratio), Math.floor(minDim / 2)));
  } else if (padShapeS === "circle") {
    shape = "circle";
  } else if (padShapeS === "oval") {
    shape = "obround";
  } else {
    shape = "rect";
  }

  let pasteApertures: RectNm[] = [];
  if (holeType === "none" && hasPaste) {
    const pmNode = findChild(items, "solder_paste_margin");
    const prNode = findChild(items, "solder_paste_margin_ratio");
    const pasteMargin = pmNode && pmNode.length >= 2 ? parseMmNm(pmNode[1], "pad.solder_paste_margin") : 0;
    const pasteRatio =
      prNode && prNode.length >= 2 ? parseFiniteNum(prNode[1], "pad.solder_paste_margin_ratio") : 0;
    const pw = wNm + 2 * (pasteMargin + toInt(wNm * pasteRatio));
    const ph = hNm + 2 * (pasteMargin + toInt(hNm * pasteRatio));
    pasteApertures =
      pw <= 0 || ph <= 0 ? [[0, 0, 0, 0]] : [rectFromCenterSize(0, 0, pw, ph)];
  }

  const smNode = findChild(items, "solder_mask_margin");
  const maskExpansionNm =
    smNode && smNode.length >= 2 ? parseMmNm(smNode[1], "pad.solder_mask_margin") : null;

  const zcNode = findChild(items, "zone_connect");
  const thermalRelief =
    holeType === "npth" ? false : zcNode ? asAtom(zcNode[1]) !== "2" : true;
  const pinType: PinType = holeType === "npth" ? "nc" : "passive";

  const pad: PadSpec = {
    id: rawId,
    pos,
    size: [wNm, hNm],
    rot_mdeg: rotMdeg,
    shape,
    hole_type: holeType,
    drill_nm: holeType === "none" ? 0 : drillNm,
    slot_nm: holeType === "none" ? null : slotNm,
    mask_expansion_nm: maskExpansionNm,
    paste_apertures: pasteApertures,
    pin_type: pinType,
    thermal_relief: thermalRelief,
    fine_pitch: false,
  };
  if (radiusNm !== undefined) {
    pad.radius_nm = radiusNm;
  }
  return { kind: "copper", pad };
}

function foldPasteOnlyApertures(pads: PadSpec[], apertures: PasteOnlyAperture[]): void {
  for (const ap of apertures) {
    let bestIdx = -1;
    for (let i = 0; i < pads.length; i++) {
      const p = pads[i];
      if (p.hole_type !== "none") continue;
      const bb = padLocalBbox(p);
      if (
        ap.pos[0] >= bb[0] &&
        ap.pos[0] <= bb[2] &&
        ap.pos[1] >= bb[1] &&
        ap.pos[1] <= bb[3]
      ) {
        bestIdx = i;
        if (p.paste_apertures.length === 0) break;
      }
    }
    if (bestIdx < 0) continue;
    const p = pads[bestIdx];
    if (p.paste_apertures.length >= MAX_PASTE_APERTURES) continue;
    const dx = ap.pos[0] - p.pos[0];
    const dy = ap.pos[1] - p.pos[1];
    const rad = (-p.rot_mdeg * Math.PI) / 180_000;
    const c = Math.cos(rad);
    const s = Math.sin(rad);
    const lx = toInt(dx * c - dy * s);
    const ly = toInt(dx * s + dy * c);
    const relRad = ((ap.rotMdeg - p.rot_mdeg) * Math.PI) / 180_000;
    const rc = Math.abs(Math.cos(relRad));
    const rs = Math.abs(Math.sin(relRad));
    const lw = toInt(ap.size[0] * rc + ap.size[1] * rs);
    const lh = toInt(ap.size[0] * rs + ap.size[1] * rc);
    if (lw > 0 && lh > 0) {
      p.paste_apertures.push(rectFromCenterSize(lx, ly, lw, lh));
    }
  }
}

export interface ParseKicadModOptions {
  lib?: string;
  footprint_name?: string;
  value?: string;
  lcsc?: string | null;
  mpn?: string | null;
  allow_edge_overhang?: boolean;
}

/**
 * Parse a KiCad 5/6/7/8/9 `.kicad_mod` S-expression string into a validated exact-integer
 * Tracera `ComponentSpec`.
 */
export function parseKicadMod(src: string, opts?: ParseKicadModOptions): ComponentSpec {
  const roots = parseKicadSExpr(src, {
    maxBytes: MAX_KICAD_MOD_BYTES,
    maxTokens: MAX_KICAD_MOD_TOKENS,
    label: "kicad_mod",
  });
  if (roots.length === 0) {
    throw new Error("kicad_mod: empty input");
  }
  if (roots.length > 1) {
    throw new Error("kicad_mod: unexpected trailing tokens after root expression");
  }
  const items = asList(roots[0]);
  if (!items || items.length < 2) {
    throw new Error("kicad_mod: root must be a (footprint ...) or (module ...) list");
  }
  const rootTag = asAtom(items[0]);
  if (rootTag !== "footprint" && rootTag !== "module") {
    throw new Error(
      `kicad_mod: expected '(footprint ...)' or '(module ...)', got '(${rootTag ?? "?"} ...)'`
    );
  }
  const rawName = asAtom(items[1]);
  if (!rawName || rawName.trim().length === 0) {
    throw new Error("kicad_mod: missing footprint name");
  }

  let attrMount: MountType | null = null;
  let value = "";
  let hasKeepoutZone = false;
  const pads: PadSpec[] = [];
  const pasteOnly: PasteOnlyAperture[] = [];
  const silk: SilkPrimitive[] = [];
  let crtydBox: RectNm | null = null;
  let fabBox: RectNm | null = null;

  const expandCrtyd = (r: RectNm): void => {
    crtydBox = crtydBox ? rectUnion(crtydBox, r) : r;
  };
  const expandFab = (r: RectNm): void => {
    fabBox = fabBox ? rectUnion(fabBox, r) : r;
  };
  const pushSilk = (prim: SilkPrimitive): void => {
    if (silk.length < MAX_SPEC_SILK) silk.push(prim);
  };

  for (let i = 2; i < items.length; i++) {
    const sub = asList(items[i]);
    if (!sub || sub.length === 0) continue;
    const tag = asAtom(sub[0]);
    if (!tag) continue;

    if (tag === "attr") {
      for (let j = 1; j < sub.length; j++) {
        const a = asAtom(sub[j]);
        if (a === "smd") attrMount = "smd";
        else if (a === "through_hole") attrMount = "tht";
      }
    } else if (tag === "property") {
      if (asAtom(sub[1]) === "Value") {
        const v = asAtom(sub[2]);
        if (v && v.length > 0 && v !== "VAL**" && v !== "~") value = v;
      }
    } else if (tag === "fp_text") {
      if (asAtom(sub[1]) === "value") {
        const v = asAtom(sub[2]);
        if (v && v.length > 0 && v !== "VAL**" && v !== "~") value = v;
      }
    } else if (tag === "zone") {
      if (findChild(sub, "keepout")) {
        hasKeepoutZone = true;
      }
    } else if (tag === "pad") {
      const res = parsePadNode(sub);
      if (res.kind === "copper") {
        pads.push(res.pad);
      } else if (res.kind === "paste_only") {
        pasteOnly.push(res.aperture);
      }
    } else if (tag === "fp_line") {
      const layerNode = findChild(sub, "layer");
      const layer = layerNode ? asAtom(layerNode[1]) : null;
      const startNode = findChild(sub, "start");
      const endNode = findChild(sub, "end");
      if (!layer || !startNode || !endNode) continue;
      const a = parseKicadPt(startNode, "fp_line.start");
      const b = parseKicadPt(endNode, "fp_line.end");
      const bb: RectNm = [
        Math.min(a[0], b[0]),
        Math.min(a[1], b[1]),
        Math.max(a[0], b[0]),
        Math.max(a[1], b[1]),
      ];
      if (isSilkLayer(layer)) {
        pushSilk({ kind: "line", a, b, width_nm: parseStrokeWidthNm(sub) });
      } else if (isCrtydLayer(layer)) {
        expandCrtyd(bb);
      } else if (isFabLayer(layer)) {
        expandFab(bb);
      }
    } else if (tag === "fp_rect") {
      const layerNode = findChild(sub, "layer");
      const layer = layerNode ? asAtom(layerNode[1]) : null;
      const startNode = findChild(sub, "start");
      const endNode = findChild(sub, "end");
      if (!layer || !startNode || !endNode) continue;
      const a = parseKicadPt(startNode, "fp_rect.start");
      const b = parseKicadPt(endNode, "fp_rect.end");
      const r: RectNm = [
        Math.min(a[0], b[0]),
        Math.min(a[1], b[1]),
        Math.max(a[0], b[0]),
        Math.max(a[1], b[1]),
      ];
      if (isSilkLayer(layer)) {
        const w = parseStrokeWidthNm(sub);
        pushSilk({ kind: "line", a: [r[0], r[1]], b: [r[2], r[1]], width_nm: w });
        pushSilk({ kind: "line", a: [r[2], r[1]], b: [r[2], r[3]], width_nm: w });
        pushSilk({ kind: "line", a: [r[2], r[3]], b: [r[0], r[3]], width_nm: w });
        pushSilk({ kind: "line", a: [r[0], r[3]], b: [r[0], r[1]], width_nm: w });
      } else if (isCrtydLayer(layer)) {
        expandCrtyd(r);
      } else if (isFabLayer(layer)) {
        expandFab(r);
      }
    } else if (tag === "fp_circle") {
      const layerNode = findChild(sub, "layer");
      const layer = layerNode ? asAtom(layerNode[1]) : null;
      const centerNode = findChild(sub, "center");
      const endNode = findChild(sub, "end");
      if (!layer || !centerNode || !endNode) continue;
      const center = parseKicadPt(centerNode, "fp_circle.center");
      const end = parseKicadPt(endNode, "fp_circle.end");
      const rNm = Math.max(1, toInt(Math.hypot(end[0] - center[0], end[1] - center[1])));
      const bb: RectNm = [center[0] - rNm, center[1] - rNm, center[0] + rNm, center[1] + rNm];
      if (isSilkLayer(layer)) {
        pushSilk({
          kind: "circle",
          center,
          radius_nm: rNm,
          width_nm: parseStrokeWidthNm(sub),
          filled: parseFillSolid(sub),
        });
      } else if (isCrtydLayer(layer)) {
        expandCrtyd(bb);
      } else if (isFabLayer(layer)) {
        expandFab(bb);
      }
    } else if (tag === "fp_arc") {
      const layerNode = findChild(sub, "layer");
      const layer = layerNode ? asAtom(layerNode[1]) : null;
      const startNode = findChild(sub, "start");
      const midNode = findChild(sub, "mid");
      const endNode = findChild(sub, "end");
      if (!layer || !startNode || !midNode || !endNode) continue;
      const s = parseKicadPt(startNode, "fp_arc.start");
      const m = parseKicadPt(midNode, "fp_arc.mid");
      const e = parseKicadPt(endNode, "fp_arc.end");
      const pts = sampleArc3Pt(s, m, e, 10);
      let bb: RectNm = [pts[0][0], pts[0][1], pts[0][0], pts[0][1]];
      for (let k = 1; k < pts.length; k++) {
        bb = rectUnion(bb, [pts[k][0], pts[k][1], pts[k][0], pts[k][1]]);
      }
      if (isSilkLayer(layer)) {
        const w = parseStrokeWidthNm(sub);
        for (let k = 0; k + 1 < pts.length; k++) {
          if (pts[k][0] !== pts[k + 1][0] || pts[k][1] !== pts[k + 1][1]) {
            pushSilk({ kind: "line", a: pts[k], b: pts[k + 1], width_nm: w });
          }
        }
      } else if (isCrtydLayer(layer)) {
        expandCrtyd(bb);
      } else if (isFabLayer(layer)) {
        expandFab(bb);
      }
    } else if (tag === "fp_poly") {
      const layerNode = findChild(sub, "layer");
      const layer = layerNode ? asAtom(layerNode[1]) : null;
      const ptsNode = findChild(sub, "pts");
      if (!layer || !ptsNode) continue;
      const pts: Array<[number, number]> = [];
      for (let k = 1; k < ptsNode.length; k++) {
        const xy = asList(ptsNode[k]);
        if (xy && xy[0] === "xy") {
          pts.push(parseKicadPt(xy, "fp_poly.xy"));
        }
      }
      if (pts.length >= 2) {
        let bb: RectNm = [pts[0][0], pts[0][1], pts[0][0], pts[0][1]];
        for (let k = 1; k < pts.length; k++) {
          bb = rectUnion(bb, [pts[k][0], pts[k][1], pts[k][0], pts[k][1]]);
        }
        if (isSilkLayer(layer)) {
          const w = parseStrokeWidthNm(sub);
          for (let k = 0; k < pts.length; k++) {
            const a = pts[k];
            const b = pts[(k + 1) % pts.length];
            if (a[0] !== b[0] || a[1] !== b[1]) {
              pushSilk({ kind: "line", a, b, width_nm: w });
            }
          }
        } else if (isCrtydLayer(layer)) {
          expandCrtyd(bb);
        } else if (isFabLayer(layer)) {
          expandFab(bb);
        }
      }
    }
  }

  if (pads.length === 0) {
    throw new Error(`kicad_mod: footprint '${rawName}' contains zero pads`);
  }

  if (pasteOnly.length > 0) {
    foldPasteOnlyApertures(pads, pasteOnly);
  }

  // Deterministic empty & duplicate pad ID disambiguation
  const ncPads: string[] = [];
  const pinAliases: Record<string, string[]> = {};
  const idCounts = new Map<string, number>();
  let npCounter = 0;
  let mpCounter = 0;

  for (const p of pads) {
    const clean = truncStr(p.id);
    if (clean.length === 0) {
      if (p.hole_type === "npth") {
        npCounter += 1;
        p.id = `NP${npCounter}`;
        ncPads.push(p.id);
      } else {
        mpCounter += 1;
        p.id = `MP${mpCounter}`;
      }
    } else {
      const count = (idCounts.get(clean) ?? 0) + 1;
      idCounts.set(clean, count);
      if (count === 1) {
        p.id = clean;
        if (p.hole_type === "npth") ncPads.push(clean);
      } else {
        const unique = `${clean}_${count}`;
        p.id = unique;
        if (p.hole_type === "npth") ncPads.push(unique);
        const list = pinAliases[clean] ?? [clean];
        list.push(unique);
        pinAliases[clean] = list;
      }
    }
  }

  // Auto-detect fine pitch (< 0.8 mm center-to-center between copper SMD pads)
  const threshSq = 800_000n * 800_000n;
  for (let i = 0; i < pads.length; i++) {
    if (pads[i].hole_type !== "none") continue;
    for (let j = 0; j < pads.length; j++) {
      if (i === j || pads[j].hole_type === "npth") continue;
      const dx = BigInt(pads[i].pos[0] - pads[j].pos[0]);
      const dy = BigInt(pads[i].pos[1] - pads[j].pos[1]);
      if (dx * dx + dy * dy < threshSq) {
        pads[i].fine_pitch = true;
        break;
      }
    }
  }

  let padBox: RectNm = padLocalBbox(pads[0]);
  for (let i = 1; i < pads.length; i++) {
    padBox = rectUnion(padBox, padLocalBbox(pads[i]));
  }
  const body = fabBox ?? padBox;
  const courtyard = crtydBox ?? rectExpand(padBox, CRTYD_MARGIN_NM);

  const hasPth = pads.some((p) => p.hole_type === "pth");
  const hasSmd = pads.some((p) => p.hole_type === "none");
  const mountType: MountType = attrMount ?? (hasPth ? "tht" : hasSmd ? "smd" : "mech");

  const fpNameClean = opts?.footprint_name ?? rawName;
  const isRfModule =
    hasKeepoutZone ||
    opts?.lib === "RF_Module" ||
    /^RF_Module:/i.test(rawName) ||
    /^ESP32[-_]/i.test(fpNameClean);

  return makeComponentSpec({
    footprint_name: fpNameClean,
    value: opts?.value ?? (value || fpNameClean),
    lcsc: opts?.lcsc ?? null,
    mpn: opts?.mpn ?? null,
    mount_type: mountType,
    allow_edge_overhang: opts?.allow_edge_overhang ?? isRfModule,
    body,
    courtyard,
    pads,
    pin_aliases: pinAliases,
    nc_pads: ncPads,
    silk,
  });
}

// ---------------------------------------------------------------------------
// Sandboxed Local / Cache / Bundled `.kicad_mod` Library Discovery
// ---------------------------------------------------------------------------

function splitDirList(raw: string | undefined): string[] {
  if (!raw || raw.trim().length === 0) return [];
  const delim = process.platform === "win32" ? ";" : ":";
  return raw
    .split(delim)
    .map((s) => s.trim())
    .filter((s) => s.length > 0);
}

/**
 * Ordered list of existing `.kicad_mod` root directories:
 *   1. `$TRACERA_CACHE_DIR/kicad_mod`
 *   2. `$TRACERA_KICAD_FP_DIR`, `$KICAD_FOOTPRINT_DIR`, `$KICAD9/8/7_FOOTPRINT_DIR`
 *   3. System KiCad defaults (`/usr/share/kicad/footprints`, `/usr/local/share/kicad/footprints`)
 *      unless `TRACERA_NO_SYSTEM_KICAD=1`
 *   4. Bundled offline fixtures (`plugins/tracera-plugin-parts/fixtures/kicad_mod`)
 */
export function kicadFootprintDirs(): string[] {
  const candidates: string[] = [];
  const cacheDir = process.env.TRACERA_CACHE_DIR?.trim();
  if (cacheDir) {
    candidates.push(join(cacheDir, "kicad_mod"));
  }
  candidates.push(
    ...splitDirList(process.env.TRACERA_KICAD_FP_DIR),
    ...splitDirList(process.env.KICAD_FOOTPRINT_DIR),
    ...splitDirList(process.env.KICAD9_FOOTPRINT_DIR),
    ...splitDirList(process.env.KICAD8_FOOTPRINT_DIR),
    ...splitDirList(process.env.KICAD7_FOOTPRINT_DIR)
  );
  if (process.env.TRACERA_NO_SYSTEM_KICAD !== "1") {
    candidates.push("/usr/share/kicad/footprints", "/usr/local/share/kicad/footprints");
  }
  candidates.push(BUNDLED_MOD_DIR);

  const out: string[] = [];
  for (const d of candidates) {
    try {
      if (existsSync(d) && statSync(d).isDirectory()) {
        const resolved = resolve(d);
        if (!out.includes(resolved)) out.push(resolved);
      }
    } catch {
      // Ignore inaccessible dirs
    }
  }
  return out;
}

/**
 * Read a regular file strictly contained inside `rootDir` (blocks `..`, control chars,
 * symlinks escaping `rootDir`, non-regular files, and files > `maxBytes`).
 */
export function readContainedFileUtf8(
  rootDir: string,
  relSegments: string[],
  maxBytes: number
): string | null {
  try {
    if (!existsSync(rootDir)) return null;
    const rootReal = realpathSync(rootDir);
    const candidate = join(rootReal, ...relSegments);
    if (!existsSync(candidate)) return null;
    const targetReal = realpathSync(candidate);
    const prefix = rootReal.endsWith(sep) ? rootReal : rootReal + sep;
    if (targetReal !== rootReal && !targetReal.startsWith(prefix)) {
      return null;
    }
    const st = statSync(targetReal);
    if (!st.isFile() || st.size > maxBytes) return null;
    return readFileSync(targetReal, "utf8");
  } catch {
    return null;
  }
}

export interface LoadedKicadMod {
  lib: string;
  name: string;
  source: string;
  origin: string;
}

/**
 * Try to load `<lib>:<fpName>` from `$TRACERA_CACHE_DIR/kicad_mod`, local KiCad `.pretty`
 * directories, or bundled offline fixtures.
 */
export function tryLoadKicadModSource(lib: string, fpName: string): LoadedKicadMod | null {
  const safeLib = assertSafeKicadSegment(lib.replace(/\.pretty$/i, ""), "footprint library");
  const safeFp = assertSafeKicadSegment(fpName.replace(/\.kicad_mod$/i, ""), "footprint name");

  for (const root of kicadFootprintDirs()) {
    // Standard KiCad layout: `<root>/<Lib>.pretty/<Fp>.kicad_mod`
    const prettyHit = readContainedFileUtf8(
      root,
      [`${safeLib}.pretty`, `${safeFp}.kicad_mod`],
      MAX_KICAD_MOD_BYTES
    );
    if (prettyHit !== null) {
      return { lib: safeLib, name: safeFp, source: prettyHit, origin: join(root, `${safeLib}.pretty`, `${safeFp}.kicad_mod`) };
    }
    // Flat cache layout: `<root>/<Lib>/<Fp>.kicad_mod`
    const flatHit = readContainedFileUtf8(
      root,
      [safeLib, `${safeFp}.kicad_mod`],
      MAX_KICAD_MOD_BYTES
    );
    if (flatHit !== null) {
      return { lib: safeLib, name: safeFp, source: flatHit, origin: join(root, safeLib, `${safeFp}.kicad_mod`) };
    }
  }
  return null;
}

/**
 * Search across all `.pretty` / library folders for a bare footprint name (no `<Lib>:` prefix).
 */
export function tryFindKicadModByName(fpName: string): LoadedKicadMod | null {
  const safeFp = assertSafeKicadSegment(fpName.replace(/\.kicad_mod$/i, ""), "footprint name");
  for (const root of kicadFootprintDirs()) {
    // Also check direct `<root>/<Fp>.kicad_mod`
    const direct = readContainedFileUtf8(root, [`${safeFp}.kicad_mod`], MAX_KICAD_MOD_BYTES);
    if (direct !== null) {
      return { lib: "", name: safeFp, source: direct, origin: join(root, `${safeFp}.kicad_mod`) };
    }
    let entries: string[] = [];
    try {
      entries = readdirSync(root).sort();
    } catch {
      continue;
    }
    for (const entry of entries) {
      const cleanLib = entry.endsWith(".pretty") ? entry.slice(0, -7) : entry;
      if (!isSafeKicadSegment(cleanLib)) continue;
      const hit = readContainedFileUtf8(root, [entry, `${safeFp}.kicad_mod`], MAX_KICAD_MOD_BYTES);
      if (hit !== null) {
        return { lib: cleanLib, name: safeFp, source: hit, origin: join(root, entry, `${safeFp}.kicad_mod`) };
      }
    }
  }
  return null;
}

export function listBundledKicadMods(): string[] {
  const out: string[] = [];
  if (!existsSync(BUNDLED_MOD_DIR)) return out;
  for (const dir of readdirSync(BUNDLED_MOD_DIR).sort()) {
    const lib = dir.endsWith(".pretty") ? dir.slice(0, -7) : dir;
    if (!isSafeKicadSegment(lib)) continue;
    const full = join(BUNDLED_MOD_DIR, dir);
    try {
      if (!statSync(full).isDirectory()) continue;
      for (const f of readdirSync(full).sort()) {
        if (!f.endsWith(".kicad_mod")) continue;
        const name = f.slice(0, -10);
        if (isSafeKicadSegment(name)) {
          out.push(`${lib}:${name}`);
        }
      }
    } catch {
      // Ignore
    }
  }
  return out;
}

/**
 * Resolve `kicad_mod:<Lib>:<Footprint>` or `kicad_mod:<Footprint>` (or inline `params.src`).
 */
export function resolveKicadModUri(
  uri: string,
  params?: Record<string, unknown>
): ComponentSpec {
  const body = (uri.startsWith("kicad_mod:") ? uri.slice("kicad_mod:".length) : uri).trim();
  if (body.length === 0) {
    throw new Error(
      "kicad_mod: URI requires '<Lib>:<Footprint>' or '<Footprint>' (e.g. kicad_mod:RF_Module:ESP32-C3-MINI-1)"
    );
  }

  const inlineSrc =
    typeof params?.src === "string"
      ? params.src
      : typeof params?.mod_src === "string"
        ? params.mod_src
        : null;

  const opts: ParseKicadModOptions = {};
  if (typeof params?.allow_edge_overhang === "boolean") {
    opts.allow_edge_overhang = params.allow_edge_overhang;
  }
  if (typeof params?.lcsc === "string" && params.lcsc.trim().length > 0) {
    opts.lcsc = params.lcsc.trim();
  }
  if (typeof params?.mpn === "string" && params.mpn.trim().length > 0) {
    opts.mpn = params.mpn.trim();
  }

  if (inlineSrc !== null) {
    return parseKicadMod(inlineSrc, opts);
  }

  const colonIdx = body.indexOf(":");
  let loaded: LoadedKicadMod | null;
  if (colonIdx !== -1) {
    const lib = body.slice(0, colonIdx).trim();
    const fp = body.slice(colonIdx + 1).trim();
    if (lib.length === 0 || fp.length === 0 || fp.includes(":")) {
      throw new Error(
        `invalid kicad_mod URI '${uri}' (expected kicad_mod:<Lib>:<Footprint>)`
      );
    }
    loaded = tryLoadKicadModSource(lib, fp);
  } else {
    loaded = tryFindKicadModByName(body);
  }

  if (!loaded) {
    const hintRef = colonIdx !== -1 ? `kicad_mod:${body}` : `kicad_mod:<Lib>:${body}`;
    throw new Error(
      `KiCad footprint '${body}' not found in $TRACERA_CACHE_DIR/kicad_mod, local KiCad libraries, or bundled fixtures. ` +
        `Fetch it from official KiCad libraries with: bun run plugins/tracera-plugin-parts/scripts/fetch-kicad.ts ${hintRef} ` +
        `(or install KiCad footprints / pass params.src).`
    );
  }

  return parseKicadMod(loaded.source, {
    ...opts,
    lib: loaded.lib,
  });
}
