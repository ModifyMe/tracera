/**
 * EasyEDA Standard v6 Footprint JSON Parser (`lcsc:<Cxxxx>` or raw `params.json`).
 *
 * Coordinate & unit conversions (exact integer nanometers & millidegrees):
 *   - 1 EasyEDA unit = 10 mil = 0.254 mm = 254_000 nm
 *   - Origin: (head.x, head.y)
 *   - X_nm = round((ex - originX) * 254_000)
 *   - Y_nm = round(-(ey - originY) * 254_000)   [Y-down -> Y-up]
 *   - Rotation: rot_mdeg = normMdeg(round(-deg_cw * 1000))  [CW -> CCW]
 *   - Supports PAD (RECT/ELLIPSE/OVAL/POLYGON, SMD/PTH/NPTH, holeLength/holePoints slots),
 *     HOLE (NPTH), TRACK, CIRCLE, RECT, ARC (SVG A path), SVGNODE (3D height).
 */

import {
  type ComponentSpec,
  type PadShape,
  type PadSpec,
  type RectNm,
  type SilkPrimitive,
  MAX_SPEC_SILK,
  SILK_W_NM,
  computeCourtyard,
  makeComponentSpec,
  normMdeg,
  npthHole,
  padLocalBbox,
  rectExpand,
  rectFromCenterSize,
  rectUnion,
  slotPad,
  smdPad,
  thtPad,
  toInt,
  truncStr,
} from "./types.ts";

export const EASYEDA_UNIT_NM = 254_000; // 10 mil = 0.254 mm = 254,000 nm

export interface EasyEdaDataStr {
  head?: {
    x?: number | string;
    y?: number | string;
    c_para?: Record<string, string>;
  };
  shape?: string[];
  BBox?: { x?: number; y?: number; width?: number; height?: number };
}

export interface EasyEdaEnvelope {
  lcsc?: string;
  mpn?: string;
  title?: string;
  value?: string;
  footprint_name?: string;
  height_nm?: number;
  allow_edge_overhang?: boolean;
  cpl_rot_offset_mdeg?: number;
  cpl_xy_offset_nm?: [number, number];
  pin_aliases?: Record<string, string[]>;
  internal_groups?: string[][];
  solid_pads?: string[];
  // EasyEDA API `/api/products/<Cxxxx>/components` shapes:
  result?: {
    title?: string;
    packageDetail?: {
      title?: string;
      dataStr?: EasyEdaDataStr | string;
    };
    dataStr?: EasyEdaDataStr | string;
  };
  packageDetail?: {
    title?: string;
    dataStr?: EasyEdaDataStr | string;
  };
  dataStr?: EasyEdaDataStr | string;
  head?: EasyEdaDataStr["head"];
  shape?: string[];
}

function num(v: string | number | undefined, fallback = 0): number {
  if (typeof v === "number") return Number.isFinite(v) ? v : fallback;
  if (typeof v !== "string") return fallback;
  const s = v.trim();
  if (s.length === 0) return fallback;
  const n = Number.parseFloat(s);
  return Number.isFinite(n) ? n : fallback;
}

export function easyedaXToNm(ex: number, originX: number): number {
  return toInt((ex - originX) * EASYEDA_UNIT_NM);
}

export function easyedaYToNm(ey: number, originY: number): number {
  return toInt(-(ey - originY) * EASYEDA_UNIT_NM);
}

export function easyedaCwDegToCcwMdeg(degCw: number): number {
  return normMdeg(toInt(-degCw * 1000));
}

/**
 * Convert an EasyEDA hole or slot dimension (in 10-mil units) to exact integer nm.
 * Rounds to the nearest 1 µm and snaps values within 2 µm of 0.05 mm metric increments
 * so 4-decimal EasyEDA metric encodings (e.g. `1.1811 * 2 * 254_000 = 599_998.8 nm`)
 * resolve to exact nominal metric drills/slots (`600_000 nm`) instead of failing strict
 * fab DRC minimums while preserving exact imperial hole sizes (e.g. 20 mil = 508_000 nm).
 */
export function easyedaHoleDimToNm(units: number): number {
  const rawNm = units * EASYEDA_UNIT_NM;
  const umRounded = Math.round(rawNm / 1_000) * 1_000;
  const nearest50um = Math.round(umRounded / 50_000) * 50_000;
  if (nearest50um > 0 && Math.abs(umRounded - nearest50um) <= 2_000) {
    return nearest50um;
  }
  return Math.max(1, umRounded);
}

function unwrapDataStr(raw: EasyEdaEnvelope | string): {
  data: EasyEdaDataStr;
  envelope: EasyEdaEnvelope;
} {
  let parsed: unknown;
  if (typeof raw === "string") {
    try {
      parsed = JSON.parse(raw);
    } catch (err) {
      throw new Error(
        `Invalid EasyEDA JSON string: ${err instanceof Error ? err.message : String(err)}`
      );
    }
  } else {
    parsed = raw;
  }

  if (!parsed || typeof parsed !== "object" || Array.isArray(parsed)) {
    throw new Error("Invalid EasyEDA JSON: expected a non-null object envelope");
  }
  const envelope = parsed as EasyEdaEnvelope;

  const tryExtract = (candidate: EasyEdaDataStr | string | undefined): EasyEdaDataStr | null => {
    if (!candidate) return null;
    if (typeof candidate === "string") {
      let decoded: unknown;
      try {
        decoded = JSON.parse(candidate);
      } catch (err) {
        throw new Error(
          `Invalid EasyEDA dataStr JSON: ${err instanceof Error ? err.message : String(err)}`
        );
      }
      if (!decoded || typeof decoded !== "object" || Array.isArray(decoded)) {
        throw new Error("Invalid EasyEDA dataStr: expected a non-null object");
      }
      return decoded as EasyEdaDataStr;
    }
    if (typeof candidate === "object" && !Array.isArray(candidate) && Array.isArray(candidate.shape)) {
      return candidate;
    }
    return null;
  };

  const data =
    tryExtract(envelope.result?.packageDetail?.dataStr) ??
    tryExtract(envelope.packageDetail?.dataStr) ??
    tryExtract(envelope.result?.dataStr) ??
    tryExtract(envelope.dataStr) ??
    (Array.isArray(envelope.shape) ? { head: envelope.head, shape: envelope.shape } : null);

  if (!data || !Array.isArray(data.shape)) {
    throw new Error("EasyEDA JSON missing 'shape' array (expected EasyEDA Standard v6 dataStr)");
  }
  return { data, envelope };
}

/**
 * Sample an SVG elliptical arc command `M x1 y1 A rx ry xAxisRot largeArc sweep x2 y2`
 * in EasyEDA Y-down coordinates into deterministic polyline points (in EasyEDA units).
 */
function sampleSvgArc(svgPath: string, segments = 10): Array<[number, number]> {
  const m = svgPath.match(
    /M\s*([+-]?\d*\.?\d+)\s*[,\s]\s*([+-]?\d*\.?\d+)\s*A\s*([+-]?\d*\.?\d+)\s*[,\s]\s*([+-]?\d*\.?\d+)\s*[,\s]\s*([+-]?\d*\.?\d+)\s*[,\s]\s*([01])\s*[,\s]\s*([01])\s*[,\s]\s*([+-]?\d*\.?\d+)\s*[,\s]\s*([+-]?\d*\.?\d+)/i
  );
  if (!m) return [];

  const x1 = Number.parseFloat(m[1]);
  const y1 = Number.parseFloat(m[2]);
  let rx = Math.abs(Number.parseFloat(m[3]));
  let ry = Math.abs(Number.parseFloat(m[4]));
  const phiDeg = Number.parseFloat(m[5]);
  const largeArc = Number.parseInt(m[6], 10);
  const sweep = Number.parseInt(m[7], 10);
  const x2 = Number.parseFloat(m[8]);
  const y2 = Number.parseFloat(m[9]);

  if (rx < 1e-6 || ry < 1e-6 || (Math.abs(x1 - x2) < 1e-6 && Math.abs(y1 - y2) < 1e-6)) {
    return [
      [x1, y1],
      [x2, y2],
    ];
  }

  const phi = (phiDeg * Math.PI) / 180;
  const cosPhi = Math.cos(phi);
  const sinPhi = Math.sin(phi);

  const dx2 = (x1 - x2) / 2;
  const dy2 = (y1 - y2) / 2;
  const x1p = cosPhi * dx2 + sinPhi * dy2;
  const y1p = -sinPhi * dx2 + cosPhi * dy2;

  const rxSq = rx * rx;
  const rySq = ry * ry;
  const x1pSq = x1p * x1p;
  const y1pSq = y1p * y1p;

  const lambda = x1pSq / rxSq + y1pSq / rySq;
  if (lambda > 1) {
    const scale = Math.sqrt(lambda);
    rx *= scale;
    ry *= scale;
  }

  const rx2 = rx * rx;
  const ry2 = ry * ry;
  const numTerm = Math.max(0, rx2 * ry2 - rx2 * y1pSq - ry2 * x1pSq);
  const denTerm = rx2 * y1pSq + ry2 * x1pSq;
  const coef = (largeArc === sweep ? -1 : 1) * Math.sqrt(denTerm > 0 ? numTerm / denTerm : 0);

  const cxp = (coef * rx * y1p) / ry;
  const cyp = (-coef * ry * x1p) / rx;

  const cx = cosPhi * cxp - sinPhi * cyp + (x1 + x2) / 2;
  const cy = sinPhi * cxp + cosPhi * cyp + (y1 + y2) / 2;

  const vecAngle = (ux: number, uy: number, vx: number, vy: number): number => {
    const dot = ux * vx + uy * vy;
    const len = Math.hypot(ux, uy) * Math.hypot(vx, vy);
    const ratio = len > 0 ? Math.max(-1, Math.min(1, dot / len)) : 1;
    const sign = ux * vy - uy * vx < 0 ? -1 : 1;
    return sign * Math.acos(ratio);
  };

  const theta1 = vecAngle(1, 0, (x1p - cxp) / rx, (y1p - cyp) / ry);
  let dTheta = vecAngle(
    (x1p - cxp) / rx,
    (y1p - cyp) / ry,
    (-x1p - cxp) / rx,
    (-y1p - cyp) / ry
  );
  if (sweep === 0 && dTheta > 0) dTheta -= 2 * Math.PI;
  if (sweep === 1 && dTheta < 0) dTheta += 2 * Math.PI;

  const pts: Array<[number, number]> = [];
  for (let i = 0; i <= segments; i++) {
    const t = theta1 + (dTheta * i) / segments;
    const ex = rx * Math.cos(t);
    const ey = ry * Math.sin(t);
    const px = cosPhi * ex - sinPhi * ey + cx;
    const py = sinPhi * ex + cosPhi * ey + cy;
    pts.push([px, py]);
  }
  return pts;
}

function parsePointPairs(raw: string): Array<[number, number]> {
  const tokens = raw.trim().split(/[\s,]+/).filter((t) => t.length > 0);
  const pts: Array<[number, number]> = [];
  for (let i = 0; i + 1 < tokens.length; i += 2) {
    const x = Number.parseFloat(tokens[i]);
    const y = Number.parseFloat(tokens[i + 1]);
    if (Number.isFinite(x) && Number.isFinite(y)) {
      pts.push([x, y]);
    }
  }
  return pts;
}

function parseSvgNodeHeightNm(jsonText: string): number | null {
  try {
    const node = JSON.parse(jsonText) as {
      attrs?: Record<string, unknown>;
      childNodes?: Array<{ attrs?: Record<string, unknown> }>;
    };
    const attrs = node.attrs ?? {};
    const rawMm = attrs["height_mm"];
    if (typeof rawMm === "number" && Number.isFinite(rawMm) && rawMm > 0) {
      return toInt(rawMm * 1_000_000);
    }
    if (typeof rawMm === "string" && rawMm.trim().length > 0) {
      const parsed = Number.parseFloat(rawMm);
      if (Number.isFinite(parsed) && parsed > 0) return toInt(parsed * 1_000_000);
    }

    const rawCH = attrs["c_height"] ?? attrs["height"];
    if (typeof rawCH === "number" && Number.isFinite(rawCH) && rawCH > 0) {
      return toInt(rawCH * EASYEDA_UNIT_NM);
    }
    if (typeof rawCH === "string" && rawCH.trim().length > 0) {
      const s = rawCH.trim().toLowerCase();
      if (s.endsWith("mm")) {
        const parsed = Number.parseFloat(s.slice(0, -2));
        if (Number.isFinite(parsed) && parsed > 0) return toInt(parsed * 1_000_000);
      } else {
        const parsed = Number.parseFloat(s);
        if (Number.isFinite(parsed) && parsed > 0) return toInt(parsed * EASYEDA_UNIT_NM);
      }
    }
  } catch {
    // Ignore malformed SVGNODE metadata safely
  }
  return null;
}

/**
 * Parse an EasyEDA Standard v6 JSON object (or string) into a validated
 * exact-integer Tracera `ComponentSpec`.
 */
export function parseEasyEdaFootprint(
  raw: EasyEdaEnvelope | string,
  overrides?: { lcsc?: string; value?: string; footprint_name?: string }
): ComponentSpec {
  const { data, envelope } = unwrapDataStr(raw);
  const originX = num(data.head?.x, 0);
  const originY = num(data.head?.y, 0);
  const cPara = data.head?.c_para ?? {};

  const pads: PadSpec[] = [];
  const ncPads: string[] = [];
  const silk: SilkPrimitive[] = [];
  const usedIds = new Map<string, number>();
  const duplicateGroups = new Map<string, string[]>();

  let bodyBox: RectNm | null = null;
  let crtydBox: RectNm | null = null;
  let heightNm: number | null = envelope.height_nm ?? null;
  let mechCounter = 0;
  let holeCounter = 0;

  const allocPadId = (rawNum: string): string => {
    const base = truncStr(rawNum);
    if (base.length === 0) {
      mechCounter += 1;
      return `MP${mechCounter}`;
    }
    const prev = usedIds.get(base) ?? 0;
    usedIds.set(base, prev + 1);
    if (prev === 0) {
      duplicateGroups.set(base, [base]);
      return base;
    }
    const nextId = `${base}_${prev + 1}`;
    const grp = duplicateGroups.get(base);
    if (grp) grp.push(nextId);
    return nextId;
  };

  const expandBody = (r: RectNm): void => {
    bodyBox = bodyBox ? rectUnion(bodyBox, r) : r;
  };
  const expandCrtyd = (r: RectNm): void => {
    crtydBox = crtydBox ? rectUnion(crtydBox, r) : r;
  };

  for (const entry of data.shape ?? []) {
    if (typeof entry !== "string" || entry.length === 0) continue;
    const fields = entry.split("~");
    const kind = fields[0];

    if (kind === "PAD") {
      // PAD~shape~cx~cy~w~h~layerId~net~number~holeRadius~points~rot~id~holeLen~holePoints~plated~locked
      const shapeCode = (fields[1] ?? "RECT").toUpperCase();
      const cx = easyedaXToNm(num(fields[2], originX), originX);
      const cy = easyedaYToNm(num(fields[3], originY), originY);
      const rawW = Math.abs(num(fields[4], 0));
      const rawH = Math.abs(num(fields[5], 0));
      let wNm = Math.max(1, toInt(rawW * EASYEDA_UNIT_NM));
      let hNm = Math.max(1, toInt(rawH * EASYEDA_UNIT_NM));
      const layerId = (fields[6] ?? "1").trim();
      const rawNumber = fields[8] ?? "";
      const holeRadiusUnits = Math.max(0, num(fields[9], 0));
      const polyStr = fields[10] ?? "";
      const rotCwDeg = num(fields[11], 0);
      const holeLenUnits = Math.max(0, num(fields[13], 0));
      const holePointsStr = fields[14] ?? "";
      const platedFlag = (fields[15] ?? "Y").trim().toUpperCase();

      // If POLYGON with missing width/height, compute bbox from polygon points without overwriting explicit w/h
      if (shapeCode === "POLYGON" && (rawW <= 0 || rawH <= 0) && polyStr.trim().length > 0) {
        const pts = parsePointPairs(polyStr);
        if (pts.length >= 3) {
          let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
          for (const [px, py] of pts) {
            minX = Math.min(minX, px);
            maxX = Math.max(maxX, px);
            minY = Math.min(minY, py);
            maxY = Math.max(maxY, py);
          }
          if (rawW <= 0) wNm = Math.max(1, toInt((maxX - minX) * EASYEDA_UNIT_NM));
          if (rawH <= 0) hNm = Math.max(1, toInt((maxY - minY) * EASYEDA_UNIT_NM));
        }
      }

      const rotMdeg = easyedaCwDegToCcwMdeg(rotCwDeg);
      const id = allocPadId(rawNumber);
      const drillNm = holeRadiusUnits > 0 ? easyedaHoleDimToNm(holeRadiusUnits * 2) : 0;
      const isThrough = layerId === "11" || drillNm > 0 || holeLenUnits > 0;
      const isPlated = platedFlag !== "N";

      if (isThrough && (holeLenUnits > 0 || holePointsStr.trim().length > 0)) {
        // Slotted hole (PTH or NPTH)
        const baseDrill = Math.max(1, drillNm || Math.min(wNm, hNm));
        let sx = baseDrill;
        let sy = baseDrill;
        let slotRotMdeg = rotMdeg;
        let padW = wNm;
        let padH = hNm;
        const hPts = parsePointPairs(holePointsStr);
        if (hPts.length >= 2) {
          // Convert EasyEDA Y-down vector to Tracera Y-up vector
          const dxUnits = hPts[1][0] - hPts[0][0];
          const dyUnits = -(hPts[1][1] - hPts[0][1]);
          const dxNm = dxUnits * EASYEDA_UNIT_NM;
          const dyNm = dyUnits * EASYEDA_UNIT_NM;
          const absDx = Math.abs(dxNm);
          const absDy = Math.abs(dyNm);
          const spanUnits = Math.hypot(dxUnits, dyUnits);
          const spanNm = spanUnits > 0 ? easyedaHoleDimToNm(spanUnits) : 0;
          const totalLen = Math.max(baseDrill, spanNm + baseDrill);
          if (absDy < 1e-6) {
            sx = totalLen;
            sy = baseDrill;
          } else if (absDx < 1e-6) {
            sx = baseDrill;
            sy = totalLen;
          } else {
            // Diagonal slot: align major axis along X and store exact angle in rot_mdeg
            sx = totalLen;
            sy = baseDrill;
            slotRotMdeg = normMdeg(toInt((Math.atan2(dyNm, dxNm) * 180_000) / Math.PI));
            padW = Math.max(wNm, hNm, sx);
            padH = Math.max(Math.min(wNm, hNm), sy);
          }
        } else {
          const lenNm = holeLenUnits > 0 ? easyedaHoleDimToNm(holeLenUnits) : 0;
          const totalLen = lenNm >= baseDrill ? lenNm : lenNm + baseDrill;
          if (wNm >= hNm) {
            sx = Math.max(baseDrill, totalLen);
            sy = baseDrill;
          } else {
            sx = baseDrill;
            sy = Math.max(baseDrill, totalLen);
          }
        }
        const pad = slotPad(id, cx, cy, Math.max(padW, sx), Math.max(padH, sy), sx, sy, {
          hole_type: isPlated ? "pth" : "npth",
          rot_mdeg: slotRotMdeg,
        });
        if (!isPlated) ncPads.push(id);
        pads.push(pad);
      } else if (isThrough) {
        const d = Math.max(1, drillNm || Math.min(wNm, hNm));
        if (!isPlated) {
          pads.push(npthHole(id, cx, cy, d));
          ncPads.push(id);
        } else {
          const shape: PadShape =
            shapeCode === "RECT"
              ? "rect"
              : shapeCode === "OVAL"
                ? "obround"
                : "circle";
          pads.push(
            thtPad(id, cx, cy, Math.max(wNm, hNm, d), d, {
              size: [Math.max(wNm, d), Math.max(hNm, d)],
              shape,
              rot_mdeg: rotMdeg,
            })
          );
        }
      } else {
        // SMD pad — reject bottom-layer SMD pads explicitly instead of silently flattening to top copper
        if (layerId === "2") {
          throw new Error(
            `EasyEDA footprint contains bottom-layer SMD pad '${id}' (layerId="2"); bottom/double-sided SMD pads cannot be represented on a single-sided ComponentSpec`
          );
        }
        const shape: PadShape =
          shapeCode === "ELLIPSE"
            ? wNm === hNm
              ? "circle"
              : "obround"
            : shapeCode === "OVAL"
              ? "obround"
              : "rounded_rect";
        pads.push(
          smdPad(id, cx, cy, wNm, hNm, {
            shape,
            rot_mdeg: rotMdeg,
          })
        );
      }
    } else if (kind === "HOLE") {
      // HOLE~cx~cy~radius~id~locked
      holeCounter += 1;
      const cx = easyedaXToNm(num(fields[1], originX), originX);
      const cy = easyedaYToNm(num(fields[2], originY), originY);
      const radiusUnits = Math.max(0.1, num(fields[3], 1));
      const diaNm = easyedaHoleDimToNm(radiusUnits * 2);
      const id = allocPadId(`H${holeCounter}`);
      pads.push(npthHole(id, cx, cy, diaNm));
      ncPads.push(id);
    } else if (kind === "TRACK") {
      // TRACK~strokeWidth~layerId~net~points~id~locked
      const strokeNm = Math.max(100_000, toInt(num(fields[1], 0.6) * EASYEDA_UNIT_NM));
      const layerId = (fields[2] ?? "").trim();
      const pts = parsePointPairs(fields[4] ?? "");
      if (pts.length >= 2) {
        for (let i = 0; i + 1 < pts.length; i++) {
          const ax = easyedaXToNm(pts[i][0], originX);
          const ay = easyedaYToNm(pts[i][1], originY);
          const bx = easyedaXToNm(pts[i + 1][0], originX);
          const by = easyedaYToNm(pts[i + 1][1], originY);
          const segRect: RectNm = [
            Math.min(ax, bx),
            Math.min(ay, by),
            Math.max(ax, bx),
            Math.max(ay, by),
          ];
          if (layerId === "3" && silk.length < MAX_SPEC_SILK) {
            silk.push({ kind: "line", a: [ax, ay], b: [bx, by], width_nm: strokeNm });
          } else if (layerId === "13") {
            expandBody(segRect);
          } else if (layerId === "15") {
            expandCrtyd(segRect);
          }
        }
      }
    } else if (kind === "CIRCLE") {
      // CIRCLE~cx~cy~radius~strokeWidth~layerId~id~locked
      const cx = easyedaXToNm(num(fields[1], originX), originX);
      const cy = easyedaYToNm(num(fields[2], originY), originY);
      const rNm = Math.max(1, toInt(Math.abs(num(fields[3], 0.5)) * EASYEDA_UNIT_NM));
      const strokeNm = Math.max(100_000, toInt(num(fields[4], 0.6) * EASYEDA_UNIT_NM));
      const layerId = (fields[5] ?? "").trim();
      const box: RectNm = [cx - rNm, cy - rNm, cx + rNm, cy + rNm];
      if (layerId === "3" && silk.length < MAX_SPEC_SILK) {
        silk.push({
          kind: "circle",
          center: [cx, cy],
          radius_nm: rNm,
          width_nm: strokeNm,
          filled: rNm <= strokeNm,
        });
      } else if (layerId === "13") {
        expandBody(box);
      } else if (layerId === "15") {
        expandCrtyd(box);
      }
    } else if (kind === "RECT") {
      // Supports both EasyEDA v6 10-field `RECT~x~y~rx~ry~w~h~layerId~id~fill~strokeW`
      // and compact 7-field `RECT~x~y~w~h~layerId~id~...`
      let rx0: number, ry0: number, rw: number, rh: number, layerId: string, strokeNm: number;
      if (fields.length >= 8 && (fields[3] === "" || fields[4] === "" || fields.length >= 10)) {
        rx0 = num(fields[1], originX);
        ry0 = num(fields[2], originY);
        rw = Math.abs(num(fields[5], 0));
        rh = Math.abs(num(fields[6], 0));
        layerId = (fields[7] ?? "").trim();
        strokeNm = Math.max(100_000, toInt(num(fields[10], 0.6) * EASYEDA_UNIT_NM));
      } else {
        rx0 = num(fields[1], originX);
        ry0 = num(fields[2], originY);
        rw = Math.abs(num(fields[3], 0));
        rh = Math.abs(num(fields[4], 0));
        layerId = (fields[5] ?? "").trim();
        strokeNm = Math.max(100_000, toInt(num(fields[8], 0.6) * EASYEDA_UNIT_NM));
      }
      if (rw > 0 && rh > 0) {
        const x1 = easyedaXToNm(rx0, originX);
        const x2 = easyedaXToNm(rx0 + rw, originX);
        const y1 = easyedaYToNm(ry0, originY);
        const y2 = easyedaYToNm(ry0 + rh, originY);
        const rect: RectNm = [
          Math.min(x1, x2),
          Math.min(y1, y2),
          Math.max(x1, x2),
          Math.max(y1, y2),
        ];
        if (layerId === "3") {
          const lines: SilkPrimitive[] = [
            { kind: "line", a: [rect[0], rect[1]], b: [rect[2], rect[1]], width_nm: strokeNm },
            { kind: "line", a: [rect[2], rect[1]], b: [rect[2], rect[3]], width_nm: strokeNm },
            { kind: "line", a: [rect[2], rect[3]], b: [rect[0], rect[3]], width_nm: strokeNm },
            { kind: "line", a: [rect[0], rect[3]], b: [rect[0], rect[1]], width_nm: strokeNm },
          ];
          for (const l of lines) {
            if (silk.length < MAX_SPEC_SILK) silk.push(l);
          }
        } else if (layerId === "13") {
          expandBody(rect);
        } else if (layerId === "15") {
          expandCrtyd(rect);
        }
      }
    } else if (kind === "ARC") {
      // ARC~strokeWidth~layerId~net~svgPath~helperDots~id~locked
      const strokeNm = Math.max(100_000, toInt(num(fields[1], 0.6) * EASYEDA_UNIT_NM));
      const layerId = (fields[2] ?? "").trim();
      const svgPath = fields[4] ?? "";
      const pts = sampleSvgArc(svgPath, 10);
      if (pts.length >= 2) {
        for (let i = 0; i + 1 < pts.length; i++) {
          const ax = easyedaXToNm(pts[i][0], originX);
          const ay = easyedaYToNm(pts[i][1], originY);
          const bx = easyedaXToNm(pts[i + 1][0], originX);
          const by = easyedaYToNm(pts[i + 1][1], originY);
          if (ax === bx && ay === by) continue;
          const segRect: RectNm = [
            Math.min(ax, bx),
            Math.min(ay, by),
            Math.max(ax, bx),
            Math.max(ay, by),
          ];
          if (layerId === "3" && silk.length < MAX_SPEC_SILK) {
            silk.push({ kind: "line", a: [ax, ay], b: [bx, by], width_nm: strokeNm });
          } else if (layerId === "13") {
            expandBody(segRect);
          } else if (layerId === "15") {
            expandCrtyd(segRect);
          }
        }
      }
    } else if (kind === "SVGNODE") {
      // SVGNODE~<json>
      const jsonStr = fields.slice(1).join("~");
      const h = parseSvgNodeHeightNm(jsonStr);
      if (h !== null && (heightNm === null || h > heightNm)) {
        heightNm = h;
      }
    }
  }

  if (pads.length === 0) {
    throw new Error("EasyEDA footprint contains zero pads");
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

  // Apply optional solid_pads (thermal_relief: false) from envelope
  if (envelope.solid_pads && envelope.solid_pads.length > 0) {
    const solidSet = new Set(envelope.solid_pads);
    for (const p of pads) {
      if (solidSet.has(p.id)) {
        p.thermal_relief = false;
      }
    }
  }

  // Derive fallback body bbox from pads if no layer-13 document outline was present
  let finalBody: RectNm;
  if (bodyBox) {
    finalBody = bodyBox;
  } else {
    let acc = padLocalBbox(pads[0]);
    for (let i = 1; i < pads.length; i++) {
      acc = rectUnion(acc, padLocalBbox(pads[i]));
    }
    finalBody = acc;
  }

  const finalCourtyard = crtydBox
    ? rectUnion(crtydBox, rectExpand(finalBody, 0))
    : computeCourtyard(pads, finalBody, 250_000);

  // Merge duplicate pad groups + explicit envelope pin_aliases
  const pinAliases: Record<string, string[]> = {};
  for (const [base, ids] of duplicateGroups.entries()) {
    if (ids.length > 1) {
      pinAliases[base] = ids;
    }
  }
  if (envelope.pin_aliases) {
    for (const [k, v] of Object.entries(envelope.pin_aliases)) {
      pinAliases[k] = v;
    }
  }

  const lcsc =
    overrides?.lcsc ??
    envelope.lcsc ??
    cPara["Supplier Part"] ??
    cPara["LCSC"] ??
    null;
  const mpn =
    envelope.mpn ??
    cPara["Manufacturer Part"] ??
    cPara["MPN"] ??
    null;
  const footprintName =
    overrides?.footprint_name ??
    envelope.footprint_name ??
    envelope.result?.packageDetail?.title ??
    envelope.packageDetail?.title ??
    cPara["package"] ??
    (lcsc ? `LCSC_${lcsc}` : "EasyEDA_Footprint");
  const value =
    overrides?.value ??
    envelope.value ??
    cPara["Value"] ??
    mpn ??
    envelope.result?.title ??
    envelope.title ??
    footprintName;

  const hasPth = pads.some((p) => p.hole_type === "pth");
  const hasSmd = pads.some((p) => p.hole_type === "none");
  const mountType = hasSmd ? "smd" : hasPth ? "tht" : "mech";

  return makeComponentSpec({
    footprint_name: footprintName,
    value,
    lcsc,
    mpn,
    height_nm: heightNm,
    mount_type: mountType,
    allow_edge_overhang: envelope.allow_edge_overhang ?? false,
    cpl_rot_offset_mdeg: envelope.cpl_rot_offset_mdeg ?? 0,
    cpl_xy_offset_nm: envelope.cpl_xy_offset_nm ?? [0, 0],
    body: finalBody,
    courtyard: finalCourtyard,
    pads,
    pin_aliases: pinAliases,
    nc_pads: ncPads,
    internal_groups: envelope.internal_groups,
    silk,
  });
}

// Re-export helpers for targeted unit tests
export { SILK_W_NM, rectFromCenterSize };
