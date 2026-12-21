import {
  assertNoControlChars,
  distPt,
  fmtMm,
  formatRouteCmd,
  formatViaCmd,
  getAllVias,
  isSegmentClear,
  mmToNm,
  netClearanceNm,
  padOccupiesLayer,
  pointToPadDist,
  pointToSegmentDist,
  quoteTrcStr,
  sanitizeComment,
  segmentToPadDist,
  segmentToSegmentDist,
  zDepthNm,
  type TrackObstacleCandidate,
} from "./geom.ts";
import type {
  BoardIrV1,
  LayerName,
  PtNm,
  TrackSegmentIr,
  TransformResult,
  ViaIr,
} from "./types.ts";

export interface BusMatchParams {
  nets: string[];
  tol_mm?: number;
  target_mm?: number;
  max_amp_mm?: number;
  emit_unroute?: boolean;
}

export interface NetLengthStats {
  net: string;
  euclideanNm: number;
  manhattanNm: number;
  viaZBarrelNm: number;
  totalNm: number;
  trackCount: number;
  viaCount: number;
}

const MEANDER_MARGIN_NM = 15_000;
const TOUCH_TOL_NM = 5_000;
const MAX_COORD_NM = 2_000_000_000;
const MAX_MEANDER_STEPS = 4_000;

function isTrackInValidRange(seg: TrackSegmentIr, outline: BoardIrV1["outline"]): boolean {
  const [ax, ay] = seg.a;
  const [bx, by] = seg.b;
  if (
    !Number.isFinite(ax) ||
    !Number.isFinite(ay) ||
    !Number.isFinite(bx) ||
    !Number.isFinite(by) ||
    !Number.isFinite(seg.width_nm) ||
    seg.width_nm <= 0
  ) {
    return false;
  }
  if (
    Math.abs(ax) > MAX_COORD_NM ||
    Math.abs(ay) > MAX_COORD_NM ||
    Math.abs(bx) > MAX_COORD_NM ||
    Math.abs(by) > MAX_COORD_NM
  ) {
    return false;
  }
  const dx = Math.abs(bx - ax);
  const dy = Math.abs(by - ay);
  if (!Number.isFinite(dx) || !Number.isFinite(dy) || Math.hypot(dx, dy) > MAX_COORD_NM) {
    return false;
  }
  if (outline) {
    const margin = 50_000_000;
    if (outline.outer.length >= 3) {
      let minX = Infinity;
      let minY = Infinity;
      let maxX = -Infinity;
      let maxY = -Infinity;
      for (const [ox, oy] of outline.outer) {
        if (ox < minX) minX = ox;
        if (oy < minY) minY = oy;
        if (ox > maxX) maxX = ox;
        if (oy > maxY) maxY = oy;
      }
      if (
        ax < minX - margin || ax > maxX + margin ||
        ay < minY - margin || ay > maxY + margin ||
        bx < minX - margin || bx > maxX + margin ||
        by < minY - margin || by > maxY + margin
      ) {
        return false;
      }
    } else if (
      ax < -margin || ax > outline.width_nm + margin ||
      ay < -margin || ay > outline.height_nm + margin ||
      bx < -margin || bx > outline.width_nm + margin ||
      by < -margin || by > outline.height_nm + margin
    ) {
      return false;
    }
  }
  return true;
}

/**
 * Compute exact Euclidean track length, Manhattan track length, and via Z-barrel length
 * for a single net from `board_ir_v1`.
 */
export function computeNetLengthStats(board: BoardIrV1, netName: string): NetLengthStats {
  const outline = board.outline;
  const tracks = board.tracks.filter((t) => t.net === netName);
  const vias = board.vias.filter((v) => v.net === netName);

  let euclideanSum = 0;
  let manhattanSum = 0;
  for (const t of tracks) {
    const dx = Math.abs(t.b[0] - t.a[0]);
    const dy = Math.abs(t.b[1] - t.a[1]);
    if (!Number.isFinite(dx) || !Number.isFinite(dy)) continue;
    euclideanSum += Math.hypot(dx, dy);
    manhattanSum += dx + dy;
  }

  let viaZSum = 0;
  if (outline) {
    for (const v of vias) {
      const touchedLayers = new Set<LayerName>();
      for (const t of tracks) {
        const tol = v.outer_dia_nm / 2 + t.width_nm / 2 + 50_000;
        if (pointToSegmentDist(v.pos, t.a, t.b) <= tol) {
          touchedLayers.add(t.layer);
        }
      }
      for (const comp of board.components) {
        for (const pad of comp.pads) {
          if (pad.net !== netName) continue;
          const tol = v.outer_dia_nm / 2 + 50_000;
          if (pointToPadDist(v.pos, pad) <= tol) {
            if (pad.hole_type === "none") {
              touchedLayers.add(comp.side);
            }
          }
        }
      }
      if (touchedLayers.size >= 2) {
        let minZ = Infinity;
        let maxZ = -Infinity;
        for (const l of touchedLayers) {
          const z = zDepthNm(outline, l);
          if (z < minZ) minZ = z;
          if (z > maxZ) maxZ = z;
        }
        viaZSum += Math.max(0, maxZ - minZ);
      } else {
        const z1 = zDepthNm(outline, v.start_layer);
        const z2 = zDepthNm(outline, v.end_layer);
        viaZSum += Math.abs(z2 - z1);
      }
    }
  }

  const euclideanNm = Math.round(euclideanSum);
  const manhattanNm = Math.round(manhattanSum);
  const viaZBarrelNm = Math.round(viaZSum);

  return {
    net: netName,
    euclideanNm,
    manhattanNm,
    viaZBarrelNm,
    totalNm: euclideanNm + viaZBarrelNm,
    trackCount: tracks.length,
    viaCount: vias.length,
  };
}

function polylineLengthNm(pts: PtNm[]): number {
  let sum = 0;
  for (let i = 1; i < pts.length; i++) {
    sum += distPt(pts[i - 1]!, pts[i]!);
  }
  return sum;
}

function midSegmentTTapPositions(
  board: BoardIrV1,
  segIdx: number,
  seg: TrackSegmentIr,
): number[] {
  const isH = seg.a[1] === seg.b[1];
  const isV = seg.a[0] === seg.b[0];
  if (!isH && !isV) return [];

  const dir = isH ? Math.sign(seg.b[0] - seg.a[0]) : Math.sign(seg.b[1] - seg.a[1]);
  if (dir === 0) return [];
  const proj = (pt: PtNm): number =>
    isH ? (pt[0] - seg.a[0]) * dir : (pt[1] - seg.a[1]) * dir;

  const endTol = seg.width_nm / 2 + 50_000;
  const tapR = seg.width_nm / 2 + 50_000;
  const taps: number[] = [];

  for (let i = 0; i < board.tracks.length; i++) {
    if (i === segIdx) continue;
    const other = board.tracks[i]!;
    if (other.layer !== seg.layer || other.net !== seg.net) continue;
    const r = seg.width_nm / 2 + other.width_nm / 2 + TOUCH_TOL_NM;
    for (const pt of [other.a, other.b]) {
      if (distPt(pt, seg.a) <= endTol || distPt(pt, seg.b) <= endTol) continue;
      if (pointToSegmentDist(pt, seg.a, seg.b) <= r) {
        taps.push(proj(pt));
      }
    }
  }

  for (const v of getAllVias(board)) {
    if (v.net !== seg.net) continue;
    if (distPt(v.pos, seg.a) <= endTol || distPt(v.pos, seg.b) <= endTol) continue;
    const r = seg.width_nm / 2 + v.outer_dia_nm / 2 + TOUCH_TOL_NM;
    if (pointToSegmentDist(v.pos, seg.a, seg.b) <= r) {
      taps.push(proj(v.pos));
    }
  }

  for (const comp of board.components) {
    for (const pad of comp.pads) {
      if (pad.net !== seg.net) continue;
      if (!padOccupiesLayer(pad, comp.side, seg.layer)) continue;
      if (distPt(pad.world_pos, seg.a) <= endTol || distPt(pad.world_pos, seg.b) <= endTol) continue;
      if (
        segmentToPadDist(seg.a, seg.b, pad) <= tapR ||
        pointToSegmentDist(pad.world_pos, seg.a, seg.b) <= tapR
      ) {
        taps.push(proj(pad.world_pos));
      }
    }
  }

  return taps.sort((a, b) => a - b);
}

interface TromboneBumpSpec {
  s0: number;
  chamfer: number;
  flat: number;
  h: number;
  sign: 1 | -1;
}

function bumpSpanAlong(c: number, flat: number, h: number): number {
  const cEff = Math.min(c, h);
  return h > 2 * cEff ? 4 * cEff + flat : 2 * h + flat;
}

function bumpDeltaLenNm(c: number, h: number): number {
  const cEff = Math.min(c, h);
  if (h > 2 * cEff) {
    // 4*c*sqrt(2) + 2*(h - 2*c) - 4*c = 2*h - 4*c*(2 - sqrt(2))
    return 2 * h - 4 * cEff * (2 - Math.SQRT2);
  }
  // 2*h*sqrt(2) - 2*h = 2*h*(sqrt(2) - 1)
  return 2 * h * (Math.SQRT2 - 1);
}

/** Solve exact height `h` for a target added length `deltaNm` given chamfer `c`. */
function solveBumpHeightNm(c: number, targetDeltaNm: number): number {
  const threshDelta = bumpDeltaLenNm(c, 2 * c);
  if (targetDeltaNm <= threshDelta) {
    return Math.round(targetDeltaNm / (2 * (Math.SQRT2 - 1)));
  }
  return Math.round((targetDeltaNm + 4 * c * (2 - Math.SQRT2)) / 2);
}

function buildMultiTrombonePolyline(
  a: PtNm,
  b: PtNm,
  bumps: TromboneBumpSpec[],
): PtNm[] | null {
  const isH = a[1] === b[1];
  const isV = a[0] === b[0];
  if (!isH && !isV) return null;

  const len = isH ? Math.abs(b[0] - a[0]) : Math.abs(b[1] - a[1]);
  const dir = isH ? Math.sign(b[0] - a[0]) : Math.sign(b[1] - a[1]);
  if (dir === 0 || bumps.length === 0) return null;

  const ptAt = (along: number, perp: number): PtNm =>
    isH ? [a[0] + dir * along, a[1] + perp] : [a[0] + perp, a[1] + dir * along];

  const pts: PtNm[] = [a];
  for (const bump of bumps) {
    const c = Math.min(bump.chamfer, bump.h);
    const span = bumpSpanAlong(c, bump.flat, bump.h);
    if (bump.s0 < 50_000 || bump.s0 + span > len - 50_000) {
      return null;
    }
    const s = bump.sign;
    pts.push(ptAt(bump.s0, 0));
    if (bump.h > 2 * c) {
      pts.push(ptAt(bump.s0 + c, s * c));
      pts.push(ptAt(bump.s0 + c, s * (bump.h - c)));
      pts.push(ptAt(bump.s0 + 2 * c, s * bump.h));
      if (bump.flat > 0) {
        pts.push(ptAt(bump.s0 + 2 * c + bump.flat, s * bump.h));
      }
      pts.push(ptAt(bump.s0 + 3 * c + bump.flat, s * (bump.h - c)));
      pts.push(ptAt(bump.s0 + 3 * c + bump.flat, s * c));
      pts.push(ptAt(bump.s0 + 4 * c + bump.flat, 0));
    } else {
      pts.push(ptAt(bump.s0 + bump.h, s * bump.h));
      if (bump.flat > 0) {
        pts.push(ptAt(bump.s0 + bump.h + bump.flat, s * bump.h));
      }
      pts.push(ptAt(bump.s0 + 2 * bump.h + bump.flat, 0));
    }
  }
  pts.push(b);

  // Deduplicate adjacent identical points
  const dedup: PtNm[] = [pts[0]!];
  for (let i = 1; i < pts.length; i++) {
    const prev = dedup[dedup.length - 1]!;
    const cur = pts[i]!;
    if (cur[0] !== prev[0] || cur[1] !== prev[1]) {
      dedup.push(cur);
    }
  }
  return dedup.length >= 4 ? dedup : null;
}

function polylineIsSelfAndDrcClear(
  board: BoardIrV1,
  segIdx: number,
  orig: TrackSegmentIr,
  pts: PtNm[],
  extraTracks: TrackObstacleCandidate[],
  ignoredTrackIndices: Set<number>,
): boolean {
  const w = orig.width_nm;
  const netClr = netClearanceNm(board, orig.net);
  const selfGap = Math.max(netClr, 2 * w) + MEANDER_MARGIN_NM;
  const selfCenterReq = w + selfGap;

  const segs: [PtNm, PtNm][] = [];
  for (let i = 0; i + 1 < pts.length; i++) {
    segs.push([pts[i]!, pts[i + 1]!]);
  }

  // 1. Check bend angles (>= 90 deg) and self-clearance between non-adjacent segments
  for (let i = 0; i < segs.length; i++) {
    const [a1, b1] = segs[i]!;
    if (i + 1 < segs.length) {
      const [a2, b2] = segs[i + 1]!;
      const v1x = a1[0] - b1[0];
      const v1y = a1[1] - b1[1];
      const v2x = b2[0] - a2[0];
      const v2y = b2[1] - a2[1];
      if (v1x * v2x + v1y * v2y > 0) {
        return false; // acute < 90 deg bend
      }
    }
    const dix = b1[0] - a1[0];
    const diy = b1[1] - a1[1];
    for (let j = i + 2; j < segs.length; j++) {
      const [a2, b2] = segs[j]!;
      if (j === i + 2) {
        const djx = b2[0] - a2[0];
        const djy = b2[1] - a2[1];
        if (dix * djx + diy * djy >= 0) {
          continue;
        }
      }
      if (segmentToSegmentDist(a1, b1, a2, b2) < selfCenterReq) {
        return false;
      }
    }
  }

  // 2. Check displaced segments against board outline, cutouts, keepouts, foreign & same-net obstacles
  const ignoreSet = new Set(ignoredTrackIndices);
  ignoreSet.add(segIdx);
  const displaced = segs.length > 2 ? segs.slice(1, segs.length - 1) : segs;
  for (const [sa, sb] of displaced) {
    const cand: TrackObstacleCandidate = {
      layer: orig.layer,
      a: sa,
      b: sb,
      width_nm: w,
      net: orig.net,
    };
    if (
      !isSegmentClear(board, cand, [], extraTracks, {
        ignoreTrackIndices: ignoreSet,
        checkSameNetTracks: true,
        ignoreSameNetEndpoints: [orig.a, orig.b],
        marginNm: MEANDER_MARGIN_NM,
      })
    ) {
      return false;
    }
  }
  return true;
}

function tryMeanderSegment(
  board: BoardIrV1,
  segIdx: number,
  orig: TrackSegmentIr,
  deficitNm: number,
  tolNm: number,
  maxAmpNm: number,
  extraTracks: TrackObstacleCandidate[],
  ignoredTrackIndices: Set<number>,
): { pts: PtNm[]; addedNm: number } | null {
  if (!isTrackInValidRange(orig, board.outline)) return null;
  const isH = orig.a[1] === orig.b[1];
  const isV = orig.a[0] === orig.b[0];
  if (!isH && !isV) return null;

  const segLen = isH
    ? Math.abs(orig.b[0] - orig.a[0])
    : Math.abs(orig.b[1] - orig.a[1]);
  const w = orig.width_nm;
  const netClr = netClearanceNm(board, orig.net);
  const selfGap = Math.max(netClr, 2 * w) + MEANDER_MARGIN_NM;
  const selfCenterReq = w + selfGap;
  const chamfer = Math.max(Math.round(selfCenterReq * 0.6), w, netClr, 250_000);
  const flat = Math.max(selfCenterReq, 2 * w, netClr);
  const bumpGap = selfCenterReq + MEANDER_MARGIN_NM;
  const endMargin = Math.max(w * 2, 300_000);

  // Build tap-free intervals along the segment
  const taps = midSegmentTTapPositions(board, segIdx, orig);
  const tapGuard = Math.max(w * 2 + netClr, 400_000);
  const intervals: [number, number][] = [];
  let curStart = endMargin;
  for (const tap of taps) {
    const hi = tap - tapGuard;
    if (hi > curStart + 4 * chamfer + flat) {
      intervals.push([curStart, hi]);
    }
    curStart = Math.max(curStart, tap + tapGuard);
  }
  const finalEnd = segLen - endMargin;
  if (finalEnd > curStart + 4 * chamfer + flat) {
    intervals.push([curStart, finalEnd]);
  }
  if (intervals.length === 0) return null;

  // Greedily pack 45-deg chamfered trombone bumps across clear intervals
  const acceptedBumps: TromboneBumpSpec[] = [];
  let addedTotal = 0;
  let nextSign: 1 | -1 = 1;

  let steps = 0;
  for (const [ivStart, ivEnd] of intervals) {
    let cursor = ivStart;
    while (deficitNm - addedTotal > tolNm * 0.25 && cursor < ivEnd && steps < MAX_MEANDER_STEPS) {
      steps++;
      const rem = deficitNm - addedTotal;
      if (rem <= 0) break;

      const availSpan = ivEnd - cursor;
      const minSpan = 2 * chamfer + flat;
      if (availSpan < minSpan) break;

      // Exact target height for remaining deficit (capped by maxAmpNm)
      const exactH = solveBumpHeightNm(chamfer, rem);
      const minH = Math.max(Math.round(chamfer * 0.75), 150_000);
      const clampedTargetH = Math.min(Math.max(exactH, minH), maxAmpNm);

      // Candidate heights from exact target downward to adapt around tight obstacles
      const candHeights: number[] = [];
      const pushUniqueH = (h: number) => {
        const hr = Math.round(h / 10_000) * 10_000;
        if (hr >= minH && !candHeights.includes(hr)) candHeights.push(hr);
      };
      pushUniqueH(clampedTargetH);
      for (const mult of [0.85, 0.7, 0.55, 0.4, 0.25]) {
        pushUniqueH(clampedTargetH * mult);
      }
      pushUniqueH(minH);

      let placedBump = false;
      const signOrder: (1 | -1)[] = [nextSign, (nextSign === 1 ? -1 : 1) as 1 | -1];

      for (const h of candHeights) {
        const span = bumpSpanAlong(chamfer, flat, h);
        if (cursor + span > ivEnd) continue;
        // Avoid overshooting target by more than tolerance
        const dLen = bumpDeltaLenNm(chamfer, h);
        if (dLen > rem + tolNm * 0.5 && h > minH) continue;

        for (const sign of signOrder) {
          const trialBumps: TromboneBumpSpec[] = [
            ...acceptedBumps,
            { s0: cursor, chamfer, flat, h, sign },
          ];
          const trialPts = buildMultiTrombonePolyline(orig.a, orig.b, trialBumps);
          if (!trialPts) continue;
          if (
            polylineIsSelfAndDrcClear(
              board,
              segIdx,
              orig,
              trialPts,
              extraTracks,
              ignoredTrackIndices,
            )
          ) {
            acceptedBumps.push({ s0: cursor, chamfer, flat, h, sign });
            addedTotal += dLen;
            cursor += span + bumpGap;
            nextSign = (sign === 1 ? -1 : 1) as 1 | -1;
            placedBump = true;
            break;
          }
        }
        if (placedBump) break;
      }

      if (!placedBump) {
        // Advance cursor past local obstacle and keep searching the interval
        cursor += Math.max(chamfer * 2, 500_000);
      }
    }
    if (steps >= MAX_MEANDER_STEPS || deficitNm - addedTotal <= tolNm * 0.25) break;
  }

  if (acceptedBumps.length === 0) return null;
  const finalPts = buildMultiTrombonePolyline(orig.a, orig.b, acceptedBumps);
  if (!finalPts) return null;
  const exactAdded = Math.round(polylineLengthNm(finalPts) - segLen);
  if (exactAdded <= 0) return null;
  return { pts: finalPts, addedNm: exactAdded };
}

function formatPreservedVia(v: ViaIr): string {
  return formatViaCmd({
    pos: v.pos,
    net: v.net,
    drillNm: v.drill_nm,
    odNm: v.outer_dia_nm,
    span: [v.start_layer, v.end_layer],
    kind: v.kind,
    filledCapped: v.filled_capped,
    tentedTop: v.tented_top,
    tentedBottom: v.tented_bottom,
    lock: v.locked,
  });
}

export function applyBusMatch(board: BoardIrV1, rawParams: Record<string, unknown>): TransformResult {
  const outline = board.outline;
  if (!outline) {
    throw new Error("Board has no outline; cannot perform bus_match");
  }
  if (!Array.isArray(rawParams.nets) || rawParams.nets.length === 0) {
    throw new Error("bus_match requires non-empty array param 'nets' (e.g. [\"SPI_CLK\", \"SPI_MOSI\"])");
  }

  // Deduplicate nets deterministically while preserving input order
  const nets: string[] = [];
  const seenNets = new Set<string>();
  for (const item of rawParams.nets) {
    if (typeof item !== "string" || item.trim() === "") {
      throw new Error("bus_match 'nets' elements must be non-empty strings");
    }
    assertNoControlChars(item, "bus_match 'nets' entry");
    const n = item.trim();
    if (!seenNets.has(n)) {
      seenNets.add(n);
      nets.push(n);
    }
  }

  const tolMm = typeof rawParams.tol_mm === "number" ? rawParams.tol_mm : 1.0;
  if (!Number.isFinite(tolMm) || tolMm < 0) {
    throw new Error("bus_match 'tol_mm' must be >= 0");
  }
  const tolNm = mmToNm(tolMm);

  const maxAmpMm = typeof rawParams.max_amp_mm === "number" ? rawParams.max_amp_mm : 4.0;
  if (!Number.isFinite(maxAmpMm) || maxAmpMm <= 0) {
    throw new Error("bus_match 'max_amp_mm' must be > 0");
  }
  const maxAmpNm = mmToNm(maxAmpMm);

  const emitUnroute =
    typeof rawParams.emit_unroute === "boolean" ? rawParams.emit_unroute : true;
  const explicitIncludeLocked =
    typeof rawParams.include_locked === "boolean" ? rawParams.include_locked : null;
  const includeLocked = explicitIncludeLocked === true;

  const statsList = nets.map((n) => computeNetLengthStats(board, n));
  let targetNm: number;
  if (typeof rawParams.target_mm === "number") {
    if (!Number.isFinite(rawParams.target_mm) || rawParams.target_mm <= 0) {
      throw new Error("bus_match 'target_mm' must be > 0");
    }
    targetNm = mmToNm(rawParams.target_mm);
  } else {
    targetNm = statsList.reduce((m, s) => Math.max(m, s.totalNm), 0);
  }

  // Identify plane layers so we prefer non-plane layers for meandering
  const planeLayers = new Set<LayerName>(
    (board.plane_intents ?? []).map((pi) => pi.layer),
  );

  const lines: string[] = [
    `# bus_match nets=[${nets.map(sanitizeComment).join(", ")}] target=${fmtMm(targetNm)}mm tol=${fmtMm(tolNm)}mm`,
  ];
  const notes: string[] = [
    `Bus length target=${fmtMm(targetNm)}mm (tol=±${fmtMm(tolNm)}mm) across ${nets.length} nets`,
  ];

  const extraTracks: TrackObstacleCandidate[] = [];
  const replacedTrackIndices = new Set<number>();
  let modifiedNets = 0;

  for (const st of statsList) {
    const deficit = targetNm - st.totalNm;
    if (st.trackCount === 0) {
      notes.push(
        `Net '${st.net}': unrouted (0 mm; target ${fmtMm(targetNm)}mm) — skipped`,
      );
      continue;
    }
    if (deficit <= tolNm) {
      notes.push(
        `Net '${st.net}': ${fmtMm(st.totalNm)}mm (euclid=${fmtMm(st.euclideanNm)}mm, manhattan=${fmtMm(st.manhattanNm)}mm, z_via=${fmtMm(st.viaZBarrelNm)}mm) — within tolerance`,
      );
      continue;
    }

    // Collect candidate straight H/V tracks of this net.
    // Prefer unlocked tracks (e.g. autoroute) first so locked fanout stubs remain untouched.
    // Because manual `route(...)` in Tracera defaults to `lock=true`, fall back to locked
    // manual spans when no unlocked span succeeds and the caller did not explicitly pass
    // `include_locked=false`.
    const collectCandidates = (allowLocked: boolean, manualOnlyLocked: boolean) => {
      const list: { idx: number; seg: TrackSegmentIr; len: number; isPlane: boolean }[] = [];
      for (let i = 0; i < board.tracks.length; i++) {
        const seg = board.tracks[i]!;
        if (seg.net !== st.net) continue;
        if (!isTrackInValidRange(seg, outline)) continue;
        if (seg.locked) {
          if (!allowLocked) continue;
          if (manualOnlyLocked && seg.origin !== "manual") continue;
        }
        const isH = seg.a[1] === seg.b[1];
        const isV = seg.a[0] === seg.b[0];
        if (!isH && !isV) continue;
        const len = isH
          ? Math.abs(seg.b[0] - seg.a[0])
          : Math.abs(seg.b[1] - seg.a[1]);
        if (len < Math.max(seg.width_nm * 6, 1_000_000)) continue;
        list.push({
          idx: i,
          seg,
          len,
          isPlane: planeLayers.has(seg.layer),
        });
      }
      // Deterministic priority: non-plane layer first, outer layer before inner, longest span first, then coordinates
      list.sort((a, b) => {
        if (a.isPlane !== b.isPlane) return a.isPlane ? 1 : -1;
        const aOuter = a.seg.layer === "top" || a.seg.layer === "bottom" ? 0 : 1;
        const bOuter = b.seg.layer === "top" || b.seg.layer === "bottom" ? 0 : 1;
        if (aOuter !== bOuter) return aOuter - bOuter;
        if (a.len !== b.len) return b.len - a.len;
        if (a.seg.layer !== b.seg.layer) return a.seg.layer < b.seg.layer ? -1 : 1;
        if (a.seg.a[0] !== b.seg.a[0]) return a.seg.a[0] - b.seg.a[0];
        return a.seg.a[1] - b.seg.a[1];
      });
      return list;
    };

    const runCandidates = (
      candidates: { idx: number; seg: TrackSegmentIr; len: number; isPlane: boolean }[],
      replacements: Map<number, PtNm[]>,
      state: { remDeficit: number; totalAdded: number; usedLocked: boolean },
    ) => {
      for (const cand of candidates) {
        if (state.remDeficit <= tolNm * 0.25) break;
        if (replacements.has(cand.idx)) continue;
        const res = tryMeanderSegment(
          board,
          cand.idx,
          cand.seg,
          state.remDeficit,
          tolNm,
          maxAmpNm,
          extraTracks,
          replacedTrackIndices,
        );
        if (!res) continue;

        replacements.set(cand.idx, res.pts);
        replacedTrackIndices.add(cand.idx);
        if (cand.seg.locked) state.usedLocked = true;
        for (let k = 0; k + 1 < res.pts.length; k++) {
          extraTracks.push({
            layer: cand.seg.layer,
            a: res.pts[k]!,
            b: res.pts[k + 1]!,
            width_nm: cand.seg.width_nm,
            net: cand.seg.net,
          });
        }
        state.remDeficit -= res.addedNm;
        state.totalAdded += res.addedNm;
      }
    };

    const replacements = new Map<number, PtNm[]>();
    const matchState = { remDeficit: deficit, totalAdded: 0, usedLocked: false };

    const primaryCandidates = collectCandidates(includeLocked, false);
    runCandidates(primaryCandidates, replacements, matchState);

    if (replacements.size === 0 && explicitIncludeLocked === null) {
      const manualLockedCandidates = collectCandidates(true, true);
      if (manualLockedCandidates.length > 0) {
        runCandidates(manualLockedCandidates, replacements, matchState);
      }
    }

    const totalAdded = matchState.totalAdded;
    const netIncludeLocked = includeLocked || matchState.usedLocked;

    if (replacements.size === 0) {
      const hasLockedStraight = collectCandidates(true, false).length > 0;
      const reason =
        !includeLocked && explicitIncludeLocked === false && hasLockedStraight
          ? "all straight spans are locked (pass include_locked=true to meander locked routes)"
          : "no obstacle-free straight span available for meander";
      notes.push(
        `Net '${st.net}': ${fmtMm(st.totalNm)}mm (deficit ${fmtMm(deficit)}mm) — ${reason}`,
      );
      continue;
    }

    modifiedNets++;
    const newTotal = st.totalNm + totalAdded;
    notes.push(
      `Net '${st.net}': ${fmtMm(st.totalNm)}mm -> ${fmtMm(newTotal)}mm (+${fmtMm(totalAdded)}mm across ${replacements.size} meandered span${replacements.size > 1 ? "s" : ""}, residual skew ${fmtMm(Math.abs(targetNm - newTotal))}mm)`,
    );

    if (emitUnroute) {
      lines.push(`unroute(${quoteTrcStr(st.net)}, include_locked=${netIncludeLocked ? "true" : "false"})`);
      // Re-emit tracks removed by unroute(), swapping replaced spans to trombone meanders.
      // When include_locked=false, locked tracks remain intact on the board and must NOT be duplicated.
      for (let i = 0; i < board.tracks.length; i++) {
        const seg = board.tracks[i]!;
        if (seg.net !== st.net) continue;
        if (!netIncludeLocked && seg.locked) continue;
        const repPts = replacements.get(i);
        if (repPts) {
          lines.push(
            formatRouteCmd({
              net: seg.net,
              layer: seg.layer,
              widthNm: seg.width_nm,
              pts: repPts,
              lock: true,
            }),
          );
        } else {
          lines.push(
            formatRouteCmd({
              net: seg.net,
              layer: seg.layer,
              widthNm: seg.width_nm,
              pts: [seg.a, seg.b],
              lock: seg.locked,
            }),
          );
        }
      }
      // Re-emit board vias removed by unroute().
      // When include_locked=false, locked vias (e.g. from bga_fanout) remain intact on the board;
      // re-emitting them would create 0.000mm duplicate overlapping drills.
      for (const v of board.vias) {
        if (v.net !== st.net) continue;
        if (!netIncludeLocked && v.locked) continue;
        lines.push(formatPreservedVia(v));
      }
    } else {
      for (const [idx, repPts] of replacements.entries()) {
        const seg = board.tracks[idx]!;
        lines.push(
          formatRouteCmd({
            net: seg.net,
            layer: seg.layer,
            widthNm: seg.width_nm,
            pts: repPts,
            lock: true,
          }),
        );
      }
    }
  }

  return {
    trc_delta: modifiedNets > 0 ? lines.join("\n") + "\n" : "",
    notes,
  };
}
