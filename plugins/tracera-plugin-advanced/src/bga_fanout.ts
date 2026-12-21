import {
  activeLayers,
  assertNoControlChars,
  ceilToStep,
  checkViaClearance,
  distPt,
  findComponent,
  fmtMm,
  formatRouteCmd,
  formatViaCmd,
  getAllVias,
  isSegmentClear,
  mmToNm,
  netTraceWidthNm,
  sanitizeComment,
  spanDielectricNm,
  type TrackObstacleCandidate,
  type ViaObstacleCandidate,
} from "./geom.ts";
import type {
  BoardIrV1,
  LayerName,
  PadIr,
  PtNm,
  TransformResult,
} from "./types.ts";

export type BgaFanoutMode = "auto" | "dogbone" | "vip" | "microvia";

export interface BgaFanoutParams {
  ref: string;
  mode?: BgaFanoutMode;
  drill_mm?: number;
  od_mm?: number;
  width_mm?: number;
}

interface GridPad {
  pad: PadIr;
  col: number;
  row: number;
  ring: number;
  sx: 1 | -1;
  sy: 1 | -1;
}

function clusterCoords(values: number[], tolNm: number): number[] {
  const sorted = [...values].sort((a, b) => a - b);
  const clusters: number[] = [];
  for (const v of sorted) {
    if (clusters.length === 0 || Math.abs(v - clusters[clusters.length - 1]!) > tolNm) {
      clusters.push(v);
    }
  }
  return clusters;
}

function detectBgaPitchNm(pads: PadIr[]): number {
  const xs = clusterCoords(
    pads.map((p) => p.world_pos[0]),
    20_000,
  );
  const ys = clusterCoords(
    pads.map((p) => p.world_pos[1]),
    20_000,
  );
  const diffs: number[] = [];
  for (let i = 1; i < xs.length; i++) {
    const d = xs[i]! - xs[i - 1]!;
    if (d > 50_000) diffs.push(d);
  }
  for (let i = 1; i < ys.length; i++) {
    const d = ys[i]! - ys[i - 1]!;
    if (d > 50_000) diffs.push(d);
  }
  if (diffs.length > 0) {
    diffs.sort((a, b) => a - b);
    return diffs[0]!;
  }
  // Fallback: minimum pairwise center distance
  let minDist = Infinity;
  for (let i = 0; i < pads.length; i++) {
    for (let j = i + 1; j < pads.length; j++) {
      const d = distPt(pads[i]!.world_pos, pads[j]!.world_pos);
      if (d > 50_000 && d < minDist) {
        minDist = d;
      }
    }
  }
  if (!Number.isFinite(minDist)) {
    throw new Error("Unable to determine BGA pad pitch (fewer than 2 distinct pad coordinates)");
  }
  return Math.round(minDist);
}

function padAlreadyFannedOut(board: BoardIrV1, pad: PadIr, compSide: LayerName): boolean {
  const net = pad.net;
  if (!net) return false;
  const tol = Math.max(Math.min(pad.size[0], pad.size[1]) / 2, 50_000);
  for (const t of board.tracks) {
    if (t.net === net && t.layer === compSide) {
      if (distPt(t.a, pad.world_pos) <= tol || distPt(t.b, pad.world_pos) <= tol) {
        return true;
      }
    }
  }
  for (const v of getAllVias(board)) {
    if (v.net === net && distPt(v.pos, pad.world_pos) <= tol) {
      return true;
    }
  }
  return false;
}

export function applyBgaFanout(board: BoardIrV1, rawParams: Record<string, unknown>): TransformResult {
  if (typeof rawParams.ref === "string") {
    assertNoControlChars(rawParams.ref, "bga_fanout 'ref'");
  }
  const ref = typeof rawParams.ref === "string" ? rawParams.ref.trim() : "";
  if (!ref) {
    throw new Error("bga_fanout requires non-empty string param 'ref' (e.g. \"U1\")");
  }
  const outline = board.outline;
  if (!outline) {
    throw new Error("Board has no outline; cannot perform bga_fanout");
  }
  const comp = findComponent(board, ref);
  if (!comp) {
    throw new Error(`Component '${ref}' not found on board`);
  }
  if (comp.pads.length < 4) {
    throw new Error(`Component '${ref}' has only ${comp.pads.length} pads (expected BGA array)`);
  }

  const reqModeRaw = rawParams.mode ?? "auto";
  if (
    reqModeRaw !== "auto" &&
    reqModeRaw !== "dogbone" &&
    reqModeRaw !== "vip" &&
    reqModeRaw !== "microvia"
  ) {
    throw new Error(
      `Invalid bga_fanout mode '${String(reqModeRaw)}' (expected auto|dogbone|vip|microvia)`,
    );
  }
  const reqMode: BgaFanoutMode = reqModeRaw;

  const drillOverrideNm =
    typeof rawParams.drill_mm === "number" ? mmToNm(rawParams.drill_mm) : undefined;
  const odOverrideNm =
    typeof rawParams.od_mm === "number" ? mmToNm(rawParams.od_mm) : undefined;
  const widthOverrideNm =
    typeof rawParams.width_mm === "number" ? mmToNm(rawParams.width_mm) : undefined;

  if (drillOverrideNm !== undefined && drillOverrideNm <= 0) {
    throw new Error("bga_fanout 'drill_mm' must be > 0");
  }
  if (odOverrideNm !== undefined && odOverrideNm <= 0) {
    throw new Error("bga_fanout 'od_mm' must be > 0");
  }
  if (
    drillOverrideNm !== undefined &&
    odOverrideNm !== undefined &&
    drillOverrideNm >= odOverrideNm
  ) {
    throw new Error("bga_fanout 'drill_mm' must be < 'od_mm'");
  }

  const pitchNm = detectBgaPitchNm(comp.pads);
  const lc = outline.layer_count;

  let resolvedMode: "dogbone" | "vip" | "microvia";
  if (reqMode === "auto") {
    if (pitchNm >= 800_000 || lc < 6) {
      resolvedMode = "dogbone";
    } else if (pitchNm >= 500_000) {
      resolvedMode = "vip";
    } else {
      resolvedMode = "microvia";
    }
  } else {
    resolvedMode = reqMode;
  }

  // Canonical grid indexing for Chebyshev rings & symmetric 4-quadrant partition
  let minX = Infinity;
  let maxX = -Infinity;
  let minY = Infinity;
  let maxY = -Infinity;
  for (const p of comp.pads) {
    if (p.world_pos[0] < minX) minX = p.world_pos[0];
    if (p.world_pos[0] > maxX) maxX = p.world_pos[0];
    if (p.world_pos[1] < minY) minY = p.world_pos[1];
    if (p.world_pos[1] > maxY) maxY = p.world_pos[1];
  }
  const cx = (minX + maxX) / 2;
  const cy = (minY + maxY) / 2;
  const gridCols = Math.max(1, Math.round((maxX - minX) / pitchNm) + 1);
  const gridRows = Math.max(1, Math.round((maxY - minY) / pitchNm) + 1);

  const ncSet = new Set(comp.nc_pads);
  const gridPads: GridPad[] = comp.pads.map((pad) => {
    const col = Math.round((pad.world_pos[0] - minX) / pitchNm);
    const row = Math.round((pad.world_pos[1] - minY) / pitchNm);
    const ring = Math.min(col, gridCols - 1 - col, row, gridRows - 1 - row);
    const sx: 1 | -1 = pad.world_pos[0] >= cx ? 1 : -1;
    const sy: 1 | -1 = pad.world_pos[1] >= cy ? 1 : -1;
    return { pad, col, row, ring, sx, sy };
  });

  // Deterministic order: outer ring first, then row, col, pad.id
  gridPads.sort((a, b) => {
    if (a.ring !== b.ring) return a.ring - b.ring;
    if (a.row !== b.row) return a.row - b.row;
    if (a.col !== b.col) return a.col - b.col;
    return a.pad.id < b.pad.id ? -1 : a.pad.id > b.pad.id ? 1 : 0;
  });

  const maxRing = gridPads.reduce((m, gp) => Math.max(m, gp.ring), 0);
  const rules = board.rules;
  const side: LayerName = comp.side === "bottom" ? "bottom" : "top";
  const layers = activeLayers(lc);
  const microviaEndLayer: LayerName =
    side === "top" ? (layers[1] ?? "bottom") : (layers[layers.length - 2] ?? "top");

  // Compute default via sizes for selected mode
  let innerDrillNm: number;
  let innerOdNm: number;
  let microAspectNote = "";
  if (resolvedMode === "microvia") {
    const dielNm = spanDielectricNm(outline, side, microviaEndLayer);
    const maxAspectPct = rules.max_microvia_aspect_pct > 0 ? rules.max_microvia_aspect_pct : 100;
    const minAspectDrillNm = ceilToStep(Math.ceil((dielNm * 100) / maxAspectPct), 10_000);
    innerDrillNm = drillOverrideNm ?? Math.max(rules.min_microvia_drill_nm, minAspectDrillNm);
    innerOdNm =
      odOverrideNm ??
      Math.max(rules.min_microvia_od_nm, innerDrillNm + 2 * rules.min_microvia_annular_nm);
    const aspectPct = ((dielNm / innerDrillNm) * 100).toFixed(1);
    microAspectNote = `microvia span=(${side},${microviaEndLayer}) dielectric=${fmtMm(dielNm)}mm drill=${fmtMm(innerDrillNm)}mm od=${fmtMm(innerOdNm)}mm aspect=${aspectPct}% (max ${maxAspectPct}%)`;
  } else {
    // Through-hole vias (dogbone and vip): respect <= 10:1 board-thickness drill aspect ratio
    // and minimum via OD / annular ring design rules.
    const thicknessNm = outline.thickness_nm > 0 ? outline.thickness_nm : 1_600_000;
    const maxAspectDrillNm = Math.ceil(thicknessNm / 10 / 50_000) * 50_000;
    innerDrillNm = drillOverrideNm ?? Math.max(rules.min_via_drill_nm, maxAspectDrillNm);
    innerOdNm =
      odOverrideNm ?? Math.max(rules.min_via_od_nm, innerDrillNm + 2 * rules.min_via_annular_nm);
  }

  const lines: string[] = [];
  const notes: string[] = [];
  const placedVias: ViaObstacleCandidate[] = [];
  const placedTracks: TrackObstacleCandidate[] = [];

  let ring0Escaped = 0;
  let innerFanned = 0;
  let skippedUnconnected = 0;
  let skippedExisting = 0;
  let blockedCount = 0;

  lines.push(
    `# bga_fanout ref=${sanitizeComment(ref)} pitch=${fmtMm(pitchNm)}mm rings=${maxRing + 1} mode=${resolvedMode} layers=${lc}L`,
  );

  for (const gp of gridPads) {
    const { pad, col, row, ring, sx, sy } = gp;
    if (ncSet.has(pad.id) || !pad.net || pad.net.trim() === "") {
      skippedUnconnected++;
      continue;
    }
    if (padAlreadyFannedOut(board, pad, side)) {
      skippedExisting++;
      continue;
    }

    const net = pad.net;
    const padMinDim = Math.min(pad.size[0], pad.size[1]);
    const traceW =
      widthOverrideNm ??
      Math.max(
        rules.min_trace_nm,
        Math.min(netTraceWidthNm(board, net), Math.max(rules.min_trace_nm, Math.round(padMinDim * 0.6))),
      );

    if (ring === 0) {
      // Ring 0: escape directly outward on component side
      const isLeft = col === 0;
      const isRight = col === gridCols - 1;
      const isBottom = row === 0;
      const isTop = row === gridRows - 1;

      const dirs: [number, number][] = [];
      if ((isLeft || isRight) && (isBottom || isTop)) {
        // Corner pad: 45-deg outward diagonal first, then orthogonal fallbacks
        dirs.push([sx, sy], [sx, 0], [0, sy]);
      } else if (isLeft) {
        dirs.push([-1, 0], [-1, sy]);
      } else if (isRight) {
        dirs.push([1, 0], [1, sy]);
      } else if (isBottom) {
        dirs.push([0, -1], [sx, -1]);
      } else {
        dirs.push([0, 1], [sx, 1]);
      }

      const lengths = [pitchNm, Math.round(pitchNm * 0.75), Math.round(pitchNm * 1.25)];
      let escaped = false;
      for (const [dx, dy] of dirs) {
        const isDiag = dx !== 0 && dy !== 0;
        for (const baseLen of lengths) {
          const step = isDiag ? Math.round(baseLen * 0.70710678) : baseLen;
          const endPt: PtNm = [pad.world_pos[0] + dx * step, pad.world_pos[1] + dy * step];
          const segCand: TrackObstacleCandidate = {
            layer: side,
            a: pad.world_pos,
            b: endPt,
            width_nm: traceW,
            net,
          };
          if (isSegmentClear(board, segCand, placedVias, placedTracks)) {
            placedTracks.push(segCand);
            lines.push(
              formatRouteCmd({
                net,
                layer: side,
                widthNm: traceW,
                pts: [pad.world_pos, endPt],
                lock: true,
              }),
            );
            ring0Escaped++;
            escaped = true;
            break;
          }
        }
        if (escaped) break;
      }
      if (!escaped) {
        blockedCount++;
        notes.push(`Blocked ring-0 pad ${ref}.${pad.id} (${net}): no obstacle-free outward escape`);
      }
      continue;
    }

    // Inner rings (ring >= 1)
    if (resolvedMode === "dogbone") {
      // 45-degree quadrant-diagonal dogbone + through-via
      const quadOrders: [1 | -1, 1 | -1][] = [
        [sx, sy],
        [sx, (sy === 1 ? -1 : 1) as 1 | -1],
        [(sx === 1 ? -1 : 1) as 1 | -1, sy],
      ];
      const fracCandidates = [0.5, 0.45, 0.55];
      let placed = false;
      for (const [qx, qy] of quadOrders) {
        for (const frac of fracCandidates) {
          const offset = Math.round(pitchNm * frac);
          const viaPt: PtNm = [pad.world_pos[0] + qx * offset, pad.world_pos[1] + qy * offset];
          const viaCand: ViaObstacleCandidate = {
            pos: viaPt,
            drill_nm: innerDrillNm,
            outer_dia_nm: innerOdNm,
            net,
            start_layer: "top",
            end_layer: "bottom",
            kind: "through",
          };
          const viaRes = checkViaClearance(board, viaCand, placedVias, placedTracks);
          if (!viaRes.ok) continue;

          const segCand: TrackObstacleCandidate = {
            layer: side,
            a: pad.world_pos,
            b: viaPt,
            width_nm: traceW,
            net,
          };
          if (!isSegmentClear(board, segCand, placedVias, placedTracks)) continue;

          placedTracks.push(segCand);
          placedVias.push(viaCand);
          lines.push(
            formatRouteCmd({
              net,
              layer: side,
              widthNm: traceW,
              pts: [pad.world_pos, viaPt],
              lock: true,
            }),
          );
          lines.push(
            formatViaCmd({
              pos: viaPt,
              net,
              drillNm: innerDrillNm,
              odNm: innerOdNm,
              span: ["top", "bottom"],
              kind: "through",
            }),
          );
          innerFanned++;
          placed = true;
          break;
        }
        if (placed) break;
      }
      if (!placed) {
        blockedCount++;
        notes.push(
          `Blocked dogbone pad ${ref}.${pad.id} (${net}) ring=${ring}: insufficient clearance for via (${fmtMm(innerDrillNm)}/${fmtMm(innerOdNm)}mm)`,
        );
      }
    } else if (resolvedMode === "vip") {
      // POFV via-in-pad (filled & capped)
      const viaCand: ViaObstacleCandidate = {
        pos: pad.world_pos,
        drill_nm: innerDrillNm,
        outer_dia_nm: innerOdNm,
        net,
        start_layer: "top",
        end_layer: "bottom",
        kind: "through",
      };
      const viaRes = checkViaClearance(board, viaCand, placedVias, placedTracks, {
        refdes: comp.refdes,
        padId: pad.id,
      });
      if (viaRes.ok) {
        placedVias.push(viaCand);
        lines.push(
          formatViaCmd({
            pos: pad.world_pos,
            net,
            drillNm: innerDrillNm,
            odNm: innerOdNm,
            span: ["top", "bottom"],
            kind: "through",
            filledCapped: true,
          }),
        );
        innerFanned++;
      } else {
        blockedCount++;
        notes.push(
          `Blocked POFV via-in-pad ${ref}.${pad.id} (${net}) ring=${ring}: ${viaRes.reason}`,
        );
      }
    } else {
      // Laser microvia (HDI, pitch < 0.5 mm on >= 6L)
      const viaCand: ViaObstacleCandidate = {
        pos: pad.world_pos,
        drill_nm: innerDrillNm,
        outer_dia_nm: innerOdNm,
        net,
        start_layer: side,
        end_layer: microviaEndLayer,
        kind: "micro",
      };
      const viaRes = checkViaClearance(board, viaCand, placedVias, placedTracks, {
        refdes: comp.refdes,
        padId: pad.id,
      });
      if (viaRes.ok) {
        placedVias.push(viaCand);
        lines.push(
          formatViaCmd({
            pos: pad.world_pos,
            net,
            drillNm: innerDrillNm,
            odNm: innerOdNm,
            span: [side, microviaEndLayer],
            kind: "micro",
            filledCapped: true,
          }),
        );
        innerFanned++;
      } else {
        blockedCount++;
        notes.push(
          `Blocked microvia ${ref}.${pad.id} (${net}) ring=${ring}: ${viaRes.reason}`,
        );
      }
    }
  }

  const summary = `BGA fanout ${ref} (${gridCols}x${gridRows}, pitch=${fmtMm(pitchNm)}mm, ${lc}L, mode=${resolvedMode}): escaped ${ring0Escaped} ring-0 pads, placed ${innerFanned} inner-ring vias${skippedUnconnected > 0 ? `, skipped ${skippedUnconnected} NC/unconnected` : ""}${skippedExisting > 0 ? `, skipped ${skippedExisting} existing` : ""}${blockedCount > 0 ? `, ${blockedCount} blocked` : ""}`;
  notes.unshift(summary);
  if (microAspectNote) {
    notes.splice(1, 0, microAspectNote);
  }
  if (reqMode === "microvia" && lc < 4) {
    notes.push(`Warning: microvia mode requested on ${lc}L board; verify fab stackup support`);
  }

  return {
    trc_delta: lines.join("\n") + "\n",
    notes,
  };
}
