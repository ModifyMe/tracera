import {
  activeLayers,
  assertNoControlChars,
  checkViaClearance,
  distPt,
  fmtMm,
  formatViaCmd,
  mmToNm,
  normalizeLayerName,
  sanitizeComment,
  type ViaObstacleCandidate,
} from "./geom.ts";
import type {
  BoardIrV1,
  LayerName,
  PtNm,
  TrackSegmentIr,
  TransformResult,
  ViaKindName,
} from "./types.ts";

export interface RfViaFenceParams {
  net: string;
  gnd?: string;
  spacing_mm?: number;
  offset_mm?: number;
  both_sides?: boolean;
  drill_mm?: number;
  od_mm?: number;
  span?: [string, string];
}

function parseSpan(
  rawSpan: unknown,
  layerCount: number,
): [LayerName, LayerName] {
  if (rawSpan === undefined || rawSpan === null) {
    return ["top", "bottom"];
  }
  if (!Array.isArray(rawSpan) || rawSpan.length !== 2) {
    throw new Error("rf_via_fence 'span' must be a 2-element array [start_layer, end_layer]");
  }
  const s0 = normalizeLayerName(String(rawSpan[0]));
  const s1 = normalizeLayerName(String(rawSpan[1]));
  if (!s0 || !s1) {
    throw new Error(`rf_via_fence invalid span layers: [${rawSpan[0]}, ${rawSpan[1]}]`);
  }
  const active = activeLayers(layerCount);
  if (!active.includes(s0) || !active.includes(s1)) {
    throw new Error(
      `rf_via_fence span (${s0}, ${s1}) includes layer inactive on ${layerCount}L board`,
    );
  }
  if (s0 === s1) {
    throw new Error("rf_via_fence span start and end layers must differ");
  }
  return [s0, s1];
}

function inferViaKind(span: [LayerName, LayerName], layerCount: number): ViaKindName {
  const [a, b] = span;
  const isThrough = (a === "top" && b === "bottom") || (a === "bottom" && b === "top");
  if (isThrough) return "through";
  const layers = activeLayers(layerCount);
  const ia = layers.indexOf(a);
  const ib = layers.indexOf(b);
  if (Math.abs(ia - ib) === 1 && (a === "top" || a === "bottom" || b === "top" || b === "bottom")) {
    return "blind";
  }
  if (a === "top" || a === "bottom" || b === "top" || b === "bottom") {
    return "blind";
  }
  return "buried";
}

const MIN_SPACING_MM = 0.2;
const MIN_SPACING_NM = 200_000;
const MAX_FENCE_VIAS = 500;
const MAX_FENCE_CANDIDATES = 2_000;

export function applyRfViaFence(board: BoardIrV1, rawParams: Record<string, unknown>): TransformResult {
  if (typeof rawParams.net === "string") {
    assertNoControlChars(rawParams.net, "rf_via_fence 'net'");
  }
  const rfNet = typeof rawParams.net === "string" ? rawParams.net.trim() : "";
  if (!rfNet) {
    throw new Error("rf_via_fence requires non-empty string param 'net' (e.g. \"RF_50\")");
  }
  const outline = board.outline;
  if (!outline) {
    throw new Error("Board has no outline; cannot generate rf_via_fence");
  }

  if (typeof rawParams.gnd === "string") {
    assertNoControlChars(rawParams.gnd, "rf_via_fence 'gnd'");
  }
  const gndNet = typeof rawParams.gnd === "string" && rawParams.gnd.trim() !== ""
    ? rawParams.gnd.trim()
    : "GND";
  if (gndNet === rfNet) {
    throw new Error("rf_via_fence 'gnd' net must differ from RF 'net'");
  }

  const spacingMm = typeof rawParams.spacing_mm === "number" ? rawParams.spacing_mm : 1.5;
  const offsetMm = typeof rawParams.offset_mm === "number" ? rawParams.offset_mm : 0.8;
  const bothSides = typeof rawParams.both_sides === "boolean" ? rawParams.both_sides : true;

  if (!Number.isFinite(spacingMm) || spacingMm < MIN_SPACING_MM) {
    throw new Error(`rf_via_fence 'spacing_mm' must be finite and >= ${MIN_SPACING_MM}`);
  }
  if (!Number.isFinite(offsetMm) || offsetMm < 0) {
    throw new Error("rf_via_fence 'offset_mm' must be >= 0");
  }

  const spacingNm = mmToNm(spacingMm);
  if (!Number.isFinite(spacingNm) || spacingNm < MIN_SPACING_NM) {
    throw new Error(`rf_via_fence 'spacing_mm' must be >= ${MIN_SPACING_MM} mm (${MIN_SPACING_NM} nm)`);
  }
  const offsetNm = mmToNm(offsetMm);
  const rules = board.rules;
  const drillNm =
    typeof rawParams.drill_mm === "number" ? mmToNm(rawParams.drill_mm) : rules.min_via_drill_nm;
  const odNm =
    typeof rawParams.od_mm === "number"
      ? mmToNm(rawParams.od_mm)
      : Math.max(rules.min_via_od_nm, drillNm + 2 * rules.min_via_annular_nm);

  if (!Number.isFinite(drillNm) || !Number.isFinite(odNm) || drillNm <= 0 || drillNm >= odNm) {
    throw new Error("rf_via_fence via drill must be > 0 and < od");
  }

  const span = parseSpan(rawParams.span, outline.layer_count);
  const kind = inferViaKind(span, outline.layer_count);

  // Collect & deterministically sort all tracks of rfNet
  const rfTracks: TrackSegmentIr[] = board.tracks
    .filter((t) => t.net === rfNet)
    .sort((a, b) => {
      if (a.layer !== b.layer) return a.layer < b.layer ? -1 : 1;
      if (a.a[0] !== b.a[0]) return a.a[0] - b.a[0];
      if (a.a[1] !== b.a[1]) return a.a[1] - b.a[1];
      if (a.b[0] !== b.b[0]) return a.b[0] - b.b[0];
      return a.b[1] - b.b[1];
    });

  if (rfTracks.length === 0) {
    return {
      trc_delta: "",
      notes: [`No tracks found for net '${rfNet}'; 0 fence vias generated`],
    };
  }

  const sides: (1 | -1)[] = bothSides ? [1, -1] : [1];
  const placedVias: (ViaObstacleCandidate & { side: 1 | -1 })[] = [];
  const lines: string[] = [
    `# rf_via_fence net=${sanitizeComment(rfNet)} gnd=${sanitizeComment(gndNet)} spacing=${fmtMm(spacingNm)}mm offset=${fmtMm(offsetNm)}mm both_sides=${bothSides}`,
  ];

  const rejectedByReason: Record<string, number> = {
    outline: 0,
    cutout: 0,
    keepout: 0,
    pad: 0,
    track: 0,
    via: 0,
    pitch: 0,
  };

  let candidatesChecked = 0;
  let cappedReason: string | null = null;

  outer: for (const seg of rfTracks) {
    const dx = seg.b[0] - seg.a[0];
    const dy = seg.b[1] - seg.a[1];
    const len = Math.hypot(dx, dy);
    if (!Number.isFinite(len) || len < 1_000) continue;

    const ux = dx / len;
    const uy = dy / len;
    // Perpendicular unit normal n = (-uy, ux)
    const nx = -uy;
    const ny = ux;
    const perpDist = seg.width_nm / 2 + offsetNm;

    // Deterministic sampling along segment every spacingNm without unbounded allocation
    const steps = Math.max(1, Math.floor(len / spacingNm));
    const hasTrailingSample = len - steps * spacingNm >= spacingNm * 0.5;
    const sampleCount = steps + 1 + (hasTrailingSample ? 1 : 0);

    // Min same-side fence pitch to avoid crowding at bends/junctions
    const minSameSidePitch = Math.round(spacingNm * 0.8);

    for (const side of sides) {
      for (let i = 0; i < sampleCount; i++) {
        if (placedVias.length >= MAX_FENCE_VIAS) {
          cappedReason = `Reached cap of ${MAX_FENCE_VIAS} placed fence vias`;
          break outer;
        }
        if (candidatesChecked >= MAX_FENCE_CANDIDATES) {
          cappedReason = `Reached cap of ${MAX_FENCE_CANDIDATES} candidate via positions`;
          break outer;
        }
        candidatesChecked++;

        const s = i <= steps ? i * spacingNm : len;
        const vx = Math.round(seg.a[0] + ux * s + side * nx * perpDist);
        const vy = Math.round(seg.a[1] + uy * s + side * ny * perpDist);
        const pos: PtNm = [vx, vy];

        // Check pitch against previously placed fence vias on the same side
        let tooClosePitch = false;
        for (const prev of placedVias) {
          if (prev.side === side && distPt(pos, prev.pos) < minSameSidePitch) {
            tooClosePitch = true;
            break;
          }
        }
        if (tooClosePitch) {
          rejectedByReason.pitch!++;
          continue;
        }

        const cand: ViaObstacleCandidate = {
          pos,
          drill_nm: drillNm,
          outer_dia_nm: odNm,
          net: gndNet,
          start_layer: span[0],
          end_layer: span[1],
          kind,
        };
        const clr = checkViaClearance(board, cand, placedVias);
        if (!clr.ok) {
          const r = clr.reason ?? "via";
          rejectedByReason[r] = (rejectedByReason[r] ?? 0) + 1;
          continue;
        }

        placedVias.push({ ...cand, side });
        lines.push(
          formatViaCmd({
            pos,
            net: gndNet,
            drillNm,
            odNm,
            span,
            kind,
          }),
        );
      }
    }
  }

  const rejParts = Object.entries(rejectedByReason)
    .filter(([, count]) => count > 0)
    .map(([k, v]) => `${k}=${v}`);

  const notes = [
    `RF CPWG via fence on '${rfNet}' (${rfTracks.length} track segments): placed ${placedVias.length} '${gndNet}' vias (spacing=${fmtMm(spacingNm)}mm, offset=${fmtMm(offsetNm)}mm, drill=${fmtMm(drillNm)}mm, od=${fmtMm(odNm)}mm, span=(${span[0]},${span[1]}))`,
  ];
  if (cappedReason) {
    notes.push(cappedReason);
  }
  if (rejParts.length > 0) {
    notes.push(`Filtered candidate positions: ${rejParts.join(", ")}`);
  }

  return {
    trc_delta: placedVias.length > 0 ? lines.join("\n") + "\n" : "",
    notes,
  };
}
