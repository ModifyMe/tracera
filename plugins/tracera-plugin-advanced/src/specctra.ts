import {
  activeLayers,
  assertNoControlChars,
  fmtMm,
  formatRouteCmd,
  formatViaCmd,
  keepoutCoversLayer,
  layerPhysPos,
  layerToKicadName,
  netClearanceNm,
  netTraceWidthNm,
  normalizeLayerName,
  quoteTrcStr,
  viaSpansLayer,
} from "./geom.ts";
import type {
  BoardIrV1,
  ComponentIr,
  ExportResult,
  LayerName,
  PadIr,
  PtNm,
  TransformResult,
  ViaKindName,
} from "./types.ts";

// ---------------------------------------------------------------------------
// Specctra DSN 2.0 Exporter (`export/generate`, format: "specctra-dsn")
// ---------------------------------------------------------------------------

/** Specctra resolution: 10 units per micrometer => 1 resolution unit = 100 nm. */
const DSN_UNIT_NM = 100;

function nmToDsn(nm: number): number {
  return Math.round(nm / DSN_UNIT_NM);
}

function escapeDsnQuoted(s: string): string {
  return s.replace(/[\r\n\0]/g, "").replace(/\\/g, "\\\\").replace(/"/g, '\\"');
}

function dsnIdent(s: string): string {
  const clean = s.replace(/[\r\n\0]/g, "");
  if (clean.length === 0 || /[^A-Za-z0-9_.\-:\[\]]/.test(clean)) {
    return `"${escapeDsnQuoted(clean)}"`;
  }
  return clean;
}

function dsnQuote(s: string): string {
  return `"${escapeDsnQuoted(s)}"`;
}

function sanitizeExportFilename(raw: unknown): string {
  let name = typeof raw === "string" && raw.trim() !== "" ? raw.trim() : "board.dsn";
  // Strip any directory separators or unsafe characters to satisfy resolve_plugin_export_path
  name = name
    .replace(/[\\/:*?"<>|\0]/g, "_")
    .replace(/\.{2,}/g, "_")
    .replace(/^\.+/, "");
  if (name === "" || name === "_") name = "board.dsn";
  if (!name.toLowerCase().endsWith(".dsn")) {
    name += ".dsn";
  }
  return name.slice(0, 128);
}

function viaPadstackName(
  startLayer: LayerName,
  endLayer: LayerName,
  odNm: number,
  drillNm: number,
  layerCount: number,
): string {
  const p1 = layerPhysPos(startLayer, layerCount) - 1;
  const p2 = layerPhysPos(endLayer, layerCount) - 1;
  const lo = Math.min(p1, p2);
  const hi = Math.max(p1, p2);
  const odUm = Math.round(odNm / 1_000);
  const drillUm = Math.round(drillNm / 1_000);
  return `Via[${lo}-${hi}]_${odUm}:${drillUm}_um`;
}

interface PadstackDef {
  id: string;
  lines: string[];
}

function rotatedPolyCoords(pts: PtNm[], rad: number): string {
  const cos = Math.cos(rad);
  const sin = Math.sin(rad);
  const rotated = pts.map(
    ([x, y]) => [Math.round(x * cos - y * sin), Math.round(x * sin + y * cos)] as PtNm,
  );
  rotated.push(rotated[0]!);
  return rotated.map(([x, y]) => `${x} ${y}`).join(" ");
}

function makePadPadstack(
  pad: PadIr,
  compSide: LayerName,
  layers: LayerName[],
): PadstackDef {
  const rawW = Math.max(1, nmToDsn(pad.size[0]));
  const rawH = Math.max(1, nmToDsn(pad.size[1]));
  const normMdeg = ((Math.round(pad.rot_mdeg) % 360_000) + 360_000) % 360_000;
  const isQuarterTurn = normMdeg === 90_000 || normMdeg === 270_000;
  const isAxisAligned = normMdeg === 0 || normMdeg === 180_000 || isQuarterTurn;
  const wU = isQuarterTurn ? rawH : rawW;
  const hU = isQuarterTurn ? rawW : rawH;
  const shapeTag =
    pad.shape === "circle"
      ? `C_${rawW}`
      : pad.shape === "obround"
        ? `O_${rawW}x${rawH}`
        : `R_${rawW}x${rawH}`;
  const layerTag =
    pad.hole_type === "pth"
      ? "TH"
      : pad.hole_type === "npth"
        ? "NPTH"
        : compSide === "bottom"
          ? "B"
          : "T";
  const rotTag =
    normMdeg === 0
      ? ""
      : normMdeg % 1000 === 0
        ? `_A${normMdeg / 1000}`
        : `_A${normMdeg}m`;
  const id = `Pad_${shapeTag}_${layerTag}${rotTag}`;

  const shapeLines: string[] = [];
  if (pad.hole_type === "npth") {
    // Emit NPTH drill shape on every copper layer so external routers never route through the hole.
    const d = Math.max(1, nmToDsn(pad.drill_nm || Math.min(pad.size[0], pad.size[1])));
    for (const l of layers) {
      shapeLines.push(`      (shape (circle ${layerToKicadName(l)} ${d}))`);
    }
  } else {
    const targetLayers: LayerName[] =
      pad.hole_type === "pth"
        ? layers
        : [compSide === "bottom" ? "bottom" : "top"];

    for (const l of targetLayers) {
      const kl = layerToKicadName(l);
      if (pad.shape === "circle" && rawW === rawH) {
        shapeLines.push(`      (shape (circle ${kl} ${rawW}))`);
      } else if (isAxisAligned) {
        if (pad.shape === "obround") {
          if (wU >= hU) {
            const halfSpan = Math.round((wU - hU) / 2);
            shapeLines.push(`      (shape (path ${kl} ${hU} ${-halfSpan} 0 ${halfSpan} 0))`);
          } else {
            const halfSpan = Math.round((hU - wU) / 2);
            shapeLines.push(`      (shape (path ${kl} ${wU} 0 ${-halfSpan} 0 ${halfSpan}))`);
          }
        } else {
          const hw = Math.round(wU / 2);
          const hh = Math.round(hU / 2);
          shapeLines.push(`      (shape (rect ${kl} ${-hw} ${-hh} ${hw} ${hh}))`);
        }
      } else {
        const rad = (normMdeg * Math.PI) / 180_000;
        const hw = rawW / 2;
        const hh = rawH / 2;
        let pts: PtNm[];
        if (pad.shape === "obround" || pad.shape === "circle") {
          pts = [];
          const segs = 8;
          if (rawW >= rawH) {
            const r = hh;
            const span = hw - r;
            for (let i = 0; i <= segs; i++) {
              const a = -Math.PI / 2 + (Math.PI * i) / segs;
              pts.push([span + r * Math.cos(a), r * Math.sin(a)]);
            }
            for (let i = 0; i <= segs; i++) {
              const a = Math.PI / 2 + (Math.PI * i) / segs;
              pts.push([-span + r * Math.cos(a), r * Math.sin(a)]);
            }
          } else {
            const r = hw;
            const span = hh - r;
            for (let i = 0; i <= segs; i++) {
              const a = (Math.PI * i) / segs;
              pts.push([r * Math.cos(a), span + r * Math.sin(a)]);
            }
            for (let i = 0; i <= segs; i++) {
              const a = Math.PI + (Math.PI * i) / segs;
              pts.push([r * Math.cos(a), -span + r * Math.sin(a)]);
            }
          }
        } else {
          pts = [
            [-hw, -hh],
            [hw, -hh],
            [hw, hh],
            [-hw, hh],
          ];
        }
        shapeLines.push(`      (shape (polygon ${kl} 0 ${rotatedPolyCoords(pts, rad)}))`);
      }
    }
  }

  return {
    id,
    lines: [
      `    (padstack ${dsnQuote(id)}`,
      ...shapeLines,
      "      (attach off)",
      "    )",
    ],
  };
}

function makeViaPadstack(
  name: string,
  startLayer: LayerName,
  endLayer: LayerName,
  odNm: number,
  layerCount: number,
): PadstackDef {
  const layers = activeLayers(layerCount).filter((l) =>
    viaSpansLayer(startLayer, endLayer, l, layerCount),
  );
  const odU = Math.max(1, nmToDsn(odNm));
  const shapeLines = layers.map(
    (l) => `      (shape (circle ${layerToKicadName(l)} ${odU}))`,
  );
  return {
    id: name,
    lines: [
      `    (padstack ${dsnQuote(name)}`,
      ...shapeLines,
      "      (attach off)",
      "    )",
    ],
  };
}

function componentImageSignature(comp: ComponentIr): string {
  const padSig = comp.pads
    .map(
      (p) =>
        `${p.id}:${p.pos[0]},${p.pos[1]}:${p.size[0]}x${p.size[1]}:${p.shape}:${p.hole_type}:${p.rot_mdeg}`,
    )
    .join("|");
  return `${comp.footprint_name}::${comp.side}::${padSig}`;
}

export function generateSpecctraDsnText(
  board: BoardIrV1,
  filename = "board.dsn",
): string {
  const outline = board.outline;
  if (!outline) {
    throw new Error("Board has no outline; cannot export Specctra .dsn");
  }
  const lc = outline.layer_count;
  const layers = activeLayers(lc);
  const rules = board.rules;

  const fullPlaneLayers = new Set<LayerName>();
  for (const pi of board.plane_intents ?? []) {
    if (pi.bounds === null) {
      fullPlaneLayers.add(pi.layer);
    }
  }

  const padstacks = new Map<string, PadstackDef>();

  // Register default via padstack
  const defViaPs = viaPadstackName(
    "top",
    "bottom",
    rules.min_via_od_nm,
    rules.min_via_drill_nm,
    lc,
  );
  padstacks.set(
    defViaPs,
    makeViaPadstack(defViaPs, "top", "bottom", rules.min_via_od_nm, lc),
  );

  // Register via padstacks from net classes and existing vias
  const extraViaNames = new Set<string>([defViaPs]);
  for (const net of board.nets) {
    const vd = net.class.via_drill_nm ?? rules.min_via_drill_nm;
    const vo = net.class.via_od_nm ?? rules.min_via_od_nm;
    const psName = viaPadstackName("top", "bottom", vo, vd, lc);
    if (!padstacks.has(psName)) {
      padstacks.set(psName, makeViaPadstack(psName, "top", "bottom", vo, lc));
      extraViaNames.add(psName);
    }
  }
  for (const v of board.vias) {
    const psName = viaPadstackName(v.start_layer, v.end_layer, v.outer_dia_nm, v.drill_nm, lc);
    if (!padstacks.has(psName)) {
      padstacks.set(psName, makeViaPadstack(psName, v.start_layer, v.end_layer, v.outer_dia_nm, lc));
      extraViaNames.add(psName);
    }
  }

  // Group components into deduplicated images (sorted deterministically)
  const sortedComps = [...board.components].sort((a, b) =>
    a.refdes < b.refdes ? -1 : a.refdes > b.refdes ? 1 : 0,
  );
  const sigToImageName = new Map<string, string>();
  const usedImageNames = new Set<string>();
  const imageComps = new Map<string, ComponentIr[]>();
  const imageTemplate = new Map<string, ComponentIr>();

  for (const comp of sortedComps) {
    const sig = componentImageSignature(comp);
    let imgName = sigToImageName.get(sig);
    if (!imgName) {
      let candidate = comp.footprint_name || comp.refdes;
      let suffix = 2;
      while (usedImageNames.has(candidate)) {
        candidate = `${comp.footprint_name || comp.refdes}_${suffix++}`;
      }
      imgName = candidate;
      usedImageNames.add(imgName);
      sigToImageName.set(sig, imgName);
      imageTemplate.set(imgName, comp);
      imageComps.set(imgName, []);
    }
    imageComps.get(imgName)!.push(comp);
  }

  // Register pad padstacks for all images
  for (const comp of imageTemplate.values()) {
    for (const pad of comp.pads) {
      const def = makePadPadstack(pad, comp.side, layers);
      if (!padstacks.has(def.id)) {
        padstacks.set(def.id, def);
      }
    }
  }

  const out: string[] = [];
  out.push(`(pcb ${dsnQuote(filename)}`);
  out.push("  (parser");
  out.push('    (string_quote ")');
  out.push("    (space_in_quoted_tokens on)");
  out.push('    (host_cad "Tracera")');
  out.push('    (host_version "2.0.0")');
  out.push("  )");
  out.push("  (resolution um 10)");
  out.push("  (unit um)");

  // --- Structure ---
  out.push("  (structure");
  layers.forEach((l, idx) => {
    const ltype = fullPlaneLayers.has(l) ? "power" : "signal";
    out.push(`    (layer ${layerToKicadName(l)}`);
    out.push(`      (type ${ltype})`);
    out.push(`      (property`);
    out.push(`        (index ${idx})`);
    out.push(`      )`);
    out.push("    )");
  });

  // Closed PCB outline boundary
  if (outline.outer.length >= 3) {
    const pts = [...outline.outer, outline.outer[0]!];
    const coords = pts.map(([x, y]) => `${nmToDsn(x)} ${nmToDsn(y)}`).join(" ");
    out.push("    (boundary");
    out.push(`      (path pcb 0 ${coords})`);
    out.push("    )");
  }

  // Cutouts as keepouts
  for (let i = 0; i < outline.cutouts.length; i++) {
    const cut = outline.cutouts[i]!;
    if (cut.length < 3) continue;
    const pts = [...cut, cut[0]!];
    const coords = pts.map(([x, y]) => `${nmToDsn(x)} ${nmToDsn(y)}`).join(" ");
    out.push(`    (keepout ${dsnQuote(`cutout_${i}`)}`);
    out.push(`      (polygon signal 0 ${coords})`);
    out.push("    )");
  }

  // Board keepouts
  for (const ko of board.keepouts ?? []) {
    if (!ko.block_copper && !ko.block_vias) continue;
    const maskedLayers = layers.filter((l) => keepoutCoversLayer(ko, l));
    if (maskedLayers.length === 0) continue;
    const koLayerTargets =
      maskedLayers.length === layers.length
        ? ["signal"]
        : maskedLayers.map((l) => layerToKicadName(l));
    const koKind = ko.block_copper ? "keepout" : "via_keepout";
    out.push(`    (${koKind} ${dsnQuote(ko.label || "keepout")}`);
    for (const kl of koLayerTargets) {
      if (ko.shape.kind === "rect") {
        const [x1, y1, x2, y2] = ko.shape.rect;
        out.push(
          `      (rect ${kl} ${nmToDsn(x1)} ${nmToDsn(y1)} ${nmToDsn(x2)} ${nmToDsn(y2)})`,
        );
      } else {
        const [cx, cy] = ko.shape.center;
        out.push(
          `      (circle ${kl} ${nmToDsn(ko.shape.radius_nm * 2)} ${nmToDsn(cx)} ${nmToDsn(cy)})`,
        );
      }
    }
    out.push("    )");
  }

  const sortedViaNames = [...extraViaNames].sort();
  out.push(`    (via ${sortedViaNames.map(dsnQuote).join(" ")})`);

  const wRule = nmToDsn(rules.min_trace_nm);
  const cRule = nmToDsn(rules.min_clearance_nm);
  out.push("    (rule");
  out.push(`      (width ${wRule})`);
  out.push(`      (clearance ${cRule})`);
  out.push(`      (clearance ${cRule} (type default_smd))`);
  out.push(`      (clearance ${cRule} (type smd_smd))`);
  out.push("    )");
  out.push("  )");

  // --- Placement ---
  out.push("  (placement");
  const sortedImageNames = [...imageComps.keys()].sort();
  for (const imgName of sortedImageNames) {
    out.push(`    (component ${dsnQuote(imgName)}`);
    for (const comp of imageComps.get(imgName)!) {
      const sideStr = comp.side === "bottom" ? "back" : "front";
      const rotDeg = Math.round(comp.rot_mdeg / 1000);
      out.push(
        `      (place ${dsnIdent(comp.refdes)} ${nmToDsn(comp.pos[0])} ${nmToDsn(comp.pos[1])} ${sideStr} ${rotDeg})`,
      );
    }
    out.push("    )");
  }
  out.push("  )");

  // --- Library ---
  out.push("  (library");
  for (const imgName of sortedImageNames) {
    const comp = imageTemplate.get(imgName)!;
    out.push(`    (image ${dsnQuote(imgName)}`);
    const [bx1, by1, bx2, by2] = comp.body;
    out.push(
      `      (outline (path signal 1500 ${nmToDsn(bx1)} ${nmToDsn(by1)} ${nmToDsn(bx2)} ${nmToDsn(by1)} ${nmToDsn(bx2)} ${nmToDsn(by2)} ${nmToDsn(bx1)} ${nmToDsn(by2)} ${nmToDsn(bx1)} ${nmToDsn(by1)}))`,
    );
    const sortedPads = [...comp.pads].sort((a, b) =>
      a.id < b.id ? -1 : a.id > b.id ? 1 : 0,
    );
    for (const pad of sortedPads) {
      const psDef = makePadPadstack(pad, comp.side, layers);
      out.push(
        `      (pin ${dsnQuote(psDef.id)} ${dsnIdent(pad.id)} ${nmToDsn(pad.pos[0])} ${nmToDsn(pad.pos[1])})`,
      );
    }
    out.push("    )");
  }
  const sortedPadstackIds = [...padstacks.keys()].sort();
  for (const psId of sortedPadstackIds) {
    out.push(...padstacks.get(psId)!.lines);
  }
  out.push("  )");

  // --- Network ---
  out.push("  (network");
  const sortedNets = [...board.nets].sort((a, b) =>
    a.name < b.name ? -1 : a.name > b.name ? 1 : 0,
  );

  interface WireClassBucket {
    key: string;
    widthNm: number;
    clearanceNm: number;
    viaPs: string;
    nets: string[];
  }
  const classBuckets = new Map<string, WireClassBucket>();

  for (const net of sortedNets) {
    const pins = [...net.pads]
      .sort((a, b) =>
        a.refdes !== b.refdes
          ? a.refdes < b.refdes
            ? -1
            : 1
          : a.pad_id < b.pad_id
            ? -1
            : a.pad_id > b.pad_id
              ? 1
              : 0,
      )
      .map((p) => dsnIdent(`${p.refdes}-${p.pad_id}`));
    out.push(`    (net ${dsnQuote(net.name)}`);
    if (pins.length > 0) {
      out.push(`      (pins ${pins.join(" ")})`);
    }
    out.push("    )");

    const wNm = netTraceWidthNm(board, net.name);
    const cNm = netClearanceNm(board, net.name);
    const vd = net.class.via_drill_nm ?? rules.min_via_drill_nm;
    const vo = net.class.via_od_nm ?? rules.min_via_od_nm;
    const viaPs = viaPadstackName("top", "bottom", vo, vd, lc);
    const key = `${wNm}:${cNm}:${viaPs}`;
    let bucket = classBuckets.get(key);
    if (!bucket) {
      bucket = { key, widthNm: wNm, clearanceNm: cNm, viaPs, nets: [] };
      classBuckets.set(key, bucket);
    }
    bucket.nets.push(net.name);
  }

  const sortedBuckets = [...classBuckets.values()].sort((a, b) =>
    a.key < b.key ? -1 : a.key > b.key ? 1 : 0,
  );
  sortedBuckets.forEach((b, idx) => {
    const className = idx === 0 ? "kicad_default" : `class_${idx}`;
    out.push(
      `    (class ${dsnQuote(className)} ${b.nets.map(dsnQuote).join(" ")}`,
    );
    out.push("      (circuit");
    out.push(`        (use_via ${dsnQuote(b.viaPs)})`);
    out.push("      )");
    out.push("      (rule");
    out.push(`        (width ${nmToDsn(b.widthNm)})`);
    out.push(`        (clearance ${nmToDsn(b.clearanceNm)})`);
    out.push("      )");
    out.push("    )");
  });
  out.push("  )");

  // --- Wiring (existing tracks & vias) ---
  out.push("  (wiring");
  const sortedTracks = [...board.tracks].sort((a, b) => {
    if (a.net !== b.net) return a.net < b.net ? -1 : 1;
    if (a.layer !== b.layer) return a.layer < b.layer ? -1 : 1;
    if (a.a[0] !== b.a[0]) return a.a[0] - b.a[0];
    if (a.a[1] !== b.a[1]) return a.a[1] - b.a[1];
    if (a.b[0] !== b.b[0]) return a.b[0] - b.b[0];
    return a.b[1] - b.b[1];
  });
  for (const t of sortedTracks) {
    out.push("    (wire");
    out.push(
      `      (path ${layerToKicadName(t.layer)} ${nmToDsn(t.width_nm)} ${nmToDsn(t.a[0])} ${nmToDsn(t.a[1])} ${nmToDsn(t.b[0])} ${nmToDsn(t.b[1])})`,
    );
    out.push(`      (net ${dsnQuote(t.net)})`);
    out.push(`      (type ${t.locked ? "protect" : "route"})`);
    out.push("    )");
  }

  const sortedVias = [...board.vias].sort((a, b) => {
    if (a.net !== b.net) return a.net < b.net ? -1 : 1;
    if (a.pos[0] !== b.pos[0]) return a.pos[0] - b.pos[0];
    return a.pos[1] - b.pos[1];
  });
  for (const v of sortedVias) {
    const psName = viaPadstackName(v.start_layer, v.end_layer, v.outer_dia_nm, v.drill_nm, lc);
    out.push(
      `    (via ${dsnQuote(psName)} ${nmToDsn(v.pos[0])} ${nmToDsn(v.pos[1])} (net ${dsnQuote(v.net)}) (type ${v.locked ? "protect" : "route"}))`,
    );
  }
  out.push("  )");
  out.push(")");

  return out.join("\n") + "\n";
}

export function exportSpecctraDsn(
  board: BoardIrV1,
  options?: Record<string, unknown>,
): ExportResult {
  const filename = sanitizeExportFilename(options?.filename ?? options?.name);
  const dsnText = generateSpecctraDsnText(board, filename);
  const b64 = Buffer.from(dsnText, "utf8").toString("base64");
  return {
    files: [
      {
        rel_path: filename,
        content_b64: b64,
        mime: "text/plain",
      },
    ],
  };
}

// ---------------------------------------------------------------------------
// FreeRouting `.ses` S-Expression Parser & Importer (`op: "freerouting_import"`)
// ---------------------------------------------------------------------------

type SExpr = string | SExpr[];

function parseSExpressions(input: string): SExpr[] {
  const len = input.length;
  let pos = 0;

  const skipWs = () => {
    while (pos < len) {
      const ch = input[pos]!;
      if (ch === " " || ch === "\t" || ch === "\r" || ch === "\n") {
        pos++;
      } else if (ch === ";") {
        // Specctra uses ';' (not '#') for line comments so unquoted nets like #RESET parse cleanly.
        while (pos < len && input[pos] !== "\n") pos++;
      } else {
        break;
      }
    }
  };

  const parseAtom = (): string => {
    const ch = input[pos]!;
    if (ch === '"') {
      pos++;
      let out = "";
      while (pos < len) {
        const c = input[pos]!;
        if (c === "\\") {
          pos++;
          if (pos >= len) {
            throw new Error("Unterminated escape sequence in Specctra .ses");
          }
          out += input[pos]!;
          pos++;
          continue;
        }
        if (c === '"') {
          pos++;
          return out;
        }
        out += c;
        pos++;
      }
      throw new Error("Unterminated quoted string in Specctra .ses");
    }
    const start = pos;
    while (pos < len) {
      const c = input[pos]!;
      if (
        c === " " ||
        c === "\t" ||
        c === "\r" ||
        c === "\n" ||
        c === "(" ||
        c === ")" ||
        c === ";"
      ) {
        break;
      }
      pos++;
    }
    return input.slice(start, pos);
  };

  const MAX_SEXPR_DEPTH = 2048;
  const roots: SExpr[] = [];
  const stack: SExpr[][] = [];
  while (true) {
    skipWs();
    if (pos >= len) break;
    const ch = input[pos]!;
    if (ch === "(") {
      pos++;
      if (stack.length >= MAX_SEXPR_DEPTH) {
        throw new Error(`Specctra .ses nesting depth exceeds maximum (${MAX_SEXPR_DEPTH})`);
      }
      stack.push([]);
    } else if (ch === ")") {
      pos++;
      const finished = stack.pop();
      if (!finished) {
        throw new Error("Unexpected ')' in Specctra .ses");
      }
      if (stack.length > 0) {
        stack[stack.length - 1]!.push(finished);
      } else {
        roots.push(finished);
      }
    } else {
      const atom = parseAtom();
      if (stack.length > 0) {
        stack[stack.length - 1]!.push(atom);
      } else {
        roots.push(atom);
      }
    }
  }
  if (stack.length > 0) {
    throw new Error("Unclosed '(' in Specctra .ses");
  }
  return roots;
}

function isList(x: SExpr | undefined): x is SExpr[] {
  return Array.isArray(x);
}

function listTag(x: SExpr | undefined): string | null {
  if (!Array.isArray(x) || x.length === 0 || typeof x[0] !== "string") return null;
  return x[0].toLowerCase();
}

function findSublist(list: SExpr[], tag: string): SExpr[] | undefined {
  const lower = tag.toLowerCase();
  for (let i = 1; i < list.length; i++) {
    const item = list[i];
    if (listTag(item) === lower) {
      return item as SExpr[];
    }
  }
  return undefined;
}

function findAllSublists(list: SExpr[], tag: string): SExpr[][] {
  const lower = tag.toLowerCase();
  const res: SExpr[][] = [];
  for (let i = 1; i < list.length; i++) {
    const item = list[i];
    if (listTag(item) === lower) {
      res.push(item as SExpr[]);
    }
  }
  return res;
}

function unitToNm(unitRaw: string): number {
  switch (unitRaw.toLowerCase()) {
    case "nm":
      return 1;
    case "um":
      return 1_000;
    case "mm":
      return 1_000_000;
    case "mil":
      return 25_400;
    case "inch":
    case "in":
      return 25_400_000;
    default:
      throw new Error(`Unsupported Specctra .ses resolution unit '${unitRaw}'`);
  }
}

const MAX_SES_COORD_NM = 10_000_000_000;
const MIN_SES_VIA_OD_NM = 150_000;
const MAX_SES_VIA_OD_NM = 50_000_000;
const MAX_SES_SEGMENTS = 10_000;
const MAX_SES_POINTS_PER_WIRE = 4_000;
const STRICT_DECIMAL_RE = /^[+-]?(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?$/;

function parseStrictDecimal(raw: string): number {
  if (!STRICT_DECIMAL_RE.test(raw)) {
    return Number.NaN;
  }
  return Number(raw);
}

function checkedSesNm(rawNm: number, label: string, positiveOnly = false): number {
  const n = Math.round(rawNm);
  if (
    !Number.isFinite(rawNm) ||
    !Number.isFinite(n) ||
    n < -MAX_SES_COORD_NM ||
    n > MAX_SES_COORD_NM ||
    (positiveOnly && n <= 0)
  ) {
    throw new Error(
      `Specctra .ses ${label} out of valid nanometer range (${positiveOnly ? `1..${MAX_SES_COORD_NM}` : `-${MAX_SES_COORD_NM}..${MAX_SES_COORD_NM}`}): ${rawNm}`,
    );
  }
  return n;
}

function extractResolutionNmPerUnit(node: SExpr[]): number | null {
  const resNode = findSublist(node, "resolution");
  if (resNode && resNode.length >= 3 && typeof resNode[1] === "string" && typeof resNode[2] === "string") {
    const baseNm = unitToNm(resNode[1]);
    const div = parseStrictDecimal(resNode[2]);
    if (!Number.isFinite(div) || div <= 0) {
      throw new Error(`Invalid Specctra .ses resolution divisor '${resNode[2]}'`);
    }
    const res = baseNm / div;
    if (!Number.isFinite(res) || res <= 0 || res > 1e9) {
      throw new Error(
        `Invalid Specctra .ses resolution nm/unit (${res}) from '${resNode[1]} ${resNode[2]}'`,
      );
    }
    return res;
  }
  const unitNode = findSublist(node, "unit");
  if (unitNode && unitNode.length >= 2 && typeof unitNode[1] === "string") {
    const res = unitToNm(unitNode[1]);
    if (!Number.isFinite(res) || res <= 0 || res > 1e9) {
      throw new Error(`Invalid Specctra .ses resolution nm/unit (${res}) from unit '${unitNode[1]}'`);
    }
    return res;
  }
  return null;
}

interface ParsedViaPadstack {
  odNm: number;
  drillNm: number;
  span: [LayerName, LayerName];
  kind: ViaKindName;
}

function parseViaSpecFromName(
  name: string,
  layerCount: number,
  defaultDrillNm: number,
  defaultOdNm: number,
): { odNm?: number; drillNm?: number; span?: [LayerName, LayerName] } {
  // Common KiCad/FreeRouting pattern: Via[0-1]_600:300_um or Via[0-3]_450:200_um
  const m = /Via(?:\[(\d+)-(\d+)\])?[_ ](\d+(?:\.\d+)?):(\d+(?:\.\d+)?)(?:_(um|mm|mil|nm))?/i.exec(
    name,
  );
  if (!m) {
    return {};
  }
  const unitMult = m[5] ? unitToNm(m[5]) : 1_000; // default um
  const odVal = Number(m[3]);
  const drillVal = Number(m[4]);
  if (!Number.isFinite(odVal) || !Number.isFinite(drillVal)) {
    throw new Error(`Specctra .ses via padstack '${name}' has non-finite dimensions`);
  }
  const odNm =
    odVal > 0 ? checkedSesNm(odVal * unitMult, `via padstack '${name}' outer diameter`, true) : defaultOdNm;
  const drillNm =
    drillVal > 0 ? checkedSesNm(drillVal * unitMult, `via padstack '${name}' drill`, true) : defaultDrillNm;
  let span: [LayerName, LayerName] | undefined;
  if (m[1] !== undefined && m[2] !== undefined) {
    const layers = activeLayers(layerCount);
    const i1 = Number(m[1]);
    const i2 = Number(m[2]);
    if (i1 >= 0 && i1 < layers.length && i2 >= 0 && i2 < layers.length && i1 !== i2) {
      span = [layers[Math.min(i1, i2)]!, layers[Math.max(i1, i2)]!];
    }
  }
  return { odNm, drillNm, span };
}

function inferKindFromSpan(span: [LayerName, LayerName], layerCount: number): ViaKindName {
  const [a, b] = span;
  if ((a === "top" && b === "bottom") || (a === "bottom" && b === "top")) {
    return "through";
  }
  if (a === "top" || a === "bottom" || b === "top" || b === "bottom") {
    return "blind";
  }
  return layerCount >= 4 ? "buried" : "through";
}

function parseLibraryOutPadstacks(
  routesNode: SExpr[],
  nmPerUnit: number,
  board: BoardIrV1,
): Map<string, ParsedViaPadstack> {
  const map = new Map<string, ParsedViaPadstack>();
  const lc = board.outline?.layer_count ?? 2;
  const rules = board.rules;
  const libOut = findSublist(routesNode, "library_out");
  if (!libOut) return map;

  for (const psNode of findAllSublists(libOut, "padstack")) {
    if (psNode.length < 2 || typeof psNode[1] !== "string") continue;
    const psName = psNode[1];
    const shapeNodes = findAllSublists(psNode, "shape");
    const layersFound: LayerName[] = [];
    let maxDiaNm = 0;

    for (const sh of shapeNodes) {
      if (sh.length < 2 || !isList(sh[1])) continue;
      const geom = sh[1];
      const gTag = listTag(geom);
      if (gTag === "circle" && geom.length >= 3 && typeof geom[1] === "string" && typeof geom[2] === "string") {
        const l = normalizeLayerName(geom[1]);
        if (l && !layersFound.includes(l)) layersFound.push(l);
        const dia = parseStrictDecimal(geom[2]);
        if (!Number.isFinite(dia) || dia <= 0) {
          throw new Error(`Invalid Specctra .ses padstack '${psName}' circle diameter '${geom[2]}'`);
        }
        maxDiaNm = Math.max(
          maxDiaNm,
          checkedSesNm(dia * nmPerUnit, `padstack '${psName}' circle diameter`, true),
        );
      } else if (
        gTag === "rect" &&
        geom.length >= 6 &&
        typeof geom[1] === "string"
      ) {
        const l = normalizeLayerName(geom[1]);
        if (l && !layersFound.includes(l)) layersFound.push(l);
        const x1 = typeof geom[2] === "string" ? parseStrictDecimal(geom[2]) : Number.NaN;
        const y1 = typeof geom[3] === "string" ? parseStrictDecimal(geom[3]) : Number.NaN;
        const x2 = typeof geom[4] === "string" ? parseStrictDecimal(geom[4]) : Number.NaN;
        const y2 = typeof geom[5] === "string" ? parseStrictDecimal(geom[5]) : Number.NaN;
        if (![x1, y1, x2, y2].every(Number.isFinite)) {
          throw new Error(`Invalid Specctra .ses padstack '${psName}' rect coordinates`);
        }
        const d = Math.max(Math.abs(x2 - x1), Math.abs(y2 - y1));
        if (d > 0) {
          maxDiaNm = Math.max(
            maxDiaNm,
            checkedSesNm(d * nmPerUnit, `padstack '${psName}' rect size`, true),
          );
        }
      }
    }

    const fromName = parseViaSpecFromName(
      psName,
      lc,
      rules.min_via_drill_nm,
      rules.min_via_od_nm,
    );

    let span: [LayerName, LayerName] = ["top", "bottom"];
    if (layersFound.length >= 2) {
      const sortedL = [...layersFound].sort(
        (a, b) => layerPhysPos(a, lc) - layerPhysPos(b, lc),
      );
      span = [sortedL[0]!, sortedL[sortedL.length - 1]!];
    } else if (fromName.span) {
      span = fromName.span;
    }

    const odNm = maxDiaNm > 0 ? maxDiaNm : (fromName.odNm ?? rules.min_via_od_nm);
    let drillNm = fromName.drillNm ?? rules.min_via_drill_nm;
    if (drillNm >= odNm) {
      drillNm = Math.max(50_000, odNm - 50_000);
    }
    const kind = inferKindFromSpan(span, lc);
    map.set(psName, { odNm, drillNm, span, kind });
  }
  return map;
}

export function applyFreeroutingImport(
  board: BoardIrV1,
  rawParams: Record<string, unknown>,
): TransformResult {
  const sesRaw = typeof rawParams.ses === "string" ? rawParams.ses : "";
  if (sesRaw.trim() === "") {
    throw new Error("freerouting_import requires non-empty string param 'ses'");
  }
  const lock = typeof rawParams.lock === "boolean" ? rawParams.lock : true;
  const replace = typeof rawParams.replace === "boolean" ? rawParams.replace : false;

  const roots = parseSExpressions(sesRaw);
  const sessionNode = roots.find((r) => listTag(r) === "session") as SExpr[] | undefined;
  if (!sessionNode) {
    throw new Error("Specctra .ses missing top-level '(session ...)' form");
  }
  const routesNode = findSublist(sessionNode, "routes");
  if (!routesNode) {
    throw new Error("Specctra .ses missing '(routes ...)' section");
  }
  const networkOut = findSublist(routesNode, "network_out");
  if (!networkOut) {
    throw new Error("Specctra .ses missing '(network_out ...)' inside '(routes ...)'");
  }

  const placementNode = findSublist(sessionNode, "placement");
  const nmPerUnit =
    extractResolutionNmPerUnit(routesNode) ??
    (placementNode ? extractResolutionNmPerUnit(placementNode) : null) ??
    extractResolutionNmPerUnit(sessionNode) ??
    DSN_UNIT_NM;

  const lc = board.outline?.layer_count ?? 2;
  const active = activeLayers(lc);
  const rules = board.rules;
  const padstacks = parseLibraryOutPadstacks(routesNode, nmPerUnit, board);

  const netNodes = findAllSublists(networkOut, "net");
  interface ImportedNet {
    name: string;
    wires: { layer: LayerName; widthNm: number; pts: PtNm[] }[];
    vias: {
      pos: PtNm;
      drillNm: number;
      odNm: number;
      span: [LayerName, LayerName];
      kind: ViaKindName;
    }[];
  }

  const importedByNet = new Map<string, ImportedNet>();
  const getNetBucket = (name: string): ImportedNet => {
    let b = importedByNet.get(name);
    if (!b) {
      b = { name, wires: [], vias: [] };
      importedByNet.set(name, b);
    }
    return b;
  };

  let skippedUnknownLayers = 0;
  let totalParsedSegments = 0;

  for (const netNode of netNodes) {
    if (netNode.length < 2 || typeof netNode[1] !== "string") continue;
    const netName = netNode[1];
    if (netName.length === 0) {
      throw new Error("Invalid Specctra .ses net name: must not be empty");
    }
    assertNoControlChars(netName, "Specctra .ses net name");
    const bucket = getNetBucket(netName);

    for (let i = 2; i < netNode.length; i++) {
      const child = netNode[i];
      const tag = listTag(child);
      if (tag === "wire" && isList(child)) {
        const pathNodes: SExpr[][] = [];
        for (let p = 1; p < child.length; p++) {
          const sub = child[p];
          const pTag = listTag(sub);
          if ((pTag === "path" || pTag === "polyline_path") && isList(sub)) {
            pathNodes.push(sub);
          }
        }
        for (const pathNode of pathNodes) {
          if (pathNode.length < 7) continue;
          if (typeof pathNode[1] !== "string" || typeof pathNode[2] !== "string") continue;
          const rawPtCount = Math.floor((pathNode.length - 3) / 2);
          if (rawPtCount > MAX_SES_POINTS_PER_WIRE) {
            throw new Error(
              `Specctra .ses wire on net '${netName}' exceeds maximum points per wire (${MAX_SES_POINTS_PER_WIRE})`,
            );
          }
          const layer = normalizeLayerName(pathNode[1]);
          if (!layer || !active.includes(layer)) {
            skippedUnknownLayers++;
            continue;
          }
          const widthRaw = parseStrictDecimal(pathNode[2]);
          if (!Number.isFinite(widthRaw) || widthRaw <= 0) {
            throw new Error(`Invalid Specctra .ses wire width '${pathNode[2]}' on net '${netName}'`);
          }
          const rawWidthNm = checkedSesNm(widthRaw * nmPerUnit, `wire width on net '${netName}'`, true);
          const widthNm = Math.max(rules.min_trace_nm, rawWidthNm);

          const pts: PtNm[] = [];
          for (let k = 3; k + 1 < pathNode.length; k += 2) {
            const xs = pathNode[k];
            const ys = pathNode[k + 1];
            if (typeof xs !== "string" || typeof ys !== "string") continue;
            const xNum = parseStrictDecimal(xs);
            const yNum = parseStrictDecimal(ys);
            if (!Number.isFinite(xNum) || !Number.isFinite(yNum)) {
              throw new Error(
                `Invalid Specctra .ses wire coordinate (${xs}, ${ys}) on net '${netName}'`,
              );
            }
            const pt: PtNm = [
              checkedSesNm(xNum * nmPerUnit, `wire X coordinate on net '${netName}'`),
              checkedSesNm(yNum * nmPerUnit, `wire Y coordinate on net '${netName}'`),
            ];
            const prev = pts[pts.length - 1];
            if (!prev || prev[0] !== pt[0] || prev[1] !== pt[1]) {
              pts.push(pt);
            }
          }
          if (pts.length >= 2) {
            totalParsedSegments += pts.length - 1;
            if (totalParsedSegments > MAX_SES_SEGMENTS) {
              throw new Error(
                `Specctra .ses total segments exceeds maximum (${MAX_SES_SEGMENTS})`,
              );
            }
            bucket.wires.push({ layer, widthNm, pts });
          }
        }
      } else if (tag === "via" && isList(child)) {
        if (
          child.length < 4 ||
          typeof child[1] !== "string" ||
          typeof child[2] !== "string" ||
          typeof child[3] !== "string"
        ) {
          continue;
        }
        const psName = child[1];
        const xNum = parseStrictDecimal(child[2]);
        const yNum = parseStrictDecimal(child[3]);
        if (!Number.isFinite(xNum) || !Number.isFinite(yNum)) {
          throw new Error(
            `Invalid Specctra .ses via coordinate (${child[2]}, ${child[3]}) on net '${netName}'`,
          );
        }
        const pos: PtNm = [
          checkedSesNm(xNum * nmPerUnit, `via X coordinate on net '${netName}'`),
          checkedSesNm(yNum * nmPerUnit, `via Y coordinate on net '${netName}'`),
        ];

        const ps = padstacks.get(psName);
        let drillNm: number;
        let odNm: number;
        let span: [LayerName, LayerName];
        let kind: ViaKindName;
        if (ps) {
          drillNm = ps.drillNm;
          odNm = ps.odNm;
          span = ps.span;
          kind = ps.kind;
        } else {
          const parsed = parseViaSpecFromName(
            psName,
            lc,
            rules.min_via_drill_nm,
            rules.min_via_od_nm,
          );
          odNm = parsed.odNm ?? rules.min_via_od_nm;
          drillNm = parsed.drillNm ?? rules.min_via_drill_nm;
          span = parsed.span ?? ["top", "bottom"];
          kind = inferKindFromSpan(span, lc);
        }
        odNm = checkedSesNm(odNm, `via outer diameter on net '${netName}'`, true);
        if (odNm < MIN_SES_VIA_OD_NM || odNm > MAX_SES_VIA_OD_NM) {
          throw new Error(
            `Specctra .ses via outer diameter on net '${netName}' out of valid range (${MIN_SES_VIA_OD_NM}..${MAX_SES_VIA_OD_NM} nm): ${odNm}`,
          );
        }
        drillNm = checkedSesNm(drillNm, `via drill diameter on net '${netName}'`, true);
        drillNm = Math.min(drillNm, Math.max(50_000, odNm - 50_000));
        bucket.vias.push({ pos, drillNm, odNm, span, kind });
      }
    }
  }

  const sortedNetNames = [...importedByNet.keys()].sort();
  const lines: string[] = [
    `# freerouting_import nets=${sortedNetNames.length} res_nm_per_unit=${nmPerUnit}`,
  ];
  let totalWires = 0;
  let totalSegments = 0;
  let totalVias = 0;

  for (const netName of sortedNetNames) {
    const b = importedByNet.get(netName)!;
    if (b.wires.length === 0 && b.vias.length === 0) continue;
    if (replace) {
      lines.push(`unroute(${quoteTrcStr(netName)}, include_locked=false)`);
    }
    for (const w of b.wires) {
      lines.push(
        formatRouteCmd({
          net: netName,
          layer: w.layer,
          widthNm: w.widthNm,
          pts: w.pts,
          lock,
        }),
      );
      totalWires++;
      totalSegments += w.pts.length - 1;
    }
    for (const v of b.vias) {
      lines.push(
        formatViaCmd({
          pos: v.pos,
          net: netName,
          drillNm: v.drillNm,
          odNm: v.odNm,
          span: v.span,
          kind: v.kind,
        }),
      );
      totalVias++;
    }
  }

  const notes = [
    `FreeRouting .ses import: ${sortedNetNames.length} nets, ${totalWires} wires (${totalSegments} segments), ${totalVias} vias`,
  ];
  if (skippedUnknownLayers > 0) {
    notes.push(`Skipped ${skippedUnknownLayers} wires on inactive/unknown layers`);
  }

  return {
    trc_delta: totalWires > 0 || totalVias > 0 ? lines.join("\n") + "\n" : "",
    notes,
  };
}
