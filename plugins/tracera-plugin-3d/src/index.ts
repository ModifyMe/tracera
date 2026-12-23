/**
 * Official First-Party Tracera Tier 2 Plugin: `tracera-plugin-3d`
 *
 * Protocol: JSON-RPC 2.0 single-line NDJSON over stdio (`jsonrpc-2.0-stdio`).
 * Supports:
 *   - `--manifest` CLI flag
 *   - `plugin/info`
 *   - `model3d/resolve_batch`
 *   - `export/generate` (`gltf-detailed` -> `board_detailed.gltf`, `step-detailed` -> `board_detailed.step`, `3d-html` -> `board_3d.html`)
 */

import {
  ALL_ARCHETYPES,
  classifyPart,
  isPhysicalComponent,
} from "./classify.ts";
import {
  exportGltfDetailed,
  GltfExportOptions,
  PBR_MATERIALS,
} from "./gltf_detailed.ts";
import {
  BoardIrV1,
  ComponentIr,
  COPPER_THICKNESS_NM,
  isBottomSide,
  PadIr,
} from "./ir.ts";
import { exportStepDetailed, StepExportOptions } from "./step_detailed.ts";
import { exportDetailed3dHtml, Html3dExportOptions } from "./viewer_html.ts";

export const PLUGIN_MANIFEST = {
  schema_version: 1,
  name: "3d",
  version: "1.0.0",
  description:
    "Official Tracera 3D exporter: glTF 2.0 (12 PBR materials, 9 closed-solid procedural archetypes) with real manufacturer model import (VRML97 .wrl, STL, OBJ+MTL, STEP envelope + passthrough; sandboxed KiCad model paths), STEP AP214 mechanical assembly, and offline WebGL 3D HTML viewer",
  protocol: "jsonrpc-2.0-stdio",
  command: ["bun", "run", "src/index.ts"],
  capabilities: ["export", "model3d"],
  export_formats: ["gltf-detailed", "gltf-detailed-parts", "step-detailed", "3d-html"],
  timeout_ms: 10000,
  persistent: true,
  permissions: {
    network: false,
    offline_cache: true,
  },
} as const;

export interface JsonRpcRequest {
  jsonrpc: "2.0";
  id?: string | number | null;
  method: string;
  params?: Record<string, unknown>;
}

export interface JsonRpcSuccess {
  jsonrpc: "2.0";
  id: string | number | null;
  result: unknown;
}

export interface JsonRpcError {
  jsonrpc: "2.0";
  id: string | number | null;
  error: {
    code: number;
    message: string;
  };
}

export type JsonRpcResponse = JsonRpcSuccess | JsonRpcError;

export interface Model3dQueryInput {
  key: string;
  footprint: string;
  mpn?: string | null;
  lcsc?: string | null;
  body_w_nm: number;
  body_h_nm: number;
  refdes?: string;
  value?: string;
  side?: string;
  mount_type?: string;
  height_nm?: number | null;
  pads?: PadIr[];
}

export interface Model3dResolvedEntry {
  archetype: string;
  height_nm: number;
  z_min_nm: number;
  z_max_nm: number;
  has_tht_tail: boolean;
  tht_tail_nm: number;
  gltf_mesh_b64: null;
}

export interface Model3dBatchResult {
  models: Record<string, Model3dResolvedEntry>;
  summary: {
    component_count: number;
    board_thickness_nm: number;
    max_top_height_nm: number;
    max_bottom_height_nm: number;
    z_min_nm: number;
    z_max_nm: number;
    total_z_envelope_nm: number;
    archetypes_used: Record<string, number>;
  };
}

function makeError(
  id: string | number | null,
  code: number,
  message: string,
): JsonRpcError {
  return {
    jsonrpc: "2.0",
    id,
    error: { code, message },
  };
}

function extractBoardIr(params: Record<string, unknown>): BoardIrV1 | null {
  const candidate = (params.board ?? params.state ?? params.ir ?? params) as
    | BoardIrV1
    | undefined;
  if (candidate && typeof candidate === "object" && "outline" in candidate) {
    return candidate;
  }
  return null;
}

const MAX_BOARD_THICKNESS_NM = 100_000_000;
const MAX_COMPONENT_HEIGHT_NM = 500_000_000;

function validateBoardThicknessNm(val: unknown): number {
  if (typeof val !== "number" || !Number.isFinite(val) || val <= 0 || val > MAX_BOARD_THICKNESS_NM) {
    throw new Error(
      `model3d/resolve_batch 'board_thickness_nm' must be a finite number in (0, ${MAX_BOARD_THICKNESS_NM}]`,
    );
  }
  return Math.max(100_000, Math.round(val));
}

function validateComponentHeightNm(val: unknown, key: string): number | null {
  if (val === undefined || val === null) return null;
  if (typeof val !== "number" || !Number.isFinite(val) || val < 0 || val > MAX_COMPONENT_HEIGHT_NM) {
    throw new Error(
      `model3d/resolve_batch component '${key}' 'height_nm' must be a finite number in [0, ${MAX_COMPONENT_HEIGHT_NM}]`,
    );
  }
  return val;
}

export function handleModel3dResolveBatch(
  params: Record<string, unknown>,
): Model3dBatchResult {
  const board = extractBoardIr(params);
  const thicknessRaw =
    params.board_thickness_nm !== undefined
      ? params.board_thickness_nm
      : board?.outline?.thickness_nm !== undefined
        ? board.outline.thickness_nm
        : 1_600_000;
  const boardThicknessNm = validateBoardThicknessNm(thicknessRaw);
  const halfT = Math.round(boardThicknessNm / 2);
  const zTopCu = halfT + COPPER_THICKNESS_NM;
  const zBotCu = -halfT - COPPER_THICKNESS_NM;

  const normalizedQueries: Model3dQueryInput[] = [];

  if (Array.isArray(params.queries)) {
    for (const raw of params.queries) {
      if (!raw || typeof raw !== "object") continue;
      const q = raw as Record<string, unknown>;
      const key = String(q.key ?? q.refdes ?? "");
      if (!key) continue;
      normalizedQueries.push({
        key,
        footprint: String(q.footprint ?? q.footprint_name ?? ""),
        mpn: typeof q.mpn === "string" ? q.mpn : null,
        lcsc: typeof q.lcsc === "string" ? q.lcsc : null,
        body_w_nm: typeof q.body_w_nm === "number" ? q.body_w_nm : 0,
        body_h_nm: typeof q.body_h_nm === "number" ? q.body_h_nm : 0,
        refdes: typeof q.refdes === "string" ? q.refdes : key,
        value: typeof q.value === "string" ? q.value : "",
        side: typeof q.side === "string" ? q.side : "top",
        mount_type: typeof q.mount_type === "string" ? q.mount_type : "smd",
        height_nm: validateComponentHeightNm(q.height_nm, key),
        pads: Array.isArray(q.pads) ? (q.pads as PadIr[]) : undefined,
      });
    }
  } else if (board && Array.isArray(board.components)) {
    for (const comp of board.components as ComponentIr[]) {
      if (!isPhysicalComponent(comp)) continue;
      const [x0, y0, x1, y1] = comp.body ?? [0, 0, 0, 0];
      normalizedQueries.push({
        key: comp.refdes,
        footprint: comp.footprint_name,
        mpn: comp.mpn ?? null,
        lcsc: comp.lcsc ?? null,
        body_w_nm: Math.max(0, x1 - x0),
        body_h_nm: Math.max(0, y1 - y0),
        refdes: comp.refdes,
        value: comp.value ?? "",
        side: comp.side ?? "top",
        mount_type: comp.mount_type ?? "smd",
        height_nm: validateComponentHeightNm(comp.height_nm, comp.refdes),
        pads: comp.pads,
      });
    }
  } else {
    throw new Error("model3d/resolve_batch requires 'queries' array or 'board' IR object");
  }

  // Deterministic key sorting
  normalizedQueries.sort((a, b) => (a.key < b.key ? -1 : a.key > b.key ? 1 : 0));

  const models: Record<string, Model3dResolvedEntry> = {};
  const archCounts: Record<string, number> = {};

  let maxTopHeightNm = 0;
  let maxBottomHeightNm = 0;
  let globalZMinNm = -halfT;
  let globalZMaxNm = halfT;

  for (const q of normalizedQueries) {
    const cls = classifyPart({
      refdes: q.refdes ?? q.key,
      footprint_name: q.footprint,
      value: q.value,
      mpn: q.mpn,
      mount_type: q.mount_type,
      height_nm: q.height_nm,
      body_w_nm: q.body_w_nm,
      body_h_nm: q.body_h_nm,
      pads: q.pads,
    });

    const bottom = isBottomSide(q.side);
    let zMinNm: number;
    let zMaxNm: number;

    if (bottom) {
      zMinNm = zBotCu - cls.heightNm;
      zMaxNm = cls.hasThtPins ? zTopCu + cls.thtTailNm : zBotCu;
      if (cls.heightNm > maxBottomHeightNm) maxBottomHeightNm = cls.heightNm;
      if (cls.hasThtPins && cls.thtTailNm > maxTopHeightNm) {
        maxTopHeightNm = cls.thtTailNm;
      }
    } else {
      zMinNm = cls.hasThtPins ? zBotCu - cls.thtTailNm : zTopCu;
      zMaxNm = zTopCu + cls.heightNm;
      if (cls.heightNm > maxTopHeightNm) maxTopHeightNm = cls.heightNm;
      if (cls.hasThtPins && cls.thtTailNm > maxBottomHeightNm) {
        maxBottomHeightNm = cls.thtTailNm;
      }
    }

    if (zMinNm < globalZMinNm) globalZMinNm = zMinNm;
    if (zMaxNm > globalZMaxNm) globalZMaxNm = zMaxNm;

    archCounts[cls.archetype] = (archCounts[cls.archetype] ?? 0) + 1;
    models[q.key] = {
      archetype: cls.archetype,
      height_nm: cls.heightNm,
      z_min_nm: zMinNm,
      z_max_nm: zMaxNm,
      has_tht_tail: cls.hasThtPins,
      tht_tail_nm: cls.thtTailNm,
      gltf_mesh_b64: null,
    };
  }

  const sortedArchCounts: Record<string, number> = {};
  for (const k of Object.keys(archCounts).sort()) {
    sortedArchCounts[k] = archCounts[k];
  }

  return {
    models,
    summary: {
      component_count: normalizedQueries.length,
      board_thickness_nm: boardThicknessNm,
      max_top_height_nm: maxTopHeightNm,
      max_bottom_height_nm: maxBottomHeightNm,
      z_min_nm: globalZMinNm,
      z_max_nm: globalZMaxNm,
      total_z_envelope_nm: globalZMaxNm - globalZMinNm,
      archetypes_used: sortedArchCounts,
    },
  };
}

export function handleExportGenerate(params: Record<string, unknown>): unknown {
  const rawFormat = String(params.format ?? "").trim().toLowerCase();
  const board = extractBoardIr(params);
  if (!board) {
    throw new Error("export/generate requires 'board' (board_ir_v1) object");
  }
  const options =
    params.options && typeof params.options === "object"
      ? (params.options as Record<string, unknown>)
      : {};

  if (
    rawFormat === "gltf-detailed" ||
    rawFormat === "gltf" ||
    rawFormat === "gltf-detailed-parts"
  ) {
    const gltfOpts: GltfExportOptions =
      rawFormat === "gltf-detailed-parts"
        ? { ...(options as GltfExportOptions), gltf_parts: true }
        : (options as GltfExportOptions);
    const res = exportGltfDetailed(board, gltfOpts);
    const buf = Buffer.from(res.gltf, "utf8");
    return {
      format: "gltf-detailed",
      files: [
        {
          rel_path: "board_detailed.gltf",
          content_b64: buf.toString("base64"),
          mime_type: "model/gltf+json",
          byte_length: buf.byteLength,
        },
      ],
      stats: res.stats,
    };
  }

  if (rawFormat === "step-detailed" || rawFormat === "step") {
    const res = exportStepDetailed(board, options as StepExportOptions);
    const buf = Buffer.from(res.step, "utf8");
    const files: Record<string, unknown>[] = [
      {
        rel_path: "board_detailed.step",
        content_b64: buf.toString("base64"),
        mime_type: "application/step",
        byte_length: buf.byteLength,
      },
    ];
    for (const f of res.passthrough) {
      files.push({
        rel_path: f.rel_path,
        content_b64: Buffer.from(f.bytes).toString("base64"),
        mime_type: "application/step",
        byte_length: f.bytes.byteLength,
      });
    }
    if (res.assembly) {
      const abuf = Buffer.from(JSON.stringify(res.assembly, null, 2) + "\n", "utf8");
      files.push({
        rel_path: "board_detailed_assembly.json",
        content_b64: abuf.toString("base64"),
        mime_type: "application/json",
        byte_length: abuf.byteLength,
      });
    }
    return {
      format: "step-detailed",
      files,
      stats: res.stats,
    };
  }

  if (rawFormat === "3d-html" || rawFormat === "html-3d") {
    const res = exportDetailed3dHtml(board, options as Html3dExportOptions);
    const buf = Buffer.from(res.html, "utf8");
    return {
      format: "3d-html",
      files: [
        {
          rel_path: "board_3d.html",
          content_b64: buf.toString("base64"),
          mime_type: "text/html; charset=utf-8",
          byte_length: buf.byteLength,
        },
      ],
      stats: res.stats,
    };
  }

  throw new Error(
    `unsupported export format '${rawFormat}' (expected 'gltf-detailed', 'gltf-detailed-parts', 'step-detailed', or '3d-html')`,
  );
}

export function handleRpcRequest(raw: unknown): JsonRpcResponse {
  if (!raw || typeof raw !== "object") {
    return makeError(null, -32600, "Invalid Request: expected JSON object");
  }
  const req = raw as Record<string, unknown>;
  const id: string | number | null =
    typeof req.id === "string" || typeof req.id === "number" ? req.id : null;

  if (req.jsonrpc !== "2.0") {
    return makeError(id, -32600, "Invalid Request: jsonrpc must be '2.0'");
  }
  if (typeof req.method !== "string" || req.method.length === 0) {
    return makeError(id, -32600, "Invalid Request: method must be a non-empty string");
  }

  const params: Record<string, unknown> =
    req.params && typeof req.params === "object"
      ? (req.params as Record<string, unknown>)
      : {};

  try {
    switch (req.method) {
      case "plugin/info":
        return {
          jsonrpc: "2.0",
          id,
          result: {
            ...PLUGIN_MANIFEST,
            archetypes: [...ALL_ARCHETYPES],
            materials: PBR_MATERIALS.map((m) => m.name),
          },
        };

      case "model3d/resolve_batch":
        return {
          jsonrpc: "2.0",
          id,
          result: handleModel3dResolveBatch(params),
        };

      case "export/generate":
        return {
          jsonrpc: "2.0",
          id,
          result: handleExportGenerate(params),
        };

      default:
        return makeError(id, -32601, `Method not found: '${req.method}'`);
    }
  } catch (err) {
    const msg = err instanceof Error ? err.message : String(err);
    return makeError(id, -32602, msg);
  }
}

async function writeResponseLine(resp: JsonRpcResponse): Promise<void> {
  const out = JSON.stringify(resp) + "\n";
  if (!process.stdout.write(out)) {
    await new Promise<void>((resolve) => process.stdout.once("drain", resolve));
  }
}

async function processNdjsonLine(line: string): Promise<void> {
  const trimmed = line.trim();
  if (!trimmed) return;
  let resp: JsonRpcResponse;
  try {
    const parsed = JSON.parse(trimmed);
    resp = handleRpcRequest(parsed);
  } catch {
    resp = makeError(null, -32700, "Parse error: invalid JSON");
  }
  await writeResponseLine(resp);
}

async function runStdioLoop(): Promise<void> {
  process.stdout.on("error", () => process.exit(0));
  if (process.argv.includes("--manifest")) {
    process.stdout.write(JSON.stringify(PLUGIN_MANIFEST, null, 2) + "\n");
    return;
  }

  const decoder = new TextDecoder();
  let buffer = "";
  let scanPos = 0;

  for await (const chunk of Bun.stdin.stream()) {
    buffer += decoder.decode(chunk, { stream: true });
    let nl = buffer.indexOf("\n", scanPos);
    while (nl !== -1) {
      const line = buffer.slice(0, nl);
      buffer = buffer.slice(nl + 1);
      scanPos = 0;
      await processNdjsonLine(line);
      nl = buffer.indexOf("\n", scanPos);
    }
    scanPos = buffer.length;
  }

  buffer += decoder.decode();
  if (buffer.trim().length > 0) {
    await processNdjsonLine(buffer);
  }
}

if (import.meta.main) {
  await runStdioLoop();
}
