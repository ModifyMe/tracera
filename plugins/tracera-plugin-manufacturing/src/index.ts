/**
 * Tracera Official First-Party Manufacturing Plugin (`tracera-plugin-manufacturing`).
 *
 * JSON-RPC 2.0 over stdio (NDJSON) entrypoint implementing:
 *  - `export/generate`: `"ipc356"` (`board.ipc`), `"fab-drawing"` (`fab_drawing.svg`),
 *                       `"assembly-drawing"` (`assembly_drawing.svg`),
 *                       `"ibom"` (`board_ibom.html`)
 *  - `drc/check`: Industrial DFM/DFA rule pack (6 checks)
 *  - `plugin/info` / `initialize` / `ping`
 */

import { DfmConfig, runDfmChecks } from "./dfm.ts";
import { generateAssemblyDrawingSvg, generateFabDrawingSvg } from "./fab_drawing.ts";
import { generateIbomHtml } from "./ibom.ts";
import { generateIpc356 } from "./ipc356.ts";
import { BoardIrV1, ExportFileArtifact, RpcError } from "./types.ts";

export interface JsonRpcRequest {
  jsonrpc: string;
  id?: string | number | null;
  method: string;
  params?: Record<string, unknown>;
}

export interface JsonRpcSuccess {
  jsonrpc: "2.0";
  id: string | number | null;
  result: unknown;
}

export interface JsonRpcErrorResponse {
  jsonrpc: "2.0";
  id: string | number | null;
  error: {
    code: number;
    message: string;
  };
}

export type JsonRpcResponse = JsonRpcSuccess | JsonRpcErrorResponse;

const PLUGIN_INFO = {
  schema_version: 1,
  name: "manufacturing",
  version: "1.0.0",
  protocol: "jsonrpc-2.0-stdio",
  capabilities: ["export", "drc"],
  export_formats: ["ipc356", "fab-drawing", "assembly-drawing", "ibom"],
  drc_rules: [
    "dfm.mask_sliver",
    "dfm.drill_aspect",
    "dfm.copper_balance",
    "dfm.vscore_stress",
    "dfm.tombstone",
    "dfm.bom_missing",
  ],
  persistent: true,
};

function ok(id: string | number | null, result: unknown): JsonRpcSuccess {
  return { jsonrpc: "2.0", id, result };
}

function err(id: string | number | null, code: number, message: string): JsonRpcErrorResponse {
  return { jsonrpc: "2.0", id, error: { code, message } };
}

function encodeUtf8Base64(text: string): string {
  return Buffer.from(text, "utf8").toString("base64");
}

function isPlainObject(v: unknown): v is Record<string, unknown> {
  return v !== null && typeof v === "object" && !Array.isArray(v);
}

function assertObjectArray<T>(arr: unknown, field: string): T[] {
  if (!Array.isArray(arr)) return [];
  for (let i = 0; i < arr.length; i++) {
    if (!isPlainObject(arr[i])) {
      throw new RpcError(-32602, `Invalid ${field}[${i}]: expected non-null object`);
    }
  }
  return arr as T[];
}

function extractBoard(params: Record<string, unknown> | undefined): BoardIrV1 | null {
  if (!params || typeof params !== "object") return null;
  const candidate = (params.board ?? params.state) as unknown;
  if (!candidate || typeof candidate !== "object") return null;
  const b = candidate as Partial<BoardIrV1>;
  if (!Array.isArray(b.components)) return null;
  const components = assertObjectArray<BoardIrV1["components"][number]>(b.components, "board.components");
  for (let i = 0; i < components.length; i++) {
    const comp = components[i]!;
    if (Array.isArray(comp.pads)) {
      assertObjectArray(comp.pads, `board.components[${i}].pads`);
    }
  }
  return {
    ir_version: typeof b.ir_version === "number" ? b.ir_version : 1,
    outline: b.outline ?? null,
    rules: b.rules ?? {
      name: "default",
      min_trace_nm: 150_000,
      min_clearance_nm: 150_000,
      min_via_drill_nm: 300_000,
      min_via_od_nm: 500_000,
      min_via_annular_nm: 100_000,
      min_tht_annular_nm: 150_000,
      min_pth_to_copper_nm: 250_000,
      min_npth_to_copper_nm: 250_000,
      min_drill_to_drill_diff_nm: 500_000,
      min_drill_to_drill_same_nm: 250_000,
      min_copper_to_edge_nm: 300_000,
      min_mask_bridge_nm: 80_000,
      warn_mask_bridge_nm: 100_000,
      mask_expansion_nm: 50_000,
      min_pour_width_nm: 200_000,
      min_slot_width_nm: 600_000,
      min_cutout_width_nm: 1_000_000,
      min_silk_width_nm: 150_000,
      min_silk_height_nm: 800_000,
      min_silk_to_mask_nm: 100_000,
      min_microvia_drill_nm: 100_000,
      min_microvia_od_nm: 200_000,
      min_microvia_annular_nm: 50_000,
      min_microvia_drill_to_drill_nm: 200_000,
      max_microvia_aspect_pct: 100,
      allow_stacked_microvias: false,
    },
    panel: b.panel ?? null,
    components,
    nets: assertObjectArray<BoardIrV1["nets"][number]>(b.nets, "board.nets"),
    diff_pairs: Array.isArray(b.diff_pairs) ? b.diff_pairs : [],
    plane_intents: Array.isArray(b.plane_intents) ? b.plane_intents : [],
    tracks: assertObjectArray<BoardIrV1["tracks"][number]>(b.tracks, "board.tracks"),
    vias: assertObjectArray<BoardIrV1["vias"][number]>(b.vias, "board.vias"),
    all_vias: Array.isArray(b.all_vias)
      ? assertObjectArray<BoardIrV1["vias"][number]>(b.all_vias, "board.all_vias")
      : undefined,
    pours: Array.isArray(b.pours) ? b.pours : [],
    teardrops: Array.isArray(b.teardrops) ? b.teardrops : [],
    keepouts: Array.isArray(b.keepouts) ? b.keepouts : [],
    labels: Array.isArray(b.labels) ? b.labels : [],
  };
}

export function handleRpcRequest(req: JsonRpcRequest): JsonRpcResponse {
  const id = req.id === undefined ? null : req.id;

  if (req.jsonrpc !== "2.0" || typeof req.method !== "string") {
    return err(id, -32600, "Invalid JSON-RPC 2.0 Request");
  }

  try {
    switch (req.method) {
      case "ping":
        return ok(id, { ok: true });

      case "plugin/info":
      case "initialize":
        return ok(id, PLUGIN_INFO);

      case "export/generate": {
        const params = req.params;
        const board = extractBoard(params);
        if (!board) {
          return err(id, -32602, "export/generate requires valid 'board' IR object");
        }
        const formatRaw = params?.format;
        if (typeof formatRaw !== "string" || formatRaw.trim() === "") {
          return err(id, -32602, "export/generate requires non-empty string 'format'");
        }
        const format = formatRaw.trim().toLowerCase();
        let files: ExportFileArtifact[];
        if (format === "ipc356") {
          const content = generateIpc356(board);
          files = [{ rel_path: "board.ipc", content_b64: encodeUtf8Base64(content) }];
        } else if (format === "fab-drawing") {
          const content = generateFabDrawingSvg(board);
          files = [{ rel_path: "fab_drawing.svg", content_b64: encodeUtf8Base64(content) }];
        } else if (format === "assembly-drawing") {
          const content = generateAssemblyDrawingSvg(board);
          files = [{ rel_path: "assembly_drawing.svg", content_b64: encodeUtf8Base64(content) }];
        } else if (format === "ibom") {
          const content = generateIbomHtml(board);
          files = [{ rel_path: "board_ibom.html", content_b64: encodeUtf8Base64(content) }];
        } else {
          return err(
            id,
            -32602,
            `Unsupported export format '${formatRaw}' (supported: ipc356, fab-drawing, assembly-drawing, ibom)`,
          );
        }
        return ok(id, { files });
      }

      case "drc/check": {
        const params = req.params;
        const board = extractBoard(params);
        if (!board) {
          return err(id, -32602, "drc/check requires valid 'board' IR object");
        }
        const rawCfg = (params?.config ?? params?.options ?? {}) as unknown;
        const config: DfmConfig =
          rawCfg && typeof rawCfg === "object" ? (rawCfg as DfmConfig) : {};
        const violations = runDfmChecks(board, config);
        return ok(id, { violations });
      }

      default:
        return err(id, -32601, `Method not found: ${req.method}`);
    }
  } catch (e) {
    if (e instanceof RpcError) {
      return err(id, e.code, e.message);
    }
    const msg = e instanceof Error ? e.message : String(e);
    return err(id, -32603, `Internal error: ${msg}`);
  }
}

export function processNdjsonLine(line: string): string | null {
  const trimmed = line.trim();
  if (trimmed.length === 0) return null;
  let parsed: unknown;
  try {
    parsed = JSON.parse(trimmed);
  } catch {
    return JSON.stringify(err(null, -32700, "Parse error"));
  }
  if (!parsed || typeof parsed !== "object" || Array.isArray(parsed)) {
    return JSON.stringify(err(null, -32600, "Invalid Request"));
  }
  const resp = handleRpcRequest(parsed as JsonRpcRequest);
  return JSON.stringify(resp);
}

async function writeLine(out: string): Promise<void> {
  if (!process.stdout.write(out + "\n")) {
    await new Promise<void>((resolve) => process.stdout.once("drain", resolve));
  }
}

async function runStdioServer(): Promise<void> {
  process.stdout.on("error", () => process.exit(0));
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
      const out = processNdjsonLine(line);
      if (out !== null) await writeLine(out);
      nl = buffer.indexOf("\n", scanPos);
    }
    scanPos = buffer.length;
  }

  buffer += decoder.decode();
  if (buffer.trim().length > 0) {
    const out = processNdjsonLine(buffer);
    if (out !== null) await writeLine(out);
  }
}

if (import.meta.main) {
  await runStdioServer();
}
