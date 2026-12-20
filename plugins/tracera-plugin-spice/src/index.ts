/**
 * Tracera official SPICE physics verifier plugin (`tracera-plugin-spice`).
 *
 * JSON-RPC 2.0 over stdio (NDJSON):
 *  - `drc/check`        -> `{ violations }` (errors count as DRC errors, warnings as lint warnings)
 *  - `export/generate`  -> format `spice-report`: `spice_report.md`, `spice_report.json`, `spice_netlist.cir`
 *  - `plugin/info` / `initialize` / `ping`
 *
 * Config / options (all optional): `backend` ("auto" | "ngspice" | "mna"), `loads` ({refdes: amps}),
 * `source_volts` ({net: volts}). Env `TRACERA_SPICE_BACKEND` / `TRACERA_SPICE_NGSPICE` override discovery.
 */

import { analyzeBoard, AnalyzeOptions } from "./checks.ts";
import { extractBoard } from "./ir.ts";
import { renderDecks, renderJson, renderMarkdown, violationsOf } from "./report.ts";

export interface JsonRpcRequest {
  jsonrpc: string;
  id?: string | number | null;
  method: string;
  params?: Record<string, unknown>;
}

type Id = string | number | null;
export type JsonRpcResponse =
  | { jsonrpc: "2.0"; id: Id; result: unknown }
  | { jsonrpc: "2.0"; id: Id; error: { code: number; message: string } };

export const PLUGIN_INFO = {
  schema_version: 1,
  name: "spice",
  version: "1.0.0",
  protocol: "jsonrpc-2.0-stdio",
  capabilities: ["drc", "export"],
  export_formats: ["spice-report"],
  drc_rules: [
    "spice:power_stress",
    "spice:led_current",
    "spice:short_circuit",
    "spice:split_ground",
    "spice:floating_ground",
    "spice:rail_short",
    "spice:rail_regulation",
    "spice:reverse_polarity",
    "spice:vgs_max",
    "spice:rc_timing",
    "spice:gate_drive",
    "spice:value_unknown",
    "spice:convergence",
  ],
  persistent: true,
};

const ok = (id: Id, result: unknown): JsonRpcResponse => ({ jsonrpc: "2.0", id, result });
const err = (id: Id, code: number, message: string): JsonRpcResponse => ({ jsonrpc: "2.0", id, error: { code, message } });
const b64 = (s: string) => Buffer.from(s, "utf8").toString("base64");

function optionsFrom(raw: unknown): AnalyzeOptions {
  const o: AnalyzeOptions = {};
  if (!raw || typeof raw !== "object") return o;
  const r = raw as Record<string, unknown>;
  if (typeof r.backend === "string") o.backend = r.backend;
  const nums = (x: unknown) =>
    x && typeof x === "object" ? Object.fromEntries(Object.entries(x as Record<string, unknown>).filter(([, v]) => typeof v === "number" && Number.isFinite(v))) as Record<string, number> : undefined;
  o.loads = nums(r.loads);
  o.sourceVolts = nums(r.source_volts);
  return o;
}

export async function handleRpcRequest(req: JsonRpcRequest): Promise<JsonRpcResponse> {
  const id = req.id === undefined ? null : req.id;
  if (req.jsonrpc !== "2.0" || typeof req.method !== "string") return err(id, -32600, "Invalid JSON-RPC 2.0 Request");
  try {
    switch (req.method) {
      case "ping":
        return ok(id, { ok: true });
      case "plugin/info":
      case "initialize":
        return ok(id, PLUGIN_INFO);
      case "drc/check": {
        const board = extractBoard(req.params);
        if (!board) return err(id, -32602, "drc/check requires valid 'board' IR object");
        const a = await analyzeBoard(board, optionsFrom(req.params?.config ?? req.params?.options));
        return ok(id, { violations: violationsOf(a) });
      }
      case "export/generate": {
        const board = extractBoard(req.params);
        if (!board) return err(id, -32602, "export/generate requires valid 'board' IR object");
        const format = typeof req.params?.format === "string" ? req.params.format.trim().toLowerCase() : "";
        if (format !== "spice-report") return err(id, -32602, `Unsupported export format '${String(req.params?.format)}' (supported: spice-report)`);
        const a = await analyzeBoard(board, optionsFrom(req.params?.options));
        const name = typeof (req.params?.board as Record<string, unknown>)?.name === "string" ? String((req.params!.board as Record<string, unknown>).name) : "board";
        return ok(id, {
          files: [
            { rel_path: "spice_report.md", content_b64: b64(renderMarkdown(a, name)) },
            { rel_path: "spice_report.json", content_b64: b64(renderJson(a)) },
            { rel_path: "spice_netlist.cir", content_b64: b64(renderDecks(a)) },
          ],
        });
      }
      default:
        return err(id, -32601, `Method not found: ${req.method}`);
    }
  } catch (e) {
    return err(id, -32603, `Internal error: ${e instanceof Error ? e.message : String(e)}`);
  }
}

export async function processNdjsonLine(line: string): Promise<string | null> {
  const t = line.trim();
  if (!t) return null;
  let parsed: unknown;
  try {
    parsed = JSON.parse(t);
  } catch {
    return JSON.stringify(err(null, -32700, "Parse error"));
  }
  if (!parsed || typeof parsed !== "object" || Array.isArray(parsed)) return JSON.stringify(err(null, -32600, "Invalid Request"));
  return JSON.stringify(await handleRpcRequest(parsed as JsonRpcRequest));
}

async function writeLine(out: string): Promise<void> {
  if (!process.stdout.write(out + "\n")) await new Promise<void>((r) => process.stdout.once("drain", r));
}

async function runStdioServer(): Promise<void> {
  process.stdout.on("error", () => process.exit(0));
  const decoder = new TextDecoder();
  let buffer = "";
  for await (const chunk of Bun.stdin.stream()) {
    buffer += decoder.decode(chunk, { stream: true });
    let nl = buffer.indexOf("\n");
    while (nl !== -1) {
      const line = buffer.slice(0, nl);
      buffer = buffer.slice(nl + 1);
      const out = await processNdjsonLine(line);
      if (out !== null) await writeLine(out);
      nl = buffer.indexOf("\n");
    }
  }
  const tail = await processNdjsonLine(buffer);
  if (tail !== null) await writeLine(tail);
}

if (import.meta.main) {
  if (process.argv.includes("--manifest")) {
    console.log(JSON.stringify(PLUGIN_INFO, null, 2));
  } else {
    await runStdioServer();
  }
}
