import { applyBgaFanout } from "./bga_fanout.ts";
import { applyBusMatch } from "./bus_match.ts";
import { applyRfViaFence } from "./rf_fence.ts";
import { applyFreeroutingImport, exportSpecctraDsn } from "./specctra.ts";
import type {
  BoardIrV1,
  JsonRpcResponse,
  TransformResult,
} from "./types.ts";

const MANIFEST_INFO = {
  schema_version: 1,
  name: "advanced",
  version: "1.0.0",
  protocol: "jsonrpc-2.0-stdio",
  capabilities: ["transform", "export"],
  transform_ops: [
    "bga_fanout",
    "rf_via_fence",
    "bus_match",
    "freerouting_import",
  ],
  export_formats: ["specctra-dsn"],
  persistent: true,
};

const ALLOWED_DELTA_CALLS = new Set([
  "route",
  "via",
  "unroute",
  "label",
  "keepout",
  "stitch_vias",
  "teardrops",
]);
const ALLOWED_DELTA_CALL_RE = /^(?:route|via|unroute|label|keepout|stitch_vias|teardrops)\(/;

export interface AssertSafeTrcDeltaOptions {
  /** Explicitly allow `include_locked=true` (rejected by default so locked routing cannot be wiped). */
  allowIncludeLocked?: boolean;
}

/**
 * Strip string literals and trailing `# ...` comments from a single `.trc` line,
 * returning the unquoted structural skeleton for safe allowlist & operator validation.
 */
function stripQuotedAndComment(line: string): string {
  let out = "";
  let inQuote = false;
  let quoteChar = "";
  for (let i = 0; i < line.length; i++) {
    const ch = line[i]!;
    if (inQuote) {
      if (ch === "\\" && i + 1 < line.length) {
        i++;
        continue;
      }
      if (ch === quoteChar) inQuote = false;
      continue;
    }
    if (ch === '"' || ch === "'") {
      inQuote = true;
      quoteChar = ch;
      out += '""';
      continue;
    }
    if (ch === "#") break;
    out += ch;
  }
  if (inQuote) {
    throw new Error(`Unterminated string literal in trc_delta: '${line.slice(0, 40)}'`);
  }
  return out.trim();
}

export function assertSafeTrcDelta(
  trcDelta: string,
  opts: AssertSafeTrcDeltaOptions = {},
): void {
  if (trcDelta.includes("\r") || trcDelta.includes("\0")) {
    throw new Error("Disallowed CR or NUL control character in trc_delta");
  }
  const lines = trcDelta.split("\n");
  for (const rawLine of lines) {
    const line = rawLine.trim();
    if (line === "" || line.startsWith("#")) continue;
    if (!ALLOWED_DELTA_CALL_RE.test(line)) {
      throw new Error(`Disallowed statement in trc_delta (strict allowlist): '${line.slice(0, 40)}'`);
    }
    const stripped = stripQuotedAndComment(line);
    if (!ALLOWED_DELTA_CALL_RE.test(stripped)) {
      throw new Error(`Disallowed statement in trc_delta (strict allowlist): '${line.slice(0, 40)}'`);
    }
    if (stripped.includes("|") || stripped.includes(";")) {
      throw new Error(`Forbidden pipe or statement chaining in trc_delta: '${line.slice(0, 40)}'`);
    }
    if (!opts.allowIncludeLocked && /\binclude_locked\s*=\s*true\b/i.test(stripped)) {
      throw new Error(
        `Disallowed 'include_locked=true' in trc_delta (must be explicitly allowed): '${line.slice(0, 60)}'`,
      );
    }
    // Scan EVERY identifier followed by '(' anywhere inside the quote-stripped statement
    // so nested calls like label(remove(R1), at=(0,0)) or via(0, 0, net=import_kicad("x")) are rejected.
    const callRe = /([A-Za-z_][A-Za-z0-9_]*)\s*\(/g;
    let callMatch: RegExpExecArray | null;
    while ((callMatch = callRe.exec(stripped)) !== null) {
      const fnName = callMatch[1]!;
      if (!ALLOWED_DELTA_CALLS.has(fnName)) {
        throw new Error(
          `Disallowed call '${fnName}()' in trc_delta (strict allowlist): '${line.slice(0, 60)}'`,
        );
      }
      if (callMatch.index !== 0) {
        throw new Error(
          `Disallowed nested call '${fnName}()' in trc_delta: '${line.slice(0, 60)}'`,
        );
      }
    }
    // Verify the single allowed call spans the full statement with balanced parentheses
    let depth = 0;
    let closedAt = -1;
    const openIdx = stripped.indexOf("(");
    for (let i = openIdx; i < stripped.length; i++) {
      const c = stripped[i]!;
      if (c === "(") depth++;
      else if (c === ")") {
        depth--;
        if (depth < 0) {
          throw new Error(`Unbalanced parentheses in trc_delta: '${line.slice(0, 40)}'`);
        }
        if (depth === 0) {
          closedAt = i;
          break;
        }
      }
    }
    if (depth !== 0 || closedAt !== stripped.length - 1) {
      throw new Error(`Malformed or trailing tokens in trc_delta statement: '${line.slice(0, 40)}'`);
    }
  }
}

function isRecord(v: unknown): v is Record<string, unknown> {
  return typeof v === "object" && v !== null && !Array.isArray(v);
}

function extractBoard(params: Record<string, unknown>): BoardIrV1 {
  const raw = params.board ?? params.state;
  if (!isRecord(raw)) {
    throw new RpcError(-32602, "Missing or invalid 'board' object (board_ir_v1)");
  }
  if (!isRecord(raw.rules) || !Array.isArray(raw.components) || !Array.isArray(raw.nets)) {
    throw new RpcError(
      -32602,
      "Invalid 'board' object: expected board_ir_v1 with rules, components, nets, tracks, vias",
    );
  }
  return raw as unknown as BoardIrV1;
}

export class RpcError extends Error {
  constructor(
    public readonly code: number,
    message: string,
  ) {
    super(message);
  }
}

function dispatchTransform(params: Record<string, unknown>): TransformResult {
  const board = extractBoard(params);
  const op = typeof params.op === "string" ? params.op.trim() : "";
  if (!op) {
    throw new RpcError(-32602, "transform/apply requires string 'op'");
  }
  const opParamsRaw = params.params ?? params.options ?? params.args ?? {};
  if (!isRecord(opParamsRaw)) {
    throw new RpcError(-32602, "transform/apply 'params' must be a JSON object");
  }

  let result: TransformResult;
  switch (op) {
    case "bga_fanout":
      result = applyBgaFanout(board, opParamsRaw);
      break;
    case "rf_via_fence":
      result = applyRfViaFence(board, opParamsRaw);
      break;
    case "bus_match":
      result = applyBusMatch(board, opParamsRaw);
      break;
    case "freerouting_import":
      result = applyFreeroutingImport(board, opParamsRaw);
      break;
    default:
      throw new RpcError(
        -32601,
        `Unsupported transform op '${op}' (supported: ${MANIFEST_INFO.transform_ops.join(", ")})`,
      );
  }

  const allowIncludeLocked = op === "bus_match" && opParamsRaw.include_locked !== false;
  assertSafeTrcDelta(result.trc_delta, { allowIncludeLocked });
  return result;
}

function dispatchExport(params: Record<string, unknown>) {
  const board = extractBoard(params);
  const format = typeof params.format === "string" ? params.format.trim() : "";
  if (!format) {
    throw new RpcError(-32602, "export/generate requires string 'format'");
  }
  const optsRaw = params.options ?? params.params ?? {};
  if (!isRecord(optsRaw)) {
    throw new RpcError(-32602, "export/generate 'options' must be a JSON object");
  }
  if (format !== "specctra-dsn") {
    throw new RpcError(
      -32601,
      `Unsupported export format '${format}' (supported: specctra-dsn)`,
    );
  }
  return exportSpecctraDsn(board, optsRaw);
}

export function handleRequest(rawReq: unknown): JsonRpcResponse {
  if (!isRecord(rawReq)) {
    return {
      jsonrpc: "2.0",
      id: null,
      error: { code: -32600, message: "Invalid JSON-RPC request: expected JSON object" },
    };
  }

  const rawId = rawReq.id;
  const id: string | number | null =
    typeof rawId === "string" || typeof rawId === "number" || rawId === null
      ? rawId
      : null;

  if (rawReq.jsonrpc !== "2.0") {
    return {
      jsonrpc: "2.0",
      id,
      error: { code: -32600, message: "Invalid JSON-RPC request: 'jsonrpc' must be \"2.0\"" },
    };
  }
  if (typeof rawReq.method !== "string" || rawReq.method.trim() === "") {
    return {
      jsonrpc: "2.0",
      id,
      error: { code: -32600, message: "Invalid JSON-RPC request: missing 'method'" },
    };
  }

  const method = rawReq.method.trim();
  const params = rawReq.params === undefined ? {} : rawReq.params;
  if (!isRecord(params)) {
    return {
      jsonrpc: "2.0",
      id,
      error: { code: -32602, message: "JSON-RPC 'params' must be an object" },
    };
  }

  try {
    switch (method) {
      case "initialize":
      case "plugin/info":
        return { jsonrpc: "2.0", id, result: MANIFEST_INFO };
      case "ping":
        return { jsonrpc: "2.0", id, result: { ok: true } };
      case "transform/apply":
        return { jsonrpc: "2.0", id, result: dispatchTransform(params) };
      case "export/generate":
        return { jsonrpc: "2.0", id, result: dispatchExport(params) };
      default:
        return {
          jsonrpc: "2.0",
          id,
          error: { code: -32601, message: `Unknown JSON-RPC method '${method}'` },
        };
    }
  } catch (err) {
    if (err instanceof RpcError) {
      return {
        jsonrpc: "2.0",
        id,
        error: { code: err.code, message: err.message },
      };
    }
    const msg = err instanceof Error ? err.message : String(err);
    return {
      jsonrpc: "2.0",
      id,
      error: { code: -32602, message: msg },
    };
  }
}

async function writeResponseLine(resp: JsonRpcResponse): Promise<void> {
  const out = JSON.stringify(resp) + "\n";
  if (!process.stdout.write(out)) {
    await new Promise<void>((resolve) => process.stdout.once("drain", resolve));
  }
}

async function processNdjsonLine(rawLine: string): Promise<void> {
  const line = rawLine.trim();
  if (line === "") return;

  let parsed: unknown;
  try {
    parsed = JSON.parse(line);
  } catch {
    await writeResponseLine({
      jsonrpc: "2.0",
      id: null,
      error: { code: -32700, message: "Parse error: invalid JSON" },
    });
    return;
  }

  await writeResponseLine(handleRequest(parsed));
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
  runStdioServer().catch((err) => {
    const msg = err instanceof Error ? err.message : String(err);
    const errResp: JsonRpcResponse = {
      jsonrpc: "2.0",
      id: null,
      error: { code: -32603, message: `Internal error: ${msg}` },
    };
    process.stdout.write(JSON.stringify(errResp) + "\n");
    process.exitCode = 1;
  });
}
