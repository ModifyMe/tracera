#!/usr/bin/env bun
/**
 * Tracera Official First-Party Plugin: `parts` (Tier 2 JSON-RPC 2.0 Stdio Server).
 *
 * Usage:
 *   bun run src/index.ts --manifest    # Print tracera-plugin.json manifest and exit 0
 *   bun run src/index.ts               # Serve NDJSON JSON-RPC 2.0 over stdin/stdout
 *
 * Supported methods:
 *   - `plugin/info`   -> Returns plugin manifest + capabilities/catalog summary
 *   - `part/resolve`  -> Resolves `lcsc:`, `basic:`, `kicad_sym:`, `pkg:` into validated ComponentSpec JSON
 */

import { readFileSync } from "node:fs";
import { join } from "node:path";

import { PLUGIN_ROOT, getPluginInfoPayload, resolvePartUri } from "./resolver.ts";
import { canonicalJsonStringify } from "./types.ts";

interface JsonRpcRequest {
  jsonrpc?: unknown;
  id?: unknown;
  method?: unknown;
  params?: unknown;
}

interface JsonRpcResponse {
  jsonrpc: "2.0";
  id: string | number | null;
  result?: unknown;
  error?: { code: number; message: string };
}

// Standard JSON-RPC 2.0 error codes
const ERR_PARSE = -32700;
const ERR_INVALID_REQ = -32600;
const ERR_METHOD_NOT_FOUND = -32601;
const ERR_INVALID_PARAMS = -32602;
const ERR_INTERNAL = -32603;

export function handleJsonRpcLine(line: string): JsonRpcResponse | null {
  const trimmed = line.trim();
  if (trimmed.length === 0) return null;

  let req: JsonRpcRequest;
  try {
    req = JSON.parse(trimmed) as JsonRpcRequest;
  } catch (err) {
    return {
      jsonrpc: "2.0",
      id: null,
      error: {
        code: ERR_PARSE,
        message: `JSON parse error: ${err instanceof Error ? err.message : String(err)}`,
      },
    };
  }

  if (typeof req !== "object" || req === null || Array.isArray(req)) {
    return {
      jsonrpc: "2.0",
      id: null,
      error: { code: ERR_INVALID_REQ, message: "Request must be a JSON object" },
    };
  }

  const id: string | number | null =
    typeof req.id === "string" || typeof req.id === "number" ? req.id : null;

  if (req.jsonrpc !== "2.0" || typeof req.method !== "string") {
    return {
      jsonrpc: "2.0",
      id,
      error: {
        code: ERR_INVALID_REQ,
        message: "Request requires jsonrpc=='2.0' and string 'method'",
      },
    };
  }

  const paramsObj: Record<string, unknown> =
    req.params && typeof req.params === "object" && !Array.isArray(req.params)
      ? (req.params as Record<string, unknown>)
      : {};

  try {
    if (req.method === "plugin/info") {
      return {
        jsonrpc: "2.0",
        id,
        result: getPluginInfoPayload(),
      };
    }
    if (req.method === "part/resolve") {
      const uri = paramsObj.uri;
      if (typeof uri !== "string" || uri.trim().length === 0) {
        return {
          jsonrpc: "2.0",
          id,
          error: { code: ERR_INVALID_PARAMS, message: "part/resolve requires params.uri (string)" },
        };
      }
      const spec = resolvePartUri(uri, paramsObj);
      return {
        jsonrpc: "2.0",
        id,
        result: spec,
      };
    }
    return {
      jsonrpc: "2.0",
      id,
      error: { code: ERR_METHOD_NOT_FOUND, message: `Unknown method '${req.method}'` },
    };
  } catch (err) {
    return {
      jsonrpc: "2.0",
      id,
      error: {
        code: ERR_INTERNAL,
        message: err instanceof Error ? err.message : String(err),
      },
    };
  }
}

async function runStdioServer(): Promise<void> {
  process.stdout.on("error", () => process.exit(0));
  const decoder = new TextDecoder();
  let buffer = "";
  let scanPos = 0;

  const writeLine = async (resp: JsonRpcResponse): Promise<void> => {
    const out = canonicalJsonStringify(resp) + "\n";
    if (!process.stdout.write(out)) {
      await new Promise<void>((resolve) => process.stdout.once("drain", resolve));
    }
  };

  for await (const chunk of Bun.stdin.stream()) {
    buffer += decoder.decode(chunk, { stream: true });
    let nl = buffer.indexOf("\n", scanPos);
    while (nl !== -1) {
      const line = buffer.slice(0, nl);
      buffer = buffer.slice(nl + 1);
      scanPos = 0;
      const resp = handleJsonRpcLine(line);
      if (resp !== null) await writeLine(resp);
      nl = buffer.indexOf("\n", scanPos);
    }
    scanPos = buffer.length;
  }

  buffer += decoder.decode();
  if (buffer.trim().length > 0) {
    const resp = handleJsonRpcLine(buffer);
    if (resp !== null) await writeLine(resp);
  }
}

if (import.meta.main) {
  const args = process.argv.slice(2);
  if (args.includes("--manifest")) {
    const manifestPath = join(PLUGIN_ROOT, "tracera-plugin.json");
    const raw = readFileSync(manifestPath, "utf8");
    const parsed = JSON.parse(raw) as unknown;
    process.stdout.write(canonicalJsonStringify(parsed) + "\n");
    process.exit(0);
  }
  await runStdioServer();
}
