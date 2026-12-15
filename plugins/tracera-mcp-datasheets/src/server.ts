/**
 * MCP (protocol 2024-11-05) JSON-RPC 2.0 message handling — transport-agnostic.
 */

import { SERVER_NAME, SERVER_VERSION, log } from "./config.ts";
import { TOOL_DEFS, UnknownToolError, callTool } from "./tools.ts";

export const PROTOCOL_VERSION = "2024-11-05";

export interface JsonRpcMessage {
  jsonrpc?: unknown;
  id?: unknown;
  method?: unknown;
  params?: unknown;
}

export interface JsonRpcResponse {
  jsonrpc: "2.0";
  id: string | number | null;
  result?: unknown;
  error?: { code: number; message: string; data?: unknown };
}

const ERR_PARSE = -32700;
const ERR_INVALID_REQ = -32600;
const ERR_METHOD = -32601;
const ERR_PARAMS = -32602;
const ERR_INTERNAL = -32603;

const INSTRUCTIONS =
  "Datasheet grounding for PCB design. Before writing pins(...) for ANY IC: call resolve_part, then query_datasheet(part_id, topic='pinout'), and copy pin numbers ONLY from the verified pin table. Use topic='abs_max' before choosing rail voltages, and cache_for_tracera before using part(\"lcsc:Cxxxx\").";

function err(id: JsonRpcResponse["id"], code: number, message: string): JsonRpcResponse {
  return { jsonrpc: "2.0", id, error: { code, message } };
}

/** Handle one parsed JSON-RPC message. Returns null for notifications / responses. */
export async function handleMessage(msg: unknown): Promise<JsonRpcResponse | null> {
  if (typeof msg !== "object" || msg === null || Array.isArray(msg)) {
    return err(null, ERR_INVALID_REQ, "Request must be a JSON object");
  }
  const m = msg as JsonRpcMessage;
  const hasId = "id" in m && m.id !== undefined;
  const id: JsonRpcResponse["id"] = typeof m.id === "string" || typeof m.id === "number" ? m.id : null;

  // Responses from the client (e.g. to server requests) — we never send any, ignore.
  if (m.method === undefined && ("result" in m || "error" in m)) return null;

  // JSON-RPC/MCP: a request id must be a string or number (MCP forbids null).
  if (hasId && id === null) {
    return err(null, ERR_INVALID_REQ, "Invalid Request: id must be a string or number");
  }
  if (m.jsonrpc !== "2.0" || typeof m.method !== "string") {
    return hasId ? err(id, ERR_INVALID_REQ, "Invalid Request: jsonrpc must be '2.0' and method a string") : null;
  }
  const method = m.method;
  const params = m.params && typeof m.params === "object" && !Array.isArray(m.params) ? (m.params as Record<string, unknown>) : {};

  // Notifications: never respond.
  if (!hasId) {
    if (method === "notifications/initialized" || method.startsWith("notifications/")) return null;
    return null;
  }

  try {
    switch (method) {
      case "initialize": {
        const clientVer = typeof params.protocolVersion === "string" ? params.protocolVersion : "?";
        log(`initialize from client protocol ${clientVer}`);
        return {
          jsonrpc: "2.0",
          id,
          result: {
            protocolVersion: PROTOCOL_VERSION,
            capabilities: { tools: { listChanged: false } },
            serverInfo: { name: SERVER_NAME, version: SERVER_VERSION },
            instructions: INSTRUCTIONS,
          },
        };
      }
      case "ping":
        return { jsonrpc: "2.0", id, result: {} };
      case "tools/list":
        return { jsonrpc: "2.0", id, result: { tools: TOOL_DEFS } };
      case "tools/call": {
        const name = params.name;
        if (typeof name !== "string") return err(id, ERR_PARAMS, "tools/call requires params.name (string)");
        const args =
          params.arguments && typeof params.arguments === "object" && !Array.isArray(params.arguments)
            ? (params.arguments as Record<string, unknown>)
            : {};
        try {
          const result = await callTool(name, args);
          return { jsonrpc: "2.0", id, result };
        } catch (e) {
          if (e instanceof UnknownToolError) return err(id, ERR_PARAMS, e.message);
          // Tool execution failures are reported in-band so the model can react.
          const message = e instanceof Error ? e.message : String(e);
          log(`tool ${name} failed:`, message);
          return { jsonrpc: "2.0", id, result: { content: [{ type: "text", text: `${name} failed: ${message}` }], isError: true } };
        }
      }
      case "resources/list":
        return { jsonrpc: "2.0", id, result: { resources: [] } };
      case "prompts/list":
        return { jsonrpc: "2.0", id, result: { prompts: [] } };
      default:
        return err(id, ERR_METHOD, `Method not found: ${method}`);
    }
  } catch (e) {
    return err(id, ERR_INTERNAL, e instanceof Error ? e.message : String(e));
  }
}

/** Parse + handle one newline-delimited frame. */
export async function handleLine(line: string): Promise<JsonRpcResponse | JsonRpcResponse[] | null> {
  const trimmed = line.trim();
  if (!trimmed) return null;
  let parsed: unknown;
  try {
    parsed = JSON.parse(trimmed);
  } catch (e) {
    return err(null, ERR_PARSE, `Parse error: ${e instanceof Error ? e.message : String(e)}`);
  }
  if (Array.isArray(parsed)) {
    if (parsed.length === 0) return err(null, ERR_INVALID_REQ, "Empty batch");
    const out = (await Promise.all(parsed.map((p) => handleMessage(p)))).filter((r): r is JsonRpcResponse => r !== null);
    return out.length ? out : null;
  }
  return handleMessage(parsed);
}
