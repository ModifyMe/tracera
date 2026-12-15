import { afterEach, beforeEach, describe, expect, test } from "bun:test";
import { join } from "node:path";

import { PROTOCOL_VERSION, handleLine, handleMessage } from "../src/server.ts";
import { type Sandbox, forbidNetwork, sandbox } from "./helpers.ts";

const PKG = join(import.meta.dir, "..");

let sb: Sandbox;
beforeEach(() => {
  sb = sandbox({ TRACERA_OFFLINE: "1" });
  forbidNetwork();
});
afterEach(() => sb.restore());

describe("in-process JSON-RPC handling", () => {
  test("initialize → tools/list → tools/call", async () => {
    const init = await handleMessage({ jsonrpc: "2.0", id: 1, method: "initialize", params: { protocolVersion: "2024-11-05", capabilities: {}, clientInfo: { name: "t", version: "0" } } });
    expect(init).toMatchObject({ jsonrpc: "2.0", id: 1, result: { protocolVersion: PROTOCOL_VERSION, capabilities: { tools: {} }, serverInfo: { name: "tracera-mcp-datasheets" } } });
    expect(await handleMessage({ jsonrpc: "2.0", method: "notifications/initialized" })).toBeNull();
    const list = (await handleMessage({ jsonrpc: "2.0", id: 2, method: "tools/list" })) as { result: { tools: Array<{ name: string; inputSchema: { required: string[] } }> } };
    expect(list.result.tools.map((t) => t.name)).toEqual(["resolve_part", "query_datasheet", "cache_for_tracera"]);
    expect(list.result.tools[1].inputSchema.required).toEqual(["part_id"]);
    const call = (await handleMessage({ jsonrpc: "2.0", id: "c3", method: "tools/call", params: { name: "resolve_part", arguments: { query: "C9864" } } })) as { id: string; result: { content: Array<{ type: string; text: string }> } };
    expect(call.id).toBe("c3");
    expect(call.result.content[0].type).toBe("text");
    expect(call.result.content[0].text).toContain("lcsc:C9864");
  });

  test("errors: unknown method, unknown tool, bad params, tool failure isError, parse error, batch", async () => {
    expect(await handleMessage({ jsonrpc: "2.0", id: 9, method: "nope" })).toMatchObject({ error: { code: -32601 } });
    expect(await handleMessage({ jsonrpc: "2.0", id: 9, method: "tools/call", params: { name: "nope" } })).toMatchObject({ error: { code: -32602 } });
    expect(await handleMessage({ jsonrpc: "2.0", id: 9, method: "tools/call", params: {} })).toMatchObject({ error: { code: -32602 } });
    expect(await handleMessage({ jsonrpc: "1.0", id: 9, method: "ping" })).toMatchObject({ error: { code: -32600 } });
    const toolErr = (await handleMessage({ jsonrpc: "2.0", id: 9, method: "tools/call", params: { name: "cache_for_tracera", arguments: { lcsc_id: "../x" } } })) as { result: { isError: boolean } };
    expect(toolErr.result.isError).toBe(true);
    expect(await handleLine("{not json")).toMatchObject({ id: null, error: { code: -32700 } });
    expect(await handleLine("   ")).toBeNull();
    const batch = (await handleLine(JSON.stringify([{ jsonrpc: "2.0", id: 1, method: "ping" }, { jsonrpc: "2.0", method: "notifications/initialized" }]))) as unknown[];
    expect(batch).toEqual([{ jsonrpc: "2.0", id: 1, result: {} }]);
    expect(await handleMessage({ jsonrpc: "2.0", id: 5, result: {} })).toBeNull(); // client response: ignored
  });
});

describe("stdio subprocess", () => {
  test("handshake over real stdio; stdout carries ONLY JSON-RPC; EOF flushes pending calls", async () => {
    const env: Record<string, string> = {};
    for (const [k, v] of Object.entries(process.env)) if (v !== undefined) env[k] = v;
    env.TRACERA_OFFLINE = "1";
    delete env.TRACERA_MCP_QUIET; // let the server log to stderr so we can assert separation

    const proc = Bun.spawn(["bun", "run", join(PKG, "src", "index.ts")], {
      cwd: PKG,
      env,
      stdin: "pipe",
      stdout: "pipe",
      stderr: "pipe",
    });
    const msgs = [
      { jsonrpc: "2.0", id: 1, method: "initialize", params: { protocolVersion: "2024-11-05", capabilities: {}, clientInfo: { name: "test", version: "1" } } },
      { jsonrpc: "2.0", method: "notifications/initialized" },
      { jsonrpc: "2.0", id: 2, method: "tools/list" },
      { jsonrpc: "2.0", id: 3, method: "tools/call", params: { name: "query_datasheet", arguments: { part_id: "lcsc:C6186", topic: "pinout" } } },
      { jsonrpc: "2.0", id: 4, method: "tools/call", params: { name: "resolve_part", arguments: { query: "AMS1117-3.3", limit: 2 } } },
    ];
    // Write everything in one go and close stdin immediately (EOF while calls are in flight).
    proc.stdin.write(msgs.map((m) => JSON.stringify(m)).join("\n") + "\n");
    proc.stdin.write("garbage-line\n");
    await proc.stdin.end();

    const [out, err, code] = await Promise.all([new Response(proc.stdout).text(), new Response(proc.stderr).text(), proc.exited]);
    expect(code).toBe(0);
    const lines = out.split("\n").filter((l) => l.length > 0);
    const parsed = lines.map((l) => JSON.parse(l)); // throws if anything non-JSON hit stdout
    for (const p of parsed) expect(p.jsonrpc).toBe("2.0");
    const byId = new Map(parsed.map((p) => [p.id, p]));
    expect(parsed.length).toBe(5); // 4 requests + 1 parse error; notification got no reply
    expect(byId.get(1).result.protocolVersion).toBe("2024-11-05");
    expect(byId.get(2).result.tools.length).toBe(3);
    expect(byId.get(3).result.content[0].text).toContain("1=GND, 2=VOUT, 3=VIN, 4=VOUT");
    expect(byId.get(4).result.content[0].text).toContain("lcsc:C6186");
    expect(byId.get(null).error.code).toBe(-32700);
    expect(err).toContain("[tracera-mcp-datasheets]"); // logs went to stderr
    expect(out).not.toContain("[tracera-mcp-datasheets]");
  }, 30_000);
});
