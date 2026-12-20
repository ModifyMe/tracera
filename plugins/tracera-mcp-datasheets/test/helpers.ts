import { mkdtempSync, rmSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";

import { setNetworkHooks } from "../src/net.ts";

export const ENV_KEYS = [
  "TRACERA_OFFLINE",
  "TRACERA_CACHE_DIR",
  "TRACERA_ALLOWED_CACHE_ROOT",
  "TRACERA_DATASHEET_CACHE",
  "XDG_CACHE_HOME",
  "KICAD_SYMBOL_DIR",
  "TRACERA_NO_SYSTEM_KICAD",
  "TRACERA_NO_PDFTOTEXT",
  "TRACERA_MCP_QUIET",
] as const;

export interface Sandbox {
  root: string;
  dsCache: string;
  xdg: string;
  restore(): void;
}

/** Isolated env: temp datasheet cache + temp XDG cache, no system KiCad, network hooks reset. */
export function sandbox(extra: Record<string, string | undefined> = {}): Sandbox {
  const saved: Record<string, string | undefined> = {};
  for (const k of ENV_KEYS) saved[k] = process.env[k];
  const root = mkdtempSync(join(tmpdir(), "tracera-mcp-ds-test-"));
  const dsCache = join(root, "datasheets");
  const xdg = join(root, "xdg");
  for (const k of ENV_KEYS) delete process.env[k];
  process.env.TRACERA_DATASHEET_CACHE = dsCache;
  process.env.XDG_CACHE_HOME = xdg;
  process.env.TRACERA_NO_SYSTEM_KICAD = "1";
  process.env.TRACERA_MCP_QUIET = "1";
  for (const [k, v] of Object.entries(extra)) {
    if (v === undefined) delete process.env[k];
    else process.env[k] = v;
  }
  return {
    root,
    dsCache,
    xdg,
    restore() {
      setNetworkHooks(undefined);
      for (const k of ENV_KEYS) {
        if (saved[k] === undefined) delete process.env[k];
        else process.env[k] = saved[k];
      }
      rmSync(root, { recursive: true, force: true });
    },
  };
}

/** A fetch stub that fails the test if anything touches the network. */
export function forbidNetwork(): { calls: string[] } {
  const calls: string[] = [];
  setNetworkHooks({
    fetch: async (url) => {
      calls.push(url);
      throw new Error(`NETWORK FORBIDDEN in this test: ${url}`);
    },
    lookup: async (host) => {
      calls.push(`dns:${host}`);
      throw new Error(`DNS FORBIDDEN in this test: ${host}`);
    },
  });
  return { calls };
}

/** Public-looking DNS for stubbed online tests. */
export const PUBLIC_LOOKUP = async (_host: string) => ["93.184.216.34"];

export function jsonResponse(v: unknown, status = 200, headers: Record<string, string> = {}): Response {
  return new Response(JSON.stringify(v), { status, headers: { "content-type": "application/json", ...headers } });
}

export function textOf(r: { content: Array<{ text: string }> }): string {
  return r.content.map((c) => c.text).join("\n");
}
