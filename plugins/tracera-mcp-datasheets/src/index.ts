#!/usr/bin/env bun
/**
 * tracera-mcp-datasheets — MCP stdio server (newline-delimited JSON-RPC 2.0).
 *
 *   bun run plugins/tracera-mcp-datasheets/src/index.ts
 *
 * stdout carries ONLY JSON-RPC frames; all logging goes to stderr.
 */

import { log } from "./config.ts";
import { handleLine } from "./server.ts";

// Hard guarantee: nothing else may write to stdout.
const toStderr = (...a: unknown[]) => process.stderr.write(a.map((x) => (typeof x === "string" ? x : JSON.stringify(x))).join(" ") + "\n");
console.log = toStderr;
console.info = toStderr;
console.debug = toStderr;
console.warn = toStderr;

const MAX_LINE_BYTES = 4 * 1024 * 1024;

let writeChain: Promise<void> = Promise.resolve();
function send(obj: unknown): Promise<void> {
  const out = JSON.stringify(obj) + "\n";
  writeChain = writeChain.then(
    () =>
      new Promise<void>((resolve) => {
        if (process.stdout.write(out)) resolve();
        else process.stdout.once("drain", () => resolve());
      })
  );
  return writeChain;
}

/** Best-effort id recovery from the head of an oversized frame. */
export function sniffId(head: string): string | number | null {
  const m = head.slice(0, 4096).match(/"id"\s*:\s*("(?:[^"\\]|\\.){0,256}"|-?\d{1,16})/);
  if (!m) return null;
  try {
    const v = JSON.parse(m[1]) as unknown;
    return typeof v === "string" || typeof v === "number" ? v : null;
  } catch {
    return null;
  }
}

function rejectOversized(frame: string, byteLen = Buffer.byteLength(frame, "utf8")): void {
  log(`dropping oversized frame (${byteLen} bytes)`);
  void send({ jsonrpc: "2.0", id: sniffId(frame), error: { code: -32600, message: `frame too large (> ${MAX_LINE_BYTES} bytes)` } });
}

export async function runStdio(): Promise<void> {
  process.stdout.on("error", () => process.exit(0));
  const pending = new Set<Promise<void>>();
  const decoder = new TextDecoder();
  let buf = "";

  const dispatch = (line: string) => {
    const p = handleLine(line)
      .then((resp) => (resp !== null ? send(resp) : undefined))
      .catch((e) => log("dispatch error:", e instanceof Error ? e.message : String(e)))
      .finally(() => pending.delete(p));
    pending.add(p);
  };

  // Oversized frames: answer ONCE (with the request id when recoverable), then discard
  // the remainder of that line instead of misparsing its tail as a new frame.
  let skipping = false;
  for await (const chunk of Bun.stdin.stream()) {
    buf += decoder.decode(chunk, { stream: true });
    if (skipping) {
      const nl = buf.indexOf("\n");
      if (nl === -1) {
        buf = "";
        continue;
      }
      buf = buf.slice(nl + 1);
      skipping = false;
    }
    let nl: number;
    while ((nl = buf.indexOf("\n")) !== -1) {
      const line = buf.slice(0, nl);
      buf = buf.slice(nl + 1);
      const lineBytes = Buffer.byteLength(line, "utf8");
      if (lineBytes > MAX_LINE_BYTES) rejectOversized(line, lineBytes);
      else dispatch(line);
    }
    const bufBytes = Buffer.byteLength(buf, "utf8");
    if (bufBytes > MAX_LINE_BYTES) {
      rejectOversized(buf, bufBytes);
      buf = "";
      skipping = true;
    }
  }
  buf += decoder.decode();
  if (!skipping && buf.trim()) {
    const tailBytes = Buffer.byteLength(buf, "utf8");
    if (tailBytes > MAX_LINE_BYTES) rejectOversized(buf, tailBytes);
    else dispatch(buf);
  }
  // Stdin EOF: flush in-flight tool calls before exiting.
  while (pending.size > 0) await Promise.allSettled(Array.from(pending));
  await writeChain;
}

if (import.meta.main) {
  log("ready (MCP 2024-11-05, stdio)");
  await runStdio();
  process.exit(0);
}
