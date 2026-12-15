#!/usr/bin/env bun
/**
 * Opt-in LIVE smoke test (real network: jlcsearch, EasyEDA, LCSC, datasheet PDFs).
 *
 *   bun run scripts/smoke-live.ts            # fresh temp cache (proves real lookups)
 *   bun run scripts/smoke-live.ts --keep-cache   # use the normal datasheet cache
 *   bun run scripts/smoke-live.ts --quiet        # only print PASS/FAIL lines
 *
 * Verifies ground truth for TPS5430DDAR, ESP32-S3-WROOM-1-N8R8 and AMS1117-3.3, and
 * (if ../../target/release/tracera exists) the cache_for_tracera → `tracera eval` path
 * against an isolated XDG cache so the user's real cache is never modified.
 */

import { existsSync, mkdtempSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join, resolve } from "node:path";

const args = new Set(process.argv.slice(2));
if (process.env.TRACERA_OFFLINE === "1") {
  console.error("smoke-live: TRACERA_OFFLINE=1 is set; this script needs the network.");
  process.exit(2);
}
const tmpRoot = mkdtempSync(join(tmpdir(), "tracera-mcp-smoke-"));
if (!args.has("--keep-cache")) process.env.TRACERA_DATASHEET_CACHE = join(tmpRoot, "datasheets");
const quiet = args.has("--quiet");

const { callTool } = await import("../src/tools.ts");
const { estimateTokens } = await import("../src/retrieval.ts");

let failures = 0;
function check(label: string, ok: boolean, detail = ""): void {
  if (!ok) failures++;
  console.log(`${ok ? "PASS" : "FAIL"}  ${label}${!ok && detail ? `\n      ${detail}` : ""}`);
}

async function tool(name: string, a: Record<string, unknown>): Promise<string> {
  const t0 = performance.now();
  const r = await callTool(name, a);
  const text = r.content.map((c) => c.text).join("\n");
  const ms = Math.round(performance.now() - t0);
  if (!quiet) {
    console.log(`\n──── ${name}(${JSON.stringify(a)})  [${ms} ms, ~${estimateTokens(text)} tokens${r.isError ? ", isError" : ""}]`);
    console.log(text);
    console.log("────");
  }
  return text;
}

const D = "[–-]"; // datasheets use en-dash or hyphen for negative minimums
/** Only the datasheet-derived part of a card (excludes header/catalog/title lines). */
const excerpts = (card: string) => {
  const i = card.indexOf("## Datasheet excerpts");
  const j = card.indexOf("## Tracera");
  return i < 0 ? "" : card.slice(i, j < 0 ? undefined : j);
};

// 1. TPS5430DDAR ----------------------------------------------------------------
{
  const r = await tool("resolve_part", { query: "TPS5430DDAR", limit: 3 });
  check("TPS5430DDAR resolves to lcsc:C9864 (top hit)", /^1\. lcsc:C9864 · TPS5430DDAR/m.test(r), r.split("\n")[1]);
  const pin = await tool("query_datasheet", { part_id: "lcsc:C9864", topic: "pinout" });
  check("TPS5430 pins 1=BOOT 2/3=NC 4=VSENSE 5=ENA 6=GND 7=VIN 8=PH", pin.includes("1=BOOT, 2=NC, 3=NC, 4=VSENSE, 5=ENA, 6=GND, 7=VIN, 8=PH"));
  check("TPS5430 NC list = 2, 3", pin.includes("NC: 2, 3"));
  const abs = await tool("query_datasheet", { part_id: "lcsc:C9864", topic: "abs_max" });
  check("TPS5430 ENA abs-max 7 V (verbatim, page-cited)", new RegExp(`ENA\\s+${D}0\\.3\\s+7\\b`).test(excerpts(abs)) && /\[p\.\d+\] 6\.1 Absolute Maximum Ratings/.test(excerpts(abs)));
  const eq = await tool("query_datasheet", { part_id: "lcsc:C9864", topic: "equations", max_tokens: 700 });
  check("TPS5430 Vref = 1.221 V (reference + 1.221 on one excerpt line)", /reference[^\n]*1\.221|1\.221[^\n]*reference/i.test(excerpts(eq)));
}

// 2. ESP32-S3-WROOM-1-N8R8 ---------------------------------------------------------
{
  const r = await tool("resolve_part", { query: "ESP32-S3-WROOM-1-N8R8", limit: 3 });
  check("ESP32-S3-WROOM-1-N8R8 resolves to lcsc:C2913201", /^1\. lcsc:C2913201 · ESP32-S3-WROOM-1-N8R8/m.test(r), r.split("\n")[1]);
  const st = await tool("query_datasheet", { part_id: "lcsc:C2913201", topic: "strapping" });
  const stx = excerpts(st);
  check("ESP32-S3 IO15 = XTAL_32K_P (32.768 kHz crystal)", /IO15[^\n]*XTAL_32K_P/.test(stx));
  check("ESP32-S3 IO16 = XTAL_32K_N", /IO16[^\n]*XTAL_32K_N/.test(stx));
  check("ESP32-S3 strapping section cited (GPIO0/GPIO46)", /\[p\.\d+\] [\d.]+ Strapping/i.test(stx) && stx.includes("GPIO0") && stx.includes("GPIO46"));
  const abs = await tool("query_datasheet", { part_id: "lcsc:C2913201", topic: "abs_max", max_tokens: 700 });
  check("ESP32-S3 VDD33 abs-max 3.6 V", new RegExp(`VDD33[^\\n]*${D}0\\.3\\s+3\\.6`).test(excerpts(abs)));
}

// 3. AMS1117-3.3 ---------------------------------------------------------------------
{
  const r = await tool("resolve_part", { query: "AMS1117-3.3", limit: 3 });
  check("AMS1117-3.3 resolves to lcsc:C6186 (JLC basic)", /^1\. lcsc:C6186 · AMS1117-3\.3 .*JLC basic/m.test(r), r.split("\n")[1]);
  const pin = await tool("query_datasheet", { part_id: "lcsc:C6186", topic: "pinout", max_tokens: 500 });
  check("AMS1117 pins 1=GND 2/4=VOUT 3=VIN", pin.includes("1=GND, 2=VOUT, 3=VIN, 4=VOUT") && pin.includes("VOUT=2/4"));
  const abs = await tool("query_datasheet", { part_id: "lcsc:C6186", topic: "abs_max", max_tokens: 600 });
  check("AMS1117 input voltage abs-max 15 V", /Input Voltage\s+15\s?V/.test(excerpts(abs)));
}

// 4. cache_for_tracera → tracera eval (isolated XDG cache) ---------------------------------
{
  const repo = resolve(import.meta.dir, "..", "..", "..");
  const bin = join(repo, "target", "release", "tracera");
  const xdg = join(tmpRoot, "xdg");
  const saved = process.env.XDG_CACHE_HOME;
  process.env.XDG_CACHE_HOME = xdg;
  delete process.env.TRACERA_CACHE_DIR;
  const out = await tool("cache_for_tracera", { lcsc_id: "C9864" });
  if (saved === undefined) delete process.env.XDG_CACHE_HOME;
  else process.env.XDG_CACHE_HOME = saved;
  check("cache_for_tracera(C9864) writes host parts cache", existsSync(join(xdg, "tracera", "plugins", "parts", "lcsc", "C9864.json")), out);
  const bad = await tool("cache_for_tracera", { lcsc_id: "C59252" });
  check("cache_for_tracera(C59252) fails cleanly (code does not exist at EasyEDA/LCSC)", /not found|no component/i.test(bad));

  if (existsSync(bin)) {
    const trc = join(tmpRoot, "e2e.trc");
    writeFileSync(
      trc,
      [
        "board(30, 20)",
        'U1 = part("lcsc:C9864") | nc(["2", "3"]) | at(15, 10)',
        'C1 = cap("0805", "10uF") | at(22, 10)',
        'net("VIN", [U1.VIN, C1.1])',
        'net("GND", [U1.GND, U1.PowerPAD, C1.2])',
        "",
      ].join("\n")
    );
    const proc = Bun.spawn([bin, "inspect", "--view", "parts", "--part", "U1", "--plugin-dir", join(repo, "plugins"), "--allow-plugins", "parts", trc], {
      env: { ...process.env, XDG_CACHE_HOME: xdg },
      stdout: "pipe",
      stderr: "pipe",
    });
    const [so, se] = await Promise.all([new Response(proc.stdout).text(), new Response(proc.stderr).text(), proc.exited]);
    if (!quiet) console.log(`\n──── tracera inspect (part("lcsc:C9864"))\n${so}${se}────`);
    check("tracera resolves part(\"lcsc:C9864\") with named pins", /ESOP-8/.test(so) && /pad 7 @ [^\n]*net=VIN/.test(so) && /pad 9 @ [^\n]*net=GND/.test(so), se.slice(0, 300));
  } else {
    console.log(`SKIP  tracera eval e2e (${bin} not built)`);
  }
}

rmSync(tmpRoot, { recursive: true, force: true });
console.log(`\n${failures === 0 ? "ALL LIVE CHECKS PASSED" : `${failures} LIVE CHECK(S) FAILED`}`);
process.exit(failures === 0 ? 0 : 1);
