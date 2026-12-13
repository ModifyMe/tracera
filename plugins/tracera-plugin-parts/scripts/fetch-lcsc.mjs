#!/usr/bin/env node
/**
 * Zero-dependency companion fetcher for EasyEDA Standard v6 LCSC footprints.
 *
 * Because `tracera-plugin-parts` runs strictly offline (`permissions.network: false`),
 * this standalone user-invoked script pre-fetches EasyEDA v6 JSON into either
 * `$TRACERA_CACHE_DIR/lcsc/<Cxxxx>.json` or `fixtures/<Cxxxx>.json`.
 *
 * Usage:
 *   bun run scripts/fetch-lcsc.mjs C14663 C25804
 *   bun run scripts/fetch-lcsc.mjs --out /path/to/cache C165948
 */

import { mkdirSync, writeFileSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";

const LCSC_RE = /^C\d{1,12}$/;
const SCRIPT_DIR = dirname(fileURLToPath(import.meta.url));
const DEFAULT_OUT = process.env.TRACERA_CACHE_DIR
  ? join(process.env.TRACERA_CACHE_DIR, "lcsc")
  : resolve(SCRIPT_DIR, "..", "fixtures");

function usage() {
  console.error("Usage: fetch-lcsc.mjs [--out <dir>] <Cxxxx> [Cyyyy ...]");
  process.exit(2);
}

const args = process.argv.slice(2);
if (args.length === 0 || args.includes("--help") || args.includes("-h")) {
  usage();
}

let outDir = DEFAULT_OUT;
const codes = [];
for (let i = 0; i < args.length; i++) {
  if (args[i] === "--out") {
    if (i + 1 >= args.length) usage();
    outDir = resolve(args[++i]);
  } else {
    const code = args[i].trim().toUpperCase();
    if (!LCSC_RE.test(code)) {
      console.error(`Invalid LCSC code '${args[i]}' (expected C<digits>)`);
      process.exit(2);
    }
    codes.push(code);
  }
}

if (codes.length === 0) usage();

if (process.env.TRACERA_OFFLINE === "1") {
  console.error("Refusing network fetch because TRACERA_OFFLINE=1 is set.");
  process.exit(1);
}

mkdirSync(outDir, { recursive: true });

for (const code of codes) {
  const url = `https://easyeda.com/api/products/${code}/components?version=6.4.19.5`;
  console.log(`Fetching ${code} from ${url} ...`);
  const resp = await fetch(url, {
    headers: {
      "User-Agent": "tracera-plugin-parts/1.0.0",
      Accept: "application/json",
    },
  });
  if (!resp.ok) {
    console.error(`Failed to fetch ${code}: HTTP ${resp.status}`);
    process.exit(1);
  }
  const payload = await resp.json();
  if (!payload || typeof payload !== "object" || !payload.result) {
    console.error(`Unexpected EasyEDA API response for ${code}`);
    process.exit(1);
  }
  const pkgDataStr = payload.result?.packageDetail?.dataStr;
  const parsedDataStr =
    typeof pkgDataStr === "string" ? JSON.parse(pkgDataStr) : pkgDataStr;
  if (!parsedDataStr || !Array.isArray(parsedDataStr.shape)) {
    console.error(`No footprint dataStr found in EasyEDA response for ${code}`);
    process.exit(1);
  }

  const normalized = {
    lcsc: code,
    mpn: payload.result?.dataStr?.head?.c_para?.["Manufacturer Part"] ?? payload.result?.title ?? code,
    value: payload.result?.dataStr?.head?.c_para?.Value ?? payload.result?.title ?? code,
    footprint_name: payload.result?.packageDetail?.title ?? `LCSC_${code}`,
    dataStr: parsedDataStr,
  };

  const dest = join(outDir, `${code}.json`);
  writeFileSync(dest, JSON.stringify(normalized, null, 2) + "\n", "utf8");
  console.log(`Saved ${dest}`);
}
