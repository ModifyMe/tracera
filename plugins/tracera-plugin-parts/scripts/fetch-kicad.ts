#!/usr/bin/env bun
/**
 * Zero-dependency companion fetcher for official KiCad `.kicad_sym` & `.kicad_mod` libraries.
 *
 * Because `tracera-plugin-parts` runs strictly offline (`permissions.network: false`),
 * this user-invoked script fetches ANY official KiCad symbol + footprint from GitLab
 * (`gitlab.com/kicad/libraries/kicad-symbols` & `kicad-footprints`), validates both
 * through Tracera's own parsers, and atomically writes them into Tracera's parts cache:
 *   - `<cache>/kicad_sym/<Lib>.kicad_sym`
 *   - `<cache>/kicad_mod/<FpLib>.pretty/<FpName>.kicad_mod`
 *
 * Usage:
 *   bun run scripts/fetch-kicad.mjs RF_Module:ESP32-C3-MINI-1
 *   bun run scripts/fetch-kicad.mjs kicad:MCU_ST_STM32G4:STM32G431CBUx
 *   bun run scripts/fetch-kicad.mjs kicad_mod:Package_QFP:LQFP-64_10x10mm_P0.5mm
 *   bun run scripts/fetch-kicad.mjs --footprint Package_DFN_QFN:QFN-48-1EP_7x7mm_P0.5mm_EP5.6x5.6mm MCU_ST_STM32F4:STM32F411CEUx
 *   bun run scripts/fetch-kicad.mjs --out /path/to/cache RF_Module:ESP32-S3-WROOM-1
 */

import { mkdirSync, renameSync, rmSync, writeFileSync } from "node:fs";
import { homedir } from "node:os";
import { dirname, join, resolve } from "node:path";

import {
  MAX_KICAD_MOD_BYTES,
  MAX_KICAD_SYM_BYTES,
  assertSafeKicadSegment,
  parseKicadMod,
} from "../src/kicad_mod.ts";
import { mergeSymbolOntoFootprint, parseKicadSymLib } from "../src/kicad_sym.ts";
import { validateComponentSpec } from "../src/types.ts";

export const KICAD_GITLAB_HOST = "gitlab.com";
export const KICAD_SYMBOLS_RAW_BASE =
  "https://gitlab.com/kicad/libraries/kicad-symbols/-/raw/master";
export const KICAD_FOOTPRINTS_RAW_BASE =
  "https://gitlab.com/kicad/libraries/kicad-footprints/-/raw/master";

export function defaultTraceraPartsCacheDir(): string {
  const explicit = process.env.TRACERA_CACHE_DIR?.trim();
  if (explicit) return resolve(explicit);
  if (process.platform === "win32" && process.env.LOCALAPPDATA) {
    return join(resolve(process.env.LOCALAPPDATA), "tracera", "plugins", "parts");
  }
  return join(homedir(), ".cache", "tracera", "plugins", "parts");
}

export function buildGitLabSymDirUrl(lib: string, symName: string): string {
  const safeLib = assertSafeKicadSegment(lib.replace(/\.(kicad_sym|kicad_symdir)$/i, ""), "symbol library");
  const safeSym = assertSafeKicadSegment(symName.replace(/\.kicad_sym$/i, ""), "symbol name");
  return `${KICAD_SYMBOLS_RAW_BASE}/${encodeURIComponent(`${safeLib}.kicad_symdir`)}/${encodeURIComponent(`${safeSym}.kicad_sym`)}`;
}

export function buildGitLabSymUrl(lib: string): string {
  const safeLib = assertSafeKicadSegment(lib.replace(/\.(kicad_sym|kicad_symdir)$/i, ""), "symbol library");
  return `${KICAD_SYMBOLS_RAW_BASE}/${encodeURIComponent(safeLib)}.kicad_sym`;
}

export function buildGitLabModUrl(lib: string, fpName: string): string {
  const safeLib = assertSafeKicadSegment(lib.replace(/\.pretty$/i, ""), "footprint library");
  const safeFp = assertSafeKicadSegment(fpName.replace(/\.kicad_mod$/i, ""), "footprint name");
  return `${KICAD_FOOTPRINTS_RAW_BASE}/${encodeURIComponent(`${safeLib}.pretty`)}/${encodeURIComponent(`${safeFp}.kicad_mod`)}`;
}

export function assertOfficialGitLabUrl(rawUrl: string): URL {
  const u = new URL(rawUrl);
  if (u.protocol !== "https:") {
    throw new Error(`refusing non-HTTPS URL '${rawUrl}'`);
  }
  if (u.hostname !== KICAD_GITLAB_HOST) {
    throw new Error(`refusing non-allowlisted host '${u.hostname}' (only ${KICAD_GITLAB_HOST} allowed)`);
  }
  if (!u.pathname.startsWith("/kicad/libraries/")) {
    throw new Error(`refusing non-official KiCad library path '${u.pathname}'`);
  }
  return u;
}

async function fetchBoundedText(
  rawUrl: string,
  maxBytes: number,
  fetchImpl: typeof fetch = fetch
): Promise<string> {
  if (process.env.TRACERA_OFFLINE === "1") {
    throw new Error("Refusing network fetch because TRACERA_OFFLINE=1 is set.");
  }
  assertOfficialGitLabUrl(rawUrl);
  const resp = await fetchImpl(rawUrl, {
    redirect: "error",
    signal: AbortSignal.timeout(20_000),
    headers: {
      "User-Agent": "tracera-plugin-parts/1.0.0",
      Accept: "text/plain, */*;q=0.1",
    },
  });
  if (!resp.ok) {
    throw new Error(`HTTP ${resp.status} fetching ${rawUrl}`);
  }
  const contentLen = Number.parseInt(resp.headers.get("content-length") ?? "", 10);
  if (Number.isFinite(contentLen) && contentLen > maxBytes) {
    throw new Error(`Response size ${contentLen} exceeds ${maxBytes} byte cap for ${rawUrl}`);
  }
  const buf = new Uint8Array(await resp.arrayBuffer());
  if (buf.byteLength > maxBytes) {
    throw new Error(`Response size ${buf.byteLength} exceeds ${maxBytes} byte cap for ${rawUrl}`);
  }
  return new TextDecoder("utf-8", { fatal: true }).decode(buf);
}

function atomicWriteUtf8(dest: string, content: string): void {
  mkdirSync(dirname(dest), { recursive: true });
  const tmp = `${dest}.tmp.${process.pid}.${Date.now()}.${Math.random().toString(16).slice(2, 8)}`;
  try {
    writeFileSync(tmp, content, { encoding: "utf8", mode: 0o644 });
    renameSync(tmp, dest);
  } catch (err) {
    try {
      rmSync(tmp, { force: true });
    } catch {
      // Ignore cleanup error
    }
    throw err;
  }
}

export interface ParsedFetchTarget {
  kind: "kicad" | "kicad_mod";
  lib: string;
  name: string;
}

export function parseKicadSpecArg(raw: string): ParsedFetchTarget {
  const s = raw.trim();
  let kind: "kicad" | "kicad_mod" = "kicad";
  let rest = s;
  if (s.startsWith("kicad_mod:")) {
    kind = "kicad_mod";
    rest = s.slice("kicad_mod:".length).trim();
  } else if (s.startsWith("kicad:")) {
    kind = "kicad";
    rest = s.slice("kicad:".length).trim();
  } else if (s.startsWith("kicad_sym:")) {
    kind = "kicad";
    rest = s.slice("kicad_sym:".length).trim();
  }
  const idx = rest.indexOf(":");
  if (idx === -1) {
    throw new Error(
      `Invalid target '${raw}' (expected '<Lib>:<Symbol>' or 'kicad_mod:<FpLib>:<FpName>')`
    );
  }
  const lib = assertSafeKicadSegment(
    rest.slice(0, idx).replace(/\.(pretty|kicad_sym)$/i, ""),
    kind === "kicad_mod" ? "footprint library" : "symbol library"
  );
  const name = assertSafeKicadSegment(
    rest.slice(idx + 1).replace(/\.kicad_mod$/i, ""),
    kind === "kicad_mod" ? "footprint name" : "symbol name"
  );
  return { kind, lib, name };
}

export interface FetchKicadResult {
  kind: "kicad" | "kicad_mod";
  uri: string;
  symPath?: string;
  modPath?: string;
  padCount: number;
  aliasCount: number;
  footprintName: string;
}

export async function fetchKicadTarget(
  rawSpec: string,
  opts?: {
    outDir?: string;
    footprintOverride?: string;
    fetchImpl?: typeof fetch;
  }
): Promise<FetchKicadResult> {
  const target = parseKicadSpecArg(rawSpec);
  const outDir = resolve(opts?.outDir ?? defaultTraceraPartsCacheDir());
  const fetchImpl = opts?.fetchImpl ?? fetch;

  if (target.kind === "kicad_mod") {
    const modUrl = buildGitLabModUrl(target.lib, target.name);
    const modSrc = await fetchBoundedText(modUrl, MAX_KICAD_MOD_BYTES, fetchImpl);
    const spec = parseKicadMod(modSrc, { lib: target.lib });
    validateComponentSpec(spec);
    const modPath = join(outDir, "kicad_mod", `${target.lib}.pretty`, `${target.name}.kicad_mod`);
    atomicWriteUtf8(modPath, modSrc);
    return {
      kind: "kicad_mod",
      uri: `kicad_mod:${target.lib}:${target.name}`,
      modPath,
      padCount: spec.pads.length,
      aliasCount: Object.keys(spec.pin_aliases).length,
      footprintName: spec.footprint_name,
    };
  }

  // Fetch symbol (try KiCad 10 `<Lib>.kicad_symdir/<Symbol>.kicad_sym` first, else monolithic `<Lib>.kicad_sym`)
  let symSrc: string;
  let symIsPerFile = false;
  const extraBaseFiles: Array<{ name: string; src: string }> = [];
  const symDirUrl = buildGitLabSymDirUrl(target.lib, target.name);
  try {
    symSrc = await fetchBoundedText(symDirUrl, MAX_KICAD_SYM_BYTES, fetchImpl);
    symIsPerFile = true;
  } catch (dirErr) {
    // Fallback to legacy monolithic `<Lib>.kicad_sym`
    const symUrl = buildGitLabSymUrl(target.lib);
    try {
      symSrc = await fetchBoundedText(symUrl, MAX_KICAD_SYM_BYTES, fetchImpl);
    } catch {
      throw dirErr;
    }
  }

  let symMap = parseKicadSymLib(symSrc);
  let sym =
    symMap.get(target.name) ??
    Array.from(symMap.values()).find((s) => s.name.toLowerCase() === target.name.toLowerCase());
  if (!sym) {
    throw new Error(`Symbol '${target.name}' not found inside ${target.lib}`);
  }

  // If KiCad 10 per-symbol file uses `(extends "BaseSymbol")`, fetch base symbol(s) too!
  if (symIsPerFile && sym.extendsName && !symMap.has(sym.extendsName)) {
    const chain = [sym];
    let nextExt: string | null = sym.extendsName;
    for (let depth = 0; depth < 6 && nextExt; depth++) {
      const baseUrl = buildGitLabSymDirUrl(target.lib, nextExt);
      const baseSrc = await fetchBoundedText(baseUrl, MAX_KICAD_SYM_BYTES, fetchImpl);
      extraBaseFiles.push({ name: nextExt, src: baseSrc });
      const baseMap = parseKicadSymLib(baseSrc);
      const found =
        baseMap.get(nextExt) ??
        Array.from(baseMap.values()).find((s) => s.name.toLowerCase() === nextExt!.toLowerCase());
      if (!found) break;
      chain.push(found);
      if (found.pins.length > 0 || !found.extendsName) {
        let mergedProps: Record<string, string> = {};
        for (let k = chain.length - 1; k >= 0; k--) {
          mergedProps = { ...mergedProps, ...chain[k].properties };
        }
        sym = {
          name: sym.name,
          extendsName: sym.extendsName,
          properties: mergedProps,
          pins: found.pins,
        };
        break;
      }
      nextExt = found.extendsName;
    }
  }

  const fpRefRaw = (opts?.footprintOverride ?? sym.properties["Footprint"] ?? "").trim();
  const fpRef = fpRefRaw.startsWith("kicad_mod:")
    ? fpRefRaw.slice("kicad_mod:".length).trim()
    : fpRefRaw;

  let modPath: string | undefined;
  let finalSpec;
  if (fpRef.includes(":")) {
    const colon = fpRef.indexOf(":");
    const fpLib = assertSafeKicadSegment(fpRef.slice(0, colon).replace(/\.pretty$/i, ""), "footprint library");
    const fpName = assertSafeKicadSegment(fpRef.slice(colon + 1).replace(/\.kicad_mod$/i, ""), "footprint name");
    const modUrl = buildGitLabModUrl(fpLib, fpName);
    const modSrc = await fetchBoundedText(modUrl, MAX_KICAD_MOD_BYTES, fetchImpl);
    const baseSpec = parseKicadMod(modSrc, { lib: fpLib });
    finalSpec = mergeSymbolOntoFootprint(sym, baseSpec);
    validateComponentSpec(finalSpec);
    modPath = join(outDir, "kicad_mod", `${fpLib}.pretty`, `${fpName}.kicad_mod`);
    atomicWriteUtf8(modPath, modSrc);
  } else {
    throw new Error(
      `Symbol '${target.lib}:${sym.name}' has no '<Lib>:<Footprint>' property ('${fpRefRaw}'); pass --footprint <FpLib>:<FpName>.`
    );
  }

  const symPath = symIsPerFile
    ? join(outDir, "kicad_sym", `${target.lib}.kicad_symdir`, `${sym.name}.kicad_sym`)
    : join(outDir, "kicad_sym", `${target.lib}.kicad_sym`);
  atomicWriteUtf8(symPath, symSrc);
  for (const extra of extraBaseFiles) {
    const basePath = join(outDir, "kicad_sym", `${target.lib}.kicad_symdir`, `${extra.name}.kicad_sym`);
    atomicWriteUtf8(basePath, extra.src);
  }
  return {
    kind: "kicad",
    uri: `kicad:${target.lib}:${sym.name}`,
    symPath,
    modPath,
    padCount: finalSpec.pads.length,
    aliasCount: Object.keys(finalSpec.pin_aliases).length,
    footprintName: finalSpec.footprint_name,
  };
}

function usage(): never {
  console.error(
    "Usage: fetch-kicad.mjs [--out <cache_dir>] [--footprint <FpLib>:<FpName>] <Lib>:<Symbol> | kicad_mod:<FpLib>:<FpName> [...]"
  );
  process.exit(2);
}

if (import.meta.main) {
  const args = process.argv.slice(2);
  if (args.length === 0 || args.includes("--help") || args.includes("-h")) {
    usage();
  }
  let outDir = defaultTraceraPartsCacheDir();
  let footprintOverride;
  const specs = [];
  for (let i = 0; i < args.length; i++) {
    if (args[i] === "--out") {
      if (i + 1 >= args.length) usage();
      outDir = resolve(args[++i]);
    } else if (args[i] === "--footprint" || args[i] === "--fp") {
      if (i + 1 >= args.length) usage();
      footprintOverride = args[++i];
    } else {
      specs.push(args[i]);
    }
  }
  if (specs.length === 0) usage();

  for (const s of specs) {
    try {
      const res = await fetchKicadTarget(s, { outDir, footprintOverride });
      console.log(
        `Cached ${res.uri} (${res.footprintName}, ${res.padCount} pads, ${res.aliasCount} pin aliases)`
      );
      if (res.symPath) console.log(`  symbol:    ${res.symPath}`);
      if (res.modPath) console.log(`  footprint: ${res.modPath}`);
      console.log(`  DSL:       U1 = part("${res.uri}")`);
    } catch (err) {
      console.error(`Failed for '${s}': ${err instanceof Error ? err.message : String(err)}`);
      process.exit(1);
    }
  }
}
