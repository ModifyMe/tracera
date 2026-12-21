/**
 * Optional local KiCad symbol index (auto-detected):
 *   $KICAD_SYMBOL_DIR, $KICAD9/8/7_SYMBOL_DIR, /usr/share/kicad/symbols, /usr/local/share/kicad/symbols
 *
 * Builds a lightweight JSON index once (keyed by dir + file mtimes/sizes) using the
 * existing `.kicad_sym` parser from tracera-plugin-parts.
 */

import { existsSync, readFileSync, readdirSync, statSync } from "node:fs";
import { basename, join } from "node:path";

import { parseKicadSymLib, type ParsedKicadSymbol } from "../../../tracera-plugin-parts/src/kicad_sym.ts";
import { SAFE_KEY_RE, readJson, safeJoin, sha256Hex, writeJson } from "../cache.ts";
import { datasheetCacheDir, log } from "../config.ts";

export interface KicadIndexEntry {
  lib: string;
  name: string;
  description: string;
  keywords: string;
  footprint: string;
  datasheet: string;
  pin_count: number;
}

const MAX_SYM_FILE_BYTES = 64 * 1024 * 1024;

export function kicadSymbolDirs(): string[] {
  const env = [
    process.env.KICAD_SYMBOL_DIR,
    process.env.KICAD9_SYMBOL_DIR,
    process.env.KICAD8_SYMBOL_DIR,
    process.env.KICAD7_SYMBOL_DIR,
  ].filter((d): d is string => !!d && d.trim().length > 0);
  const defaults = ["/usr/share/kicad/symbols", "/usr/local/share/kicad/symbols"];
  const out: string[] = [];
  for (const d of [...env, ...(process.env.TRACERA_NO_SYSTEM_KICAD === "1" ? [] : defaults)]) {
    try {
      if (existsSync(d) && statSync(d).isDirectory() && !out.includes(d)) out.push(d);
    } catch {
      /* ignore */
    }
  }
  return out;
}

function listSymFiles(dir: string): string[] {
  try {
    return readdirSync(dir)
      .filter((f) => f.endsWith(".kicad_sym"))
      .sort()
      .map((f) => join(dir, f));
  } catch {
    return [];
  }
}

function entryFromSymbol(lib: string, s: ParsedKicadSymbol): KicadIndexEntry {
  const p = s.properties;
  return {
    lib,
    name: s.name,
    description: (p.Description ?? p.ki_description ?? "").slice(0, 200),
    keywords: (p.ki_keywords ?? "").slice(0, 120),
    footprint: p.Footprint ?? "",
    datasheet: p.Datasheet && p.Datasheet !== "~" ? p.Datasheet : "",
    pin_count: s.pins.length,
  };
}

const memo = new Map<string, KicadIndexEntry[]>();

export function loadKicadIndex(): KicadIndexEntry[] {
  const dirs = kicadSymbolDirs();
  if (dirs.length === 0) return [];
  const files = dirs.flatMap(listSymFiles);
  const sig = sha256Hex(
    files
      .map((f) => {
        try {
          const st = statSync(f);
          return `${f}|${st.size}|${st.mtimeMs}`;
        } catch {
          return f;
        }
      })
      .join("\n")
  ).slice(0, 24);
  const mem = memo.get(sig);
  if (mem) return mem;

  const idxPath = safeJoin(datasheetCacheDir(), "kicad", `index-${sig}.json`);
  const cached = readJson<KicadIndexEntry[]>(idxPath, 256 * 1024 * 1024);
  if (cached && Array.isArray(cached)) {
    memo.set(sig, cached);
    return cached;
  }

  const t0 = Date.now();
  const entries: KicadIndexEntry[] = [];
  for (const f of files) {
    const lib = basename(f, ".kicad_sym");
    if (!SAFE_KEY_RE.test(lib) || lib.includes("..") || `${lib}.kicad_sym`.length > 128) continue;
    try {
      const st = statSync(f);
      if (!st.isFile() || st.size > MAX_SYM_FILE_BYTES) continue;
      const lib_ = parseKicadSymLib(readFileSync(f, "utf8"));
      for (const s of lib_.values()) entries.push(entryFromSymbol(lib, s));
    } catch (err) {
      log(`kicad index: skipping ${f}:`, err instanceof Error ? err.message : String(err));
    }
  }
  log(`kicad index: ${entries.length} symbols from ${files.length} libs in ${Date.now() - t0} ms`);
  try {
    writeJson(idxPath, entries, datasheetCacheDir(), false);
  } catch (err) {
    log("kicad index: cache write failed:", err instanceof Error ? err.message : String(err));
  }
  memo.set(sig, entries);
  return entries;
}

export function resetKicadMemo(): void {
  memo.clear();
  libCache.clear();
}

/** Simple token-overlap ranking over name/description/keywords. */
export function searchKicad(query: string, limit: number): KicadIndexEntry[] {
  const idx = loadKicadIndex();
  if (idx.length === 0) return [];
  const qn = query.toLowerCase().replace(/[^a-z0-9]+/g, "");
  const toks = query.toLowerCase().split(/[^a-z0-9.]+/).filter((t) => t.length >= 2);
  const scored: Array<{ e: KicadIndexEntry; s: number }> = [];
  for (const e of idx) {
    const nn = e.name.toLowerCase().replace(/[^a-z0-9]+/g, "");
    let s = 0;
    if (nn === qn) s += 100;
    else if (qn.length >= 4 && (qn.startsWith(nn) || nn.startsWith(qn))) s += 40;
    else if (qn.length >= 4 && nn.includes(qn)) s += 20;
    const hay = `${e.name} ${e.description} ${e.keywords} ${e.footprint}`.toLowerCase();
    for (const t of toks) if (hay.includes(t)) s += 3;
    if (s >= 6) scored.push({ e, s });
  }
  scored.sort((a, b) => b.s - a.s || a.e.name.localeCompare(b.e.name));
  return scored.slice(0, limit).map((x) => x.e);
}

// Small LRU of parsed libraries (keyed by path + size + mtime) so repeat queries don't re-parse.
const libCache = new Map<string, Map<string, ParsedKicadSymbol>>();
const LIB_CACHE_MAX = 4;
function parsedLib(file: string, size: number, mtimeMs: number): Map<string, ParsedKicadSymbol> {
  const k = `${file}|${size}|${mtimeMs}`;
  const hit = libCache.get(k);
  if (hit) {
    libCache.delete(k);
    libCache.set(k, hit);
    return hit;
  }
  const lib = parseKicadSymLib(readFileSync(file, "utf8"));
  libCache.set(k, lib);
  while (libCache.size > LIB_CACHE_MAX) libCache.delete(libCache.keys().next().value as string);
  return lib;
}

/** Parse a single symbol (pins + properties) from its library file. */
export function loadKicadSymbol(lib: string, name: string): { symbol: ParsedKicadSymbol; file: string } {
  if (!SAFE_KEY_RE.test(lib)) throw new Error(`invalid KiCad library name '${lib}'`);
  if (!name || name.length > 128 || /[\u0000-\u001f]/.test(name)) throw new Error("invalid KiCad symbol name");
  for (const dir of kicadSymbolDirs()) {
    const file = safeJoin(dir, `${lib}.kicad_sym`);
    if (!existsSync(file)) continue;
    const st = statSync(file);
    if (!st.isFile() || st.size > MAX_SYM_FILE_BYTES) continue;
    const parsed = parsedLib(file, st.size, st.mtimeMs);
    const sym = parsed.get(name) ?? Array.from(parsed.values()).find((s) => s.name.toLowerCase() === name.toLowerCase());
    if (sym) return { symbol: sym, file };
  }
  throw new Error(`KiCad symbol '${lib}:${name}' not found in ${kicadSymbolDirs().join(", ") || "(no KiCad symbol dir)"}`);
}
