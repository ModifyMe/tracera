/**
 * Unified URI resolver for `tracera-plugin-parts`:
 *   - `basic:<kind>:<pkg>:<val>` (curated JLCPCB Basic Parts table)
 *   - `lcsc:<Cxxxx>` (EasyEDA v6 JSON via `params.json`, `TRACERA_CACHE_DIR`, bundled `fixtures/`, or curated LCSC fallback)
 *   - `kicad:<Lib>:<Symbol>` & `kicad_sym:<name>` (KiCad 6/7/8/9 `.kicad_sym` paired with real `.kicad_mod` geometry!)
 *   - `kicad_mod:<Lib>:<Footprint>` (direct KiCad 5/6/7/8/9 `.kicad_mod` footprint importer!)
 *   - `pkg:<name>[:<variant>]` (parametric IPC-7351B extended packages + 80/20 verified IC catalog)
 *
 * 100% deterministic, zero network calls (fully compatible with `TRACERA_OFFLINE=1`).
 */

import { existsSync, readdirSync, readFileSync, statSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";

import { BASIC_PARTS_TABLE, resolveBasicPart } from "./basic_parts.ts";
import { type EasyEdaEnvelope, parseEasyEdaFootprint } from "./easyeda.ts";
import { listBundledKicadMods, resolveKicadModUri } from "./kicad_mod.ts";
import { listBundledKicadSymbols, resolveKicadSymUri, resolveKicadUri } from "./kicad_sym.ts";
import { EXTENDED_PACKAGE_NAMES, resolvePackageUri } from "./packages.ts";
import { type ComponentSpec, validateComponentSpec } from "./types.ts";

const THIS_DIR = dirname(fileURLToPath(import.meta.url));
export const PLUGIN_ROOT = resolve(THIS_DIR, "..");
export const FIXTURES_DIR = join(PLUGIN_ROOT, "fixtures");

const LCSC_RE = /^C\d{1,12}$/;

export function listOfflineFixtures(): string[] {
  if (!existsSync(FIXTURES_DIR)) return [];
  return readdirSync(FIXTURES_DIR)
    .filter((f) => f.endsWith(".json"))
    .map((f) => f.slice(0, -5))
    .filter((id) => LCSC_RE.test(id))
    .sort();
}

function readRegularFileUtf8(path: string): string | null {
  try {
    if (!existsSync(path)) return null;
    const st = statSync(path);
    if (!st.isFile() || st.size > 4 * 1024 * 1024) return null;
    return readFileSync(path, "utf8");
  } catch {
    return null;
  }
}

function loadLcscFromCacheOrFixtures(lcscId: string): string | null {
  // 1. Optional user/host TRACERA_CACHE_DIR (populated offline via scripts/fetch-lcsc.mjs)
  const cacheDir = process.env.TRACERA_CACHE_DIR;
  if (cacheDir && cacheDir.trim().length > 0) {
    const candidates = [
      join(cacheDir, "lcsc", `${lcscId}.json`),
      join(cacheDir, `${lcscId}.json`),
    ];
    for (const cand of candidates) {
      const text = readRegularFileUtf8(cand);
      if (text !== null) return text;
    }
  }
  // 2. Bundled offline fixture cache in `fixtures/`
  return readRegularFileUtf8(join(FIXTURES_DIR, `${lcscId}.json`));
}

export function resolveLcscUri(
  uri: string,
  params?: Record<string, unknown>
): ComponentSpec {
  const rawId = (uri.startsWith("lcsc:") ? uri.slice(5) : uri).trim().toUpperCase();
  if (!LCSC_RE.test(rawId)) {
    throw new Error(
      `invalid LCSC part code '${rawId}' (expected format like lcsc:C14663)`
    );
  }

  // 1. Inline EasyEDA v6 JSON passed via params.json or params.easyeda_json
  const inlineJson = params?.json ?? params?.easyeda_json;
  if (inlineJson !== undefined && inlineJson !== null) {
    if (typeof inlineJson === "string" || typeof inlineJson === "object") {
      return parseEasyEdaFootprint(inlineJson as EasyEdaEnvelope | string, {
        lcsc: rawId,
      });
    }
    throw new Error("params.json must be an EasyEDA v6 JSON object or JSON string");
  }

  // 2. Offline cache / bundled fixtures (EasyEDA v6 JSON)
  const cachedText = loadLcscFromCacheOrFixtures(rawId);
  if (cachedText !== null) {
    return parseEasyEdaFootprint(cachedText, { lcsc: rawId });
  }

  // 3. Fallback to curated JLCPCB Basic Parts table by exact LCSC code
  const basicMatch = BASIC_PARTS_TABLE.find((e) => e.lcsc.toUpperCase() === rawId);
  if (basicMatch) {
    return resolveBasicPart(`basic:${basicMatch.kind}:${basicMatch.pkg}:${basicMatch.val}`);
  }

  const offlineHint =
    process.env.TRACERA_OFFLINE === "1"
      ? " (TRACERA_OFFLINE=1; network disabled)"
      : " (network disabled by plugin manifest permissions)";
  throw new Error(
    `LCSC part '${rawId}' not found in offline cache or bundled fixtures${offlineHint}. ` +
      `Pre-fetch it with 'bun run scripts/fetch-lcsc.mjs ${rawId}' or pass params.json.`
  );
}

/**
 * Unwrap params supporting both flattened `{ uri, json, src, ... }` and
 * host-nested `{ uri, params: { json, src, ... } }` request shapes.
 */
function mergeExtraParams(rawParams?: Record<string, unknown>): Record<string, unknown> {
  if (!rawParams) return {};
  const nested =
    rawParams.params && typeof rawParams.params === "object" && !Array.isArray(rawParams.params)
      ? (rawParams.params as Record<string, unknown>)
      : {};
  return { ...nested, ...rawParams };
}

/**
 * Main entry point for `part/resolve`.
 */
export function resolvePartUri(
  uri: string,
  rawParams?: Record<string, unknown>
): ComponentSpec {
  if (typeof uri !== "string" || uri.trim().length === 0) {
    throw new Error("part/resolve requires a non-empty string 'uri'");
  }
  const trimmed = uri.trim();
  const params = mergeExtraParams(rawParams);

  let spec: ComponentSpec;
  if (trimmed.startsWith("basic:")) {
    spec = resolveBasicPart(trimmed);
  } else if (trimmed.startsWith("lcsc:")) {
    spec = resolveLcscUri(trimmed, params);
  } else if (trimmed.startsWith("kicad_mod:")) {
    spec = resolveKicadModUri(trimmed, params);
  } else if (trimmed.startsWith("kicad_sym:")) {
    spec = resolveKicadSymUri(trimmed, params);
  } else if (trimmed.startsWith("kicad:")) {
    spec = resolveKicadUri(trimmed, params);
  } else if (trimmed.startsWith("pkg:")) {
    spec = resolvePackageUri(trimmed, params);
  } else {
    throw new Error(
      `unsupported part URI prefix '${trimmed}' (supported: lcsc:, basic:, kicad:, kicad_mod:, kicad_sym:, pkg:)`
    );
  }

  // Optional deterministic overrides (value, refdes, dnp)
  if (typeof params.value === "string" && params.value.trim().length > 0 && !trimmed.startsWith("pkg:")) {
    spec = { ...spec, value: params.value.trim() };
  }
  if (typeof params.refdes === "string" && params.refdes.trim().length > 0) {
    spec = { ...spec, refdes: params.refdes.trim() };
  }
  if (typeof params.dnp === "boolean") {
    spec = { ...spec, dnp: params.dnp };
  }

  validateComponentSpec(spec);
  return spec;
}

export function getPluginInfoPayload(): Record<string, unknown> {
  const manifestPath = join(PLUGIN_ROOT, "tracera-plugin.json");
  const manifest = JSON.parse(readFileSync(manifestPath, "utf8")) as Record<string, unknown>;
  return {
    ...manifest,
    basic_parts_count: BASIC_PARTS_TABLE.length,
    offline_fixtures: listOfflineFixtures(),
    bundled_kicad_symbols: listBundledKicadSymbols(),
    bundled_kicad_mods: listBundledKicadMods(),
    extended_packages: [...EXTENDED_PACKAGE_NAMES],
  };
}
