/**
 * Streaming KiCad 6/7/8/9 `.kicad_sym` S-Expression Parser & Universal `.kicad_sym` + `.kicad_mod`
 * Importer (`kicad:<Lib>:<Symbol>` and `kicad_sym:<Symbol>` / `kicad_sym:<Lib>:<Symbol>`).
 *
 * Extracts:
 *  - Pin numbers, names, and electrical types across all units (`*_0_1`, `*_1_1`, ...)
 *  - `(extends "BaseSymbol")` symbol inheritance within a `.kicad_sym` library
 *  - Properties: `Value`, `Footprint`, `LCSC`, `MPN`, `Datasheet`, `Reference`
 *  - Pairs the symbol's pin names (`pin_aliases`), electrical types (`pin_type`), and `no_connect`
 *    pins (`nc_pads`) onto the REAL `.kicad_mod` geometry referenced by `Footprint` (from
 *    `params.mod_src`, `$TRACERA_CACHE_DIR/kicad_mod`, local KiCad `.pretty` libraries, or
 *    bundled offline MCU fixtures) — falling back to IPC-7351B parametric synthesis only for
 *    standard 2-row/SOT/TO/chip footprints when no `.kicad_mod` is installed!
 */

import { existsSync, readdirSync, statSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";

import {
  type LoadedKicadMod,
  type SExpr,
  MAX_KICAD_SYM_BYTES,
  MAX_KICAD_SYM_TOKENS,
  assertSafeKicadSegment,
  isSafeKicadSegment,
  parseKicadMod,
  parseKicadSExpr,
  readContainedFileUtf8,
  tryFindKicadModByName,
  tryLoadKicadModSource,
} from "./kicad_mod.ts";
import {
  buildChipSpec,
  buildDipSpec,
  buildGullwingSpec,
  buildSot223Spec,
  buildSot23Spec,
  buildTo220Spec,
  buildTo92Spec,
} from "./packages.ts";
import {
  type ComponentSpec,
  type PinType,
  makeComponentSpec,
  truncStr,
} from "./types.ts";

const THIS_DIR = dirname(fileURLToPath(import.meta.url));
const BUNDLED_SYM_DIR = resolve(THIS_DIR, "..", "fixtures", "kicad_sym");

export interface ParsedKicadPin {
  number: string;
  name: string;
  kicadType: string;
  pinType: PinType;
}

export interface ParsedKicadSymbol {
  name: string;
  extendsName: string | null;
  properties: Record<string, string>;
  pins: ParsedKicadPin[];
}

/**
 * Hardened iterative S-expression parser for KiCad `.kicad_sym`.
 * Zero external dependencies, BOM-safe, CR/LF comment-safe, bounded depth & tokens.
 */
export function parseSExpr(src: string): SExpr[] {
  return parseKicadSExpr(src, {
    maxBytes: MAX_KICAD_SYM_BYTES,
    maxTokens: MAX_KICAD_SYM_TOKENS,
    label: "KiCad .kicad_sym",
  });
}

export function mapKicadPinType(kicadType: string): PinType {
  switch (kicadType.toLowerCase()) {
    case "input":
      return "in";
    case "output":
    case "tri_state":
    case "open_collector":
    case "open_emitter":
      return "out";
    case "bidirectional":
      return "bidir";
    case "power_in":
      return "pwr_in";
    case "power_out":
      return "pwr_out";
    case "no_connect":
    case "free":
      return "nc";
    case "passive":
    case "unspecified":
    default:
      return "passive";
  }
}

function listHead(node: SExpr): string | null {
  return Array.isArray(node) && typeof node[0] === "string" ? node[0] : null;
}

/**
 * Expand KiCad 10 stacked/grouped pin numbers such as `"[1,15,38,39]"` or `"[1-4,8]"`
 * into individual physical pad numbers. Regular pin numbers pass through unchanged.
 */
export function expandKicadPinNumbers(raw: string): string[] {
  const s = raw.trim();
  if (s.length >= 3 && s.startsWith("[") && s.endsWith("]")) {
    const inner = s.slice(1, -1);
    const out: string[] = [];
    for (const part of inner.split(",")) {
      const tok = part.trim();
      if (tok.length === 0) continue;
      const rangeMatch = tok.match(/^(\d+)-(\d+)$/);
      if (rangeMatch) {
        const lo = Number.parseInt(rangeMatch[1], 10);
        const hi = Number.parseInt(rangeMatch[2], 10);
        if (hi >= lo && hi - lo <= 1024) {
          for (let k = lo; k <= hi; k++) out.push(String(k));
          continue;
        }
      }
      out.push(tok);
    }
    if (out.length > 0) return out;
  }
  return s.length > 0 ? [s] : [];
}

function collectPinsFromSymbolNode(node: SExpr[], out: Map<string, ParsedKicadPin>): void {
  for (let i = 2; i < node.length; i++) {
    const child = node[i];
    if (!Array.isArray(child)) continue;
    const head = listHead(child);
    if (head === "symbol") {
      // Nested unit symbol (e.g. LM358_0_1, LM358_1_1)
      collectPinsFromSymbolNode(child, out);
    } else if (head === "pin") {
      const kicadType = typeof child[1] === "string" ? child[1] : "passive";
      let pinName = "";
      let pinNumber = "";
      for (let j = 2; j < child.length; j++) {
        const sub = child[j];
        if (!Array.isArray(sub)) continue;
        const sh = listHead(sub);
        if (sh === "name" && typeof sub[1] === "string") pinName = sub[1];
        else if (sh === "number" && typeof sub[1] === "string") pinNumber = sub[1];
      }
      for (const expandedNum of expandKicadPinNumbers(pinNumber)) {
        if (!out.has(expandedNum)) {
          out.set(expandedNum, {
            number: expandedNum,
            name: pinName.trim(),
            kicadType,
            pinType: mapKicadPinType(kicadType),
          });
        }
      }
    }
  }
}

/**
 * Parse all top-level symbols inside a `.kicad_sym` source text (resolving `(extends ...)`).
 */
export function parseKicadSymLib(src: string): Map<string, ParsedKicadSymbol> {
  const roots = parseSExpr(src);
  const rawSyms = new Map<string, ParsedKicadSymbol>();

  const visitRoot = (node: SExpr): void => {
    if (!Array.isArray(node)) return;
    const head = listHead(node);
    if (head === "kicad_symbol_lib") {
      for (let i = 1; i < node.length; i++) {
        visitRoot(node[i]);
      }
    } else if (head === "symbol" && typeof node[1] === "string") {
      const name = node[1];
      let extendsName: string | null = null;
      const properties: Record<string, string> = {};
      const pinMap = new Map<string, ParsedKicadPin>();

      for (let i = 2; i < node.length; i++) {
        const child = node[i];
        if (!Array.isArray(child)) continue;
        const ch = listHead(child);
        if (ch === "extends" && typeof child[1] === "string") {
          extendsName = child[1];
        } else if (ch === "property" && typeof child[1] === "string" && typeof child[2] === "string") {
          properties[child[1]] = child[2];
        }
      }
      collectPinsFromSymbolNode(node, pinMap);

      const sortedPins = Array.from(pinMap.values()).sort((a, b) => {
        const na = Number.parseInt(a.number, 10);
        const nb = Number.parseInt(b.number, 10);
        if (Number.isFinite(na) && Number.isFinite(nb) && String(na) === a.number && String(nb) === b.number) {
          return na - nb;
        }
        return a.number.localeCompare(b.number);
      });

      rawSyms.set(name, {
        name,
        extendsName,
        properties,
        pins: sortedPins,
      });
    }
  };

  for (const r of roots) visitRoot(r);

  // Resolve `(extends "BaseSymbol")` inheritance (depth-bounded)
  const resolved = new Map<string, ParsedKicadSymbol>();
  const resolveOne = (name: string, depth: number): ParsedKicadSymbol | null => {
    if (depth > 8) return null;
    if (resolved.has(name)) return resolved.get(name)!;
    const sym = rawSyms.get(name);
    if (!sym) return null;
    if (!sym.extendsName) {
      resolved.set(name, sym);
      return sym;
    }
    const base = resolveOne(sym.extendsName, depth + 1);
    if (!base) {
      resolved.set(name, sym);
      return sym;
    }
    const mergedProps = { ...base.properties, ...sym.properties };
    const mergedPins = sym.pins.length > 0 ? sym.pins : base.pins;
    const out: ParsedKicadSymbol = {
      name: sym.name,
      extendsName: sym.extendsName,
      properties: mergedProps,
      pins: mergedPins,
    };
    resolved.set(name, out);
    return out;
  };

  for (const name of rawSyms.keys()) {
    resolveOne(name, 0);
  }
  return resolved;
}

/**
 * Convert KiCad symbol pin overbar syntax `~{NAME}` -> `NAME#` and clean leading `~`.
 */
function normalizeSymbolPinAlias(rawName: string): string {
  return rawName
    .replace(/~\{([^}]+)\}/g, "$1#")
    .replace(/^~+/, "")
    .trim();
}

/**
 * Safely merge a parsed `.kicad_sym` symbol's electrical pin names (`pin_aliases`),
 * electrical `pin_type`s, `nc_pads`, `value`, `lcsc`, and `mpn` onto ANY real `.kicad_mod`
 * `ComponentSpec`.
 *
 * Guarantees:
 *   - Expands duplicate footprint pad groups (e.g. pad `"41"` -> `["41", "41_2", ...]`).
 *   - Never emits a symbol pin alias equal to an existing pad ID (prevents alias hijacking).
 *   - Fails closed if any symbol pin number is missing from the footprint pads.
 */
export function mergeSymbolOntoFootprint(
  sym: ParsedKicadSymbol,
  base: ComponentSpec
): ComponentSpec {
  const padIdSet = new Set(base.pads.map((p) => p.id));
  const expandPadNum = (num: string): string[] => {
    if (base.pin_aliases[num] && base.pin_aliases[num].length > 0) {
      return base.pin_aliases[num];
    }
    if (padIdSet.has(num)) return [num];
    return [];
  };

  const missingPins: string[] = [];
  const pinTypesByPadId = new Map<string, PinType>();
  const ncSet = new Set<string>(base.nc_pads);
  const aliasGroups = new Map<string, string[]>();

  // Collect all physical pad IDs + raw pad numbers to block alias hijacking
  const forbiddenAliasKeys = new Set<string>(padIdSet);
  for (const k of Object.keys(base.pin_aliases)) {
    forbiddenAliasKeys.add(k);
  }

  for (const pin of sym.pins) {
    const targets = expandPadNum(pin.number);
    if (targets.length === 0) {
      missingPins.push(`${pin.number}(${pin.name || "~"})`);
      continue;
    }
    for (const pid of targets) {
      pinTypesByPadId.set(pid, pin.pinType);
      if (pin.pinType === "nc") {
        ncSet.add(pid);
      }
    }
    const cleanName = normalizeSymbolPinAlias(pin.name);
    if (
      cleanName.length > 0 &&
      cleanName !== "~" &&
      cleanName.toUpperCase() !== "NC" &&
      cleanName !== pin.number &&
      !forbiddenAliasKeys.has(cleanName)
    ) {
      const list = aliasGroups.get(cleanName) ?? [];
      for (const pid of targets) {
        if (!list.includes(pid)) list.push(pid);
      }
      aliasGroups.set(cleanName, list);
    }
  }

  if (missingPins.length > 0) {
    throw new Error(
      `KiCad symbol '${sym.name}' references pad(s) [${missingPins.slice(0, 8).join(", ")}${missingPins.length > 8 ? ", ..." : ""}] not present in footprint '${base.footprint_name}' (${base.pads.length} pads); refusing to drop pins.`
    );
  }

  const mergedAliases: Record<string, string[]> = { ...base.pin_aliases };
  for (const [k, v] of aliasGroups.entries()) {
    if (v.length > 0) {
      mergedAliases[truncStr(k)] = v;
    }
  }

  const pads = base.pads.map((p) => {
    const pt = pinTypesByPadId.get(p.id);
    return pt ? { ...p, pin_type: pt } : p;
  });

  const lcsc =
    sym.properties["LCSC"] ??
    sym.properties["LCSC Part"] ??
    sym.properties["Supplier Part"] ??
    base.lcsc ??
    null;
  const mpn =
    sym.properties["MPN"] ??
    sym.properties["Manufacturer_Part_Number"] ??
    sym.properties["Manf#"] ??
    base.mpn ??
    null;
  const value = sym.properties["Value"] || sym.name || base.value;

  return makeComponentSpec({
    ...base,
    value,
    lcsc: lcsc && lcsc.trim().length > 0 ? lcsc.trim() : null,
    mpn: mpn && mpn.trim().length > 0 ? mpn.trim() : null,
    pads,
    pin_aliases: mergedAliases,
    nc_pads: Array.from(ncSet),
  });
}

function tryResolveRealFootprintForSymbol(
  sym: ParsedKicadSymbol,
  params?: Record<string, unknown>
): ComponentSpec | null {
  const inlineMod =
    typeof params?.mod_src === "string"
      ? params.mod_src
      : typeof params?.footprint_src === "string"
        ? params.footprint_src
        : null;
  if (inlineMod !== null) {
    const allowOverhang =
      typeof params?.allow_edge_overhang === "boolean" ? params.allow_edge_overhang : undefined;
    return parseKicadMod(inlineMod, { allow_edge_overhang: allowOverhang });
  }

  const fpOverride =
    typeof params?.footprint === "string"
      ? params.footprint.trim()
      : typeof params?.fp === "string"
        ? params.fp.trim()
        : "";
  const rawFpRef = fpOverride || (sym.properties["Footprint"] ?? "").trim();
  if (rawFpRef.length === 0) return null;

  const stripped = rawFpRef.startsWith("kicad_mod:") ? rawFpRef.slice("kicad_mod:".length).trim() : rawFpRef;
  const colonIdx = stripped.indexOf(":");
  let loaded: LoadedKicadMod | null = null;
  if (colonIdx !== -1) {
    const fpLib = stripped.slice(0, colonIdx).trim();
    const fpName = stripped.slice(colonIdx + 1).trim();
    if (isSafeKicadSegment(fpLib.replace(/\.pretty$/i, "")) && isSafeKicadSegment(fpName.replace(/\.kicad_mod$/i, ""))) {
      loaded = tryLoadKicadModSource(fpLib, fpName);
    }
  } else if (isSafeKicadSegment(stripped.replace(/\.kicad_mod$/i, ""))) {
    loaded = tryFindKicadModByName(stripped);
  }

  if (!loaded) return null;
  const allowOverhang =
    typeof params?.allow_edge_overhang === "boolean" ? params.allow_edge_overhang : undefined;
  return parseKicadMod(loaded.source, {
    lib: loaded.lib,
    allow_edge_overhang: allowOverhang,
  });
}

function buildGeometryForSymbol(
  sym: ParsedKicadSymbol,
  params?: Record<string, unknown>,
  symLibHint?: string
): ComponentSpec {
  // 1. Prefer real `.kicad_mod` geometry (inline mod_src, footprint override, cache, local KiCad, bundled)
  const realFootprint = tryResolveRealFootprintForSymbol(sym, params);
  if (realFootprint) {
    return mergeSymbolOntoFootprint(sym, realFootprint);
  }

  // If caller explicitly passed `footprint=` override that wasn't found as `.kicad_mod`, fail clearly!
  const fpOverride =
    typeof params?.footprint === "string"
      ? params.footprint.trim()
      : typeof params?.fp === "string"
        ? params.fp.trim()
        : "";
  const fpProp = fpOverride || (sym.properties["Footprint"] ?? "");
  const fpClean = fpProp.includes(":") ? fpProp.split(":").pop()! : fpProp;
  const fpLower = fpClean.toLowerCase();
  const pinCount = Math.max(2, sym.pins.length);
  const evenPins = pinCount % 2 === 0 ? pinCount : pinCount + 1;

  const pinTypes: Record<string, PinType> = {};
  const ncPads: string[] = [];
  const aliasGroups = new Map<string, string[]>();

  for (const pin of sym.pins) {
    pinTypes[pin.number] = pin.pinType;
    if (pin.pinType === "nc") {
      ncPads.push(pin.number);
    }
    const cleanName = normalizeSymbolPinAlias(pin.name);
    if (cleanName.length > 0 && cleanName !== "~" && cleanName !== pin.number) {
      const list = aliasGroups.get(cleanName) ?? [];
      if (!list.includes(pin.number)) list.push(pin.number);
      aliasGroups.set(cleanName, list);
    }
  }

  const pinAliases: Record<string, string[]> = {};
  for (const [k, v] of aliasGroups.entries()) {
    pinAliases[truncStr(k)] = v;
  }

  const lcsc =
    sym.properties["LCSC"] ??
    sym.properties["LCSC Part"] ??
    sym.properties["Supplier Part"] ??
    null;
  const mpn =
    sym.properties["MPN"] ??
    sym.properties["Manufacturer_Part_Number"] ??
    sym.properties["Manf#"] ??
    null;
  const value = sym.properties["Value"] || sym.name;

  const fpTrimmed = fpClean.trim();
  if (fpTrimmed.length === 0) {
    throw new Error(
      `KiCad symbol '${sym.name}' has no Footprint property; refusing to fabricate a default SOIC/SOT-23 footprint. Pass footprint="kicad_mod:<Lib>:<Fp>", mod_src="...", or use lcsc:/pkg:/kicad_mod_file().`
    );
  }

  const hasExposedPad = /(?:^|[-_])1?ep(?:$|[-_0-9])/i.test(fpLower) || fpLower.includes("epad");

  let base: ComponentSpec;
  if (/(?:^|[^a-z])dip[-_]?(\d+)(?!\d)/i.test(fpLower)) {
    const m = fpLower.match(/(?:^|[^a-z])dip[-_]?(\d+)(?!\d)/i);
    const n = m ? Math.max(4, Number.parseInt(m[1], 10)) : Math.max(4, evenPins);
    const wide = fpLower.includes("w15.24") || n >= 32;
    base = buildDipSpec(n, wide, { footprint_name: fpTrimmed || `DIP-${n}` });
  } else if (!hasExposedPad && /(?:^|[^a-z])tssop[-_]?(\d+)(?!\d)/i.test(fpLower)) {
    const m = fpLower.match(/(?:^|[^a-z])tssop[-_]?(\d+)(?!\d)/i);
    const n = m ? Number.parseInt(m[1], 10) : Math.max(8, evenPins);
    base = buildGullwingSpec("TSSOP", n, 650_000, 4_400_000, { footprint_name: fpTrimmed || `TSSOP-${n}` });
  } else if (!hasExposedPad && /(?:^|[^a-z])ssop[-_]?(\d+)(?!\d)/i.test(fpLower)) {
    const m = fpLower.match(/(?:^|[^a-z])ssop[-_]?(\d+)(?!\d)/i);
    const n = m ? Number.parseInt(m[1], 10) : Math.max(8, evenPins);
    base = buildGullwingSpec("SSOP", n, 650_000, 5_300_000, { footprint_name: fpTrimmed || `SSOP-${n}` });
  } else if (!hasExposedPad && /(?:^|[^a-z])soic[-_]?(\d+)(?!\d)/i.test(fpLower)) {
    const m = fpLower.match(/(?:^|[^a-z])soic[-_]?(\d+)(?!\d)/i);
    const n = m ? Number.parseInt(m[1], 10) : Math.max(8, evenPins);
    const wide = fpLower.includes("7.5mm") || n >= 18;
    base = buildGullwingSpec("SOIC", n, 1_270_000, wide ? 7_500_000 : 3_900_000, {
      footprint_name: fpTrimmed || `SOIC-${n}`,
    });
  } else if (/(?:^|[^a-z])sot[-_]?223(?:$|[^0-9])/i.test(fpLower)) {
    base = buildSot223Spec({ footprint_name: fpTrimmed || "SOT-223" });
  } else if (/(?:^|[^a-z])sot[-_]?23[-_]?6(?:$|[^0-9])/i.test(fpLower)) {
    base = buildSot23Spec(6, { footprint_name: fpTrimmed || "SOT-23-6" });
  } else if (/(?:^|[^a-z])sot[-_]?23[-_]?5(?:$|[^0-9])/i.test(fpLower)) {
    base = buildSot23Spec(5, { footprint_name: fpTrimmed || "SOT-23-5" });
  } else if (/(?:^|[^a-z])sot[-_]?23(?:[-_]?3)?(?:$|[^0-9])/i.test(fpLower)) {
    base = buildSot23Spec(3, { footprint_name: fpTrimmed || "SOT-23-3" });
  } else if (/(?:^|[^a-z])to[-_]?220(?:$|[^0-9])/i.test(fpLower)) {
    base = buildTo220Spec(value);
  } else if (/(?:^|[^a-z])to[-_]?92(?:$|[^0-9])/i.test(fpLower)) {
    base = buildTo92Spec(undefined, value);
  } else if (/(?:^|[^0-9])0603(?:$|[^0-9])/i.test(fpLower) && pinCount === 2) {
    base = buildChipSpec("res", "0603", value, { footprint_name: fpTrimmed || "R_0603" });
  } else if (/(?:^|[^0-9])0402(?:$|[^0-9])/i.test(fpLower) && pinCount === 2) {
    base = buildChipSpec("res", "0402", value, { footprint_name: fpTrimmed || "R_0402" });
  } else if (/(?:^|[^0-9])0805(?:$|[^0-9])/i.test(fpLower) && pinCount === 2) {
    base = buildChipSpec("res", "0805", value, { footprint_name: fpTrimmed || "R_0805" });
  } else {
    const fetchTarget = symLibHint ? `${symLibHint}:${sym.name}` : `kicad_mod:${fpProp}`;
    throw new Error(
      `KiCad symbol '${sym.name}' references footprint '${fpProp}' which was not found as a .kicad_mod in $TRACERA_CACHE_DIR/kicad_mod, local KiCad libraries, or bundled fixtures; refusing to fabricate a substitute SOIC/SOT-23 footprint. ` +
        `Fetch it with: bun run plugins/tracera-plugin-parts/scripts/fetch-kicad.ts ${fetchTarget} ` +
        `(or pass mod_src="...", or use lcsc:/pkg:/kicad_mod_file()).`
    );
  }

  if (sym.pins.length > base.pads.length) {
    throw new Error(
      `KiCad symbol '${sym.name}' has ${sym.pins.length} pins but synthesized footprint '${fpProp}' only has ${base.pads.length} pads; refusing to drop pins.`
    );
  }

  // Re-map pad IDs if symbol uses non-numeric pin numbers (e.g. A1, K, G, D, S)
  const pads = base.pads.map((p, idx) => {
    const directType = pinTypes[p.id];
    if (directType) {
      return { ...p, pin_type: directType };
    }
    const symPin = sym.pins[idx];
    if (symPin && !base.pads.some((other) => other.id === symPin.number)) {
      return { ...p, id: symPin.number, pin_type: symPin.pinType };
    }
    return p;
  });

  return makeComponentSpec({
    ...base,
    footprint_name: fpClean || base.footprint_name,
    value,
    lcsc: lcsc && lcsc.trim().length > 0 ? lcsc.trim() : null,
    mpn: mpn && mpn.trim().length > 0 ? mpn.trim() : null,
    pads,
    pin_aliases: pinAliases,
    nc_pads: ncPads,
  });
}

// ---------------------------------------------------------------------------
// Sandboxed Local / Cache / Bundled `.kicad_sym` Library Discovery
// ---------------------------------------------------------------------------

function splitDirList(raw: string | undefined): string[] {
  if (!raw || raw.trim().length === 0) return [];
  const delim = process.platform === "win32" ? ";" : ":";
  return raw
    .split(delim)
    .map((s) => s.trim())
    .filter((s) => s.length > 0);
}

/**
 * Ordered list of existing `.kicad_sym` root directories:
 *   1. `$TRACERA_CACHE_DIR/kicad_sym`
 *   2. `$TRACERA_KICAD_SYM_DIR`, `$KICAD_SYMBOL_DIR`, `$KICAD9/8/7_SYMBOL_DIR`
 *   3. System KiCad defaults (`/usr/share/kicad/symbols`, `/usr/local/share/kicad/symbols`)
 *      unless `TRACERA_NO_SYSTEM_KICAD=1`
 *   4. Bundled offline fixtures (`plugins/tracera-plugin-parts/fixtures/kicad_sym`)
 */
export function kicadSymbolDirs(): string[] {
  const candidates: string[] = [];
  const cacheDir = process.env.TRACERA_CACHE_DIR?.trim();
  if (cacheDir) {
    candidates.push(join(cacheDir, "kicad_sym"));
  }
  candidates.push(
    ...splitDirList(process.env.TRACERA_KICAD_SYM_DIR),
    ...splitDirList(process.env.KICAD_SYMBOL_DIR),
    ...splitDirList(process.env.KICAD9_SYMBOL_DIR),
    ...splitDirList(process.env.KICAD8_SYMBOL_DIR),
    ...splitDirList(process.env.KICAD7_SYMBOL_DIR)
  );
  if (process.env.TRACERA_NO_SYSTEM_KICAD !== "1") {
    candidates.push("/usr/share/kicad/symbols", "/usr/local/share/kicad/symbols");
  }
  candidates.push(BUNDLED_SYM_DIR);

  const out: string[] = [];
  for (const d of candidates) {
    try {
      if (existsSync(d) && statSync(d).isDirectory()) {
        const resolved = resolve(d);
        if (!out.includes(resolved)) out.push(resolved);
      }
    } catch {
      // Ignore
    }
  }
  return out;
}

function findSymbolInMap(lib: Map<string, ParsedKicadSymbol>, symName: string): ParsedKicadSymbol | null {
  const exact = lib.get(symName);
  if (exact) return exact;
  const lower = symName.toLowerCase();
  for (const [k, v] of lib.entries()) {
    if (k.toLowerCase() === lower) return v;
  }
  if (symName === "*" && lib.size > 0) {
    return lib.values().next().value ?? null;
  }
  return null;
}

export function tryLoadKicadSymbolFromLib(
  libName: string,
  symName: string
): { symbol: ParsedKicadSymbol; lib: string } | null {
  const safeLib = assertSafeKicadSegment(libName.replace(/\.(kicad_sym|kicad_symdir)$/i, ""), "symbol library");
  const safeSym = isSafeKicadSegment(symName) ? symName : null;

  for (const root of kicadSymbolDirs()) {
    // 1. KiCad 10 per-symbol directory layout: `<root>/<Lib>.kicad_symdir/<Symbol>.kicad_sym`
    if (safeSym) {
      const symDirText = readContainedFileUtf8(
        root,
        [`${safeLib}.kicad_symdir`, `${safeSym}.kicad_sym`],
        MAX_KICAD_SYM_BYTES
      );
      if (symDirText !== null) {
        const parsed = parseKicadSymLib(symDirText);
        let hit = findSymbolInMap(parsed, symName);
        // Resolve cross-file `(extends "Base")` inside the same `.kicad_symdir` (depth-bounded)
        if (hit && hit.extendsName && !parsed.has(hit.extendsName) && hit.pins.length === 0) {
          let baseSym: ParsedKicadSymbol | null = null;
          let nextExt: string | null = hit.extendsName;
          const chain: ParsedKicadSymbol[] = [hit];
          for (let d = 0; d < 8 && nextExt && isSafeKicadSegment(nextExt); d++) {
            const baseText = readContainedFileUtf8(
              root,
              [`${safeLib}.kicad_symdir`, `${nextExt}.kicad_sym`],
              MAX_KICAD_SYM_BYTES
            );
            if (!baseText) break;
            const baseMap = parseKicadSymLib(baseText);
            const found = findSymbolInMap(baseMap, nextExt);
            if (!found) break;
            chain.push(found);
            if (found.pins.length > 0 || !found.extendsName) {
              baseSym = found;
              break;
            }
            nextExt = found.extendsName;
          }
          if (baseSym) {
            let mergedProps: Record<string, string> = {};
            for (let k = chain.length - 1; k >= 0; k--) {
              mergedProps = { ...mergedProps, ...chain[k].properties };
            }
            hit = {
              name: hit.name,
              extendsName: hit.extendsName,
              properties: mergedProps,
              pins: baseSym.pins,
            };
          }
        }
        if (hit) return { symbol: hit, lib: safeLib };
      }
    }

    // 2. KiCad 6/7/8/9 monolithic library layout: `<root>/<Lib>.kicad_sym`
    const text = readContainedFileUtf8(root, [`${safeLib}.kicad_sym`], MAX_KICAD_SYM_BYTES);
    if (text === null) continue;
    const parsed = parseKicadSymLib(text);
    const hit = findSymbolInMap(parsed, symName);
    if (hit) return { symbol: hit, lib: safeLib };
  }
  return null;
}

// ---------------------------------------------------------------------------
// Bundled Offline Common KiCad 8 `.kicad_sym` Library (LM358, NE555, MCP2515, etc.)
// ---------------------------------------------------------------------------

export const BUNDLED_KICAD_SYM_LIB = `(kicad_symbol_lib
  (version 20231120)
  (generator "tracera_plugin_parts")
  (symbol "LM358"
    (property "Reference" "U" (at 0 5.08 0))
    (property "Value" "LM358" (at 0 -5.08 0))
    (property "Footprint" "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm" (at 0 0 0))
    (property "LCSC" "C7950" (at 0 0 0))
    (property "MPN" "LM358DR" (at 0 0 0))
    (symbol "LM358_1_1"
      (pin output line (at 7.62 0 180) (length 2.54) (name "OUT1" (effects)) (number "1" (effects)))
      (pin input line (at -7.62 -2.54 0) (length 2.54) (name "IN1-" (effects)) (number "2" (effects)))
      (pin input line (at -7.62 2.54 0) (length 2.54) (name "IN1+" (effects)) (number "3" (effects)))
    )
    (symbol "LM358_2_1"
      (pin input line (at -7.62 2.54 0) (length 2.54) (name "IN2+" (effects)) (number "5" (effects)))
      (pin input line (at -7.62 -2.54 0) (length 2.54) (name "IN2-" (effects)) (number "6" (effects)))
      (pin output line (at 7.62 0 180) (length 2.54) (name "OUT2" (effects)) (number "7" (effects)))
    )
    (symbol "LM358_3_1"
      (pin power_in line (at 0 -7.62 90) (length 2.54) (name "GND" (effects)) (number "4" (effects)))
      (pin power_in line (at 0 7.62 270) (length 2.54) (name "VCC" (effects)) (number "8" (effects)))
    )
  )
  (symbol "TL072"
    (extends "LM358")
    (property "Value" "TL072" (at 0 -5.08 0))
    (property "LCSC" "C6962" (at 0 0 0))
    (property "MPN" "TL072CDR" (at 0 0 0))
  )
  (symbol "NE555"
    (property "Reference" "U" (at 0 10.16 0))
    (property "Value" "NE555" (at 0 -10.16 0))
    (property "Footprint" "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm" (at 0 0 0))
    (property "LCSC" "C46749" (at 0 0 0))
    (property "MPN" "NE555DR" (at 0 0 0))
    (symbol "NE555_1_1"
      (pin power_in line (at 0 -12.7 90) (length 2.54) (name "GND" (effects)) (number "1" (effects)))
      (pin input line (at -10.16 -2.54 0) (length 2.54) (name "TR" (effects)) (number "2" (effects)))
      (pin output line (at 10.16 0 180) (length 2.54) (name "Q" (effects)) (number "3" (effects)))
      (pin input line (at -2.54 12.7 270) (length 2.54) (name "R" (effects)) (number "4" (effects)))
      (pin input line (at 10.16 -5.08 180) (length 2.54) (name "CV" (effects)) (number "5" (effects)))
      (pin input line (at -10.16 2.54 0) (length 2.54) (name "THR" (effects)) (number "6" (effects)))
      (pin input line (at -10.16 5.08 0) (length 2.54) (name "DIS" (effects)) (number "7" (effects)))
      (pin power_in line (at 2.54 12.7 270) (length 2.54) (name "VCC" (effects)) (number "8" (effects)))
    )
  )
  (symbol "MCP2515"
    (property "Reference" "U" (at 0 15.24 0))
    (property "Value" "MCP2515" (at 0 -15.24 0))
    (property "Footprint" "Package_SO:SOIC-18W_7.5x11.6mm_P1.27mm" (at 0 0 0))
    (property "LCSC" "C7447" (at 0 0 0))
    (property "MPN" "MCP2515-I/SO" (at 0 0 0))
    (symbol "MCP2515_1_1"
      (pin output line (at -12.7 10.16 0) (length 2.54) (name "TXCAN" (effects)) (number "1" (effects)))
      (pin input line (at -12.7 7.62 0) (length 2.54) (name "RXCAN" (effects)) (number "2" (effects)))
      (pin output line (at -12.7 5.08 0) (length 2.54) (name "CLKOUT" (effects)) (number "3" (effects)))
      (pin input line (at -12.7 2.54 0) (length 2.54) (name "~{TX0RTS}" (effects)) (number "4" (effects)))
      (pin input line (at -12.7 0 0) (length 2.54) (name "~{TX1RTS}" (effects)) (number "5" (effects)))
      (pin input line (at -12.7 -2.54 0) (length 2.54) (name "~{TX2RTS}" (effects)) (number "6" (effects)))
      (pin output line (at -12.7 -5.08 0) (length 2.54) (name "OSC2" (effects)) (number "7" (effects)))
      (pin input line (at -12.7 -7.62 0) (length 2.54) (name "OSC1" (effects)) (number "8" (effects)))
      (pin power_in line (at 0 -15.24 90) (length 2.54) (name "VSS" (effects)) (number "9" (effects)))
      (pin output line (at 12.7 -7.62 180) (length 2.54) (name "~{RX1BF}" (effects)) (number "10" (effects)))
      (pin output line (at 12.7 -5.08 180) (length 2.54) (name "~{RX0BF}" (effects)) (number "11" (effects)))
      (pin output line (at 12.7 -2.54 180) (length 2.54) (name "~{INT}" (effects)) (number "12" (effects)))
      (pin input line (at 12.7 0 180) (length 2.54) (name "SCK" (effects)) (number "13" (effects)))
      (pin input line (at 12.7 2.54 180) (length 2.54) (name "SI" (effects)) (number "14" (effects)))
      (pin output line (at 12.7 5.08 180) (length 2.54) (name "SO" (effects)) (number "15" (effects)))
      (pin input line (at 12.7 7.62 180) (length 2.54) (name "~{CS}" (effects)) (number "16" (effects)))
      (pin input line (at 12.7 10.16 180) (length 2.54) (name "~{RESET}" (effects)) (number "17" (effects)))
      (pin power_in line (at 0 15.24 270) (length 2.54) (name "VDD" (effects)) (number "18" (effects)))
    )
  )
  (symbol "LM7805"
    (property "Reference" "U" (at 0 5.08 0))
    (property "Value" "LM7805" (at 0 -5.08 0))
    (property "Footprint" "Package_TO_SOT_THT:TO-220-3_Vertical" (at 0 0 0))
    (property "LCSC" "C7611" (at 0 0 0))
    (property "MPN" "L7805CV" (at 0 0 0))
    (symbol "LM7805_1_1"
      (pin power_in line (at -7.62 0 0) (length 2.54) (name "VI" (effects)) (number "1" (effects)))
      (pin power_in line (at 0 -5.08 90) (length 2.54) (name "GND" (effects)) (number "2" (effects)))
      (pin power_out line (at 7.62 0 180) (length 2.54) (name "VO" (effects)) (number "3" (effects)))
    )
  )
  (symbol "ATmega328P"
    (property "Reference" "U" (at 0 20.32 0))
    (property "Value" "ATmega328P" (at 0 -20.32 0))
    (property "Footprint" "Package_DIP:DIP-28_W7.62mm" (at 0 0 0))
    (property "MPN" "ATMEGA328P-PU" (at 0 0 0))
    (symbol "ATmega328P_1_1"
      (pin bidirectional line (at -12.7 15.24 0) (length 2.54) (name "PC6_RESET" (effects)) (number "1" (effects)))
      (pin bidirectional line (at -12.7 12.7 0) (length 2.54) (name "PD0_RXD" (effects)) (number "2" (effects)))
      (pin bidirectional line (at -12.7 10.16 0) (length 2.54) (name "PD1_TXD" (effects)) (number "3" (effects)))
      (pin bidirectional line (at -12.7 7.62 0) (length 2.54) (name "PD2" (effects)) (number "4" (effects)))
      (pin bidirectional line (at -12.7 5.08 0) (length 2.54) (name "PD3" (effects)) (number "5" (effects)))
      (pin bidirectional line (at -12.7 2.54 0) (length 2.54) (name "PD4" (effects)) (number "6" (effects)))
      (pin power_in line (at 0 20.32 270) (length 2.54) (name "VCC" (effects)) (number "7" (effects)))
      (pin power_in line (at 0 -20.32 90) (length 2.54) (name "GND" (effects)) (number "8" (effects)))
      (pin bidirectional line (at -12.7 -2.54 0) (length 2.54) (name "PB6_XTAL1" (effects)) (number "9" (effects)))
      (pin bidirectional line (at -12.7 -5.08 0) (length 2.54) (name "PB7_XTAL2" (effects)) (number "10" (effects)))
      (pin bidirectional line (at -12.7 -7.62 0) (length 2.54) (name "PD5" (effects)) (number "11" (effects)))
      (pin bidirectional line (at -12.7 -10.16 0) (length 2.54) (name "PD6" (effects)) (number "12" (effects)))
      (pin bidirectional line (at -12.7 -12.7 0) (length 2.54) (name "PD7" (effects)) (number "13" (effects)))
      (pin bidirectional line (at -12.7 -15.24 0) (length 2.54) (name "PB0" (effects)) (number "14" (effects)))
      (pin bidirectional line (at 12.7 -15.24 180) (length 2.54) (name "PB1" (effects)) (number "15" (effects)))
      (pin bidirectional line (at 12.7 -12.7 180) (length 2.54) (name "PB2_SS" (effects)) (number "16" (effects)))
      (pin bidirectional line (at 12.7 -10.16 180) (length 2.54) (name "PB3_MOSI" (effects)) (number "17" (effects)))
      (pin bidirectional line (at 12.7 -7.62 180) (length 2.54) (name "PB4_MISO" (effects)) (number "18" (effects)))
      (pin bidirectional line (at 12.7 -5.08 180) (length 2.54) (name "PB5_SCK" (effects)) (number "19" (effects)))
      (pin power_in line (at 2.54 20.32 270) (length 2.54) (name "AVCC" (effects)) (number "20" (effects)))
      (pin passive line (at 12.7 0 180) (length 2.54) (name "AREF" (effects)) (number "21" (effects)))
      (pin power_in line (at 2.54 -20.32 90) (length 2.54) (name "GND" (effects)) (number "22" (effects)))
      (pin bidirectional line (at 12.7 2.54 180) (length 2.54) (name "PC0" (effects)) (number "23" (effects)))
      (pin bidirectional line (at 12.7 5.08 180) (length 2.54) (name "PC1" (effects)) (number "24" (effects)))
      (pin bidirectional line (at 12.7 7.62 180) (length 2.54) (name "PC2" (effects)) (number "25" (effects)))
      (pin bidirectional line (at 12.7 10.16 180) (length 2.54) (name "PC3" (effects)) (number "26" (effects)))
      (pin bidirectional line (at 12.7 12.7 180) (length 2.54) (name "PC4_SDA" (effects)) (number "27" (effects)))
      (pin bidirectional line (at 12.7 15.24 180) (length 2.54) (name "PC5_SCL" (effects)) (number "28" (effects)))
    )
  )
)`;

let cachedBundledLib: Map<string, ParsedKicadSymbol> | null = null;

function getBundledLib(): Map<string, ParsedKicadSymbol> {
  if (!cachedBundledLib) {
    cachedBundledLib = parseKicadSymLib(BUNDLED_KICAD_SYM_LIB);
  }
  return cachedBundledLib;
}

export function listBundledKicadSymbols(): string[] {
  const out = new Set<string>(getBundledLib().keys());
  if (existsSync(BUNDLED_SYM_DIR)) {
    for (const f of readdirSync(BUNDLED_SYM_DIR).sort()) {
      if (!f.endsWith(".kicad_sym")) continue;
      const lib = f.slice(0, -10);
      if (!isSafeKicadSegment(lib)) continue;
      const text = readContainedFileUtf8(BUNDLED_SYM_DIR, [f], MAX_KICAD_SYM_BYTES);
      if (!text) continue;
      for (const name of parseKicadSymLib(text).keys()) {
        out.add(`${lib}:${name}`);
      }
    }
  }
  return Array.from(out).sort();
}

/**
 * Resolve `kicad_sym:<name>`, `kicad_sym:<Lib>:<Symbol>`, or `kicad:<Lib>:<Symbol>`.
 */
export function resolveKicadSymUri(
  uri: string,
  params?: Record<string, unknown>
): ComponentSpec {
  const rawBody = uri.startsWith("kicad_sym:")
    ? uri.slice("kicad_sym:".length).trim()
    : uri.startsWith("kicad:")
      ? uri.slice("kicad:".length).trim()
      : uri.trim();
  if (rawBody.length === 0) {
    throw new Error(
      "kicad:/kicad_sym: URI requires '<Lib>:<Symbol>' or '<Symbol>' (e.g. kicad:RF_Module:ESP32-C3-MINI-1 or kicad_sym:LM358)"
    );
  }

  const src = typeof params?.src === "string" ? params.src : null;
  const colonIdx = rawBody.indexOf(":");

  if (src !== null) {
    const lib = parseKicadSymLib(src);
    const symName = colonIdx !== -1 ? rawBody.slice(colonIdx + 1).trim() : rawBody;
    const found = findSymbolInMap(lib, symName);
    if (!found) {
      throw new Error(
        `KiCad symbol '${symName}' not found in params.src (available: ${Array.from(lib.keys()).sort().join(", ")})`
      );
    }
    return buildGeometryForSymbol(found, params, colonIdx !== -1 ? rawBody.slice(0, colonIdx).trim() : undefined);
  }

  if (colonIdx !== -1) {
    const libName = rawBody.slice(0, colonIdx).trim();
    const symName = rawBody.slice(colonIdx + 1).trim();
    if (libName.length === 0 || symName.length === 0 || symName.includes(":")) {
      throw new Error(`invalid KiCad symbol URI '${uri}' (expected kicad:<Lib>:<Symbol>)`);
    }
    const loaded = tryLoadKicadSymbolFromLib(libName, symName);
    if (loaded) {
      return buildGeometryForSymbol(loaded.symbol, params, loaded.lib);
    }
    throw new Error(
      `KiCad symbol '${libName}:${symName}' not found in $TRACERA_CACHE_DIR/kicad_sym, local KiCad libraries, or bundled fixtures. ` +
        `Fetch both symbol & footprint with: bun run plugins/tracera-plugin-parts/scripts/fetch-kicad.ts ${libName}:${symName} ` +
        `(or call tracera-mcp-datasheets cache_for_tracera(part_id="kicad:${libName}:${symName}")).`
    );
  }

  // Bare symbol name: search inline bundled lib first, then bundled fixture `.kicad_sym` files
  const inlineHit = findSymbolInMap(getBundledLib(), rawBody);
  if (inlineHit) {
    return buildGeometryForSymbol(inlineHit, params);
  }

  if (existsSync(BUNDLED_SYM_DIR)) {
    for (const f of readdirSync(BUNDLED_SYM_DIR).sort()) {
      if (!f.endsWith(".kicad_sym")) continue;
      const libName = f.slice(0, -10);
      if (!isSafeKicadSegment(libName)) continue;
      const text = readContainedFileUtf8(BUNDLED_SYM_DIR, [f], MAX_KICAD_SYM_BYTES);
      if (!text) continue;
      const hit = findSymbolInMap(parseKicadSymLib(text), rawBody);
      if (hit) {
        return buildGeometryForSymbol(hit, params, libName);
      }
    }
  }

  throw new Error(
    `KiCad symbol '${rawBody}' not found (bundled: ${listBundledKicadSymbols().join(", ")}). ` +
      `For official KiCad libraries, use 'kicad:<Lib>:<Symbol>' and fetch with: bun run plugins/tracera-plugin-parts/scripts/fetch-kicad.ts <Lib>:<Symbol>.`
  );
}

export const resolveKicadUri = resolveKicadSymUri;
