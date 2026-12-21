/**
 * The 3 MCP tools: resolve_part, query_datasheet, cache_for_tracera.
 */

import { existsSync, readFileSync, readdirSync } from "node:fs";
import { isAbsolute, join, resolve } from "node:path";

import { parseEasyEdaFootprint } from "../../tracera-plugin-parts/src/easyeda.ts";
import {
  MAX_KICAD_MOD_BYTES,
  assertSafeKicadSegment,
  parseKicadMod,
  tryLoadKicadModSource,
} from "../../tracera-plugin-parts/src/kicad_mod.ts";
import {
  mergeSymbolOntoFootprint,
  parseKicadSymLib,
} from "../../tracera-plugin-parts/src/kicad_sym.ts";
import { validateComponentSpec } from "../../tracera-plugin-parts/src/types.ts";
import { LCSC_RE, atomicWrite, normalizeLcsc, readJson, safeJoin } from "./cache.ts";
import { FIXTURES_DIR, datasheetCacheDir, isOffline, traceraHostPartsCacheDir, traceraPartsCacheDir } from "./config.ts";
import { PDF_MAX_BYTES, assertSafeUrl, safeFetch } from "./net.ts";
import { type PagesResult, getDatasheetPages } from "./pdf.ts";
import { type CardPin, type Snippet, groupByName, pinTableLine, summarizePins, traceraSnippet, unsafeAliasReason } from "./pins.ts";
import { estimateTokens, retrieve, trimToTokens } from "./retrieval.ts";
import {
  EASYEDA_ATTRIBUTION,
  type EasyEdaPartInfo,
  extractPartInfo,
  footprintDataStr,
  getEasyEdaComponent,
} from "./sources/easyeda.ts";
import { firstPrice, lcscCode, searchJlc } from "./sources/jlcsearch.ts";
import { type KicadIndexEntry, loadKicadSymbol, searchKicad } from "./sources/kicad.ts";
import { type LcscDetail, getLcscDetail } from "./sources/lcsc.ts";

export interface ToolResult {
  content: Array<{ type: "text"; text: string }>;
  isError?: boolean;
}

export const DEFAULT_MAX_TOKENS = 900;
export const HARD_MAX_TOKENS = 2000;
const MIN_MAX_TOKENS = 150;

function errMsg(err: unknown): string {
  return err instanceof Error ? err.message : String(err);
}

function text(t: string, isError = false): ToolResult {
  return isError ? { content: [{ type: "text", text: t }], isError: true } : { content: [{ type: "text", text: t }] };
}

function oneLine(s: string, max: number): string {
  const c = s.replace(/\s+/g, " ").trim();
  return c.length > max ? `${c.slice(0, max - 1)}…` : c;
}

function normPkg(s: string): string {
  return s.toLowerCase().replace(/[^a-z0-9]/g, "");
}

// ---------------------------------------------------------------------------
// Tool schemas
// ---------------------------------------------------------------------------

export const TOOL_DEFS = [
  {
    name: "resolve_part",
    description:
      "Search REAL electronic parts (JLCPCB/LCSC catalog + local KiCad symbols + cache; no API key). Accepts an MPN (\"TPS5430DDAR\"), LCSC code (\"C9864\") or functional query (\"24V to 5V 3A buck SOIC-8\"). Returns ranked part_ids for query_datasheet. ALWAYS call this before choosing an IC.",
    inputSchema: {
      type: "object",
      properties: {
        query: { type: "string", description: "MPN, LCSC code (C…), or functional description" },
        package_hint: { type: "string", description: "Optional package filter/boost, e.g. SOIC-8, SOT-223, QFN-32" },
        limit: { type: "integer", minimum: 1, maximum: 20, description: "Max results (default 5)" },
      },
      required: ["query"],
      additionalProperties: false,
    },
  },
  {
    name: "query_datasheet",
    description:
      "Compact VERIFIED datasheet card for a part_id (lcsc:Cxxxx or kicad:<lib>:<sym>): exact symbol pin table (never guessed), NC + power/GND pins, page-cited verbatim datasheet excerpts for a topic, and a ready-to-paste Tracera pins(...) snippet. Topics: summary | pinout | abs_max | typical_app | equations | strapping | layout | <free text>. ALWAYS call before writing pins(...) for any IC.",
    inputSchema: {
      type: "object",
      properties: {
        part_id: { type: "string", description: "lcsc:C9864 | C9864 | kicad:Regulator_Switching:TPS5430 | MPN" },
        topic: { type: "string", description: "summary|pinout|abs_max|typical_app|equations|strapping|layout or free text" },
        max_tokens: { type: "integer", minimum: MIN_MAX_TOKENS, maximum: HARD_MAX_TOKENS, description: "Card budget (default 900, cap 2000)" },
        datasheet_url: { type: "string", description: "Optional HTTPS PDF URL overriding the catalog datasheet (e.g. an English version)" },
      },
      required: ["part_id"],
      additionalProperties: false,
    },
  },
  {
    name: "cache_for_tracera",
    description:
      "Fetch & validate an EasyEDA/LCSC part (lcsc_id=\"C9864\") OR any official KiCad symbol+footprint (part_id=\"kicad:<Lib>:<Symbol>\" or \"kicad_mod:<Lib>:<Footprint>\"), then write it atomically to Tracera's parts cache so part(\"lcsc:...\") / part(\"kicad:...\") / part(\"kicad_mod:...\") works in `tracera eval --allow-plugins parts`.",
    inputSchema: {
      type: "object",
      properties: {
        lcsc_id: { type: "string", description: "LCSC code, e.g. C9864 (legacy alias for part_id)" },
        part_id: { type: "string", description: "lcsc:C9864 | kicad:RF_Module:ESP32-C3-MINI-1 | kicad_mod:Package_QFP:LQFP-64_10x10mm_P0.5mm" },
        footprint: { type: "string", description: "Optional <FpLib>:<FpName> override when caching a kicad:<Lib>:<Symbol>" },
        cache_dir: { type: "string", description: "Override Tracera cache dir (default: $TRACERA_CACHE_DIR or ~/.cache/tracera/plugins/parts)" },
      },
      additionalProperties: false,
    },
  },
] as const;

// ---------------------------------------------------------------------------
// resolve_part
// ---------------------------------------------------------------------------

export interface PartHit {
  part_id: string;
  mpn: string;
  package: string;
  manufacturer?: string | null;
  jlc: "basic" | "preferred" | "extended" | "n/a";
  stock: number | null;
  price_usd: number | null;
  description: string;
  datasheet: "yes" | "no" | "?";
  source: string;
  score: number;
}

function jlcClassFromText(s: string | null | undefined): PartHit["jlc"] {
  if (!s) return "extended";
  if (/basic/i.test(s)) return "basic";
  if (/prefer/i.test(s)) return "preferred";
  return "extended";
}

function hitFromLcsc(code: string, info: EasyEdaPartInfo | null, det: LcscDetail["result"] | null, source: string): PartHit {
  return {
    part_id: `lcsc:${code}`,
    mpn: det?.productModel ?? info?.mpn ?? code,
    package: det?.encapStandard ?? info?.symbolPackage ?? info?.footprintName ?? "?",
    manufacturer: det?.brandNameEn ?? info?.manufacturer ?? null,
    jlc: jlcClassFromText(info?.jlcClass),
    stock: det?.stockNumber ?? null,
    price_usd: det?.productPriceList?.[0]?.usdPrice ?? null,
    description: det?.productIntroEn ?? det?.productNameEn ?? "",
    datasheet: det ? (det.pdfUrl ? "yes" : "no") : info?.datasheetUrl ? "yes" : "?",
    source,
    score: 1000,
  };
}

function offlineCatalogScan(query: string): PartHit[] {
  const qn = normPkg(query);
  if (qn.length < 3) return [];
  const hits: PartHit[] = [];
  const dirs = [join(datasheetCacheDir(), "easyeda"), join(FIXTURES_DIR, "easyeda")];
  const seen = new Set<string>();
  for (const d of dirs) {
    let files: string[] = [];
    try {
      files = existsSync(d) ? readdirSync(d).sort() : [];
    } catch {
      files = [];
    }
    for (const f of files) {
      const code = f.replace(/\.json$/, "");
      if (!LCSC_RE.test(code) || seen.has(code)) continue;
      const raw = readJson<Parameters<typeof extractPartInfo>[0]>(join(d, f));
      if (!raw) continue;
      const info = extractPartInfo(raw, code);
      const hay = normPkg(`${info.mpn ?? ""} ${code} ${info.symbolPackage ?? ""}`);
      if (!hay.includes(qn) && !normPkg(info.mpn ?? "").startsWith(qn.slice(0, 6))) continue;
      seen.add(code);
      const det = readJson<LcscDetail>(join(datasheetCacheDir(), "lcsc", `${code}.json`)) ?? readJson<LcscDetail>(join(FIXTURES_DIR, "lcsc", `${code}.json`));
      hits.push({ ...hitFromLcsc(code, info, det?.result ?? null, "cache"), score: 0 });
    }
  }
  return hits;
}

export async function resolvePart(args: Record<string, unknown>): Promise<ToolResult> {
  const query = typeof args.query === "string" ? args.query.trim() : "";
  if (!query) return text("resolve_part: 'query' (string) is required", true);
  if (query.length > 200) return text("resolve_part: query too long (max 200 chars)", true);
  const pkgHint = typeof args.package_hint === "string" ? args.package_hint.trim() : "";
  const limit = Math.max(1, Math.min(20, Number.isInteger(args.limit) ? (args.limit as number) : 5));
  const warnings: string[] = [];
  const sources: string[] = [];
  let hits: PartHit[] = [];

  const exact = query.replace(/^lcsc:/i, "").toUpperCase();
  if (LCSC_RE.test(exact)) {
    let info: EasyEdaPartInfo | null = null;
    let det: LcscDetail["result"] | null = null;
    const [e, l] = await Promise.allSettled([getEasyEdaComponent(exact), getLcscDetail(exact)]);
    if (e.status === "fulfilled") {
      info = extractPartInfo(e.value.value, exact);
      sources.push(`easyeda[${e.value.status}]`);
    } else warnings.push(`easyeda: ${errMsg(e.reason)}`);
    if (l.status === "fulfilled") {
      det = l.value.value.result ?? null;
      sources.push(`lcsc[${l.value.status}]`);
    } else warnings.push(`lcsc: ${errMsg(l.reason)}`);
    if (info || det) hits.push(hitFromLcsc(exact, info, det, "lcsc"));
  } else {
    try {
      const r = await searchJlc(query, limit);
      sources.push(`jlcsearch[${r.status}]`);
      for (const c of r.value.components) {
        const code = lcscCode(c);
        if (!LCSC_RE.test(code)) continue;
        hits.push({
          part_id: `lcsc:${code}`,
          mpn: c.mfr,
          package: c.package ?? "?",
          jlc: c.is_basic ? "basic" : c.is_preferred ? "preferred" : "extended",
          stock: typeof c.stock === "number" ? c.stock : null,
          price_usd: firstPrice(c.price),
          description: c.description ?? "",
          datasheet: "?",
          source: "jlcsearch",
          score: 0,
        });
      }
    } catch (err) {
      warnings.push(`jlcsearch: ${errMsg(err)}`);
    }
    if (hits.length === 0) {
      const local = offlineCatalogScan(query);
      if (local.length) sources.push("local-cache");
      hits.push(...local);
    }
  }

  try {
    const kc = searchKicad(query, limit);
    if (kc.length) sources.push("kicad");
    for (const k of kc) hits.push(kicadHit(k));
  } catch (err) {
    warnings.push(`kicad: ${errMsg(err)}`);
  }

  // Rank
  const qn = normPkg(query);
  const hn = normPkg(pkgHint);
  for (const h of hits) {
    const mn = normPkg(h.mpn);
    let s = h.score;
    if (mn === qn) s += 100;
    else if (qn.length >= 4 && (mn.startsWith(qn) || qn.startsWith(mn))) s += 50;
    if (hn) {
      const pn = normPkg(h.package);
      if (pn === hn) s += 40;
      else if (pn.includes(hn) || hn.includes(pn)) s += 25;
      else s -= 30;
    }
    if (h.jlc === "basic") s += 12;
    else if (h.jlc === "preferred") s += 6;
    if (h.stock !== null) s += Math.min(12, Math.log10(h.stock + 1) * 2);
    if (h.stock === 0) s -= 10;
    h.score = s;
  }
  const dedup = new Map<string, PartHit>();
  for (const h of hits.sort((a, b) => b.score - a.score)) if (!dedup.has(h.part_id)) dedup.set(h.part_id, h);
  const ranked = Array.from(dedup.values()).slice(0, limit);

  // Datasheet availability for LCSC hits (cache-first, parallel, failures => "?")
  await Promise.allSettled(
    ranked
      .filter((h) => h.part_id.startsWith("lcsc:") && h.datasheet === "?")
      .map(async (h) => {
        const det = await getLcscDetail(h.part_id.slice(5));
        h.datasheet = det.value.result?.pdfUrl ? "yes" : "no";
        h.manufacturer ??= det.value.result?.brandNameEn ?? null;
      })
  );

  const lines: string[] = [];
  lines.push(`resolve_part "${oneLine(query, 80)}"${pkgHint ? ` pkg~${pkgHint}` : ""} → ${ranked.length} result(s) [${sources.join(", ") || "no sources"}]${isOffline() ? " (OFFLINE)" : ""}`);
  ranked.forEach((h, i) => {
    const price = h.price_usd !== null ? `$${h.price_usd}` : "$?";
    const stock = h.stock !== null ? `stock ${h.stock}` : "stock ?";
    const jlc = h.jlc === "n/a" ? "" : ` · JLC ${h.jlc}`;
    lines.push(`${i + 1}. ${h.part_id} · ${h.mpn} · ${h.package}${h.manufacturer ? ` · ${h.manufacturer}` : ""}${jlc} · ${stock} · ${price} · datasheet:${h.datasheet}`);
    if (h.description) lines.push(`   ${oneLine(h.description, 150)}`);
  });
  if (ranked.length === 0) lines.push("No matches. Try an exact MPN, an LCSC code (C…), or fewer words.");
  else lines.push(`Next: query_datasheet(part_id="${ranked[0].part_id}", topic="pinout")`);
  for (const w of warnings) lines.push(`⚠ ${w}`);
  return text(lines.join("\n"), ranked.length === 0 && warnings.length > 0);
}

function kicadHit(k: KicadIndexEntry): PartHit {
  return {
    part_id: `kicad:${k.lib}:${k.name}`,
    mpn: k.name,
    package: k.footprint ? k.footprint.split(":").pop() ?? k.footprint : "?",
    jlc: "n/a",
    stock: null,
    price_usd: null,
    description: `${k.description} (${k.pin_count} pins, KiCad ${k.lib})`,
    datasheet: k.datasheet && /^https?:\/\//i.test(k.datasheet) ? "yes" : "no",
    source: "kicad",
    score: 0,
  };
}

// ---------------------------------------------------------------------------
// query_datasheet
// ---------------------------------------------------------------------------

interface CardData {
  title: string;
  meta: string[];
  pins: CardPin[];
  pinSource: string;
  pinWarnings: string[];
  datasheetUrl: string | null;
  snippet: Snippet;
  shortSnippet: string;
  snippetNote: string;
  extraTerms: string[];
  pinNames: string[];
  attribution?: string;
}

async function lcscCard(code: string): Promise<CardData> {
  const [e, l] = await Promise.allSettled([getEasyEdaComponent(code), getLcscDetail(code)]);
  if (e.status === "rejected" && l.status === "rejected") {
    throw new Error(`part lcsc:${code} not found: ${errMsg(e.reason)}; ${errMsg(l.reason)}`);
  }
  const info = e.status === "fulfilled" ? extractPartInfo(e.value.value, code) : null;
  const det = l.status === "fulfilled" ? l.value.value.result ?? null : null;
  const pinWarnings: string[] = [];
  if (!info) pinWarnings.push(`no EasyEDA symbol (${errMsg((e as PromiseRejectedResult).reason)}) — pin table unavailable, do NOT guess pins`);
  const mpn = det?.productModel ?? info?.mpn ?? code;
  const pins: CardPin[] = (info?.pins ?? []).map((p) => ({ number: p.number, name: p.name, power: p.electric === "power" }));
  for (const c of info?.pinConflicts ?? []) pinWarnings.push(`multi-unit symbol name conflict, kept first: ${c}`);
  if (info && info.padNumbers.length) {
    const padSet = new Set(info.padNumbers);
    const symSet = new Set(pins.map((p) => p.number));
    const missing = pins.filter((p) => !padSet.has(p.number)).map((p) => p.number);
    const extra = info.padNumbers.filter((n) => !symSet.has(n));
    if (missing.length) pinWarnings.push(`symbol pins without footprint pad: ${missing.join(", ")}`);
    if (extra.length) pinWarnings.push(`footprint pads without symbol pin: ${extra.join(", ")}`);
  }
  const status = [e.status === "fulfilled" ? `easyeda:${e.value.status}` : "", l.status === "fulfilled" ? `lcsc:${l.value.status}` : ""].filter(Boolean).join(" ");
  const meta = [
    `LCSC: ${code}${info?.jlcClass ? ` (${info.jlcClass})` : ""} · package: ${det?.encapStandard ?? info?.symbolPackage ?? "?"}${info?.footprintName ? ` · EasyEDA fp: ${info.footprintName}` : ""}`,
    `manufacturer: ${det?.brandNameEn ?? info?.manufacturer ?? "?"}${det?.stockNumber !== undefined ? ` · stock ${det.stockNumber}` : ""} · data: ${status}`,
  ];
  if (det?.productIntroEn) meta.push(`catalog: ${oneLine(det.productIntroEn, 160)}`);
  return {
    title: mpn,
    meta,
    pins,
    pinSource: `EasyEDA symbol, ${pins.length} pins / ${info?.padNumbers.length ?? 0} pads`,
    pinWarnings,
    datasheetUrl: det?.pdfUrl ?? info?.datasheetUrl ?? null,
    snippet: traceraSnippet({ partUri: `lcsc:${code}`, pins, padIds: info?.padNumbers ?? [], mpn, lcsc: code }),
    shortSnippet: traceraSnippet({ partUri: `lcsc:${code}`, pins: [], mpn, lcsc: code }).line,
    snippetNote: `part("lcsc:${code}") needs the footprint cached: call cache_for_tracera(lcsc_id="${code}") first.`,
    extraTerms: [mpn],
    pinNames: pins.map((p) => p.name).slice(0, 80),
    attribution: info ? EASYEDA_ATTRIBUTION : undefined,
  };
}

async function kicadCard(lib: string, sym: string): Promise<CardData> {
  const { symbol, file } = loadKicadSymbol(lib, sym);
  const p = symbol.properties;
  const pins: CardPin[] = symbol.pins.map((x) => ({
    number: x.number,
    name: x.name && x.name !== "~" ? x.name : x.number,
    nc: x.kicadType === "no_connect",
    power: x.kicadType === "power_in" || x.kicadType === "power_out",
  }));
  const ds = p.Datasheet && /^https:\/\//i.test(p.Datasheet) ? p.Datasheet : null;
  const pinWarnings: string[] = [];
  if (p.Datasheet && /^http:\/\//i.test(p.Datasheet)) pinWarnings.push(`datasheet URL is plain HTTP (blocked): ${p.Datasheet}`);
  return {
    title: p.Value || symbol.name,
    meta: [`KiCad: ${lib}:${symbol.name} (${file})`, `footprint: ${p.Footprint || "?"}${p.Description ?? p.ki_description ? ` · ${oneLine(p.Description ?? p.ki_description ?? "", 120)}` : ""}`],
    pins,
    pinSource: `KiCad symbol, ${pins.length} pins`,
    pinWarnings,
    datasheetUrl: ds,
    snippet: traceraSnippet({ base: "<footprint>(…)", pins, mpn: p.MPN ?? p.Value ?? symbol.name, lcsc: p.LCSC && LCSC_RE.test(p.LCSC) ? p.LCSC : null }),
    shortSnippet: traceraSnippet({ base: "<footprint>(…)", pins: [], mpn: p.MPN ?? p.Value ?? symbol.name, lcsc: p.LCSC && LCSC_RE.test(p.LCSC) ? p.LCSC : null }).line,
    snippetNote: `KiCad footprint: ${p.Footprint || "unknown"} — pick the matching Tracera footprint (soic/qfn/…) or an lcsc: part via resolve_part.`,
    extraTerms: [symbol.name],
    pinNames: pins.map((x) => x.name).slice(0, 80),
  };
}

export function parsePartId(raw: string): { kind: "lcsc"; code: string } | { kind: "kicad"; lib: string; sym: string } | { kind: "mpn"; mpn: string } {
  const s = raw.trim();
  const lc = s.replace(/^lcsc:/i, "").toUpperCase();
  if (LCSC_RE.test(lc)) return { kind: "lcsc", code: lc };
  if (/^lcsc:/i.test(s)) throw new Error(`invalid LCSC part_id '${s}' (expected lcsc:C<digits>)`);
  const m = s.match(/^kicad(?:_sym)?:([^:]+):(.+)$/i);
  if (m) return { kind: "kicad", lib: m[1], sym: m[2] };
  if (/^kicad/i.test(s)) throw new Error(`invalid KiCad part_id '${s}' (expected kicad:<lib>:<symbol>)`);
  if (s.length === 0 || s.length > 100 || /[\u0000-\u001f]/.test(s)) throw new Error("invalid part_id");
  return { kind: "mpn", mpn: s };
}

export async function queryDatasheet(args: Record<string, unknown>): Promise<ToolResult> {
  const rawId = typeof args.part_id === "string" ? args.part_id : "";
  if (!rawId.trim()) return text("query_datasheet: 'part_id' (string) is required", true);
  const topic = typeof args.topic === "string" && args.topic.trim() ? args.topic.trim().slice(0, 100) : "summary";
  const reqTokens = typeof args.max_tokens === "number" && Number.isFinite(args.max_tokens) ? Math.floor(args.max_tokens) : DEFAULT_MAX_TOKENS;
  const maxTokens = Math.max(MIN_MAX_TOKENS, Math.min(HARD_MAX_TOKENS, reqTokens));
  const overrideUrl = typeof args.datasheet_url === "string" && args.datasheet_url.trim() ? args.datasheet_url.trim() : null;
  const notes: string[] = [];

  let card: CardData;
  try {
    let id = parsePartId(rawId);
    if (id.kind === "mpn") {
      const mpn = id.mpn;
      const r = await searchJlc(mpn, 5);
      const exact = r.value.components.filter((x) => normPkg(x.mfr) === normPkg(mpn));
      // Only auto-resolve an unambiguous exact MPN match; never hand back a "verified" card for a lookalike part.
      const c = exact.sort((a, b) => Number(!!b.is_basic) - Number(!!a.is_basic) || (b.stock ?? 0) - (a.stock ?? 0))[0];
      if (!c) {
        const cands = r.value.components.slice(0, 5).map((x) => `lcsc:${lcscCode(x)} (${x.mfr}, ${x.package ?? "?"})`);
        return text(
          `query_datasheet: '${mpn}' is not an exact MPN match${cands.length ? `; candidates: ${cands.join(", ")}` : ""}. Call resolve_part and pass a part_id.`,
          true
        );
      }
      notes.push(`'${mpn}' resolved to lcsc:${lcscCode(c)} (${c.mfr})${exact.length > 1 ? ` — ${exact.length} LCSC codes share this MPN` : ""}`);
      id = { kind: "lcsc", code: lcscCode(c) };
    }
    card = id.kind === "lcsc" ? await lcscCard(id.code) : await kicadCard(id.lib, id.sym);
  } catch (err) {
    return text(`query_datasheet: ${errMsg(err)}`, true);
  }

  // Datasheet text (cache-first). Offline: no URL validation/DNS at all — only cached text can be used.
  let pagesRes: PagesResult | null = null;
  const dsUrl = overrideUrl ?? card.datasheetUrl;
  let dsStatus = "no datasheet URL";
  if (dsUrl) {
    try {
      if (overrideUrl && !isOffline()) await assertSafeUrl(overrideUrl);
      pagesRes = await getDatasheetPages(dsUrl);
      dsStatus = `${pagesRes.cache}, ${pagesRes.doc.pages.length} pages, ${pagesRes.doc.extractor}`;
      for (const w of pagesRes.doc.warnings ?? []) notes.push(w);
    } catch (err) {
      dsStatus = `unavailable: ${errMsg(err)}`;
    }
  }

  // ---- Budgeted assembly. Priority: title/LCSC/source > pins (table, NC, power) > snippet
  //      > optional header lines > hints > datasheet excerpts. Nothing essential is trimmed last. ----
  const T = (lines: string[]) => lines.reduce((n, l) => n + estimateTokens(l) + 1, 0);
  const isPinTopic = topic === "summary" || topic === "pinout";

  const headCore = [`# ${card.title} — ${topic}`, oneLine(card.meta[0] ?? "", 200)];
  if (card.attribution) headCore.push(`source: ${card.attribution}`);
  const headOpt = [`datasheet: ${oneLine(dsUrl ?? "none", 220)} (${oneLine(dsStatus, 160)})`];
  for (const n of notes.filter((x) => x.includes(" resolved to lcsc:"))) headOpt.unshift(`note: ${oneLine(n, 200)}`);
  for (const m of card.meta.slice(1)) headOpt.push(oneLine(m, 200));

  const sum = summarizePins(card.pins);
  const pinFixed: string[] = [];
  if (card.pins.length) {
    pinFixed.push(`NC: ${sum.nc.length ? sum.nc.join(", ") : "none"}`);
    const pg = [...sum.gnd, ...sum.power];
    pinFixed.push(
      oneLine(
        `Power/GND: ${pg.length ? groupByName(pg) : "none detected"}${sum.epad.length ? ` · exposed pad: ${groupByName(sum.epad)} (connect per datasheet, usually GND)` : ""}`,
        400
      )
    );
  }
  for (const w of card.pinWarnings) pinFixed.push(`⚠ ${oneLine(w, 160)}`);

  const tailCore = ["## Tracera", card.shortSnippet, `# ${card.snippetNote}`];
  let used = T(headCore) + T(pinFixed) + T(tailCore) + 12;

  const pinHeader = `## Pins (verified: ${card.pinSource})`;
  const pinBlock: string[] = [];
  if (card.pins.length) {
    const room = maxTokens - used - T([pinHeader]);
    const pinBudget = isPinTopic ? Math.max(20, room) : Math.min(120, Math.floor(maxTokens * 0.15), Math.max(0, room));
    const pt = pinTableLine(card.pins, pinBudget);
    if (isPinTopic || pt.shown === card.pins.length) pinBlock.push(pinHeader, pt.line);
    else pinBlock.push(`## Pins: ${card.pins.length} (use topic="pinout" for the full verified table)`);
  } else {
    pinBlock.push("## Pins: UNAVAILABLE — no verified symbol data. Do NOT invent pin numbers.");
  }
  pinBlock.push(...pinFixed);
  used += T(pinBlock) - T(pinFixed);

  // Snippet: full pins(...) when it fits (pin topics, or short enough), else the compact form.
  const tail = [...tailCore];
  const fullCost = estimateTokens(card.snippet.line) - estimateTokens(card.shortSnippet);
  if ((isPinTopic || estimateTokens(card.snippet.line) <= 90) && used + fullCost <= maxTokens) {
    tail[1] = card.snippet.line;
    used += fullCost;
  } else {
    const hint = isPinTopic ? "# full pins(...) exceeds max_tokens: cache_for_tracera adds the pin names as aliases" : '# full pins(...) via topic="pinout"';
    if (used + estimateTokens(hint) + 1 <= maxTokens) {
      tail.splice(2, 0, hint);
      used += estimateTokens(hint) + 1;
    }
  }

  const fits = (l: string) => {
    const c = estimateTokens(l) + 1;
    if (used + c > maxTokens) return false;
    used += c;
    return true;
  };
  const head = [...headCore];
  for (const l of headOpt) if (fits(l)) head.push(l);

  const hints: string[] = [];
  const digitNames = Array.from(new Set(card.pins.map((p) => p.name).filter((n) => /^\d/.test(n) && !/^\d+$/.test(n))));
  if (digitNames.length) hints.push(`# names starting with a digit must be referenced as U1["${digitNames[0]}"] (not U1.${digitNames[0]})`);
  if (card.snippet.skipped.length && tail[1] === card.snippet.line) {
    hints.push(oneLine(`# left out of pins(): ${card.snippet.skipped.join("; ")}`, 300));
  }
  for (const n of notes.filter((x) => !x.includes(" resolved to lcsc:"))) hints.push(`⚠ ${oneLine(n, 200)}`);
  for (const h of hints) if (fits(h)) tail.push(h);

  const excerptBudget = maxTokens - used - 4;
  const excerptLines: string[] = [];
  if (pagesRes && excerptBudget >= 60) {
    const caveat = "(note: PDF text extraction can garble equation glyphs; re-derive formulas from the cited page before use)";
    const header = `## Datasheet excerpts: ${topic} (verbatim, page-cited)`;
    const reserve = T([header]) + (topic === "equations" ? T([caveat]) : 0);
    const extra = topic === "pinout" ? [...card.extraTerms, ...card.pinNames] : card.extraTerms;
    const ex = retrieve(pagesRes.doc.pages, topic, excerptBudget - reserve, extra);
    if (ex.length) {
      excerptLines.push(header);
      if (topic === "equations") excerptLines.push(caveat);
      for (const e of ex) excerptLines.push(e.text);
    } else if (fits(`## Datasheet excerpts: no section matched '${topic}'`)) {
      excerptLines.push(`## Datasheet excerpts: no section matched '${topic}'`);
    }
  } else if (pagesRes && fits("## Datasheet excerpts omitted (raise max_tokens)")) {
    excerptLines.push("## Datasheet excerpts omitted (raise max_tokens)");
  }

  const out = [...head, ...pinBlock, ...excerptLines, ...tail].join("\n");
  return text(trimToTokens(out, maxTokens));
}

// ---------------------------------------------------------------------------
// cache_for_tracera
// ---------------------------------------------------------------------------

const KICAD_GITLAB_SYM_RAW = "https://gitlab.com/kicad/libraries/kicad-symbols/-/raw/master";
const KICAD_GITLAB_MOD_RAW = "https://gitlab.com/kicad/libraries/kicad-footprints/-/raw/master";

async function loadOrFetchKicadMod(fpLib: string, fpName: string): Promise<{ src: string; origin: string }> {
  const local = tryLoadKicadModSource(fpLib, fpName);
  if (local) return { src: local.source, origin: "local" };
  const url = `${KICAD_GITLAB_MOD_RAW}/${encodeURIComponent(`${fpLib}.pretty`)}/${encodeURIComponent(`${fpName}.kicad_mod`)}`;
  const r = await safeFetch(url, { accept: "text/plain, */*;q=0.1", maxBytes: MAX_KICAD_MOD_BYTES });
  return { src: new TextDecoder("utf-8", { fatal: true }).decode(r.body), origin: "gitlab" };
}

async function loadOrFetchKicadSym(
  symLib: string,
  symName: string
): Promise<{ src: string; origin: string; perFile: boolean; extraBases: Array<{ name: string; src: string }> }> {
  try {
    const local = loadKicadSymbol(symLib, symName);
    return { src: readFileSync(local.file, "utf8"), origin: "local", perFile: false, extraBases: [] };
  } catch {
    // Fall back to official KiCad GitLab symbol repository (KiCad 10 `.kicad_symdir` first, else monolithic `.kicad_sym`)
  }
  const dirUrl = `${KICAD_GITLAB_SYM_RAW}/${encodeURIComponent(`${symLib}.kicad_symdir`)}/${encodeURIComponent(`${symName}.kicad_sym`)}`;
  try {
    const r = await safeFetch(dirUrl, { accept: "text/plain, */*;q=0.1", maxBytes: MAX_KICAD_MOD_BYTES });
    const src = new TextDecoder("utf-8", { fatal: true }).decode(r.body);
    const extraBases: Array<{ name: string; src: string }> = [];
    const parsed = parseKicadSymLib(src);
    const sym = parsed.get(symName) ?? Array.from(parsed.values()).find((s) => s.name.toLowerCase() === symName.toLowerCase());
    if (sym && sym.extendsName && !parsed.has(sym.extendsName)) {
      let nextExt: string | null = sym.extendsName;
      for (let d = 0; d < 6 && nextExt; d++) {
        const safeBase = assertSafeKicadSegment(nextExt, "base symbol");
        const baseUrl = `${KICAD_GITLAB_SYM_RAW}/${encodeURIComponent(`${symLib}.kicad_symdir`)}/${encodeURIComponent(`${safeBase}.kicad_sym`)}`;
        const br = await safeFetch(baseUrl, { accept: "text/plain, */*;q=0.1", maxBytes: MAX_KICAD_MOD_BYTES });
        const bsrc = new TextDecoder("utf-8", { fatal: true }).decode(br.body);
        extraBases.push({ name: safeBase, src: bsrc });
        const bmap = parseKicadSymLib(bsrc);
        const found = bmap.get(safeBase);
        if (!found || found.pins.length > 0 || !found.extendsName) break;
        nextExt = found.extendsName;
      }
    }
    return { src, origin: "gitlab", perFile: true, extraBases };
  } catch {
    const monoUrl = `${KICAD_GITLAB_SYM_RAW}/${encodeURIComponent(symLib)}.kicad_sym`;
    const r = await safeFetch(monoUrl, { accept: "text/plain, */*;q=0.1", maxBytes: PDF_MAX_BYTES * 2 });
    return { src: new TextDecoder("utf-8", { fatal: true }).decode(r.body), origin: "gitlab", perFile: false, extraBases: [] };
  }
}

async function cacheKicadForTracera(
  rawPartId: string,
  resolvedDir: string,
  footprintOverride?: string
): Promise<ToolResult> {
  const isModOnly = rawPartId.startsWith("kicad_mod:");
  const body = isModOnly
    ? rawPartId.slice("kicad_mod:".length).trim()
    : rawPartId.startsWith("kicad:")
      ? rawPartId.slice("kicad:".length).trim()
      : rawPartId.slice("kicad_sym:".length).trim();
  const colon = body.indexOf(":");
  if (colon === -1) {
    return text(`cache_for_tracera: invalid KiCad target '${rawPartId}' (expected kicad:<Lib>:<Symbol> or kicad_mod:<FpLib>:<FpName>)`, true);
  }
  try {
    const rawHostDir = traceraHostPartsCacheDir();
    const hostDir = rawHostDir ?? "(none: HOME/LOCALAPPDATA unset)";

    if (isModOnly) {
      const fpLib = assertSafeKicadSegment(body.slice(0, colon).replace(/\.pretty$/i, ""), "footprint library");
      const fpName = assertSafeKicadSegment(body.slice(colon + 1).replace(/\.kicad_mod$/i, ""), "footprint name");
      const loaded = await loadOrFetchKicadMod(fpLib, fpName);
      const spec = parseKicadMod(loaded.src, { lib: fpLib });
      validateComponentSpec(spec);
      const dest = safeJoin(resolvedDir, "kicad_mod", `${fpLib}.pretty`, `${fpName}.kicad_mod`);
      atomicWrite(dest, loaded.src, resolvedDir, true);
      const lines = [
        `cached kicad_mod:${fpLib}:${fpName} (${loaded.origin}) → ${dest}`,
        `footprint_name: ${spec.footprint_name} · pads: ${spec.pads.length} · mount: ${spec.mount_type}`,
        ``,
        `U1 = part("kicad_mod:${fpLib}:${fpName}")`,
        `# eval: tracera eval --plugin-dir ./plugins --allow-plugins parts board.trc`,
      ];
      if (!rawHostDir || resolvedDir !== resolve(rawHostDir)) {
        lines.push(`⚠ Tracera's plugin host sets TRACERA_CACHE_DIR=${hostDir} for the parts plugin.`);
      }
      return text(lines.join("\n"));
    }

    const symLib = assertSafeKicadSegment(body.slice(0, colon).replace(/\.(kicad_sym|kicad_symdir)$/i, ""), "symbol library");
    const symName = assertSafeKicadSegment(body.slice(colon + 1), "symbol name");
    const loadedSym = await loadOrFetchKicadSym(symLib, symName);
    const parsedLib = parseKicadSymLib(loadedSym.src);
    let sym =
      parsedLib.get(symName) ??
      Array.from(parsedLib.values()).find((s) => s.name.toLowerCase() === symName.toLowerCase());
    if (!sym) throw new Error(`symbol '${symName}' not found in ${symLib}`);

    if (loadedSym.extraBases.length > 0 && sym.pins.length === 0) {
      const chain = [sym];
      for (const extra of loadedSym.extraBases) {
        const bmap = parseKicadSymLib(extra.src);
        const found = bmap.get(extra.name);
        if (found) chain.push(found);
      }
      const leaf = chain[chain.length - 1];
      let mergedProps: Record<string, string> = {};
      for (let k = chain.length - 1; k >= 0; k--) {
        mergedProps = { ...mergedProps, ...chain[k].properties };
      }
      sym = { ...sym, properties: mergedProps, pins: leaf.pins };
    }

    const fpRaw = (footprintOverride ?? sym.properties.Footprint ?? "").trim().replace(/^kicad_mod:/, "");
    const fpColon = fpRaw.indexOf(":");
    if (fpColon === -1) {
      throw new Error(`symbol '${symLib}:${sym.name}' has no '<FpLib>:<FpName>' Footprint property ('${fpRaw}'); pass footprint="<FpLib>:<FpName>"`);
    }
    const fpLib = assertSafeKicadSegment(fpRaw.slice(0, fpColon).replace(/\.pretty$/i, ""), "footprint library");
    const fpName = assertSafeKicadSegment(fpRaw.slice(fpColon + 1).replace(/\.kicad_mod$/i, ""), "footprint name");
    const loadedMod = await loadOrFetchKicadMod(fpLib, fpName);
    const baseSpec = parseKicadMod(loadedMod.src, { lib: fpLib });
    const spec = mergeSymbolOntoFootprint(sym, baseSpec);
    validateComponentSpec(spec);

    const symDest = loadedSym.perFile
      ? safeJoin(resolvedDir, "kicad_sym", `${symLib}.kicad_symdir`, `${sym.name}.kicad_sym`)
      : safeJoin(resolvedDir, "kicad_sym", `${symLib}.kicad_sym`);
    const modDest = safeJoin(resolvedDir, "kicad_mod", `${fpLib}.pretty`, `${fpName}.kicad_mod`);
    atomicWrite(symDest, loadedSym.src, resolvedDir, true);
    for (const extra of loadedSym.extraBases) {
      const baseDest = safeJoin(resolvedDir, "kicad_sym", `${symLib}.kicad_symdir`, `${extra.name}.kicad_sym`);
      atomicWrite(baseDest, extra.src, resolvedDir, true);
    }
    atomicWrite(modDest, loadedMod.src, resolvedDir, true);

    const lines = [
      `cached kicad:${symLib}:${sym.name} (sym:${loadedSym.origin}, mod:${loadedMod.origin})`,
      `  symbol:    ${symDest}`,
      `  footprint: ${modDest}`,
      `footprint_name: ${spec.footprint_name} · pads: ${spec.pads.length} · mount: ${spec.mount_type}`,
      `pin aliases: ${Object.entries(spec.pin_aliases).slice(0, 16).map(([k, v]) => `${k}=${v.join("/")}`).join(", ") || "none"}${Object.keys(spec.pin_aliases).length > 16 ? ", ..." : ""}`,
      `NC pins: ${spec.nc_pads.join(", ") || "none"}`,
      ``,
      `U1 = part("kicad:${symLib}:${sym.name}")`,
      `# eval: tracera eval --plugin-dir ./plugins --allow-plugins parts board.trc`,
    ];
    if (!rawHostDir || resolvedDir !== resolve(rawHostDir)) {
      lines.push(`⚠ Tracera's plugin host sets TRACERA_CACHE_DIR=${hostDir} for the parts plugin.`);
    }
    return text(lines.join("\n"));
  } catch (err) {
    return text(`cache_for_tracera(${rawPartId}): ${errMsg(err)}`, true);
  }
}

export async function cacheForTracera(args: Record<string, unknown>): Promise<ToolResult> {
  if (args.cache_dir !== undefined && typeof args.cache_dir !== "string") {
    return text("cache_for_tracera: cache_dir must be a non-empty absolute path", true);
  }
  const rawDir = typeof args.cache_dir === "string" ? args.cache_dir : undefined;
  if (rawDir !== undefined && (rawDir.includes("\u0000") || rawDir.trim().length === 0 || rawDir.length > 4096 || !isAbsolute(rawDir.trim()))) {
    return text("cache_for_tracera: cache_dir must be a non-empty absolute path", true);
  }

  const rawInput =
    typeof args.part_id === "string" && args.part_id.trim().length > 0
      ? args.part_id.trim()
      : typeof args.lcsc_id === "string"
        ? args.lcsc_id.trim()
        : "";
  if (rawInput.startsWith("kicad:") || rawInput.startsWith("kicad_mod:") || rawInput.startsWith("kicad_sym:")) {
    const dir = traceraPartsCacheDir(rawDir);
    const fpOverride = typeof args.footprint === "string" && args.footprint.trim().length > 0 ? args.footprint.trim() : undefined;
    return cacheKicadForTracera(rawInput, resolve(dir), fpOverride);
  }

  let code: string;
  try {
    code = normalizeLcsc(rawInput);
  } catch (err) {
    return text(`cache_for_tracera: ${errMsg(err)}`, true);
  }
  try {
    const dir = traceraPartsCacheDir(rawDir);
    const loaded = await getEasyEdaComponent(code);
    const raw = loaded.value;
    const info = extractPartInfo(raw, code);
    const fp = footprintDataStr(raw);
    if (!fp || !Array.isArray(fp.shape)) throw new Error(`EasyEDA component ${code} has no footprint (packageDetail.dataStr)`);

    // First pass: parse footprint alone (gets duplicate-pad groups like 41 -> 41, 41_2, ...)
    const base = parseEasyEdaFootprint({ lcsc: code, dataStr: fp as never }, { lcsc: code });
    const padIds = new Set(base.pads.map((p) => p.id));
    const expand = (num: string): string[] => base.pin_aliases[num] ?? (padIds.has(num) ? [num] : []);

    // Alias keys are the EXACT symbol pin names (Tracera accepts U1["CK#"]). Never sanitize (that
    // merges distinct pins, e.g. CK and CK#), and never emit a key equal to any pad id: Tracera
    // resolves aliases before pad ids, so a pin named "3" would hijack nc("3") / U1["3"].
    const allPadIds = new Set<string>([...padIds, ...info.padNumbers]);
    const pinAliases: Record<string, string[]> = {};
    const skipped: string[] = [];
    for (const p of info.pins) {
      const name = p.name.trim();
      const why = unsafeAliasReason(name, p.number, allPadIds);
      if (why) {
        if (why !== "same as pad number" && why !== "no-connect") skipped.push(`${p.number}=${name} (${why})`);
        continue;
      }
      const ids = expand(p.number);
      if (!ids.length) {
        skipped.push(`${p.number}=${name} (no footprint pad)`);
        continue;
      }
      const arr = pinAliases[name] ?? [];
      for (const id of ids) if (!arr.includes(id)) arr.push(id);
      pinAliases[name] = arr;
    }
    // Same-name symbol pins (GND 1/40/41, VOUT 2/4) are intentionally one net in the symbol.
    const merged = info.pins.length
      ? Object.entries(pinAliases).filter(([k]) => info.pins.filter((p) => p.name.trim() === k).length > 1).map(([k, v]) => `${k}=${v.join("/")}`)
      : [];
    for (const [k, v] of Object.entries(base.pin_aliases)) if (!(k in pinAliases)) pinAliases[k] = v;

    const envelope = {
      lcsc: code,
      mpn: info.mpn ?? code,
      value: info.mpn ?? code,
      footprint_name: info.footprintName ?? `LCSC_${code}`,
      pin_aliases: pinAliases,
      source: EASYEDA_ATTRIBUTION,
      dataStr: fp,
    };
    const spec = parseEasyEdaFootprint(envelope as never, { lcsc: code });
    validateComponentSpec(spec);

    const resolvedDir = resolve(dir);
    const dest = safeJoin(resolvedDir, "lcsc", `${code}.json`);
    atomicWrite(dest, JSON.stringify(envelope, null, 1) + "\n", resolvedDir, true);

    const rawHostDir = traceraHostPartsCacheDir();
    const hostDir = rawHostDir ?? "(none: HOME/LOCALAPPDATA unset)";
    const lines = [
      `cached ${code} (${info.mpn ?? "?"}) → ${dest}`,
      `footprint_name: ${spec.footprint_name} · pads: ${spec.pads.length} (${info.padNumbers.length} unique numbers) · mount: ${spec.mount_type}`,
      `pin aliases: ${Object.entries(spec.pin_aliases).map(([k, v]) => `${k}=${v.join("/")}`).join(", ") || "none"}`,
      `NC pins: ${summarizePins(info.pins.map((p) => ({ number: p.number, name: p.name }))).nc.join(", ") || "none"}`,
      ...(merged.length ? [`same-name pins (one net in the symbol): ${merged.join(", ")}`] : []),
      ...(skipped.length ? [`⚠ not aliased: ${skipped.join("; ")} — reference these by pad number`] : []),
      ...info.pinConflicts.map((c) => `⚠ multi-unit symbol name conflict, kept first: ${c}`),
      `source data: easyeda[${loaded.status}] · ${EASYEDA_ATTRIBUTION}`,
      ``,
      `U1 = part("lcsc:${code}")`,
      `# eval: tracera eval --plugin-dir ./plugins --allow-plugins parts board.trc`,
    ];
    if (!rawHostDir || resolvedDir !== resolve(rawHostDir)) {
      lines.push(
        `⚠ Tracera's plugin host sets TRACERA_CACHE_DIR=${hostDir} for the parts plugin; files in ${resolvedDir} are only seen if you copy them there or run the parts plugin with this TRACERA_CACHE_DIR.`
      );
    }
    return text(lines.join("\n"));
  } catch (err) {
    return text(`cache_for_tracera(${code}): ${errMsg(err)}`, true);
  }
}

export async function callTool(name: string, args: Record<string, unknown>): Promise<ToolResult> {
  switch (name) {
    case "resolve_part":
      return resolvePart(args);
    case "query_datasheet":
      return queryDatasheet(args);
    case "cache_for_tracera":
      return cacheForTracera(args);
    default:
      throw new UnknownToolError(name);
  }
}

export class UnknownToolError extends Error {
  constructor(name: string) {
    super(`Unknown tool '${name}'`);
  }
}

