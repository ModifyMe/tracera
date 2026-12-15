/**
 * EasyEDA Standard v6 component API (key-less):
 *   https://easyeda.com/api/products/{Cxxxx}/components?version=6.4.19
 *
 * Extracts ground-truth symbol pins (number, name, electrical type), footprint pad
 * numbers, MPN, manufacturer and package. Never guesses: everything comes from the
 * official symbol/footprint data.
 */

import { normalizeLcsc } from "../cache.ts";
import { safeFetchJson } from "../net.ts";
import { type Loaded, loadJson } from "./store.ts";

export const EASYEDA_BASE = "https://easyeda.com/api/products";
export const EASYEDA_ATTRIBUTION = "JLCEDA/EasyEDA Official Library (https://easyeda.com, https://lceda.cn)";

interface DataStr {
  head?: { c_para?: Record<string, string | null | undefined> };
  shape?: string[];
}

export interface EasyEdaApiResponse {
  success?: boolean;
  code?: number;
  message?: string;
  result?: {
    title?: string;
    description?: string;
    dataStr?: DataStr | string;
    packageDetail?: { title?: string; dataStr?: DataStr | string };
    subparts?: Array<{ dataStr?: DataStr | string }>;
    lcsc?: { number?: string; stock?: number; price?: number; url?: string };
    szlcsc?: { number?: string };
    tags?: string[];
  } | null;
}

export type PinElectric = "unspecified" | "input" | "output" | "bidir" | "power";

export interface SymbolPin {
  number: string;
  name: string;
  electric: PinElectric;
}

export interface EasyEdaPartInfo {
  lcsc: string;
  mpn: string | null;
  manufacturer: string | null;
  symbolPackage: string | null;
  footprintName: string | null;
  jlcClass: string | null;
  datasheetUrl: string | null;
  pins: SymbolPin[];
  pinConflicts: string[]; // same pin number with different names across units (first one kept)
  padNumbers: string[]; // unique, sorted
  padCount: number; // raw copper/mech pad entries
}

const ELECTRIC: Record<string, PinElectric> = {
  "0": "unspecified",
  "1": "input",
  "2": "output",
  "3": "bidir",
  "4": "power",
};

function parseDataStr(ds: DataStr | string | undefined): DataStr | null {
  if (!ds) return null;
  if (typeof ds === "string") {
    try {
      return JSON.parse(ds) as DataStr;
    } catch {
      return null;
    }
  }
  return ds;
}

export function isValidEasyEda(v: EasyEdaApiResponse | null | undefined): boolean {
  if (!v || v.success === false || !v.result) return false;
  return parseDataStr(v.result.dataStr) !== null || parseDataStr(v.result.packageDetail?.dataStr) !== null;
}

export async function getEasyEdaComponent(rawCode: string): Promise<Loaded<EasyEdaApiResponse>> {
  const code = normalizeLcsc(rawCode);
  return loadJson<EasyEdaApiResponse>(
    "easyeda",
    code,
    async () => {
      const v = await safeFetchJson<EasyEdaApiResponse>(`${EASYEDA_BASE}/${code}/components?version=6.4.19`);
      if (!isValidEasyEda(v)) {
        throw new Error(`EasyEDA has no component ${code}${v?.message ? ` (${v.message})` : ""}`);
      }
      return v;
    },
    isValidEasyEda
  );
}

export function naturalCompare(a: string, b: string): number {
  return a.localeCompare(b, "en", { numeric: true, sensitivity: "base" });
}

/** Parse `P~...` pin shapes from an EasyEDA v6 symbol dataStr. */
export function parseSymbolPins(ds: DataStr | null): SymbolPin[] {
  const pins: SymbolPin[] = [];
  for (const shape of ds?.shape ?? []) {
    if (typeof shape !== "string" || !shape.startsWith("P~")) continue;
    // P~show~electric~spicePin~x~y~rot~id~locked ^^ dot ^^ path ^^ nameText ^^ numberText ...
    const segs = shape.split("^^");
    const head = segs[0].split("~");
    const nameSeg = (segs[3] ?? "").split("~");
    const numSeg = (segs[4] ?? "").split("~");
    const name = (nameSeg[4] ?? "").trim();
    const number = ((numSeg[4] ?? "").trim() || (head[3] ?? "").trim());
    if (!number) continue;
    pins.push({ number, name: name || number, electric: ELECTRIC[head[2] ?? "0"] ?? "unspecified" });
  }
  return pins;
}

export function extractPartInfo(raw: EasyEdaApiResponse, rawCode: string): EasyEdaPartInfo {
  const code = normalizeLcsc(rawCode);
  const r = raw.result ?? {};
  const sym = parseDataStr(r.dataStr);
  const cPara = (sym?.head?.c_para ?? {}) as Record<string, string | null | undefined>;

  const pins: SymbolPin[] = [...parseSymbolPins(sym)];
  for (const sub of r.subparts ?? []) pins.push(...parseSymbolPins(parseDataStr(sub.dataStr)));
  // De-duplicate by pin number across multi-unit symbols (first unit wins); report name conflicts
  // instead of emitting the same number twice in the table / pins(...).
  const byNum = new Map<string, SymbolPin>();
  const pinConflicts: string[] = [];
  for (const p of pins) {
    const prev = byNum.get(p.number);
    if (!prev) byNum.set(p.number, p);
    else if (prev.name !== p.name) pinConflicts.push(`pin ${p.number}: '${prev.name}' vs '${p.name}'`);
  }
  const uniq = Array.from(byNum.values());
  uniq.sort((a, b) => naturalCompare(a.number, b.number));

  const fp = parseDataStr(r.packageDetail?.dataStr);
  const padNums: string[] = [];
  let padCount = 0;
  for (const shape of fp?.shape ?? []) {
    if (typeof shape !== "string" || !shape.startsWith("PAD~")) continue;
    padCount += 1;
    const n = (shape.split("~")[8] ?? "").trim();
    if (n) padNums.push(n);
  }
  const padNumbers = Array.from(new Set(padNums)).sort(naturalCompare);

  const link = typeof cPara.link === "string" && /^https:\/\//i.test(cPara.link) ? cPara.link : null;
  const manufacturer = typeof cPara.Manufacturer === "string" ? cPara.Manufacturer.replace(/\(.*?\)|（.*?）/g, "").trim() || cPara.Manufacturer : null;

  return {
    lcsc: code,
    mpn: (cPara["Manufacturer Part"] as string) || r.title || null,
    manufacturer,
    symbolPackage: (cPara.package as string) || null,
    footprintName: r.packageDetail?.title ?? null,
    jlcClass: (cPara["JLCPCB Part Class"] as string) || null,
    datasheetUrl: link,
    pins: uniq,
    pinConflicts,
    padNumbers,
    padCount,
  };
}

export function footprintDataStr(raw: EasyEdaApiResponse): DataStr | null {
  return parseDataStr(raw.result?.packageDetail?.dataStr);
}
