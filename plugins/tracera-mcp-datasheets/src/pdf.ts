/**
 * Datasheet PDF "sniper": download once (SSRF-safe, HTTPS-only, <= 15 MB, 20 s),
 * extract page text with `pdftotext -layout` (poppler) or a best-effort pure-JS
 * fallback, and cache `<sha>.pages.json`.
 *
 * Hostile-input hardening: the PDF is attacker-controllable (catalog link or
 * `datasheet_url`), so every pass here is linear-time and bounded:
 *   - stream discovery uses indexOf scanning (no backtracking regex)
 *   - content streams are tokenized by a hand-written linear lexer
 *   - each inflate is capped (`maxOutputLength`) plus a total inflate budget
 *   - pdftotext output is read with a byte cap and a wall-clock timeout
 *   - total extracted text and page count are capped
 */

import { existsSync, readFileSync } from "node:fs";
import { inflateSync } from "node:zlib";

import { atomicWrite, readJson, safeJoin, sha256Hex, writeJson } from "./cache.ts";
import { FIXTURES_DIR, datasheetCacheDir, isOffline, log } from "./config.ts";
import { OfflineError, PDF_MAX_BYTES, PDF_TIMEOUT_MS, assertSafeUrl, safeFetch } from "./net.ts";

export const MAX_TEXT_CHARS = 24 * 1024 * 1024; // total extracted text kept per document
export const MAX_PAGES = 2000;
export const MAX_STREAM_INFLATE = 8 * 1024 * 1024; // per content stream
export const MAX_TOTAL_INFLATE = 64 * 1024 * 1024; // across the whole document
const PDFTOTEXT_TIMEOUT_MS = 30_000;
const PAGES_JSON_MAX_BYTES = 64 * 1024 * 1024;

export interface PagesDoc {
  url: string;
  extractor: "pdftotext" | "js-fallback" | "fixture";
  pages: string[];
  warnings?: string[];
}

export interface PagesResult {
  doc: PagesDoc;
  cache: "hit" | "fixture" | "downloaded";
}

export function datasheetKey(url: string): string {
  return `ds-${sha256Hex(url.trim()).slice(0, 32)}`;
}

function pagesPath(key: string): string {
  return safeJoin(datasheetCacheDir(), "pdf", `${key}.pages.json`);
}
function pdfPath(key: string): string {
  return safeJoin(datasheetCacheDir(), "pdf", `${key}.pdf`);
}

function validPages(v: PagesDoc | null): v is PagesDoc {
  return !!v && Array.isArray(v.pages) && v.pages.every((p) => typeof p === "string");
}

let pdftotextAvailable: boolean | null = null;
export function hasPdftotext(): boolean {
  if (process.env.TRACERA_NO_PDFTOTEXT === "1") return false;
  if (pdftotextAvailable === null) pdftotextAvailable = Bun.which("pdftotext") !== null;
  return pdftotextAvailable;
}

/** Split/cap extracted text into pages. */
export function capPages(pages: string[]): { pages: string[]; truncated: boolean } {
  const out: string[] = [];
  let total = 0;
  for (const p of pages) {
    if (out.length >= MAX_PAGES || total >= MAX_TEXT_CHARS) return { pages: out, truncated: true };
    const room = MAX_TEXT_CHARS - total;
    const page = p.length > room ? p.slice(0, room) : p;
    out.push(page);
    total += page.length;
    if (page.length < p.length) return { pages: out, truncated: true };
  }
  return { pages: out, truncated: false };
}

async function readCappedStream(stream: ReadableStream<Uint8Array>, maxBytes: number, onOverflow: () => void): Promise<{ text: string; overflow: boolean }> {
  const reader = stream.getReader();
  const decoder = new TextDecoder();
  let text = "";
  let bytes = 0;
  while (true) {
    const { done, value } = await reader.read();
    if (done) break;
    bytes += value.byteLength;
    if (bytes > maxBytes) {
      onOverflow();
      try {
        await reader.cancel();
      } catch {
        /* ignore */
      }
      return { text, overflow: true };
    }
    text += decoder.decode(value, { stream: true });
  }
  text += decoder.decode();
  return { text, overflow: false };
}

async function runPdftotext(file: string): Promise<{ pages: string[]; truncated: boolean }> {
  const proc = Bun.spawn(["pdftotext", "-layout", "-enc", "UTF-8", "-q", file, "-"], {
    stdout: "pipe",
    stderr: "pipe",
    stdin: "ignore",
  });
  let timedOut = false;
  const timer = setTimeout(() => {
    timedOut = true;
    proc.kill();
  }, PDFTOTEXT_TIMEOUT_MS);
  try {
    const [out, err, code] = await Promise.all([
      readCappedStream(proc.stdout, MAX_TEXT_CHARS * 2, () => proc.kill()),
      readCappedStream(proc.stderr, 64 * 1024, () => {}),
      proc.exited,
    ]);
    if (timedOut) throw new Error(`pdftotext timed out after ${PDFTOTEXT_TIMEOUT_MS} ms`);
    if (!out.overflow && code !== 0) throw new Error(`pdftotext exited ${code}: ${err.text.slice(0, 200)}`);
    const pages = out.text.split("\f");
    while (pages.length > 0 && pages[pages.length - 1].trim() === "") pages.pop();
    const capped = capPages(pages);
    return { pages: capped.pages, truncated: capped.truncated || out.overflow };
  } finally {
    clearTimeout(timer);
  }
}

// ---------------------------------------------------------------------------
// Pure-JS fallback (linear-time): inflate FlateDecode content streams and pull
// text-showing operators (Tj, TJ, ', "). One page per content stream with text.
// ---------------------------------------------------------------------------

const DELIM = new Set(["(", ")", "<", ">", "[", "]", "{", "}", "/", "%"]);
function isWs(c: string): boolean {
  return c === " " || c === "\n" || c === "\r" || c === "\t" || c === "\f" || c === "\u0000";
}

type Tok = { k: "str"; v: string } | { k: "num"; v: number } | { k: "op"; v: string } | { k: "["; v: "" } | { k: "]"; v: "" };

/** Linear lexer for PDF content streams (strings with nesting/escapes, hex strings, names, numbers, operators). */
export function* lexContent(src: string): Generator<Tok> {
  const n = src.length;
  let i = 0;
  while (i < n) {
    const c = src[i];
    if (isWs(c)) {
      i++;
    } else if (c === "%") {
      while (i < n && src[i] !== "\n" && src[i] !== "\r") i++;
    } else if (c === "(") {
      let depth = 1;
      let out = "";
      i++;
      while (i < n && depth > 0) {
        const ch = src[i];
        if (ch === "\\") {
          const nx = src[i + 1] ?? "";
          if (/[0-7]/.test(nx)) {
            let j = i + 1;
            let oct = "";
            while (j < n && j < i + 4 && /[0-7]/.test(src[j])) oct += src[j++];
            out += String.fromCharCode(Number.parseInt(oct, 8) & 0xff);
            i = j;
            continue;
          }
          out += ({ n: "\n", r: "", t: " ", b: "", f: "" } as Record<string, string>)[nx] ?? nx;
          i += 2;
          continue;
        }
        if (ch === "(") depth++;
        else if (ch === ")") {
          depth--;
          if (depth === 0) {
            i++;
            break;
          }
        }
        out += ch;
        i++;
      }
      yield { k: "str", v: out };
    } else if (c === "<") {
      if (src[i + 1] === "<") {
        i += 2;
        continue;
      }
      const end = src.indexOf(">", i + 1);
      const stop = end < 0 ? n : end;
      let t = "";
      let hex = "";
      for (let j = i + 1; j < stop; j++) if (!isWs(src[j])) hex += src[j];
      for (let j = 0; j + 1 < hex.length; j += 2) {
        const code = Number.parseInt(hex.slice(j, j + 2), 16);
        if (code >= 32 && code < 127) t += String.fromCharCode(code);
      }
      i = stop + 1;
      yield { k: "str", v: t };
    } else if (c === ">") {
      i++;
    } else if (c === "[" || c === "]") {
      i++;
      yield { k: c, v: "" };
    } else if (c === "/") {
      i++;
      while (i < n && !isWs(src[i]) && !DELIM.has(src[i])) i++;
    } else if (c === "{" || c === "}" || c === ")") {
      i++;
    } else {
      const start = i;
      while (i < n && !isWs(src[i]) && !DELIM.has(src[i])) i++;
      const word = src.slice(start, i);
      if (/^[+-]?(\d+\.?\d*|\.\d+)$/.test(word)) yield { k: "num", v: Number.parseFloat(word) };
      else yield { k: "op", v: word };
    }
  }
}

export function extractTextFromContentStream(content: string, maxChars = 4 * 1024 * 1024): string {
  const out: string[] = [];
  let line = "";
  let produced = 0;
  let arr: string[] | null = null;
  const strs: string[] = [];
  const nums: number[] = [];
  const flush = () => {
    out.push(line);
    produced += line.length + 1;
    line = "";
  };
  for (const t of lexContent(content)) {
    if (produced > maxChars) break;
    if (t.k === "str") {
      if (arr) arr.push(t.v);
      else strs.push(t.v);
    } else if (t.k === "[") {
      arr = [];
    } else if (t.k === "]") {
      if (arr) strs.push(arr.join(""));
      arr = null;
    } else if (t.k === "num") {
      if (arr && t.v < -200) arr.push(" ");
      else if (!arr) nums.push(t.v);
    } else {
      const op = t.v;
      if (op === "Tj" || op === "TJ") line += strs.join("");
      else if (op === "'" || op === '"') {
        flush();
        line = strs.join("");
      } else if (op === "Td" || op === "TD") {
        const ty = nums[nums.length - 1] ?? 0;
        if (Math.abs(ty) > 0.01) flush();
        else if (line && !line.endsWith(" ")) line += " ";
      } else if (op === "T*" || op === "ET") flush();
      strs.length = 0;
      nums.length = 0;
    }
  }
  if (line) out.push(line);
  return out
    .map((l) => l.replace(/\s+$/g, ""))
    .filter((l, i, a) => l.length > 0 || (i > 0 && a[i - 1].length > 0))
    .join("\n");
}

/** Linear scan for `<<dict>> stream … endstream` objects (no backtracking regex). */
export function* scanStreams(bin: string): Generator<{ dict: string; data: string }> {
  let pos = 0;
  while (pos < bin.length) {
    const kw = bin.indexOf("stream", pos);
    if (kw < 0) return;
    if (kw >= 3 && bin.slice(kw - 3, kw) === "end") {
      pos = kw + 6;
      continue;
    }
    let dataStart = kw + 6;
    if (bin[dataStart] === "\r" && bin[dataStart + 1] === "\n") dataStart += 2;
    else if (bin[dataStart] === "\n") dataStart += 1;
    else {
      pos = kw + 6;
      continue;
    }
    const end = bin.indexOf("endstream", dataStart);
    if (end < 0) return;
    // Dictionary: nearest `<<` before the keyword, bounded look-back window.
    const win = bin.slice(Math.max(0, kw - 4096), kw);
    const open = win.lastIndexOf("<<");
    const dict = open >= 0 ? win.slice(open) : win;
    yield { dict, data: bin.slice(dataStart, end) };
    pos = end + 9;
  }
}

export function jsFallbackExtract(pdf: Uint8Array): { pages: string[]; truncated: boolean } {
  const bin = Buffer.from(pdf).toString("latin1");
  const pages: string[] = [];
  let inflatedTotal = 0;
  let truncated = false;
  for (const { dict, data } of scanStreams(bin)) {
    if (/\/Subtype\s*\/(Image|XML)|\/Type\s*\/(XObject|Metadata|XRef|ObjStm)|\/Length1|\/FontFile/.test(dict)) continue;
    let buf = Buffer.from(data, "latin1");
    if (/\/FlateDecode/.test(dict)) {
      const budget = Math.min(MAX_STREAM_INFLATE, MAX_TOTAL_INFLATE - inflatedTotal);
      if (budget <= 0) {
        truncated = true;
        break;
      }
      try {
        buf = inflateSync(buf, { maxOutputLength: budget });
      } catch {
        continue; // corrupt or over budget (zip bomb) -> skip this stream
      }
      inflatedTotal += buf.byteLength;
    } else if (/\/Filter/.test(dict)) {
      continue;
    }
    const content = buf.toString("latin1");
    if (!content.includes("BT") || !/T[jJ]/.test(content)) continue;
    const text = extractTextFromContentStream(content);
    if (text.replace(/\s/g, "").length > 20) pages.push(text);
    if (pages.length >= MAX_PAGES) {
      truncated = true;
      break;
    }
  }
  const capped = capPages(pages);
  return { pages: capped.pages, truncated: truncated || capped.truncated };
}

export async function extractPages(file: string): Promise<{ pages: string[]; extractor: PagesDoc["extractor"]; warnings: string[] }> {
  const warnings: string[] = [];
  if (hasPdftotext()) {
    try {
      const r = await runPdftotext(file);
      if (r.truncated) warnings.push("datasheet text truncated (size/page cap)");
      if (r.pages.some((p) => p.trim().length > 0)) return { pages: r.pages, extractor: "pdftotext", warnings };
      warnings.push("pdftotext produced no text (scanned/image-only PDF?)");
    } catch (err) {
      warnings.push(`pdftotext failed: ${err instanceof Error ? err.message : String(err)}`);
    }
  } else {
    warnings.push(
      "pdftotext not found on PATH; used built-in JS fallback (page numbers approximate, CID-font text may be missing). Install poppler-utils for best results."
    );
  }
  const r = jsFallbackExtract(new Uint8Array(readFileSync(file)));
  if (r.truncated) warnings.push("datasheet text truncated (size/page/inflate cap)");
  if (r.pages.length === 0) warnings.push("JS fallback extracted no text from this PDF");
  return { pages: r.pages, extractor: "js-fallback", warnings };
}

const inflight = new Map<string, Promise<PagesResult>>();

/** Download (once) + extract (once) a datasheet PDF. Cache-first; offline-aware; concurrent calls deduped. */
export async function getDatasheetPages(url: string): Promise<PagesResult> {
  const key = datasheetKey(url);
  const cached = readJson<PagesDoc>(pagesPath(key), PAGES_JSON_MAX_BYTES);
  if (validPages(cached)) return { doc: cached, cache: "hit" };
  const fx = readJson<PagesDoc>(safeJoin(FIXTURES_DIR, "datasheets", `${key}.pages.json`), PAGES_JSON_MAX_BYTES);
  if (validPages(fx)) return { doc: fx, cache: "fixture" };
  if (isOffline()) throw new OfflineError(`datasheet text for ${url} not cached`);

  const pending = inflight.get(key);
  if (pending) return pending;
  const p = (async (): Promise<PagesResult> => {
    await assertSafeUrl(url);
    const file = pdfPath(key);
    if (!existsSync(file)) {
      const r = await safeFetch(url, { timeoutMs: PDF_TIMEOUT_MS, maxBytes: PDF_MAX_BYTES, accept: "application/pdf" });
      const magic = Buffer.from(r.body.subarray(0, 1024)).toString("latin1");
      if (!magic.includes("%PDF-")) throw new Error(`downloaded datasheet is not a PDF (content-type ${r.contentType || "?"})`);
      atomicWrite(file, r.body, datasheetCacheDir(), false);
      log(`datasheet cached: ${url} -> ${file} (${r.body.byteLength} bytes)`);
    }
    const { pages, extractor, warnings } = await extractPages(file);
    const doc: PagesDoc = { url, extractor, pages, ...(warnings.length ? { warnings } : {}) };
    writeJson(pagesPath(key), doc, datasheetCacheDir(), false);
    return { doc, cache: "downloaded" };
  })();
  inflight.set(key, p);
  try {
    return await p;
  } finally {
    inflight.delete(key);
  }
}
