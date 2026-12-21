/**
 * Datasheet section chunker + BM25 topic retrieval with hardware synonym expansion
 * (English + Chinese, since LCSC often serves CN datasheets) and token budgeting.
 */

export type KnownTopic = "summary" | "pinout" | "abs_max" | "typical_app" | "equations" | "strapping" | "layout";

export const TOPIC_SYNONYMS: Record<KnownTopic, string[]> = {
  summary: [
    "features", "description", "general description", "overview", "applications", "key specifications",
    "特性", "概述", "产品概述", "应用",
  ],
  pinout: [
    "pin configuration", "pin functions", "pin description", "pin descriptions", "pin assignment", "pinout",
    "pin connections", "terminal functions", "thermal pad", "exposed pad", "powerpad", "nc", "no connect",
    "管脚定义", "管脚描述", "管脚布局", "引脚", "管脚",
  ],
  abs_max: [
    "absolute maximum ratings", "absolute maximum", "maximum ratings", "recommended operating conditions",
    "esd ratings", "esd", "junction temperature", "storage temperature", "input voltage", "supply voltage",
    "绝对最大额定值", "推荐工作条件", "静电放电", "电源管脚电压",
  ],
  typical_app: [
    "typical application", "typical applications", "application circuit", "reference schematic", "reference design",
    "decoupling", "bootstrap", "boot capacitor", "inductor", "catch diode", "input capacitor", "output capacitor",
    "典型应用", "外围设计原理图", "应用电路", "原理图",
  ],
  equations: [
    "feedback resistor", "feedback", "voltage reference", "vref", "vout", "output voltage", "output voltage programming",
    "setting the output voltage", "current limit", "switching frequency", "frequency", "r1", "r2", "equation",
    "输出电压", "反馈电阻",
  ],
  strapping: [
    "strapping pins", "strapping", "boot mode", "boot", "en", "chip_pu", "io0", "gpio0", "gpio45", "gpio46", "gpio3",
    "crystal", "32.768 khz", "xtal", "xtal_32k", "rtc", "download boot", "spi boot",
    "strapping 管脚", "启动模式", "晶振", "外部晶振",
  ],
  layout: [
    "pcb layout", "layout guidelines", "layout", "layout example", "antenna keepout", "keepout", "keep-out",
    "thermal vias", "thermal via", "ground plane", "switching loop", "copper area", "placement",
    "布局", "天线", "净空区", "pcb 设计",
  ],
};

const STOP = new Set(["the", "and", "for", "with", "of", "to", "in", "on", "a", "an", "is", "are", "be", "by", "or", "at", "as", "this", "that", "from"]);

/** Wide scripts tokenized as bigrams: CJK ideographs, kana, Hangul. */
const CJK_RE = /[\u3040-\u30ff\u3400-\u9fff\uf900-\ufaff\uac00-\ud7af]/;

/** Lowercased tokens: latin words/numbers (split on `_`, keep decimals) + CJK bigrams. */
export function tokenize(text: string): string[] {
  const out: string[] = [];
  const lower = text.toLowerCase();
  const re = /[a-z0-9]+(?:\.[0-9]+)?|[\u3040-\u30ff\u3400-\u9fff\uf900-\ufaff\uac00-\ud7af]+/g;
  let m: RegExpExecArray | null;
  while ((m = re.exec(lower)) !== null) {
    const t = m[0];
    if (CJK_RE.test(t[0])) {
      if (t.length === 1) out.push(t);
      for (let i = 0; i + 1 < t.length; i++) out.push(t.slice(i, i + 2));
    } else if (!STOP.has(t)) {
      out.push(t);
    }
  }
  return out;
}

/**
 * Conservative token estimate: ~4 ASCII chars per token, and every non-ASCII code point
 * (CJK, kana, Hangul, fullwidth punctuation, µ, Ω, –, ·, ⚠, …) counts as one full token.
 */
export function estimateTokens(s: string): number {
  let ascii = 0;
  let wide = 0;
  for (const ch of s) {
    if (ch.codePointAt(0)! <= 0x7f) ascii += 1;
    else wide += 1;
  }
  return Math.ceil(ascii / 4) + wide;
}

export interface Chunk {
  page: number; // 1-based
  heading: string;
  lines: string[];
}

const MAX_DOT_LEADER_LEN = 240;

function isAsciiDigit(ch: string): boolean {
  return ch >= "0" && ch <= "9";
}

function isWsChar(ch: string): boolean {
  return ch === " " || ch === "\t" || ch === "\r" || ch === "\n" || ch === "\f" || ch === "\v" || ch === "\u00a0";
}

/** Table-of-contents / list-of-figures line ("6.1 Absolute Maximum Ratings ...... 4", "4.1  绝对最大额定值  16"). */
export function isDotLeader(l: string): boolean {
  if (l.length > MAX_DOT_LEADER_LEN) return false;
  // Linear O(N) check for `\.{5,}\s*\d+\s*$`
  {
    let i = l.length - 1;
    while (i >= 0 && isWsChar(l[i]!)) i--;
    let digits = 0;
    while (i >= 0 && isAsciiDigit(l[i]!)) {
      digits++;
      i--;
    }
    if (digits > 0) {
      while (i >= 0 && isWsChar(l[i]!)) i--;
      let dots = 0;
      while (i >= 0 && l[i] === ".") {
        dots++;
        i--;
      }
      if (dots >= 5) return true;
    }
  }
  // Linear O(N) check for `(\.\s){5,}`
  {
    let run = 0;
    for (let i = 0; i + 1 < l.length; ) {
      if (l[i] === "." && isWsChar(l[i + 1]!)) {
        run++;
        if (run >= 5) return true;
        i += 2;
      } else {
        run = 0;
        i++;
      }
    }
  }
  const t = l.trim();
  if (t.length < 6) return false;
  // Linear O(N) check for TOC/list-of-figures lines ending in `\s{2,}\d{1,3}`
  // while rejecting trailing numeric table columns (`\s[–-]?\d+(?:\.\d+)?\s{2,}\d{1,3}$`).
  let end = t.length - 1;
  let pageDigits = 0;
  while (end >= 0 && isAsciiDigit(t[end]!)) {
    pageDigits++;
    end--;
  }
  if (pageDigits < 1 || pageDigits > 3) return false;
  let gap = 0;
  while (end >= 0 && isWsChar(t[end]!)) {
    gap++;
    end--;
  }
  if (gap < 2) return false;
  const bodyEnd = end + 1;
  const preGap = t.slice(0, bodyEnd);
  if (/\s[–-]?\d+(?:\.\d+)?$/.test(preGap)) return false;

  const prefix = /^(?:表|图|Table|Figure|\d{1,2}(?:\.\d{1,2}){0,3})/.exec(preGap);
  if (!prefix) return false;
  let p = prefix[0].length;
  let ws1 = 0;
  while (p < bodyEnd && isWsChar(preGap[p]!)) {
    ws1++;
    p++;
  }
  const afterWs1 = p;
  if (p < bodyEnd && isAsciiDigit(preGap[p]!)) {
    while (p < bodyEnd && isAsciiDigit(preGap[p]!)) p++;
    if (p < bodyEnd && (preGap[p] === ":" || preGap[p] === "：")) p++;
    let ws2 = 0;
    while (p < bodyEnd && isWsChar(preGap[p]!)) {
      ws2++;
      p++;
    }
    if (ws2 === 0) {
      if (ws1 === 0) return false;
      p = afterWs1;
    }
  } else {
    if (p < bodyEnd && (preGap[p] === ":" || preGap[p] === "：")) p++;
    let ws2 = 0;
    while (p < bodyEnd && isWsChar(preGap[p]!)) {
      ws2++;
      p++;
    }
    if (ws1 === 0 && ws2 === 0) return false;
  }
  const bodyLen = bodyEnd - p;
  return bodyLen >= 2 && bodyLen <= 81;
}

/** Collapse layout whitespace (keeps a 2-space column separator). */
export function cleanLine(l: string): string {
  return l.replace(/\t/g, "  ").replace(/\s{3,}/g, "  ").replace(/\s+$/g, "").replace(/^\s+/, "");
}

const NUM_HEADING = /^(\d{1,2}(?:\.\d{1,2}){0,3})\.?\s+([A-Za-z㐀-鿿][^]{1,80})$/;
const CAPS_HEADING = /^[A-Z][A-Z0-9 ,&/()\-]{5,70}(\s*\((Note|NOTE)\s*\d+\))?$/;

export function detectHeading(rawLine: string): string | null {
  const lead = rawLine.length - rawLine.trimStart().length;
  if (lead > 12) return null;
  const firstCol = rawLine.trim().split(/\s{3,}/)[0] ?? "";
  if (firstCol.length < 4 || firstCol.length > 90 || isDotLeader(rawLine)) return null;
  if (NUM_HEADING.test(firstCol)) {
    const m = firstCol.match(NUM_HEADING)!;
    // Reject table rows like "6   GND  ..." (number + single short token) & numeric rows.
    if (/^[A-Z0-9_/]{1,6}$/.test(m[2].trim())) return null;
    if (/^[\d.\s%±–-]+$/.test(m[2])) return null;
    return firstCol;
  }
  if (CAPS_HEADING.test(firstCol)) {
    // ALL-CAPS headings need >= 2 real words ("PIN CONNECTIONS"), unlike table rows ("VSENSE 4").
    const words = firstCol.replace(/\((Note|NOTE)\s*\d+\)/, "").trim().split(/\s+/);
    if (words.length >= 2 && words.length <= 8 && words.every((w) => /[A-Z]{2,}/.test(w))) return firstCol;
  }
  return null;
}

const MAX_CHUNK_LINES = 45;

function boilerKey(l: string): string {
  return cleanLine(l).toLowerCase().replace(/\d+/g, "#");
}

/** Lines (digits normalized) repeated on >= 30% of pages: running headers/footers. */
export function findBoilerplate(pages: string[]): Set<string> {
  const out = new Set<string>();
  if (pages.length < 4) return out;
  const counts = new Map<string, number>();
  for (const p of pages) {
    const seen = new Set<string>();
    for (const l of p.split("\n")) {
      const k = boilerKey(l);
      if (k.length >= 4 && !seen.has(k)) {
        seen.add(k);
        counts.set(k, (counts.get(k) ?? 0) + 1);
      }
    }
  }
  const thresh = Math.max(3, Math.ceil(pages.length * 0.3));
  for (const [k, n] of counts) if (n >= thresh) out.add(k);
  return out;
}

export function chunkPages(pages: string[]): Chunk[] {
  const chunks: Chunk[] = [];
  const boiler = findBoilerplate(pages);
  pages.forEach((pageText, i) => {
    const page = i + 1;
    let cur: Chunk = { page, heading: "", lines: [] };
    const push = () => {
      if (cur.lines.some((l) => l.trim().length > 0)) chunks.push(cur);
    };
    for (const raw of pageText.split("\n")) {
      if (boiler.size && boiler.has(boilerKey(raw))) continue;
      const h = detectHeading(raw);
      if (h) {
        push();
        cur = { page, heading: h, lines: [cleanLine(raw)] };
        continue;
      }
      const c = cleanLine(raw);
      if (c.length === 0 && (cur.lines.length === 0 || cur.lines[cur.lines.length - 1] === "")) continue;
      cur.lines.push(c);
      if (cur.lines.length >= MAX_CHUNK_LINES) {
        push();
        cur = { page, heading: cur.heading ? `${cur.heading} (cont.)` : "", lines: [] };
      }
    }
    push();
  });
  return chunks;
}

export interface ScoredChunk extends Chunk {
  score: number;
  lineScores: number[];
  headingMatch: boolean;
}

export interface TopicQuery {
  terms: Map<string, number>; // token -> weight
  phrases: string[]; // lowercase phrases for heading/phrase bonus
}

export function buildTopicQuery(topic: string, extraTerms: string[] = []): TopicQuery {
  const key = topic.trim().toLowerCase().replace(/[\s-]+/g, "_") as KnownTopic;
  const phrases = TOPIC_SYNONYMS[key] ? [...TOPIC_SYNONYMS[key]] : [];
  if (!TOPIC_SYNONYMS[key]) {
    phrases.push(topic.trim().toLowerCase());
    // Partial expansion: free-text topics that mention a known topic word borrow its synonyms.
    for (const [k, syns] of Object.entries(TOPIC_SYNONYMS)) {
      if (topic.toLowerCase().includes(k.replace("_", " ")) || topic.toLowerCase().includes(k)) phrases.push(...syns);
    }
  }
  const terms = new Map<string, number>();
  const add = (t: string, w: number) => terms.set(t, Math.max(terms.get(t) ?? 0, w));
  for (const p of phrases) for (const t of tokenize(p)) add(t, 1);
  for (const e of extraTerms) for (const t of tokenize(e)) add(t, 0.5);
  if (!TOPIC_SYNONYMS[key]) for (const t of tokenize(topic)) add(t, 2);
  return { terms, phrases: phrases.map((p) => p.toLowerCase()).filter((p) => p.length >= 3 || CJK_RE.test(p)) };
}

/** BM25 (k1=1.2, b=0.75) + heading/phrase bonuses − table-of-contents penalty. */
export function scoreChunks(chunks: Chunk[], q: TopicQuery): ScoredChunk[] {
  const k1 = 1.2;
  const b = 0.75;
  const docs = chunks.map((c) => tokenize(c.lines.join("\n")));
  const N = docs.length || 1;
  const avgdl = docs.reduce((s, d) => s + d.length, 0) / N || 1;
  const df = new Map<string, number>();
  for (const d of docs) for (const t of new Set(d)) if (q.terms.has(t)) df.set(t, (df.get(t) ?? 0) + 1);

  const idf = (t: string) => {
    const n = df.get(t) ?? 0;
    return Math.log(1 + (N - n + 0.5) / (n + 0.5));
  };

  return chunks.map((c, i) => {
    const d = docs[i];
    const tf = new Map<string, number>();
    for (const t of d) if (q.terms.has(t)) tf.set(t, (tf.get(t) ?? 0) + 1);
    let s = 0;
    for (const [t, f] of tf) {
      const w = q.terms.get(t) ?? 0;
      s += w * idf(t) * ((f * (k1 + 1)) / (f + k1 * (1 - b + (b * d.length) / avgdl)));
    }
    const heading = c.heading.toLowerCase();
    const body = c.lines.join("\n").toLowerCase();
    let bonus = 0;
    let headingMatch = false;
    q.phrases.forEach((p, idx) => {
      if (heading && (p.length >= 4 || CJK_RE.test(p)) && heading.includes(p)) {
        // Canonical (first-listed) synonyms are the section names we most want.
        bonus += (4 + p.length / 8) * (idx < 2 ? 1.75 : 1);
        headingMatch = true;
      }
      else if (p.length >= 6 && body.includes(p)) bonus += 1;
    });
    s += Math.min(bonus, 28);
    const nonEmpty = c.lines.filter((l) => l.trim());
    const toc = nonEmpty.filter(isDotLeader).length / Math.max(1, nonEmpty.length);
    if (toc > 0.25) s *= 0.15;
    const lineScores = c.lines.map((l) => {
      let ls = 0;
      for (const t of tokenize(l)) ls += (q.terms.get(t) ?? 0) * (df.has(t) ? idf(t) : 0);
      const ll = l.toLowerCase();
      for (const p of q.phrases) if (p.length >= 6 && ll.includes(p)) ls += 2;
      return ls;
    });
    return { ...c, score: s, lineScores, headingMatch };
  });
}

/** Cut a contiguous window of lines around the best-scoring lines to fit `budgetTokens`. */
export function excerptChunk(c: ScoredChunk, budgetTokens: number): string {
  const header = `[p.${c.page}]${c.heading ? ` ${cleanLine(c.heading)}` : ""}`;
  const lines = c.lines;
  const full = lines.join("\n");
  if (estimateTokens(header + "\n" + full) <= budgetTokens) {
    return `${header}\n${lines.filter((l, i) => l.trim() && !(i === 0 && c.heading && l === cleanLine(c.heading))).join("\n")}`.trimEnd();
  }
  // Section whose heading matched the topic: read it from the top (tables follow headings).
  // Otherwise anchor on the best-scoring line (ties -> earliest).
  let best = 0;
  if (!c.headingMatch) {
    for (let i = 1; i < lines.length; i++) if (c.lineScores[i] > c.lineScores[best]) best = i;
  }
  let lo = best;
  let hi = best;
  let used = estimateTokens(header) + estimateTokens(lines[best]) + 1;
  // Grow forward-biased (tables follow their header row), 2 forward : 1 back.
  let step = 0;
  while (true) {
    const tryFwd = step % 3 !== 2;
    let grew = false;
    for (const dir of tryFwd ? [1, -1] : [-1, 1]) {
      const idx = dir === 1 ? hi + 1 : lo - 1;
      if (idx < 0 || idx >= lines.length) continue;
      const cost = estimateTokens(lines[idx]) + 1;
      if (used + cost > budgetTokens) continue;
      used += cost;
      if (dir === 1) hi = idx;
      else lo = idx;
      grew = true;
      break;
    }
    if (!grew) break;
    step++;
  }
  const body = lines.slice(lo, hi + 1).filter((l) => l.trim());
  if (lo === 0 && c.heading && body[0] === cleanLine(c.heading)) body.shift();
  return `${header}${lo > 0 ? " …" : ""}\n${body.join("\n")}${hi < lines.length - 1 ? "\n…" : ""}`.trimEnd();
}

export interface RetrievedExcerpt {
  page: number;
  heading: string;
  score: number;
  text: string;
}

/** Retrieve top excerpts for `topic` from page texts, fitting within `budgetTokens`. */
export function retrieve(pages: string[], topic: string, budgetTokens: number, extraTerms: string[] = []): RetrievedExcerpt[] {
  if (budgetTokens < 40 || pages.length === 0) return [];
  const q = buildTopicQuery(topic, extraTerms);
  const all = scoreChunks(chunkPages(pages), q);
  const scored = all.filter((c) => c.score > 0.5).sort((a, b) => b.score - a.score || a.page - b.page);
  if (scored.length === 0) return [];
  const top = scored[0].score;
  const picks = scored.filter((c) => c.score >= top * 0.25).slice(0, 4);

  // Reserve a slice of the budget for high-signal single lines from non-excerpted chunks.
  const keyReserve = budgetTokens >= 200 ? Math.min(160, Math.floor(budgetTokens * 0.2)) : 0;
  const out: RetrievedExcerpt[] = [];
  let remaining = budgetTokens - keyReserve;
  const used = new Set<ScoredChunk>();
  for (let i = 0; i < picks.length && remaining >= 40; i++) {
    // First (best) excerpt may take up to 60% of the budget, later ones share the rest.
    const share = i === 0 ? Math.max(Math.floor(budgetTokens * 0.6), Math.min(remaining, 120)) : remaining;
    const alloc = Math.min(remaining, share);
    const text = excerptChunk(picks[i], alloc - 2);
    const cost = estimateTokens(text) + 2;
    if (cost > remaining) break;
    out.push({ page: picks[i].page, heading: picks[i].heading, score: picks[i].score, text });
    used.add(picks[i]);
    remaining -= cost;
  }

  remaining += keyReserve;
  const lines = keyLines(all, used, out.map((o) => o.text).join("\n"), remaining - 6);
  if (lines.length) out.push({ page: 0, heading: "key lines", score: 0, text: `key lines:\n${lines.join("\n")}` });
  return out;
}

/** Highest-scoring individual lines (page-cited) not already shown. */
export function keyLines(chunks: ScoredChunk[], exclude: Set<ScoredChunk>, shown: string, budget: number, max = 5): string[] {
  if (budget < 20) return [];
  const cands: Array<{ s: number; page: number; line: string }> = [];
  for (const c of chunks) {
    if (exclude.has(c)) continue;
    c.lines.forEach((l, i) => {
      const t = l.trim();
      if (t.length < 8 || isDotLeader(t) || shown.includes(t)) return;
      if (c.lineScores[i] > 0) cands.push({ s: c.lineScores[i], page: c.page, line: t });
    });
  }
  if (cands.length === 0) return [];
  cands.sort((a, b) => b.s - a.s || a.page - b.page);
  const best = cands[0].s;
  const out: string[] = [];
  const seen = new Set<string>();
  let usedTok = 0;
  for (const c of cands) {
    if (out.length >= max || c.s < best * 0.35) break;
    if (seen.has(c.line)) continue;
    const line = `[p.${c.page}] ${c.line.length > 220 ? `${c.line.slice(0, 219)}…` : c.line}`;
    const cost = estimateTokens(line) + 1;
    if (usedTok + cost > budget) continue;
    seen.add(c.line);
    out.push(line);
    usedTok += cost;
  }
  return out;
}

/** Hard-trim arbitrary text to a token budget on line boundaries. */
export function trimToTokens(text: string, budget: number): string {
  if (estimateTokens(text) <= budget) return text;
  const lines = text.split("\n");
  const out: string[] = [];
  let used = 2;
  for (const l of lines) {
    const c = estimateTokens(l) + 1;
    if (used + c > budget) break;
    out.push(l);
    used += c;
  }
  return out.join("\n") + "\n…[truncated to max_tokens]";
}
