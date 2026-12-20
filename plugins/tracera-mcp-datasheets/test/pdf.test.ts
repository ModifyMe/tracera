import { afterEach, beforeEach, describe, expect, test } from "bun:test";
import { existsSync, mkdirSync, readFileSync, truncateSync, writeFileSync } from "node:fs";
import { join } from "node:path";
import { deflateSync } from "node:zlib";

import { PDF_MAX_BYTES, setNetworkHooks } from "../src/net.ts";
import {
  MAX_STREAMS,
  datasheetKey,
  extractPages,
  extractTextFromContentStream,
  extractTextFromContentStreamWithStatus,
  getDatasheetPages,
  hasPdftotext,
  jsFallbackExtract,
} from "../src/pdf.ts";
import { PUBLIC_LOOKUP, type Sandbox, sandbox } from "./helpers.ts";

/** Build a tiny but valid multi-page PDF with FlateDecode content streams. */
export function makePdf(pages: string[][]): Uint8Array {
  const objs: string[] = [];
  const contentIds: number[] = [];
  const pageIds: number[] = [];
  let next = 3;
  const font = next++;
  const bodies: Array<{ id: number; data: string; dict: string }> = [];
  for (const lines of pages) {
    const ops = ["BT", "/F1 10 Tf", "50 750 Td", "12 TL"];
    lines.forEach((l, i) => {
      const esc = l.replace(/\\/g, "\\\\").replace(/\(/g, "\\(").replace(/\)/g, "\\)");
      ops.push(i === 0 ? `(${esc}) Tj` : `T* (${esc}) Tj`);
    });
    ops.push("ET");
    const raw = deflateSync(Buffer.from(ops.join("\n"), "latin1"));
    const cid = next++;
    contentIds.push(cid);
    bodies.push({ id: cid, data: raw.toString("latin1"), dict: `<< /Length ${raw.length} /Filter /FlateDecode >>` });
    pageIds.push(next++);
  }
  let out = "%PDF-1.4\n%\xe2\xe3\xcf\xd3\n";
  const offsets: Record<number, number> = {};
  const add = (id: number, s: string) => {
    offsets[id] = Buffer.byteLength(out, "latin1");
    out += `${id} 0 obj\n${s}\nendobj\n`;
  };
  add(1, "<< /Type /Catalog /Pages 2 0 R >>");
  add(2, `<< /Type /Pages /Kids [${pageIds.map((p) => `${p} 0 R`).join(" ")}] /Count ${pageIds.length} >>`);
  add(font, "<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>");
  bodies.forEach((b, i) => {
    add(b.id, `${b.dict}\nstream\n${b.data}\nendstream`);
    add(pageIds[i], `<< /Type /Page /Parent 2 0 R /MediaBox [0 0 612 792] /Contents ${b.id} 0 R /Resources << /Font << /F1 ${font} 0 R >> >> >>`);
  });
  const max = next - 1;
  const xref = Buffer.byteLength(out, "latin1");
  out += `xref\n0 ${max + 1}\n0000000000 65535 f \n`;
  for (let i = 1; i <= max; i++) out += `${String(offsets[i] ?? 0).padStart(10, "0")} 00000 n \n`;
  out += `trailer\n<< /Size ${max + 1} /Root 1 0 R >>\nstartxref\n${xref}\n%%EOF\n`;
  void objs;
  void contentIds;
  return new Uint8Array(Buffer.from(out, "latin1"));
}

const PAGES = [
  ["XR9 Regulator", "1 Features", "Wide input range"],
  ["6.1 Absolute Maximum Ratings", "ENA -0.3 7 V", "VIN -0.3 40 V"],
  ["10 Layout", "Use thermal vias under the exposed pad"],
];

let sb: Sandbox;
beforeEach(() => {
  sb = sandbox();
});
afterEach(() => sb.restore());

describe("pure-JS fallback extractor", () => {
  test("content-stream text operators", () => {
    expect(extractTextFromContentStream("BT (Hello) Tj T* [(Wor) -50 (ld)] TJ ET")).toBe("Hello\nWorld");
    expect(extractTextFromContentStream("BT (a\\(b\\)) Tj 0 -12 Td (next) Tj ET")).toBe("a(b)\nnext");
  });
  test("multi-page FlateDecode PDF", () => {
    const { pages } = jsFallbackExtract(makePdf(PAGES));
    expect(pages.length).toBe(3);
    expect(pages[1]).toContain("6.1 Absolute Maximum Ratings");
    expect(pages[1]).toContain("ENA -0.3 7 V");
  });

  test("R3-D3(a): 300 zip-bomb streams stop cleanly at MAX_TOTAL_INFLATE in < 50 ms with truncated=true", () => {
    const bomb = deflateSync(Buffer.alloc(16 * 1024 * 1024)); // each > 8 MB MAX_STREAM_INFLATE
    const objHead = Buffer.from(`<< /Length ${bomb.length} /Filter /FlateDecode >>\nstream\n`, "latin1");
    const objTail = Buffer.from("\nendstream\n", "latin1");
    const parts: Buffer[] = [Buffer.from("%PDF-1.4\n", "latin1")];
    for (let i = 0; i < 300; i++) parts.push(objHead, bomb, objTail);
    parts.push(Buffer.from("%%EOF\n", "latin1"));
    const pdf = new Uint8Array(Buffer.concat(parts));

    const t0 = performance.now();
    const r = jsFallbackExtract(pdf);
    const dt = performance.now() - t0;
    expect(r.truncated).toBe(true);
    expect(r.pages).toEqual([]);
    expect(dt).toBeLessThan(50);
  });

  test("R3-D3(b): 5 MB stream with no Td/ET line breaks stops strictly at maxChars (<= 1000 chars)", () => {
    // Repeated Tj tokens totaling > 5 MB on a single line with zero Td/T*/ET line breaks
    const repeatedTj = `BT ${"(ABCDEFGHIJ) Tj ".repeat(350_000)} ET`;
    expect(repeatedTj.length).toBeGreaterThan(5 * 1024 * 1024);
    const t0 = performance.now();
    const r1 = extractTextFromContentStreamWithStatus(repeatedTj, 1000);
    expect(performance.now() - t0).toBeLessThan(50);
    expect(r1.truncated).toBe(true);
    expect(r1.text.length).toBeLessThanOrEqual(1000);
    expect(r1.text.length).toBe(1000);

    // Also single 5 MB literal string with no line breaks
    const singleBig = `BT (${"X".repeat(5 * 1024 * 1024)}) Tj ET`;
    const r2 = extractTextFromContentStreamWithStatus(singleBig, 1000);
    expect(r2.truncated).toBe(true);
    expect(r2.text.length).toBeLessThanOrEqual(1000);
    expect(r2.text.length).toBe(1000);

    // Also arr/strs/nums floods without operators
    const arrFlood = `BT [ ${"(A) ".repeat(100_000)} ] TJ ET`;
    const r3 = extractTextFromContentStreamWithStatus(arrFlood, 1000);
    expect(r3.truncated).toBe(true);
    expect(r3.text.length).toBeLessThanOrEqual(1000);

    const numsFlood = `BT ${"1 ".repeat(100_000)} 0 -12 Td (end) Tj ET`;
    const r4 = extractTextFromContentStreamWithStatus(numsFlood, 1000);
    expect(r4.truncated).toBe(true);
  });

  test("R3-D3: MAX_STREAMS cap stops scanning excessive streams", () => {
    const streamObj = "<< /Length 4 >>\nstream\nabcd\nendstream\n";
    const pdf = new Uint8Array(Buffer.from(`%PDF-1.4\n${streamObj.repeat(MAX_STREAMS + 50)}%%EOF\n`, "latin1"));
    const r = jsFallbackExtract(pdf);
    expect(r.truncated).toBe(true);
  });

  test("R3-D3: extractPages rejects oversized (> PDF_MAX_BYTES) and non-regular files before readFileSync", async () => {
    process.env.TRACERA_NO_PDFTOTEXT = "1";
    const bigFile = join(sb.root, "huge.pdf");
    writeFileSync(bigFile, "%PDF-1.4\n");
    truncateSync(bigFile, PDF_MAX_BYTES + 1); // sparse file: > PDF_MAX_BYTES without writing 15 MB
    await expect(extractPages(bigFile)).rejects.toThrow(/PDF file too large/);

    const dirPath = join(sb.root, "not-a-file");
    mkdirSync(dirPath);
    await expect(extractPages(dirPath)).rejects.toThrow(/non-regular PDF file/);
  });
});

describe("getDatasheetPages", () => {
  const URL_ = "https://datasheet.example.com/xr9.pdf";

  test("downloads once, caches pdf + pages.json, then serves from cache (JS fallback)", async () => {
    process.env.TRACERA_NO_PDFTOTEXT = "1";
    let n = 0;
    const pdf = makePdf(PAGES);
    setNetworkHooks({ lookup: PUBLIC_LOOKUP, fetch: async () => (n++, new Response(Buffer.from(pdf), { status: 200, headers: { "content-type": "application/pdf" } })) });
    const a = await getDatasheetPages(URL_);
    expect(a.cache).toBe("downloaded");
    expect(a.doc.extractor).toBe("js-fallback");
    expect(a.doc.warnings?.join(" ")).toContain("pdftotext not found");
    expect(a.doc.pages[1]).toContain("Absolute Maximum Ratings");
    const key = datasheetKey(URL_);
    expect(existsSync(join(sb.dsCache, "pdf", `${key}.pdf`))).toBe(true);
    expect(JSON.parse(readFileSync(join(sb.dsCache, "pdf", `${key}.pages.json`), "utf8")).pages.length).toBe(3);
    const b = await getDatasheetPages(URL_);
    expect(b.cache).toBe("hit");
    expect(n).toBe(1);
  });

  test.skipIf(!hasPdftotext())("uses pdftotext -layout when available (page split on form feed)", async () => {
    setNetworkHooks({ lookup: PUBLIC_LOOKUP, fetch: async () => new Response(Buffer.from(makePdf(PAGES)), { status: 200 }) });
    const r = await getDatasheetPages("https://datasheet.example.com/xr9b.pdf");
    expect(r.doc.extractor).toBe("pdftotext");
    expect(r.doc.pages.length).toBe(3);
    expect(r.doc.pages[1]).toContain("ENA -0.3 7 V");
  });

  test("rejects non-PDF bodies", async () => {
    setNetworkHooks({ lookup: PUBLIC_LOOKUP, fetch: async () => new Response("<html>login</html>", { status: 200, headers: { "content-type": "text/html" } }) });
    await expect(getDatasheetPages("https://datasheet.example.com/fake.pdf")).rejects.toThrow(/not a PDF/);
  });

  test("blocks private datasheet hosts and http", async () => {
    setNetworkHooks({ lookup: async () => ["10.0.0.1"], fetch: async () => new Response("x") });
    await expect(getDatasheetPages("https://intranet.example.com/a.pdf")).rejects.toThrow(/private/);
    await expect(getDatasheetPages("http://datasheet.example.com/a.pdf")).rejects.toThrow(/HTTPS only/);
  });

  test("offline without cache → OfflineError", async () => {
    process.env.TRACERA_OFFLINE = "1";
    await expect(getDatasheetPages("https://datasheet.example.com/never.pdf")).rejects.toThrow(/TRACERA_OFFLINE=1/);
  });
});
