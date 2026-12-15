import { afterEach, beforeEach, describe, expect, test } from "bun:test";
import { existsSync, readFileSync } from "node:fs";
import { join } from "node:path";
import { deflateSync } from "node:zlib";

import { setNetworkHooks } from "../src/net.ts";
import { datasheetKey, extractTextFromContentStream, getDatasheetPages, hasPdftotext, jsFallbackExtract } from "../src/pdf.ts";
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
