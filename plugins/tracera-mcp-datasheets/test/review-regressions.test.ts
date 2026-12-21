/**
 * Regression tests for the adversarial review findings (one describe per finding).
 */

import { afterEach, beforeEach, describe, expect, test } from "bun:test";
import { existsSync, mkdirSync, readFileSync, readdirSync, symlinkSync, writeFileSync } from "node:fs";
import { join, resolve } from "node:path";
import { deflateSync } from "node:zlib";

import { resolveLcscUri } from "../../tracera-plugin-parts/src/resolver.ts";
import { writeJson } from "../src/cache.ts";
import { FIXTURES_DIR, hostPluginCacheRoot, traceraHostPartsCacheDir, traceraPartsCacheDir } from "../src/config.ts";
import { sniffId } from "../src/index.ts";
import { assertSafeUrl, isPrivateAddress, setNetworkHooks } from "../src/net.ts";
import { MAX_PAGES, capPages, datasheetKey, extractTextFromContentStream, getDatasheetPages, jsFallbackExtract } from "../src/pdf.ts";
import { type CardPin, classifyPin, traceraSnippet } from "../src/pins.ts";
import { estimateTokens } from "../src/retrieval.ts";
import { handleMessage } from "../src/server.ts";
import { extractPartInfo } from "../src/sources/easyeda.ts";
import { loadKicadIndex, resetKicadMemo } from "../src/sources/kicad.ts";
import { cacheForTracera, queryDatasheet } from "../src/tools.ts";
import { PUBLIC_LOOKUP, type Sandbox, forbidNetwork, jsonResponse, sandbox, textOf } from "./helpers.ts";

const REPO = resolve(import.meta.dir, "..", "..", "..");
const TRACERA = join(REPO, "target", "release", "tracera");
const HAS_TRACERA = existsSync(TRACERA);
const ESP_PDF = "https://datasheet.lcsc.com/datasheet/pdf/24a44651a4767a6582addcdaa9cab2ca.pdf?productCode=C2913201";
const TPS_PDF = "https://datasheet.lcsc.com/datasheet/pdf/7850812068ea4d9ea7625566993d56e4.pdf?productCode=C9864";
const modPages = JSON.parse(readFileSync(join(import.meta.dir, "data", "module.pages.json"), "utf8"));

let sb: Sandbox;
afterEach(() => {
  if (sb) sb.restore();
  sb = undefined as unknown as Sandbox;
});

/** Copy the recorded C9864 EasyEDA JSON and rename symbol pins (number -> new name). */
function renamedFixture(renames: Record<string, string>): unknown {
  const raw = JSON.parse(readFileSync(join(FIXTURES_DIR, "easyeda", "C9864.json"), "utf8"));
  const ds = typeof raw.result.dataStr === "string" ? JSON.parse(raw.result.dataStr) : raw.result.dataStr;
  ds.shape = ds.shape.map((shape: string) => {
    if (!shape.startsWith("P~")) return shape;
    const segs = shape.split("^^");
    const num = segs[4].split("~")[4];
    if (!(num in renames)) return shape;
    const f = segs[3].split("~");
    f[4] = renames[num];
    segs[3] = f.join("~");
    return segs.join("^^");
  });
  raw.result.dataStr = ds;
  return raw;
}

async function tracera(args: string[], xdg: string): Promise<string> {
  const p = Bun.spawn([TRACERA, ...args], { env: { ...process.env, XDG_CACHE_HOME: xdg }, stdout: "pipe", stderr: "pipe" });
  const [o, e] = await Promise.all([new Response(p.stdout).text(), new Response(p.stderr).text(), p.exited]);
  return o + e;
}

describe("#1 cache_for_tracera aliases never merge distinct pins or shadow pad ids", () => {
  beforeEach(() => {
    sb = sandbox({ TRACERA_OFFLINE: "1" });
    forbidNetwork();
    writeJson(join(sb.dsCache, "easyeda", "C999001.json"), renamedFixture({ "1": "CK", "4": "CK#", "7": "3" }));
  });

  test("exact names as keys; name equal to a pad id is not aliased", async () => {
    const dir = join(sb.root, "pc");
    process.env.TRACERA_CACHE_DIR = dir;
    const r = await cacheForTracera({ lcsc_id: "C999001", cache_dir: dir });
    const t = textOf(r);
    expect(r.isError).toBeUndefined();
    const env = JSON.parse(readFileSync(join(dir, "lcsc", "C999001.json"), "utf8"));
    expect(env.pin_aliases.CK).toEqual(["1"]);
    expect(env.pin_aliases["CK#"]).toEqual(["4"]);
    expect(env.pin_aliases["3"]).toBeUndefined();
    expect(t).toContain("⚠ not aliased: 7=3 (collides with pad id '3')");
    const spec = resolveLcscUri("lcsc:C999001");
    expect(spec.pin_aliases.CK).toEqual(["1"]);
    expect(spec.pin_aliases["CK#"]).toEqual(["4"]);
    expect(spec.pin_aliases["3"]).toBeUndefined();
  });

  test("card snippet leaves the shadowing name out of pins()", async () => {
    const t = textOf(await queryDatasheet({ part_id: "lcsc:C999001", topic: "pinout" }));
    expect(t).toContain('pins(1="CK", 4="CK#", 5="ENA", 6="GND", 8="PH", 9="PowerPAD") | nc(["2", "3"])');
    expect(t).toContain("# left out of pins(): 7=3 (collides with pad id '3')");
  });

  test.skipIf(!HAS_TRACERA)("tracera eval: CK and CK# stay separate, nc(\"3\") marks pad 3 (not pad 7)", async () => {
    await cacheForTracera({ lcsc_id: "C999001" }); // default dir = <XDG>/tracera/plugins/parts
    expect(existsSync(join(sb.xdg, "tracera", "plugins", "parts", "lcsc", "C999001.json"))).toBe(true);
    const trc = join(sb.root, "b.trc");
    writeFileSync(
      trc,
      [
        "board(40, 30)",
        'U1 = part("lcsc:C999001") | nc(["2", "3"]) | at(20, 15)',
        'R1 = res("0603", "1k") | at(8, 8)',
        'R2 = res("0603", "1k") | at(8, 22)',
        'net("CLK", [U1.CK, R1.1])',
        'net("CLKN", [U1["CK#"], R2.1])',
        'net("VIN", [U1.7, R1.2, R2.2])',
        "",
      ].join("\n")
    );
    const ev = await tracera(["eval", "--plugin-dir", join(REPO, "plugins"), "--allow-plugins", "parts", trc], sb.xdg);
    expect(ev).not.toContain("ERR_EVAL");
    expect(ev).not.toContain("NC pin U1.7");
    expect(ev).not.toContain("UNROUTED(CLK) U1.1->U1.4");
    const insp = await tracera(["inspect", "--view", "parts", "--part", "U1", "--plugin-dir", join(REPO, "plugins"), "--allow-plugins", "parts", trc], sb.xdg);
    expect(insp).toMatch(/pad 1 @ [^\n]*net=CLK\n/);
    expect(insp).toMatch(/pad 4 @ [^\n]*net=CLKN\n/);
    expect(insp).toMatch(/pad 7 @ [^\n]*net=VIN\n/);
    expect(insp).toMatch(/pad 3 @ [^\n]*net=-\n/);
  }, 30_000);
});

describe("#2 hostile PDFs: linear time, bounded memory", () => {
  beforeEach(() => {
    sb = sandbox();
  });

  test("'<<' flood (was quadratic) extracts in well under a second", () => {
    const pdf = new Uint8Array(Buffer.from(`%PDF-1.4\n${"<<".repeat(400_000)}`, "latin1"));
    const t0 = performance.now();
    jsFallbackExtract(pdf);
    expect(performance.now() - t0).toBeLessThan(1000);
  });

  test("'stream' keyword flood without dictionaries stays linear", () => {
    const pdf = new Uint8Array(Buffer.from(`%PDF-1.4\n${"x stream\nab endstream ".repeat(200_000)}`, "latin1"));
    const t0 = performance.now();
    jsFallbackExtract(pdf);
    expect(performance.now() - t0).toBeLessThan(1500);
  });

  test("unterminated '(' flood in a content stream is linear", () => {
    const t0 = performance.now();
    extractTextFromContentStream(`BT ${"(".repeat(400_000)}`);
    extractTextFromContentStream(`BT ${"<".repeat(400_000)}`);
    expect(performance.now() - t0).toBeLessThan(1000);
  });

  test("zip bomb stream is capped (skipped), no huge allocation", () => {
    const bomb = deflateSync(Buffer.alloc(48 * 1024 * 1024)); // ~48 KB compressed -> 48 MB
    const head = Buffer.from(`%PDF-1.4\n1 0 obj\n<< /Length ${bomb.length} /Filter /FlateDecode >>\nstream\n`, "latin1");
    const tail = Buffer.from("\nendstream\nendobj\n%%EOF\n", "latin1");
    const pdf = new Uint8Array(Buffer.concat([head, bomb, tail]));
    const rss0 = process.memoryUsage().rss;
    const r = jsFallbackExtract(pdf);
    expect(r.pages).toEqual([]);
    expect(process.memoryUsage().rss - rss0).toBeLessThan(40 * 1024 * 1024);
  });

  test("page/text caps", () => {
    const r = capPages(Array.from({ length: MAX_PAGES + 10 }, () => "x"));
    expect(r.pages.length).toBe(MAX_PAGES);
    expect(r.truncated).toBe(true);
  });

  test("concurrent requests for the same uncached PDF download once", async () => {
    process.env.TRACERA_NO_PDFTOTEXT = "1";
    let n = 0;
    const pdf = Buffer.from("%PDF-1.4\n1 0 obj\n<< /Length 44 >>\nstream\nBT (Absolute Maximum Ratings ENA 7 V) Tj ET\nendstream\n%%EOF\n", "latin1");
    setNetworkHooks({ lookup: PUBLIC_LOOKUP, fetch: async () => (n++, new Response(pdf, { status: 200 })) });
    const url = "https://datasheet.example.com/dedupe.pdf";
    const rs = await Promise.all([getDatasheetPages(url), getDatasheetPages(url), getDatasheetPages(url)]);
    expect(n).toBe(1);
    expect(rs[0].doc.pages[0]).toContain("Absolute Maximum Ratings");
  });
});

describe("#3 offline mode makes no DNS / network calls even with datasheet_url", () => {
  test("query_datasheet with datasheet_url while TRACERA_OFFLINE=1", async () => {
    sb = sandbox({ TRACERA_OFFLINE: "1" });
    const net = forbidNetwork();
    const t = textOf(await queryDatasheet({ part_id: "lcsc:C9864", datasheet_url: "https://attacker-canary.example.org/x.pdf" }));
    expect(net.calls).toEqual([]);
    expect(t).toContain("unavailable: network disabled (TRACERA_OFFLINE=1)");
  });
});

describe("#4 token estimator counts non-ASCII conservatively", () => {
  beforeEach(() => {
    sb = sandbox({ TRACERA_OFFLINE: "1" });
    forbidNetwork();
  });

  test("kana, Hangul, fullwidth, symbols = 1 token per code point", () => {
    expect(estimateTokens("あいうえおかきくけこ")).toBe(10);
    expect(estimateTokens("한국어데이터시트입니다")).toBe(11);
    expect(estimateTokens("，（）：；、。")).toBe(7);
    expect(estimateTokens("⚠→·…")).toBe(4);
    expect(estimateTokens("😀")).toBe(1);
  });

  test.each([300, 900])("Korean/Japanese datasheet card stays within an independent bound (max_tokens=%i)", async (mt) => {
    const ko = "절대 최대 정격 입력 전압은 사십 볼트입니다 데이터시트 ".repeat(40);
    const ja = "絶対最大定格 入力電圧 ピン配置 データシート ".repeat(40);
    writeJson(join(sb.dsCache, "pdf", `${datasheetKey(TPS_PDF)}.pages.json`), { url: TPS_PDF, extractor: "fixture", pages: [`6.1 Absolute Maximum Ratings\n${ko}`, `5 Pin Configuration\n${ja}`] });
    const t = textOf(await queryDatasheet({ part_id: "lcsc:C9864", topic: "abs_max", max_tokens: mt }));
    let ascii = 0;
    let wide = 0;
    for (const ch of t) ch.codePointAt(0)! <= 0x7f ? ascii++ : wide++;
    // Real tokenizers spend >= 1 token per Hangul/kana char: the card must fit even under that model.
    expect(wide + Math.ceil(ascii / 4)).toBeLessThanOrEqual(mt);
  });
});

describe("#5 low budgets keep pins + snippet", () => {
  beforeEach(() => {
    sb = sandbox({ TRACERA_OFFLINE: "1" });
    forbidNetwork();
    writeJson(join(sb.dsCache, "pdf", `${datasheetKey(ESP_PDF)}.pages.json`), { url: ESP_PDF, extractor: "fixture", pages: modPages.pages });
  });

  test.each([150, 200, 250, 300, 400])("ESP32 41-pin pinout at max_tokens=%i", async (mt) => {
    const t = textOf(await queryDatasheet({ part_id: "lcsc:C2913201", topic: "pinout", max_tokens: mt }));
    expect(estimateTokens(t)).toBeLessThanOrEqual(mt);
    expect(t).toContain("## Pins (verified:");
    expect(t).toMatch(/\n1=GND, 2=3V3, 3=EN/);
    expect(t).toContain("NC: none");
    expect(t).toContain("Power/GND: GND=1/40/41");
    expect(t).toContain('U1 = part("lcsc:C2913201")');
    expect(t).not.toContain("truncated to max_tokens");
  });

  test("at 900 the full table and full pins() snippet are present", async () => {
    const t = textOf(await queryDatasheet({ part_id: "lcsc:C2913201", topic: "pinout" }));
    expect(t).toContain("40=GND, 41=GND");
    expect(t).toContain('pins(1="GND", 2="3V3"');
  });
});

describe("#6 snippet pins() keys are always parseable", () => {
  const pins: CardPin[] = [
    { number: "A1", name: "VCC" },
    { number: "A2", name: "NC" },
    { number: "B1", name: "CK#" },
    { number: "B2", name: "A1" }, // shadows pad A1
    { number: "1A", name: "X" }, // digit-leading alnum key: not expressible
    { number: "A-1", name: "Y" }, // punctuation key: not expressible
  ];
  test("unit: invalid keys and shadowing names are skipped with reasons", () => {
    const s = traceraSnippet({ base: "bga(2, 2, pitch=0.8)", pins });
    expect(s.line).toBe('U1 = bga(2, 2, pitch=0.8) | pins(A1="VCC", B1="CK#") | nc(["A2"])');
    expect(s.skipped).toEqual([
      "1A=X (pad id not expressible in pins())",
      "A-1=Y (pad id not expressible in pins())",
      "B2=A1 (collides with pad id 'A1')",
    ]);
  });

  test.skipIf(!HAS_TRACERA)("tracera eval parses the generated line", async () => {
    sb = sandbox();
    const s = traceraSnippet({ base: "bga(2, 2, pitch=0.8)", pins: pins.slice(0, 4) });
    const trc = join(sb.root, "k.trc");
    writeFileSync(trc, `board(20, 20)\n${s.line} | at(10, 10)\nnet("V", [U1.VCC, U1["CK#"]])\n`);
    const out = await tracera(["eval", trc], sb.xdg);
    expect(out).not.toContain("ERR_EVAL");
  });
});

describe("#7 pin classification", () => {
  test.each([
    ["NC", "nc"], ["NC1", "nc"], ["NC_2", "nc"], ["DNC-3", "nc"], ["N/C", "nc"],
    ["VINP", "signal"], ["VINN", "signal"], ["VOUTA", "signal"], ["VREF", "signal"], ["GNDSENSE", "signal"], ["CS_GND", "signal"],
    ["PGND_EP", "epad"], ["GND/EP", "epad"], ["Thermal_Pad", "epad"], ["EXPOSED_PAD", "epad"], ["PowerPAD", "epad"], ["EP", "epad"],
    ["GND", "gnd"], ["PGND", "gnd"], ["AGND", "gnd"], ["GND2", "gnd"], ["VSS", "gnd"], ["VSSA", "gnd"],
    ["VIN", "power"], ["PVIN", "power"], ["VIN2", "power"], ["VOUT", "power"], ["VCC", "power"], ["VDD", "power"], ["VDDIO", "power"],
    ["VDD_SPI", "power"], ["3V3", "power"], ["1V8", "power"], ["VBUS", "power"], ["VCC_3V3", "power"],
    ["IO15", "signal"], ["EN", "signal"], ["SW", "signal"],
  ])("%s -> %s", (name, cls) => expect(classifyPin({ number: "1", name })).toBe(cls as ReturnType<typeof classifyPin>));

  test("source electrical type is honoured", () => {
    expect(classifyPin({ number: "1", name: "VLED", power: true })).toBe("power");
    expect(classifyPin({ number: "1", name: "VSSQ_X", power: true })).toBe("gnd");
    expect(classifyPin({ number: "2", name: "FOO", nc: true })).toBe("nc");
  });

  test("multi-unit symbols: duplicate pin numbers with different names are reported, not duplicated", () => {
    const raw = JSON.parse(readFileSync(join(FIXTURES_DIR, "easyeda", "C6186.json"), "utf8"));
    const ds = typeof raw.result.dataStr === "string" ? JSON.parse(raw.result.dataStr) : raw.result.dataStr;
    const pin1 = ds.shape.find((x: string) => x.startsWith("P~") && x.split("^^")[4].split("~")[4] === "1") as string;
    const segs = pin1.split("^^");
    const f = segs[3].split("~");
    f[4] = "OTHER";
    segs[3] = f.join("~");
    raw.result.subparts = [{ dataStr: { head: {}, shape: [segs.join("^^")] } }];
    const info = extractPartInfo(raw, "C6186");
    expect(info.pins.filter((p) => p.number === "1")).toEqual([{ number: "1", name: "GND", electric: "unspecified" }]);
    expect(info.pinConflicts).toEqual(["pin 1: 'GND' vs 'OTHER'"]);
  });
});

describe("#8 symlinks anywhere under the cache dir are refused", () => {
  beforeEach(() => {
    sb = sandbox({ TRACERA_OFFLINE: "1" });
    forbidNetwork();
  });

  test("cache_dir/lcsc -> elsewhere", async () => {
    const dir = join(sb.root, "pc");
    const victim = join(sb.root, "victim");
    mkdirSync(dir, { recursive: true });
    mkdirSync(victim);
    symlinkSync(victim, join(dir, "lcsc"));
    process.env.TRACERA_CACHE_DIR = dir;
    const r = await cacheForTracera({ lcsc_id: "C6186", cache_dir: dir });
    expect(r.isError).toBe(true);
    expect(textOf(r)).toContain("refusing to write through symlink");
    expect(readdirSync(victim)).toEqual([]);
  });

  test("symlinked cache_dir itself, and relative cache_dir", async () => {
    const real = join(sb.root, "real");
    mkdirSync(real);
    symlinkSync(real, join(sb.root, "link"));
    process.env.TRACERA_ALLOWED_CACHE_ROOT = sb.root;
    expect((await cacheForTracera({ lcsc_id: "C6186", cache_dir: join(sb.root, "link") })).isError).toBe(true);
    expect((await cacheForTracera({ lcsc_id: "C6186", cache_dir: "relative/dir" })).isError).toBe(true);
    expect(readdirSync(real)).toEqual([]);
  });

  test("datasheet cache subdir symlink: write refused, victim untouched", async () => {
    delete process.env.TRACERA_OFFLINE;
    const victim = join(sb.root, "victim2");
    mkdirSync(victim);
    mkdirSync(sb.dsCache, { recursive: true });
    symlinkSync(victim, join(sb.dsCache, "lcsc"));
    setNetworkHooks({ lookup: PUBLIC_LOOKUP, fetch: async () => jsonResponse(JSON.parse(readFileSync(join(FIXTURES_DIR, "lcsc", "C6186.json"), "utf8"))) });
    const { getLcscDetail } = await import("../src/sources/lcsc.ts");
    const r = await getLcscDetail("C6186"); // still returns data; cache write is refused + logged
    expect(r.status).toBe("network");
    expect(readdirSync(victim)).toEqual([]);
  });
});

describe("#9 protocol edge cases", () => {
  beforeEach(() => {
    sb = sandbox({ TRACERA_OFFLINE: "1" });
    forbidNetwork();
  });

  test("null / object / boolean ids are invalid requests", async () => {
    for (const id of [null, { a: 1 }, true, [1]]) {
      expect(await handleMessage({ jsonrpc: "2.0", id, method: "ping" })).toEqual({
        jsonrpc: "2.0",
        id: null,
        error: { code: -32600, message: "Invalid Request: id must be a string or number" },
      });
    }
    expect(await handleMessage({ jsonrpc: "2.0", id: 0, method: "ping" })).toEqual({ jsonrpc: "2.0", id: 0, result: {} });
  });

  test("sniffId", () => {
    expect(sniffId('{"jsonrpc":"2.0","id":7,"method":"x"')).toBe(7);
    expect(sniffId('{"id":"abc","x":1')).toBe("abc");
    expect(sniffId('{"method":"x"')).toBeNull();
  });

  test("oversized frame: exactly one error carrying the request id; next request still served", async () => {
    const env: Record<string, string> = {};
    for (const [k, v] of Object.entries(process.env)) if (v !== undefined) env[k] = v;
    const proc = Bun.spawn(["bun", "run", join(import.meta.dir, "..", "src", "index.ts")], { env, stdin: "pipe", stdout: "pipe", stderr: "pipe" });
    const big = `{"jsonrpc":"2.0","id":7,"method":"ping","params":{"x":"${"a".repeat(5 * 1024 * 1024)}"}}\n`;
    for (let i = 0; i < big.length; i += 256 * 1024) proc.stdin.write(big.slice(i, i + 256 * 1024));
    proc.stdin.write('{"jsonrpc":"2.0","id":8,"method":"ping"}\n');
    await proc.stdin.end();
    const [out, , code] = await Promise.all([new Response(proc.stdout).text(), new Response(proc.stderr).text(), proc.exited]);
    expect(code).toBe(0);
    const msgs = out.split("\n").filter(Boolean).map((l) => JSON.parse(l));
    expect(msgs).toEqual([
      { jsonrpc: "2.0", id: 7, error: { code: -32600, message: "frame too large (> 4194304 bytes)" } },
      { jsonrpc: "2.0", id: 8, result: {} },
    ]);
  }, 30_000);
});

describe("suspected items: Windows cache path, SIIT, DNS timeout", () => {
  test("host plugin cache root mirrors plugins.rs on every platform", () => {
    expect(hostPluginCacheRoot("win32", { LOCALAPPDATA: "C:\\Users\\u\\AppData\\Local" })).toBe("C:\\Users\\u\\AppData\\Local\\tracera\\plugins");
    expect(traceraHostPartsCacheDir("win32", { LOCALAPPDATA: "C:\\L" })).toBe("C:\\L\\tracera\\plugins\\parts");
    expect(hostPluginCacheRoot("win32", { HOME: "/home/u" })).toBeNull();
    expect(hostPluginCacheRoot("linux", { XDG_CACHE_HOME: "/x", HOME: "/home/u" })).toBe("/x/tracera/plugins");
    expect(hostPluginCacheRoot("linux", { XDG_CACHE_HOME: "rel", HOME: "/home/u" })).toBe("/home/u/.cache/tracera/plugins");
    expect(hostPluginCacheRoot("darwin", { USERPROFILE: "/Users/u" })).toBe("/Users/u/.cache/tracera/plugins");
    expect(hostPluginCacheRoot("linux", {})).toBeNull();
  });

  test("::ffff:0:a.b.c.d (SIIT) embedding is checked", () => {
    expect(isPrivateAddress("::ffff:0:7f00:1")).toBe(true);
    expect(isPrivateAddress("::ffff:0:a00:1")).toBe(true);
  });

  test("DNS lookup has its own timeout", async () => {
    sb = sandbox();
    setNetworkHooks({ lookup: () => new Promise(() => {}), dnsTimeoutMs: 50 });
    await expect(assertSafeUrl("https://slow-dns.example.com/x")).rejects.toThrow(/DNS lookup failed .*timeout after 50 ms/);
  });
});

describe("Round 7 adversarial hardening fixes (R7-D - mcp-datasheets)", () => {
  test("R7-D P2-1: symlinked TRACERA_CACHE_DIR still rejects intermediate symlinks inside the allowed root", () => {
    sb = sandbox();
    const realRoot = join(sb.root, "real-cache");
    const symRoot = join(sb.root, "sym-cache");
    const otherDir = join(realRoot, "other");
    const subDir = join(realRoot, "sub");
    mkdirSync(otherDir, { recursive: true });
    mkdirSync(subDir, { recursive: true });
    symlinkSync(realRoot, symRoot);
    symlinkSync(otherDir, join(subDir, "link"));

    const prevCache = process.env.TRACERA_CACHE_DIR;
    const prevAllowed = process.env.TRACERA_ALLOWED_CACHE_ROOT;
    process.env.TRACERA_CACHE_DIR = symRoot;
    delete process.env.TRACERA_ALLOWED_CACHE_ROOT;
    try {
      // Canonical path inside real root with intermediate symlink
      expect(() => traceraPartsCacheDir(join(realRoot, "sub", "link", "leaf"))).toThrow(/refusing to write through symlink/);
      // Path via symlinked root with intermediate symlink
      expect(() => traceraPartsCacheDir(join(symRoot, "sub", "link", "leaf"))).toThrow(/refusing to write through symlink/);
      // Clean non-symlink subdir inside canonical real root is still allowed
      expect(traceraPartsCacheDir(join(realRoot, "sub", "clean"))).toBe(join(realRoot, "sub", "clean"));
    } finally {
      if (prevCache === undefined) delete process.env.TRACERA_CACHE_DIR;
      else process.env.TRACERA_CACHE_DIR = prevCache;
      if (prevAllowed === undefined) delete process.env.TRACERA_ALLOWED_CACHE_ROOT;
      else process.env.TRACERA_ALLOWED_CACHE_ROOT = prevAllowed;
    }
  });

  test("R7-D P2-2: loadKicadIndex skips stems containing '..' or whose '<lib>.kicad_sym' exceeds 128 chars", () => {
    sb = sandbox();
    const symDir = join(sb.root, "kicad-syms");
    mkdirSync(symDir, { recursive: true });
    const minimalLib = (name: string) =>
      `(kicad_symbol_lib (version 20220914) (generator kicad_symbol_editor)\n  (symbol "${name}" (pin_names (offset 1.016)))\n)\n`;
    writeFileSync(join(symDir, "ValidLib.kicad_sym"), minimalLib("GoodPart"));
    writeFileSync(join(symDir, "Bad..Lib.kicad_sym"), minimalLib("DotDotPart"));
    const longStem = "A".repeat(120); // 120 + ".kicad_sym".length (10) = 130 > 128
    writeFileSync(join(symDir, `${longStem}.kicad_sym`), minimalLib("TooLongPart"));

    const prevDir = process.env.KICAD_SYMBOL_DIR;
    const prevNoSys = process.env.TRACERA_NO_SYSTEM_KICAD;
    process.env.KICAD_SYMBOL_DIR = symDir;
    process.env.TRACERA_NO_SYSTEM_KICAD = "1";
    resetKicadMemo();
    try {
      const idx = loadKicadIndex();
      expect(idx.map((e) => e.lib)).toEqual(["ValidLib"]);
      expect(idx.map((e) => e.name)).toEqual(["GoodPart"]);
    } finally {
      resetKicadMemo();
      if (prevDir === undefined) delete process.env.KICAD_SYMBOL_DIR;
      else process.env.KICAD_SYMBOL_DIR = prevDir;
      if (prevNoSys === undefined) delete process.env.TRACERA_NO_SYSTEM_KICAD;
      else process.env.TRACERA_NO_SYSTEM_KICAD = prevNoSys;
    }
  });

  test("R7-D P2-3: runStdio enforces MAX_LINE_BYTES using UTF-8 byte length (rejects multi-byte frame < 4M chars but > 4 MiB)", async () => {
    const env: Record<string, string> = {};
    for (const [k, v] of Object.entries(process.env)) if (v !== undefined) env[k] = v;
    const proc = Bun.spawn(["bun", "run", join(import.meta.dir, "..", "src", "index.ts")], { env, stdin: "pipe", stdout: "pipe", stderr: "pipe" });
    // 1.5M CJK chars = 1.5M UTF-16 code units (< 4 Mi), 4.5M UTF-8 bytes (> 4 MiB)
    const payload = "中".repeat(1_500_000);
    expect(payload.length).toBeLessThan(4 * 1024 * 1024);
    expect(Buffer.byteLength(payload, "utf8")).toBeGreaterThan(4 * 1024 * 1024);
    const frame = `{"jsonrpc":"2.0","id":9,"method":"ping","params":{"x":"${payload}"}}\n`;
    const buf = Buffer.from(frame, "utf8");
    for (let i = 0; i < buf.length; i += 256 * 1024) proc.stdin.write(buf.subarray(i, i + 256 * 1024));
    proc.stdin.write('{"jsonrpc":"2.0","id":10,"method":"ping"}\n');
    await proc.stdin.end();
    const [out, , code] = await Promise.all([new Response(proc.stdout).text(), new Response(proc.stderr).text(), proc.exited]);
    expect(code).toBe(0);
    const msgs = out.split("\n").filter(Boolean).map((l) => JSON.parse(l));
    expect(msgs).toEqual([
      { jsonrpc: "2.0", id: 9, error: { code: -32600, message: "frame too large (> 4194304 bytes)" } },
      { jsonrpc: "2.0", id: 10, result: {} },
    ]);
  }, 30_000);
});
