import { afterEach, beforeEach, describe, expect, test } from "bun:test";
import { existsSync, mkdirSync, mkdtempSync, readFileSync, readdirSync, rmSync, symlinkSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";

import { resolveLcscUri, resolvePartUri } from "../../tracera-plugin-parts/src/resolver.ts";
import { writeJson } from "../src/cache.ts";
import { FIXTURES_DIR } from "../src/config.ts";
import { setNetworkHooks } from "../src/net.ts";
import { datasheetKey } from "../src/pdf.ts";
import { estimateTokens } from "../src/retrieval.ts";
import { extractPartInfo } from "../src/sources/easyeda.ts";
import { resetKicadMemo } from "../src/sources/kicad.ts";
import { cacheForTracera, parsePartId, queryDatasheet, resolvePart } from "../src/tools.ts";
import { PUBLIC_LOOKUP, type Sandbox, forbidNetwork, jsonResponse, sandbox, textOf } from "./helpers.ts";

const TPS_PDF = "https://datasheet.lcsc.com/datasheet/pdf/7850812068ea4d9ea7625566993d56e4.pdf?productCode=C9864";
const ESP_PDF = "https://datasheet.lcsc.com/datasheet/pdf/24a44651a4767a6582addcdaa9cab2ca.pdf?productCode=C2913201";
const xrPages = JSON.parse(readFileSync(join(import.meta.dir, "data", "xr5430.pages.json"), "utf8"));
const modPages = JSON.parse(readFileSync(join(import.meta.dir, "data", "module.pages.json"), "utf8"));
const fx = (kind: string, code: string) => JSON.parse(readFileSync(join(FIXTURES_DIR, kind, `${code}.json`), "utf8"));

/** Seed the datasheet text cache (recorded/synthetic page text) for a URL. */
function seedPages(sb: Sandbox, url: string, doc: { pages: string[] }) {
  writeJson(join(sb.dsCache, "pdf", `${datasheetKey(url)}.pages.json`), { url, extractor: "fixture", pages: doc.pages });
}

let sb: Sandbox;
afterEach(() => sb.restore());

describe("EasyEDA symbol extraction (recorded fixtures)", () => {
  beforeEach(() => {
    sb = sandbox();
  });
  test("TPS5430DDAR C9864: exact pins + PowerPAD + footprint pads", () => {
    const info = extractPartInfo(fx("easyeda", "C9864"), "C9864");
    expect(info.mpn).toBe("TPS5430DDAR");
    expect(info.pins.map((p) => `${p.number}=${p.name}`)).toEqual([
      "1=BOOT", "2=NC", "3=NC", "4=VSENSE", "5=ENA", "6=GND", "7=VIN", "8=PH", "9=PowerPAD",
    ]);
    expect(info.padNumbers).toEqual(["1", "2", "3", "4", "5", "6", "7", "8", "9"]);
    expect(info.jlcClass).toBe("Basic Part");
  });
  test("AMS1117-3.3 C6186: 1=GND 2/4=VOUT 3=VIN", () => {
    const info = extractPartInfo(fx("easyeda", "C6186"), "C6186");
    expect(info.pins.map((p) => `${p.number}=${p.name}`)).toEqual(["1=GND", "2=VOUT", "3=VIN", "4=VOUT"]);
  });
  test("ESP32-S3-WROOM-1 C2913201: 41 pins incl. IO15/IO16 and repeated EP pad", () => {
    const info = extractPartInfo(fx("easyeda", "C2913201"), "C2913201");
    expect(info.pins.length).toBe(41);
    const byNum = Object.fromEntries(info.pins.map((p) => [p.number, p.name]));
    expect(byNum["8"]).toBe("IO15");
    expect(byNum["9"]).toBe("IO16");
    expect(byNum["27"]).toBe("IO0");
    expect(info.padCount).toBe(49);
    expect(info.padNumbers.length).toBe(41);
  });
});

describe("TRACERA_OFFLINE=1 (cache + fixtures only, network forbidden)", () => {
  let net: { calls: string[] };
  beforeEach(() => {
    sb = sandbox({ TRACERA_OFFLINE: "1" });
    net = forbidNetwork();
  });
  afterEach(() => expect(net.calls).toEqual([]));

  test("resolve_part by MPN uses recorded jlcsearch fixture", async () => {
    const r = await resolvePart({ query: "TPS5430DDAR" });
    const t = textOf(r);
    expect(r.isError).toBeUndefined();
    expect(t).toContain("1. lcsc:C9864 · TPS5430DDAR · SOIC-8-EP");
    expect(t).toContain("JLC basic");
    expect(t).toContain("datasheet:yes");
    expect(t).toContain("(OFFLINE)");
  });

  test("resolve_part by LCSC code uses EasyEDA + LCSC fixtures", async () => {
    const t = textOf(await resolvePart({ query: "c6186" }));
    expect(t).toContain("lcsc:C6186 · AMS1117-3.3 · SOT-223");
    expect(t).toContain("datasheet:yes");
  });

  test("resolve_part functional query with package_hint ranks exact package first", async () => {
    const t = textOf(await resolvePart({ query: "24V to 5V 3A buck SOIC-8", package_hint: "SOIC-8-EP", limit: 2 }));
    const first = t.split("\n")[1];
    expect(first).toContain("SOIC-8-EP");
  });

  test("resolve_part with no data degrades gracefully", async () => {
    const r = await resolvePart({ query: "ZZTOP-NONEXISTENT-9000" });
    expect(textOf(r)).toContain("No matches");
  });

  test("query_datasheet pinout (EasyEDA pins + cached datasheet text)", async () => {
    seedPages(sb, TPS_PDF, xrPages);
    const r = await queryDatasheet({ part_id: "lcsc:C9864", topic: "pinout" });
    const t = textOf(r);
    expect(t).toContain("# TPS5430DDAR — pinout");
    expect(t).toContain("1=BOOT, 2=NC, 3=NC, 4=VSENSE, 5=ENA, 6=GND, 7=VIN, 8=PH, 9=PowerPAD");
    expect(t).toContain("NC: 2, 3");
    expect(t).toContain("Power/GND: GND=6, VIN=7");
    expect(t).toContain("exposed pad: PowerPAD=9");
    expect(t).toMatch(/\[p\.2\] 5 Pin Configuration and Functions/);
    expect(t).toContain(
      'U1 = part("lcsc:C9864") | pins(1="BOOT", 4="VSENSE", 5="ENA", 6="GND", 7="VIN", 8="PH", 9="PowerPAD") | nc(["2", "3"]) | mpn("TPS5430DDAR") | lcsc("C9864")'
    );
    expect(t).toContain("(hit, 6 pages");
    expect(t).toContain("JLCEDA/EasyEDA");
    expect(estimateTokens(t)).toBeLessThanOrEqual(900);
  });

  test("query_datasheet abs_max cites the ENA 7 V row", async () => {
    seedPages(sb, TPS_PDF, xrPages);
    const t = textOf(await queryDatasheet({ part_id: "C9864", topic: "abs_max" }));
    expect(t).toMatch(/\[p\.3\] 6\.1 Absolute Maximum Ratings/);
    expect(t).toMatch(/ENA\s+–0\.3\s+7/);
  });

  test("query_datasheet strapping on a module (IO15/IO16 XTAL_32K)", async () => {
    seedPages(sb, ESP_PDF, modPages);
    const t = textOf(await queryDatasheet({ part_id: "lcsc:C2913201", topic: "strapping" }));
    expect(t).toMatch(/IO15.*XTAL_32K_P/);
    expect(t).toMatch(/IO16.*XTAL_32K_N/);
    expect(t).toContain("GPIO46");
    expect(t).toContain('U1["3V3"]');
    // non-pin topic: compact snippet, pins via topic="pinout"
    expect(t).toContain('full pins(...) via topic="pinout"');
  });

  test.each([150, 300, 600, 900, 1400, 2000])("card never exceeds max_tokens=%i", async (mt) => {
    seedPages(sb, ESP_PDF, modPages);
    for (const topic of ["summary", "pinout", "abs_max", "strapping", "layout"]) {
      const t = textOf(await queryDatasheet({ part_id: "lcsc:C2913201", topic, max_tokens: mt }));
      expect(estimateTokens(t)).toBeLessThanOrEqual(mt);
    }
  });

  test("max_tokens hard cap 2000 and default 900", async () => {
    seedPages(sb, TPS_PDF, { pages: Array.from({ length: 40 }, (_, i) => `${xrPages.pages[i % 6]}\nfiller ${"absolute maximum ".repeat(40)}`) });
    const big = textOf(await queryDatasheet({ part_id: "lcsc:C9864", topic: "abs_max", max_tokens: 99999 }));
    expect(estimateTokens(big)).toBeLessThanOrEqual(2000);
    const capped = textOf(await queryDatasheet({ part_id: "lcsc:C9864", topic: "abs_max", max_tokens: 2000 }));
    expect(big).toBe(capped); // 99999 is clamped to the 2000 hard cap
    const def = textOf(await queryDatasheet({ part_id: "lcsc:C9864", topic: "abs_max" }));
    expect(estimateTokens(def)).toBeLessThanOrEqual(900);
  });

  test("datasheet not cached offline → pins still verified, excerpt marked unavailable", async () => {
    const t = textOf(await queryDatasheet({ part_id: "lcsc:C6186", topic: "pinout" }));
    expect(t).toContain("1=GND, 2=VOUT, 3=VIN, 4=VOUT");
    expect(t).toContain("unavailable: network disabled (TRACERA_OFFLINE=1)");
  });

  test("unknown LCSC part offline → isError, never guesses pins", async () => {
    const r = await queryDatasheet({ part_id: "lcsc:C1", topic: "pinout" });
    expect(r.isError).toBe(true);
  });

  test("bad part ids rejected", async () => {
    expect((await queryDatasheet({ part_id: "lcsc:../../etc" })).isError).toBe(true);
    expect((await queryDatasheet({ part_id: "" })).isError).toBe(true);
    expect(() => parsePartId("kicad:onlylib")).toThrow();
    expect(parsePartId("kicad:Lib:Sym")).toEqual({ kind: "kicad", lib: "Lib", sym: "Sym" });
    expect(parsePartId("TPS5430DDAR")).toEqual({ kind: "mpn", mpn: "TPS5430DDAR" });
  });

  test("non-exact MPN part_id offline is refused (no card)", async () => {
    const r = await queryDatasheet({ part_id: "TPS5430", topic: "pinout" });
    expect(r.isError).toBe(true);
    expect(textOf(r)).not.toContain("## Pins");
  });

  test("MPN part_id is resolved via search", async () => {
    seedPages(sb, TPS_PDF, xrPages);
    const t = textOf(await queryDatasheet({ part_id: "TPS5430DDAR", topic: "pinout" }));
    expect(t).toContain("resolved to lcsc:C9864");
    expect(t).toContain("1=BOOT");
  });
});

describe("cache_for_tracera", () => {
  beforeEach(() => {
    sb = sandbox({ TRACERA_OFFLINE: "1" });
    forbidNetwork();
  });

  test("writes a validated envelope that tracera-plugin-parts resolves with named pins", async () => {
    const dir = join(sb.root, "tracera-cache");
    process.env.TRACERA_CACHE_DIR = dir;
    const r = await cacheForTracera({ lcsc_id: "C9864", cache_dir: dir });
    const t = textOf(r);
    expect(r.isError).toBeUndefined();
    const file = join(dir, "lcsc", "C9864.json");
    expect(existsSync(file)).toBe(true);
    expect(readdirSync(join(dir, "lcsc"))).toEqual(["C9864.json"]); // atomic: no tmp leftovers
    expect(t).toContain("footprint_name: ESOP-8_L4.9-W3.9-P1.27-LS6.0-TL-EP · pads: 9");
    expect(t).toContain("BOOT=1, ENA=5, GND=6, PH=8, PowerPAD=9, VIN=7, VSENSE=4");
    expect(t).toContain("NC pins: 2, 3");
    expect(t).toContain('U1 = part("lcsc:C9864")');

    // End-to-end with the real parts plugin resolver (same code Tracera's plugin host runs)
    const spec = resolveLcscUri("lcsc:C9864");
    expect(spec.lcsc).toBe("C9864");
    expect(spec.mpn).toBe("TPS5430DDAR");
    expect(spec.pads.length).toBe(9);
    expect(spec.pin_aliases.VIN).toEqual(["7"]);
    expect(spec.pin_aliases.VSENSE).toEqual(["4"]);
    expect(spec.pin_aliases.NC).toBeUndefined();
  });

  test("duplicate pad groups expand (ESP32 GND → 1/40/41 + EP copies)", async () => {
    const dir = join(sb.root, "c2");
    process.env.TRACERA_CACHE_DIR = dir;
    await cacheForTracera({ lcsc_id: "C2913201", cache_dir: dir });
    const env = JSON.parse(readFileSync(join(dir, "lcsc", "C2913201.json"), "utf8"));
    expect(env.pin_aliases.GND.slice(0, 3)).toEqual(["1", "40", "41"]);
    expect(env.pin_aliases.GND).toContain("41_9");
    expect(env.pin_aliases["3V3"]).toEqual(["2"]);
  });

  test("default dir is the Tracera plugin-host parts cache (XDG)", async () => {
    const t = textOf(await cacheForTracera({ lcsc_id: "C6186" }));
    expect(existsSync(join(sb.xdg, "tracera", "plugins", "parts", "lcsc", "C6186.json"))).toBe(true);
    expect(t).not.toContain("⚠");
  });

  test("non-host cache_dir inside TRACERA_ALLOWED_CACHE_ROOT produces a visibility warning", async () => {
    process.env.TRACERA_ALLOWED_CACHE_ROOT = sb.root;
    const t = textOf(await cacheForTracera({ lcsc_id: "C6186", cache_dir: join(sb.root, "elsewhere") }));
    expect(t).toContain("⚠ Tracera's plugin host sets TRACERA_CACHE_DIR=");
  });

  test("R3-D2: rejects arbitrary outside-root cache_dir (/tmp/outside_arbitrary_dir)", async () => {
    const outside = "/tmp/outside_arbitrary_dir";
    rmSync(outside, { recursive: true, force: true });
    const r = await cacheForTracera({ lcsc_id: "C6186", cache_dir: outside });
    expect(r.isError).toBe(true);
    expect(textOf(r)).toContain("outside allowed Tracera cache root");
    expect(existsSync(outside)).toBe(false);
  });

  test("R3-D2: rejects symlink inside allowed root escaping outside root (existing and dangling)", async () => {
    const allowedRoot = join(sb.xdg, "tracera", "plugins", "parts");
    const outsideExisting = join(sb.root, "outside-victim");
    const outsideDangling = join(sb.root, "outside-dangling-new");
    mkdirSync(allowedRoot, { recursive: true });
    mkdirSync(outsideExisting, { recursive: true });
    symlinkSync(outsideExisting, join(allowedRoot, "escape-existing"));
    symlinkSync(outsideDangling, join(allowedRoot, "escape-dangling"));

    const r1 = await cacheForTracera({ lcsc_id: "C6186", cache_dir: join(allowedRoot, "escape-existing", "sub") });
    expect(r1.isError).toBe(true);
    expect(textOf(r1)).toMatch(/outside allowed Tracera cache root|symlink/);
    expect(readdirSync(outsideExisting)).toEqual([]);

    const r2 = await cacheForTracera({ lcsc_id: "C6186", cache_dir: join(allowedRoot, "escape-dangling", "sub") });
    expect(r2.isError).toBe(true);
    expect(textOf(r2)).toMatch(/outside allowed Tracera cache root|symlink/);
    expect(existsSync(outsideDangling)).toBe(false);
  });

  test("rejects traversal / invalid ids / unknown parts", async () => {
    for (const bad of ["../C1", "C1/../../x", "C9864.json", "lcsc:../../etc/passwd", ""]) {
      expect((await cacheForTracera({ lcsc_id: bad })).isError).toBe(true);
    }
    const r = await cacheForTracera({ lcsc_id: "C59252" });
    expect(r.isError).toBe(true);
    expect(textOf(r)).toContain("not in cache or fixtures");
  });
});

describe("online mode with stubbed network", () => {
  beforeEach(() => {
    sb = sandbox();
  });

  test("jlcsearch query is URL-encoded, response cached, second call served from cache", async () => {
    const urls: string[] = [];
    setNetworkHooks({
      lookup: PUBLIC_LOOKUP,
      fetch: async (url) => {
        urls.push(url);
        if (url.startsWith("https://jlcsearch.tscircuit.com/api/search")) {
          return jsonResponse({ components: [{ lcsc: 6186, mfr: "AMS1117-3.3", package: "SOT-223", is_basic: true, stock: 5, price: 0.2, description: "LDO" }] });
        }
        if (url.startsWith("https://wmsc.lcsc.com/")) return jsonResponse(fx("lcsc", "C6186"));
        throw new Error(`unexpected ${url}`);
      },
    });
    const t1 = textOf(await resolvePart({ query: "AMS1117 3.3V & LDO" }));
    expect(urls[0]).toContain("q=AMS1117%203.3V%20%26%20LDO");
    expect(t1).toContain("jlcsearch[network]");
    const n = urls.length;
    const t2 = textOf(await resolvePart({ query: "AMS1117 3.3V & LDO" }));
    expect(t2).toContain("jlcsearch[cache]");
    expect(urls.length).toBe(n); // fully cache-served
  });

  test("datasheet_url override is SSRF-checked (online)", async () => {
    // fetch fails -> part data falls back to bundled fixtures; the override URL must be rejected before any fetch
    const fetched: string[] = [];
    setNetworkHooks({ lookup: PUBLIC_LOOKUP, fetch: async (u) => { fetched.push(u); throw new Error("no"); } });
    const t = textOf(await queryDatasheet({ part_id: "lcsc:C9864", datasheet_url: "https://127.0.0.1/evil.pdf" }));
    expect(t).toContain("blocked URL (private/loopback address 127.0.0.1");
    expect(fetched.some((u) => u.includes("127.0.0.1"))).toBe(false);
  });

  test("non-exact MPN part_id is refused with candidates (never a lookalike card)", async () => {
    setNetworkHooks({
      lookup: PUBLIC_LOOKUP,
      fetch: async () =>
        jsonResponse({ components: [{ lcsc: 311983, mfr: "TPS54302DDCR", package: "TSOT-23-6", is_basic: false, stock: 9, price: 0.3 }] }),
    });
    const r = await queryDatasheet({ part_id: "TPS5430", topic: "pinout" });
    expect(r.isError).toBe(true);
    expect(textOf(r)).toContain("not an exact MPN match; candidates: lcsc:C311983 (TPS54302DDCR, TSOT-23-6)");
  });

  test("network failure falls back to bundled fixtures", async () => {
    setNetworkHooks({ lookup: PUBLIC_LOOKUP, fetch: async () => new Response("down", { status: 503 }) });
    const t = textOf(await resolvePart({ query: "C9864" }));
    expect(t).toContain("lcsc:C9864 · TPS5430DDAR");
    expect(t).toContain("easyeda[fixture]");
  });
});

describe("local KiCad symbol index", () => {
  beforeEach(() => {
    sb = sandbox({ TRACERA_OFFLINE: "1", KICAD_SYMBOL_DIR: join(FIXTURES_DIR, "kicad") });
    forbidNetwork();
    resetKicadMemo();
  });

  test("resolve_part finds kicad: symbols and caches the index", async () => {
    const t = textOf(await resolvePart({ query: "XR5430" }));
    expect(t).toContain("kicad:Demo_Regulator:XR5430");
    expect(t).toContain("9 pins, KiCad Demo_Regulator");
    expect(readdirSync(join(sb.dsCache, "kicad")).some((f) => f.startsWith("index-"))).toBe(true);
  });

  test("query_datasheet kicad: pins from .kicad_sym (no_connect → NC) + datasheet text", async () => {
    seedPages(sb, "https://datasheet.example.com/xr5430.pdf", xrPages);
    const t = textOf(await queryDatasheet({ part_id: "kicad:Demo_Regulator:XR5430", topic: "pinout" }));
    expect(t).toContain("1=BOOT, 2=NC, 3=NC, 4=VSENSE, 5=ENA, 6=GND, 7=VIN, 8=PH, 9=EP");
    expect(t).toContain("NC: 2, 3");
    expect(t).toContain("exposed pad: EP=9");
    expect(t).toContain("Package_SO:SOIC-8-1EP");
    expect(t).toContain("Not connected internally");
  });

  test("unknown kicad library is rejected safely", async () => {
    expect((await queryDatasheet({ part_id: "kicad:../../etc:passwd" })).isError).toBe(true);
    expect((await queryDatasheet({ part_id: "kicad:Nope:XR5430" })).isError).toBe(true);
  });

  test("cache_for_tracera caches kicad:<Lib>:<Sym> + kicad_mod:<Lib>:<Fp> from local/stubbed GitLab and resolves in tracera-plugin-parts", async () => {
    const out = mkdtempSync(join(tmpdir(), "ds-kicad-cache-"));
    process.env.TRACERA_ALLOWED_CACHE_ROOT = out;
    process.env.TRACERA_OFFLINE = "0";

    const symText = `(kicad_symbol_lib (version 20231120)
      (symbol "ESP32-TEST"
        (property "Value" "ESP32-TEST" (at 0 0 0))
        (property "Footprint" "RF_Module:ESP32-TEST" (at 0 0 0))
        (symbol "ESP32-TEST_1_1"
          (pin power_in line (at 0 0 0) (length 2.54) (name "3V3" (effects)) (number "1" (effects)))
          (pin power_in line (at 0 0 0) (length 2.54) (name "GND" (effects)) (number "2" (effects)))
        )
      )
    )`;
    const modText = `(footprint "ESP32-TEST" (attr smd)
      (pad "1" smd rect (at -2 0) (size 1 0.5) (layers "F.Cu" "F.Paste" "F.Mask"))
      (pad "2" smd rect (at 2 0) (size 1 0.5) (layers "F.Cu" "F.Paste" "F.Mask"))
    )`;
    setNetworkHooks({
      lookup: async () => ["172.65.251.78"],
      fetch: async (url) => {
        if (url.endsWith("/RF_Test.kicad_sym")) return new Response(symText, { status: 200 });
        if (url.endsWith("/RF_Module.pretty/ESP32-TEST.kicad_mod")) return new Response(modText, { status: 200 });
        return new Response("Not Found", { status: 404 });
      },
    });

    const r = await cacheForTracera({ part_id: "kicad:RF_Test:ESP32-TEST", cache_dir: out });
    expect(r.isError).toBeFalsy();
    expect(r.content[0].text).toContain('part("kicad:RF_Test:ESP32-TEST")');

    // Verify tracera-plugin-parts resolves it strictly offline from the written cache!
    const prevCache = process.env.TRACERA_CACHE_DIR;
    process.env.TRACERA_OFFLINE = "1";
    process.env.TRACERA_CACHE_DIR = out;
    try {
      const spec = resolvePartUri("kicad:RF_Test:ESP32-TEST");
      expect(spec.pads.length).toBe(2);
      expect(spec.pin_aliases["3V3"]).toEqual(["1"]);
      expect(spec.pin_aliases["GND"]).toEqual(["2"]);
    } finally {
      if (prevCache === undefined) delete process.env.TRACERA_CACHE_DIR;
      else process.env.TRACERA_CACHE_DIR = prevCache;
      rmSync(out, { recursive: true, force: true });
    }
  });
});
