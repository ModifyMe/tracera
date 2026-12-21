import { describe, expect, test } from "bun:test";
import { readFileSync } from "node:fs";
import { join } from "node:path";

import {
  chunkPages,
  detectHeading,
  estimateTokens,
  findBoilerplate,
  isDotLeader,
  retrieve,
  tokenize,
  trimToTokens,
} from "../src/retrieval.ts";

const xr = JSON.parse(readFileSync(join(import.meta.dir, "data", "xr5430.pages.json"), "utf8")).pages as string[];
const mod = JSON.parse(readFileSync(join(import.meta.dir, "data", "module.pages.json"), "utf8")).pages as string[];

const joined = (ex: ReturnType<typeof retrieve>) => ex.map((e) => e.text).join("\n");

describe("tokenizer", () => {
  test("splits snake_case, keeps decimals, drops stopwords", () => {
    expect(tokenize("XTAL_32K_P and the 1.221 V Vref")).toEqual(["xtal", "32k", "p", "1.221", "v", "vref"]);
  });
  test("CJK bigrams", () => {
    expect(tokenize("绝对最大")).toEqual(["绝对", "对最", "最大"]);
  });
  test("token estimate counts CJK per char", () => {
    expect(estimateTokens("abcd")).toBe(1);
    expect(estimateTokens("管脚")).toBe(2);
  });
});

describe("chunker", () => {
  test("detects numbered and ALL-CAPS headings, not table rows", () => {
    expect(detectHeading("6.1 Absolute Maximum Ratings")).toBe("6.1 Absolute Maximum Ratings");
    expect(detectHeading("ABSOLUTE MAXIMUM RATINGS (Note 1)")).toBe("ABSOLUTE MAXIMUM RATINGS (Note 1)");
    expect(detectHeading("3.3 Strapping 管脚")).toBe("3.3 Strapping 管脚");
    expect(detectHeading("6   GND")).toBeNull();
    expect(detectHeading("      VIN                                     –0.3       40        V")).toBeNull();
    expect(detectHeading("6.1    Absolute Maximum Ratings ...................................... 3")).toBeNull();
  });

  test("TOC lines are recognized (dot leaders and CN style)", () => {
    expect(isDotLeader("6.1    Absolute Maximum Ratings ............ 3")).toBe(true);
    expect(isDotLeader("4.1  绝对最大额定值  16")).toBe(true);
    expect(isDotLeader("Table 1: Pin Descriptions  4")).toBe(true);
    expect(isDotLeader("Figure 2  Typical Application  12")).toBe(true);
    expect(isDotLeader("6.1 Title . . . . . 3")).toBe(true);
    expect(isDotLeader("ENA  –0.3  7")).toBe(false);
    expect(isDotLeader("6.1  VIN  –0.3  40")).toBe(false);
    expect(isDotLeader("VDD33  电源管脚电压  –0.3  3.6  V")).toBe(false);
  });

  test("R7-D P0-2: isDotLeader is linear-time (no quadratic ReDoS on pathological inputs)", () => {
    const cases = [".".repeat(100_000) + "a", "1 " + " ".repeat(100_000) + "a"];
    for (const s of cases) {
      const t0 = performance.now();
      expect(isDotLeader(s)).toBe(false);
      expect(performance.now() - t0).toBeLessThan(2);
    }
  });

  test("chunks carry 1-based page numbers and drop repeated footers", () => {
    const boiler = findBoilerplate(xr);
    expect(boiler.size).toBeGreaterThan(0);
    const chunks = chunkPages(xr);
    const abs = chunks.find((c) => c.heading.startsWith("6.1 Absolute"));
    expect(abs?.page).toBe(3);
    expect(chunks.some((c) => c.lines.some((l) => l.includes("Synthetic Test Datasheet")))).toBe(false);
  });
});

describe("BM25 topic retrieval", () => {
  test("abs_max → Absolute Maximum Ratings table with ENA 7 V (not the TOC)", () => {
    const ex = retrieve(xr, "abs_max", 400);
    expect(ex[0].page).toBe(3);
    expect(ex[0].text).toContain("[p.3] 6.1 Absolute Maximum Ratings");
    expect(ex[0].text).toMatch(/ENA\s+–0\.3\s+7/);
    expect(ex[0].text).toMatch(/VIN\s+–0\.3\s+40/);
    expect(joined(ex)).not.toContain("....");
  });

  test("pinout → pin functions page", () => {
    const ex = retrieve(xr, "pinout", 400);
    expect(ex[0].page).toBe(2);
    expect(ex[0].text).toContain("Not connected internally");
  });

  test("equations → Vref + divider equation", () => {
    const t = joined(retrieve(xr, "equations", 500));
    expect(t).toContain("1.221");
    expect(t).toMatch(/R2 = R1/);
  });

  test("typical_app and layout", () => {
    expect(joined(retrieve(xr, "typical_app", 300))).toContain("catch diode");
    const lay = retrieve(xr, "layout", 300);
    expect(lay[0].page).toBe(6);
    expect(lay[0].text).toContain("thermal vias");
  });

  test("strapping surfaces boot-mode section AND XTAL_32K pin lines", () => {
    const t = joined(retrieve(mod, "strapping", 600));
    expect(t).toContain("Strapping Pins");
    expect(t).toContain("GPIO46");
    expect(t).toMatch(/IO15.*XTAL_32K_P/);
    expect(t).toMatch(/IO16.*XTAL_32K_N/);
  });

  test("Chinese abs-max synonyms match", () => {
    const t = joined(retrieve([mod[2].split("\n").slice(3).join("\n")], "abs_max", 200));
    expect(t).toContain("3.6");
  });

  test("free-text topic works", () => {
    const t = joined(retrieve(xr, "bootstrap capacitor value", 300));
    expect(t).toContain("0.01-µF bootstrap");
  });

  test.each([60, 120, 250, 500, 1000])("excerpts respect a %i-token budget", (budget) => {
    const ex = retrieve(xr, "abs_max", budget);
    const total = ex.reduce((s, e) => s + estimateTokens(e.text) + 2, 0);
    expect(total).toBeLessThanOrEqual(budget);
    expect(ex.length).toBeGreaterThan(0);
  });

  test("tiny budget / empty doc → nothing", () => {
    expect(retrieve(xr, "abs_max", 10)).toEqual([]);
    expect(retrieve([], "abs_max", 500)).toEqual([]);
  });
});

describe("trimToTokens", () => {
  test("cuts on line boundaries and marks truncation", () => {
    const txt = Array.from({ length: 100 }, (_, i) => `line ${i} with some words in it`).join("\n");
    const out = trimToTokens(txt, 100);
    expect(estimateTokens(out)).toBeLessThanOrEqual(100);
    expect(out).toContain("[truncated to max_tokens]");
    expect(trimToTokens("short", 100)).toBe("short");
  });
});
