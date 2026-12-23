import { describe, expect, test } from "bun:test";
import { existsSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join, resolve } from "node:path";

import { BASIC_PARTS_TABLE, resolveBasicPart } from "../src/basic_parts.ts";
import {
  EASYEDA_UNIT_NM,
  easyedaCwDegToCcwMdeg,
  easyedaXToNm,
  easyedaYToNm,
  parseEasyEdaFootprint,
} from "../src/easyeda.ts";
import { handleJsonRpcLine } from "../src/index.ts";
import { listBundledKicadSymbols, resolveKicadSymUri } from "../src/kicad_sym.ts";
import { EXTENDED_PACKAGE_NAMES, resolvePackageUri } from "../src/packages.ts";
import { IC_CATALOG_ALIASES, IC_CATALOG_NAMES, parseAliases } from "../src/ic_catalog.ts";
import { listOfflineFixtures, resolvePartUri } from "../src/resolver.ts";
import { canonicalJsonStringify, validateComponentSpec } from "../src/types.ts";

const PLUGIN_ROOT = resolve(import.meta.dir, "..");
const BUN_BIN = process.execPath;

function assertNoFloatTokensInJson(jsonStr: string): void {
  // Strip all JSON string literals, then verify no decimal point / scientific notation appears in numeric tokens
  const stripped = jsonStr.replace(/"(?:\\.|[^"\\])*"/g, '""');
  expect(stripped).not.toMatch(/\d\.\d/);
  expect(stripped).not.toMatch(/\d[eE][+-]?\d/);
}

describe("tracera-plugin.json manifest & --manifest CLI", () => {
  test("manifest conforms to schema_version 1 & hardened plugin rules", () => {
    const raw = readFileSync(join(PLUGIN_ROOT, "tracera-plugin.json"), "utf8");
    const m = JSON.parse(raw) as Record<string, unknown>;
    expect(m.schema_version).toBe(1);
    expect(m.name).toBe("parts");
    expect(m.version).toBe("1.0.0");
    expect(m.protocol).toBe("jsonrpc-2.0-stdio");
    expect(m.command).toEqual(["bun", "run", "src/index.ts"]);
    expect(m.capabilities).toEqual(["part"]);
    expect(m.part_prefixes).toEqual(["lcsc:", "basic:", "kicad_sym:", "kicad_mod:", "kicad:", "pkg:"]);
    expect(m.timeout_ms).toBe(5000);
    expect(m.permissions).toEqual({ network: false, offline_cache: true });
    expect(["sh", "bash", "zsh", "dash", "cmd", "cmd.exe", "powershell", "pwsh"]).not.toContain(
      (m.command as string[])[0]
    );
  });

  test("bun run src/index.ts --manifest prints manifest JSON and exits 0", () => {
    const proc = Bun.spawnSync([BUN_BIN, "run", "src/index.ts", "--manifest"], {
      cwd: PLUGIN_ROOT,
      env: { PATH: process.env.PATH ?? "", TRACERA_OFFLINE: "1" },
    });
    expect(proc.exitCode).toBe(0);
    const out = proc.stdout.toString().trim();
    const parsed = JSON.parse(out) as Record<string, unknown>;
    expect(parsed.name).toBe("parts");
    expect(parsed.schema_version).toBe(1);
    expect(parsed.part_prefixes).toEqual(["lcsc:", "basic:", "kicad_sym:", "kicad_mod:", "kicad:", "pkg:"]);
  });
});

describe("basic: curated JLCPCB Basic Parts resolver", () => {
  test("contains >= 120 curated real JLCPCB Basic parts and every entry validates", () => {
    expect(BASIC_PARTS_TABLE.length).toBeGreaterThanOrEqual(120);
    for (const entry of BASIC_PARTS_TABLE) {
      const uri = `basic:${entry.kind}:${entry.pkg}:${entry.val}`;
      const spec = resolveBasicPart(uri);
      validateComponentSpec(spec);
      expect(spec.lcsc).toBe(entry.lcsc);
      expect(spec.mpn).toBe(entry.mpn);
      expect(spec.height_nm).toBeGreaterThan(0);
      assertNoFloatTokensInJson(canonicalJsonStringify(spec));
    }
  });

  test("resolves staples & value aliases accurately", () => {
    const r = resolvePartUri("basic:res:0603:10k");
    expect(r.lcsc).toBe("C25804");
    expect(r.mpn).toBe("0603WAF1002T5E");
    expect(r.power_rating_mw).toBe(100);
    expect(r.pads.length).toBe(2);
    expect(r.pads[0].pos).toEqual([-800_000, 0]);
    expect(r.pads[1].pos).toEqual([800_000, 0]);

    // Alias normalization: 0.1uF -> 100nF, c -> cap
    const c1 = resolvePartUri("basic:cap:0603:100nF");
    const c2 = resolvePartUri("basic:c:0603:0.1uF");
    expect(c1).toEqual(c2);
    expect(c1.lcsc).toBe("C14663");
    expect(c1.voltage_rating_mv).toBe(50_000);
    expect(c1.pin_aliases).toEqual({ N: ["2"], P: ["1"] });

    // LED polarity & aliases
    const led = resolvePartUri("basic:led:0603:green");
    expect(led.lcsc).toBe("C72043");
    expect(led.pin_aliases).toEqual({ A: ["1"], K: ["2"] });

    // Shorthand IC lookup
    const ldo = resolvePartUri("basic:ic:ams1117-3.3");
    expect(ldo.lcsc).toBe("C6186");
    expect(ldo.pads.length).toBe(4);
    expect(ldo.pin_aliases.VOUT).toEqual(["2", "4"]);

    const ch = resolvePartUri("basic:ic:ch340c");
    expect(ch.lcsc).toBe("C84681");
    expect(ch.pads.length).toBe(16);

    const esd = resolvePartUri("basic:ic:usblc6");
    expect(esd.lcsc).toBe("C7519");
    expect(esd.pads.length).toBe(6);

    const usbc = resolvePartUri("basic:conn:usbc:16p");
    expect(usbc.lcsc).toBe("C165948");
    expect(usbc.allow_edge_overhang).toBe(true);
    expect(usbc.pads.length).toBe(18);
  });
});

describe("lcsc: EasyEDA Standard v6 parser & offline fixture cache", () => {
  test("exact coordinate, Y-flip, and CW->CCW rotation math", () => {
    expect(EASYEDA_UNIT_NM).toBe(254_000);
    expect(easyedaXToNm(4010, 4000)).toBe(2_540_000);
    expect(easyedaXToNm(3990, 4000)).toBe(-2_540_000);
    // Y-down -> Y-up inversion
    expect(easyedaYToNm(2990, 3000)).toBe(2_540_000);
    expect(easyedaYToNm(3010, 3000)).toBe(-2_540_000);
    // CW degrees -> CCW millidegrees
    expect(easyedaCwDegToCcwMdeg(0)).toBe(0);
    expect(easyedaCwDegToCcwMdeg(90)).toBe(270_000);
    expect(easyedaCwDegToCcwMdeg(270)).toBe(90_000);
    expect(easyedaCwDegToCcwMdeg(180)).toBe(180_000);
    expect(easyedaCwDegToCcwMdeg(45)).toBe(315_000);
  });

  test("parses PAD (SMD, PTH, holeLen slot, holePoints slot, duplicate IDs), HOLE, TRACK, CIRCLE, RECT, ARC, SVGNODE", () => {
    const sample = {
      lcsc: "C999999",
      mpn: "TEST_EASYEDA",
      dataStr: {
        head: { x: 4000, y: 3000, c_para: { package: "TEST_PKG", Value: "TEST_VAL" } },
        shape: [
          // SMD pad at (+10, -5) in Y-down => (+2.54mm, +1.27mm) in Y-up, rotated 90 deg CW => 270_000 mdeg CCW
          "PAD~RECT~4010~2995~4~2~1~~1~0~~90~gge1~0~~Y~0",
          // Duplicate pad ID "1" to verify deterministic deduplication + alias grouping
          "PAD~ELLIPSE~3990~3005~3~3~1~~1~0~~0~gge2~0~~Y~0",
          // Slotted PTH pad via holeLength (holeRadius=2 => 1.016mm drill, holeLen=8 => 2.032mm slot)
          "PAD~OVAL~4000~3010~6~10~11~~S1~2~~0~gge3~8~~Y~0",
          // Slotted PTH pad via holePoints (horizontal center-to-center 4 units + 2*1 unit dia = 6 units)
          "PAD~OVAL~4000~2990~10~6~11~~S2~1~~0~gge4~0~3998 2990 4002 2990~Y~0",
          // Unplated HOLE (radius 3 => dia 6 * 254_000 = 1_524_000 nm)
          "HOLE~4020~3000~3~gge5~0",
          // Silkscreen primitives: TRACK, CIRCLE, RECT (v6 10-field), ARC
          "TRACK~0.6~3~~3990 2990 4010 2990 4010 3010~gge6~0",
          "CIRCLE~3985~2995~1~0.6~3~gge7~0",
          "RECT~3995~2995~~~10~10~3~gge8~none~0.6",
          "ARC~0.6~3~~M 3995 2990 A 5 5 0 0 1 4005 2990~~gge9~0",
          // Assembly body RECT on layer 13
          "RECT~3988~2988~~~24~24~13~gge10~none~0.6",
          // 3D height via SVGNODE (10 units = 2_540_000 nm)
          'SVGNODE~{"gId":"gge11","attrs":{"c_etype":"outline3D","c_height":"10"}}',
        ],
      },
    };

    const spec = parseEasyEdaFootprint(sample);
    validateComponentSpec(spec);

    expect(spec.lcsc).toBe("C999999");
    expect(spec.mpn).toBe("TEST_EASYEDA");
    expect(spec.footprint_name).toBe("TEST_PKG");
    expect(spec.height_nm).toBe(2_540_000);
    expect(spec.pads.length).toBe(5);

    // Pad 1 coordinates & rotation
    const p1 = spec.pads.find((p) => p.id === "1")!;
    expect(p1.pos).toEqual([2_540_000, 1_270_000]);
    expect(p1.rot_mdeg).toBe(270_000);

    // Deduplicated pad "1_2" & alias
    const p1b = spec.pads.find((p) => p.id === "1_2")!;
    expect(p1b.pos).toEqual([-2_540_000, -1_270_000]);
    expect(p1b.shape).toBe("circle");
    expect(spec.pin_aliases["1"]).toEqual(["1", "1_2"]);

    // Vertical slot via holeLength
    const s1 = spec.pads.find((p) => p.id === "S1")!;
    expect(s1.hole_type).toBe("pth");
    expect(s1.shape).toBe("obround");
    expect(s1.slot_nm).toEqual([1_016_000, 2_032_000]);
    expect(s1.drill_nm).toBe(1_016_000);

    // Horizontal slot via holePoints (dx=4*254k + drill=2*254k = 6*254k = 1_524_000)
    const s2 = spec.pads.find((p) => p.id === "S2")!;
    expect(s2.slot_nm).toEqual([1_524_000, 508_000]);
    expect(s2.drill_nm).toBe(508_000);

    // NPTH HOLE
    const h1 = spec.pads.find((p) => p.id === "H1")!;
    expect(h1.hole_type).toBe("npth");
    expect(h1.drill_nm).toBe(1_524_000);
    expect(h1.pos).toEqual([5_080_000, 0]);
    expect(spec.nc_pads).toContain("H1");

    // Silkscreen includes TRACK (2), CIRCLE (1), RECT (4), ARC (10) = 17 primitives
    expect(spec.silk.length).toBe(17);
    expect(spec.body).toEqual([-3_048_000, -3_048_000, 3_048_000, 3_048_000]);
    assertNoFloatTokensInJson(canonicalJsonStringify(spec));
  });

  test("resolves all bundled offline fixtures deterministically under TRACERA_OFFLINE=1", () => {
    const prevOffline = process.env.TRACERA_OFFLINE;
    process.env.TRACERA_OFFLINE = "1";
    try {
      const fixtures = listOfflineFixtures();
      expect(fixtures).toContain("C14663");
      expect(fixtures).toContain("C25804");
      expect(fixtures).toContain("C165948");
      expect(fixtures).toContain("C84681");
      expect(fixtures).toContain("C6186");
      expect(fixtures).toContain("C7519");
      expect(fixtures).toContain("C20917");

      for (const code of fixtures) {
        const spec = resolvePartUri(`lcsc:${code}`);
        validateComponentSpec(spec);
        expect(spec.lcsc).toBe(code);
        expect(spec.height_nm).toBeGreaterThan(0);
        assertNoFloatTokensInJson(canonicalJsonStringify(spec));
      }

      // Verify USB-C C165948 has 12 SMD + 4 slotted PTH + 2 NPTH = 18 pads
      const usbc = resolvePartUri("lcsc:C165948");
      expect(usbc.pads.length).toBe(18);
      expect(usbc.pads.filter((p) => p.slot_nm !== null).length).toBe(4);
      expect(usbc.pads.filter((p) => p.hole_type === "npth").length).toBe(2);
      expect(usbc.height_nm).toBe(3_259_988); // 12.8346 * 254_000
    } finally {
      if (prevOffline === undefined) delete process.env.TRACERA_OFFLINE;
      else process.env.TRACERA_OFFLINE = prevOffline;
    }
  });

  test("loads from TRACERA_CACHE_DIR and rejects path traversal LCSC IDs", () => {
    const tmp = mkdtempSync(join(tmpdir(), "tracera-parts-cache-"));
    const prevCache = process.env.TRACERA_CACHE_DIR;
    try {
      const fixtureData = readFileSync(join(PLUGIN_ROOT, "fixtures", "C14663.json"), "utf8");
      const custom = JSON.parse(fixtureData) as Record<string, unknown>;
      custom.lcsc = "C777777";
      custom.value = "CACHED_CAP";
      writeFileSync(join(tmp, "C777777.json"), JSON.stringify(custom), "utf8");

      process.env.TRACERA_CACHE_DIR = tmp;
      const spec = resolvePartUri("lcsc:C777777");
      expect(spec.lcsc).toBe("C777777");
      expect(spec.value).toBe("CACHED_CAP");

      expect(() => resolvePartUri("lcsc:../etc/passwd")).toThrow();
      expect(() => resolvePartUri("lcsc:INVALID")).toThrow();
    } finally {
      if (prevCache === undefined) delete process.env.TRACERA_CACHE_DIR;
      else process.env.TRACERA_CACHE_DIR = prevCache;
      rmSync(tmp, { recursive: true, force: true });
    }
  });
});

describe("kicad_sym: streaming KiCad 6/7/8/9 .kicad_sym parser", () => {
  test("resolves all bundled common symbols including (extends ...) inheritance", () => {
    const syms = listBundledKicadSymbols();
    expect(syms).toContain("LM358");
    expect(syms).toContain("TL072");
    expect(syms).toContain("NE555");
    expect(syms).toContain("MCP2515");
    expect(syms).toContain("ATmega328P");
    expect(syms).toContain("LM7805");

    const lm358 = resolveKicadSymUri("kicad_sym:LM358");
    validateComponentSpec(lm358);
    expect(lm358.pads.length).toBe(8);
    expect(lm358.lcsc).toBe("C7950");
    expect(lm358.mpn).toBe("LM358DR");
    expect(lm358.pin_aliases.VCC).toEqual(["8"]);
    expect(lm358.pin_aliases.GND).toEqual(["4"]);
    expect(lm358.pads.find((p) => p.id === "8")?.pin_type).toBe("pwr_in");
    expect(lm358.pads.find((p) => p.id === "1")?.pin_type).toBe("out");

    // TL072 inherits pins & footprint from LM358 via (extends "LM358")
    const tl072 = resolveKicadSymUri("kicad_sym:TL072");
    expect(tl072.pads.length).toBe(8);
    expect(tl072.lcsc).toBe("C6962");
    expect(tl072.pin_aliases.OUT1).toEqual(["1"]);

    // MCP2515: 18-pin wide SOIC, KiCad overbar ~{CS} -> CS#
    const mcp = resolveKicadSymUri("kicad_sym:MCP2515");
    expect(mcp.pads.length).toBe(18);
    expect(mcp.pin_aliases["CS#"]).toEqual(["16"]);
    expect(mcp.pin_aliases["TXCAN"]).toEqual(["1"]);

    // ATmega328P: DIP-28 THT with shared GND alias across pins 8 and 22
    const atmega = resolveKicadSymUri("kicad_sym:ATmega328P");
    expect(atmega.mount_type).toBe("tht");
    expect(atmega.pads.length).toBe(28);
    expect(atmega.pin_aliases.GND).toEqual(["8", "22"]);
  });

  test("parses arbitrary inline params.src .kicad_sym with no_connect pins", () => {
    const customSym = `(kicad_symbol_lib
      (version 20231120)
      (symbol "MY_SENSOR"
        (property "Reference" "U")
        (property "Value" "BME280_CUSTOM")
        (property "Footprint" "Package_SO:TSSOP-8_4.4x3mm_P0.65mm")
        (property "LCSC" "C92489")
        (property "MPN" "BME280")
        (symbol "MY_SENSOR_1_1"
          (pin power_in line (at 0 0 0) (name "VDD") (number "1"))
          (pin power_in line (at 0 0 0) (name "GND") (number "2"))
          (pin bidirectional line (at 0 0 0) (name "SDA") (number "3"))
          (pin input line (at 0 0 0) (name "SCL") (number "4"))
          (pin no_connect line (at 0 0 0) (name "NC1") (number "5"))
          (pin no_connect line (at 0 0 0) (name "NC2") (number "6"))
          (pin input line (at 0 0 0) (name "~{CSB}") (number "7"))
          (pin output line (at 0 0 0) (name "SDO") (number "8"))
        )
      )
    )`;
    const spec = resolvePartUri("kicad_sym:MY_SENSOR", { src: customSym });
    validateComponentSpec(spec);
    expect(spec.value).toBe("BME280_CUSTOM");
    expect(spec.lcsc).toBe("C92489");
    expect(spec.pads.length).toBe(8);
    expect(spec.pads[0].fine_pitch).toBe(true); // TSSOP 0.65mm pitch
    expect(spec.nc_pads).toEqual(["5", "6"]);
    expect(spec.pin_aliases["CSB#"]).toEqual(["7"]);
    expect(spec.pads.find((p) => p.id === "3")?.pin_type).toBe("bidir");
  });

  test("refuses to silently fabricate SOIC/SOT-23 for LGA, QFN, DFN, BGA, QFP, EPAD, or missing Footprint (T11)", () => {
    const mkSym = (name: string, footprint: string | null, pinCount: number) => {
      const pins = Array.from({ length: pinCount }, (_, i) =>
        `          (pin bidirectional line (at 0 0 0) (name "P${i + 1}") (number "${i + 1}"))`
      ).join("\n");
      const fpLine = footprint === null ? "" : `        (property "Footprint" "${footprint}")`;
      return `(kicad_symbol_lib
        (version 20231120)
        (symbol "${name}"
          (property "Reference" "U")
          (property "Value" "${name}")
          ${fpLine}
          (symbol "${name}_1_1"
${pins}
          )
        )
      )`;
    };

    const unsupported: [string, string | null, number][] = [
      ["BMI270_LGA", "Package_LGA:Bosch_LGA-14_3x2.5mm_P0.5mm", 14],
      ["MCU_QFN", "Package_DFN_QFN:QFN-24-1EP_4x4mm_P0.5mm_EP2.7x2.7mm", 25],
      ["REG_DFN", "Package_DFN_QFN:DFN-8-1EP_2x2mm_P0.5mm", 9],
      ["SOC_BGA", "Package_BGA:BGA-64_5x5mm_Layout8x8_P0.5mm", 64],
      ["MCU_LQFP100", "Package_QFP:LQFP-100_14x14mm_P0.5mm", 100],
      ["TINY_DFN3", "Package_DFN_QFN:DFN-3_1x1mm", 3],
      ["BUCK_EP", "Package_SO:SOIC-8-1EP_3.9x4.9mm_P1.27mm_EP2.5x3.5mm", 9],
      ["NO_FP", null, 8],
      ["EMPTY_FP", "", 3],
    ];

    for (const [name, fp, n] of unsupported) {
      expect(() =>
        resolvePartUri(`kicad_sym:${name}`, { src: mkSym(name, fp, n) })
      ).toThrow(/refusing to fabricate/i);
    }
  });
});

describe("pkg: parametric IPC-7351B extended packages", () => {
  test("generates valid ComponentSpec for all 38 extended packages", () => {
    expect(EXTENDED_PACKAGE_NAMES.length).toBe(38);
    for (const pkg of EXTENDED_PACKAGE_NAMES) {
      const spec = resolvePackageUri(`pkg:${pkg}`);
      validateComponentSpec(spec);
      expect(spec.pads.length).toBeGreaterThanOrEqual(2);
      expect(spec.height_nm).toBeGreaterThan(0);
      assertNoFloatTokensInJson(canonicalJsonStringify(spec));
    }
  });

  test("verifies specific package invariants (D2PAK segmented paste, DIP variants, barrel_jack slots, RJ45 pegs, ESP32-S3-WROOM-1)", () => {
    const d2pak = resolvePackageUri("pkg:d2pak");
    expect(d2pak.pads.find((p) => p.id === "2")?.paste_apertures.length).toBe(4);
    expect(d2pak.pin_aliases.TAB).toEqual(["2"]);

    const dip16 = resolvePackageUri("pkg:dip:16");
    expect(dip16.mount_type).toBe("tht");
    expect(dip16.pads.length).toBe(16);
    expect(dip16.pads[0].shape).toBe("rect");

    const dip40 = resolvePackageUri("pkg:dip:40");
    expect(dip40.pads.length).toBe(40);
    expect(dip40.footprint_name).toContain("15.24");

    const bj = resolvePackageUri("pkg:barrel_jack");
    expect(bj.pads.length).toBe(3);
    expect(bj.pads.every((p) => p.slot_nm !== null)).toBe(true);
    expect(bj.allow_edge_overhang).toBe(true);

    const rj = resolvePackageUri("pkg:rj45");
    expect(rj.pads.length).toBe(12);
    expect(rj.nc_pads).toEqual(["PEG1", "PEG2"]);

    const microsd = resolvePackageUri("pkg:microsd");
    expect(microsd.pads.length).toBe(13);
    expect(microsd.pin_aliases.MOSI).toEqual(["3"]);

    const esp = resolvePackageUri("pkg:esp32_s3_wroom_1");
    expect(esp.footprint_name).toBe("ESP32-S3-WROOM-1");
    expect(esp.pads.length).toBe(41);
    expect(esp.voltage_rating_mv).toBe(3_600);
    expect(esp.lcsc).toBe("C2913201");
    expect(esp.mpn).toBe("ESP32-S3-WROOM-1-N8R8");
    expect(esp.pin_aliases.GND).toEqual(["1", "40", "41"]);
    expect(esp.pin_aliases["3V3"]).toEqual(["2"]);
    expect(esp.pin_aliases.EN).toEqual(["3"]);
    expect(esp.pin_aliases.USB_DN).toEqual(["13"]);
    expect(esp.pin_aliases.USB_DP).toEqual(["14"]);
    expect(esp.pin_aliases.IO0).toEqual(["27"]);
    expect(esp.pin_aliases.BOOT).toEqual(["27"]);
  });

  test("ESP32-S3-WROOM-1 geometry matches Espressif datasheet & bundled EasyEDA C2913201 fixture (T9)", () => {
    const esp = resolvePackageUri("pkg:esp32_s3_wroom_1");
    const padById = (id: string) => esp.pads.find((p) => p.id === id)!;

    // 14 left (1..14), 12 bottom (15..26), 14 right (27..40), 1 off-center EPAD (41)
    const left = esp.pads.filter((p) => p.pos[0] === -8_750_000);
    const bottom = esp.pads.filter((p) => p.pos[1] === -12_500_000);
    const right = esp.pads.filter((p) => p.pos[0] === 8_750_000);
    const epad = padById("41");

    expect(left.map((p) => p.id)).toEqual(Array.from({ length: 14 }, (_, i) => String(i + 1)));
    expect(bottom.map((p) => p.id)).toEqual(Array.from({ length: 12 }, (_, i) => String(15 + i)));
    expect(right.map((p) => p.id)).toEqual(Array.from({ length: 14 }, (_, i) => String(27 + i)));
    expect(left.length + bottom.length + right.length + 1).toBe(41);

    // Pin 27 (IO0 / BOOT) MUST be bottom-most on the right column, mirroring pin 14 on the left
    const p1 = padById("1");
    const p14 = padById("14");
    const p15 = padById("15");
    const p26 = padById("26");
    const p27 = padById("27");
    const p40 = padById("40");
    expect(p1.pos).toEqual([-8_750_000, 5_250_000]);
    expect(p14.pos).toEqual([-8_750_000, -11_260_000]);
    expect(p15.pos).toEqual([-6_985_000, -12_500_000]);
    expect(p26.pos).toEqual([6_985_000, -12_500_000]);
    expect(p27.pos).toEqual([8_750_000, -11_260_000]);
    expect(p40.pos).toEqual([8_750_000, 5_250_000]);
    expect(epad.pos).toEqual([-1_500_000, -2_470_000]);
    expect(epad.size).toEqual([3_700_000, 3_700_000]);
    expect(epad.paste_apertures.length).toBe(9);

    // LCSC <-> MPN consistency across N8R8 and N16R8 variants (and display-only value override)
    const n8 = resolvePackageUri("pkg:esp32_s3_wroom_1_n8r8");
    expect([n8.lcsc, n8.mpn, n8.value]).toEqual(["C2913201", "ESP32-S3-WROOM-1-N8R8", "ESP32-S3-WROOM-1-N8R8"]);
    const n16 = resolvePackageUri("pkg:esp32_s3_wroom_1_n16r8");
    expect([n16.lcsc, n16.mpn, n16.value]).toEqual(["C2913202", "ESP32-S3-WROOM-1-N16R8", "ESP32-S3-WROOM-1-N16R8"]);
    const renamed = resolvePackageUri("pkg:esp32_s3_wroom_1", { value: "MCU_MAIN" });
    expect([renamed.lcsc, renamed.mpn, renamed.value]).toEqual(["C2913201", "ESP32-S3-WROOM-1-N8R8", "MCU_MAIN"]);

    // Cross-check every peripheral pad & EPAD against the bundled EasyEDA C2913201 fixture
    const easyedaPath = resolve(PLUGIN_ROOT, "../tracera-mcp-datasheets/fixtures/easyeda/C2913201.json");
    const lcscPath = resolve(PLUGIN_ROOT, "../tracera-mcp-datasheets/fixtures/lcsc/C2913201.json");
    expect(existsSync(easyedaPath)).toBe(true);
    expect(existsSync(lcscPath)).toBe(true);

    const lcscFixture = JSON.parse(readFileSync(lcscPath, "utf8")) as {
      result: { productCode: string; productModel: string };
    };
    expect(esp.lcsc).toBe(lcscFixture.result.productCode);
    expect(esp.mpn).toBe(lcscFixture.result.productModel);

    const easyeda = JSON.parse(readFileSync(easyedaPath, "utf8")) as {
      result: { packageDetail: { dataStr: { shape: string[] } } };
    };
    const shapes = easyeda.result.packageDetail.dataStr.shape;
    // Extract module body outline (layer 99) center in EasyEDA 10-mil units
    const bodyRegion = shapes.find((s) => s.startsWith("SOLIDREGION~99~"))!;
    const coords = [...bodyRegion.matchAll(/(\d+(?:\.\d+)?)\s+(\d+(?:\.\d+)?)/g)].map((m) => [
      Number(m[1]),
      Number(m[2]),
    ]);
    const cx = (Math.min(...coords.map((c) => c[0])) + Math.max(...coords.map((c) => c[0]))) / 2;
    const cy = (Math.min(...coords.map((c) => c[1])) + Math.max(...coords.map((c) => c[1]))) / 2;

    const fixturePads = new Map<string, [number, number][]>();
    for (const s of shapes) {
      if (!s.startsWith("PAD~")) continue;
      const f = s.split("~");
      const id = f[8];
      const xNm = Math.round((Number(f[2]) - cx) * EASYEDA_UNIT_NM);
      const yNm = Math.round((cy - Number(f[3])) * EASYEDA_UNIT_NM);
      const list = fixturePads.get(id) ?? [];
      list.push([xNm, yNm]);
      fixturePads.set(id, list);
    }

    // All 40 peripheral pads must agree with the official EasyEDA land pattern within 0.05 mm (50_000 nm)
    for (let i = 1; i <= 40; i++) {
      const id = String(i);
      const fx = fixturePads.get(id)!;
      expect(fx.length).toBe(1);
      const p = padById(id);
      expect(Math.abs(p.pos[0] - fx[0][0])).toBeLessThanOrEqual(50_000);
      expect(Math.abs(p.pos[1] - fx[0][1])).toBeLessThanOrEqual(50_000);
    }

    // EPAD (41) center must agree with the 3x3 thermal pad centroid in EasyEDA within 0.05 mm
    const fxEp = fixturePads.get("41")!;
    expect(fxEp.length).toBe(9);
    const epCx = Math.round((Math.min(...fxEp.map((p) => p[0])) + Math.max(...fxEp.map((p) => p[0]))) / 2);
    const epCy = Math.round((Math.min(...fxEp.map((p) => p[1])) + Math.max(...fxEp.map((p) => p[1]))) / 2);
    expect(Math.abs(epad.pos[0] - epCx)).toBeLessThanOrEqual(50_000);
    expect(Math.abs(epad.pos[1] - epCy)).toBeLessThanOrEqual(50_000);

    // Zero pad overlaps: every pad pair maintains >= 0.127 mm copper clearance
    for (let i = 0; i < esp.pads.length; i++) {
      const a = esp.pads[i];
      const ax0 = a.pos[0] - a.size[0] / 2;
      const ay0 = a.pos[1] - a.size[1] / 2;
      const ax1 = a.pos[0] + a.size[0] / 2;
      const ay1 = a.pos[1] + a.size[1] / 2;
      for (let j = i + 1; j < esp.pads.length; j++) {
        const b = esp.pads[j];
        const bx0 = b.pos[0] - b.size[0] / 2;
        const by0 = b.pos[1] - b.size[1] / 2;
        const bx1 = b.pos[0] + b.size[0] / 2;
        const by1 = b.pos[1] + b.size[1] / 2;
        const gap = Math.max(bx0 - ax1, ax0 - bx1, by0 - ay1, ay0 - by1);
        expect(gap).toBeGreaterThanOrEqual(127_000);
      }
    }
  });
});

describe("Tier 2 JSON-RPC 2.0 NDJSON stdio server & byte-for-byte determinism", () => {
  test("handles plugin/info, all 4 part/resolve prefixes, and strict JSON-RPC errors over real stdio", () => {
    const requests = [
      { jsonrpc: "2.0", id: 1, method: "plugin/info", params: {} },
      { jsonrpc: "2.0", id: 2, method: "part/resolve", params: { uri: "basic:res:0603:10k" } },
      { jsonrpc: "2.0", id: 3, method: "part/resolve", params: { uri: "lcsc:C165948" } },
      { jsonrpc: "2.0", id: 4, method: "part/resolve", params: { uri: "kicad_sym:LM358" } },
      { jsonrpc: "2.0", id: 5, method: "part/resolve", params: { uri: "pkg:barrel_jack" } },
      { jsonrpc: "2.0", id: 6, method: "unknown/op", params: {} },
    ];
    const stdinPayload = requests.map((r) => JSON.stringify(r)).join("\n") + "\n";

    const runOnce = () => {
      const proc = Bun.spawnSync([BUN_BIN, "run", "src/index.ts"], {
        cwd: PLUGIN_ROOT,
        stdin: new TextEncoder().encode(stdinPayload),
        env: {
          PATH: process.env.PATH ?? "",
          TZ: "UTC",
          LC_ALL: "C",
          SOURCE_DATE_EPOCH: "0",
          TRACERA_OFFLINE: "1",
        },
      });
      expect(proc.exitCode).toBe(0);
      return proc.stdout.toString();
    };

    const out1 = runOnce();
    const out2 = runOnce();
    // Byte-for-byte determinism!
    expect(out1).toBe(out2);

    const lines = out1.trim().split("\n");
    expect(lines.length).toBe(6);

    for (let i = 0; i < lines.length; i++) {
      const resp = JSON.parse(lines[i]) as Record<string, unknown>;
      expect(resp.jsonrpc).toBe("2.0");
      expect(resp.id).toBe(i + 1);
      // Strict XOR result vs error
      const hasResult = "result" in resp;
      const hasError = "error" in resp;
      expect(hasResult !== hasError).toBe(true);
    }

    const r1 = JSON.parse(lines[0]).result as Record<string, unknown>;
    expect(r1.name).toBe("parts");
    expect(r1.basic_parts_count).toBeGreaterThanOrEqual(120);

    for (const idx of [1, 2, 3, 4]) {
      assertNoFloatTokensInJson(lines[idx]);
      const spec = JSON.parse(lines[idx]).result;
      validateComponentSpec(spec);
    }

    const r6Err = JSON.parse(lines[5]).error as { code: number; message: string };
    expect(r6Err.code).toBe(-32601);
  });

  test("rejects malformed JSON and invalid JSON-RPC envelopes cleanly", () => {
    const parseErr = handleJsonRpcLine("{not valid json");
    expect(parseErr?.error?.code).toBe(-32700);

    const badVer = handleJsonRpcLine(JSON.stringify({ jsonrpc: "1.0", id: 9, method: "plugin/info" }));
    expect(badVer?.error?.code).toBe(-32600);

    const missingUri = handleJsonRpcLine(
      JSON.stringify({ jsonrpc: "2.0", id: 10, method: "part/resolve", params: {} })
    );
    expect(missingUri?.error?.code).toBe(-32602);
  });

  test("persistent streaming NDJSON mode flushes responses per line before stdin EOF", async () => {
    const manifest = JSON.parse(readFileSync(join(PLUGIN_ROOT, "tracera-plugin.json"), "utf8"));
    expect(manifest.persistent).toBe(true);

    const proc = Bun.spawn([BUN_BIN, "run", join(PLUGIN_ROOT, "src", "index.ts")], {
      stdin: "pipe",
      stdout: "pipe",
      stderr: "pipe",
    });
    const reader = proc.stdout.getReader();
    const dec = new TextDecoder();
    let buf = "";
    const readLine = async (): Promise<string> => {
      while (true) {
        const nl = buf.indexOf("\n");
        if (nl !== -1) {
          const line = buf.slice(0, nl);
          buf = buf.slice(nl + 1);
          return line;
        }
        const { value, done } = await reader.read();
        if (done) throw new Error("unexpected EOF");
        buf += dec.decode(value, { stream: true });
      }
    };

    const reqs = [
      { jsonrpc: "2.0", id: 1, method: "plugin/info", params: {} },
      { jsonrpc: "2.0", id: 2, method: "part/resolve", params: { uri: "basic:res:0603:10k" } },
      { jsonrpc: "2.0", id: 3, method: "part/resolve", params: { uri: "basic:cap:0603:100nF" } },
    ];
    for (const r of reqs) {
      proc.stdin.write(JSON.stringify(r) + "\n");
      proc.stdin.flush();
      const resp = JSON.parse(await readLine());
      expect(resp.jsonrpc).toBe("2.0");
      expect(resp.id).toBe(r.id);
      expect(resp.result).toBeDefined();
    }
    proc.stdin.end();
    expect(await proc.exited).toBe(0);
  });
});

describe("Tier 1 .trc reusable modules", () => {
  test("ships power_stages.trc, usbc_front_end.trc, and extra_packages.trc", () => {
    const power = join(PLUGIN_ROOT, "modules", "power_stages.trc");
    const usbc = join(PLUGIN_ROOT, "modules", "usbc_front_end.trc");
    const extra = join(PLUGIN_ROOT, "modules", "extra_packages.trc");

    expect(existsSync(power)).toBe(true);
    expect(existsSync(usbc)).toBe(true);
    expect(existsSync(extra)).toBe(true);

    const pTxt = readFileSync(power, "utf8");
    expect(pTxt).toContain("def ldo_3v3(");
    expect(pTxt).toContain("def buck_5v_input(");
    expect(pTxt).toContain('value("SY8113BADC")');
    expect(pTxt).toContain('pins(1="BS", 2="GND", 3="FB", 4="EN", 5="IN", 6="LX")');
    expect(pTxt).toContain("Inductor_SMD_0630");
    expect(pTxt).toContain('ref("C_" + prefix + "_BS")');

    const uTxt = readFileSync(usbc, "utf8");
    expect(uTxt).toContain("def usbc_port(");
    expect(uTxt).toContain("def usbc_cc_pulldowns(");

    const eTxt = readFileSync(extra, "utf8");
    expect(eTxt).toContain("def to220(");
    expect(eTxt).toContain("def sot89(");
    expect(eTxt).toContain("def barrel_jack(");
    expect(eTxt).toContain("def electrolytic_smd(");
  });
});

describe("pkg: 80/20 common wireless modules, MCUs & workhorse ICs catalog", () => {
  // Datasheet / EasyEDA-verified expectations: [uri, pads, lcsc, mpn, voltage_rating_mv, footprint, key pins, nc pads, epad]
  const CASES: {
    uri: string;
    pads: number;
    lcsc: string;
    mpn: string;
    mv: number;
    fp: string;
    pins: Record<string, string[]>;
    nc?: string[];
    epad?: string;
    edge?: boolean;
  }[] = [
    { uri: "pkg:esp32_wroom_32e", pads: 39, lcsc: "C701341", mpn: "ESP32-WROOM-32E-N4", mv: 3_600, fp: "ESP32-WROOM-32E",
      pins: { GND: ["1", "15", "38", "39"], "3V3": ["2"], EN: ["3"], IO0: ["25"], BOOT: ["25"], RXD0: ["34"], TXD0: ["35"], SENSOR_VP: ["4"], IO2: ["24"] },
      nc: ["17", "18", "19", "20", "21", "22", "32"], epad: "39", edge: true },
    { uri: "pkg:esp32_c3_wroom_02", pads: 19, lcsc: "C2934560", mpn: "ESP32-C3-WROOM-02-N4", mv: 3_600, fp: "ESP32-C3-WROOM-02",
      pins: { "3V3": ["1"], EN: ["2"], GND: ["9", "19"], USB_DN: ["13"], USB_DP: ["14"], RXD0: ["11"], TXD0: ["12"], IO9: ["8"], BOOT: ["8"] },
      epad: "19", edge: true },
    { uri: "pkg:esp32_c3_mini_1", pads: 53, lcsc: "C2838502", mpn: "ESP32-C3-MINI-1-N4", mv: 3_600, fp: "ESP32-C3-MINI-1",
      pins: { "3V3": ["3"], EN: ["8"], IO9: ["23"], USB_DN: ["26"], USB_DP: ["27"], RXD0: ["30"], TXD0: ["31"] },
      nc: ["4", "7", "9", "10", "15", "17", "24", "25", "28", "29", "32", "33", "34", "35"], epad: "49", edge: true },
    { uri: "pkg:esp32_c6_wroom_1", pads: 29, lcsc: "C5366877", mpn: "ESP32-C6-WROOM-1-N8", mv: 3_600, fp: "ESP32-C6-WROOM-1",
      pins: { GND: ["1", "28", "29"], "3V3": ["2"], EN: ["3"], IO9: ["15"], USB_DN: ["13"], USB_DP: ["14"], RXD0: ["24"], TXD0: ["25"] },
      nc: ["22"], epad: "29", edge: true },
    { uri: "pkg:esp32_s3_mini_1", pads: 65, lcsc: "C2913206", mpn: "ESP32-S3-MINI-1-N8", mv: 3_600, fp: "ESP32-S3-MINI-1",
      pins: { "3V3": ["3"], IO0: ["4"], USB_DN: ["23"], USB_DP: ["24"], TXD0: ["39"], RXD0: ["40"], EN: ["45"] },
      epad: "61", edge: true },
    { uri: "pkg:rak3172", pads: 32, lcsc: "C5452091", mpn: "RAK3172-8-SM-NI", mv: 3_600, fp: "RAK3172_LoRa_Module",
      pins: { GND: ["11", "17", "18", "23", "28"], VDD: ["24"], RF: ["12"], BOOT0: ["21"], NRST: ["22"], SWDIO: ["7"], SWCLK: ["8"], UART2_RX: ["1"], UART2_TX: ["2"] },
      edge: true },
    { uri: "pkg:rp2040", pads: 57, lcsc: "C2040", mpn: "RP2040", mv: 3_630, fp: "QFN-56-1EP_7x7mm_P0.4mm_EP3.2x3.2mm",
      pins: { IOVDD: ["1", "10", "22", "33", "42", "49"], DVDD: ["23", "50"], SWCLK: ["24"], SWDIO: ["25"], NRST: ["26"], USB_DN: ["46"], USB_DP: ["47"], VDDA: ["43"], GPIO0: ["2"], GPIO29: ["41"], GND: ["57"] },
      epad: "57" },
    { uri: "pkg:stm32f103c8t6", pads: 48, lcsc: "C8734", mpn: "STM32F103C8T6", mv: 4_000, fp: "LQFP-48_7x7mm_P0.5mm",
      pins: { VDD: ["24", "36", "48"], VDDA: ["9"], GND: ["8", "23", "35", "47"], NRST: ["7"], BOOT0: ["44"], SWDIO: ["34"], SWCLK: ["37"], USB_DN: ["32"], USB_DP: ["33"] } },
    { uri: "pkg:stm32f405rgt6", pads: 64, lcsc: "C15742", mpn: "STM32F405RGT6", mv: 4_000, fp: "LQFP-64_10x10mm_P0.5mm",
      pins: { VDD: ["19", "32", "48", "64"], VDDA: ["13"], GND: ["12", "18", "63"], NRST: ["7"], BOOT0: ["60"], SWDIO: ["46"], SWCLK: ["49"], USB_DN: ["44"], USB_DP: ["45"], VCAP_1: ["31"], VCAP_2: ["47"] } },
    { uri: "pkg:atmega328p", pads: 32, lcsc: "C14877", mpn: "ATMEGA328P-AU", mv: 5_500, fp: "TQFP-32_7x7mm_P0.8mm",
      pins: { VDD: ["4", "6"], VDDA: ["18"], GND: ["3", "5", "21"], NRST: ["29"], MOSI: ["15"], MISO: ["16"], SCK: ["17"], RXD: ["30"], TXD: ["31"], AREF: ["20"] } },
    { uri: "pkg:tps5430ddar", pads: 9, lcsc: "C9864", mpn: "TPS5430DDAR", mv: 40_000, fp: "SOIC-8-1EP_3.9x4.9mm_P1.27mm_EP2.5x3.5mm",
      pins: { BOOT: ["1"], VSENSE: ["4"], ENA: ["5"], GND: ["6", "9"], VIN: ["7"], PH: ["8"] }, nc: ["2", "3"], epad: "9" },
    { uri: "pkg:mp1584en", pads: 9, lcsc: "C15051", mpn: "MP1584EN-LF-Z", mv: 28_000, fp: "SOIC-8-1EP_3.9x4.9mm_P1.27mm_EP2x2mm",
      pins: { SW: ["1"], EN: ["2"], COMP: ["3"], FB: ["4"], GND: ["5", "9"], FREQ: ["6"], VIN: ["7"], BST: ["8"] }, epad: "9" },
    { uri: "pkg:tp4056", pads: 9, lcsc: "C16581", mpn: "TP4056-42-ESOP8", mv: 8_000, fp: "SOIC-8-1EP_3.9x4.9mm_P1.27mm_EP2.4x3.3mm",
      pins: { TEMP: ["1"], PROG: ["2"], GND: ["3", "9"], VCC: ["4"], BAT: ["5"], STDBY: ["6"], CHRG: ["7"], CE: ["8"] }, epad: "9" },
    { uri: "pkg:ap2112k_3v3", pads: 5, lcsc: "C51118", mpn: "AP2112K-3.3TRG1", mv: 6_500, fp: "SOT-23-5",
      pins: { VIN: ["1"], GND: ["2"], EN: ["3"], VOUT: ["5"] }, nc: ["4"] },
    { uri: "pkg:ch340n", pads: 8, lcsc: "C2977777", mpn: "CH340N", mv: 6_000, fp: "SOIC-8_3.9x4.9mm_P1.27mm",
      pins: { USB_DP: ["1"], USB_DN: ["2"], GND: ["3"], RTS: ["4"], VCC: ["5"], TXD: ["6"], RXD: ["7"], V3: ["8"] } },
    { uri: "pkg:cp2102n", pads: 25, lcsc: "C969151", mpn: "CP2102N-A02-GQFN24R", mv: 5_800, fp: "QFN-24-1EP_4x4mm_P0.5mm_EP2.7x2.7mm",
      pins: { GND: ["2", "25"], USB_DP: ["3"], USB_DN: ["4"], VIO: ["5"], VDD: ["6"], VREGIN: ["7"], VBUS: ["8"], NRST: ["9"], RXD: ["20"], TXD: ["21"] },
      nc: ["10", "16"], epad: "25" },
    { uri: "pkg:usblc6_2sc6", pads: 6, lcsc: "C7519", mpn: "USBLC6-2SC6", mv: 5_250, fp: "SOT-23-6",
      pins: { IO1: ["1", "6"], GND: ["2"], IO2: ["3", "4"], VBUS: ["5"] } },
    { uri: "pkg:sn65hvd230", pads: 8, lcsc: "C12084", mpn: "SN65HVD230DR", mv: 6_000, fp: "SOIC-8_3.9x4.9mm_P1.27mm",
      pins: { D: ["1"], GND: ["2"], VCC: ["3"], R: ["4"], VREF: ["5"], CANL: ["6"], CANH: ["7"], RS: ["8"] } },
    { uri: "pkg:ws2812b_5050", pads: 4, lcsc: "C114586", mpn: "WS2812B-B/W", mv: 5_300, fp: "LED_WS2812B_PLCC4_5.0x5.0mm_P3.3mm",
      pins: { VDD: ["1"], DOUT: ["2"], VSS: ["3"], GND: ["3"], DIN: ["4"] } },
    { uri: "pkg:drv8833", pads: 17, lcsc: "C50506", mpn: "DRV8833PWPR", mv: 11_800, fp: "HTSSOP-16-1EP_4.4x5mm_P0.65mm_EP2.74x2.74mm",
      pins: { NSLEEP: ["1"], AOUT1: ["2"], AOUT2: ["4"], BOUT2: ["5"], BOUT1: ["7"], NFAULT: ["8"], VCP: ["11"], VM: ["12"], GND: ["13", "17"], VINT: ["14"], AIN1: ["16"] },
      epad: "17" },
    { uri: "pkg:ina219", pads: 8, lcsc: "C138706", mpn: "INA219AIDR", mv: 26_000, fp: "SOIC-8_3.9x4.9mm_P1.27mm",
      pins: { A1: ["1"], A0: ["2"], SDA: ["3"], SCL: ["4"], VS: ["5"], GND: ["6"], "VIN-": ["7"], "VIN+": ["8"] } },
  ];

  const MIN_PAD_GAP_NM = 127_000;
  const box = (p: { pos: [number, number]; size: [number, number]; rot_mdeg: number }) => {
    const swap = p.rot_mdeg % 180_000 !== 0;
    const w = swap ? p.size[1] : p.size[0];
    const h = swap ? p.size[0] : p.size[1];
    return [p.pos[0] - w / 2, p.pos[1] - h / 2, p.pos[0] + w / 2, p.pos[1] + h / 2];
  };

  test("catalog covers 21 canonical packages, all listed in EXTENDED_PACKAGE_NAMES", () => {
    expect(IC_CATALOG_NAMES.length).toBe(21);
    expect(CASES.map((c) => c.uri.slice(4)).sort()).toEqual([...IC_CATALOG_NAMES].sort());
    for (const n of IC_CATALOG_NAMES) expect(EXTENDED_PACKAGE_NAMES as readonly string[]).toContain(n);
  });

  for (const c of CASES) {
    test(`${c.uri}: verified pads, aliases, ratings, clearances`, () => {
      const s = resolvePackageUri(c.uri);
      validateComponentSpec(s);
      assertNoFloatTokensInJson(canonicalJsonStringify(s));
      expect(s.pads.length).toBe(c.pads);
      expect(s.lcsc).toBe(c.lcsc);
      expect(s.mpn).toBe(c.mpn);
      expect(s.voltage_rating_mv).toBe(c.mv);
      expect(s.footprint_name).toBe(c.fp);
      expect(s.mount_type).toBe("smd");
      expect(s.height_nm).toBeGreaterThan(0);
      expect(Object.keys(s.pin_aliases).length).toBeGreaterThan(0);
      expect(s.allow_edge_overhang).toBe(Boolean(c.edge));
      for (const [name, pads] of Object.entries(c.pins)) {
        expect([name, [...s.pin_aliases[name]].sort()]).toEqual([name, [...pads].sort()]);
      }
      // Every alias target exists; NC pads are never aliased and are typed nc.
      const ids = new Set(s.pads.map((p) => p.id));
      const aliased = new Set(Object.values(s.pin_aliases).flat());
      for (const t of aliased) expect(ids.has(t)).toBe(true);
      expect(s.nc_pads).toEqual([...(c.nc ?? [])].sort());
      for (const nc of c.nc ?? []) {
        expect(aliased.has(nc)).toBe(false);
        expect(s.pads.find((p) => p.id === nc)?.pin_type).toBe("nc");
      }
      // Every non-NC pad is reachable by at least one alias (no orphan copper).
      for (const p of s.pads) if (!(c.nc ?? []).includes(p.id)) expect([p.id, aliased.has(p.id)]).toEqual([p.id, true]);
      // EPAD alias resolves to exactly one pad, as `| thermal_vias(...)` requires.
      if (c.epad) {
        expect(s.pin_aliases.EPAD).toEqual([c.epad]);
        expect(s.pin_aliases.GND).toContain(c.epad);
      } else {
        expect(s.pin_aliases.EPAD).toBeUndefined();
      }
      // Zero pad overlaps: every pad pair keeps >= 0.127 mm copper clearance.
      const boxes = s.pads.map(box);
      for (let i = 0; i < boxes.length; i++) {
        for (let j = i + 1; j < boxes.length; j++) {
          const [a, b] = [boxes[i], boxes[j]];
          const gap = Math.max(b[0] - a[2], a[0] - b[2], b[1] - a[3], a[1] - b[3]);
          expect([s.pads[i].id, s.pads[j].id, gap >= MIN_PAD_GAP_NM]).toEqual([s.pads[i].id, s.pads[j].id, true]);
        }
      }
      // Courtyard encloses every pad and the body.
      for (const b of [...boxes, s.body]) {
        expect(s.courtyard[0]).toBeLessThanOrEqual(b[0]);
        expect(s.courtyard[1]).toBeLessThanOrEqual(b[1]);
        expect(s.courtyard[2]).toBeGreaterThanOrEqual(b[2]);
        expect(s.courtyard[3]).toBeGreaterThanOrEqual(b[3]);
      }
      // Byte-for-byte deterministic.
      expect(canonicalJsonStringify(resolvePackageUri(c.uri))).toBe(canonicalJsonStringify(s));
    });
  }

  test("every alias URI resolves (module/MCU/IC aliases incl. LQFP-48 / TQFP-32 normalisation)", () => {
    for (const a of IC_CATALOG_ALIASES) validateComponentSpec(resolvePackageUri(`pkg:${a}`));
    expect(resolvePackageUri("pkg:LQFP-48").mpn).toBe("STM32F103C8T6");
    expect(resolvePackageUri("pkg:TQFP-32").mpn).toBe("ATMEGA328P-AU");
    expect(resolvePackageUri("pkg:stm32f103cbt6").lcsc).toBe("C8304");
    expect(resolvePackageUri("pkg:esp32_wroom_32e_n8").lcsc).toBe("C701342");
    expect(resolvePackageUri("pkg:esp32_wroom_32").footprint_name).toBe("ESP32-WROOM-32E");
    expect(resolvePackageUri("pkg:ws2812b", { value: "LED1" }).value).toBe("LED1");
    // A value override is display-only: mpn stays tied to the fixed LCSC code (no BOM mismatch).
    const custom = resolvePackageUri("pkg:esp32_wroom_32e", { value: "ESP32-WROOM-32E-N16" });
    expect([custom.value, custom.mpn, custom.lcsc]).toEqual(["ESP32-WROOM-32E-N16", "ESP32-WROOM-32E-N4", "C701341"]);
    const n8 = resolvePackageUri("pkg:esp32_wroom_32e_n8");
    expect([n8.mpn, n8.lcsc]).toEqual(["ESP32-WROOM-32E-N8", "C701342"]);
    expect(resolvePackageUri("pkg:esp32_c6_wroom_1").pin_aliases["37"]).toBeUndefined();
  });

  test("castellated module geometry: pitch, off-center EPAD, antenna-up body", () => {
    const w = resolvePackageUri("pkg:esp32_wroom_32e");
    const pad = (s: typeof w, id: string) => s.pads.find((p) => p.id === id)!;
    expect(pad(w, "1").pos[1] - pad(w, "2").pos[1]).toBe(1_270_000);
    expect(pad(w, "39").pos).toEqual([-1_500_000, -2_405_000]); // off-center EPAD (EasyEDA C701341)
    expect(pad(w, "39").paste_apertures.length).toBe(9);
    expect(w.body).toEqual([-9_000_000, -12_750_000, 9_000_000, 12_750_000]);
    const c3 = resolvePackageUri("pkg:esp32_c3_wroom_02");
    expect(pad(c3, "2").pos[1] - pad(c3, "3").pos[1]).toBe(1_500_000);
    expect(c3.body[2] - c3.body[0]).toBe(18_000_000);
    expect(c3.body[3] - c3.body[1]).toBe(20_000_000);
    const mini = resolvePackageUri("pkg:esp32_c3_mini_1");
    expect([mini.body[2] - mini.body[0], mini.body[3] - mini.body[1]]).toEqual([13_200_000, 16_600_000]);
    const s3m = resolvePackageUri("pkg:esp32_s3_mini_1");
    expect([s3m.body[2] - s3m.body[0], s3m.body[3] - s3m.body[1]]).toEqual([15_400_000, 20_500_000]);
    const c6 = resolvePackageUri("pkg:esp32_c6_wroom_1");
    expect([c6.body[2] - c6.body[0], c6.body[3] - c6.body[1]]).toEqual([18_000_000, 25_500_000]);
    const rak = resolvePackageUri("pkg:rak3172");
    expect([rak.body[2] - rak.body[0], rak.body[3] - rak.body[1]]).toEqual([15_000_000, 15_500_000]);
    // Pin 1 sits at the top of the west side on every module (antenna up).
    for (const s of [w, c3, mini, s3m, c6, rak]) {
      const p1 = pad(s, "1");
      expect(p1.pos[0]).toBeLessThan(0);
      expect(s.pads.filter((p) => p.pos[0] === p1.pos[0]).every((p) => p.pos[1] <= p1.pos[1])).toBe(true);
    }
  });

  test("RP2040 / LQFP use datasheet recommended land patterns and CCW pin order", () => {
    const rp = resolvePackageUri("pkg:rp2040");
    const at = (id: string) => rp.pads.find((p) => p.id === id)!;
    expect(at("1").pos).toEqual([-3_437_500, 2_600_000]);
    expect(at("15").pos).toEqual([-2_600_000, -3_437_500]);
    expect(at("29").pos).toEqual([3_437_500, -2_600_000]);
    expect(at("43").pos).toEqual([2_600_000, 3_437_500]);
    expect(at("1").size).toEqual([875_000, 200_000]);
    expect(at("57").size).toEqual([3_200_000, 3_200_000]);
    const f1 = resolvePackageUri("pkg:stm32f103c8t6");
    expect(f1.pads.find((p) => p.id === "1")!.pos).toEqual([-4_250_000, 2_750_000]);
    expect(f1.pads.find((p) => p.id === "1")!.size).toEqual([1_200_000, 300_000]);
    const f4 = resolvePackageUri("pkg:stm32f405rgt6");
    expect(f4.pads.find((p) => p.id === "64")!.pos).toEqual([-3_750_000, 5_750_000]);
  });

  test("WS2812B chamfer marks the package's cut corner at pin 3 (VSS), per Worldsemi top view", () => {
    const ws = resolvePackageUri("pkg:ws2812b_5050");
    const diag = ws.silk.filter((s) => s.kind === "line" && s.a[0] !== s.b[0] && s.a[1] !== s.b[1]);
    expect(diag.length).toBe(1);
    const vss = ws.pads.find((p) => p.id === ws.pin_aliases.VSS[0])!;
    expect(vss.pos[0]).toBeGreaterThan(0);
    expect(vss.pos[1]).toBeLessThan(0);
    const d = diag[0] as { a: [number, number]; b: [number, number] };
    for (const pt of [d.a, d.b]) {
      expect(Math.sign(pt[0])).toBe(Math.sign(vss.pos[0]));
      expect(Math.sign(pt[1])).toBe(Math.sign(vss.pos[1]));
    }
    expect(parseAliases("1:GND 2:VDD/3V3 5:GND")).toEqual({ GND: ["1", "5"], VDD: ["2"], "3V3": ["2"] });
    expect(() => parseAliases("GND")).toThrow();
  });
});

describe("Round 1 adversarial hardening fixes (D1)", () => {
  test("CP2102N-A02-GQFN24R maps pin 15 to SUSPEND and pin 17 to SUSPENDB per Silicon Labs datasheet", () => {
    const cp = resolvePackageUri("pkg:cp2102n");
    expect(cp.pin_aliases.SUSPEND).toEqual(["15"]);
    expect(cp.pin_aliases.SUSPENDB).toEqual(["17"]);
  });

  test("bundled ATmega328P DIP-28 symbol does not carry mismatched TQFP-32 LCSC C14877", () => {
    const dip = resolveKicadSymUri("kicad_sym:ATmega328P");
    expect(dip.footprint_name).toContain("DIP-28");
    expect(dip.mpn).toBe("ATMEGA328P-PU");
    expect(dip.lcsc).toBeNull();
    expect(dip.lcsc).not.toBe("C14877");
  });

  test("every basic:ic:* entry resolves with an accurate non-null voltage_rating_mv", () => {
    const icEntries = BASIC_PARTS_TABLE.filter((e) => e.kind === "ic");
    expect(icEntries.length).toBeGreaterThanOrEqual(8);
    for (const entry of icEntries) {
      const spec = resolveBasicPart(`basic:ic:${entry.val}`);
      expect(spec.voltage_rating_mv).not.toBeNull();
      expect(spec.voltage_rating_mv!).toBeGreaterThan(0);
    }
    expect(resolveBasicPart("basic:ic:xc6206-3.3").voltage_rating_mv).toBe(6_000);
    expect(resolveBasicPart("basic:ic:me6211-3.3").voltage_rating_mv).toBe(6_000);
    expect(resolveBasicPart("basic:ic:ams1117-3.3").voltage_rating_mv).toBe(15_000);
    expect(resolveBasicPart("basic:ic:ams1117-5.0").voltage_rating_mv).toBe(15_000);
    expect(resolveBasicPart("basic:ic:ch340c").voltage_rating_mv).toBe(5_500);
    expect(resolveBasicPart("basic:ic:usblc6").voltage_rating_mv).toBe(5_500);
    expect(resolveBasicPart("basic:ic:lm358").voltage_rating_mv).toBe(32_000);
    expect(resolveBasicPart("basic:ic:ne555").voltage_rating_mv).toBe(16_000);
  });

  test("EasyEDA rejects bottom-layer SMD pads (layerId=2) explicitly instead of flattening to top copper", () => {
    const bottomSmd = {
      dataStr: {
        head: { x: 4000, y: 3000, c_para: { package: "BOT_TEST" } },
        shape: [
          "PAD~RECT~4000~3000~4~2~1~~1~0~~0~gge1~0~~Y~0",
          "PAD~RECT~4010~3000~4~2~2~~2~0~~0~gge2~0~~Y~0",
        ],
      },
    };
    expect(() => parseEasyEdaFootprint(bottomSmd)).toThrow(/bottom-layer SMD|layerId="2"/i);
  });

  test("EasyEDA preserves explicit POLYGON pad w/h and falls back to bbox only when missing", () => {
    const polyExplicit = {
      dataStr: {
        head: { x: 4000, y: 3000, c_para: { package: "POLY_TEST" } },
        shape: [
          // Explicit w=10, h=4 (2.54mm x 1.016mm) despite wider polygon points
          "PAD~POLYGON~4000~3000~10~4~1~~1~0~3990 2990 4010 2990 4010 3010 3990 3010~0~gge1~0~~Y~0",
          // Missing w=0, h=0 -> computed from polygon points (6x8 units = 1.524mm x 2.032mm)
          "PAD~POLYGON~4010~3000~0~0~1~~2~0~4007 2996 4013 2996 4013 3004 4007 3004~0~gge2~0~~Y~0",
        ],
      },
    };
    const spec = parseEasyEdaFootprint(polyExplicit);
    validateComponentSpec(spec);
    const p1 = spec.pads.find((p) => p.id === "1")!;
    const p2 = spec.pads.find((p) => p.id === "2")!;
    expect(p1.size).toEqual([10 * EASYEDA_UNIT_NM, 4 * EASYEDA_UNIT_NM]);
    expect(p2.size).toEqual([6 * EASYEDA_UNIT_NM, 8 * EASYEDA_UNIT_NM]);
  });

  test("EasyEDA computes diagonal slot angle atan2(dy, dx) into rot_mdeg instead of snapping to 0", () => {
    const diagSlot = {
      dataStr: {
        head: { x: 4000, y: 3000, c_para: { package: "DIAG_SLOT" } },
        shape: [
          // +45 deg CCW in Y-up: EasyEDA (4000, 3000) -> (4004, 2996) has dx=+4, dy_yup=+4
          "PAD~OVAL~4002~2998~10~4~11~~S1~1~~0~gge1~0~4000 3000 4004 2996~Y~0",
          // -45 deg CCW (315 deg) in Y-up: EasyEDA (4000, 3000) -> (4004, 3004) has dx=+4, dy_yup=-4
          "PAD~OVAL~4002~3002~10~4~11~~S2~1~~0~gge2~0~4000 3000 4004 3004~Y~0",
        ],
      },
    };
    const spec = parseEasyEdaFootprint(diagSlot);
    validateComponentSpec(spec);
    const s1 = spec.pads.find((p) => p.id === "S1")!;
    const s2 = spec.pads.find((p) => p.id === "S2")!;
    expect(s1.rot_mdeg).toBe(45_000);
    expect(s2.rot_mdeg).toBe(315_000);
    expect(s1.slot_nm![0]).toBeGreaterThan(s1.slot_nm![1]);
  });
});

describe("Round 2 adversarial hardening fixes (R2-D3 - parts)", () => {
  test("R2-D3: EasyEDA unwrapDataStr rejects null, arrays, and malformed dataStr JSON with clean Error (no TypeError/SyntaxError)", () => {
    const assertCleanError = (fn: () => unknown) => {
      let caught: unknown = null;
      try {
        fn();
      } catch (e) {
        caught = e;
      }
      expect(caught).toBeInstanceOf(Error);
      expect(caught).not.toBeInstanceOf(TypeError);
      expect(caught).not.toBeInstanceOf(SyntaxError);
    };

    assertCleanError(() => parseEasyEdaFootprint(null as unknown as string));
    assertCleanError(() => parseEasyEdaFootprint("null"));
    assertCleanError(() => parseEasyEdaFootprint([] as unknown as string));
    assertCleanError(() => parseEasyEdaFootprint("{broken"));
    assertCleanError(() => parseEasyEdaFootprint({ dataStr: "{broken" }));
    assertCleanError(() => parseEasyEdaFootprint({ dataStr: "null" }));
  });
});

describe("Round 4 adversarial hardening fixes (R4-D - parts)", () => {
  test("R4-B P0 #5: pkg:to92 passes jlcpcb_2l pad clearance (>=0.15mm), mask bridge (>=0.10mm), and annular ring (>=0.15mm)", () => {
    for (const uri of ["pkg:to92", "pkg:to92:wide"]) {
      const spec = resolvePackageUri(uri);
      validateComponentSpec(spec);
      expect(spec.pads.length).toBe(3);
      for (const p of spec.pads) {
        const od = Math.min(p.size[0], p.size[1]);
        const annular = (od - p.drill_nm) / 2;
        expect(annular).toBeGreaterThanOrEqual(150_000);
      }
      for (let i = 0; i < spec.pads.length; i++) {
        for (let j = i + 1; j < spec.pads.length; j++) {
          const a = spec.pads[i]!;
          const b = spec.pads[j]!;
          const d = Math.hypot(b.pos[0] - a.pos[0], b.pos[1] - a.pos[1]);
          const ra = Math.max(a.size[0], a.size[1]) / 2;
          const rb = Math.max(b.size[0], b.size[1]) / 2;
          const cuGap = d - ra - rb;
          const maskBridge = cuGap - 2 * 50_000;
          expect(cuGap).toBeGreaterThanOrEqual(150_000);
          expect(maskBridge).toBeGreaterThanOrEqual(100_000);
        }
      }
    }
  });

  test("R4-B P0 #5: lcsc:C165948 EasyEDA 10-mil slot width resolves to exact 600_000 nm (>= 0.600 mm fab min)", () => {
    const prevOffline = process.env.TRACERA_OFFLINE;
    process.env.TRACERA_OFFLINE = "1";
    try {
      const usbc = resolvePartUri("lcsc:C165948");
      const slots = usbc.pads.filter((p) => p.slot_nm !== null);
      expect(slots.length).toBe(4);
      for (const s of slots) {
        const minW = Math.min(s.slot_nm![0], s.slot_nm![1]);
        expect(minW).toBe(600_000);
        expect(s.drill_nm).toBe(600_000);
      }
    } finally {
      if (prevOffline === undefined) delete process.env.TRACERA_OFFLINE;
      else process.env.TRACERA_OFFLINE = prevOffline;
    }
  });

  test("R4-B P1 #6: all 38 pkg: footprints + variants keep silkscreen >= 0.15mm (>= 0.20mm on fixed 8) from pad solder mask", () => {
    const MASK_EXP = 50_000;
    const distPtToPadMask = (px: number, py: number, p: ReturnType<typeof resolvePackageUri>["pads"][number]): number => {
      const hw = p.size[0] / 2 + MASK_EXP;
      const hh = p.size[1] / 2 + MASK_EXP;
      const cr =
        p.shape === "circle" || p.shape === "obround"
          ? Math.min(hw, hh)
          : p.shape === "rounded_rect"
            ? Math.min(p.radius_nm + MASK_EXP, Math.min(hw, hh))
            : 0;
      const ihw = Math.max(0, hw - cr);
      const ihh = Math.max(0, hh - cr);
      const dx = Math.max(Math.abs(px - p.pos[0]) - ihw, 0);
      const dy = Math.max(Math.abs(py - p.pos[1]) - ihh, 0);
      return Math.max(0, Math.hypot(dx, dy) - cr);
    };
    const distSegToPadMask = (
      ax: number, ay: number, bx: number, by: number,
      p: ReturnType<typeof resolvePackageUri>["pads"][number],
    ): number => {
      let best = Infinity;
      const steps = 64;
      for (let k = 0; k <= steps; k++) {
        const t = k / steps;
        const d = distPtToPadMask(ax + (bx - ax) * t, ay + (by - ay) * t, p);
        if (d < best) best = d;
      }
      return best;
    };

    const fixed8 = new Set([
      "pkg:ch340n",
      "pkg:sn65hvd230",
      "pkg:ina219",
      "pkg:sot89",
      "pkg:dip",
      "pkg:dip:8",
      "pkg:dip:16",
      "pkg:dip:28",
      "pkg:dip:40",
      "pkg:electrolytic_radial",
      "pkg:electrolytic_radial:5x11",
      "pkg:rj45",
      "pkg:barrel_jack",
      "pkg:to92",
      "pkg:to92:wide",
    ]);

    const allUris = [
      ...EXTENDED_PACKAGE_NAMES.map((n) => `pkg:${n}`),
      "pkg:to92:wide",
      "pkg:dip:8",
      "pkg:dip:16",
      "pkg:dip:28",
      "pkg:dip:40",
      "pkg:electrolytic_radial:5x11",
      "pkg:electrolytic_radial:6.3x11",
      "pkg:electrolytic_radial:8x11.5",
      "pkg:electrolytic_radial:10x16",
    ];

    for (const uri of allUris) {
      const spec = resolvePackageUri(uri);
      const minReq = fixed8.has(uri) ? 200_000 : 150_000;
      for (const s of spec.silk) {
        for (const p of spec.pads) {
          if (p.hole_type === "npth") continue;
          const hw = p.size[0] / 2 + MASK_EXP;
          const hh = p.size[1] / 2 + MASK_EXP;
          const rx0 = p.pos[0] - hw;
          const ry0 = p.pos[1] - hh;
          const rx1 = p.pos[0] + hw;
          const ry1 = p.pos[1] + hh;
          let gap: number;
          if (s.kind === "line") {
            gap = distSegToPadMask(s.a[0], s.a[1], s.b[0], s.b[1], p) - s.width_nm / 2;
          } else if (s.filled) {
            gap = distPtToPadMask(s.center[0], s.center[1], p) - s.radius_nm;
          } else {
            // Hollow ring: pad can lie strictly inside or strictly outside the ring
            const rInner = Math.max(0, s.radius_nm - s.width_nm / 2);
            const rOuter = s.radius_nm + s.width_nm / 2;
            const farX = Math.max(Math.abs(rx0 - s.center[0]), Math.abs(rx1 - s.center[0]));
            const farY = Math.max(Math.abs(ry0 - s.center[1]), Math.abs(ry1 - s.center[1]));
            const dFar = Math.hypot(farX, farY);
            const dNear = distPtToPadMask(s.center[0], s.center[1], p);
            gap = dFar < rInner ? rInner - dFar : dNear > rOuter ? dNear - rOuter : 0;
          }
          expect(gap).toBeGreaterThanOrEqual(minReq - 1_000);
        }
      }
    }
  });
});

describe("Hostile review hardening fixes (USB-C C165948 & USBLC6 C7519)", () => {
  test("basic:conn:usbc:16p and lcsc:C165948 match KiCad USB_C_Receptacle_HRO_TYPE-C-31-M-12 geometry", () => {
    const prevOffline = process.env.TRACERA_OFFLINE;
    process.env.TRACERA_OFFLINE = "1";
    try {
      for (const uri of ["basic:conn:usbc:16p", "lcsc:C165948"]) {
        const spec = resolvePartUri(uri);
        validateComponentSpec(spec);
        const pad = (id: string) => spec.pads.find((p) => p.id === id)!;
        const padY = pad("A6").pos[1];
        // A8 (SBU1) at +1.25 mm, B5 (CC2) at +1.75 mm (tolerance 15 um for 4-dec EasyEDA units)
        expect(Math.abs(pad("A8").pos[0] - 1_250_000)).toBeLessThanOrEqual(15_000);
        expect(Math.abs(pad("B5").pos[0] - 1_750_000)).toBeLessThanOrEqual(15_000);
        expect(spec.pin_aliases.SBU1).toEqual(["A8"]);
        expect(spec.pin_aliases.CC2).toEqual(["B5"]);
        // Front shield slots SH1/SH2: 5.095 mm toward mouth, 0.60 x 1.20 mm
        expect(Math.abs(padY - pad("SH1").pos[1] - 5_095_000)).toBeLessThanOrEqual(15_000);
        expect(pad("SH1").slot_nm).toEqual([600_000, 1_200_000]);
        expect(pad("SH2").slot_nm).toEqual([600_000, 1_200_000]);
        // Rear shield slots SH3/SH4: 0.915 mm toward mouth, 0.60 x 1.70 mm
        expect(Math.abs(padY - pad("SH3").pos[1] - 915_000)).toBeLessThanOrEqual(15_000);
        expect(pad("SH3").slot_nm).toEqual([600_000, 1_700_000]);
        expect(pad("SH4").slot_nm).toEqual([600_000, 1_700_000]);
        // Alignment pegs: x = +/-2.89 mm, 1.445 mm toward mouth (y = 4.855 mm), 0.65 mm drill
        const pegs = spec.pads.filter((p) => p.hole_type === "npth");
        expect(pegs.length).toBe(2);
        for (const peg of pegs) {
          expect(Math.abs(Math.abs(peg.pos[0]) - 2_890_000)).toBeLessThanOrEqual(15_000);
          expect(Math.abs(padY - peg.pos[1] - 1_445_000)).toBeLessThanOrEqual(15_000);
          expect(peg.drill_nm).toBe(650_000);
        }
        expect(spec.pin_aliases.DM).toEqual(["A7", "B7"]);
        for (const pid of ["A1B12", "B1A12", "A4B9", "B4A9"]) {
          expect(pad(pid).thermal_relief).toBe(false);
        }
        expect(spec.internal_groups).toEqual([
          ["A1B12", "B1A12"],
          ["A4B9", "B4A9"],
          ["SH1", "SH2", "SH3", "SH4"],
        ]);
      }
    } finally {
      if (prevOffline === undefined) delete process.env.TRACERA_OFFLINE;
      else process.env.TRACERA_OFFLINE = prevOffline;
    }
  });

  test("AMS1117 internal_groups and CH340C pin 7 NC align with presets.rs", () => {
    for (const uri of ["basic:ic:ams1117-3.3", "basic:ic:ams1117-5.0"]) {
      const ldo = resolvePartUri(uri);
      validateComponentSpec(ldo);
      expect(ldo.internal_groups).toEqual([["2", "4"]]);
    }
    const ch = resolvePartUri("basic:ic:ch340c");
    validateComponentSpec(ch);
    const p7 = ch.pads.find((p) => p.id === "7")!;
    expect(p7.pin_type).toBe("nc");
  });

  test("USBLC6-2SC6 exposes IO1=[1,6], IO2=[3,4], and internal_groups across basic:, pkg:, and lcsc:", () => {
    const prevOffline = process.env.TRACERA_OFFLINE;
    process.env.TRACERA_OFFLINE = "1";
    try {
      for (const uri of ["basic:ic:usblc6", "pkg:usblc6_2sc6", "lcsc:C7519"]) {
        const spec = resolvePartUri(uri);
        validateComponentSpec(spec);
        expect([...spec.pin_aliases.IO1].sort()).toEqual(["1", "6"]);
        expect([...spec.pin_aliases.IO2].sort()).toEqual(["3", "4"]);
        expect(spec.pin_aliases.GND).toEqual(["2"]);
        expect(spec.pin_aliases.VBUS).toEqual(["5"]);
        expect(spec.pin_aliases.IO3).toBeUndefined();
        expect(spec.pin_aliases.IO4).toBeUndefined();
        expect(spec.internal_groups).toEqual([
          ["1", "6"],
          ["3", "4"],
        ]);
      }
    } finally {
      if (prevOffline === undefined) delete process.env.TRACERA_OFFLINE;
      else process.env.TRACERA_OFFLINE = prevOffline;
    }
  });
});
