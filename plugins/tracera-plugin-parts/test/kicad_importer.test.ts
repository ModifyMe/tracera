import { afterEach, describe, expect, test } from "bun:test";
import { mkdirSync, mkdtempSync, readFileSync, rmSync, symlinkSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";

import {
  assertOfficialGitLabUrl,
  buildGitLabModUrl,
  buildGitLabSymDirUrl,
  buildGitLabSymUrl,
  fetchKicadTarget,
  parseKicadSpecArg,
} from "../scripts/fetch-kicad.ts";
import {
  listBundledKicadMods,
  parseKicadMod,
  resolveKicadModUri,
} from "../src/kicad_mod.ts";
import {
  expandKicadPinNumbers,
  listBundledKicadSymbols,
  mergeSymbolOntoFootprint,
  parseKicadSymLib,
  resolveKicadUri,
} from "../src/kicad_sym.ts";
import { PLUGIN_ROOT, resolvePartUri } from "../src/resolver.ts";
import { validateComponentSpec } from "../src/types.ts";

const tempDirs: string[] = [];
const savedEnv: Record<string, string | undefined> = {};

function makeTempDir(prefix: string): string {
  const d = mkdtempSync(join(tmpdir(), prefix));
  tempDirs.push(d);
  return d;
}

function setEnv(k: string, v: string | undefined): void {
  if (!(k in savedEnv)) savedEnv[k] = process.env[k];
  if (v === undefined) delete process.env[k];
  else process.env[k] = v;
}

afterEach(() => {
  for (const [k, v] of Object.entries(savedEnv)) {
    if (v === undefined) delete process.env[k];
    else process.env[k] = v;
  }
  for (const k of Object.keys(savedEnv)) delete savedEnv[k];
  while (tempDirs.length > 0) {
    const d = tempDirs.pop()!;
    rmSync(d, { recursive: true, force: true });
  }
});

describe("Universal .kicad_mod parser & bundled MCU fixtures", () => {
  test("parses KiCad 8 .kicad_mod with BOM, CR comments, Y-flip, CCW rotation, oval slot, fp_arc, custom pad, and paste-only EPAD windows", () => {
    const src =
      "\uFEFF; BOM + CR comment \"unterminated\r" +
      `(footprint "Custom_MCU_QFN"
        (version 20240108)
        (layer "F.Cu")
        (attr smd)
        (property "Value" "MY_MCU" (at 0 4 0) (layer "F.Fab"))
        (fp_rect (start -3 -3) (end 3 3) (stroke (width 0.1) (type solid)) (fill none) (layer "F.Fab"))
        (fp_rect (start -4 -4) (end 4 4) (stroke (width 0.05) (type solid)) (fill none) (layer "F.CrtYd"))
        (fp_arc (start -2 -3.2) (mid 0 -3.6) (end 2 -3.2) (stroke (width 0.15) (type solid)) (layer "F.SilkS"))
        (pad "1" smd roundrect (at -3.0 -0.25 0) (size 0.8 0.25) (layers "F.Cu" "F.Paste" "F.Mask") (roundrect_rratio 0.25))
        (pad "2" smd custom (at -3.0 0.25 30) (size 0.5 0.25) (layers "F.Cu" "F.Paste" "F.Mask")
          (primitives (gr_rect (start -0.4 -0.15) (end 0.4 0.15) (width 0.01))))
        (pad "SH" thru_hole oval (at 3.0 1.5 90) (size 1.2 2.4) (drill oval 0.6 1.8) (layers "*.Cu" "*.Mask"))
        (pad "" np_thru_hole circle (at 3.0 -1.5) (size 0.8 0.8) (drill 0.8) (layers "*.Cu" "*.Mask"))
        (pad "EP" smd rect (at 0 0) (size 3.0 3.0) (layers "F.Cu" "F.Mask"))
        (pad "" smd rect (at -0.7 -0.7) (size 1.0 1.0) (layers "F.Paste"))
        (pad "" smd rect (at 0.7 -0.7) (size 1.0 1.0) (layers "F.Paste"))
        (pad "" smd rect (at -0.7 0.7) (size 1.0 1.0) (layers "F.Paste"))
        (pad "" smd rect (at 0.7 0.7) (size 1.0 1.0) (layers "F.Paste"))
        (pad "" smd rect (at 0 0) (size 1.0 1.0) (layers "F.Mask"))
      )`;
    const spec = parseKicadMod(src);
    validateComponentSpec(spec);

    // 5 real pads only (4 paste-only + 1 mask-only pads must NOT become MP1..MP5!)
    expect(spec.pads.length).toBe(5);
    expect(spec.pads.some((p) => p.id.startsWith("MP"))).toBe(false);

    const p1 = spec.pads.find((p) => p.id === "1")!;
    expect(p1.pos).toEqual([-3_000_000, 250_000]); // KiCad y=-0.25 -> Tracera y=+0.25
    expect(p1.fine_pitch).toBe(true);
    expect(p1.shape).toBe("rounded_rect");

    const p2 = spec.pads.find((p) => p.id === "2")!;
    expect(p2.rot_mdeg).toBe(30_000);
    expect(p2.size).toEqual([800_000, 300_000]); // expanded from custom primitives

    const sh = spec.pads.find((p) => p.id === "SH")!;
    expect(sh.hole_type).toBe("pth");
    expect(sh.slot_nm).toEqual([600_000, 1_800_000]);
    expect(sh.rot_mdeg).toBe(90_000);

    const np1 = spec.pads.find((p) => p.id === "NP1")!;
    expect(np1.hole_type).toBe("npth");
    expect(spec.nc_pads).toContain("NP1");

    const ep = spec.pads.find((p) => p.id === "EP")!;
    expect(ep.paste_apertures.length).toBe(4);
    expect(spec.silk.length).toBe(10); // 10-segment sampled fp_arc
  });

  test("rejects bottom-only SMD pads cleanly", () => {
    const src = `(footprint "BottomOnly" (attr smd)
      (pad "1" smd rect (at 0 0) (size 1 1) (layers "B.Cu" "B.Mask")))`;
    expect(() => parseKicadMod(src)).toThrow(/bottom-only SMD/i);
  });

  test("resolves all bundled offline .kicad_mod & kicad: MCU fixtures", () => {
    setEnv("TRACERA_NO_SYSTEM_KICAD", "1");
    setEnv("TRACERA_OFFLINE", "1");

    const mods = listBundledKicadMods();
    expect(mods).toContain("RF_Module:ESP32-C3-WROOM-02");
    expect(mods).toContain("Package_DFN_QFN:QFN-56-1EP_7x7mm_P0.4mm_EP3.2x3.2mm");
    expect(mods).toContain("Package_QFP:LQFP-48_7x7mm_P0.5mm");

    const syms = listBundledKicadSymbols();
    expect(syms).toContain("RF_Module:ESP32-C3-WROOM-02");
    expect(syms).toContain("MCU_RaspberryPi_and_Boards:RP2040");
    expect(syms).toContain("MCU_ST_STM32F1:STM32F103C8Tx");

    // 1. ESP32-C3-WROOM-02 via kicad: (RF_Module keepout -> allow_edge_overhang=true, 19 pads, 9 EPAD paste windows)
    const esp = resolvePartUri("kicad:RF_Module:ESP32-C3-WROOM-02");
    validateComponentSpec(esp);
    expect(esp.pads.length).toBe(19);
    expect(esp.allow_edge_overhang).toBe(true);
    expect(esp.lcsc).toBe("C2934560");
    expect(esp.pin_aliases["3V3"]).toEqual(["1"]);
    expect(esp.pin_aliases["EN"]).toEqual(["2"]);
    expect(esp.pin_aliases["GND"]).toEqual(["9", "19"]);
    expect(esp.pads.find((p) => p.id === "1")!.pin_type).toBe("pwr_in");
    expect(esp.pads.find((p) => p.id === "2")!.pin_type).toBe("in");
    expect(esp.pads.find((p) => p.id === "19")!.paste_apertures.length).toBe(9);

    // 2. RP2040 via kicad: (57 pads, 4 EPAD paste windows, power_out VREG_VOUT)
    const rp = resolvePartUri("kicad:MCU_RaspberryPi_and_Boards:RP2040");
    validateComponentSpec(rp);
    expect(rp.pads.length).toBe(57);
    expect(rp.allow_edge_overhang).toBe(false);
    expect(rp.pin_aliases["USB_DP"]).toEqual(["47"]);
    expect(rp.pin_aliases["IOVDD"]).toEqual(["1", "10", "22", "33", "42", "49"]);
    expect(rp.pads.find((p) => p.id === "45")!.pin_type).toBe("pwr_out");
    expect(rp.pads.find((p) => p.id === "57")!.paste_apertures.length).toBe(4);

    // 3. STM32F103C8Tx via kicad: (48 LQFP pads)
    const stm = resolvePartUri("kicad:MCU_ST_STM32F1:STM32F103C8Tx");
    validateComponentSpec(stm);
    expect(stm.pads.length).toBe(48);
    expect(stm.pin_aliases["NRST"]).toEqual(["7"]);
    expect(stm.pin_aliases["BOOT0"]).toEqual(["44"]);
    expect(stm.pin_aliases["VDD"]).toEqual(["24", "36", "48"]);

    // 4. Direct kicad_mod: with and without library prefix
    const rawMod = resolveKicadModUri("kicad_mod:RF_Module:ESP32-C3-WROOM-02");
    expect(rawMod.pads.length).toBe(19);
    const bareMod = resolveKicadModUri("kicad_mod:LQFP-48_7x7mm_P0.5mm");
    expect(bareMod.pads.length).toBe(48);
  });

  test("pairs inline params.src (.kicad_sym) + params.mod_src (.kicad_mod), expands duplicate pads, and blocks alias hijack", () => {
    const symSrc = `(kicad_symbol_lib (version 20231120)
      (symbol "CustomChip"
        (property "Value" "CUSTOM_MCU" (at 0 0 0))
        (property "Footprint" "Custom:CustomChip" (at 0 0 0))
        (symbol "CustomChip_1_1"
          (pin power_in line (at 0 0 0) (length 2.54) (name "3V3" (effects)) (number "1" (effects)))
          (pin input line (at 0 0 0) (length 2.54) (name "~{RST}" (effects)) (number "2" (effects)))
          (pin bidirectional line (at 0 0 0) (length 2.54) (name "1" (effects)) (number "3" (effects)))
          (pin no_connect line (at 0 0 0) (length 2.54) (name "NC" (effects)) (number "4" (effects)))
          (pin power_in line (at 0 0 0) (length 2.54) (name "GND" (effects)) (number "5" (effects)))
        )
      )
    )`;
    const modSrc = `(footprint "CustomChip" (attr smd)
      (pad "1" smd rect (at -2 1) (size 0.8 0.4) (layers "F.Cu" "F.Paste" "F.Mask"))
      (pad "2" smd rect (at -2 0) (size 0.8 0.4) (layers "F.Cu" "F.Paste" "F.Mask"))
      (pad "3" smd rect (at -2 -1) (size 0.8 0.4) (layers "F.Cu" "F.Paste" "F.Mask"))
      (pad "4" smd rect (at 2 -1) (size 0.8 0.4) (layers "F.Cu" "F.Paste" "F.Mask"))
      (pad "5" smd rect (at 0 0) (size 1.0 1.0) (layers "F.Cu" "F.Paste" "F.Mask"))
      (pad "5" smd rect (at 2 1) (size 0.8 0.4) (layers "F.Cu" "F.Paste" "F.Mask"))
    )`;

    const spec = resolvePartUri("kicad:Custom:CustomChip", { src: symSrc, mod_src: modSrc });
    validateComponentSpec(spec);
    expect(spec.pads.length).toBe(6);
    expect(spec.pin_aliases["3V3"]).toEqual(["1"]);
    expect(spec.pin_aliases["RST#"]).toEqual(["2"]);
    // Pin 3 named "1" must NOT create alias "1" -> ["3"] (would hijack pad "1"!)
    expect(spec.pin_aliases["1"]).toBeUndefined();
    expect(spec.nc_pads).toContain("4");
    // Pin 5 had 2 physical pads ("5" and "5_2") -> GND binds BOTH!
    expect(spec.pin_aliases["GND"]).toEqual(["5", "5_2"]);
    expect(spec.pads.find((p) => p.id === "5")!.pin_type).toBe("pwr_in");
    expect(spec.pads.find((p) => p.id === "5_2")!.pin_type).toBe("pwr_in");
  });

  test("fails closed when symbol pins do not exist on loaded .kicad_mod", () => {
    const symMap = parseKicadSymLib(`(kicad_symbol_lib (version 20231120)
      (symbol "TooManyPins"
        (property "Footprint" "X:Y" (at 0 0 0))
        (symbol "TooManyPins_1_1"
          (pin passive line (at 0 0 0) (length 2.54) (name "A" (effects)) (number "1" (effects)))
          (pin passive line (at 0 0 0) (length 2.54) (name "B" (effects)) (number "99" (effects)))
        )
      )
    )`);
    const fp = parseKicadMod(`(footprint "TwoPad" (attr smd)
      (pad "1" smd rect (at -1 0) (size 0.8 0.8) (layers "F.Cu" "F.Mask"))
      (pad "2" smd rect (at 1 0) (size 0.8 0.8) (layers "F.Cu" "F.Mask"))
    )`);
    expect(() => mergeSymbolOntoFootprint(symMap.get("TooManyPins")!, fp)).toThrow(/99/);
  });

  test("loads from TRACERA_KICAD_FP_DIR + TRACERA_KICAD_SYM_DIR and blocks traversal + symlink escapes", () => {
    const root = makeTempDir("tracera-kicad-local-");
    const outside = makeTempDir("tracera-kicad-outside-");
    const fpDir = join(root, "fps");
    const symDir = join(root, "syms");
    mkdirSync(join(fpDir, "Vendor_MCU.pretty"), { recursive: true });
    mkdirSync(symDir, { recursive: true });

    const modContent = `(footprint "MyESP32" (attr smd)
      (pad "1" smd rect (at -2 0) (size 1 0.5) (layers "F.Cu" "F.Paste" "F.Mask"))
      (pad "2" smd rect (at 2 0) (size 1 0.5) (layers "F.Cu" "F.Paste" "F.Mask"))
    )`;
    const symContent = `(kicad_symbol_lib (version 20231120)
      (symbol "MyESP32"
        (property "Value" "MyESP32" (at 0 0 0))
        (property "Footprint" "Vendor_MCU:MyESP32" (at 0 0 0))
        (symbol "MyESP32_1_1"
          (pin power_in line (at 0 0 0) (length 2.54) (name "VDD" (effects)) (number "1" (effects)))
          (pin power_in line (at 0 0 0) (length 2.54) (name "GND" (effects)) (number "2" (effects)))
        )
      )
    )`;
    writeFileSync(join(fpDir, "Vendor_MCU.pretty", "MyESP32.kicad_mod"), modContent, "utf8");
    writeFileSync(join(symDir, "Vendor_MCU.kicad_sym"), symContent, "utf8");

    // Outside file symlinked inside fpDir MUST be rejected!
    writeFileSync(join(outside, "Escape.kicad_mod"), modContent, "utf8");
    symlinkSync(
      join(outside, "Escape.kicad_mod"),
      join(fpDir, "Vendor_MCU.pretty", "Escape.kicad_mod")
    );

    setEnv("TRACERA_NO_SYSTEM_KICAD", "1");
    setEnv("TRACERA_KICAD_FP_DIR", fpDir);
    setEnv("TRACERA_KICAD_SYM_DIR", symDir);

    const spec = resolveKicadUri("kicad:Vendor_MCU:MyESP32");
    expect(spec.pads.length).toBe(2);
    expect(spec.pin_aliases["VDD"]).toEqual(["1"]);
    expect(spec.pin_aliases["GND"]).toEqual(["2"]);

    // Symlink escape blocked
    expect(() => resolveKicadModUri("kicad_mod:Vendor_MCU:Escape")).toThrow(/not found/i);
    // Traversal blocked
    expect(() => resolveKicadModUri("kicad_mod:../outside:Escape")).toThrow(/invalid KiCad/i);
    expect(() => resolveKicadModUri("kicad_mod:Vendor_MCU:../../etc/passwd")).toThrow(/invalid KiCad/i);
    expect(() => resolveKicadUri("kicad:../bad:MyESP32")).toThrow(/invalid KiCad/i);
  });
});

describe("scripts/fetch-kicad.mjs offline-stubbed GitLab fetcher & security guards", () => {
  test("validates URLs & targets strictly and blocks TRACERA_OFFLINE=1", async () => {
    expect(parseKicadSpecArg("RF_Module:ESP32-C3-WROOM-02")).toEqual({
      kind: "kicad",
      lib: "RF_Module",
      name: "ESP32-C3-WROOM-02",
    });
    expect(parseKicadSpecArg("kicad_mod:Package_QFP:LQFP-48_7x7mm_P0.5mm")).toEqual({
      kind: "kicad_mod",
      lib: "Package_QFP",
      name: "LQFP-48_7x7mm_P0.5mm",
    });
    expect(() => parseKicadSpecArg("../evil:Foo")).toThrow(/invalid KiCad/i);
    expect(() => assertOfficialGitLabUrl("http://gitlab.com/kicad/libraries/a")).toThrow(/HTTPS/i);
    expect(() => assertOfficialGitLabUrl("https://evil.example.com/kicad/libraries/a")).toThrow(/allowlisted/i);
    expect(() => assertOfficialGitLabUrl("https://gitlab.com/other/repo/a")).toThrow(/official KiCad/i);

    setEnv("TRACERA_OFFLINE", "1");
    await expect(
      fetchKicadTarget("RF_Module:ESP32-C3-WROOM-02", { outDir: makeTempDir("off-") })
    ).rejects.toThrow(/TRACERA_OFFLINE=1/);
  });

  test("fetches symbol + footprint via stubbed fetch, caches atomically, and resolves via TRACERA_CACHE_DIR", async () => {
    setEnv("TRACERA_OFFLINE", undefined);
    setEnv("TRACERA_NO_SYSTEM_KICAD", "1");
    const cacheDir = makeTempDir("tracera-fetch-kicad-");

    const symText = readFileSync(
      join(PLUGIN_ROOT, "fixtures", "kicad_sym", "RF_Module.kicad_sym"),
      "utf8"
    ).replaceAll("ESP32-C3-WROOM-02", "ESP32-TEST-FETCH");
    const modText = readFileSync(
      join(PLUGIN_ROOT, "fixtures", "kicad_mod", "RF_Module.pretty", "ESP32-C3-WROOM-02.kicad_mod"),
      "utf8"
    ).replaceAll("ESP32-C3-WROOM-02", "ESP32-TEST-FETCH");

    const expectedSymUrl = buildGitLabSymDirUrl("RF_Module_Test", "ESP32-TEST-FETCH");
    const expectedModUrl = buildGitLabModUrl("RF_Module", "ESP32-TEST-FETCH");

    const mockFetch = (async (input: string | URL | Request) => {
      const url = String(input);
      if (url === expectedSymUrl) return new Response(symText, { status: 200 });
      if (url === expectedModUrl) return new Response(modText, { status: 200 });
      return new Response("Not Found", { status: 404 });
    }) as typeof fetch;

    const fetched = await fetchKicadTarget("RF_Module_Test:ESP32-TEST-FETCH", {
      outDir: cacheDir,
      fetchImpl: mockFetch,
    });
    expect(fetched.uri).toBe("kicad:RF_Module_Test:ESP32-TEST-FETCH");
    expect(fetched.padCount).toBe(19);
    expect(fetched.symPath).toBeTruthy();
    expect(fetched.modPath).toBeTruthy();

    // Now resolve strictly offline from TRACERA_CACHE_DIR!
    setEnv("TRACERA_OFFLINE", "1");
    setEnv("TRACERA_CACHE_DIR", cacheDir);
    const spec = resolvePartUri("kicad:RF_Module_Test:ESP32-TEST-FETCH");
    validateComponentSpec(spec);
    expect(spec.pads.length).toBe(19);
    expect(spec.pin_aliases["3V3"]).toEqual(["1"]);
    expect(spec.pads.find((p) => p.id === "19")!.paste_apertures.length).toBe(9);
  });

  test("expands KiCad 10 stacked pin numbers ([1,15,38,39] & [1-4]) and resolves cross-file .kicad_symdir (extends ...)", async () => {
    expect(expandKicadPinNumbers("[1,15,38,39]")).toEqual(["1", "15", "38", "39"]);
    expect(expandKicadPinNumbers("[1-4,8]")).toEqual(["1", "2", "3", "4", "8"]);
    expect(expandKicadPinNumbers("A1")).toEqual(["A1"]);

    setEnv("TRACERA_OFFLINE", undefined);
    setEnv("TRACERA_NO_SYSTEM_KICAD", "1");
    const cacheDir = makeTempDir("tracera-k10-ext-");

    const baseSym = `(kicad_symbol_lib (version 20251024)
      (symbol "BaseMCU"
        (property "Value" "BaseMCU" (at 0 0 0))
        (property "Footprint" "Vendor:BaseMCU" (at 0 0 0))
        (symbol "BaseMCU_1_1"
          (pin power_in line (at 0 0 0) (length 2.54) (name "GND" (effects)) (number "[1,4]" (effects)))
          (pin power_in line (at 0 0 0) (length 2.54) (name "3V3" (effects)) (number "2" (effects)))
          (pin bidirectional line (at 0 0 0) (length 2.54) (name "IO0" (effects)) (number "3" (effects)))
        )
      )
    )`;
    const childSym = `(kicad_symbol_lib (version 20251024)
      (symbol "ChildMCU"
        (extends "BaseMCU")
        (property "Value" "ChildMCU" (at 0 0 0))
      )
    )`;
    const modSrc = `(footprint "BaseMCU" (attr smd)
      (pad "1" smd rect (at -2 1) (size 1 0.5) (layers "F.Cu" "F.Paste" "F.Mask"))
      (pad "2" smd rect (at -2 -1) (size 1 0.5) (layers "F.Cu" "F.Paste" "F.Mask"))
      (pad "3" smd rect (at 2 -1) (size 1 0.5) (layers "F.Cu" "F.Paste" "F.Mask"))
      (pad "4" smd rect (at 2 1) (size 1 0.5) (layers "F.Cu" "F.Paste" "F.Mask"))
    )`;

    const mockFetch = (async (input: string | URL | Request) => {
      const url = String(input);
      if (url === buildGitLabSymDirUrl("VendorLib", "ChildMCU")) return new Response(childSym, { status: 200 });
      if (url === buildGitLabSymDirUrl("VendorLib", "BaseMCU")) return new Response(baseSym, { status: 200 });
      if (url === buildGitLabModUrl("Vendor", "BaseMCU")) return new Response(modSrc, { status: 200 });
      return new Response("Not Found", { status: 404 });
    }) as typeof fetch;

    const fetched = await fetchKicadTarget("VendorLib:ChildMCU", {
      outDir: cacheDir,
      fetchImpl: mockFetch,
    });
    expect(fetched.padCount).toBe(4);

    setEnv("TRACERA_OFFLINE", "1");
    setEnv("TRACERA_CACHE_DIR", cacheDir);
    const spec = resolvePartUri("kicad:VendorLib:ChildMCU");
    validateComponentSpec(spec);
    expect(spec.value).toBe("ChildMCU");
    expect(spec.pin_aliases["GND"]).toEqual(["1", "4"]);
    expect(spec.pin_aliases["3V3"]).toEqual(["2"]);
    expect(spec.pin_aliases["IO0"]).toEqual(["3"]);
    expect(spec.pads.find((p) => p.id === "1")!.pin_type).toBe("pwr_in");
    expect(spec.pads.find((p) => p.id === "4")!.pin_type).toBe("pwr_in");
    // Silence unused import check for buildGitLabSymUrl
    expect(buildGitLabSymUrl("VendorLib")).toContain("VendorLib.kicad_sym");
  });
});
