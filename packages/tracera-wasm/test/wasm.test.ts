import { describe, expect, test } from "bun:test";
import { spawnSync } from "node:child_process";
import { existsSync, mkdtempSync, readFileSync, rmSync, statSync } from "node:fs";
import { tmpdir } from "node:os";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { createTraceraWasm, loadTraceraWasm } from "../src/index.ts";
import { loadTraceraWasm as loadTraceraWasmMjs } from "../src/index.mjs";

const HERE = dirname(fileURLToPath(import.meta.url));
const CANDIDATE_WASM_PATHS = [
  resolve(HERE, "..", "dist", "tracera_wasm.wasm"),
  resolve(HERE, "..", "..", "..", "target", "wasm32-unknown-unknown", "release", "tracera_wasm.wasm"),
];
const REAL_WASM_PATH = CANDIDATE_WASM_PATHS.find((p) => existsSync(p));

const SIMPLE_TRC = `
board(25, 20) | corner_radius(1.5) | teardrops()
J1 = header(1, 3) | pins(1="3V3", 2="GND", 3="SIG") | dnp() | edge("west", inset=3.0)
R1 = res("0603", "10k") | lcsc("C25804") | near(J1.SIG, gap=1.5, side="east")
C1 = cap("0603", "100nF") | lcsc("C14663") | near(J1["3V3"], gap=1.5, side="east")
net("3V3", [J1["3V3"], C1.1]) | class(current=1.0) | power_source()
net("SIG", [J1.SIG, R1.1])
net("GND", [J1.GND, C1.2, R1.2])
pour("GND", layer="bottom")
legalize()
autoroute()
`;

// Minimal valid WebAssembly binary (0x00 0x61 0x73 0x6d v1) exporting:
//   - memory (1 page)
//   - tracera_alloc(len: i32) -> i32  (returns 1024)
//   - tracera_free(ptr: i32, len: i32) -> ()
//   - tracera_eval_json(ptr: i32, len: i32) -> i64 (returns packed (256 << 32) | 31 pointing to JSON)
//   - tracera_lint_kicad_json(p1, l1, p2, l2) -> i64 (same JSON)
//   - tracera_render_png(ptr, len, view) -> i64 (returns 0 on view==99 else packed PNG magic)
//   - tracera_render_svg(ptr, len) -> i64 (returns packed "<svg></svg>")
//   - tracera_export_gerber_zip(ptr, len) -> i64 (returns packed "PK\x03\x04")
//   - tracera_export_kicad_pcb(ptr, len) -> i64 (returns packed "(kicad_pcb)")
//   - tracera_last_error() -> i64 (returns packed "bad input")
function buildSyntheticWasmModule(): Uint8Array {
  const enc = new TextEncoder();
  const uleb = (n: number): number[] => {
    const out: number[] = [];
    let v = n >>> 0;
    do {
      let b = v & 0x7f;
      v >>>= 7;
      if (v !== 0) b |= 0x80;
      out.push(b);
    } while (v !== 0);
    return out;
  };
  const sleb64 = (n: bigint): number[] => {
    const out: number[] = [];
    let v = n;
    while (true) {
      const byte = Number(v & 0x7fn);
      v >>= 7n;
      const done = (v === 0n && (byte & 0x40) === 0) || (v === -1n && (byte & 0x40) !== 0);
      out.push(done ? byte : byte | 0x80);
      if (done) break;
    }
    return out;
  };
  const strBytes = (s: string): number[] => {
    const b = Array.from(enc.encode(s));
    return [...uleb(b.length), ...b];
  };
  const section = (id: number, body: number[]): number[] => [id, ...uleb(body.length), ...body];

  // Static payloads in linear memory data segment at fixed offsets
  const jsonPayload = enc.encode('{"status":"ok","clean":true,"summary":"OK","part_count":0,"net_count":0,"vias":0,"erc_count":0,"drc_count":0,"unrouted_count":0,"lint_count":0,"erc":[],"drc":[],"lint":[],"airwires":[],"parts":[],"nets":[]}');
  const pngPayload = new Uint8Array([0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a]);
  const svgPayload = enc.encode("<svg></svg>");
  const zipPayload = new Uint8Array([0x50, 0x4b, 0x03, 0x04]);
  const kicadPayload = enc.encode("(kicad_pcb (version 20240108))");
  const errPayload = enc.encode("synthetic error");

  const OFF_JSON = 256;
  const OFF_PNG = 512;
  const OFF_SVG = 544;
  const OFF_ZIP = 576;
  const OFF_KICAD = 608;
  const OFF_ERR = 672;

  const packConst = (off: number, len: number): bigint =>
    (BigInt(off) << 32n) | BigInt(len);

  // Types:
  // 0: (i32) -> i32              [alloc]
  // 1: (i32, i32) -> ()          [free]
  // 2: (i32, i32) -> i64         [eval, svg, zip, kicad]
  // 3: (i32, i32, i32, i32) -> i64 [lint_kicad]
  // 4: (i32, i32, i32) -> i64    [render_png]
  // 5: () -> i64                 [last_error]
  const typeSec = section(1, [
    6,
    0x60, 1, 0x7f, 1, 0x7f,
    0x60, 2, 0x7f, 0x7f, 0,
    0x60, 2, 0x7f, 0x7f, 1, 0x7e,
    0x60, 4, 0x7f, 0x7f, 0x7f, 0x7f, 1, 0x7e,
    0x60, 3, 0x7f, 0x7f, 0x7f, 1, 0x7e,
    0x60, 0, 1, 0x7e,
  ]);

  // Functions (9 funcs)
  const funcSec = section(3, [9, 0, 1, 2, 3, 4, 2, 2, 2, 5]);

  // Memory: 1 page
  const memSec = section(5, [1, 0x00, 1]);

  // Exports
  const expEntries: Array<[string, number, number]> = [
    ["memory", 2, 0],
    ["tracera_alloc", 0, 0],
    ["tracera_free", 0, 1],
    ["tracera_eval_json", 0, 2],
    ["tracera_lint_kicad_json", 0, 3],
    ["tracera_render_png", 0, 4],
    ["tracera_render_svg", 0, 5],
    ["tracera_export_gerber_zip", 0, 6],
    ["tracera_export_kicad_pcb", 0, 7],
    ["tracera_last_error", 0, 8],
  ];
  const expBody: number[] = [...uleb(expEntries.length)];
  for (const [name, kind, idx] of expEntries) {
    expBody.push(...strBytes(name), kind, ...uleb(idx));
  }
  const exportSec = section(7, expBody);

  const fnBody = (instrs: number[]): number[] => {
    const b = [0, ...instrs, 0x0b]; // 0 locals + instrs + end
    return [...uleb(b.length), ...b];
  };
  const retI64 = (v: bigint): number[] => fnBody([0x42, ...sleb64(v)]);

  // render_png returns 0 if len == 0 else packed PNG magic
  const renderPngBody = fnBody([
    0x20, 1, // local.get 1 (len)
    0x45, // i32.eqz
    0x04, 0x7e, // if (result i64)
    0x42, 0x00, // i64.const 0
    0x05, // else
    0x42, ...sleb64(packConst(OFF_PNG, pngPayload.length)),
    0x0b, // end
  ]);

  const codeSec = section(10, [
    9,
    ...fnBody([0x41, ...uleb(1024)]), // alloc -> 1024
    ...fnBody([]), // free -> noop
    ...retI64(packConst(OFF_JSON, jsonPayload.length)),
    ...retI64(packConst(OFF_JSON, jsonPayload.length)),
    ...renderPngBody,
    ...retI64(packConst(OFF_SVG, svgPayload.length)),
    ...retI64(packConst(OFF_ZIP, zipPayload.length)),
    ...retI64(packConst(OFF_KICAD, kicadPayload.length)),
    ...retI64(packConst(OFF_ERR, errPayload.length)),
  ]);

  const dataSeg = (off: number, bytes: Uint8Array): number[] => [
    0, // memory 0
    0x41, ...uleb(off), 0x0b, // i32.const off; end
    ...uleb(bytes.length),
    ...Array.from(bytes),
  ];
  const dataSec = section(11, [
    6,
    ...dataSeg(OFF_JSON, jsonPayload),
    ...dataSeg(OFF_PNG, pngPayload),
    ...dataSeg(OFF_SVG, svgPayload),
    ...dataSeg(OFF_ZIP, zipPayload),
    ...dataSeg(OFF_KICAD, kicadPayload),
    ...dataSeg(OFF_ERR, errPayload),
  ]);

  return new Uint8Array([
    0x00, 0x61, 0x73, 0x6d, // \0asm
    0x01, 0x00, 0x00, 0x00, // version 1
    ...typeSec,
    ...funcSec,
    ...memSec,
    ...exportSec,
    ...codeSec,
    ...dataSec,
  ]);
}

describe("@tracera/wasm TypeScript & ESM wrapper", () => {
  test("instantiates real WebAssembly binary from bytes, ArrayBuffer, Module, and Response", async () => {
    const wasmBytes = buildSyntheticWasmModule();

    for (const loader of [loadTraceraWasm, loadTraceraWasmMjs]) {
      const fromBytes = await loader(wasmBytes);
      expect(fromBytes.evalJson("board(20, 20)").status).toBe("ok");
      expect(fromBytes.lintKicadJson("(kicad_pcb)").clean).toBe(true);
      expect(Array.from(fromBytes.renderPng("board(20, 20)", "layers").slice(0, 4))).toEqual([
        0x89, 0x50, 0x4e, 0x47,
      ]);
      expect(fromBytes.renderSvg("board(20, 20)")).toBe("<svg></svg>");
      expect(Array.from(fromBytes.exportGerberZip("board(20, 20)"))).toEqual([0x50, 0x4b, 0x03, 0x04]);
      expect(fromBytes.exportKicadPcb("board(20, 20)")).toContain("(kicad_pcb");
      expect(() => fromBytes.renderPng("")).toThrow("synthetic error");
      // Older v1.3 WASM binary lacking v1.4 schematic exports throws clear error
      expect(() => fromBytes.renderSchematicSvg("R1=res(\"0603\",\"10k\")")).toThrow(
        "tracera_render_schematic_svg"
      );
      expect(() => fromBytes.renderSchematicPng("R1=res(\"0603\",\"10k\")")).toThrow(
        "tracera_render_schematic_png"
      );
      expect(() => fromBytes.exportKicadSch("R1=res(\"0603\",\"10k\")")).toThrow(
        "tracera_export_kicad_sch"
      );
      expect(() => fromBytes.exportSpice("R1=res(\"0603\",\"10k\")")).toThrow(
        "tracera_export_spice"
      );
      expect(() => fromBytes.lintKicadSch("(kicad_sch)")).toThrow("tracera_lint_kicad_sch_json");
      expect(() => fromBytes.traceJson("board(20, 20)")).toThrow("tracera_trace_json");
    }

    const fromArrayBuf = await loadTraceraWasm(wasmBytes.buffer.slice(0));
    expect(fromArrayBuf.renderSvg("x")).toBe("<svg></svg>");

    const mod = await WebAssembly.compile(wasmBytes);
    const fromModule = await loadTraceraWasm(mod);
    expect(fromModule.evalJson("x").clean).toBe(true);

    const fromResp = await loadTraceraWasm(
      new Response(wasmBytes, { headers: { "content-type": "application/octet-stream" } })
    );
    expect(fromResp.evalJson("x").status).toBe("ok");
  });

  test("guarantees zero memory leaks (balanced tracera_alloc/tracera_free) across all ops & errors", () => {
    const memory = new WebAssembly.Memory({ initial: 2 });
    const enc = new TextEncoder();
    let bump = 1024;
    const live = new Map<number, number>();
    let lastErr = "";

    const alloc = (len: number): number => {
      if (len === 0) return 0;
      const ptr = bump;
      bump += (len + 7) & ~7;
      live.set(ptr, len);
      return ptr;
    };
    const free = (ptr: number, len: number): void => {
      if (ptr === 0 || len === 0) return;
      const expected = live.get(ptr);
      expect(expected).toBe(len);
      live.delete(ptr);
    };
    const pack = (bytes: Uint8Array): bigint => {
      const ptr = alloc(bytes.byteLength);
      new Uint8Array(memory.buffer, ptr, bytes.byteLength).set(bytes);
      return (BigInt(ptr) << 32n) | BigInt(bytes.byteLength);
    };

    const fakeInstance = {
      exports: {
        memory,
        tracera_alloc: alloc,
        tracera_free: free,
        tracera_last_error: () => (lastErr ? pack(enc.encode(lastErr)) : 0n),
        tracera_eval_json: () =>
          pack(
            enc.encode(
              JSON.stringify({
                status: "ok",
                clean: true,
                summary: "OK",
                part_count: 1,
                net_count: 1,
                vias: 0,
                erc_count: 0,
                drc_count: 0,
                unrouted_count: 0,
                lint_count: 0,
                erc: [],
                drc: [],
                lint: [],
                airwires: [],
                parts: [],
                nets: [],
              })
            )
          ),
        tracera_lint_kicad_json: (_p1: number, _l1: number, p2: number, l2: number) =>
          pack(
            enc.encode(
              JSON.stringify({
                status: "ok",
                clean: true,
                summary: p2 !== 0 && l2 > 0 ? "WITH_PRO" : "NO_PRO",
                part_count: 0,
                net_count: 0,
                vias: 0,
                erc_count: 0,
                drc_count: 0,
                unrouted_count: 0,
                lint_count: 0,
                erc: [],
                drc: [],
                lint: [],
                airwires: [],
                parts: [],
                nets: [],
              })
            )
          ),
        tracera_render_png: (_p: number, _l: number, viewCode: number) => {
          if (viewCode === 2) {
            lastErr = "boom on top";
            return 0n;
          }
          return pack(new Uint8Array([0x89, 0x50, 0x4e, 0x47, viewCode]));
        },
        tracera_render_svg: () => pack(enc.encode("<svg/>")),
        tracera_export_gerber_zip: () => pack(new Uint8Array([0x50, 0x4b, 0x03, 0x04])),
        tracera_export_kicad_pcb: () => pack(enc.encode("(kicad_pcb)")),
        tracera_render_schematic_svg: () => pack(enc.encode("<svg data-sch=\"1\"/>")),
        tracera_render_schematic_png: () => pack(new Uint8Array([0x89, 0x50, 0x4e, 0x47, 6])),
        tracera_export_kicad_sch: () => pack(enc.encode("(kicad_sch (version 20231120))")),
        tracera_export_spice: () => pack(enc.encode("* Tracera SPICE3 Netlist: test\n.end\n")),
        tracera_lint_kicad_sch_json: () =>
          pack(
            enc.encode(
              JSON.stringify({
                status: "ok",
                mode: "circuit",
                clean: true,
                summary: "CIRCUIT_OK",
                layers: 0,
                stackup: "none",
                part_count: 1,
                net_count: 1,
                vias: 0,
                erc_count: 0,
                drc_count: 0,
                unrouted_count: 0,
                lint_count: 0,
                erc: [],
                drc: [],
                lint: [],
                airwires: [],
                parts: [],
                nets: [],
              })
            )
          ),
        tracera_trace_json: () =>
          pack(
            enc.encode(
              JSON.stringify([
                { n: 0, t: "begin", v: 1, rev: 1, source: "board(10,10)" },
                { n: 1, t: "end", ok: true, error: null, ms: 0, board: { ir_version: 1 } },
              ])
            )
          ),
      },
    } as unknown as WebAssembly.Instance;

    const api = createTraceraWasm(fakeInstance);
    expect(api.evalJson("board(10,10)").status).toBe("ok");
    expect(live.size).toBe(0);

    expect(api.lintKicadJson("(kicad_pcb)").summary).toBe("NO_PRO");
    expect(live.size).toBe(0);

    expect(api.lintKicadJson("(kicad_pcb)", '{"board":{}}').summary).toBe("WITH_PRO");
    expect(live.size).toBe(0);

    expect(api.renderPng("board(10,10)", "bottom")[4]).toBe(3);
    expect(api.renderPng("board(10,10)", "in1")[4]).toBe(4);
    expect(api.renderPng("board(10,10)", "in2")[4]).toBe(5);
    expect(api.renderPng("board(10,10)", "schematic")[4]).toBe(6);
    expect(api.renderPng("board(10,10)", "sch")[4]).toBe(6);
    expect(live.size).toBe(0);

    expect(() => api.renderPng("board(10,10)", "top")).toThrow("boom on top");
    expect(live.size).toBe(0);

    expect(() => api.renderPng("board(10,10)", "invalid" as never)).toThrow("Invalid RenderView");
    expect(() => api.renderPng("board(10,10)", "toString" as never)).toThrow("Invalid RenderView");
    expect(() => api.renderPng("board(10,10)", "constructor" as never)).toThrow("Invalid RenderView");
    expect(() => api.renderPng("board(10,10)", "valueOf" as never)).toThrow("Invalid RenderView");
    expect(live.size).toBe(0);

    expect(api.renderSvg("board(10,10)")).toBe("<svg/>");
    expect(api.exportGerberZip("board(10,10)")[0]).toBe(0x50);
    expect(api.exportKicadPcb("board(10,10)")).toBe("(kicad_pcb)");
    expect(api.renderSchematicSvg("R1=res(\"0603\",\"10k\")")).toContain("data-sch");
    expect(api.renderSchematicPng("R1=res(\"0603\",\"10k\")")[4]).toBe(6);
    expect(api.exportKicadSch("R1=res(\"0603\",\"10k\")")).toContain("(kicad_sch");
    expect(api.exportSpice("R1=res(\"0603\",\"10k\")")).toContain(".end");
    const schLint = api.lintKicadSch("(kicad_sch)");
    expect(schLint.mode).toBe("circuit");
    expect(schLint.clean).toBe(true);
    const traceEvents = api.traceJson("board(10,10)");
    expect(traceEvents.length).toBe(2);
    expect(traceEvents[0]?.t).toBe("begin");
    expect(traceEvents[1]?.t).toBe("end");
    expect(traceEvents[1]?.ok).toBe(true);
    expect(live.size).toBe(0);
  });

  test("handles lintKicadJson second-alloc failure without leaking and surfaces packed===0n error", () => {
    const memory = new WebAssembly.Memory({ initial: 2 });
    const enc = new TextEncoder();
    let bump = 1024;
    let allocCount = 0;
    const live = new Map<number, number>();
    let lastErr = "oom or empty output";

    const alloc = (len: number): number => {
      allocCount += 1;
      if (allocCount === 2) {
        return 0; // simulate OOM on second allocUtf8(kicadPro)
      }
      const ptr = bump;
      bump += (len + 7) & ~7;
      live.set(ptr, len);
      return ptr;
    };
    const free = (ptr: number, len: number): void => {
      if (ptr === 0 || len === 0) return;
      expect(live.get(ptr)).toBe(len);
      live.delete(ptr);
    };
    const pack = (bytes: Uint8Array): bigint => {
      const ptr = bump;
      bump += (bytes.byteLength + 7) & ~7;
      live.set(ptr, bytes.byteLength);
      new Uint8Array(memory.buffer, ptr, bytes.byteLength).set(bytes);
      return (BigInt(ptr) << 32n) | BigInt(bytes.byteLength);
    };

    const fakeInstance = {
      exports: {
        memory,
        tracera_alloc: alloc,
        tracera_free: free,
        tracera_last_error: () => (lastErr ? pack(enc.encode(lastErr)) : 0n),
        tracera_eval_json: () => 0n,
        tracera_lint_kicad_json: () => 0n,
        tracera_render_png: () => 0n,
        tracera_render_svg: () => 0n,
        tracera_export_gerber_zip: () => 0n,
        tracera_export_kicad_pcb: () => 0n,
      },
    } as unknown as WebAssembly.Instance;

    const api = createTraceraWasm(fakeInstance);
    // Second alloc fails -> pcbBuf MUST be freed (zero leak!)
    expect(() => api.lintKicadJson("(kicad_pcb)", '{"board":{}}')).toThrow("tracera_alloc");
    expect(live.size).toBe(0);

    // packed === 0n surfaces tracera_last_error() instead of SyntaxError
    expect(() => api.evalJson("board(10,10)")).toThrow("oom or empty output");
    expect(live.size).toBe(0);

    expect(() => api.lintKicadJson("(kicad_pcb)")).toThrow("oom or empty output");
    expect(live.size).toBe(0);
  });

  if (REAL_WASM_PATH || process.env.TRACERA_WASM_REQUIRE_REAL === "1") {
    test("executes compiled tracera_wasm.wasm live inside Bun WebAssembly engine", async () => {
      if (!REAL_WASM_PATH) {
        throw new Error(
          "TRACERA_WASM_REQUIRE_REAL=1 set, but tracera_wasm.wasm was not found in dist/ or target/wasm32-unknown-unknown/release/"
        );
      }
      const bytes = readFileSync(REAL_WASM_PATH);
      const tracera = await loadTraceraWasm(bytes);

      const res = tracera.evalJson(SIMPLE_TRC);
      expect(res.status).toBe("ok");
      expect(res.clean).toBe(true);
      expect(res.summary).toContain("ERC=0 DRC=0 UNROUTED=0");
      expect(res.parts.length).toBe(3);
      expect(res.nets.length).toBe(3);
      expect(res.erc.length).toBe(0);
      expect(res.drc.length).toBe(0);
      expect(res.airwires.length).toBe(0);

      const kpcb = tracera.exportKicadPcb(SIMPLE_TRC);
      expect(kpcb.startsWith("(kicad_pcb")).toBe(true);

      const klint = tracera.lintKicadJson(kpcb);
      expect(klint.status).toBe("ok");
      expect(klint.clean).toBe(true);

      for (const view of ["both", "layers", "top", "bottom"] as const) {
        const png = tracera.renderPng(SIMPLE_TRC, view);
        expect(Array.from(png.slice(0, 8))).toEqual([0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a]);
      }
      const kpng = tracera.renderPng(kpcb, "layers");
      expect(Array.from(kpng.slice(0, 4))).toEqual([0x89, 0x50, 0x4e, 0x47]);

      const svg = tracera.renderSvg(SIMPLE_TRC);
      expect(svg.startsWith("<svg ")).toBe(true);

      const zip1 = tracera.exportGerberZip(SIMPLE_TRC);
      const zip2 = tracera.exportGerberZip(SIMPLE_TRC);
      expect(Array.from(zip1.slice(0, 4))).toEqual([0x50, 0x4b, 0x03, 0x04]);
      expect(Buffer.compare(zip1, zip2)).toBe(0);

      const errRes = tracera.evalJson("board(20, 20) | bad_fn()");
      expect(errRes.status).toBe("error");
      expect(errRes.clean).toBe(false);

      // v1.4 schematic & Phase-1 circuit-only exports
      const phase1Trc = `
J1 = header(1, 3) | pins(1="3V3", 2="GND", 3="SIG")
R1 = res("0603", "10k") | lcsc("C25804")
C1 = cap("0603", "100nF") | lcsc("C14663")
net("3V3", [J1["3V3"], C1.1]) | power_source()
net("SIG", [J1.SIG, R1.1])
net("GND", [J1.GND, C1.2, R1.2])
`;
      const p1Eval = tracera.evalJson(phase1Trc);
      expect(p1Eval.status).toBe("ok");
      expect(p1Eval.mode).toBe("circuit");
      expect(p1Eval.layers).toBe(0);
      expect(p1Eval.stackup).toBe("none");

      const schSvg = tracera.renderSchematicSvg(phase1Trc);
      expect(schSvg.startsWith("<svg ")).toBe(true);
      expect(schSvg.includes("</svg>")).toBe(true);

      const schPng = tracera.renderSchematicPng(phase1Trc);
      const schPngV6 = tracera.renderPng(phase1Trc, "schematic");
      expect(Array.from(schPng.slice(0, 8))).toEqual([0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a]);
      expect(Buffer.compare(schPng, schPngV6)).toBe(0);

      const ksch = tracera.exportKicadSch(phase1Trc);
      expect(ksch.startsWith("(kicad_sch")).toBe(true);
      expect(ksch.includes("(version 20231120)")).toBe(true);

      const spice = tracera.exportSpice(phase1Trc);
      expect(spice.startsWith("* Tracera SPICE3 Netlist:")).toBe(true);
      expect(spice.trimEnd().endsWith(".end")).toBe(true);

      const schLint = tracera.lintKicadSch(ksch);
      expect(schLint.status).toBe("ok");
      expect(schLint.mode).toBe("circuit");
      expect(schLint.clean).toBe(true);

      // v2.0 8L inner views (in3..in6 -> codes 7..10)
      const board8l = `
board(20, 15, rules="jlcpcb_8l", layers=8)
R1 = res("0603", "10k") | at(6, 7.5)
R2 = res("0603", "10k") | at(14, 7.5)
net("SIG", [R1.1, R2.1])
net("GND", [R1.2, R2.2])
pour("GND", layer="in1")
autoroute()
`;
      for (const v of ["in3", "in4", "in5", "in6"] as const) {
        const png = tracera.renderPng(board8l, v);
        expect(Array.from(png.slice(0, 8))).toEqual([0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a]);
      }

      // traceJson: valid board & error script (via both TS and ESM wrappers)
      for (const loader of [loadTraceraWasm, loadTraceraWasmMjs]) {
        const inst = await loader(bytes);
        const trace = inst.traceJson(SIMPLE_TRC);
        expect(Array.isArray(trace)).toBe(true);
        expect(trace.length).toBeGreaterThanOrEqual(6);
        for (let i = 0; i < trace.length; i++) {
          expect(trace[i].n).toBe(i);
        }
        expect(trace[0].t).toBe("begin");
        expect(trace[0].v).toBe(1);
        expect(trace[0].rev).toBe(1);
        const kinds = new Set(trace.map((e) => e.t));
        expect(kinds.has("board")).toBe(true);
        expect(kinds.has("part")).toBe(true);
        expect(kinds.has("net")).toBe(true);
        expect(kinds.has("commit")).toBe(true);
        expect(kinds.has("check")).toBe(true);
        const last = trace[trace.length - 1];
        expect(last.t).toBe("end");
        expect(last.ok).toBe(true);
        expect(last.error).toBeNull();
        expect(last.ms).toBe(0);
        expect(last.board?.ir_version).toBe(1);

        const errTrace = inst.traceJson("board(20, 20) | bad_fn()");
        expect(Array.isArray(errTrace)).toBe(true);
        expect(errTrace.length).toBeGreaterThanOrEqual(2);
        for (let i = 0; i < errTrace.length; i++) {
          expect(errTrace[i].n).toBe(i);
        }
        expect(errTrace[0].t).toBe("begin");
        const errLast = errTrace[errTrace.length - 1];
        expect(errLast.t).toBe("end");
        expect(errLast.ok).toBe(false);
        expect(typeof errLast.error).toBe("string");
        expect((errLast.error as string).length).toBeGreaterThan(0);
        expect(errLast.board?.ir_version).toBe(1);
      }

      // Exact CLI-vs-WASM event parity on examples/sensor_breakout.trc
      const repoRoot = resolve(HERE, "..", "..", "..");
      const boardPath = resolve(repoRoot, "examples", "sensor_breakout.trc");
      const boardSrc = readFileSync(boardPath, "utf8");
      const cliCandidates = [
        resolve(repoRoot, "target", "debug", "tracera"),
        resolve(repoRoot, "target", "release", "tracera"),
      ].filter((p) => existsSync(p));
      cliCandidates.sort((a, b) => statSync(b).mtimeMs - statSync(a).mtimeMs);
      let cliBin = cliCandidates[0];
      if (!cliBin) {
        const build = spawnSync("cargo", ["build", "-p", "tracera-cli"], {
          cwd: repoRoot,
          encoding: "utf8",
        });
        if (build.status !== 0) {
          throw new Error(`Failed to build tracera-cli for parity test: ${build.stderr}`);
        }
        cliBin = resolve(repoRoot, "target", "debug", "tracera");
      }

      const workTmp = mkdtempSync(join(tmpdir(), "tracera-wasm-cli-parity-"));
      try {
        const traceOut = join(workTmp, "sensor_breakout.jsonl");
        const cliRun = spawnSync(cliBin, ["eval", "--trace", traceOut, boardPath], {
          encoding: "utf8",
        });
        expect(cliRun.status).toBe(0);

        const cliEvents = readFileSync(traceOut, "utf8")
          .trimEnd()
          .split("\n")
          .filter((l) => l.length > 0)
          .map((l) => JSON.parse(l));
        expect(cliEvents.length).toBeGreaterThanOrEqual(6);
        const cliLast = cliEvents[cliEvents.length - 1];
        expect(cliLast.t).toBe("end");
        cliLast.ms = 0;

        const wasmEvents = tracera.traceJson(boardSrc);
        expect(wasmEvents).toEqual(cliEvents);
      } finally {
        rmSync(workTmp, { recursive: true, force: true });
      }
    });
  }
});
