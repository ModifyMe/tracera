# `@tracera/wasm`

Zero-dependency WebAssembly runtime wrapper for the **Tracera** pure-Rust PCB engine (`crates/tracera-wasm`).

Runs identically in **Browsers**, **Cloudflare Workers / Edge**, **Deno**, **Bun**, and **Node.js 18+** with zero `wasm-bindgen`, zero WASI polyfills, and zero external JS dependencies.

## Quick Start

### Browser / Edge (fetch URL or Response)
```ts
import { loadTraceraWasm } from "@tracera/wasm";

const tracera = await loadTraceraWasm("/tracera_wasm.wasm");

const report = tracera.evalJson(`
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
`);

console.log(report.status, report.summary);

// Render dual-sided soldermask PNG or SVG (works on both `.trc` and `.kicad_pcb`!)
const pngBytes = tracera.renderPng(kicadPcbOrTrc, "both");
const svgText = tracera.renderSvg(kicadPcbOrTrc);

// Export deterministic Gerber X2 + Excellon ZIP or KiCad 8 `.kicad_pcb`
const gerberZip = tracera.exportGerberZip(trcSource);
const kicadPcb = tracera.exportKicadPcb(trcSource);

// Lint existing KiCad 6/7/8/9 board + optional `.kicad_pro` rules
const kicadReport = tracera.lintKicadJson(kicadPcbSource, kicadProJson);

// Record deterministic step-by-step design trace events (`begin`, `board`, `part`, ..., `check`, `end`)
const traceEvents = tracera.traceJson(trcSource);
```

### Bun / Node / Cloudflare Workers (raw bytes or `WebAssembly.Module`)
```ts
import { readFileSync } from "node:fs";
import { loadTraceraWasm } from "@tracera/wasm";

const wasmBytes = readFileSync("tracera_wasm.wasm");
const tracera = await loadTraceraWasm(wasmBytes);
```

## Building the `.wasm` Artifact From Source
```bash
rustup target add wasm32-unknown-unknown
cargo build -p tracera-wasm --target wasm32-unknown-unknown --release
# Output: target/wasm32-unknown-unknown/release/tracera_wasm.wasm
```

## Linear-Memory ABI
All exports use pure `extern "C"` linear-memory passing with packed `u64` return values (`(ptr << 32) | len`):

| Export | Signature | Notes |
|---|---|---|
| `tracera_alloc` | `(len: i32) -> i32` | Allocates `len` bytes (`align=1`) in linear memory |
| `tracera_free` | `(ptr: i32, len: i32)` | Frees a buffer allocated by `tracera_alloc` or returned by any entry point |
| `tracera_last_error` | `() -> i64` | Packed UTF-8 error message from the last failed artifact call (or `0`) |
| `tracera_eval_json` | `(src_ptr, src_len) -> i64` | Evaluates `.trc`, `.kicad_pcb`, or `.kicad_sch` → UTF-8 JSON (`status`, `mode`, `summary`, `erc`, `drc`, `lint`, `airwires`, `parts`, `nets`) |
| `tracera_trace_json` | `(src_ptr, src_len) -> i64` | Evaluates `.trc`, `.kicad_pcb`, or `.kicad_sch` with design tracing → UTF-8 JSON array (`begin`, design events, `check`, `end`) |
| `tracera_lint_kicad_json` | `(pcb_ptr, pcb_len, pro_ptr, pro_len) -> i64` | Lints `.kicad_pcb` + optional `.kicad_pro` → UTF-8 JSON |
| `tracera_lint_kicad_sch_json` | `(sch_ptr, sch_len) -> i64` | Lints `.kicad_sch` (v1.4+) → UTF-8 JSON |
| `tracera_render_png` | `(src_ptr, src_len, view_code) -> i64` | Renders `.trc`, `.kicad_pcb`, or `.kicad_sch` → PNG bytes (`0=both, 1=layers, 2=top, 3=bottom, 4=in1, 5=in2, 6=schematic/"sch", 7=in3, 8=in4, 9=in5, 10=in6`) |
| `tracera_render_svg` | `(src_ptr, src_len) -> i64` | Renders `.trc` or `.kicad_pcb` → UTF-8 SVG |
| `tracera_render_schematic_svg` | `(src_ptr, src_len) -> i64` | Renders schematic vector SVG (Phase-1 or Phase-2, v1.4+) |
| `tracera_render_schematic_png` | `(src_ptr, src_len) -> i64` | Renders schematic PNG (`view_code=6`, Phase-1 or Phase-2, v1.4+) |
| `tracera_export_gerber_zip` | `(src_ptr, src_len) -> i64` | Exports panel-expanded deterministic Gerber X2 + Excellon ZIP (strictly gated on clean ERC/DRC/UNROUTED) |
| `tracera_export_gerber_zip_force` | `(src_ptr, src_len, force) -> i64` | Same as `tracera_export_gerber_zip` with optional `force!=0` override (`exportGerberZip(src, { force: true })`) |
| `tracera_export_kicad_pcb` | `(src_ptr, src_len) -> i64` | Exports panel-expanded KiCad 8 `.kicad_pcb` S-expression |
| `tracera_export_kicad_sch` | `(src_ptr, src_len) -> i64` | Exports KiCad 8.0.9 `.kicad_sch` S-expression (v1.4+) |
| `tracera_export_spice` | `(src_ptr, src_len) -> i64` | Exports SPICE3 / ngspice `.cir` netlist (v1.4+) |
