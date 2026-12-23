# Tracera (`v2.7.0`)

**Pure-Rust, zero-bloat, modular AI-native headless 2L/4L/6L/8L PCB + on-demand schematic engine, plugin host, Context7-style Datasheet MCP, behavioral SPICE physics verifier, interactive 3D Layer Inspector + real `.wrl`/`.stl`/`.obj`/`.step` model import, universal KiCad `.kicad_mod`/`.kicad_sym` external MCU importer, and bidirectional KiCad 6/7/8/9/10 oracle** — **`~4.43 MiB`** stripped single binary (**`< 5.00 MiB`** budget; split release profile: `opt-level = 3` on hot compute crates `tracera-route`, `tracera-drc`, `i_overlay`, `opt-level = "z"` on cold parsing/I/O crates, `panic = "unwind"`, zero GPU, zero external runtime dependencies), with a **3-tier plugin & module architecture** so anyone can build part libraries, detailed 3D exporters, BGA/RF transforms, and manufacturing sign-off modules without bloating core.

Built for LLM coding agents, automated hardware pipelines, and engineers who want declarative, version-controllable 2L–8L PCBs with optional on-demand schematics (vector SVG, `8.0 px/mm` zero-GPU PNG, UUID-linked KiCad 8.0 `.kicad_sch`, SPICE3/ngspice `.cir`) and pluggable modules — verified in CI by **real `kicad-cli 8.0.9` (`sch erc` + `pcb drc --schematic-parity`), `gerbv`, `ngspice -b`, and glTF/STEP watertightness checks**, and empirically proven with live local LLMs (`qwen4-35b-a3b` & `deepseek-v4.1-flash-coder`) autonomously designing **verified 8-layer 100-ball HDI BGA boards, 6-layer 64-part Multi-Sheet Flight Controllers, and engineer-reviewed 2-layer 2-zone 24V/4A ESP32-S3 RGB LED controllers (`ERC=0 DRC=0 UNROUTED=0` + KiCad 9.0.2 parity)**.

---

## Why Tracera?

| Property | Tracera `v2.7.0` |
|---|---|
| **Razor-Thin Core (`< 5.00 MiB`)** | **`~4.43 MiB`** stripped native binary (**`< 5.00 MiB`** budget; split release profile: `opt-level = 3` on hot compute crates `tracera-route`, `tracera-drc`, `i_overlay`, `opt-level = "z"` on cold parsing/I/O crates, `lto = true`, `strip = true`, `panic = "unwind"` for real MCP `catch_unwind` panic isolation, LLD ICF + `compact_sort`) + compact `@tracera/wasm` (`~917 KiB` gzipped / `~2.47 MiB` raw `.wasm`) — zero GPU, zero proc-macros, only 9 tiny pure-Rust crates in `Cargo.lock` |
| **3-Tier Plugin & Module System** | **Tier 1:** `.trc` modules (`use()`/`import()`) incl. **6 KiCad-9-verified `modules/std/` reusable sub-circuits** (`usbc_5v`, `ldo_3v3`, `xtal_3225`, `i2c_pullups`, `can_bus`, `mosfet_lowside`, 0 B in core) · **Tier 2:** language-agnostic JSON-RPC 2.0 stdio plugins (`tracera-plugin-*` in TS/Bun, Python, Rust, Go with 5 hooks: `part`, `drc`, `export`, `transform`, `model3d`, **persistent warm workers** at `~2.6 ms`/RPC, **session `part_cache`** at `~1.8 ms`, opt-in by name `--allow-plugins`, manifest-validated strict `command[0]` allowlist & bounded stdio, `-pgid` tree kill, host-controlled atomic writes; `--offline` is an advisory `TRACERA_OFFLINE=1` flag and allowed plugins run with user OS privileges) · **Tier 3:** zero-dep Rust traits (`tracera-core/src/plugin.rs`) |
| **6 Official First-Party Plugins & MCPs (`plugins/`, 0 B in core)** | `tracera-mcp-datasheets` (**Context7-style Datasheet MCP**: zero-API-key LCSC/EasyEDA/KiCad symbol lookup + on-demand PDF BM25 RAG + `cache_for_tracera` for both `lcsc:Cxxxx` & `kicad:<Lib>:<Sym>`) · `tracera-plugin-parts` (~130 JLCPCB Basic Parts, EasyEDA v6 JSON, **universal KiCad 5–10 `.kicad_mod` + `.kicad_sym` external MCU importer** via `part("kicad:<Lib>:<Sym>")` / `part("kicad_mod:<Lib>:<Fp>")` / `scripts/fetch-kicad.ts` + core `kicad_mod_file("...")`, 38 `pkg:` footprints incl. 21-part datasheet-verified 80/20 IC catalog, `.trc` modules) · `tracera-plugin-3d` (12 PBR materials, 10 closed 2-manifold glTF/STEP archetypes, **real vendor model import: VRML97 `.wrl` / STL / OBJ / STEP passthrough from sandboxed KiCad model dirs** + **`--export 3d-html`** WebGL2 viewer with **Solo/Peel/Stack/Ghost 3D Layer Inspector** & exact Morton Earcut pour triangulation) · `tracera-plugin-advanced` (BGA dogbone/POFV/microvia fanout, RF CPWG via fence, bus length matching, FreeRouting `.dsn`/`.ses`) · `tracera-plugin-manufacturing` (**`--export ibom`** mobile+desktop interactive HTML BOM & canvas viewer, 80-col IPC-D-356A, Fab & Assembly SVG drawings, 6 industrial DFM checks) · `tracera-plugin-spice` (**behavioral SPICE physics verifier**: ngspice `-b` or built-in pure-TS MNA solver; resistor/LED/diode stress, buck/LDO FB-divider rail check, reverse-polarity & Vgs(max), EN-RC / gate-drive `.tran`; `--export spice-report`) |
| **Senior-EE Routing, Placement & DFM (`v2.7.0`)** | 2L/4L/6L/8L JLCPCB stackups + **`autoroute(incremental=true)`** (preserves clean tracks/vias on partially routed `.kicad_pcb` imports), **monotonic fine-pitch FPC bus ordering**, **2L split-GND pocket auto-healing**, **single-ended `90° -> 45°` corner chamfering & acute foldback elimination**, **multi-via parallel ampacity clusters**, **via-pair ping-pong pruning & high-speed return-via stitching**, **reserved plane-net via budget + configurable `timeout_ms` + fine-pitch (`<= 0.65 mm`) LGA/QFN off-grid escape on `grid=0.25`**, **same-net solder-mask bridge parity & multi-piece KiCad courtyard import**, **weighted-HPWL `autoplace()` / `cluster()`**, **2-pad & 3-pad coupled diff-pairs + BGA100 POFV escape**, **grounded-Laplacian `ZeroOhmGroups` + exact EDT/Dinic + expanded-panel DRC**, plus hard EE ERC and senior-EE layout lints (`LintPlacementSpan`, `LintViaAmpacity`, `LintPowerNeckdown`, `LintHotLoopArea`, `LintNoiseCoupling`, `LintThermalAdequacy`, `LintReturnVia`, `LintConnectorAccess`, `LintMlccEdgeStress`) |
| **On-Demand Schematics & Circuit Lint** | Direct 1-shot PCB stays default; request schematics anytime (`.sch.png` at `8.0 px/mm`, `.sch.svg`, `.kicad_sch`, `.cir`) with **direct local Manhattan wiring** + **automatic multi-sheet pagination** (`> 48` parts, `S1`/`S2` cross-sheet ports), or omit `board(...)` for Phase-1 circuit-only mode with 10 pre-layout circuit lints |
| **Multi-Tool Manufacturing Trust & KiCad 6–10 Handoff** | Bidirectional **KiCad 6/7/8/9/10.0** reader (`32 MiB` / `2.5M` tokens, string-only KiCad 10 nets, auto 4L/6L/8L rules) + auto-clipped Gerber X2 + per-span Excellon 2 + UUID-linked KiCad 8.0 `.kicad_sch`/`.kicad_pcb`/`.kicad_pro` (**pre-filled `(filled_polygon ...)` KiCad zones**, **KiCad 8/9 microvia annular-width DRC parity**, and automatic `${KICAD8_3DMODEL_DIR}` 3D STEP & `.model3d()` pass-through) — verified in CI by **real `kicad-cli 8.0.9` (`sch erc` + `pcb drc --schematic-parity`), `gerbv`, `ngspice -b`, and glTF/STEP 2-manifold proofs** |
| **AI-Native DX** | Compact pipe DSL (`< 750` core spec tokens) + built-in **`tracera spec --topic workflow`** Senior-EE AI PCB Playbook, unambiguous GBNF grammar, **multi-error preflight diagnostics** (collects up to 8 independent script errors in 1 turn with cascade suppression), **4-tool MCP server** (`< 950` schema tokens), `Arc`-CoW Turn-2 delta & rollback (with `clear_nc()` / auto-NC unmarking on rewire), pad-resolved `UNROUTED` & concrete `at(x,y)` bottleneck shift hints, precompiled **Bun/npm SDK** (`tracera/plugin` TS types), **`@tracera/wasm`**, and reproducible **multi-model LLM benchmark gauntlet** ([`scripts/llm_bench.py`](scripts/llm_bench.py)) |

---

## Tracera vs KiCad (for AI PCB Workflows)

Tracera is built to **complement** KiCad — running the fast headless AI/CI design loop and handing off clean UUID-linked `.kicad_pcb` + `.kicad_sch` + `${KICAD8_3DMODEL_DIR}` 3D projects to KiCad 8/9 whenever interactive GUI layout or human sign-off is needed. All numbers below are measured on the exact same 6 reference boards via [`scripts/bench_vs_kicad.sh`](scripts/bench_vs_kicad.sh):

| Metric | Tracera (`v2.1`, local Ryzen 9 7900X3D) | KiCad (`8.0.9`, GitHub Actions CI run `49146281709`) |
|---|---|---|
| **Source Size / LLM Tokens (6 boards)** | **`410–1,674` ~tok** (`36–142` lines `.trc`) | **`15,336–76,892` ~tok** (`838–3,738` lines `.kicad_pcb`+`.kicad_sch`+`.kicad_pro`, **37–53× larger**) |
| **Compile + Autoroute + Pours + ERC + DRC** | **`15–175 ms`** on standard 2L–4L boards (`16.8 MiB` peak RSS; `~0.5–6 s` on dense 50+ part 4L/6L flight controllers) | No built-in autorouter; `kicad-cli` ERC+DRC check alone: **`712–788 ms`** |
| **Full Fab + KiCad + PNG Bundle** | **`77.1–315.3 ms`** (`28.8–52.7 MiB` peak RSS) | Requires separate `kicad-cli` plot/export passes |
| **Persistent Plugin Worker / Cache** | **`2.63 ms`** warm RPC / **`1.81 ms`** session cache hit (`parts`) | Python `pcbnew` (in-process GUI) / KiCad 9 IPC socket |
| **Binary / Install Footprint** | **`~4.43 MiB`** stripped native binary (**`< 5.00 MiB`** budget; `v2.7.0` split release profile: `opt-level = 3` on `tracera-route`/`tracera-drc`/`i_overlay`, `opt-level = "z"` on cold parsing/I/O crates, `panic = "unwind"`; `~917 KiB` gzipped / `~2.47 MiB` raw `.wasm`, zero GPU) | `~1.5–2.5 GB` base (`~6–7 GB` with 3D STEP libs) / `> 1 GB` Docker image |
| **Best Used For** | LLM/MCP hardware loops, headless CI, 2L–8L declarative boards, `--export ibom` | Interactive PNS routing, 12L–32L HDI/flex, official STEP assemblies, GUI schematic/SPICE probing |

Read the full, candid engineering comparison (including where KiCad still wins and the optimal `Tracera ↔ KiCad 8/9` workflow) in **[docs/VS_KICAD.md](docs/VS_KICAD.md)**.

---

## Quick Start

### 1. Precompiled Releases (`v2.7.0`)
Download standalone binaries (`linux-x64`, `linux-arm64`, `darwin-arm64`, `darwin-x64`, `win32-x64`), npm tarballs, or `tracera-v2.7.0-wasm32-unknown-unknown.wasm` from [GitHub Releases](https://github.com/ModifyMe/tracera/releases/tag/v2.7.0), or build from source:

```bash
cargo build --release

# 4-layer PCB: route, strictly verify (ERC=0 DRC=0 UNROUTED=0), export 11-file 4L Gerbers + KiCad 8 PCB & Schematic + SPICE + 3D + PNG
./target/release/tracera eval --strict --critique \
  --out board_gerbers.zip \
  --kicad board.kicad_pcb \
  --kicad-sch board.kicad_sch \
  --spice board.cir \
  --schematic schematic.png \
  --bom bom.csv --cpl cpl.csv \
  --gltf board.gltf --step board.step \
  --render preview.png --view layers \
  exercises/ex07_4l_industrial_daq_lqfp32.trc

# On-demand schematic PNG/SVG directly from any .trc (with or without board(...)) or .kicad_sch
./target/release/tracera schematic exercises/ex08_2l_motor_driver_24v.trc ex08_sch.png

# Machine-readable ERC/DRC/lint JSON report (.trc, .kicad_pcb, or .kicad_sch)
./target/release/tracera lint --json exercises/ex06_4l_mixed_signal.trc

# Inspect core DSL reference (<750 tok), topic docs (incl. schematic), or GBNF grammar
./target/release/tracera spec
./target/release/tracera spec --topic schematic
./target/release/tracera spec --gbnf
```

### 2. Bun / npm Precompiled Binary, TypeScript SDK & WASM
```bash
# Stage the native binary into packages/tracera-<os>-<arch>
bun packages/scripts/stage-binary.mjs

# Run CLI via Bun launcher (~0.16 ms resolution)
bun packages/tracera/bin/tracera.mjs eval --strict exercises/ex06_4l_mixed_signal.trc

# Run Bun SDK & WASM wrapper tests
(cd packages/tracera && bun test)
(cd packages/tracera-wasm && bun test)
```

```ts
import { TraceraSession } from "tracera";

await using session = await TraceraSession.open({ root: "." });
const res = await session.eval(`
  board(36, 24, rules="jlcpcb_4l", stackup="7628") | corner_radius(2.0) | teardrops()
  J1 = header(1, 3) | pins(1="VIN", 2="GND", 3="OUT") | dnp() | edge("west", inset=3.0)
  U1 = dfn(8, pitch=0.5, body=3.0, epad=1.6, unused="nc") | pins(1="VIN", 2="GND", 5="OUT", epad="GND") | thermal_vias(grid=(1,1), drill=0.2, net="GND") | at("center")
  C1 = cap("0805", "10uF") | lcsc("C15850") | near(U1.VIN, gap=1.2, side="north")
  R1 = res("0603", "10k") | lcsc("C25804") | near(U1.OUT, gap=1.2, side="east")
  net("VIN", [J1.VIN, U1.VIN, C1.1]) | class(current=2.0, voltage=24) | power_source()
  net("OUT", [U1.OUT, R1.1, J1.OUT]) | class(current=1.0)
  net("GND", [J1.GND, U1.GND, C1.2, R1.2])
  pour("GND", layer="in1")
  pour("VIN", layer="in2", rect=(2.0, 2.0, 34.0, 22.0))
  legalize()
  autoroute()
`, { strict: true, out: ["board.zip", "board.kicad_pcb", "board.gltf", "board.step", "preview.png"], view: "layers" });
console.log(res.text);
```

### 3. MCP Server (`tracera mcp`)
Add to Claude Desktop, Cursor, Windsurf, or Antigravity MCP config:
```json
{
  "mcpServers": {
    "tracera": {
      "command": "/path/to/tracera",
      "args": ["mcp", "--root", "."]
    }
  }
}
```
Exposes exactly **4 tools** (`eval`, `inspect`, `tx`, `export`) with workspace sandboxing, atomic writes, Turn-2 delta summaries, `sync: stale(...)` export tracking, `catch_unwind` panic isolation, and optional `--log session.jsonl`. Supports `.zip`, `.kicad_pcb`, `.kicad_sch`, `.cir` (SPICE3), `.sch.png`/`.sch.svg`, `bom.csv`, `cpl.csv`, `.png` (`both|layers|top|bottom|in1..in6|schematic`), `.svg`, `.gltf`, `.step`, and `<fmt>:<dir>` plugin exports.

### 4. KiCad 6/7/8/9 `.kicad_pcb` & `.kicad_sch` ERC/DRC, Render & Decompiler Oracle
Already have a 2L/4L KiCad board or schematic? Tracera natively parses `.kicad_pcb` (auto-loading sibling `.kicad_pro` + `.kicad_dru` custom DRC rules) **and** `.kicad_sch` (KiCad 6/7/8/9) so you can run exact-nm ERC/DRC/circuit-lint, zero-GPU PNG/SVG renders, or decompile directly into editable `.trc` — without installing KiCad:

```bash
# Machine-readable ERC / DRC / airwire / circuit-lint JSON (.kicad_pcb or .kicad_sch)
./target/release/tracera lint --json path/to/board.kicad_pcb
./target/release/tracera lint --json path/to/board.kicad_sch

# Inspect components/nets or decompile an existing KiCad board or schematic into editable Tracera-Pipe DSL
./target/release/tracera inspect path/to/board.kicad_pcb
./target/release/tracera decompile path/to/board.kicad_pcb -o board.trc
./target/release/tracera decompile path/to/board.kicad_sch -o circuit.trc

# Render realistic dual-sided soldermask (--view both), 2L-8L X-ray (--view layers|in1..in6), or crisp 8 px/mm schematic PNG/SVG
./target/release/tracera render path/to/board.kicad_pcb preview.png --view layers
./target/release/tracera schematic path/to/board.kicad_sch schematic.png
./target/release/tracera draw path/to/board.kicad_pcb blueprint.svg
```

Also available via:
- **MCP `eval`**: `import_kicad_file("path/to/board.kicad_pcb")`, `import_kicad_sch_file("path/to/board.kicad_sch")` (sandboxed to `--root`), or raw `(kicad_pcb ...)` / `(kicad_sch ...)` S-expression input
- **DSL**: `import_kicad(src, rules="jlcpcb_2l")`, `import_kicad_sch(src)`, `kicad_mod(src)`, and `import_netlist(src)` (KiCad `.net`)
- **Bun / TypeScript SDK**: `evalBoard`, `lintKicadFile(path, rules?)`, and `renderKicadFile(path, outPng, view?, rules?)`
- **Browser / Edge WASM (`@tracera/wasm`)**: `loadTraceraWasm(wasm)` → `evalJson`, `lintKicadJson`, `lintKicadSch`, `renderPng`, `renderSvg`, `renderSchematicPng`, `renderSchematicSvg`, `exportGerberZip`, `exportKicadPcb`, `exportKicadSch`, `exportSpice`

---

## Verified Reference & Exercise Suite (11 / 11 Passing Real KiCad 8.0.9 CI)

Every board passes Tracera `--strict` (`ERC=0 DRC=0 UNROUTED=0`), byte-for-byte SHA-256 determinism (`scripts/verify_fab.sh`), AND **real `kicad-cli 8.0.9` DRC (`0` errors, `0` unconnected pads)**:

| Board | Stackup | Parts | Nets | Highlights |
|---|---|---:|---:|---|
| [ex01_blinky_indicator.trc](exercises/ex01_blinky_indicator.trc) | `2L` | 8 | 5 | Starter LED indicator board, 0 lints |
| [sensor_breakout.trc](examples/sensor_breakout.trc) | `2L` | 7 | 4 | QFN-16 + `1×1` thermal via, 2 vias |
| [ex03_qwiic_i2c_eeprom.trc](exercises/ex03_qwiic_i2c_eeprom.trc) | `2L` | 12 | 4 | JST-SH Qwiic + SOIC-8 + 3 asymmetric fiducials |
| [ex02_usbc_ldo_psu.trc](exercises/ex02_usbc_ldo_psu.trc) | `2L` | 13 | 6 | Dual-layer GND pours + 23 stitch vias |
| [usbc_uart_bridge.trc](examples/usbc_uart_bridge.trc) | `2L` | 15 | 10 | USB-C (`C165948` `G85` slots) + CH340C + AMS1117 |
| [ex04_qfn24_mcu_mini.trc](exercises/ex04_qfn24_mcu_mini.trc) | `2L` | 20 | 16 | QFN-24 (`2×2` thermal vias) + meandered USB diff-pair |
| [ex05_usbc_pro_controller.trc](exercises/ex05_usbc_pro_controller.trc) | `2L` | 26 | 18 | USB-C + QFN-24 + DFN-10 + dual-layer stitched pours + teardrops |
| [ex08_2l_motor_driver_24v.trc](exercises/ex08_2l_motor_driver_24v.trc) | `2L` | 28 | 14 | 24V/3A IPC-2152/2221 H-bridge + SMB TVS + DPAK + SOIC-8 + split Top VMOT pour |
| [ex06_4l_mixed_signal.trc](exercises/ex06_4l_mixed_signal.trc) | **`4L 7628`** | 28 | 19 | 4L `In1` GND / `In2` 3V3 planes + `50Ω`/`90Ω` `imp_width` + 3225 XTAL + DFN-10 |
| [ex09_4l_compact_imu_hub_3313.trc](exercises/ex09_4l_compact_imu_hub_3313.trc) | **`4L 3313`** | 32 | 19 | Tight `3313` stackup + **double-sided SMD** (bottom bypass caps) + IMU + Barometer + dual Qwiic |
| [ex07_4l_industrial_daq_lqfp32.trc](exercises/ex07_4l_industrial_daq_lqfp32.trc) | **`4L 7628`** | 38 | 27 | 24V→5V/3.3V industrial DAQ + LQFP-32 + USBLC6 ESD + **split `In2` `5V`/`3V3` planes** |

---

## Architecture (Zero-Cycle 10-Crate DAG)

```mermaid
flowchart TD
    CORE["tracera-core (0 workspace deps: i64/i128 geom, 2L/4L Arc-CoW BoardState, IPC-2152/2221, panelize, refdes)"]
    FP["tracera-fp (IPC-7351 passives, QFN/DFN/LQFP/DPAK/SOIC, presets, .kicad_mod/.kicad_pcb/.kicad_dru/.net, decompile)"]
    LANG["tracera-lang (lexer, parser, DAG placer, eval, GBNF)"]
    DRC["tracera-drc (read-only ERC, 2L/4L exact-nm DRC, Union-Find, SI/PI lints)"]
    ROUTE["tracera-route (i32 FH EDF, 2L/4L A* + 3-phase PathFinder, meander, teardrops, i_overlay split pours)"]
    EXPORT["tracera-export (2L/4L Gerber X2, Excellon G85, JLCPCB BOM/CPL, KiCad 8, glTF 2.0 & STEP AP214, ZIP)"]
    RENDER["tracera-render (zero-GPU 4-ch SDF 2L/4L PNG + SVG blueprint)"]
    MCP["tracera-mcp (Session, 4-tool stdio JSON-RPC, sandbox, native feature gate)"]
    CLI["tracera-cli (single < 5.0 MiB binary)"]
    WASM["tracera-wasm (zero-proc-macro cdylib -> ~917 KiB gzipped / ~2.47 MiB raw @tracera/wasm)"]

    CORE --> FP --> LANG
    CORE --> DRC --> ROUTE
    CORE --> EXPORT
    CORE --> RENDER
    LANG & ROUTE & DRC & EXPORT & RENDER --> MCP
    MCP --> CLI
    MCP --> WASM
```

---

## LLM & Contributor Guides

- **[llms.txt](llms.txt)** — Single-read LLM entry point (2L/4L DSL cheat sheet, MCP loop, KiCad oracle, design rules)
- **[SKILL.md](SKILL.md)** — Agent skill instructions (ready for Antigravity / Claude Code / Codex)
- **[AGENTS.md](AGENTS.md)** — Coding-agent & contributor architecture guide + golden invariants
- **[grammar/tracera_pipe.gbnf](grammar/tracera_pipe.gbnf)** — Unambiguous constrained-decoding grammar
- **[docs/VS_KICAD.md](docs/VS_KICAD.md)** — Reproducible Tracera vs KiCad engineering comparison, measured benchmarks (`scripts/bench_vs_kicad.sh`), and hybrid `Tracera ↔ KiCad 8/9` workflow
- **[docs/PCB_DESIGN_NOTES.md](docs/PCB_DESIGN_NOTES.md)** — Distilled JLCPCB, Rick Hartley, Sierra Circuits, IPC-2152/2221/7525 handbook
- **[docs/agent_notes/README.md](docs/agent_notes/README.md)** — Hard-won lessons learned from 17 specialized audit, adversarial & engineering agents
