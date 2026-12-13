# Tracera (`v1.3.0`)

**Pure-Rust, zero-bloat, AI-native headless 2-layer & 4-layer PCB design engine, 3D CAD exporter, and KiCad DRC/render oracle** — **~1.96 MB** single binary (and `467 KB` gzipped WASM), zero GPU required, routing + exact-nm ERC/DRC + copper pours + fab-ready Gerbers in milliseconds.

Built for LLM coding agents, automated hardware pipelines, and engineers who want declarative, version-controllable 2L/4L PCBs (or a headless DRC/render/decompiler oracle for existing KiCad 6/7/8/9 `.kicad_pcb` boards) that compile straight to JLCPCB / PCBWay / OSH Park manufacturing files, KiCad 8 handoff, and 3D glTF/STEP mechanical models.

---

## Why Tracera?

| Property | Tracera `v1.3.0` |
|---|---|
| **Binary & WASM size** | **1.96 MB** stripped native binary (`< 1 MB` compressed across 5 OS targets) + **`467 KB`** gzipped `@tracera/wasm` — only 9 tiny pure-Rust crates in `Cargo.lock`, zero proc-macros |
| **2L & 4L Routing** | 2-layer plane-preserving A\* + **4-layer `jlcpcb_4l` (`JLC04161H-7628` & `3313`)** with `imp_width()` controlled impedance + **3-phase PathFinder** negotiated-congestion router + octilinear smoothing + 45°-chamfered diff-pair meanders + teardrops + **bounded regional split pours** |
| **Precision & Determinism** | Exact `i64` nanometer storage + `i128` geometric predicates + pure-`i32` Felzenszwalb-Huttenlocher EDF + integer `i_overlay` pours — byte-for-byte identical `.zip`, `.kicad_pcb`, `.kicad_pro`, `bom.csv`, `cpl.csv`, `.gltf`, `.step` across runs |
| **Fab, Panel & 3D** | 9-file 2L / **11-file 4L** Gerber X2 (`G01*`, `%TA.AperFunction`, literal pre-rotated macros, `Negative` soldermask) + Excellon 2 (`G85` slots) + JLCPCB BOM/CPL + **V-score / mouse-bite `panelize()`** + zero-dep **glTF 2.0 & STEP AP214 3D** + zero-GPU 2L/4L PNG/SVG |
| **Bidirectional KiCad** | Reads KiCad 6/7/8/9 `.kicad_pcb` + `.kicad_pro` + **`.kicad_dru`** + `.kicad_mod` + **`.net` netlists** (incl. 4L, custom/trapezoid pads, zone holes) + **`tracera decompile`** (`.kicad_pcb` → `.trc`) + exports KiCad 8.0 verified in **real `kicad-cli 8.0.9` CI (`0` errors across all 11 boards)** |
| **AI-Native DX** | Compact pipe DSL (`< 750` core spec tokens), unambiguous GBNF grammar, **4-tool MCP server** (`< 950` schema tokens), `Arc`-CoW Turn-2 delta & rollback, precompiled **Bun/npm SDK** & **`@tracera/wasm`** |

---

## Quick Start

### 1. Precompiled Releases (`v1.3.0`)
Download standalone binaries (`linux-x64`, `linux-arm64`, `darwin-arm64`, `darwin-x64`, `win32-x64`), npm tarballs, or `tracera-v1.3.0-wasm32-unknown-unknown.wasm` from [GitHub Releases](https://github.com/ModifyMe/tracera/releases/tag/v1.3.0), or build from source:

```bash
cargo build --release

# 4-layer PCB: route, strictly verify (ERC=0 DRC=0 UNROUTED=0), export 11-file 4L Gerbers + KiCad 8 + 3D + PNG
./target/release/tracera eval --strict --critique \
  --out board_gerbers.zip \
  --kicad board.kicad_pcb \
  --bom bom.csv --cpl cpl.csv \
  --gltf board.gltf --step board.step \
  --render preview.png --view layers \
  exercises/ex07_4l_industrial_daq_lqfp32.trc

# Machine-readable ERC/DRC/lint JSON report
./target/release/tracera lint --json exercises/ex06_4l_mixed_signal.trc

# Inspect core DSL reference (<750 tok), topic docs, or GBNF grammar
./target/release/tracera spec
./target/release/tracera spec --topic routing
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
Exposes exactly **4 tools** (`eval`, `inspect`, `tx`, `export`) with workspace sandboxing, atomic writes, Turn-2 delta summaries, `sync: stale(...)` export tracking, `catch_unwind` panic isolation, and optional `--log session.jsonl`. Supports `.zip`, `.kicad_pcb`, `bom.csv`, `cpl.csv`, `.png` (`both|layers|top|bottom|in1|in2`), `.svg`, `.gltf`, and `.step`.

### 4. KiCad 6/7/8/9 `.kicad_pcb` DRC, Render & Decompiler Oracle
Already have a 2L or 4L KiCad board? Tracera natively parses `.kicad_pcb` files (auto-loading sibling `.kicad_pro` AND `.kicad_dru` custom DRC rules) so you can run exact-nm DRC, connectivity/airwire checks, SI/PI lints, zero-GPU PNG/SVG renders, or decompile directly into editable `.trc` — without installing KiCad:

```bash
# Machine-readable DRC / airwire / SI-PI lint JSON (auto-loads sibling .kicad_pro + .kicad_dru)
./target/release/tracera lint --json path/to/board.kicad_pcb

# Inspect components/nets or decompile an existing KiCad board into editable Tracera-Pipe DSL
./target/release/tracera inspect path/to/board.kicad_pcb
./target/release/tracera decompile path/to/board.kicad_pcb -o board.trc

# Render realistic dual-sided soldermask (--view both), 2L/4L X-ray (--view layers|in1|in2), or SVG
./target/release/tracera render path/to/board.kicad_pcb preview.png --view layers
./target/release/tracera draw path/to/board.kicad_pcb blueprint.svg
```

Also available via:
- **MCP `eval`**: `import_kicad_file("path/to/board.kicad_pcb")` (sandboxed to `--root`) or raw `(kicad_pcb ...)` S-expression input
- **DSL**: `import_kicad(src, rules="jlcpcb_2l")`, `kicad_mod(src)`, and `import_netlist(src)` (KiCad `.net`)
- **Bun / TypeScript SDK**: `lintKicadFile(path, rules?)` and `renderKicadFile(path, outPng, view?, rules?)`
- **Browser / Edge WASM (`@tracera/wasm`)**: `loadTraceraWasm(wasm)` → `evalJson`, `lintKicadJson`, `renderPng`, `renderSvg`, `exportGerberZip`, `exportKicadPcb`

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
    CLI["tracera-cli (single 1.96 MB binary)"]
    WASM["tracera-wasm (zero-proc-macro cdylib -> 467 KB gzipped @tracera/wasm)"]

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
- **[docs/PCB_DESIGN_NOTES.md](docs/PCB_DESIGN_NOTES.md)** — Distilled JLCPCB, Rick Hartley, Sierra Circuits, IPC-2152/2221/7525 handbook
- **[docs/agent_notes/README.md](docs/agent_notes/README.md)** — Hard-won lessons learned from 17 specialized audit, adversarial & engineering agents
