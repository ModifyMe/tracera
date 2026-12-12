# Tracera

**Pure-Rust, zero-bloat, AI-native headless 2-layer PCB design engine & KiCad DRC/render oracle** — ~1.9 MB single binary, zero GPU required, routing + exact-nm ERC/DRC + copper pours + fab-ready Gerbers in **5–40 ms**.

Built for LLM coding agents, automated hardware pipelines, and engineers who want declarative, version-controllable PCBs (or a `< 50 ms` headless DRC & PNG/SVG oracle for existing KiCad 6/7/8/9 `.kicad_pcb` boards) that compile straight to JLCPCB / PCBWay / OSH Park manufacturing files and KiCad 8 handoff.

---

## Why Tracera?

| Property | Tracera |
|---|---|
| **Binary size** | **1.9 MB** stripped native binary (only 9 tiny pure-Rust crates in `Cargo.lock`, zero proc-macros) |
| **Speed** | **4.7–35.8 ms** end-to-end (DSL eval → legalize → 2L A\* route → meander → teardrops → integer pours → ERC/DRC → Gerber ZIP) |
| **Precision** | Exact `i64` nanometer storage + `i128` geometric predicates + pure-`i32` Felzenszwalb-Huttenlocher EDF + integer `i_overlay` pours |
| **Determinism** | Byte-for-byte identical `.zip`, `.kicad_pcb`, `.kicad_pro`, `bom.csv`, `cpl.csv` across runs (fixed `1980-01-01` ZIP timestamps, `BTreeMap` everywhere) |
| **Fab & KiCad** | Gerber X2 (`G01*`, `%TA.AperFunction`, literal pre-rotated macros, `Negative` soldermask) + Excellon 2 (`G85` slots) + JLCPCB BOM/CPL + KiCad 6/7/8/9 **bidirectional** (`.kicad_pcb`/`.kicad_pro`/`.kicad_mod` reader + KiCad 8 writer) + zero-GPU PNG/SVG |
| **AI-native** | Compact pipe DSL (`< 750` core spec tokens), unambiguous GBNF grammar, 4-tool MCP server (`< 950` schema tokens), `Arc`-CoW Turn-2 delta & rollback, Bun/TypeScript SDK |

---

## Quick Start

### 1. Native Rust CLI
```bash
cargo build --release

# Route, strictly verify (ERC=0 DRC=0 UNROUTED=0), export Gerbers + KiCad 8 + PNG
./target/release/tracera eval --strict --critique \
  --out board_gerbers.zip \
  --kicad board.kicad_pcb \
  --bom bom.csv --cpl cpl.csv \
  --render preview.png --view both \
  examples/usbc_uart_bridge.trc

# Machine-readable ERC/DRC/lint JSON report
./target/release/tracera lint --json exercises/ex04_qfn24_mcu_mini.trc

# Inspect core DSL reference (<750 tok) or GBNF grammar
./target/release/tracera spec
./target/release/tracera spec --gbnf
```

### 2. Bun / npm Precompiled Binary & TypeScript SDK
```bash
# Stage the 1.8 MB native binary into packages/tracera-<os>-<arch>
bun packages/scripts/stage-binary.mjs

# Run CLI via Bun launcher (~0.16 ms resolution)
bun packages/tracera/bin/tracera.mjs eval --strict examples/sensor_breakout.trc

# Run Bun SDK test suite
cd packages/tracera && bun test
```

```ts
import { TraceraSession } from "tracera";

await using session = await TraceraSession.open({ root: "." });
const res = await session.eval(`
  board(30, 20) | corner_radius(2.0) | teardrops()
  J1 = header(1, 3) | pins(1="VIN", 2="GND", 3="OUT") | dnp() | edge("west", inset=3.0)
  U1 = dfn(8, pitch=0.5, body=3.0, epad=1.6, unused="nc") | pins(1="VIN", 2="GND", 5="OUT", epad="GND") | thermal_vias(grid=(1,1), drill=0.3, net="GND") | at("center")
  C1 = cap("0805", "10uF") | lcsc("C15850") | near(U1.VIN, gap=1.2, side="north")
  R1 = res("0603", "10k") | lcsc("C25804") | near(U1.OUT, gap=1.2, side="east")
  net("VIN", [J1.VIN, U1.VIN, C1.1]) | class(current=2.0, voltage=24) | power_source()
  net("OUT", [U1.OUT, R1.1, J1.OUT]) | class(current=1.0)
  net("GND", [J1.GND, U1.GND, C1.2, R1.2])
  pour("GND", layer="bottom")
  legalize()
  autoroute()
`, { strict: true, out: ["board.zip", "board.kicad_pcb", "preview.png"], view: "both" });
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
Exposes exactly **4 tools** (`eval`, `inspect`, `tx`, `export`) with workspace sandboxing, atomic writes, Turn-2 delta summaries, `sync: stale(...)` export tracking, `catch_unwind` panic isolation, and optional `--log session.jsonl`.

### 4. KiCad 6/7/8/9 `.kicad_pcb` DRC & Render Oracle
Already have a KiCad board? Tracera natively parses `.kicad_pcb` files (and automatically loads sibling `.kicad_pro` design rules) so you can run exact-nm DRC, connectivity/airwire checks, SI/PI lints, and zero-GPU PNG/SVG renders in milliseconds — without installing KiCad:

```bash
# Machine-readable DRC / airwire / SI-PI lint JSON (auto-loads sibling .kicad_pro)
./target/release/tracera lint --json path/to/board.kicad_pcb

# Quick summary or component/net inspection
./target/release/tracera inspect path/to/board.kicad_pcb

# Render realistic dual-sided soldermask (--view both) or F.Cu/B.Cu X-ray (--view layers)
./target/release/tracera render path/to/board.kicad_pcb preview.png --view layers
./target/release/tracera draw path/to/board.kicad_pcb blueprint.svg
```

Also available via:
- **MCP `eval`**: `import_kicad_file("path/to/board.kicad_pcb")` (sandboxed to `--root`) or raw `(kicad_pcb ...)` S-expression input
- **DSL**: `import_kicad(src, rules="jlcpcb_2l")`
- **Bun / TypeScript SDK**: `lintKicadFile(path, rules?)` and `renderKicadFile(path, outPng, view?, rules?)`

---

## Verified Reference & Exercise Benchmarks (Release Build)

All boards pass `--strict` (`ERC=0 DRC=0 UNROUTED=0`, `0` acid traps, `0` silkscreen warnings):

| Board | Parts | Nets | Headless + ZIP | + PNG (`both`) | Highlights |
|---|---:|---:|---:|---:|---|
| [ex01_blinky_indicator.trc](exercises/ex01_blinky_indicator.trc) | 8 | 5 | **4.7 ms** | **12.5 ms** | Starter board, 0 lints |
| [sensor_breakout.trc](examples/sensor_breakout.trc) | 7 | 4 | **8.5 ms** | **17.5 ms** | QFN-16 + `1×1` thermal via, 2 vias |
| [usbc_uart_bridge.trc](examples/usbc_uart_bridge.trc) | 15 | 10 | **17.9 ms** | **39.5 ms** | USB-C (`C165948` `G85` slots) + CH340C + AMS1117 |
| [ex03_qwiic_i2c_eeprom.trc](exercises/ex03_qwiic_i2c_eeprom.trc) | 12 | 4 | **24.0 ms** | **37.3 ms** | JST-SH Qwiic + SOIC-8 + 3 asymmetric fiducials |
| [ex02_usbc_ldo_psu.trc](exercises/ex02_usbc_ldo_psu.trc) | 13 | 6 | **25.6 ms** | **45.2 ms** | Dual-layer GND pours + 23 stitch vias |
| [ex04_qfn24_mcu_mini.trc](exercises/ex04_qfn24_mcu_mini.trc) | 20 | 16 | **35.8 ms** | **57.5 ms** | QFN-24 (`2×2` thermal vias) + meandered USB diff-pair |

---

## Architecture (Zero-Cycle 9-Crate DAG)

```mermaid
flowchart TD
    CORE["tracera-core (0 workspace deps: i64/i128 geom, Arc-CoW BoardState, IPC-2152/2221, refdes)"]
    FP["tracera-fp (IPC-7351 passives, QFN/DFN/LQFP/SOIC, presets, .kicad_mod)"]
    LANG["tracera-lang (lexer, parser, DAG placer, eval, GBNF)"]
    DRC["tracera-drc (read-only ERC, exact-nm DRC, Union-Find, SI/PI lints)"]
    ROUTE["tracera-route (i32 FH EDF, 2L A*, octilinear smooth, meander, teardrops, i_overlay pours)"]
    EXPORT["tracera-export (Gerber X2, Excellon G85, JLCPCB BOM/CPL, KiCad 8, ZIP)"]
    RENDER["tracera-render (zero-GPU 4-ch SDF PNG + SVG blueprint)"]
    MCP["tracera-mcp (Session, 4-tool stdio JSON-RPC, sandbox)"]
    CLI["tracera-cli (single 1.8 MB binary)"]

    CORE --> FP --> LANG
    CORE --> DRC --> ROUTE
    CORE --> EXPORT
    CORE --> RENDER
    LANG & ROUTE & DRC & EXPORT & RENDER --> MCP --> CLI
```

---

## LLM & Contributor Guides

- **[llms.txt](llms.txt)** — Single-read LLM entry point (DSL cheat sheet, MCP loop, JLCPCB 2L design rules)
- **[SKILL.md](SKILL.md)** — Agent skill instructions (ready for Antigravity / Claude Code / Codex)
- **[AGENTS.md](AGENTS.md)** — Coding-agent & contributor architecture guide + golden invariants
- **[grammar/tracera_pipe.gbnf](grammar/tracera_pipe.gbnf)** — Unambiguous constrained-decoding grammar
- **[docs/PCB_DESIGN_NOTES.md](docs/PCB_DESIGN_NOTES.md)** — Distilled JLCPCB, Rick Hartley, Sierra Circuits, IPC-2152/2221/7525 handbook
- **[docs/agent_notes/README.md](docs/agent_notes/README.md)** — Hard-won lessons learned from 9 audit & adversarial review agents
