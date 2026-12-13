---
name: tracera
description: Design, place, route, verify (ERC/circuit-lint/DRC/SI/PI), render schematics & PCBs, panelize, and export fab-ready 2-layer & 4-layer PCBs, KiCad 8 schematics, SPICE3 netlists, and 3D glTF/STEP models in milliseconds using Tracera v1.4 (a ~2.47 MB pure-Rust headless engine — CLI, 4-tool MCP server, Bun/TS SDK, and WASM). Use whenever a task involves 2L/4L PCB layout, on-demand schematics, Gerber X2/RS-274X, Excellon G85 slots, JLCPCB BOM/CPL, KiCad 6/7/8/9 .kicad_sch/.kicad_pcb/.kicad_pro/.kicad_dru/.net import/export/decompile, SPICE3 .cir, 3D glTF/STEP, panelization, IPC-2152/2221 sizing, or zero-GPU rendering.
---

# Tracera v1.4 — Headless 2-Layer & 4-Layer PCB + On-Demand Schematic Skill

Tracera is a single-binary pure-Rust **2-layer & 4-layer PCB + schematic** engine built for AI agents. Direct 1-shot PCB design stays the default; whenever requested, Tracera also generates crisp `8.0 px/mm` zero-GPU Schematic PNGs, vector Schematic SVGs, UUID-linked KiCad 8.0 `.kicad_sch` schematics (passing real `kicad-cli sch erc`), and runnable SPICE3/ngspice `.cir` netlists — or evaluates Phase-1 circuit-only `.trc` files (no `board(...)` required) with 10 pre-layout circuit lint rules. It also exports byte-deterministic 9-file 2L / 11-file 4L Gerber X2 ZIP, Excellon (`G85` slots), JLCPCB BOM/CPL, KiCad 8.0 `.kicad_pcb` + v3 `.kicad_pro`, V-score/mouse-bite panels, and zero-dep **glTF 2.0 + STEP AP214 3D** models in milliseconds.

## 1. Interfaces

### Option A — MCP Server (`tracera mcp`)
```json
{
  "mcpServers": {
    "tracera": {
      "command": "tracera",
      "args": ["mcp", "--root", "."]
    }
  }
}
```
4 tools (`< 950 o200k` tokens total):
- `eval(code, strict=true, out=[], view="both")` — Transactional eval + auto-verify + optional export. Parse/runtime/path errors genuinely roll back (`ERR_EVAL`). ERC/DRC/unrouted failures commit with an auto-undo snapshot (`FAIL_VERIFY`), still render debug `.png`/`.svg`/`.kicad_pcb`, and refuse fab exports (`.zip`/`.drl`/`.csv`) until clean. Turn 2+ emits `delta:` diffs and `sync: stale(...)` export warnings.
- `inspect(view?, part?, net?, lint?, topic?)` — Bulk `parts`/`nets` tables, part/net drill-down, full ERC/DRC/lint coordinates, or progressive-disclosure docs (`core|footprints|routing|assembly|rules`).
- `tx(action, tag?)` — Instant `Arc`-CoW `checkpoint`, `rollback`, `undo`, `reset`.
- `export(paths, view?, strict=true)` — Batch sandboxed atomic export.

### Option B — Native CLI (`tracera`) or Bun/npm Precompiled Launcher
```bash
tracera spec                                        # <750-token core DSL reference
tracera spec --topic footprints|routing|assembly|rules
tracera spec --gbnf                                 # Unambiguous GBNF grammar
tracera eval --strict --critique \
  --out board_gerbers.zip --kicad board.kicad_pcb \
  --bom bom.csv --cpl cpl.csv \
  --render preview.png --view both \
  --draw blueprint.svg board.trc
tracera lint --json board.trc                       # Machine-readable JSON report
```
Or via Bun (`packages/tracera`): `bun packages/tracera/bin/tracera.mjs ...` or `import { TraceraSession, lintKicadFile, renderKicadFile } from "tracera"`.

### Option C — KiCad 6/7/8/9 `.kicad_pcb` DRC & Render Oracle
Tracera natively reads KiCad `.kicad_pcb` boards (and automatically picks up sibling `.kicad_pro` design rules) so you can use it as a headless `< 50 ms` ERC/DRC/connectivity/SI/PI & PNG/SVG oracle on external KiCad projects:
```bash
# CLI: lint, inspect, or render any .kicad_pcb directly (optional --rules preset)
tracera lint --json path/to/board.kicad_pcb
tracera inspect path/to/board.kicad_pcb
tracera render path/to/board.kicad_pcb preview.png --view layers
tracera draw path/to/board.kicad_pcb blueprint.svg
```
- **MCP `eval`:** pass raw `(kicad_pcb ...)` S-expression text OR call `import_kicad_file("path/to/board.kicad_pcb")` (workspace-sandboxed, auto-loads sibling `.kicad_pro`), then run `inspect(lint=true)` / `export(["preview.png"], view="layers")`.
- **DSL:** `import_kicad(kicad_pcb_string, rules="jlcpcb_2l")`.
- **Bun/TS SDK:** `await lintKicadFile("board.kicad_pcb")` and `await renderKicadFile("board.kicad_pcb", "preview.png", "layers")`.

## 2. Best Practices for AI Agents (Aligned with `docs/PCB_DESIGN_NOTES.md`)

1. **Declare `pour("GND", layer="bottom")` BEFORE `autoroute()`** so the router preserves an unbroken bottom ground reference plane (`F.Cu` primary, short `B.Cu` jumpers only) and drops short fanout GND vias automatically (never via-in-pad on `0402`/`0603` passives). Only one full-board pour per layer is permitted.
2. **Use IPC-2152 / IPC-2221 physics helpers on power & HV nets:** `| class(current=2.0, voltage=24)` auto-sizes width (`oz^-0.65`) and bare Column B2 clearance (avoid `coated=true` above `30 V` unless certified conformal coating is specified).
3. **Use `diff_pair("USB_DP", "USB_DN", max_skew=2.0)` and `board(...) | teardrops()`:** Tracera automatically length-matches differential pairs with 45°-chamfered trombone meanders and adds DRC-gated drilled-junction teardrops on vias & solid PTH pads.
4. **Place decoupling caps `< 5 mm` from every IC power pin** (`near(U1.VDD, gap=0.8)`), and add **`>= 3` asymmetric `fiducial(at=(x,y))`** with centers `>= 3.85 mm` from board edges whenever fine-pitch (`<= 0.5 mm`) ICs are populated.
5. **Use verified presets & semantic placement** (`edge`, `near`, `beside`, `align`, `dfn`, `qfn`) + `legalize()` instead of fragile hardcoded coordinates. Use `def` macros (persisted across Turn 2!) and `[... | ref("D" + str(i)) for i in range(n)]` for repeated circuits.
6. **Never invent LCSC codes:** put verified `C...` codes in `lcsc("C14663")` (distinct from `mpn()`), and mark THT headers/debug pins `dnp()` to exclude them from JLCPCB BOM/CPL.
7. **Always visually verify** with `--view both` (`TOP` / `BOTTOM (MIRRORED)` realistic soldermask) and `--view layers` (`F.Cu` red + `B.Cu` blue + legend + mm ruler + courtyards + `1.0 mm` refdes + yellow airwires + magenta DRC markers) before shipping Gerbers.
