---
name: tracera
description: Design, place, route, verify (ERC/DRC/SI/PI/SPICE), render schematics & PCBs, panelize, and export fab-ready 2L/4L/6L/8L PCBs, KiCad 8 schematics, SPICE physics reports, interactive 3D Layer Inspector HTML & iBOM, and glTF/STEP models in milliseconds to seconds using Tracera v2.7.0 (~4.43 MiB stripped pure-Rust headless binary, < 5.00 MiB budget; split release profile: opt-level = 3 on tracera-route/tracera-drc/i_overlay, opt-level = "z" on cold parsing/I/O crates, panic = "unwind" — CLI, 4-tool MCP server, 6 official plugins/MCPs, Bun/TS SDK, and WASM). Use whenever a task involves PCB layout, incremental routing of partially routed KiCad boards, universal KiCad .kicad_mod/.kicad_sym MCU import, on-demand schematics, Gerber X2, Excellon G85 slots, JLCPCB BOM/CPL, KiCad 6-10 import/export/decompile, behavioral SPICE verification, datasheet lookup, or zero-GPU rendering.
---

# Tracera v2.7.0 — Headless 2L–8L PCB, Schematic, SPICE & 3D Skill

Tracera is a single-binary pure-Rust **2L / 4L / 6L / 8L PCB + on-demand schematic engine** (`~4.43 MiB` stripped native binary, `< 5.00 MiB` release budget; split release profile with `opt-level = 3` on hot compute crates `tracera-route`, `tracera-drc`, `i_overlay`, `opt-level = "z"` on cold parsing/I/O crates, and `panic = "unwind"`; zero GPU, zero external runtime dependencies; `15–175 ms` on standard 2L–4L boards and `~0.5–6 s` on dense 50+ part 4L/6L flight controllers) paired with **6 official zero-core-bloat plugins & MCPs** (`plugins/`).

Direct 1-shot PCB design stays the default. Whenever requested, Tracera also generates crisp `8.0 px/mm` zero-GPU Schematic PNGs, vector SVGs, UUID-linked KiCad 8.0 `.kicad_sch` schematics, behavioral **SPICE physics reports**, interactive **WebGL2 3D Layer Inspector HTML** (`board_3d.html`), interactive **iBOM HTML** (`board_ibom.html`), pre-filled KiCad `.kicad_pcb` + `.kicad_pro`, Gerber X2 ZIP, Excellon (`G85` slots), JLCPCB BOM/CPL, V-score/mouse-bite panels, and glTF/STEP 3D models.

---

## 1. The 8-Step Senior-EE AI PCB Playbook (Read This First!)

Follow this exact workflow on every board so you avoid every common AI PCB mistake:

1. **NEVER guess IC pinouts or abs-max ratings:**
   - First check the **21-part datasheet-verified 80/20 `pkg:` catalog** (`--plugin-dir ./plugins --allow-plugins parts`, full list in `tracera spec --topic footprints` and Section 3 below).
   - For any other IC, call **`tracera-mcp-datasheets`** (`resolve_part` → `query_datasheet(part_id, "pinout"|"abs_max"|"equations")` → `cache_for_tracera(lcsc_id)` → then use `part("lcsc:Cxxxx")`) so pins, NC pins, footprints, and abs-max ratings come from real EasyEDA/KiCad/PDF ground truth.
2. **Choose board outline, layer count & custom footprints honestly:**
   - Use `board(w, h, ...)` for rectangles or **`board_poly([(x, y), ...], rules="jlcpcb_2l", layers=2)`** for polygon / X-frame outlines (3+ vertices; do NOT pipe `| corner_radius` onto `board_poly`).
   - Build custom LGA / FPC / sensor packages with **`custom_footprint(name, pads=[pad(id, at=(x, y), size=(w, h), shape="rect"|"roundrect"|"circle"|"oval", drill=0, hole="none"|"pth"|"npth", slot=(w, h)?)], body=(w, h))`**.
   - Default to **compact 2-layer (`layers=2, rules="jlcpcb_2l", copper_oz=2` for ≥ 2 A)** for `< 60`-part boards without BGA/controlled impedance; use **4L (`jlcpcb_4l`) / 6L (`jlcpcb_6l`) / 8L (`jlcpcb_8l`)** for dense parallel buses, BGA, or impedance-controlled high-speed boards.
   - Keep board dimensions tight (avoid leaving 50% empty FR4).
3. **Partition into functional zones BEFORE placing:**
   - **Power / high-current zone:** co-locate power input connectors, fuses, protection FETs, buck converters, load MOSFETs, and high-current output connectors together so thick traces stay `< 15–30 mm` (`LintPlacementSpan` enforces this automatically!).
   - **Logic / USB / RF zone:** put the MCU, USB-C connector (directly adjacent to MCU USB pins), crystal + load caps (`<= 10 mm`), and UART/debug header together away from noisy switching loops.
   - **RF / PCB antennas:** place wireless modules at a board edge and clear copper under the antenna with **`keepout(w, h, at=(x, y), components=false)`** — **ALWAYS pass `components=false`** on antenna keepouts so `legalize()` never pushes the wireless module off its own antenna!
4. **Watch the top 5 DSL gotchas:**
   - **`edge("north"|"south"|"east"|"west", inset=..., offset=...)` measures `offset` from the EDGE CENTER**, NOT `x=0` / `y=0`! (`offset=0.0` = dead center of that edge.)
   - **Declare `pour(...)` BEFORE `autoroute()`** (on 2L, prefer solid `pour("GND", layer="bottom", clearance=0.25, thermal=true)` alone — single-layer 2L split-GND pockets are automatically healed with top-layer jumper bridges; on 4L, `in1=GND` + `in2=power`).
   - **Do NOT override preset pin aliases with `| pins(...)`** on `usb_c()`, `ams1117()`, `dpak()`, `sot23(3)`, `usblc6()`, `xtal_3225()`, `tact_switch()`, `ch340c()`, or `pkg:*` catalog parts. On `tact_switch()`, connect `SW.A` to the signal and `SW.B` to `GND` (never `nc(["3","4"])`!).
   - **ALWAYS wire all power and GND pins explicitly:** `| unused_nc()` marks **ONLY non-power signal pins** as NC (never power/GND pins — never rely on `unused_nc()` to silence power ERC!).
   - **Use `| thermal_vias(grid=(3,3), drill=0.3, net="GND")`** on ANY grounded exposed pad (`epad` or `"EPAD"` alias on QFN, DFN, ESP32 modules, SOIC-EP — note `qfn`/`dfn` default `epad=0` unless explicitly specified!).
5. **Choose `grid`, budget, and routing mode honestly:**
   - **True defaults:** `autoroute(ripup=25, via_cost=8, grid=0.125, incremental=false, timeout_ms=15000)`. Increasing `timeout_ms` or `ripup` proportionally scales per-pair and global A* pop budgets.
   - Use `grid=0.125` by default; try `grid=0.25` when large boards need faster convergence or more headroom (`autoroute(ripup=35, via_cost=8, grid=0.25, timeout_ms=45000)`). Fine-pitch neckdown is strictly scoped to each net's OWN fine-pitch pads on that pad's layer (high-current power nets never silently neck down across the board!).
   - **Finishing an already partially-routed board or `.kicad_pcb`:** use **`autoroute(incremental=true)`** — it seeds connectivity from existing copper (preserving already-connected pairs without re-routing them), selectively rips up blocking foreign nets only when needed, and auto-heals isolated 2L `GND` pour pockets.
6. **Use semantic placement & auto-clustering:**
   - Use `autoplace()`, `cluster([U1, C1, L1, D3])`, `near()`, `beside()`, `align()`, and `legalize()` (or `legalize(optimize=true)`) to tighten wirelength and eliminate overlaps cleanly.
7. **Verify both DRC/DFM AND SPICE physics (default fab gating + `--strict` exit code!):**
   - Run `tracera lint --plugin-dir ./plugins --allow-plugins parts,spice board.trc` (unknown/misspelt `--allow-plugins` names fail with a hard error). Pass `--rules <preset>` to enforce fab rules on `.kicad_pcb` OR `.trc`.
   - Fab outputs (`.zip`/`.drl`/Gerbers/`.cpl`/`ipc356`) are refused by default on failing boards unless **`--force-export`** is passed; pass **`--strict`** to also exit non-zero (`2`) on `ERC`/`DRC`/`UNROUTED`!
   - Fix **all** `ERC`, `DRC`, `UNROUTED`, hard EE ERC (regulator/IC overvoltage, JST overcurrent, forward-biased shunt diodes, MOSFET D–S shorts), senior-EE layout lints (`LintPlacementSpan`, `LintViaAmpacity`, `LintHotLoopArea`, `LintNoiseCoupling`, `LintThermalAdequacy`, `LintReturnVia`, `LintConnectorAccess`, `LintMlccEdgeStress`), and SPICE physics checks (resistor wattage, LED current, buck FB-divider voltage, reverse-polarity `Vgs`).
8. **Export complete human-reviewable bundles:**
   - Export `--schematic sch.png`, `--render preview.png --view both`, `--export 3d-html:<dir>`, `--export ibom:<dir>`, `--export spice-report:<dir>`, `--kicad board.kicad_pcb` (zones are pre-filled with `(filled_polygon ...)` for direct `kicad-cli pcb drc`), `--kicad-sch circuit.kicad_sch`, `--bom bom.csv`, `--cpl cpl.csv`, and `--out board_gerbers.zip`.

---

## 2. Interfaces & CLI Reference

### Option A — MCP Server (`tracera mcp`) + Datasheet MCP (`tracera-mcp-datasheets`)
```json
{
  "mcpServers": {
    "tracera": {
      "command": "tracera",
      "args": ["mcp", "--root", ".", "--plugin-dir", "./plugins", "--allow-plugins", "parts,3d,spice,manufacturing"]
    },
    "tracera-datasheets": {
      "command": "bun",
      "args": ["run", "plugins/tracera-mcp-datasheets/src/index.ts"]
    }
  }
}
```
Tracera MCP exposes 4 tools (`< 950 o200k` tokens):
- `eval(code, strict=true, out=[], view="both")` — Transactional eval + auto-verify + optional export (`ERR_EVAL` rolls back; `FAIL_VERIFY` commits with auto-undo and still renders debug visuals).
- `inspect(view?, part?, net?, lint?, topic?)` — Bulk `parts`/`nets` tables, part/net drill-down, ERC/DRC/lint coordinates, or progressive docs (`core|workflow|footprints|routing|assembly|rules|schematic|plugins`).
- `tx(action, tag?)` — Instant `Arc`-CoW `checkpoint`, `rollback`, `undo`, `reset`.
- `export(paths, view?, strict=true)` — Batch sandboxed atomic export.

Datasheet MCP (`tracera-mcp-datasheets`) exposes 3 Context7-style tools (zero API keys):
- `resolve_part(query, package_hint?, limit?)` — Search JLCPCB/LCSC + local KiCad symbols.
- `query_datasheet(part_id, topic, max_tokens?)` — Returns compact verified pin table + verbatim datasheet excerpts (`summary|pinout|abs_max|typical_app|equations|strapping|layout`) + copy-paste Tracera snippet.
- `cache_for_tracera(lcsc_id | part_id)` — Saves validated EasyEDA v6 JSON (`lcsc:Cxxxx`) OR official KiCad symbol+footprint (`kicad:<Lib>:<Symbol>` / `kicad_mod:<Lib>:<Fp>`) into `$TRACERA_CACHE_DIR` for `part("lcsc:...")`, `part("kicad:...")`, or `part("kicad_mod:...")`.

### Option B — Native CLI (`tracera`)
```bash
tracera spec [--topic core|workflow|footprints|routing|assembly|rules|schematic|plugins] [--gbnf]
tracera plugin list --plugin-dir ./plugins
tracera lint --plugin-dir ./plugins --allow-plugins parts,spice board.trc
tracera eval --strict --critique --plugin-dir ./plugins --allow-plugins parts,3d,spice,manufacturing \
  --out board_gerbers.zip --kicad board.kicad_pcb --kicad-sch circuit.kicad_sch \
  --bom bom.csv --cpl cpl.csv --render preview.png --schematic sch.png \
  --export 3d-html:./out --export ibom:./out --export spice-report:./out board.trc
tracera decompile board.kicad_pcb -o board.trc   # KiCad 6/7/8/9/10 -> .trc
```

### Option C — KiCad 6/7/8/9/10 Bidirectional Oracle & Incremental Router
Pass any `.kicad_pcb` or `.kicad_sch` directly to `lint`, `inspect`, `render`, `draw`, `decompile`, or `eval` (auto-loads sibling `.kicad_pro` rules). Exported `.kicad_pcb` files include pre-filled `(filled_polygon ...)` zones so `kicad-cli pcb drc --schematic-parity` passes directly with zero manual zone-refill step.

---

## 3. Built-In 6 Official Plugins & 21 Verified 80/20 `pkg:` Parts

Enable with `--plugin-dir ./plugins --allow-plugins parts,3d,spice,manufacturing,advanced`:

- **`parts` (38 `pkg:` footprints + ~130 `basic:` + `lcsc:Cxxxx` + universal `kicad:<Lib>:<Symbol>` / `kicad_mod:<Lib>:<Fp>` / `kicad_sym:`):**
  - **Universal External MCU/IC Importer:** Import ANY KiCad/vendor MCU or module via `part("kicad:<Lib>:<Symbol>")` (pairs `.kicad_sym` pin names/types/NC with real `.kicad_mod`), `part("kicad_mod:<Lib>:<Fp>")`, or core DSL `kicad_mod_file("path/to/part.kicad_mod")` (sandboxed, zero plugin needed). Fetch any official KiCad part via `bun run plugins/tracera-plugin-parts/scripts/fetch-kicad.ts <Lib>:<Symbol>` or `cache_for_tracera(part_id="kicad:<Lib>:<Symbol>")`.
  - **Wireless (castellated, `allow_edge_overhang`, `3.6V`, silver 3D RF shield):** `pkg:esp32_s3_wroom_1`, `pkg:esp32_wroom_32e`, `pkg:esp32_c3_wroom_02`, `pkg:esp32_c3_mini_1`, `pkg:esp32_c6_wroom_1`, `pkg:esp32_s3_mini_1`, `pkg:rak3172`
  - **Bare MCUs:** `pkg:rp2040`, `pkg:stm32f103c8t6`, `pkg:stm32f405rgt6`, `pkg:atmega328p`
  - **Power / USB / Comms / LED / Motor / Sensor:** `pkg:tps5430ddar`, `pkg:mp1584en`, `pkg:tp4056`, `pkg:ap2112k_3v3`, `pkg:ch340n`, `pkg:cp2102n`, `pkg:usblc6_2sc6`, `pkg:sn65hvd230`, `pkg:ws2812b_5050`, `pkg:drv8833`, `pkg:ina219`
  - **Extended passives/mechanical:** `pkg:0201`, `pkg:smc`, `pkg:sod523`, `pkg:sot89`, `pkg:sot323`, `pkg:d2pak`, `pkg:to220`, `pkg:to92`, `pkg:dip:N`, `pkg:xtal_2pin`, `pkg:inductor_shielded`, `pkg:electrolytic_smd`, `pkg:electrolytic_radial`, `pkg:microsd`, `pkg:rj45`, `pkg:barrel_jack`
- **`spice`:** `ngspice -b` + built-in pure-TS MNA solver (`drc/check` + `--export spice-report:<dir>` → `spice_report.md`, `spice_report.json`, `spice_netlist.cir`).
- **`3d`:** `--export 3d-html:<dir>` (WebGL2 viewer with Solo/Peel/Stack/Ghost Layer Inspector + exact Morton Earcut pours), `gltf-detailed`, `step-detailed`, plus real `.wrl`/`.stl`/`.obj`/`.step` model import via `| model3d(...)` and `TRACERA_3D_MODEL_DIRS` / `KICAD8_3DMODEL_DIR`.
- **`manufacturing`:** `--export ibom:<dir>` (`board_ibom.html`), `ipc356`, `fab-drawing`, `assembly-drawing`, industrial DFM checks.
- **`advanced`:** `plugin("bga_fanout", ...)`, `plugin("bus_match", ...)`, `plugin("rf_via_fence", ...)`, `--export specctra-dsn:<dir>`.
- **`tracera-mcp-datasheets`:** Standalone Context7-style Datasheet MCP server.
- **Tier-1 `.trc` reusable sub-circuits (`modules/std/`, pass `--module-dir ./modules`):** `use("std/usbc_5v")`, `std/ldo_3v3`, `std/xtal_3225`, `std/i2c_pullups`, `std/can_bus`, `std/mosfet_lowside`.
