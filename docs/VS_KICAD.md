# Tracera vs KiCad: An Engineering Comparison

> **Core thesis:** Tracera is **not** a replacement for KiCad's interactive GUI CAD suite. Tracera is an **AI-native, headless, deterministic 2L–8L PCB compiler & verification engine** designed to make LLM and CI hardware loops fast, compact, and verifiable — and to hand off cleanly to **KiCad 8/9** whenever human interactive layout, 3D mechanical review, or final sign-off is needed.

All Tracera measurements below are reproducible on your own machine via [`scripts/bench_vs_kicad.sh`](../scripts/bench_vs_kicad.sh). Every KiCad 8.0.9 timing is taken directly from Tracera's real CI verification run (GitHub Actions run `49146281709`, official `kicad/kicad:8.0` container, `0` ERC / `0` DRC / `0` unconnected / `0` schematic parity violations) with hardware clearly attributed.

---

## 1. TL;DR Decision Matrix

| Scenario | Best Choice | Why |
|---|---|---|
| **LLM / coding-agent PCB generation & iteration** | **Tracera** | **37–53× fewer tokens** than KiCad S-expressions, unambiguous GBNF grammar, `15–175 ms` route+DRC turn latency on standard 2L–4L boards (`~0.5–6 s` on dense 50+ part 4L/6L flight controllers), `Arc`-CoW rollback via 4-tool MCP server. |
| **CI/CD headless fab verification, BOM/CPL/Gerber/iBOM generation** | **Tracera** (optionally gated by `kicad-cli`) | Single **`~4.43 MiB`** stripped zero-GPU binary (**`< 5.00 MiB`** budget; split release profile: `opt-level = 3` on hot compute crates `tracera-route`/`tracera-drc`/`i_overlay`, `opt-level = "z"` on cold parsing/I/O crates, `panic = "unwind"`, `~17 MiB` peak RSS) runs natively in Linux/macOS/Windows/WASM without Docker or X11. |
| **Rapid 2L–8L breakout, sensor hub, power/DAQ, or MCU carrier boards** | **Tracera → KiCad 8/9** | Author & autoroute declaratively in Tracera, then inspect in KiCad 8/9 (`Alt+3` 3D viewer, `kicad-cli --schematic-parity`) or browser (`board_ibom.html`). |
| **Manual high-density push-and-shove routing & ergonomic fine-tuning** | **KiCad** | KiCad's interactive PNS router, length-tuning drag tools, and live ratsnest manipulation have no headless substitute. |
| **Multi-sheet hierarchical schematic authoring & SPICE waveform probing** | **KiCad** | Full interactive schematic editor, bus/hierarchical sheet UX, and ngspice GUI waveform plotting. |
| **12L–24L DDR5 / PCIe Gen5 HDI, rigid-flex, or exact vendor mechanical STEP assemblies** | **KiCad** (or commercial EDA) | Beyond Tracera's 2L–8L scope; KiCad also ships 15+ years of curated symbol/footprint/3D STEP libraries. |
| **Auditing or rendering existing KiCad `.kicad_pcb` / `.kicad_sch` files in headless agents** | **Tracera (Oracle Mode)** | Native `.kicad_pcb`/`.kicad_pro`/`.kicad_dru`/`.kicad_sch` parser runs exact-nm ERC/DRC, zero-GPU PNG/SVG renders, and `decompile` back to `.trc` without installing KiCad. |

---

## 2. Real Measured Benchmarks

Reproduce locally anytime:

```bash
cargo build --release
bash scripts/bench_vs_kicad.sh
# Optional: also run live kicad-cli inside Docker (kicad/kicad:8.0.9)
TRACERA_BENCH_DOCKER=1 bash scripts/bench_vs_kicad.sh
```

**Measurement environments (attributed separately — never mixed silently):**
- **Local Workstation (Tracera & Plugins):** `Linux 7.3.5-1-cachyos (x86_64)`, `AMD Ryzen 9 7900X3D` (12C/24T), Tracera `v2.1` stripped release binary (`2,548,752 B` / `2.43 MiB`), Bun `v1.3.14`. Median of `5` runs after `1` warmup; Peak RSS via `os.wait4` (`ru_maxrss`).
- **GitHub Actions CI (KiCad 8.0.9):** Ubuntu 26.04 AWS `us-west-2` hosted runner (`run 49146281709`), official `kicad/kicad:8.0` container (`kicad-cli 8.0.9`). Because CI vCPUs are slower than a desktop Ryzen 9 7900X3D, treat cross-machine timing ratios as order-of-magnitude guidance — or run `TRACERA_BENCH_DOCKER=1 bash scripts/bench_vs_kicad.sh` on your own host for same-CPU numbers.

### Table 1: Representation & LLM Token Efficiency (Exact Same Boards)

Each row compares the hand-authored `.trc` source against the **exact KiCad 8 project** (`.kicad_pcb` + `.kicad_sch` + `.kicad_pro`) exported from that same board and verified clean by `kicad-cli 8.0.9`. Token counts use the standard `bytes / 4` BPE approximation.

| Board | Stackup | Parts / Nets | `.trc` Bytes (Lines) | `.trc` ~Tok | KiCad `.kicad_pcb` | KiCad `.kicad_sch` | KiCad `.kicad_pro` | KiCad Total Bytes (Lines) | KiCad ~Tok | Compression Ratio |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| [`examples/sensor_breakout.trc`](../examples/sensor_breakout.trc) | `2L` | 7 / 4 | 1,640 (36) | 410 | 31,821 | 28,309 | 1,216 | 61,346 (838) | 15,336 | **37.4×** |
| [`examples/usbc_uart_bridge.trc`](../examples/usbc_uart_bridge.trc) | `2L` | 15 / 10 | 2,203 (55) | 551 | 59,649 | 55,831 | 1,464 | 116,944 (1,505) | 29,236 | **53.1×** |
| [`exercises/ex05_usbc_pro_controller.trc`](../exercises/ex05_usbc_pro_controller.trc) | `2L` | 26 / 18 | 4,745 (103) | 1,186 | 121,146 | 87,769 | 1,464 | 210,379 (2,408) | 52,595 | **44.3×** |
| [`exercises/ex06_4l_mixed_signal.trc`](../exercises/ex06_4l_mixed_signal.trc) | `4L 7628` | 28 / 19 | 5,419 (115) | 1,355 | 122,528 | 95,412 | 2,229 | 220,169 (2,551) | 55,042 | **40.6×** |
| [`exercises/ex07_4l_industrial_daq_lqfp32.trc`](../exercises/ex07_4l_industrial_daq_lqfp32.trc) | `4L 7628` | 38 / 27 | 6,696 (142) | 1,674 | 165,268 | 139,320 | 2,982 | 307,570 (3,738) | 76,892 | **45.9×** |
| [`exercises/ex09_4l_compact_imu_hub_3313.trc`](../exercises/ex09_4l_compact_imu_hub_3313.trc) | `4L 3313` | 32 / 19 | 5,257 (106) | 1,314 | 143,480 | 114,469 | 2,229 | 260,178 (3,072) | 65,044 | **49.5×** |
| **Aggregate (6 boards)** | — | 146 / 97 | **25,960 (557)** | **6,490** | 643,892 | 521,110 | 11,584 | **1,176,586 (14,112)** | **294,145** | **45.3×** |

**Why this matters for AI agents:** KiCad's S-expression files are an **explicit geometric exchange format** (every pad polygon, silkscreen segment, UUID, stroke, font effect, copper zone polygon, and track coordinate is materialized). That makes KiCad files great as an archival CAD format, but expensive for LLMs to read, diff, or generate without hallucinating coordinates or breaking schematic-to-PCB UUID parity. A 38-part 4-layer industrial DAQ board consumes **~77k tokens** in KiCad S-expressions vs **~1.7k tokens** in `.trc`.

---

### Table 2A: Tracera Build Latency & Peak RAM (Local Ryzen 9 7900X3D)

- **`tracera eval`**: full compile from `.trc` — parse, parametric footprint generation, constraint legalization, PathFinder autorouting, copper pours, ERC, and exact-nm DRC (`ERC=0 DRC=0 UNROUTED=0`).
- **Full Fab + KiCad + PNG Bundle**: `eval` **plus** Gerber X2/Excellon ZIP, `.kicad_pcb` + `.kicad_pro`, `.kicad_sch`, zero-GPU PCB preview PNG, and zero-GPU `8.0 px/mm` schematic PNG.
- **`tracera lint .kicad_pcb`**: parses the exported `.kicad_pcb` + `.kicad_pro` and runs exact-nm ERC/DRC only (apples-to-apples scope with `kicad-cli pcb drc`).

| Board | Stackup | `tracera eval` (ms) | Eval Min–Max (ms) | Eval Peak RSS | Full Fab+KiCad+PNG Bundle (ms) | Bundle Peak RSS | `tracera lint .kicad_pcb` (ms) |
|---|---|---:|---:|---:|---:|---:|---:|
| `examples/sensor_breakout.trc` | `2L` | **15.1** | 13.5–15.8 | 16.8 MiB | **77.1** | 29.1 MiB | **3.3** |
| `examples/usbc_uart_bridge.trc` | `2L` | **30.6** | 29.3–31.4 | 16.8 MiB | **119.2** | 28.8 MiB | **7.5** |
| `exercises/ex05_usbc_pro_controller.trc` | `2L` | **174.4** | 173.0–178.6 | 16.8 MiB | **287.6** | 29.1 MiB | **94.5** |
| `exercises/ex06_4l_mixed_signal.trc` | `4L 7628` | **119.0** | 117.3–120.2 | 16.8 MiB | **267.9** | 52.3 MiB | **96.8** |
| `exercises/ex07_4l_industrial_daq_lqfp32.trc` | `4L 7628` | **164.1** | 155.3–173.3 | 16.8 MiB | **315.3** | 52.7 MiB | **75.2** |
| `exercises/ex09_4l_compact_imu_hub_3313.trc` | `4L 3313` | **120.0** | 116.6–130.5 | 16.8 MiB | **269.7** | 52.5 MiB | **74.0** |

### Table 2B: Real `kicad-cli 8.0.9` ERC & DRC Timings (GitHub Actions Run `49146281709`)

Measured inside the official `kicad/kicad:8.0` container on Ubuntu 26.04 AWS `us-west-2` runner on the exact same 6 exported boards (`--severity-error --exit-code-violations`; all 6 passed with `0` ERC violations, `0` DRC violations, `0` unconnected items, and `0` schematic parity issues):

| Board | Stackup | `kicad-cli sch erc` (ms) | `kicad-cli pcb drc --refill-zones --schematic-parity` (ms) | Combined ERC+DRC (ms) | Result |
|---|---|---:|---:|---:|---|
| `examples/sensor_breakout` | `2L` | 153.8 | 558.2 | **712.0** | 0 errors / 0 parity issues |
| `examples/usbc_uart_bridge` | `2L` | 158.3 | 573.6 | **731.9** | 0 errors / 0 parity issues |
| `exercises/ex05_usbc_pro_controller` | `2L` | 158.5 | 612.4 | **770.9** | 0 errors / 0 parity issues |
| `exercises/ex06_4l_mixed_signal` | `4L 7628` | 163.3 | 606.0 | **769.3** | 0 errors / 0 parity issues |
| `exercises/ex07_4l_industrial_daq_lqfp32` | `4L 7628` | 166.9 | 621.2 | **788.1** | 0 errors / 0 parity issues |
| `exercises/ex09_4l_compact_imu_hub_3313` | `4L 3313` | 163.6 | 610.7 | **774.3** | 0 errors / 0 parity issues |

> **Container cold-start note:** In the same CI run (`49146281709`), pulling `kicad/kicad:8.0` (`8.0s`) and starting the container (`6.4s`) added **`14.4 s`** of setup overhead before the first `kicad-cli` invocation. In interactive local workflows where KiCad is already installed, per-board `kicad-cli` latency is sub-second (`~0.5–0.8 s`), which is very usable for final CI sign-off — while Tracera's `15–175 ms` loop (including routing!) is tuned for tight multi-turn agent inner loops.

### Table 2C: Tier-2 Plugin Timings (Local Ryzen 9 7900X3D, Bun `v1.3.14`)

#### Persistent Warm Worker & Session Cache (`tracera-plugin-parts`)

| Mode | Workload | Latency (ms) | Notes |
|---|---|---:|---|
| **Cold one-shot CLI** | `tracera eval --allow-plugins parts` (2 parts + route) | **35.3** | Fresh CLI + Bun startup per invocation (Peak RSS `52.4 MiB`) |
| **MCP Turn 1 (cold spawn)** | First `part("basic:...")` in `tracera mcp` session | **54.6** | Spawns persistent Bun worker (`persistent: true`) |
| **MCP Warm Worker** | Distinct uncached `basic:` URIs over live stdio pipe | **2.63** | Zero process spawn (`1.71–4.92 ms` across 7 URIs; **~13× faster** than cold CLI) |
| **MCP Session Cache Hit** | Repeat `basic:` URI from in-memory `part_cache` | **1.81** | Zero IPC (`1.38–2.21 ms` across 7 turns; `Arc`-CoW eval only) |

#### Export & DFM Plugins on `exercises/ex06_4l_mixed_signal.trc` (4L, 28 parts, 19 nets)

*Note: CLI timings include full 4L `eval` (`119.0 ms`). Because `manufacturing` declares both `drc` and `export` capabilities, enabling `--allow-plugins manufacturing` also executes all 6 industrial DFM rules (`dfm.mask_sliver`, `dfm.drill_aspect`, `dfm.copper_balance`, `dfm.vscore_stress`, `dfm.tombstone`, `dfm.bom_missing`), which accounts for ~`410 ms` of the `manufacturing` rows — actual `ibom` HTML generation adds ~`130 ms` and `ipc356` adds `< 10 ms`.*

| Command / Flag | Plugin | Median (ms) | Min–Max (ms) | Output Artifact |
|---|---|---:|---:|---|
| `--export ibom` | `manufacturing` | **659.0** | 636.7–725.1 | `board_ibom.html` (`211,101 B`, zero-CDN interactive viewer) |
| `--export ipc356` | `manufacturing` | **520.8** | 475.9–548.8 | `board.ipc` (`15,018 B`, 80-col IPC-D-356A netlist) |
| `--export gltf-detailed` | `3d` | **234.9** | 232.1–251.3 | `board_detailed.gltf` (`1,031,617 B`, 12 PBR materials) |
| `--export step-detailed` | `3d` | **202.0** | 191.4–220.3 | `board_detailed.step` (`194,038 B`, AP214 solid) |
| `--export specctra-dsn` | `advanced` | **199.4** | 197.3–207.8 | `board.dsn` (`38,510 B`, FreeRouting bridge) |
| `lint --allow-plugins manufacturing` | `manufacturing` | **530.9** | 516.0–563.2 | 6 industrial DFM checks |
| *All 5 exports in one `eval`* | `manufacturing,3d,advanced` | **1,652.1** | 1,564.0–1,714.3 | Reuses persistent `manufacturing` & `3d` workers across exports |

### Table 2D: Binary & Distribution Footprint

Tracera `v2.7.0` uses a **split release profile** (`opt-level = 3` on hot compute crates `tracera-route`, `tracera-drc`, `i_overlay`; `opt-level = "z"` on cold parsing/I/O crates; `lto = true`, `codegen-units = 1`, `strip = true`, and `panic = "unwind"` so MCP `catch_unwind` panic isolation works in release builds), producing a **`~4.43 MiB`** stripped `linux-x64` native binary (**`< 5.00 MiB`** CI budget, zero proc-macros, 9 pure-Rust crates in `Cargo.lock`) and **`~917 KiB`** gzipped / **`~2.47 MiB`** raw `.wasm`. Cross-platform native tarball baselines below are from GitHub Release `v2.0.0` / `v2.1` (`opt-level = "z"`, `panic = "abort"`):

| Distribution Target | Download / Package Size | Installed / Raw Size | Runtime Dependencies |
|---|---:|---:|---|
| **Tracera `linux-x64` (`v2.7.0`)** | `~1.7 MiB` (`.tar.gz`) | **`~4.43 MiB`** (`v2.7.0` stripped, `< 5.00 MiB` budget) | `glibc` only (zero GPU, zero X11) |
| **Tracera `linux-x64` (`v2.1` baseline)** | `1.12 MiB` (`.tar.gz`) | `2.43 MiB` (`v2.1` stripped) | `glibc` only (zero GPU, zero X11) |
| **Tracera `linux-arm64` (`v2.1` baseline)** | `1.06 MiB` (`.tar.gz`) | `~2.4 MiB` | `glibc` only |
| **Tracera `darwin-arm64` (`v2.1` baseline)** | `0.97 MiB` (`.tar.gz`) | `~2.2 MiB` | macOS system libs only |
| **Tracera `darwin-x64` (`v2.1` baseline)** | `1.05 MiB` (`.tar.gz`) | `~2.4 MiB` | macOS system libs only |
| **Tracera `win32-x64` (`v2.1` baseline)** | `1.00 MiB` (`.zip`) | `~2.3 MiB` | Windows CRT only |
| **Tracera `@tracera/wasm` (`v2.7.0`)** | **`~917 KiB`** gzipped | **`~2.47 MiB`** raw `.wasm` | Any browser / Bun / Node / edge JS runtime |
| **KiCad 8/9 Desktop (base + libs)** | ~`1.0–1.5 GB` installer | ~`1.5–2.5 GB` (base) / **`~6–7 GB`** with official 3D STEP/VRML libraries | wxWidgets, OpenGL/Cairo, OCCT, ngspice, Python |
| **KiCad `kicad/kicad:8.0` Docker** | Multi-hundred-MB compressed | `> 1 GB` unpacked OCI layers | Docker / OCI runtime |

---

## 3. Architecture & Plugin System Comparison

### Core Design Philosophy

| Dimension | Tracera (`v2.7.0`) | KiCad (`8.x / 9.x`) |
|---|---|---|
| **Primary Data Model** | Declarative DSL (`.trc`) compiled to immutable `Arc`-CoW integer-nm `BoardState` (`i64`/`i128`, deterministic `BTreeMap`/`BTreeSet`) | Mutable C++ GUI document (`BOARD` / `SCHEMATIC`) serialized to verbose S-expressions |
| **Execution Model** | Single-binary headless compiler + 4-tool stdio MCP server + browser WASM | Desktop C++ GUI app + `kicad-cli` headless subcommands |
| **Determinism** | Byte-for-byte SHA-256 deterministic Gerbers, KiCad exports, renders, and plugin outputs | Mostly deterministic, though GUI interaction history & zone refills introduce churn in git diffs |
| **Version Control / Diffs** | Clean 30–150 line code diffs; PR-reviewable netlists & rules | Hundreds to thousands of lines of coordinate/UUID/polygon diff per small edit |

### Plugin Architecture: Tracera 3-Tier vs KiCad Extensions

| Aspect | Tracera 3-Tier Plugin System | KiCad Plugin Ecosystem |
|---|---|---|
| **Tier 1 (Zero-process reuse)** | `.trc` modules (`import()` / `use()`) — composable subcircuits & custom footprints at native Rust speed | Hierarchical schematic sheets & footprint/symbol libraries (`.kicad_sym`, `.pretty`) |
| **Tier 2 (Out-of-process plugins)** | **Language-agnostic JSON-RPC 2.0 over stdio** (`tracera-plugin-*` in TypeScript/Bun, Python, Rust, Go). 5 hooks: `part`, `drc`, `export`, `transform`, `model3d`. | **KiCad 8:** In-process Python `pcbnew` SWIG bindings (version-coupled, shares GUI memory space). **KiCad 9:** Protobuf IPC API (`kipy`) over local sockets (requires running KiCad process) + Plugin & Content Manager (PCM). |
| **Warm Performance & Caching** | **`persistent: true` warm stdio workers** (`2.63 ms` uncached RPC) + in-memory **session `part_cache`** (`1.81 ms`, max 512 entries, zero IPC). | In-process Python is fast once loaded inside GUI; `kicad-cli` scripts pay per-process startup unless driven via KiCad 9 IPC socket. |
| **Security & Isolation** | **Opt-in trust model & protocol hardening (not an OS sandbox):** plugins are disabled by default and must be opted in by name (`--allow-plugins <csv>`, plus `--trust-workspace-plugins` for repo-local plugins). The host validates manifests against a strict executable allowlist, communicates over bounded JSON-RPC stdio, uses symlink-checked private `0700` cache dirs, enforces timeouts with **`-pgid` process-group `SIGKILL`**, and performs **host-controlled atomic output writes** inside the workspace root. Note that `--offline` sets an advisory environment flag (`TRACERA_OFFLINE=1`) rather than OS-level syscall/network containment — **allowed plugins run with the invoking user's OS process privileges**. | In-process Python plugins run with full user filesystem/network privileges and can crash or corrupt the KiCad GUI process; PCM vets community listings via repository curation rather than runtime sandboxing. |
| **Tier 3 (Compiled-in)** | Zero-dependency Rust traits (`tracera-core/src/plugin.rs`) for embedding inside custom binaries. | C++ source patches / custom KiCad builds. |

### Tracera's 6 Official First-Party Plugins & MCPs (`plugins/`, 0 bytes added to core binary)

| Plugin / MCP | Capabilities | Highlights |
|---|---|---|
| [`tracera-mcp-datasheets`](../plugins/tracera-mcp-datasheets) | MCP (`resolve_part`, `query_datasheet`, `cache_for_tracera`) | Context7-style zero-API-key Datasheet MCP: searches JLCPCB/LCSC, EasyEDA v6 JSON, and official KiCad symbols/footprints, performs on-demand PDF BM25 RAG for pinouts/abs-max/equations, and caches validated `lcsc:Cxxxx` & `kicad:<Lib>:<Sym>` entries for Tracera. |
| [`tracera-plugin-parts`](../plugins/tracera-plugin-parts) | `part` (`basic:`, `lcsc:`, `kicad_sym:`, `pkg:`) | ~130 curated JLCPCB Basic Parts, EasyEDA Standard v6 JSON importer (slots, heights, exact nm), streaming KiCad 6–9 `.kicad_sym` parser, 16 extended IPC-7351B packages (`to220`, `d2pak`, `microsd`, `rj45`, `dip`, etc.), a 21-part datasheet-verified catalog of common modules/MCUs/ICs (`esp32_c3_wroom_02`, `rp2040`, `stm32f103c8t6`, `tps5430ddar`, `ws2812b_5050`, ...), plus Tier-1 `.trc` power/USB-C modules. |
| [`tracera-plugin-3d`](../plugins/tracera-plugin-3d) | `export` (`gltf-detailed`, `step-detailed`), `model3d` | Procedural watertight 2-manifold glTF 2.0 (12 PBR materials, 9 closed-solid archetypes + THT pin tails), real manufacturer model import (VRML97 `.wrl`, STL, OBJ+MTL, STEP envelope/passthrough; sandboxed `KICAD*_3DMODEL_DIR` / `TRACERA_3D_MODEL_DIRS` resolution with archetype fallback) and STEP AP214 mechanical envelope exporter. |
| [`tracera-plugin-advanced`](../plugins/tracera-plugin-advanced) | `transform` (`bga_fanout`, `rf_via_fence`, `bus_match`, `freerouting_import`), `export` (`specctra-dsn`) | Automated BGA dogbone/POFV/microvia fanout, RF CPWG ground-via stitching fences, multi-net bus length matching, and Specctra `.dsn`/`.ses` FreeRouting bridge. |
| [`tracera-plugin-manufacturing`](../plugins/tracera-plugin-manufacturing) | `export` (`ibom`, `ipc356`, `fab-drawing`, `assembly-drawing`), `drc` (6 DFM rules) | **`--export ibom`** (zero-CDN self-contained Interactive HTML BOM & multi-layer canvas inspector with DFM pins & checklist), 80-col **IPC-D-356A** bare-board test netlist, IPC-6012/IPC-A-610 SVG fab/assembly drawings, and 6 industrial DFM checks (`mask_sliver`, `drill_aspect`, `copper_balance`, `vscore_stress`, `tombstone`, `bom_missing`). |
| [`tracera-plugin-spice`](../plugins/tracera-plugin-spice) | `drc` (10 `spice:*` rules), `export` (`spice-report`) | Behavioral SPICE netlist (diodes/LEDs/Zener/TVS, MOSFETs, LDO/buck with real FB dividers, MCU loads) solved by `ngspice -b` or a built-in Newton-Raphson MNA solver: resistor I²R vs package, LED current, short circuits, rail regulation ±5 %, reverse polarity, Vgs(max), EN/NRST RC and gate-drive `.tran`; `spice_report.md` / `.json` / `.cir`. |

---

## 4. Honest Side-by-Side Feature Matrix

| Capability | Tracera (`v2.7.0`) | KiCad (`8.x / 9.x`) | Notes |
|---|---|---|---|
| **Layer Stackups** | 2L, 4L, 6L, 8L (JLCPCB `7628`/`3313`/`2116` presets + microstrip/Wadell stripline `imp_width()`) | Up to 32 copper layers + custom stackup & dielectric editor | KiCad wins > 8L and exotic flex/rigid-flex stackups. |
| **Autorouting** | Built-in 3-phase PathFinder + coupled diff-pair router + meander tuning + FreeRouting `.dsn`/`.ses` bridge | No built-in autorouter (relies on external FreeRouting plugin) | Tracera gives deterministic headless routing out of the box; KiCad wins interactive manual PNS routing. |
| **Differential Pairs & Skew/Gap DRC** | Coupled diff-pair routing + length-skew check (with via Z-barrel) + **`DIFF_PAIR_GAP` coupled-ratio DRC** (`< 70%` coupled / uncoupled detours / cross-layer splits caught) | Interactive diff-pair router, skew tuning, custom DRC rules (`.kicad_dru`) | Both catch skew & gap issues; KiCad adds interactive meander dragging. |
| **HDI Vias & BGA Fanout** | Blind, buried & microvia spans + IPC-2226 aspect ratio + per-span Excellon + parametric JEDEC `bga(...)` + `bga_fanout` plugin | Full blind/buried/microvia support + interactive fanout & tear-down | KiCad wins complex stacked microvia / fine-pitch dense BGA hand-fanout. |
| **Schematics & Multi-Sheet** | On-demand auto-generated schematics (SVG, `8.0 px/mm` zero-GPU PNG, UUID-linked `.kicad_sch`) with **direct local Manhattan wiring** + **automatic multi-sheet pagination** (`> 48` parts) + cross-sheet port markers (`S1`, `S2`) | Full interactive multi-sheet & hierarchical schematic editor | Tracera eliminates manual schematic drawing for code-first boards; KiCad is essential for bespoke human-drawn schematics. |
| **SPICE Simulation** | SPICE3 / `ngspice -b` netlist export (`.cir`), CI-verified | Built-in `ngspice` integration with interactive schematic probing & waveform viewer | KiCad wins interactive analog simulation & plotting. |
| **3D Models & CAD Export** | Core glTF/STEP + detailed `3d` plugin + **automatic KiCad `${KICAD8_3DMODEL_DIR}` pass-through & `.model3d(...)` override** in `.kicad_pcb` | Full OpenGL 3D raytracer/viewer + massive official STEP/VRML library + native STEP/VRML export | Tracera exports ready-to-render `${KICAD8_3DMODEL_DIR}` paths so `Alt+3` in KiCad immediately shows official 3D bodies! |
| **Interactive HTML BOM (`ibom`)** | Built-in via official plugin (`--export ibom` → self-contained `board_ibom.html` with multi-layer canvas, DFM pins & checklist) | Popular third-party community plugin (`InteractiveHtmlBom`) | Tracera generates `ibom` headlessly in CI without launching KiCad. |
| **Manufacturing & Test Exports** | Auto-clipped Gerber X2, per-span Excellon 2 (`G85` slots), JLCPCB BOM/CPL, **IPC-D-356A** (`ipc356`), SVG fab/assembly drawings, **V-score/tab panelization** | Gerber X2, Excellon, BOM/POS, IPC-D-356, IPC-2581, ODB++ (KiCad 9); panelization via KiKit plugin | KiCad 9 adds native IPC-2581/ODB++; Tracera includes native panelization & headless DFM checks. |
| **Zero-GPU Headless & Browser/WASM** | Native zero-GPU PNG/SVG rasterizer + `~917 KiB` gzipped (`~2.47 MiB` raw `.wasm`) `@tracera/wasm` | Requires OS install or Docker container; no WASM build | Huge advantage for cloud agents, web playgrounds, and lightweight CI. |

---

## 5. Where KiCad Still Wins (No Sugarcoating)

Engineers only trust benchmarks that are honest about limitations. **Use KiCad directly (or hand off to KiCad early) when you need:**

1. **Interactive Push-and-Shove (PNS) Routing & High-Density Hand Tuning:** Automated routers — including Tracera's 3-phase PathFinder — are great for clean 2L–8L boards, but an experienced layout engineer shoving traces interactively around dense connectors, tight enclosures, or tricky analog guard rings will still beat any autorouter on aesthetics and space utilization.
2. **15+ Years of Battle-Tested Libraries & Exact Vendor Mechanical STEP Models:** KiCad's official symbol, footprint, and 3D STEP/VRML libraries cover tens of thousands of real-world electromechanical parts (connectors, relays, enclosures, switches) with exact mechanical geometry. Tracera's procedural 3D models and 130-part curated basic library are deliberately lightweight; for tight mechanical interference checks against enclosures, KiCad + official/vendor STEP models remain the gold standard.
3. **Hierarchical Schematic Authoring & Interactive SPICE Debugging:** Tracera's auto-schematic engine (direct Manhattan wiring + auto multi-sheet pagination) produces clean, ERC-clean documentation schematics automatically from `.trc` — great for code-first hardware and AI review. However, if your primary design thinking happens visually on a 10-sheet hierarchical schematic with live `ngspice` AC/transient waveform probing, KiCad's Eeschema GUI is vastly better.
4. **Ultra-Complex High-Speed & Specialty Boards (12L–24L, DDR5, PCIe Gen5, Rigid-Flex):** Tracera deliberately caps its scope at 2L–8L rigid PCBs to stay `< 5.0 MiB` and deterministic. Multi-gigabit DDR/SerDes fly-by topologies, backdrilling, embedded passives, rigid-flex stackups, and 12L–32L boards belong in KiCad (or Altium/Cadence/Siemens).

---

## 6. The Best-of-Both-Worlds Workflow (`Tracera ↔ KiCad 8/9`)

In practice, the highest-leverage workflow is **not** Tracera *instead of* KiCad — it is **Tracera for the fast AI/CI design loop, then KiCad 8/9 for human inspection and optional hand-polish**:

```bash
# 1. AI agent (or engineer) iterates in Tracera at ~15–175 ms/turn until ERC=0 DRC=0 UNROUTED=0,
#    then exports a complete fab + KiCad 8 + interactive HTML BOM handoff bundle:
./target/release/tracera eval --strict --critique \
  --out build/gerbers.zip \
  --kicad build/board.kicad_pcb \
  --kicad-sch build/board.kicad_sch \
  --bom build/bom.csv --cpl build/cpl.csv \
  --render build/preview.png --view layers \
  --schematic build/schematic.png \
  --allow-plugins manufacturing \
  --plugin-dir plugins \
  --export ibom:build \
  --export ipc356:build \
  exercises/ex06_4l_mixed_signal.trc
```

What this single command produces (`< 1 s` total):
- `build/board.kicad_pcb` + sibling `build/board.kicad_pro` — every standard footprint automatically carries `${KICAD8_3DMODEL_DIR}/...` 3D STEP references (or custom `.model3d(...)` overrides), so opening it in **KiCad 8/9** and pressing **`Alt+3`** immediately renders a populated 3D board.
- `build/board.kicad_sch` — UUID-linked to `board.kicad_pcb`, passing real `kicad-cli pcb drc --refill-zones --schematic-parity` with `0` errors and `0` parity mismatches.
- `build/board_ibom.html` — zero-CDN interactive assembly BOM & multi-layer PCB inspector openable in any browser.
- `build/gerbers.zip`, `build/bom.csv`, `build/cpl.csv`, `build/board.ipc` — fab-ready manufacturing outputs.

### Independent KiCad Sign-Off & Optional Round-Trip Back to `.trc`

```bash
# 2. Optional independent gate with real KiCad 8/9 CLI (locally or in CI):
kicad-cli sch erc --severity-error --exit-code-violations build/board.kicad_sch
kicad-cli pcb drc --refill-zones --schematic-parity --severity-error --exit-code-violations build/board.kicad_pcb

# 3. Need to bring human KiCad edits back into an AI agent loop?
#    Tracera natively lints, renders, or decompiles KiCad 6/7/8/9 boards back to editable .trc:
./target/release/tracera lint --rules jlcpcb_4l build/board.kicad_pcb
./target/release/tracera decompile build/board.kicad_pcb -o board_roundtrip.trc
```

With this loop, AI agents never burn 50,000+ tokens wrestling with raw S-expressions or wait on heavy containers during iteration, while human hardware engineers keep full KiCad 8/9 inspectability, schematic-parity verification, and interactive override whenever a board needs human craftsmanship.
