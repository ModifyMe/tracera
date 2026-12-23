# AGENTS.md — Tracera Coding-Agent & Contributor Guide

This file is the authoritative engineering manual for AI coding agents and human contributors modifying Tracera (`v2.7.0`). Read this before editing any crate or plugin.
For *using* Tracera to design PCBs, read [SKILL.md](SKILL.md) and [llms.txt](llms.txt) (or run `tracera spec --topic workflow`).

---

## 1. Non-Negotiable Architecture & Budgets

1. **Strict Zero-Cycle Crate DAG:**
   - `tracera-core` has **0 workspace dependencies** and **0 external dependencies** (DAG root). Never import AST, routing, or DRC policy into `tracera-core`.
   - `tracera-drc` depends ONLY on `tracera-core` and is strictly read-only (`&BoardState`).
   - `tracera-route` depends one-way on `{tracera-core, tracera-drc, i_overlay}`.
   - `tracera-lang` depends ONLY on `{tracera-core, tracera-fp}` and calls routing/pours/DRC strictly through `tracera_core::EvalHooks`.
   - `tracera-export` depends on `{tracera-core, tracera-route, miniz_oxide}` (for pre-filled KiCad zone polygons + ZIP). `tracera-render` depends ONLY on `{tracera-core, miniz_oxide}`.
   - `tracera-mcp` wires `EngineHooks` + `Session` + Tier-2 plugin host + 4-tool JSON-RPC; `tracera-cli` is a thin wrapper.
2. **Zero Core Bloat & Plugin-First Architecture:**
   - External crates in `Cargo.lock` must stay minimal (`miniz_oxide`, `i_overlay` + transitive `i_*`/`libm`/`adler2`, `pico-args`). **Do NOT add `serde`, `clap`, `geo`, `regex`, `zip`, `syn`, `proc-macro2`, or `wasm-bindgen` to default workspace members.**
   - **Hard CI budget:** `~4.43 MiB` stripped native binary (**`< 5.00 MiB`** / `5,242,880 B` budget; split release profile: `opt-level = 3` on hot compute crates `tracera-route`, `tracera-drc`, `i_overlay`; `opt-level = "z"` on cold parsing/I/O crates; `lto = true`, `codegen-units = 1`, `strip = true`, `panic = "unwind"` for real MCP `catch_unwind` isolation, plus `.cargo/config.toml` LLD ICF & type-erased `tracera_core::compact_sort`). Always use `tracera_core::compact_sort` / `compact_sort_by` (NEVER `Vec::sort_unstable` / `sort_by` on new types!) and `#[inline(never)]` on cold paths.
   - **Performance envelope:** `15–175 ms` on standard 2L–4L boards; `~0.5–6 s` on dense 50+ part 4L/6L flight controllers.
   - Put part catalogs, 3D model loaders, SPICE simulation, interactive HTML viewers, and datasheet MCPs in `plugins/` (**`0 B` in Rust core!**).
3. **Token Budgets:**
   - `core_spec_text()` (`crates/tracera-mcp/src/session.rs`): **`< 2,200 bytes` (`< 750 o200k tokens`)**. Offload detailed reference docs to `try_topic_spec_text(topic)` (`workflow|footprints|routing|assembly|rules|schematic|plugins`).
   - MCP `tool_schemas()` (`crates/tracera-mcp/src/server.rs`): **strictly 4 tools** (`eval`, `inspect`, `tx`, `export`), **`< 950 o200k tokens`**.
4. **100% Determinism:**
   - Use `BTreeMap` / `BTreeSet` everywhere (never `HashMap` / `HashSet` iteration in outputs, routing, or DRC).
   - Store all geometry in `i64` nm and compute predicates in `i128` (or pure `i32` in the FH distance transform).
   - Fixed `1980-01-01` timestamps in `tracera-export/src/zip.rs`.
   - Gate OS-only code cleanly (`Watchdog` in `router.rs` uses `#[cfg(not(target_arch = "wasm32"))]`; `tracera-mcp` uses `feature = "native"`).

---

## 2. Official First-Party Plugins (`plugins/`, 0 B in Core)

| Plugin / MCP | Purpose | Tests |
|---|---|---|
| `plugins/tracera-mcp-datasheets` | Context7-style Datasheet MCP (`resolve_part`, `query_datasheet`, `cache_for_tracera`) | `bun test` (`176`) |
| `plugins/tracera-plugin-parts` | 38 `pkg:` footprints (incl. 21-part 80/20 IC catalog in `src/ic_catalog.ts`), ~130 `basic:`, `lcsc:`, `kicad_sym:` | `bun test` (`42`) |
| `plugins/tracera-plugin-3d` | WebGL2 `3d-html` w/ Layer Inspector + Morton Earcut, glTF/STEP, real `.wrl`/`.stl`/`.obj`/`.step` model import | `bun test` (`27`) |
| `plugins/tracera-plugin-spice` | Behavioral SPICE physics verifier (`ngspice -b` + built-in pure-TS MNA solver, `--export spice-report`) | `bun test` (`30`) |
| `plugins/tracera-plugin-manufacturing` | Interactive HTML BOM (`ibom`), IPC-D-356A, Fab/Assembly SVG drawings, industrial DFM | `bun test` (`23`) |
| `plugins/tracera-plugin-advanced` | BGA fanout, bus length matching, RF CPWG via fence, FreeRouting `.dsn`/`.ses` | `bun test` (`17`) |

---

## 3. Golden Invariants (Distilled From All Audit & Adversarial Rounds)

Full proofs live in [docs/agent_notes/README.md](docs/agent_notes/README.md) and [docs/PCB_DESIGN_NOTES.md](docs/PCB_DESIGN_NOTES.md). Never violate these:

1. **Materialize Once, Consume Everywhere:** Pours, drilled-junction teardrops, `pad_slot_capsule(pad)`, and `1.0 mm` collision-free auto-refdes (`SilkLabel.auto_refdes`) are materialized into `BoardState` BEFORE DRC so DRC, Gerber, KiCad 8, PNG, and SVG share one identical geometry source.
2. **Gerber X2 Strictness (`gerber.rs`):**
   - Emit mandatory `G01*` in every header; `%TF.FilePolarity,Negative*%` on `.GTS`/`.GBS`; omit `FilePolarity` on `Profile,NP` (`.GKO`); `%TA.AperFunction,...*%` before aperture definitions.
   - Never use 5-parameter rotated Circle Prim `1` or `$` arithmetic/unary minus in macros. Swap `(w, h)` at `90°/270°`, pre-dispatch degenerate `2r >= w|h`, emit literal `%AMTRR`/`%AMTOB`, and ALWAYS pass `0` as Prim `20`'s 7th `<Rotation>` param when endpoints are pre-rotated.
3. **KiCad 8.0 (`20240108`) Exact C++ Parser Tokens (`kicad.rs`, `kicad_sch.rs`):**
   - Native teardrops use **`(curve_points 0)`** — NEVER `(curved_edges yes)`.
   - Zone island removal uses **`(island_removal_mode 0)`** (`0 = ALWAYS`, `1 = NEVER`, `2 = AREA`); emit pre-filled **`(filled_polygon ...)`** copper polygons so `kicad-cli pcb drc` sees connected planes immediately.
   - Solid thermal-exempt pads emit `(zone_connect 2)`. Never emit KiCad 9 `(tenting ...)` in a `20240108` file; use mask circles for untented vias.
   - `.kicad_pro` uses `net_settings.meta.version = 3`, `"via_diameter"`, and `"netclass_patterns"`.
4. **Bottom CPL Rotation (`assembly.rs`):** `local_to_board` applies X-mirror $M_x$ then $R(\theta)$, so bottom JLCPCB rotation is `norm_mdeg(-comp.rot_mdeg + comp.cpl_rot_offset_mdeg)`. Keep Gerber, Excellon, and CPL on one shared origin.
5. **Pure-Integer `i32` FH DT & Sound Router (`router.rs`, `incremental.rs`, `pours.rs`):**
   - Always use `num.div_euclid(den)` (NEVER Rust `/`), `DT_INF = 100_000_000`, skip `f[q] >= DT_INF` + all-`DT_INF` guard.
   - EDF fast path MUST use Euclidean `ceil(L2/2) + snap_nm` (never Chebyshev $L_\infty$). Never fast-reject `via_is_clear` on an all-net EDF; use `drill_hash`. Never skip `net_id == 0` obstacles.
   - Fine-pitch neckdown MUST be strictly per-net and per-layer (only around that net's own fine-pitch pads; high-current power nets never silently neck down across the board).
   - Always scale pop budgets with `timeout_ms`/`ripup`, preserve reserved plane-via drop budget for poured nets, seed existing copper connectivity in `incremental=true`, support single-layer 2L split-pour pocket healing (`heal_plane_pockets`), validate `--allow-plugins` loudly against discovered plugins (`StdioPluginHost::validate_allowed_plugins`), run single-ended acute-foldback + `90° -> 45°` corner chamfering strictly DRC-gated, and never mutate untouched nets during `incremental=true` except via transactional rip-up/rollback.
6. **DRC & EE Lints (`drc.rs`, `circuit_lint.rs`, `drc_ee_opt.rs`, `drc_dfm_opt.rs`):**
   - Same-net pad pairs are exempt from `DrcMaskBridge` (gang solder-mask openings are legal in KiCad/JLCPCB).
   - Multi-piece KiCad courtyards live on `Component` so concave/annotated modules don't trigger false overlaps.
   - Expand `drc.rs` `SpatialHash` by `max_board_clr`; enforce asymmetric HV clearances cleanly.
7. **IPC-2152 / IPC-2221 (`rules.rs`):** Scale trace width by `oz^-0.65`, log-log interpolation ($I^{1.38}$ > 5 A), and `(10/ΔT)^0.61` (`5..100°C`). Default to Bare Column B2 (`coated=false`).
8. **GBNF vs Lexer Parity (`grammar/tracera_pipe.gbnf`):** Keep grammar & lexer synchronized; reserved words excluded via 3-branch positive prefix trie.
9. **Test-With-Fix Rule:** Every bug fix or feature MUST include a crate-local (or plugin-local) unit test in the same commit.

---

## 4. Standard Verification Commands

Run before every commit or PR:
```bash
# 1. Full Rust workspace tests + clippy
cargo test --workspace --release
cargo clippy --workspace --all-targets -- -D warnings

# 2. Build release binary & check size (< 5.00 MiB = 5,242,880 B) + core spec (< 2,200 B)
cargo build --release
ls -la target/release/tracera
./target/release/tracera spec | wc -c

# 3. Run all 6 official plugin & MCP Bun test suites
for p in plugins/tracera-*; do (cd "$p" && bun test); done

# 4. Stage precompiled binary & run Bun SDK tests
bun packages/scripts/stage-binary.mjs
(cd packages/tracera && bun test)

# 5. End-to-end fab, Gerber X2, Excellon, KiCad 8, SPICE, glTF/STEP & SHA-256 determinism audit
bash scripts/verify_fab.sh
```
