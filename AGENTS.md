# AGENTS.md — Tracera Coding-Agent & Contributor Guide

This file is the authoritative engineering manual for AI coding agents and human contributors modifying Tracera. Read this before editing any crate.

---

## 1. Non-Negotiable Architecture & Budgets

1. **Strict Zero-Cycle Crate DAG:**
   - `tracera-core` has **0 workspace dependencies** and **0 external dependencies** (DAG root). Never import AST, routing, or DRC policy into `tracera-core`.
   - `tracera-drc` depends ONLY on `tracera-core` and is strictly read-only (`&BoardState`).
   - `tracera-route` depends one-way on `{tracera-core, tracera-drc, i_overlay}`.
   - `tracera-lang` depends ONLY on `{tracera-core, tracera-fp}` and calls routing/pours/DRC strictly through `tracera_core::EvalHooks`.
   - `tracera-export` and `tracera-render` depend ONLY on `tracera-core` (+ `miniz_oxide` for PNG/ZIP).
   - `tracera-mcp` wires `EngineHooks` + `Session` + 4-tool JSON-RPC; `tracera-cli` is a thin wrapper.
2. **Zero Dependency Bloat:**
   - External crates in `Cargo.lock` must stay minimal (`miniz_oxide`, `i_overlay` + transitive `i_*`/`libm`/`adler2`, `pico-args`). **Do NOT add `serde`, `clap`, `geo`, `regex`, `zip`, `syn`, `proc-macro2`, or `wasm-bindgen` to default workspace members.**
   - Keep stripped release binary **`< 2.0 MB`** (currently `1.8 MB`).
3. **Token Budgets:**
   - `core_spec_text()` (`crates/tracera-mcp/src/session.rs`): **`< 2,200 bytes` (`< 750 o200k tokens`)**. Offload detailed parameter docs to `topic_spec_text(...)`.
   - MCP `tool_schemas()` (`crates/tracera-mcp/src/server.rs`): **strictly 4 tools** (`eval`, `inspect`, `tx`, `export`), **`< 950 o200k tokens`**.
4. **100% Determinism:**
   - Use `BTreeMap` / `BTreeSet` everywhere (never `HashMap` / `HashSet` iteration in outputs, routing, or DRC).
   - Store all geometry in `i64` nm and compute predicates in `i128` (or pure `i32` in the FH distance transform).
   - Fixed `1980-01-01` timestamps in `tracera-export/src/zip.rs`.
   - Gate OS-only code cleanly (`Watchdog` in `router.rs` uses `#[cfg(not(target_arch = "wasm32"))]`; `tracera-mcp` uses `feature = "native"`).

---

## 2. Golden Invariants (Distilled From 9 Audit & Adversarial Agents)

Full proofs live in [docs/agent_notes/README.md](docs/agent_notes/README.md) and [docs/PCB_DESIGN_NOTES.md](docs/PCB_DESIGN_NOTES.md). Never violate these:

1. **Materialize Once, Consume Everywhere:** Pours, drilled-junction teardrops, `pad_slot_capsule(pad)`, and `1.0 mm` collision-free auto-refdes (`SilkLabel.auto_refdes`) are materialized into `BoardState` BEFORE DRC so DRC, Gerber, KiCad 8, PNG, and SVG share one identical geometry source.
2. **Gerber X2 Strictness (`gerber.rs`):**
   - Emit mandatory `G01*` in every header.
   - Set `%TF.FilePolarity,Negative*%` on `.GTS`/`.GBS`; omit `FilePolarity` on `Profile,NP` (`.GKO`).
   - Emit `%TA.AperFunction,...*%` before aperture definitions.
   - Never use 5-parameter rotated Circle Prim `1` or `$` arithmetic/unary minus in macros. Swap `(w, h)` at `90°/270°`, pre-dispatch degenerate `2r >= w|h`, emit literal `%AMTRR`/`%AMTOB`, and ALWAYS pass `0` as Prim `20`'s 7th `<Rotation>` param when endpoints are pre-rotated.
3. **KiCad 8.0 (`20240108`) Exact C++ Parser Tokens (`kicad.rs`):**
   - Native teardrops use **`(curve_points 0)`** — NEVER `(curved_edges yes)` (hard KiCad 8 parse error!).
   - Zone island removal uses **`(island_removal_mode 0)`** (`0 = ALWAYS`, `1 = NEVER`, `2 = AREA`!).
   - Solid thermal-exempt pads emit `(zone_connect 2)`.
   - Never emit KiCad 9 `(tenting ...)` in a `20240108` file; use mask circles for untented vias.
   - `.kicad_pro` uses `net_settings.meta.version = 3`, `"via_diameter"` (not `via_dia`), and `"netclass_patterns"` (never arrays in `netclass_assignments`).
4. **Bottom CPL Rotation (`assembly.rs`):** `local_to_board` applies X-mirror $M_x$ then $R(\theta)$, so bottom JLCPCB rotation is `norm_mdeg(-comp.rot_mdeg + comp.cpl_rot_offset_mdeg)` (not KiCad's `180 - rot`). Keep Gerber, Excellon, and CPL on one shared origin.
5. **Pure-Integer `i32` FH DT & Sound EDF (`router.rs`):**
   - Always use `num.div_euclid(den)` (NEVER Rust `/`, which breaks negative numerators and over-estimates distances!), `DT_INF = 100_000_000`, skip `f[q] >= DT_INF` + all-`DT_INF` guard.
   - EDF fast path MUST use Euclidean `ceil(L2/2) + snap_nm` (never Chebyshev $L_\infty$!).
   - Never fast-reject `via_is_clear` on an all-net EDF (blocks fanout near same-net pads); use `drill_hash` instead.
   - Never skip `net_id == 0` obstacles (keepouts/NPTH/unconnected pads).
6. **Asymmetric HV Clearances (`router.rs`, `drc.rs`):** Expand `drc.rs` `SpatialHash` by `max_board_clr`, expand `DynSegGrid::is_clear` by `half_w + clr`, store `clearance_nm` on `StaticObs`, and enforce same-footprint pad-to-pad DRC whenever `req > rules.min_clearance_nm`.
7. **IPC-2152 / IPC-2221 (`rules.rs`):** Scale trace width by `oz^-0.65`, log-log interpolation ($I^{1.38}$ > 5 A), and `(10/ΔT)^0.61` (`5..100°C`). Default to Bare Column B2 (`coated=false`) and warn via `LintHighVoltageCoated` when `coated=true` above `30 V`.
8. **GBNF vs Lexer Parity (`grammar/tracera_pipe.gbnf`):** GBNF does not support `(?!...)`. Reserved words (`def`, `true`, `false`) are excluded from `ident` via the verified 3-branch positive prefix trie.
9. **Test-With-Fix Rule:** Every bug fix or feature MUST include a crate-local unit test in the same commit.

---

## 3. Standard Verification Commands

Run before every commit or PR:
```bash
# 1. Full Rust workspace tests (release) + clippy
cargo test --workspace --release
cargo clippy --workspace --all-targets -- -D warnings

# 2. Build release binary & check size (<2 MB) + core spec (<2200 B)
cargo build --release
ls -lh target/release/tracera
./target/release/tracera spec | wc -c

# 3. Stage precompiled binary & run Bun SDK tests
bun packages/scripts/stage-binary.mjs
(cd packages/tracera && bun test)

# 4. End-to-end fab, Gerber X2, Excellon, KiCad 8 & SHA-256 determinism audit
bash scripts/verify_fab.sh
```
