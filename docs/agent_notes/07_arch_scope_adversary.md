# Lessons Learned: DSL, Architecture & Scope Review (v1.1)

Key architectural invariants and red-team patterns distilled from stress-testing the Tracera v1.1 roadmap against the live workspace.

## Core Architectural Invariants
- **Zero-cycle `BoardState` persistence:** `tracera-core` is a 0-dependency DAG root and must never hold `tracera-lang` AST (`UserDef`/`Expr`). Persist `def` macros as `def_sources: Arc<BTreeMap<String, String>>` (sliced via `Token` byte spans) and add `ScalarValue::CompRef`/`PadRefs`—preserving zero cycles and automatic `Arc-CoW` rollback, undo, and panic isolation.
- **Single-materialization derived copper:** Never duplicate copper-clearance policy in `tracera-core` or lazily recompute geometry across 5 crates. Store only data structs (`Teardrop`) in `tracera-core`, materialize once in `tracera-route` (which already depends on `tracera-drc`) before pours, and validate every emitted Gerber polygon inside `tracera-drc::run_drc()`.
- **Reuse existing schema before inventing parallel state:** Always audit `board.rs` first—`SilkLabel.auto_refdes: Option<String>` and its `remove()` hook already existed while `gerber.rs` synthesized ad-hoc `0.80 mm` refdes invisibly to DRC, KiCad, PNG, and SVG.
- **Pure-GBNF keyword exclusion (no `(?!...)`):** llama.cpp/XGrammar GBNF does not support regex negative lookahead. Exclude `def`/`true`/`false` from `ident` via a compact 3-branch positive prefix trie so `literal` and `ident` remain unambiguous and match `lexer.rs` 1-to-1.
- **Guard MCP token & tool-count ceilings:** `core_spec_text()` is already `2,184 B` (~680–745 o200k tokens) against its `< 750 tok` cap. Trim examples and offload parameter details to `inspect(topic=...)`; keep strictly 4 MCP tools (`eval`/`inspect`/`tx`/`export`—never leak a 5th `observe` tool).
- **Protect the zero-proc-macro lockfile:** Tracera's entire external dependency graph is 9 tiny crates (zero `syn`/`quote`/`proc-macro2`/`serde`). Never add `wasm-bindgen` or proc-macro crates to default workspace members—defer unconsumed targets (like `tracera-wasm`) until a toolchain and consumer exist, keeping only thin `#[cfg]` / feature seams.
- **Test-with-fix, never "tests in Phase C":** Rewriting zero-test crates across Phases A–B before adding unit tests invites silent regressions. Every P0/P1 fix must ship with a crate-local regression test in the same commit.

## Spotting Hidden Breaking Changes & Phase Inversions
- **Check proposed `Severity::Error` rules against existing footprint math:** In `parametric.rs`, `smd_chip` places silk at `pad_h/2 + 0.250 mm` (`0.125 mm` silk-to-mask `< 0.150 mm` rule) and `usb_c` places silk on the board edge over `SH1`/`SH2`—making `DrcSilkscreen` an Error would break all 6 existing `.trc` boards and `integration.rs`. Emit cosmetic checks as `Severity::Warning` or fix footprints atomically.
- **Pair DRC tightenings with generator fixes atomically:** Enabling NPTH/PTH/keepout/spoke DRC before fixing `pours.rs` PTH clearance and `stitch_vias` keepouts risks breaking `ex02_usbc_ldo_psu.trc` mid-phase.
- **Verify pipeline & refactor order before coding:** Octilinear smoother → `meander.rs` → `teardrops` → `materialize_pours` → `drc`; hoist auto-refdes before silkscreen DRC and renderer labels; decouple `Session` from `std::fs` before any WASM wrapper.
- **Preserve kwarg compatibility when tightening validation:** Retain existing aliases (`val`/`value`, `gap`/`dist`, `dir`/`side`), exempt dynamic-key ops (`pins`, `pin_types`), and validate kwargs in `call_user_def` too.

## Fast Red-Team Checklist for Architecture & Roadmap PRs
1. **Map `crates/*/Cargo.toml`:** Reject any design that leaks downstream AST/policy into `tracera-core` or clones `EngineHooks`/`CopperGeom` across crates.
2. **Audit `Cargo.lock` & local toolchains:** Run `grep '^name = ' Cargo.lock` and `rustup target list --installed` before approving new crates or compile targets.
3. **Measure budgets empirically:** Check `stat -c '%s' target/release/tracera`, `tracera spec | wc -c`, and MCP `tools/list` JSON length—never eyeball size or token limits.
4. **Regression-sweep all `.trc` boards (`--strict --critique`) + `integration.rs`:** Cross-check every new DRC rule, footprint tweak, kwarg check, and CLI flag against existing boards, and confirm every new exported copper shape is DRC-verified.
5. **Grep `std::fs` / `std::time` / `std::env`:** Keep core engine crates I/O-free and confine OS dependencies behind explicit feature boundaries.
