# Tracera Agent Notes & Lessons Learned Index

Distilled engineering invariants, mathematical proofs, fab-spec verifications, and red-team checklists produced by **9 specialized audit & adversarial review agents** cross-checked against [PCB_DESIGN_NOTES.md](../PCB_DESIGN_NOTES.md), Ucamco Gerber X2, Excellon 2, JLCPCB PCBA, KiCad 8.0 C++ parser source (`20240108`), and empirical stress probes.

## Agent Notes Directory

| # | Agent Role | File | Focus |
|---|---|---|---|
| 01 | EDA & Manufacturing Gap Auditor | [01_eda_manufacturing_auditor.md](01_eda_manufacturing_auditor.md) | Gerber, Excellon, CPL, KiCad 8, DRC blind spots, footprints |
| 02 | Router & SI Gap Auditor | [02_router_si_auditor.md](02_router_si_auditor.md) | Multi-pour short, cutouts, octilinear smoothing, dense 48-part wall, perf profiling |
| 03 | Agent Ergonomics & Parity Auditor | [03_agent_ergonomics_auditor.md](03_agent_ergonomics_auditor.md) | DSL statefulness, Turn-2 edits, GBNF drift, MCP rollback, CLI, renderer, test matrix |
| 04 | v1.1 Feature Architect | [04_v1_1_feature_architect.md](04_v1_1_feature_architect.md) | Blueprints vs adversarial refinements (meander, teardrops, IPC-2152/2221, WASM seam) |
| 05 | Fab & DRC Roadmap Adversary | [05_fab_drc_adversary.md](05_fab_drc_adversary.md) | Bottom CPL $M_x R(\theta) M_x = R(-\theta)$, KiCad 8 vs 9 tenting, `oz^-0.65`, midpoint pour DRC |
| 06 | Router & Geometry Roadmap Adversary | [06_router_geometry_adversary.md](06_router_geometry_adversary.md) | Live Chebyshev $L_\infty$ EDF bug, `i32` DT soundness, HV `DynSegGrid` blind spot, drilled-only teardrops |
| 07 | Architecture & Scope Roadmap Adversary | [07_arch_scope_adversary.md](07_arch_scope_adversary.md) | Zero-cycle `def_sources`, single-materialization copper, 750-tok budget, test-with-fix, v1.2 fence |
| 08 | Targeted v2.0 Math & Spec Prover | [08_targeted_v2_math_prover.md](08_targeted_v2_math_prover.md) | `div_euclid` FH DT, EDF `+ snap_nm`, Gerber Prim 20 `rot=0`, `pad_slot_capsule`, GBNF trie proof |
| 09 | Targeted v2.0 Board & KiCad Prover | [09_targeted_v2_board_kicad_prover.md](09_targeted_v2_board_kicad_prover.md) | KiCad 8.0 exact `(teardrops (curve_points 0))`, `(island_removal_mode 0)`, `.kicad_pro` v3, USB-C Jordan Curve proof |
| 10 | v1.2a Footprints & `.kicad_mod` Engineer | [10_v1_2a_footprints_kicad_mod.md](10_v1_2a_footprints_kicad_mod.md) | KiCad Y-down CCW rotation invariance, empty/duplicate pad disambiguation, `lqfp`/`dpak`/`usblc6`/`xtal_3225` silk rules |
| 11 | v1.2b 4L & PathFinder Architect | [11_4l_pathfinder_architect.md](11_4l_pathfinder_architect.md) | Compact `Layer::idx()`, Gerber `L4,Bot`, KiCad `In1=1`/`In2=2`/`B.Cu=31`, 4L via piercing, PathFinder Phase-3 finalization |
| 12 | CI & Fab Verification Engineer | [12_ci_fab_verification.md](12_ci_fab_verification.md) | Dual-run SHA-256 determinism, per-layer Gerber X2 / Prim 1 parsing, `no_npth_probe`, KiCad 8 container CI, 5-target Bun/npm release |
| 13 | Flagship Board `ex05` Designer | [13_ex05_floorplanning.md](13_ex05_floorplanning.md) | Dual-layer GND pour ordering, USB-C corridor polarity, `<5mm` decoupling, planar QFN↔DFN SPI, `0.125 mm` grid alignment (`ERC=0 DRC=0 LINT=0`) |
| 19 | v2.1.1 AI Ergonomics | [v2_1_1_ai_ergonomics.md](v2_1_1_ai_ergonomics.md) | Single-pad auto-resolve, unknown-pad hints, universal `unused_nc()`, 1L `stitch_vias` graceful skip |
| 20 | v2.1.1 3D HTML & LLM Bench | [v2_1_1_3d_html_and_llm_bench.md](v2_1_1_3d_html_and_llm_bench.md) | Offline WebGL `--export 3d-html`, thinking vs no-think hygiene, multi-model benchmark harness |
| 21 | v2.1.2 Empirical LLM Loop (R4–R7) | [v2_1_2_empirical_llm_loop.md](v2_1_2_empirical_llm_loop.md) | Bidirectional trapped-pad A*, 4L/6L outer-pour & PathFinder reserve, edge THT auto-orient, flyback schematic fix, 6L 10:1 via DFM, fiducial stitch-via contrast ring, Tier 5 6L KiCad-verified pass |
| 22 | v2.1.3 MCP Delta & 8L BGA (R8–R11) | [v2_1_3_mcp_delta_and_8l_bga.md](v2_1_3_mcp_delta_and_8l_bga.md) | Persistent MCP Turn-2 delta A/B (Tier 6 4L Drone FC + DeepSeek Tier 5 6L), Turn-2 auto-NC unmarking, `legalize()` fixed-point exit + Gauss-Seidel + edge-locked keepout sliding, off-grid 45° BGA dogbone plane-via fallback, live Tier 7 8L 36-ball BGA KiCad-verified pass |
| 23 | v2.3.0 Phase-2 BGA64 & Multi-Sheet FC (R12–R15) | [v2_3_0_phase2_bga64_multisheet.md](v2_3_0_phase2_bga64_multisheet.md) | Tier 6 (83% `qwen4`, 100% `deepseek`) & Tier 7 (75% `qwen4`, `deepseek` pass), 4L+ inner-backed outer pours, BGA dogbone escape + plane-via sharing, 3-pad coupled diff-pairs, `autoplace()`, 6 Tier-1 `modules/std/*.trc`, KiCad 9 microvia parity, multi-error preflight, live Tier 8A (64-ball HDI BGA passed by BOTH models) & Tier 8B (64-part multi-sheet FC) passes |
| 24 | v2.4.0 Phase-3 100-Ball BGA & 250V Isolated Controller (R16–R21) | [v2_4_0_phase3_bga100_hv_isolated.md](v2_4_0_phase3_bga100_hv_isolated.md) | Tier 8B 5/5 (100% incl. DeepSeek 2/2!), Tier 9A 3/3 (100%, 8L 100-ball HDI BGA + matched QSPI + IPC-356/fab-drawing, `PASS@T2` 57s), Tier 9B 3/3 (100%, 6L 250V isolated controller w/ creepage slot & split planes, `PASS@T3` 142s), Tier 8A `qwen4-t1` 2/2 `PASS@T3`; sibling-first 0.8mm BGA POFV + 90µm plane webs, `net()` std-module merge, HV-aware & cutout-safe `legalize()`, KiCad 9 fiducial + BGA `(zone_connect 2)` parity |

## Top 12 Golden Invariants Across All Agents

1. **Materialize derived copper & silkscreen once into `BoardState` before DRC** — pours, teardrops, slots (`pad_slot_capsule`), and `1.0 mm` collision-free auto-refdes (`SilkLabel.auto_refdes`) must share one geometry source across DRC, Gerber, KiCad 8, PNG, and SVG.
2. **Gerber X2 strictness:** Emit `G01*` in header; `Negative*` polarity on `.GTS`/`.GBS`; omit `FilePolarity` on `.GKO`; zero 5-param rotated Circle Prim `1`; pre-rotated literal macros with `w/h` swap at `90°/270°` and Prim 20 `rot=0`.
3. **KiCad 8 (`20240108`) exact C++ parser tokens:** Use `(curve_points 0)` (NEVER `curved_edges`), `(island_removal_mode 0)` (`1` = NEVER!), `(zone_connect 2)` on solid pads, NO KiCad 9 `(tenting ...)`, and `.kicad_pro` `net_settings.meta.version = 3` + `via_diameter` + `netclass_patterns`.
4. **Bottom CPL rotation is `norm_mdeg(-rot + offset)`** ($M_x R(\theta) M_x = R(-\theta)$); keep Gerber, Excellon, and CPL on one shared origin.
5. **Pure-integer `i32` FH DT MUST use `div_euclid`, NEVER Rust `/`** (`DT_INF = 100_000_000`), and EDF fast path MUST include BOTH `ceil(L2/2)` AND midpoint `snap_nm` (never Chebyshev $L_\infty$).
6. **Asymmetric HV clearances (`IPC-2221`):** Expand `drc.rs` `SpatialHash` by `max_board_clr`, expand `DynSegGrid::is_clear` by `half_w + clr`, store `ob.clearance_nm` on `StaticObs`, and enforce same-footprint pad-to-pad DRC whenever `req > min_clearance_nm`.
7. **IPC-2152 physics:** Use `oz^-0.65`, log-log interpolation ($I^{1.38}$ > 5 A), and `(10/dT)^0.61` (`5..100°C`), never naive `1/oz`.
8. **Hard-error two different-net full-board pours on the same layer** until bounded polygon zones exist, plus exact edge-distance & pour-vs-pour DRC.
9. **Couple DRC rules atomically with generators & footprints:** Never enable NPTH/PTH/keepout/spoke/silkscreen DRC without matching router, pour, `stitch_vias`, and preset silk fixes in the same commit.
10. **Zero-cycle `BoardState`:** Keep `tracera-core` dependency-free (`def_sources: Arc<BTreeMap<String, String>>`, `ScalarValue::CompRef`/`PadRefs`); keep `Cargo.lock` free of proc-macros.
11. **Pure-GBNF positive prefix trie (no `(?!...)`):** Verify exact complement character-class counts against `lexer.rs` reserved words (`def`, `true`, `false`).
12. **Test-With-Fix Rule:** Every bug fix or feature ships with crate-local regression tests in the same step — zero "tests later" phases.
