# v2.1.2 Empirical LLM PCB Design Loop (Rounds 4–7) — Lessons Learned

## Summary of Empirical Progression (3-Node `tajnica` Fleet)

Using parallel empirical benchmarks across `tajnica` (`qwen4-35b-a3b`), `tajnica2` (`qwen4-35b-a3b`), and `tajnica3` (`deepseek-v4.1-flash-coder`) with real `kicad-cli` ERC/DRC verification (`--schematic-parity`):

| Round | Target | Tasks | Result | Key Bottleneck Diagnosed & Fixed |
| --- | --- | --- | --- | --- |
| **Round 4 (Baseline)** | `qwen4-35b-a3b` (no-think) | Tiers 1–4 (`2L`–`4L`) | **3/4 (75%)**, avg 4.25 turns, avg 265.9s, `unrouted: 9` | Trapped fine-pitch pad A* flood on 2L/4L pours; `header(1,N)` perpendicular on east/west edges; `legalize()` 30-iter stalls & corner keepout outward push |
| **Round 5 (Post-`a5af452`)** | `qwen4-35b-a3b` (no-think) | Tiers 1–4 (`2L`–`4L`) | **4/4 (100%)**, avg 3.25 turns, avg 55.9s (**4.8x faster**), **`unrouted: 0`**, **`DRC: 0`** | `kicad-cli sch erc` on Tier 4 caught `PowerStageChain` stealing motor flyback diode `D_FLY1` as an input `SeriesDiode` |
| **Round 6 (Escalated T5–T6)** | `qwen4` + `deepseek` (text & vision) | Tier 5 (`6L` QFN-48 + dual diff pairs + `basic:` parts + DFM) & Tier 6 (`36x36mm` `4L` Drone FC) | 0/6 (exposed 6L DFM clash & pipe syntax) | `jlcpcb_6l` default `0.15mm` via violated `manufacturing` 10:1 aspect-ratio DFM (`10.67:1`); `\| at=(x,y)` parse hint missing; router bottleneck lacked component refdeses |
| **Round 7 (Post-`f4d2ffb` + fiducial fix)** | `qwen4-35b-a3b` (no-think) | Tier 5 (`6L` QFN-48 + dual diff pairs + DFM + `ibom` + `3d-html` + `kicad-cli`) | **Tier 5 PASS@T3 (94s total!)**: `ERC=0 DRC=0 UNROUTED=0 DFM_ERR=0`, `ibom` (256 KB), `3d-html` (1.3 MB), **real KiCad 9.0.2 `sch erc` 0 errors + `pcb drc --schematic-parity` 0 errors** | Fixed `stitch_vias` + `router.rs` respecting fiducial `mask_expansion_nm` contrast ring (`0.65mm`), matching `kicad.rs` & `materialize_pours` |

## High-Leverage Engineering Fixes & Invariants

1. **Bidirectional Trapped-Pad A* Escape (`crates/tracera-route/src/router.rs`):**
   - *Root cause:* Searching from a large already-routed `source_copper` tree toward a single fine-pitch QFN pin trapped on Top flooded 30,000 Top-layer cells (`MAX_ASTAR_POPS_PER_PAIR`) before paying `layer_mult = 6` + `via_cost` to drop a 1mm Bottom bridge.
   - *Fix:* In `route_reversed_multi_terminal`, start from the smaller seed side (`target_seeds -> src_seeds` when `src_seeds.len() > target_seeds.len()`) using an O(1) admissible clamped-bbox `octile_h`, with full-board fallback in both directions (`if !reverse { chain.reverse(); }` reuses identical reconstruction code). On 4L+ boards with dedicated internal reference planes (`In1`/`In2` kept at `layer_mult = 8`), relax auxiliary outer-layer copper pours to `layer_mult = 3`, and reserve a dedicated Phase 2+3 PathFinder pop budget (`pf_pop_limit` / `p3_pop_limit`) so Phase 1 never starves negotiated-congestion rerouting.
   - *Invariant:* Keep `layer_mult[1] = 6` on 2L boards and `phase1_cap = total_iters + 6` so `ex04_qfn24_mcu_mini` preserves its unbroken 2L reference plane and zero-skew diff pair.

2. **Legalizer Convergence, Corner Keepouts & Edge THT Alignment (`crates/tracera-lang/src/placer.rs`, `guardrails.rs`):**
   - Increased `MAX_LEGALIZE_ITERS` from `30` to `80`, added deterministic index tie-breaking for identically stacked components, transferred 100% of separation displacement off edge-locked axes, and pushed corner/edge keepout overlaps **inward toward `board_bbox.center()`** (fixing fiducials pinned against the outline clamp on corner mounting holes).
   - Auto-rotated single-row THT `header(1, N)` / `screw_terminal(N)` parallel to East/West (or vertical rows parallel to North/South) on `edge(...)` when `rot_mdeg == 0`, eliminating 5–8 mm inward legalizer shoves into central MCUs.

3. **Real KiCad Parity Bugs Caught Exclusively by LLM-Designed Boards:**
   - **Schematic flyback diode theft (`crates/tracera-core/src/schematic.rs`):** `PowerStageChain`'s `SeriesDiode` recognizer matched any diode with `K == first_vin`, stealing low-side motor flyback diodes (`A = M1_OUT, K = VBAT`) and leaving `A` unwired when no upstream `input_conn` existed. Fix: require `ctx.is_power_rail(&an)` AND emit a left-facing stub/port whenever `current_rail_x.is_none()`.
   - **6L/8L 1.6mm default via aspect ratio (`crates/tracera-core/src/board.rs`):** `jlcpcb_6l`'s `min_via_drill_nm = 0.15mm` produced `10.67:1` aspect ratio on `1.6mm` boards, hard-erroring `manufacturing` plugin's `10:1` `dfm.drill_aspect` rule. Fix: `BoardState::net_via_spec()` defaults `drill` to 50 µm-rounded `>= thickness/10` (`0.20/0.40mm` -> `8.0:1` on `1.6mm` 6L/8L; keeps `0.15/0.35mm` on `<= 1.2mm` boards and explicit `class(via_drill=...)`).
   - **Fiducial contrast-ring clearance coupling (`pours.rs`, `router.rs`):** `kicad.rs` and `materialize_pours` enforced `mexp + min_mask_bridge_nm + 50um` (`0.65mm`) around optical fiducials, but `stitch_vias` and `router.rs` `static_obs` omitted it, letting stitch vias land inside fiducial mask openings. Coupled all three atomically.

4. **LLM DSL Ergonomics (`presets.rs`, `parser.rs`, `eval.rs`, `drc.rs`, `router.rs`, `session.rs`):**
   - Added `DM` alias alongside `DN` on `usb_c()`.
   - Added actionable hints for `| op=(...)` pipe typos (`parser.rs`), `6L`/`8L` stackup conflicts (`eval.rs`), pre-aliased `pins(...)` (snapshotted *before* kwarg loop!), footprint-named `thermal_vias(...)` (`parametric.rs`), reverse-alias `[ALIAS]` tags on `ErcUnconnectedPin` (`drc.rs`), `PadRefs` acceptance in `beside()`/`align()`, and `#[inline(never)]` component-proximity hints on router bottlenecks (`near U_MCU, C_MCU1 — increase spacing/gap`).
   - Binary size remained lean at `~2,551 KB` (`~69 KiB` headroom under the `2.50 MiB` cap) and core `spec` remained untouched at `2,175 B` (`< 2,200 B`).
