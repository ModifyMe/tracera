# v1.2b Implementation Blueprint: 4-Layer `jlcpcb_4l` Stackup + PathFinder Negotiated-Congestion Router

Audited against all 9 workspace crates, [PCB_DESIGN_NOTES.md](PCB_DESIGN_NOTES.md), and [agent_notes/README.md](agent_notes/README.md). Total estimated diff: **~1,180–1,450 LOC** (including crate-local regression tests; **zero** new dependencies, **zero** GBNF changes).

---

## 1. Exact 2L → 4L Change Surface Across All 9 Crates

### Core Design Invariant: Zero-Overhead 2L Compatibility via Compact `Layer::idx()`
```rust
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Layer {
    Top,    // F.Cu   — idx = 0, KiCad ID = 0
    In1,    // In1.Cu — idx = 2, KiCad ID = 1  (4L only)
    In2,    // In2.Cu — idx = 3, KiCad ID = 2  (4L only)
    Bottom, // B.Cu   — idx = 1, KiCad ID = 31
}
```
- Compact `idx(): Top=0, Bottom=1, In1=2, In2=3` keeps `0..n_layers` contiguous on both 2L and 4L with zero OOB risk and zero 2L overhead.
- `all_mask = (1u8 << n_layers) - 1` (`0b0011` on 2L, `0b1111` on 4L).
- `Layer::all(layer_count)` returns physical top-to-bottom stackup order (`&[Top, Bottom]` or `&[Top, In1, In2, Bottom]`).

### Crate-by-Crate Summary
1. **`tracera-core` (~180 LOC):** `Layer` helpers (`idx`, `from_idx`, `all`, `is_outer`, `kicad_id`, `gerber_ext`, `gerber_file_function`, `z_depth_nm`); `KeepoutLayers::{Top, In1, In2, Bottom, Both}` + `applies_to`/`layer_mask`; `StackupKind::{Standard2L, Jlc04161h7628, Jlc04161h3313}`; `BoardOutline::{layer_count, stackup}`; `DesignRules::jlcpcb_4l()` (`0.09/0.10 mm`, `0.20/0.45 mm` via, `50Ω=0.31 mm`, `90Ω diff=0.23/0.15 mm`) & `jlcpcb_4l_3313()` (`50Ω=0.16 mm`, `90Ω diff=0.13/0.15 mm`).
2. **`tracera-fp` (0 LOC):** Already outer-layer + PTH/NPTH generic.
3. **`tracera-lang` (~110 LOC):** `board(..., layers=4, stackup="7628"|"3313")`, `parse_board_layer` / `parse_outer_layer` (reject `in1`/`in2` on 2L and on component `side`/`label`), `via(..., to="in1"|"in2"|"bottom")`, `imp_width(z_ohm, diff=false)`.
4. **`tracera-route` (~470 LOC):** `Vec<Vec<T>>` length `n_layers` in `RouteGrid`/`DynSegGrid`, `layer_mult: [u32; 4]`, `plane_nets: BTreeMap<String, u8>`, single cached `via_is_clear` across all `0..n_layers` per A\* pop, generalized `stitch_vias` across any `>= 2` poured layers, plus 3-phase PathFinder negotiated congestion.
5. **`tracera-drc` (~130 LOC):** Per-layer `SpatialHash`es, 4L `connectivity.rs` with exact stackup `|z_depth(a) - z_depth(b)|`, 4L `LintPlaneSplit` checking `In1` beneath `F.Cu` diff pairs & `In2` above `B.Cu` diff pairs.
6. **`tracera-export` (~110 LOC):** 11-file 4L Gerber set (`.G1L` `L2,Inr`, `.G2L` `L3,Inr`, `.GBL` `L4,Bot`); KiCad 8 `In1.Cu = 1`, `In2.Cu = 2`, `B.Cu = 31`, quoted `(stackup ...)`, 4L `KeepoutLayers::Both` expansion.
7. **`tracera-render` (~95 LOC):** 4-color high-contrast overlay (`F.Cu` red, `In1` emerald-cyan, `In2` amber-gold, `B.Cu` blue) with translucent inner planes (`alpha=0.28`) vs crisp tracks (`alpha=0.78`), plus optional `--view in1|in2`.
8. **`tracera-mcp` & `tracera-cli` (~37 LOC):** Dynamic `({}L {})` summary, `"layers"` in `inspect_json`, 4L docs in `topic_spec_text("rules"|"routing")` keeping `core_spec_text < 750 tok`.

---

## 2. Three-Phase PathFinder Negotiated-Congestion Router (`router.rs`)

- **Phase 1 (Fast Strict-Legal Pass, `negotiate = false`):** Exact current EDF + `DynSegGrid` with **zero `occ` allocation**. `ex01..ex04` exit here in 1 iter (`< 35 ms`, 0% overhead).
- **Phase 2 (PathFinder Negotiation, ONLY if `unrouted > 0`):** Lazily allocate `grid.occ[0..n_layers][cols*rows]`. Static obstacles remain hard-blocked via `static_seg_is_clear`; inter-net copper is soft-priced via pure-integer fixed-point `c(n) = ((b(n) + h(n)) * (16 + p_fac * occ_other)) >> 4`. Rasterize deduped clearance halos into `occ` per net; selectively rip up ONLY unrouted, overused (`occ > 1`), or exact-DRC-conflicting nets while bumping `h`.
- **Phase 3 (Legal DRC-Clean Finalization):** Freeze mutually DRC-clean nets, re-route any remaining conflicts with strict `seg_is_clear` / `via_is_clear`, smooth legally, then run split-plane heal → meander → teardrops → pours.

---

## 3. Top 5 Hidden Traps Guarded By This Blueprint

1. **Gerber X2 Bottom Layer ID:** On 4L, `.GBL` MUST emit `Copper,L4,Bot` (not `L2,Bot`, which collides with `In1` `L2,Inr`!). All layers stay Positive (`%LPD*%`/`%LPC*%`).
2. **KiCad 8.0 Layer IDs & Keepouts:** `B.Cu` is ALWAYS ID `31` (`In1.Cu = 1`, `In2.Cu = 2`); `(stackup ...)` types must be quoted; `KeepoutLayers::Both` must expand to all 4 copper layers on 4L.
3. **Through-Vias Pierce All 4 Layers:** `via_is_clear`, `drc.rs`, and PathFinder `occ` MUST check/rasterize every through-via across all `0..n_layers` (caching `via_is_clear` once per A\* pop).
4. **Inner-Plane Ties:** Vias tie solid to `In1`/`In2`; solderable THT leads keep 4-spoke thermals; foreign PTH/vias carve anti-pads; SMD pads never cut `In1`/`In2`.
5. **Grid Overuse vs. Exact DRC:** Pair clearance-halo `occ` rasterization with per-iteration exact `DynSegGrid`/`DynVia` conflict detection and mandatory Phase-3 strict-legal finalization.
