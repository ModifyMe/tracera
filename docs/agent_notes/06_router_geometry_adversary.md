# Lessons Learned: Router, Pours & Geometry Invariants

Hard-won invariants from the v1.1 adversarial review (`tracera-route`, `tracera-drc`, `tracera-core`). Violating any of these produces silent DRC escapes, broken `UNROUTED=0`, or cross-platform drift.

## 1. Core Geometric & Routing Invariants
- **Never use Chebyshev ($L_\infty$) half-length in EDF fast-paths:** `max(|dx|,|dy|)/2` underestimates Euclidean half-length by up to $(\sqrt{2}-1)\approx 41.4\%$ (`0.57 mm` = `4.56×step` on a `4 mm` diagonal shortcut in `smooth_path_drc_gated`), causing silent false clearances. Always use Euclidean `L2(a,b)/2 + 0.71s`, or `min(edf[u], edf[v]) >= req + L2(u,v)/2` for grid steps.
- **EDF lower-bound soundness requires `≥ 0.71s` capture + pure-integer `i32` DT:** Every obstacle point is $\le \frac{\sqrt{2}}{2}s$ from a grid node; inflating by `0.71s` and storing `(D_grid - 0.71s).max(0)` is the minimum sound lower bound (`1×step` total margin misses `~41 µm` on 1-cell diagonals). Use pure `i32` Felzenszwalb-Huttenlocher DT instead of `f32` — same 4-byte cache footprint, zero upward sqrt rounding, bit-identical across native and `wasm32`.
- **Never fast-reject `via_is_clear` on an all-net EDF:** `build_static_edf` blocks same-net pads/tracks/vias too (`edf == 0` right beside same-net pads). Speed up `via_is_clear` by spatially indexing `static_drills`, never by rejecting on `edf < req`.
- **Reject multiple full-board pours on the same layer:** While `PlaneIntent` lacks polygon zone bounds, silently subtracting Pour 1 from Pour 2 leaves Pour 2 ~99.9% empty while `autoroute` skips routing Pour 2's net (catastrophic `UNROUTED > 0`). Hard-error at eval time and keep pour-vs-pour DRC as defense-in-depth.
- **Fix off-grid pad escape before enforcing octilinear smoothing:** Real pads (`0.5 mm` QFN/USB-C, `1.27 mm` SOIC, `2.54 mm` headers) sit off the `0.125 mm` grid. Raw `pad → grid_cell` stubs + a strictly octilinear smoother leave `<0.1 mm` arbitrary-angle doglegs that trigger `<60°` `LintAcidTrap`. Emit 2-segment H/V+45° pad miters (and in `route_plane_via_drop`) first.
- **Meandering requires same-net checks, mid-segment T-tap checks, and path-length skew:** `DynSegGrid::is_clear` skips same-net segments (`ds.net == net`), and `net_copper_nodes` taps track *interiors* — naive meanders self-short or rip off 3rd-pad T-taps (`UNROUTED > 0`). Measure pad-to-pad electrical path + via Z-barrel length, not raw net segment sum (interleaved 3-pad USB-C `A6/B6`, `A7/B7` stubs invert true skew).
- **Materialize teardrops once, drilled-only, never on thermal pads:** Bitangent pentagons only fit drilled circular pads/vias (`Via` + solid `Pth`); SMD/fine-pitch pads lack valid bitangents, thermal pads get bridged across their gap ring, and on-demand computation hides teardrop-vs-teardrop shorts from DRC.

## 2. Cross-Phase Dependency Traps
- **Asymmetric HV clearances (`IPC-2221`) break both `StaticObs` and `DynSegGrid`:** If `StaticObs` omits foreign net clearance, `seg_is_clear` expands `sbb` by only `+200 µm`, or `DynSegGrid::is_clear` doesn't expand queries by `half_w + clr`, turning on HV DRC/classes immediately makes the router emit `2.5 mm` HV violations.
- **Align `min_pth_to_copper_nm` semantics across `drc.rs`, `router.rs`, and `pours.rs`:** Define it consistently as **hole-wall-to-foreign-copper** (`0.25 mm` per JLCPCB) rather than mixing pad-edge (`StaticObs`, `pours` vias) with omitted checks (`DynVia`, `pours` foreign PTH pads).
- **Cutouts & rounded corners leak in 4 separate places:** Fixing `drc.rs` exposes `router.rs` (`board_bb`-only EDF/edge check), `stitch_vias` (no cutout edge distance check; `0.30 mm` pour erosion < `0.60 mm` via edge clearance), `ThermalSpoke` (only checks `tip`, not crossing segments), and `RouteGrid::new` (clamping `cols`/`rows` to `2001` truncates fine-grid boards instead of bumping `step`).

## 3. Fast Red-Team PR Checklist
1. **Diagonal & long-shortcut probe:** Test a `4 mm` 45° segment grazing a foreign pad at `req - 10 µm` to verify EDF/smoother soundness.
2. **Asymmetric HV + wide-trace probe:** Route a `0.15 mm` signal net next to a `2.5 mm` HV net (in both net orders!) and verify `DRC=0`.
3. **Cutout + rounded-corner + `stitch_vias` probe:** Place an interior cutout and `4 mm` `corner_radius` with no corner holes; verify router, spokes, and stitch vias stay `>= min_copper_to_edge_nm` clear.
4. **3-pad net & T-tap probe:** Run meandering/smoothing on interleaved USB-C (`A6/B6`, `A7/B7`) and confirm `UNROUTED=0`, `LintAcidTrap=0`, and zero B.Cu GND-plane splits.
5. **WASM bit-exactness probe:** Confirm zero float-dependent branching/rounding in grid/DT/spatial queries (`net_id == 0` never matches anonymous keepouts/NPTH).
