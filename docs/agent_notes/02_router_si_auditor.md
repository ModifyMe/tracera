# Lessons Learned: Router, Copper Pours, SI & Performance

## Hard-Won Invariants ("Never Do Again")
1. **Never build same-layer pours independently without mutual subtraction or pour-vs-pour DRC.** Two `pour()` declarations on one layer silently overlap 100% into a full-board short while `DRC=0` because `drc.rs` only tests `geom_center` of pads/tracks/vias against pours.
2. **Never use `board_bb` as a proxy for `outline.outer` or ignore `outline.cutouts`.** `build_static_edf`, `seg_is_clear`, `via_is_clear`, `stitch_vias`, thermal spokes, and `drc.rs` edge checks must all enforce exact `outline.outer` polygon edges (including `corner_radius`) **and** `outline.cutouts`.
3. **Never shortcut paths without an octilinear (0°/45°/90°) and `>= 90°` bend gate.** Unconstrained vertex-to-vertex smoothing (`smooth_path_drc_gated`) and direct via-drop diagonals (`route_plane_via_drop`) turn ~20% of segments into messy arbitrary angles and generate `< 60°` acid-trap junctions.
4. **Never hardcode 2-layer / bottom-only plane assumptions.** Treat `Top` and `Bottom` (and future `In1`/`In2`) symmetrically in `route_plane_via_drop`, layer-preservation penalties, and split-plane heal; allow thermal vias inside QFN `epad`s (`thermal_relief == false`) so boxed-in ePads do not deadlock.
5. **Never mix local pad dimensions with world angles in thermal spokes—and always DRC-check spokes.** Transform spoke vectors by `rect.axis_x`/`rect.axis_y`, check `center -> tip` (not `ext_start -> tip`) to catch fine-pitch pad protrusion, enforce `min_pth_to_copper_nm` on foreign PTH pads, and include `pour.spokes` in `run_drc()`.
6. **Never route `diff_pair` nets independently in alphabetical order or skip via-barrel delay.** Interleaved USB-C pins (`A6/B6` vs `A7/B7`) let the first net block `F.Cu`, forcing the second onto 2 `B.Cu` vias (slicing the GND plane + adding `2.75–4.10 mm` skew). Route pairs coupled/via-matched, then apply DRC-gated 45°-chamfered serpentine meandering (`pitch >= 3× width`).
7. **Never couple all-or-nothing global rip-up with a small global pop cap.** Throwing away all routed nets on 1 failure while `2 × 30k` pops/failure exhausts `400k` global pops starves dense 40–60 part boards (`UNROUTED=68` in `198 ms`). Use selective colliding-net rip-up / PathFinder overuse negotiation, intern `net_id: u16`, avoid `sort_unstable()` in `SpatialHash::query`, and gate `via_is_clear` behind EDF—81–87% of runtime (`13–26 ms`) sits in A* (`49–68%`) and `build_static_edf` (`19–32%`), while `i_overlay` (`<0.9 ms`) and DRC (`<0.9 ms`) are already sub-millisecond.

## Exact Empirical Pitfalls Uncovered
- **Silent multi-pour short:** `pour("GND", layer="bottom")` + `pour("3V3", layer="bottom")` → `OK | ERC=0 DRC=0 UNROUTED=0` despite 100% overlapping Gerbers (`pours.rs:201`, `drc.rs:539`).
- **Silent partial-reroute data loss:** `autoroute(nets=[...])` wipes all other unlocked `Auto` tracks/vias on commit (`router.rs:906-922`).
- **Cutout air-bridge:** `cutout(6, 10, at=(15, 10))` routed straight across empty air (`12.40 mm`, `DRC=0`, `router.rs:301`, `drc.rs:452`).
- **Top-pour bypass:** Bottom SMD GND pads under `pour("GND", layer="top")` routed `21.2 mm` of traces with `vias=0` (`router.rs:700`).
- **Non-45° & acid traps:** `ex04` had `45/221` (20.4%) and `usbc` had `35/182` (19.2%) non-45° segments; 48-part dense board triggered `LintAcidTrap`.
- **Static net-class clearance leak:** `StaticObs.extra_clear_nm` (`router.rs:525, 550`) omits `state.net_clearance(&net)`, letting default nets violate high-clearance pads/locked tracks.
- **Unimplemented SI lints:** `LintPlaneSplit`, `LintDecouplingLoop`, `LintStub` (`verify.rs:33-38`) and `Keepout.block_vias` (`board.rs:373`) exist in core types but are never enforced.

## Fast Pre-Ship Verification Checks
1. **Regression suite:** Run `tracera eval --strict --critique` on `examples/usbc_uart_bridge.trc` and `exercises/ex01..ex04` — assert `ERC=0 DRC=0 UNROUTED=0`, `diff_pair` skew `<= max_skew`, and `0` `LintAcidTrap` warnings.
2. **Edge-case smoke tests (via stdin):**
   - Two different nets poured on the same layer → must either cleanly subtract or fail DRC (never silent `DRC=0`).
   - `board(30,20) | cutout(6,10,at=(15,10)) | corner_radius(5.0)` → tracks must detour around cutout and clear rounded corners.
   - Bottom SMD parts + `pour("GND", layer="top")` → must drop plane vias up, not route full bottom traces.
   - `autoroute()` followed by `autoroute(nets=["SIG"])` → unselected nets must stay intact.
   - `rot(90)` / `rot(45)` pads + fine-pitch QFN under thermal pour → 4 valid spokes, zero clearance errors.
3. **Geometry & scale checks:** Parse exported `.kicad_pcb` segments and assert `~0%` non-45° segments (excluding short pad-center snapping if any); run a 45–60 part dense board test to verify pop budget & rip-up convergence; re-time `usbc` and `ex04` to catch A*/EDF regressions.
