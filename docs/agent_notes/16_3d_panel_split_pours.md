# 16 — Zero-Dep 3D Export (glTF 2.0 + STEP AP214), Multi-Board Panelization & Bounded Split Copper Pours

## Summary of Changes

1. **Zero-Dependency 3D Board Export (`crates/tracera-export/src/model3d.rs`):**
   - `export_gltf(state: &BoardState) -> Result<String, CoreError>`: emits deterministic, self-contained **glTF 2.0 JSON** with a single 4-byte-aligned embedded RFC 4648 base64 binary buffer (`data:application/octet-stream;base64,...`), exact `POSITION` `min`/`max` bounds, unit flat normals, FR-4 green substrate prism (ear-clipped `i128` polygon triangulation + side/cutout walls), ENIG/copper pads, traces, vias, and thermal spokes at `z = ±(thickness/2 + 0.035 mm)`, and oriented 3D component body boxes with package-type height & PBR material heuristics (passives `0.6–1.2 mm`, QFN/DFN `0.9 mm`, SOIC/LQFP `1.6 mm`, USB-C `3.2 mm`, JST `4.5 mm`, headers `8.5 mm`).
   - `export_step(state: &BoardState) -> Result<String, CoreError>`: emits deterministic **ISO-10303-21 STEP AP214** (`AUTOMOTIVE_DESIGN`, fixed `1980-01-01T00:00:00`, mm units) watertight `MANIFOLD_SOLID_BREP` solids (`V - E + F = 2`, every edge shared by exactly 2 faces with opposite `.T.`/`.F.` orientation) for both the exact extruded PCB substrate (including `FACE_BOUND` cutout holes) and all oriented 3D component bounding-box solids.
   - Wired `--gltf <path>` and `--step <path>` in `crates/tracera-cli/src/main.rs` and `.gltf`/`.step`/`.stp` extensions in `crates/tracera-mcp/src/session.rs` (keeping MCP strictly 4 tools and `core_spec_text < 2,200 B`).

2. **Multi-Board Panelization (`crates/tracera-core/src/panel.rs` + `board.rs` + `eval.rs` + exporters/renderers):**
   - Added `PanelStyle::{VScore, MouseBite}`, `PanelConfig { cols, rows, rail_nm, gap_nm, style }`, `BoardOutline.vscore_lines`, and `BoardState.panel: Option<PanelConfig>` (`None` by default so single-board outputs remain 100% byte-for-byte identical).
   - Added DSL builtin `panelize(cols=2, rows=2, rail=5.0, gap=2.0, style="vscore"|"mousebite")`.
   - Implemented `expand_panel(state: &BoardState) -> Result<BoardState, CoreError>` in `tracera-core` (root of crate DAG so `tracera-export` and `tracera-render` both consume it with zero crate cycles): tiles verified sub-boards (`P{c}x{r}_` refdes/net isolation, per-tile bounded `PlaneIntent` zones), adds breakaway rails with 4× corner `3.0 mm` NPTH tooling holes + 3× asymmetric `1.0 mm` fiducials, emits full-span V-score cut lines (Gerber `.GKO`, KiCad `User.Drawings` so `Edge.Cuts` remains strictly closed, PNG/SVG overlays) or `cols + 1` disjoint simple CCW comb cutout polygons with `0.5 mm` NPTH mouse-bite drill clusters along breakaway tabs.
   - Automatic panel expansion in `export_gerber_zip`, `export_gerber_set`, `export_excellon_*`, `export_kicad_pcb`, `export_kicad_pro`, `export_bom_csv`, `export_cpl_csv`, `export_gltf`, `export_step`, `render_png`, and `render_svg`.

3. **Bounded Regional Split Copper Pours (`pour(..., rect=(x1, y1, x2, y2))`):**
   - Added `pub bounds: Option<RectNm>` to `PlaneIntent`.
   - Extended `pour(...)` in `crates/tracera-lang/src/eval.rs` with `rect=(x1, y1, x2, y2)`: preserves the hard error for full-board/overlapping same-layer different-net pours while allowing disjoint bounded pours separated by `>= clearance` (checked via exact `i128` squared distance).
   - Clipped pour geometry conservatively inward to `intent.bounds` in `crates/tracera-route/src/pours.rs` (using `ceil_div_unit` / `floor_div_unit` for zero sub-10nm overshoot, plus thermal spoke half-width inset check) and via pure-integer Sutherland-Hodgman rect clipping in `crates/tracera-export/src/kicad.rs`.
   - Updated `crates/tracera-route/src/router.rs` so bounded pours only act as plane-drop nets when all net pads lie inside `bounds`, preventing unrouted external pads.

## Key Engineering Lessons & Invariants

1. **STEP AP214 Manifold Orientation:** Every edge in a `CLOSED_SHELL` must be shared by exactly 2 faces with opposite orientations (`.T.` and `.F.`), and every `FACE_OUTER_BOUND` loop must wind CCW when viewed down its `PLANE`'s outward normal. Keeping `AXIS2_PLACEMENT_3D` ref-direction orthogonal to the normal ensures OpenCASCADE / FreeCAD / SolidWorks import cleanly without healing warnings.
2. **Mouse-Bite Cutouts Without Degenerate Shared Edges:** Merging vertical routing channels with their adjacent horizontal arms into `cols + 1` simple CCW comb polygons guarantees strictly non-overlapping, strictly interior `Edge.Cuts` contours (no T-junctions or touching cutout edges) while cutting all 4 corners around every sub-board.
3. **KiCad 8 V-Score Layer Placement:** Emit V-score lines on Gerber `.GKO` (for fab auto-detection) and on KiCad `User.Drawings` (layer 42, dashed) rather than `Edge.Cuts` so `kicad-cli pcb drc` never flags open lines intersecting the closed panel perimeter as a malformed board outline.
4. **Inward Discretization for Split-Pour Clearances:** When clipping a bounded pour to `RectNm` on `i_overlay`'s 10 nm grid, rounding `min` up (`ceil_div_unit`) and `max` down (`floor_div_unit`) plus clamping thermal spokes by `spoke_w / 2` guarantees `tracera-drc`'s exact pour-vs-pour clearance check passes at the exact nominal clearance boundary.
