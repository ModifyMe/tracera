# Tracera Official Plugin: `tracera-plugin-3d`

Zero-dependency TypeScript/Bun Tier 2 external plugin for Tracera (`jsonrpc-2.0-stdio`) providing:

1. **Detailed Procedural glTF 2.0 Export (`gltf-detailed` → `board_detailed.gltf`)**
   - 12 PBR metallic-roughness materials: `FR4_Green`, `Copper_ENIG`, `IC_Charcoal`, `Cap_Ceramic_Tan`, `Metal_Silver`, `Plastic_Ivory`, `Plastic_Black`, `Gold_Pin`, `Pin1_Mark`, `Led_Lens` (`alphaMode: "BLEND"`), `Alum_Can`, `Ferrite_Dark`.
   - 9 watertight closed 2-manifold procedural component archetypes (every edge shared by exactly 2 triangles with opposite half-edges, outward normals, exact `f32` `min`/`max` bounds):
     1. `ChipPassive` — R/C/L/Diode central body + 2 metallic end-caps + diode cathode polarity band.
     2. `ChipLed` — Ceramic carrier + metallic end-caps + translucent chamfered lens frustum (`BLEND`).
     3. `GullwingIc` — SOIC/SSOP/TSSOP/LQFP/SOT/DPAK beveled epoxy body + Pin-1 mark + pad-driven 3-segment swept gull-wing leads.
     4. `LeadlessIc` — QFN/DFN/LGA beveled epoxy body + Pin-1 mark + wettable-flank side castellations.
     5. `BgaPackage` — Substrate interposer + dark overmold + Pin-A1 dot + solder ball columns at every pad.
     6. `ElectrolyticCan` — Polarized chamfered baseplate + 16-gon aluminum cylinder + top cathode stripe.
     7. `UsbCReceptacle` — Closed thick-walled hollow metal shell cavity (genus-0 manifold) + black mid-tongue + shield legs.
     8. `HeaderJstTerminal` — Plastic insulator/hollow shroud + gold `0.64 × 0.64 mm` posts extending `-3.0 mm` through the board for THT.
     9. `TactSwitch` & `Crystal` — Switch base + metal cover + corner tabs + 16-gon cylindrical actuator; crystal ceramic base + corner pads + beveled metal hermetic lid.
   - Respects explicit `comp.height_nm`, skips `dnp` and unwired `Mech`, handles Top and Bottom sides with rigid orientation-preserving transforms.

2. **Detailed STEP AP214 Mechanical Envelope Export (`step-detailed` → `board_detailed.step`)**
   - Valid watertight ISO-10303-21 STEP AP214 (`AUTOMOTIVE_DESIGN`, mm units, deterministic `1980-01-01T00:00:00` header) `MANIFOLD_SOLID_BREP` -> `CLOSED_SHELL` solids (`V - E + F = 2`).
   - Exact PCB substrate slab with `FACE_BOUND` cutout holes.
   - True mechanical XY envelopes (`body ∪ pad_extents`), 16-gon cylindrical electrolytic cans, stepped dual-solids for tact switches / headers / USB-C shells, and `-2.5 mm` bottom THT pin-tail protrusion keepout solids for enclosure fit-checks.

3. **Self-Contained Offline 3D HTML Viewer (`3d-html` → `board_3d.html`)**
   - Embeds the detailed 12-material PBR glTF 2.0 assembly directly into a 100% offline WebGL2/WebGL1 HTML viewer (zero external CDNs/fonts/scripts, XSS-safe escaping).
   - Z-up spherical orbit camera (`+Z` up, `W × H × Z mm` HUD stats), camera presets (`Iso`, `Top`, `Bottom`, `Front`, `Side`, `Spin`, `Wire`), toggleable material legend, desktop mouse orbit/pan/zoom, and dedicated non-passive mobile touch controls (1-finger 360° orbit + 2-finger pinch-to-zoom & midpoint pan).

4. **Batch 3D Metadata & Z-Envelope Resolver (`model3d/resolve_batch`)**
   - Resolves component archetypes, heights (`height_nm`), per-component Z spans, THT tail flags, and board-wide Z-envelope summaries.

5. **Real Manufacturer 3D Model Import (`src/model_loader.ts`)**
   - Components with `model3d(path, offset, rot)` render the real vendor model instead of the procedural archetype in `gltf-detailed` / `3d-html`, and as a placed envelope solid in `step-detailed`.
   - Formats: **VRML97** `.wrl`/`.wrz` (Transform translation/rotation/scale/center, Group, DEF/USE, Shape + Appearance/Material → PBR, IndexedFaceSet fan triangulation, `ccw`, KiCad 2.54 mm VRML unit auto-detected), **STL** (ASCII + binary), **OBJ** (+ sandboxed `mtllib` MTL; tris/quads/n-gons, negative indices, `usemtl`), **STEP** (`.step`/`.stp`: bounding envelope from `CARTESIAN_POINT`s with SI/inch units; a sibling `.wrl`/`.stl`/`.obj` is used for rendering; the original STEP file is copied to `models/` and referenced from `board_detailed_assembly.json`).
   - Placement: KiCad semantics `T(offset) · Rz · Ry · Rx · p` in the footprint frame (Z-up, z = 0 on the copper), then the component's position / rotation / side (bottom side mirrored with an orientation-preserving transform). STL/OBJ meshes are auto-aligned (bbox centre on the body, bottom on the board).
   - Search order (read-only, symlink- and `..`-safe sandbox): absolute or `${VAR}`-prefixed path inside an allowed root → `TRACERA_3D_MODEL_DIRS` (path list) → `KICAD9/8/7/6_3DMODEL_DIR` / `KISYS3DMOD` → bundled [`models/`](models/README.md).
   - Caps: 5 MiB per file, 12 000 triangles per part (vertex-clustering decimation above that), 60 000 external triangles per board. Any failure (missing file, traversal, parse error, budget) falls back to the procedural archetype and is recorded in `stats.external_models.fallback_notes` — exports never fail because of a model.

## Usage

```bash
# Print plugin manifest
bun run src/index.ts --manifest

# Run unit tests
bun test

# Invoke over stdio NDJSON (example: plugin/info)
echo '{"jsonrpc":"2.0","id":1,"method":"plugin/info"}' | bun run src/index.ts
```
