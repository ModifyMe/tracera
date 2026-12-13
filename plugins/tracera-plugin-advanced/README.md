# Tracera Advanced PCB Plugin (`tracera-plugin-advanced`)

Official First-Party Tier-2 JSON-RPC 2.0 stdio plugin for **Tracera** (`schema_version: 1`, zero external npm dependencies, pure TypeScript/Bun, 100% deterministic).

## Capabilities

- **Protocol**: `jsonrpc-2.0-stdio` (single-line NDJSON)
- **Permissions**: `network: false`, `offline_cache: true`
- **Transform ops (`transform/apply`)** — emit strictly valid, declarative `trc_delta` (`route(...)`, `via(...)`, `unroute(...)`; never `board`/`plugin`/`use`/`import`/`autoroute`/`def`):
  1. **`bga_fanout`** — Automatic BGA fanout partitioning pads into concentric Chebyshev rings and 4 symmetric quadrants `(sx, sy) ∈ {±1}²`:
     - Ring 0 escapes directly outward on the component side.
     - Inner rings auto-select:
       - `pitch >= 0.8 mm` (or `< 6L`): 45° quadrant-diagonal dogbone `route(...)` + through `via(...)`.
       - `0.5 mm <= pitch < 0.8 mm` on `>= 6L`: POFV via-in-pad (`filled_capped=true`, `drill=0.15, od=0.30`).
       - `pitch < 0.5 mm` on `>= 6L`: laser microvia (`kind="micro"`, `span=("top", "in1")`) with drill automatically sized from `outline.dielectrics[0]` to honor `rules.max_microvia_aspect_pct`.
     - Params: `{ ref: "U1", mode?: "auto" | "dogbone" | "vip" | "microvia", drill_mm?, od_mm?, width_mm? }`
  2. **`rf_via_fence`** — RF coplanar waveguide (CPWG) ground-via fence generator:
     - Walks all tracks of `net`, computes perpendicular normals `±n` at `w/2 + offset_mm`, samples candidates every `spacing_mm`, filters against board edge, cutouts, keepouts, foreign pads, foreign tracks, and existing/newly placed vias, and emits standalone `via(x, y, net="GND", ...)` statements.
     - Params: `{ net: "RF_50", gnd?: "GND", spacing_mm?: 1.5, offset_mm?: 0.8, both_sides?: true, drill_mm?, od_mm?, span? }`
  3. **`bus_match`** — Multi-net bus length-matching helper:
     - Computes exact Euclidean, Manhattan, and via Z-barrel electrical lengths from `board_ir_v1`, identifies target length (longest net or explicit `target_mm`), and replaces obstacle-free straight spans on shorter nets exceeding `tol_mm` with 45°-chamfered trombone meander `route(...)` segments.
     - Params: `{ nets: ["SPI_CLK", "SPI_MOSI", "SPI_MISO"], tol_mm?: 1.0, target_mm?, max_amp_mm? }`
  4. **`freerouting_import`** — FreeRouting Specctra `.ses` session importer:
     - Parses `(session ... (routes ... (library_out ...) (network_out (net ... (wire ...) (via ...)))))` back into clean `route(...)` and `via(...)` `trc_delta` statements with exact resolution scaling and blind/through span inference.
     - Params: `{ ses: "<contents>", lock?: true, replace?: false }`
- **Export formats (`export/generate`)**:
  1. **`specctra-dsn`** — Exports complete Specctra `.dsn` (outline boundary, stackup layers, cutouts/keepouts, padstacks, component placements, netlist, wire classes, and existing wiring) ready for FreeRouting.

## Testing

```bash
bun test
```
