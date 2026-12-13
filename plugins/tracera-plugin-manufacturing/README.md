# `tracera-plugin-manufacturing`

Official first-party Tracera Tier-2 manufacturing plugin (`jsonrpc-2.0-stdio`, pure TypeScript / Bun, zero external npm dependencies, 100% deterministic output).

## Capabilities

### 1. Exports (`export/generate`)
- **`ipc356` → `board.ipc`**:
  - Exact 80-column fixed-width **IPC-D-356A** bare-board electrical test netlist (`P  UNITS CUST 1`, `0.001 mm`, integer CCW degrees; automatic fallback to `CUST 0` imperial `0.0001 in` if any drill exceeds `9.999 mm`).
  - Deterministic, collision-free aliasing for all three IPC-D-356A column limits:
    - Net names `> 14` chars → `P  NNAME NNAME0001 <full_net>`
    - RefDes `> 6` chars → `C0001..` + `C  REFMAP` comment table
    - Pin IDs `> 4` chars (e.g. USB-C `A1B12`/`B1A12`) → `P001..` + `C  PINMAP` comment table (never overflows col 32 `M` midpoint)
  - Emits `317` (PTH pads & outer-accessible vias from `all_vias`, skipping unprobeable buried vias), `327` (SMD pads), `367` (NPTH tooling holes), and `999` EOF with exact access (`A00`/`A01`/`A02`/`A04`/...) and soldermask tenting (`S0`–`S3`) codes.
- **`fab-drawing` → `fab_drawing.svg`**:
  - Sheet 1 IPC-6012 Class 2 engineering fabrication drawing with dimensioned board outline (`W × H mm`, corner radius, cutouts, V-score lines), deterministic drill hit map symbols (`+`, `×`, `△`, `□`, `◇`, `○`, `A..Z`), Drill Chart Table (`SYM | SIZE | TOL | TYPE | QTY` + total/min drill/aspect ratio), Stackup Cross-Section driven directly from `board.outline.dielectrics`, Controlled Impedance Table (`50Ω SE`, `90Ω Diff`, `100Ω Diff`), and numbered IPC-6012 Class 2 notes.
- **`assembly-drawing` → `assembly_drawing.svg`**:
  - Sheet 2 IPC-A-610 Class 2 assembly drawing with Top (+ Bottom mirrored X when populated) view, dashed courtyards, solid bodies, Pin-1 polarity dots & corner chamfers, clean RefDes, bold red `×` + `DNP` badges on DNP parts, and grouped BOM summary table (`Item | Qty | RefDes | Value | Footprint | LCSC | Mount`).
- **`ibom` → `board_ibom.html`**:
  - 100% self-contained, zero-CDN offline Interactive HTML BOM & Browser PCB Inspector with pan/zoom HTML5 Canvas view, Front / Both / Back (X-mirrored) switcher, multi-layer visibility toggles (`F.Cu`, `B.Cu`, auto-detected `In1..In6`, Silkscreen, Courtyards, Vias/Drills, Outline/Cutouts, DFM pins), grouped BOM & Net inspector, `localStorage` Sourced/Placed assembly progress checklist, Dark/Light theme toggle, and automatic DFM overlay pins.

### 2. Industrial DFM / DFA Rule Pack (`drc/check`)
Accepts optional `config.mask_color` (`"green" | "black" | "white" | "blue" | "red"`, default `"green"`) and `config.fab` (`"jlcpcb" | "pcbway" | "oshpark"`):

1. **`dfm.mask_sliver`**: Global inter-component and pad-to-untented-via solder-mask dam check (`green: 0.08/0.10 mm`, `blue/red: 0.10/0.12 mm`, `black/white: 0.12/0.15 mm`).
2. **`dfm.drill_aspect`**: Through-hole PTH drill aspect ratio (`thickness_nm / drill_nm`: `> 10:1` error, `> 8:1` warning; `1.6 mm / 0.20 mm = 8.0:1` passes cleanly).
3. **`dfm.copper_balance`**: Deterministic `0.5 mm` grid occupancy bitset comparing symmetric layers (`Top` vs `Bottom`, `In1` vs `In2` on 4L+, etc.); warns when `|Δ| > 25%` and `max > 35%`.
4. **`dfm.vscore_stress`**: Exact SMD body distance (`!allow_edge_overhang`) to `outline.vscore_lines` (MLCC/crystal `< 1.0 mm` error, `< 1.5 mm` warning; other SMDs `< 1.0 mm` warning).
5. **`dfm.tombstone`**: Asymmetric thermal load check on `0402`/`0603` 2-pin passives (direct solid pour flood or wide track on one pad vs thin trace on the other).
6. **`dfm.bom_missing`**: Warning for populated non-DNP SMD parts missing both `lcsc` and `mpn`.

## Testing

```bash
bun test
```
