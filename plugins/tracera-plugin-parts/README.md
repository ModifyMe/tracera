# `tracera-plugin-parts` — Official First-Party Tracera Parts Plugin

Zero-dependency TypeScript/Bun Tier 2 JSON-RPC 2.0 part resolver + Tier 1 `.trc` reusable module library for **Tracera v2.0**.

- **100% Deterministic & Offline** (`permissions.network: false`, `TRACERA_OFFLINE=1` supported via bundled `fixtures/` and `$TRACERA_CACHE_DIR`).
- **100% Schema-Validated** against `crates/tracera-core/src/ir_json.rs::component_from_spec_json` (pure exact integer nanometers `i64`, millidegrees `i32`, non-inverted rects, bounded pad/silk/alias counts).
- **Zero External npm Dependencies** (uses only Bun/Node built-ins).

## Supported `part/resolve` URI Prefixes

| Prefix | Example | Description |
| :--- | :--- | :--- |
| `basic:` | `basic:res:0603:10k`, `basic:cap:0603:100nF`, `basic:led:0603:green`, `basic:ic:ams1117-3.3` | Curated JLCPCB Basic Parts table (~130 real E12/E24 resistors, X7R/C0G MLCCs with voltage ratings, LEDs, diodes, MOSFETs, BJTs, LDOs, USB-C, CH340C, USBLC6) with IPC-7351B nm pads, `lcsc`, `mpn`, `height_nm`. |
| `lcsc:` | `lcsc:C14663`, `lcsc:C25804`, `lcsc:C165948` (or inline `params.json`) | Full **EasyEDA Standard v6 JSON parser** (`PAD`, `HOLE`, `TRACK`, `CIRCLE`, `RECT`, `ARC`, `SVGNODE` 3D height, 10-mil = `254_000 nm`, Y-down → Y-up, CW → CCW, `holeLength`/`holePoints` slots) backed by bundled offline fixtures (`fixtures/`) and `$TRACERA_CACHE_DIR`. |
| `kicad:` | `kicad:RF_Module:ESP32-C3-WROOM-02`, `kicad:MCU_RaspberryPi_and_Boards:RP2040`, `kicad:MCU_ST_STM32F1:STM32F103C8Tx` | **Universal KiCad symbol + footprint importer**: pairs `.kicad_sym` pin names (`pin_aliases`), electrical `pin_type`, `no_connect` pads, and properties onto the REAL `.kicad_mod` geometry from `$TRACERA_CACHE_DIR`, local KiCad libraries (`$TRACERA_KICAD_FP_DIR`/`$KICAD8_FOOTPRINT_DIR`/`/usr/share/kicad`), or bundled fixtures. |
| `kicad_mod:` | `kicad_mod:RF_Module:ESP32-C3-WROOM-02`, `kicad_mod:Package_QFP:LQFP-48_7x7mm_P0.5mm` (or inline `params.src`) | Direct **KiCad 5/6/7/8/9 `.kicad_mod` footprint parser** (Y-flip, CCW rotation, `roundrect`, `oval` slots, `custom` pads, `fp_arc`/`fp_poly`, paste-only EPAD window folding, RF antenna keepout `allow_edge_overhang`). |
| `kicad_sym:` | `kicad_sym:LM358`, `kicad_sym:NE555`, `kicad_sym:MCP2515` (or inline `params.src`) | Streaming **KiCad 6/7/8/9 `.kicad_sym` S-expression parser** extracting multi-unit pins, `(extends ...)`, pin numbers/names/electrical types, and properties (`Value`, `Footprint`, `LCSC`, `MPN`). Uses real `.kicad_mod` when available, else IPC-7351B synthesis for simple families. |
| `pkg:` | `pkg:to220`, `pkg:dip:16`, `pkg:barrel_jack`, `pkg:microsd`, `pkg:d2pak` | Parametric **IPC-7351B generator** for 16 extended packages (`0201`, `smc`, `sod523`, `sot89`, `sot323`, `d2pak`, `to220`, `to92`, `dip`, `xtal_2pin`, `inductor_shielded`, `electrolytic_smd`, `electrolytic_radial`, `microsd`, `rj45`, `barrel_jack`). |
| `pkg:` (80/20 catalog) | `pkg:esp32_c3_wroom_02`, `pkg:rp2040`, `pkg:tps5430ddar`, `pkg:ws2812b_5050` | **21 datasheet-verified common parts** (`src/ic_catalog.ts`): castellated modules `esp32_wroom_32e`, `esp32_c3_wroom_02`, `esp32_c3_mini_1`, `esp32_c6_wroom_1`, `esp32_s3_mini_1`, `rak3172` (exact pad coords, off-centre `EPAD`, `allow_edge_overhang`, antenna keep-out silk); MCUs `rp2040`, `stm32f103c8t6`, `stm32f405rgt6`, `atmega328p`; ICs `tps5430ddar`, `mp1584en`, `tp4056`, `ap2112k_3v3`, `ch340n`, `cp2102n`, `usblc6_2sc6`, `sn65hvd230`, `ws2812b_5050`, `drv8833`, `ina219`. Every part carries `lcsc`, `mpn`, `height_nm`, `voltage_rating_mv`, NC pads and functional `pin_aliases` (`VDD`/`GND`/`SWDIO`/`SWCLK`/`NRST`/`BOOT0`/`USB_DP`/`USB_DN`/`EPAD`, ...). EPAD parts work with `\| thermal_vias(grid=(r, c), net="GND")` (give an explicit `grid=`). |

## Tier 1 `.trc` Reusable Modules (`modules/`)

Ready-to-use `.trc` modules usable directly via `import(...)` / `use(...)`:
- `modules/power_stages.trc`: `ldo_3v3(...)`, `buck_5v_input(...)`, `decap_0603(...)`, `power_led(...)`
- `modules/usbc_front_end.trc`: `usbc_port(...)`, `usbc_cc_pulldowns(...)`, `usb_esd(...)`, `ch340c_uart(...)`
- `modules/extra_packages.trc`: `custom_footprint(...)` macros for `to220`, `sot89`, `barrel_jack`, `electrolytic_smd`, `d2pak`, `sot323`, `xtal_2pin`, `electrolytic_radial`

## CLI & Testing

```bash
# Print static manifest JSON
bun run src/index.ts --manifest

# Test JSON-RPC 2.0 NDJSON over stdio
echo '{"jsonrpc":"2.0","id":1,"method":"part/resolve","params":{"uri":"basic:res:0603:10k"}}' \
  | TRACERA_OFFLINE=1 bun run src/index.ts

# Pre-fetch additional EasyEDA/LCSC footprints into offline cache (requires network)
bun run scripts/fetch-lcsc.mjs C14663 C25804

# Pre-fetch ANY official KiCad symbol + footprint from KiCad GitLab (14k+ footprints, 20k+ symbols)
bun run scripts/fetch-kicad.ts RF_Module:ESP32-C3-MINI-1
bun run scripts/fetch-kicad.ts kicad_mod:Package_QFP:LQFP-64_10x10mm_P0.5mm

# Run full unit & integration test suite
bun test
```
