# Tracera Official Plugin: `tracera-plugin-spice`

Zero-dependency TypeScript/Bun Tier-2 plugin (`jsonrpc-2.0-stdio`, `network: false`, `fs: "none"`) that turns a
Tracera board into a **behavioral SPICE circuit**, solves it, and verifies the physics:

| # | Check | Fails when | Codes |
|---|---|---|---|
| 1 | Power stress | resistor I²R > 80 % (warn) / 100 % (error) of package rating (0402 63, 0603 100, 0805 125, 1206 250, 2512 1000 mW); LED < 0.5 mA (dim, warn) or > 25 mA (error); diode / Zener / TVS / MOSFET / LDO dissipation; forward current above rating or > 10 A from an input (short circuit) | `spice:power_stress`, `spice:led_current`, `spice:short_circuit` |
| 2 | Rail regulation | buck / LDO output (computed from the real FB divider) outside ±5 % of the rail name (`5V`, `3V3`, `VCC_1V8`…); dropout / UVLO reported with the cause and a divider fix | `spice:rail_regulation` |
| 3 | Reverse polarity | each non-keyed input reversed with the others off: a protected rail or regulator input below −0.5 V; any MOSFET with \|Vgs\| > Vgs(max) in any scenario | `spice:reverse_polarity`, `spice:vgs_max` |
| 4 | Timing (`.tran`) | EN/NRST pull-up + C reaching 0.7·Vrail in < 100 µs or > 1 s; MOSFET gate drive below Vth + 0.5 V (error) / below the Rds(on)-rated Vgs or 10-90 % rise > 1 µs (warn); power-path FET conducting through its body diode | `spice:rc_timing`, `spice:gate_drive` |

FAIL findings become `drc/check` errors (counted in `DRC=`), WARN findings become lint warnings.

## Backends

1. **ngspice** — used when `ngspice` is on `PATH` (or `TRACERA_SPICE_NGSPICE=/path/to/ngspice`): the deck is piped to
   `ngspice -b -n` (10 s timeout); `.op` values come from `print all`, `.tran` waveforms from `print v(...)`.
   On a crash, timeout or unparseable output, the plugin falls back to the built-in solver and records why.
2. **Built-in MNA** (always available, deterministic): modified nodal analysis, Newton-Raphson with SPICE `pnjlim`
   limiting (forward and breakdown), MOSFET step limiting, 5 V node damping, regulator mode switching
   (regulate / dropout-or-max-duty / off), source-stepping and gmin-stepping fallbacks, and a backward-Euler transient.

Force one backend with `TRACERA_SPICE_BACKEND=mna|ngspice` or `config.backend`. Both backends simulate the same
element list, and currents are derived from node voltages with the same device equations, so the reports agree.

## Behavioral models

- **Passives:** `10k`, `4k7`, `4R7`, `2M2`, `100nF`, `10uF/50V`, `22uH`; `0R` → 1 mΩ; fuses/PTC 50 mΩ; ferrite 0.1 Ω; inductor DCR 20 mΩ.
- **Diodes:** Shockley + Rs + breakdown. Si 0.7 V @ 10 mA; Schottky (`SS14`, `SS56`, `B5819`, `MBR*`, `BAT*`, role words `CATCH`/`ORING`) 0.35 V @ 100 mA;
  LED 2.0 V (red/green/amber) or 3.0 V (blue/white) @ 20 mA; Zener from the part number (`BZT52C15` → 15 V, `BZX84C5V1` → 5.1 V);
  TVS from VRWM (`SMBJ33A` → VRWM 33 V, modeled VBR(min) = 1.11·VRWM = 36.7 V; `CA` → bidirectional).
- **MOSFETs:** polarity from part number/value (`IRF4905`, `AO3401`, `PMOS`, `P-FET` vs `IRL540`, `AO3400`, `2N7002`, `NMOS`, `N-FET`);
  level-1 square law with VTO and KP fitted to the datasheet Rds(on) at the lowest specified Vgs; explicit body diode; Ciss; Vgs(max).
- **LDOs:** fixed output parsed from the part number (`AMS1117-3.3`, `AP2112K-3.3`, `78M05`, `XC6206P332`, `MCP1700-3302`, `HT7333`) or ADJ (Vref 1.25 V);
  output clamped to Vin − Vdrop; input current = load + Iq.
- **Bucks:** TPS5430 (Vref 1.221 V), MP1584 (0.8 V), LM2596 (1.23 V), SY8xxx (0.6 V), generic 0.8 V. The output servos the **real FB/VSENSE divider**,
  limited by max duty and UVLO; input current = Pout / (η·Vin) + Iq.
- **Loads:** ESP32 100 mA, RP2040 25 mA, STM32 25–40 mA, AVR 10 mA, USB-UART 10 mA (assumed averages, listed in the report; override with `config.loads`).
- **Inputs:** a DC source on each input rail (a connector or `power_source()` net that is not downstream of a regulator; one per series chain such as
  `J1 → F1 → Q4 → 24V`). The voltage comes from the net name (`VIN24`, `24V`, `VBUS`, `3V3`) or `class.voltage_mv`; ground-like nets map to node 0.
  Keyed USB inputs are treated as secondary: they are off in the nominal run and skipped in the reverse-polarity test.

**Values are never guessed.** A part whose `value()` is a role label (`"FB TOP"`, `"LED R"`) is left open. One aggregated
`spice:value_unknown` warning lists such parts, and every check that depends on them is reported as SKIP with the reason.

## Export

`--export spice-report:<dir>` writes:

- `spice_report.md` — the human-readable report: summary, assumptions, device models, a rail table (nominal and reverse), the four checks with fixes, and the transients.
- `spice_report.json` — machine-readable: operating points, per-element I/V/P, findings and violations.
- `spice_netlist.cir` — every ngspice deck that ran (nominal `.op`, reverse `.op`, `.tran` sub-circuits), so the analysis can be re-run by hand.

## Usage

```bash
bun test                                    # unit + regression + JSON-RPC tests
bun run src/index.ts --manifest             # print the manifest
tracera lint  --plugin-dir ./plugins --allow-plugins spice board.trc
tracera eval  --plugin-dir ./plugins --allow-plugins spice --export spice-report:out/ board.trc
```
